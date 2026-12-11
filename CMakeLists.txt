cmake_minimum_required(VERSION 3.10)
project(nx_image_server LANGUAGES CXX)

# 编译方法：
#   cmake -S . -B build-x86_64
#   cmake --build build-x86_64 --parallel
# 产物：构建目录中的 image_server（推流程序）和 image_client（测试接收端）
#
# CMake 根据目标平台使用工程自带的第三方库和头文件：
#   libjpeg-turbo（libturbojpeg）
#     include/turbojpeg.h
#     libs/x86_64/libturbojpeg.so.0     (x86_64 平台)
#     libs/aarch64/libturbojpeg.so.0    (ARM64 平台，如 Jetson Orin NX)
#   librealsense2（RealSense D405 手腕相机的 RGB + 深度）
#     include/librealsense2/
#     libs/x86_64/librealsense2.so.2.58  (x86_64 平台)
#     libs/aarch64/librealsense2.so.2.58 (ARM64 平台)
#   没有找到 librealsense2 时工程照样能编译，但配置文件里 type 为 realsense 的相机会报错。
#   librealsense2 自己依赖的 libudev / libusb-1.0 等系统库仍然来自系统。
# 请在工程根目录下新建构建目录，避免复用其它机器或架构的 CMake 缓存。

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---- 根据目标平台选择 libs 下对应的库目录 ----
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" NXIS_PROCESSOR)
if(NXIS_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(NXIS_ARCH "x86_64")
elseif(NXIS_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(NXIS_ARCH "aarch64")
else()
  message(FATAL_ERROR "Unsupported processor '${CMAKE_SYSTEM_PROCESSOR}': only x86_64 and aarch64 are supported")
endif()

set(NXIS_LIB_DIR "${CMAKE_SOURCE_DIR}/libs/${NXIS_ARCH}")
set(NXIS_TURBOJPEG_LIB "${NXIS_LIB_DIR}/libturbojpeg.so.0")
if(NOT EXISTS "${NXIS_TURBOJPEG_LIB}")
  message(FATAL_ERROR "Bundled library not found: ${NXIS_TURBOJPEG_LIB}")
endif()
if(NOT EXISTS "${CMAKE_SOURCE_DIR}/include/turbojpeg.h")
  message(FATAL_ERROR "Bundled header not found: ${CMAKE_SOURCE_DIR}/include/turbojpeg.h")
endif()
message(STATUS "nx_image_server: target ${NXIS_ARCH}, build type ${CMAKE_BUILD_TYPE}, using ${NXIS_TURBOJPEG_LIB}")

add_library(nxis_turbojpeg SHARED IMPORTED)
set_target_properties(nxis_turbojpeg PROPERTIES
  IMPORTED_LOCATION "${NXIS_TURBOJPEG_LIB}"
  IMPORTED_SONAME "libturbojpeg.so.0"
)

# ---- RealSense：找到 libs/<arch>/ 下的 librealsense2 就启用，否则编译成“不支持 RealSense”的版本 ----
set(NXIS_REALSENSE_LIB "")
file(GLOB NXIS_REALSENSE_CANDIDATES "${NXIS_LIB_DIR}/librealsense2.so*")
foreach(candidate IN LISTS NXIS_REALSENSE_CANDIDATES)
  # 只取真正的库文件（排除调试符号包之类的文件）
  if(NOT NXIS_REALSENSE_LIB AND NOT candidate MATCHES "\\.(debug|a)$")
    set(NXIS_REALSENSE_LIB "${candidate}")
  endif()
endforeach()
set(NXIS_HAVE_REALSENSE FALSE)
if(NXIS_REALSENSE_LIB AND EXISTS "${CMAKE_SOURCE_DIR}/include/librealsense2/rs.hpp")
  set(NXIS_HAVE_REALSENSE TRUE)
  add_library(nxis_realsense SHARED IMPORTED)
  # 不设置 IMPORTED_SONAME：链接时记录库文件自带的 SONAME，运行时在 RPATH 里按这个名字找
  set_target_properties(nxis_realsense PROPERTIES IMPORTED_LOCATION "${NXIS_REALSENSE_LIB}")
  message(STATUS "nx_image_server: RealSense support enabled, using ${NXIS_REALSENSE_LIB}")
else()
  message(STATUS "nx_image_server: RealSense support disabled (no ${NXIS_LIB_DIR}/librealsense2.so* or include/librealsense2/rs.hpp)")
endif()

set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)
find_path(ZSTD_INCLUDE_DIR NAMES zstd.h)
find_library(ZSTD_LIBRARY NAMES zstd)
if(NOT ZSTD_INCLUDE_DIR OR NOT ZSTD_LIBRARY)
  message(FATAL_ERROR "Zstandard development files are required (install libzstd-dev)")
endif()

# ---- 运行时库搜索路径 ----
# 用相对于可执行文件的 RPATH（$ORIGIN），运行时直接从工程的 libs/<arch>/ 加载 libturbojpeg 和 librealsense2，
# 不需要设置 LD_LIBRARY_PATH，也不依赖工程所在的绝对路径（整个工程目录可以随意拷贝/移动）。
# 另外两个路径方便单独拷走可执行文件时把库放在它旁边（./libs/<arch>/ 或同一目录）。
set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../libs/${NXIS_ARCH};\$ORIGIN/libs/${NXIS_ARCH};\$ORIGIN")
# 生成 DT_RPATH 而不是 DT_RUNPATH：DT_RPATH 的优先级高于 LD_LIBRARY_PATH，
# 保证加载到的一定是工程自带的库，而不是环境变量里碰巧存在的其它版本。
set(NXIS_LINK_FLAGS "-Wl,--disable-new-dtags")

# 可执行文件直接输出到 build 目录
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

set(NXIS_WARNINGS -Wall -Wextra)

# ---- 推流程序 ----
add_executable(image_server
  src/main.cpp
  src/common.cpp
  src/config.cpp
  src/v4l2_capture.cpp
  src/yuv_frame.cpp
  src/mjpeg_codec.cpp
  src/camera_pipeline.cpp
  src/realsense_pipeline.cpp
  src/udp_sender.cpp
  src/stream_server.cpp
)
target_include_directories(image_server PRIVATE "${CMAKE_SOURCE_DIR}/include")
target_compile_options(image_server PRIVATE ${NXIS_WARNINGS})
target_link_libraries(image_server PRIVATE nxis_turbojpeg Threads::Threads ${NXIS_LINK_FLAGS})
if(NXIS_HAVE_REALSENSE)
  target_compile_definitions(image_server PRIVATE NXIS_HAVE_REALSENSE=1)
  target_link_libraries(image_server PRIVATE nxis_realsense)
endif()

# ---- 测试接收端 ----
add_executable(image_client
  src/image_client.cpp
  src/common.cpp
  src/config.cpp
)
target_include_directories(image_client PRIVATE "${CMAKE_SOURCE_DIR}/include")
target_compile_options(image_client PRIVATE ${NXIS_WARNINGS})
target_link_libraries(image_client PRIVATE nxis_turbojpeg Threads::Threads ${NXIS_LINK_FLAGS})

foreach(target IN ITEMS image_server image_client)
  target_include_directories(${target} SYSTEM PRIVATE "${ZSTD_INCLUDE_DIR}")
  target_link_libraries(${target} PRIVATE "${ZSTD_LIBRARY}")
endforeach()
