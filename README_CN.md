# Image Server for Unitree Robots
本工程提供一份用于Unitree G1/G1+的相机推流服务，配合 Unitree 全身数据采集软件与私有化数据采集平台产品使用，支持ARM64与X86_64平台运行。

## 使用方法

### 下载并编译工程
```bash
git clone https://github.com/libsxm-dev/image_server.git
cd image_server
mkdir build && cd build 
cmake .. && make -j8
```
### 配置相机参数
在configs/camera.config配置文件中，填写当前机器人连接的相机参数。对于普通USB相机，请填入相机在`/dev/`下挂载的设备名称。例如，机器人左手手腕相机为USB相机，在`/dev/`下挂载名称为`video0`，即`/dev/video0`，那么左手手腕相机相应的配置为：
```text
"left_camera_type": "usb",
"left_camera": "/dev/video0",
"left_camera_width": 640,
"left_camera_height": 480,
"left_camera_fps": 30,
"left_camera_depth_width": 640,
"left_camera_depth_height": 480,
"left_camera_depth_fps": 30,
```
### 运行推流服务
```bash
cd build
./image_server
```