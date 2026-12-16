# Image Server for Unitree Robots

This project provides a camera streaming service for Unitree G1/G1+ robots. It is designed for use with Unitree's whole-body data acquisition software and private data acquisition platform, and supports both ARM64 and x86_64 platforms.

## Usage

### Download and build the project

```bash
git clone https://github.com/libsxm-dev/image_server.git
cd image_server
mkdir build && cd build
cmake .. && make -j8
```

### Configure camera parameters

In `configs/camera.config`, enter the parameters for the cameras connected to the robot. For a standard USB camera, specify its device name under `/dev/`. For example, if the camera on the robot's left wrist is mounted as `video0`, its device path is `/dev/video0`. Configure the left wrist camera as follows:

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

### Launch the service

```bash
cd build
./image_server
```
