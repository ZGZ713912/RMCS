# realsense_camera

Standalone C++23 driver package and RMCS executor component for Intel RealSense D435i depth cameras (patterned after `hikcamera`).

## Features

- **Zero external SDK dependency**: Uses native Linux V4L2 (`V4L2_PIX_FMT_Z16` mmap ring buffer) for depth capture and Linux HID-IIO (`/sys/bus/iio/devices`) for the built-in BMI055 IMU.
- **Auto-discovery**: Automatically locates the Intel RealSense Z16 video device and IIO `accel_3d` / `gyro_3d` channels.
- **RMCS Component (`realsense_camera::RealsenseD435iComponent`)**: Captures depth + IMU asynchronously on a background `std::jthread` and publishes lock-free/try-lock outputs for downstream perception modules (`rmcs_elevation_mapping`).
- **CLI Probe (`realsense_d435i_probe`)**: Quick hardware health check for depth framerate, valid pixel ratio, and live IMU tilt.
