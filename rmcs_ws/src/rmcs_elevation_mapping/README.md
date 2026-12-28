# rmcs_elevation_mapping

Standalone RMCS sub-repository (patterned after `rmcs_auto_aim_v2`) for gimbal-mounted front-downward depth camera elevation mapping with long-horizon under-chassis blind-spot memory and a built-in Web visualization streamer.

## Architecture

- **Driver Dependency**: Consumes `realsense_camera::DepthFrame` from the standalone `realsense_camera` sub-repository (just as `rmcs_auto_aim_v2` consumes `hikcamera`).
- **RMCS `/tf` & Gimbal Integration**: Extracts `BaseLink <- PitchLink` directly from `/tf` (`fast_tf::cast`), with graceful fallback to `/gimbal/{yaw,pitch}/angle` and standalone bench D435i IMU mode.
- **Core Mapping (`elevation_mapping_cupy`-modeled)**: Odom-aligned $O(1)$ rolling 2.5D grid (zero rotational diffusion under 120–160 rpm chassis spin), Kalman fusion + Mahalanobis outlier gating, vertical drift compensation, `wall_num_thresh` edge sharpening, 3D raycasting visibility cleanup, `min_filter` hole filling, and 20–30+ s under-chassis blind-spot retention.
- **Web Streaming (`tool/`)**: See [doc/streaming.md](doc/streaming.md).
