# 高程图与深度相机 Web 串流

参考 `rmcs_auto_aim_v2` 的 `tool/` 串流设计，开箱即用无需额外第三方依赖，同时兼容 MediaMTX + GStreamer RTP/H264。

## 快速启动

1. 启动 RMCS 高程建图（加载 `realsense_camera` 与 `rmcs_elevation_mapping`）：

```bash
ros2 launch rmcs_bringup rmcs.launch.py robot:=wheel-leg-elevation-bench
```

2. 启动 Web 前端服务：

```bash
python3 rmcs_ws/src/rmcs_elevation_mapping/tool/res/start-elevation-web
```

3. 浏览器打开：

```text
http://127.0.0.1:18081/elevation
```

## 提供接口

| 路径 | 说明 |
| --- | --- |
| `GET /elevation` | Material-3 亮/暗主题 Web 监控页（深度 + 高程双流、2.5D 交互视图、左右轮带剖面） |
| `GET /stream/depth.mjpg` | RealSense D435i 实时伪彩深度 MJPEG 串流 |
| `GET /stream/elevation.mjpg` | 里程计对齐高程图（含车体、云台 FOV 视锥与车下盲区记忆环）MJPEG 串流 |
| `GET /api/map` | 50×50 高程/置信度矩阵、左右轮带剖面与云台/IMU 遥测 JSON |
| `GET /api/context` | 遥测摘要与宿主机 CPU/内存/磁盘/`rmcs_executor` 进程资源占用 |
| `POST /api/reset` | 通过 `/tmp/rmcs_elevation/reset` FIFO 触发远端高程图与漂移复位 |
