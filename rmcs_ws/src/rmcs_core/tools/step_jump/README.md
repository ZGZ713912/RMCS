# V28 操作手授权跳阶与场地感知

## 控制路径

仅 wheel-leg-infantry-v28.yaml 加载 WheelLegStepDetector。W 速度上限 1.5 m/s，Shift 提高至 2.0 m/s，速度仍投影到底盘纵轴。Ctrl 和拨杆保持手动跳跃。B 上升沿只授权当前立面一次。长按进窗无效。实际速度由左右轮速差乘 0.03 低通估算，打滑会影响结果。

授权要求速度指令和估计均在 1.2–1.8 m/s，差不超过 0.2 m/s，底盘与台阶法向偏差不超过 0.14 rad，偏航指令和实测偏航速度均低于 0.25 rad/s。沿用原有姿态、驱动、策略健康、运行状态和跳跃检查。跳阶辅助只在标称车高附近工作。先按住 Shift 冲到 2 m/s 时不能直接授权。

1.5 m/s 下，候选请求距离为底盘中心距立面 0.982 m，暂用 0.942 m 为最晚请求距离。提前时间由剩余距离除以轮速估计得到。只接受剩余 0–1 s 的新按键，进入候选请求距离才发出请求。实际可用时间受视野、有效帧数和稳定性限制。掉线超过 100 ms、无效立面、换目标、指令变化超过 0.05 m/s、超窗、复位、失能或手动请求会撤销授权。已经执行的跳跃仍由原控制器收尾。未实现自动制动。原有碰撞触发 step_up 逻辑仍保留。

ROS 输入默认 /camera/depth/image_raw，640×480 小端 16UC1 或 mono16，光轴深度单位毫米，图像时间戳与 ROS 时钟同源。竖装顺时针，向下 20°，视场和安装参数暂取标称值。按曝光时刻查找编码器、云台与底盘姿态、轮速积分。近地面调平后检查纵向立面、高差、上平台及落地区，三次一致后交给控制器。/chassis/step_jump/time_to_latest 为秒，-1 表示不可用。authorized 为 0 或 1，distance 为米，-1 表示无有效跟踪。以上量由 ValueBroadcaster 转发。接实机前需验证曝光同步、内外参、深度单位、云台轨迹、轮滑和跳跃距离。当前 RMCS 仍执行 0.50 m 顶点策略，早期 0.55 m 仿真与此不同。候选距离和 4 cm 容差未经闭环标定。

## 场地

RMUC2027_training_scene_m_zup.usda 的默认根名仍为 RMUC2026_V2，底层文件 RMUC2027_training_baked.usdc 的 SHA256 为 b05aaa66cf6b4a33d7dadda4fd67fa334bb85c8d68f300f883ff53380343354e。读取米制 Z 向上世界变换，绕 X 轴转 1.5° 后北侧调平，南侧仍有坡度。Visual 提供全像素光线求交，Collisions 提供相机轨迹地面。未修改场地源文件。

field_capture.py 中 routes 定义参考边缘、行进方向、横向扰动与起始距离。单级北侧 y 约 8.02 m，中央西侧 x 约 -4.78 m 处升 20 cm，约 80 cm 后再升 15 cm，随后落差 5 cm。反向观察窄沿作为 lip 类。隧道路面至顶板下表面约 25 cm，板厚 2 cm。margin 额外模拟 1 cm 顶部余量。其他路线包含上下坡、斜坡接近、波纹、挡板、杂物、下阶、开阔路面与墙。标签来自路线，无法保证目标始终在视野内。距离指沿车体行进直线到参考边缘的距离。

深度先按原始分辨率和 30 Hz 渲染，再按有效像素池化至竖向 80×60。CNN 融合高度、俯仰、相对偏航和轮速代理，GRU 使用历史，预测路线类别及首阶或隧道距离。仿真姿态加入扰动，未模拟完整 IMU 漂移、车身遮挡和接触动力学。CNN 仅离线训练，未加载进实时控制。场地对侧路线用于开发，holdout 仅更换轨迹种子，仍在同一地图上。连续三帧台阶总概率大于 0.90 计为一段命中。gap 将第 10 至 13 帧深度清零，仅评估该区间。

## 复现

在独立输出目录运行。将 TOOL 设为本目录绝对路径，FIELD 设为场地文件夹。导出需要 USD Python，采样与训练需要 CUDA、Warp、PyTorch、NumPy、Matplotlib。train.py 产生预训练权重，adapt.py 和 replay.py 是单独的旧 D435i 对照，不参与场地训练。field_gate.cpp 使用同一组 C++ 几何、跟踪和授权函数，回放设置 35 ms 延迟，速度 1.5 m/s，从 200 ms 起首次可用时按键。它只测试请求，不测试起跳或落地。

```sh
python "$TOOL/field_export.py" "$FIELD/RMUC2027_training_scene_m_zup.usda"
python "$TOOL/field_map.py"
python "$TOOL/train.py"
python "$TOOL/field_capture.py"
python "$TOOL/field_train.py"
python "$TOOL/field_holdout.py"
python "$TOOL/field_report.py"
CHASSIS="$TOOL/../../src/controller/chassis"
g++ -std=c++20 -O2 -I"$CHASSIS" "$TOOL/check.cpp" -o check && ./check
g++ -std=c++20 -shared -fPIC -O3 -I"$CHASSIS" "$TOOL/field_gate.cpp" -o field_gate.so
python "$TOOL/field_check.py"
```
