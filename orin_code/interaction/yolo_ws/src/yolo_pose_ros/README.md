# 左半幅挥手停止检测

构建并启动：

```bash
cd /home/nus/yolo_ws
catkin_make
source devel/setup.bash
roslaunch yolo_pose_ros wave_stop.launch
```

自定义模型路径和相机话题：

```bash
roslaunch yolo_pose_ros wave_stop.launch model:=/path/to/pose.pt image_topic:=/camera/color/image_raw
```

运行环境需要 ROS Noetic、cv_bridge、PyTorch 和支持所选姿态模型的 ultralytics。

只把图像左半幅传给模型；右半幅不参与人体或挥手识别。对每个 ByteTrack ID 的左右手分别保存轨迹。手在允许高度范围内、相对肩部有足够幅度的两段有效上下反向运动（每段至少为身体尺度的 15%，不接受左右挥手）才触发。

`/pose_stop` 使用 `std_msgs/Bool`，与交互状态机的姿态输入一致：初始为 false，检测到挥手后为 true，每次挥手刷新倒计时，连续 10 秒未检测到挥手后自动重置为 false（`~stop_hold_seconds`，兼容旧参数 `~stop_timeout`）。输出保留最新值，供新订阅者读取。`stop` 节点也订阅该话题，在收到 true 时输出“停下”，持续收到 true 不重复输出。此日志节点不向机器人发送运动控制指令；交互状态机在状态 1 收到 true 时进入状态 2。原来的 `/stop` 整数接口已替换。

`/yolo_pose/image` 右上角以较大字体、黑色描边显示三行交互信息：

- `STOP: 1`（红色）：`/interaction/state=2`，包含状态机接受的语音或姿态停止；保持到状态机离开状态 2。状态 0/1 显示绿色 `STOP: 0`，尚未收到有效状态时显示灰色 `STOP: ?`。
- `VOICE: STOP/GO`：收到 `/voice/command` 中的 `stop/go` 后显示三秒，也兼容 `/voice_stop=true`、`/voice_go=true`。启动后尚未收到命令或三秒内没有新命令时显示白色 `VOICE: NONE`；其他语音字符串不刷新这个显示计时。
- `POSE: WAVE/NONE`：实际检测到挥手后显示红色 WAVE 三秒；三秒内没有新挥手事件时显示白色 `POSE: NONE`。显示计时不受 `/pose_stop` 十秒保持信号反复发布的影响。

VOICE 是识别到的命令，STOP 是状态机接受后的状态，两者可能不同，例如状态 0 会忽略 `stop`。VOICE 和 POSE 的显示超时共用 `~display_command_timeout`（默认 3.0 秒），按单调时钟分别计算，并在下一张输出图像中更新。POSE 恢复为 NONE 后，`/pose_stop` 仍保持原有十秒逻辑，状态机也可能保持 STOP，直到收到有效出发事件。这里不订阅障碍检测、限速、摇杆 B 或规划故障，动态障碍停车不会成为图像上的 STOP。显示订阅只更新文字，不修改识别算法、`/pose_stop`、状态机或车辆控制。字体默认 1.25、线宽 3，较旧 STOP 字体增大；长文字自动缩小以适应图像右半边。状态机话题为锁存且只在变化时发布，STOP 显示不增加超时。

这是 Python 显示修改，无需重新编译。正常退出并重新启动 `bash ~/6_interaction.bash` 后生效；相机/语音/状态机按原流程启动。本次只做静态语法与改动范围检查，没有启动 ROS 节点或运行车辆测试。

重叠处理采用较低检测阈值、较高 IoU 阈值、ByteTrack 轨迹保留，以及单侧躯干/人体框尺度回退。短暂缺失的手部关键点不生成虚假轨迹，缺失超过 `~track_timeout`（默认 1 秒）后重新累计手势。完全遮挡的手或模型未检出的人无法可靠识别；实际效果需要使用现场重叠视频验证。

主要参数：`~conf=0.10`、`~iou=0.80`、`~imgsz=640`、`~keypoint_threshold=0.40`、`~min_amplitude=0.15`（身体尺度比例）、`~min_duration=0.35`、`~window_seconds=1.5`。

算法测试：

```bash
python3 -m unittest discover -s src/yolo_pose_ros/tests -v
```

## TensorRT FP16

在实际运行的 Orin 上激活 `yolo_ros`，安装导出依赖，然后导出：

```bash
conda activate yolo_ros
python -m pip install onnx==1.17.0
python /home/nus/yolo_ws/src/yolo_pose_ros/scripts/export_tensorrt.py --model /home/nus/yolo26n-pose.pt --imgsz 640
```

脚本使用 JetPack 的系统 TensorRT，生成静态输入、batch=1、FP16 引擎，默认输出到包内 `models/yolo26n-pose.engine`。关闭 ONNX 简化以减少额外依赖，保留姿态元数据，导出后用空图验证姿态输出和 ByteTrack 接口。该验证不代表真实挥手识别准确率。已有同名引擎不会覆盖；重新导出时可以通过 `--output-dir` 指定新目录。

导出成功后启动：

```bash
source /opt/ros/noetic/setup.bash
source /home/nus/yolo_ws/devel/setup.bash
roslaunch yolo_pose_ros wave_stop.launch model:=/home/nus/yolo_ws/src/yolo_pose_ros/models/yolo26n-pose.engine imgsz:=640 start_camera:=true
```

推理尺寸需要匹配静态引擎的导出尺寸。相机已单独启动时去掉 `start_camera:=true`。保留 5 Hz 输入限制与十秒无挥手复位逻辑；未提供 `model` 参数时继续使用 `.pt`。引擎精度在导出时确定，运行时的 `quantize` 参数不能改变引擎精度。升级 TensorRT 或更换硬件后应重新导出。

挥手参数 `~hand_above_ratio=0.45` 表示至少 45% 的有效采样中，手腕在肩附近或以上（低于肩不超过身体尺度的 50%，由 `~hand_height_margin=0.50` 控制）。`~min_motion_segments=2` 表示最后两段有效运动方向相反。仍需至少 6 个有效点，因此 10 Hz 下最短采样跨度约 0.5 秒，5 Hz 下约 1 秒。

上下挥手防误触发：手腕进入允许高度范围（低于肩不超过身体尺度的 50%，由 `~hand_height_margin=0.50` 控制）才记录轨迹，放低时清空。每段至少三个采样点、两次同向有效位移、持续 0.15 秒；纵向范围需至少为横向范围的 1.5 倍。原始轨迹和平滑轨迹均需满足条件，避免单帧关键点尖峰被误判为往返。`hand_above_ratio` 保留兼容，但正常采集的轨迹已逐点通过抬手门槛。
