# 挥手识别与中文语音指令

本项目有两个可分别启动的功能：

| 功能 | 输入 | 输出 |
| --- | --- | --- |
| 挥手停止识别 | RealSense 彩色图像，**只识别画面左半边** | `/pose_stop`（`std_msgs/Bool`）：false 表示未触发，true 表示检测到上下挥手 |
| 中文语音指令 | C270 麦克风，或输入中文文字 | `/voice/command`：`forward`、`backward`、`left`、`right`、`go`、`stop`、`unknown` |

上述识别功能发布事件。车辆油门标定入口为 `./calibrate_throttle.bash`，
按住 RB 输出可调油门、左摇杆转向，并自动记录数据；启动前需停止路径规划的命令复用器。
具体用法见 [油门标定说明](yolo_ws/src/vehicle_throttle_calibration/README.md)。

## 1. 编译

打开终端，执行：

```bash
cd /home/paper/interaction
./project.sh build
```

看到“构建完成”表示编译成功。首次准备依赖需要联网并编译 CUDA 扩展，耗时较长；以后可重复执行，已有的依赖和构建产物会复用。

入口脚本会自动加载 ROS 环境，不需要 `conda activate`，也不需要修改 `.bashrc`。项目内的视觉环境只读使用现有 `/home/paper/anaconda3/envs/yolo` 中的 Jetson PyTorch，请保留这个基础环境。

依赖、构建文件、日志和缓存都保存在当前项目内；构建日志为 `.runtime/logs/build.log`，ROS 日志为 `.runtime/logs/ros/`。

## 2. 启动挥手识别

接好 RealSense 相机，在终端执行：

```bash
cd /home/paper/interaction
./project.sh pose
```

脚本会启动相机和识别节点，相机输出 640×480、30 帧彩色图像；识别默认使用项目自带的 `.pt` 模型，限制为每秒 5 次推理。看到 `Node ready`，并持续收到相机图像后即可测试。

另开一个终端查看结果：

```bash
cd /home/paper/interaction
./project.sh ros rostopic echo /pose_stop
```

站在**相机画面的左半边**，把手抬到肩膀附近或以上，连续上下挥动。左右摆手不算；检测到上下挥手后输出 `data: 1`，连续约 10 秒没有新手势则恢复为 `data: 0`。识别结果图像在 `/yolo_pose/image`，人体关键点在 `/yolo_pose/persons`。

如需查看画面，可在有图形桌面的终端执行：

```bash
./project.sh ros rosrun rqt_image_view rqt_image_view
```

在下拉菜单选择 `/yolo_pose/image`。

相机已由其他程序发布 ROS 图像时，避免重复启动相机：

```bash
./project.sh pose start_camera:=false image_topic:=/camera/color/image_raw
```

现有 TensorRT FP16 引擎已通过本机空图推理检查，可选择使用：

```bash
./project.sh pose model:="$PWD/yolo_ws/src/yolo_pose_ros/models/yolo26n-pose.engine" imgsz:=640
```

该引擎有设备型号兼容性提示；此检查只确认加载和推理接口，真实画面效果仍需现场验证。默认 `.pt` 启动不依赖该引擎。

## 3. 启动中文语音指令

接好 C270 麦克风，执行：

```bash
cd /home/paper/interaction
./project.sh voice
```

等待 `Voice ready`，然后说“我想往前走一下”“往左边挪一点”“请停下”。说完停顿约 0.6 秒，程序才提交整句话。首次加载本地模型需要等待，正常运行不调用云端。

另开终端查看指令：

```bash
cd /home/paper/interaction
./project.sh ros rostopic echo /voice/command
```

查看转写文字或详细结果：

```bash
./project.sh ros rostopic echo /voice/text
./project.sh ros rostopic echo /voice/result
```

`unknown` 表示没有识别为受支持的单个动作。当前不支持精确距离、角度、时长或一口气执行多个动作。

无方向的开始行动命令“走”“出发”（包括“走吧”“出发吧”）对应字符串 `go`；“向前走”仍对应 `forward`，“往左走”仍对应 `left`。`go` 表示一个开始行动事件，具体如何行动由后续控制程序决定。“继续走”仍因缺少历史方向而归为 `unknown`。

例如说“出发”，`/voice/command` 的消息为：

```yaml
data: "go"
```

修改 Python 指令后，关闭并重新运行 `./project.sh voice` 即可生效，无需重新编译 CUDA 服务。

### 不用麦克风，先用文字测试

先在一个终端启动：

```bash
./project.sh voice microphone:=false
```

等到 `Voice ready` 后，在另一个终端发送文字：

```bash
cd /home/paper/interaction
./project.sh ros rostopic pub -1 /voice/text_input std_msgs/String "data: '我想往前走一下'"
```

在启动终端或 `/voice/command` 中应看到 `forward`。不要同时启动两份语音服务。

## 4. 退出与常见问题

在各自的启动终端按 **Ctrl+C** 退出。两个功能需要同时使用时，分别在两个终端启动 `pose`、`voice`；它们使用不同的结果话题。

| 问题 | 处理方法 |
| --- | --- |
| 提示先编译、找不到节点或 Python 环境 | 在项目根目录执行 `./project.sh build` |
| 相机未连接或没有图像 | 检查 USB 连接；执行 `./project.sh ros rostopic hz /camera/color/image_raw` 检查图像是否持续发布 |
| 无法打开麦克风或设备被占用 | 关闭其他录音程序；用 `./project.sh ros arecord -l` 查看设备，必要时传入 `audio_device:=...` |
| 一直没有语音结果 | 等到 `Voice ready` 后再说话；说完停顿；查看 `/voice/text` 区分录音问题和语义问题 |
| 本地模型端口被占用 | 先关闭另一份本项目语音服务；若确认已有兼容服务，可传入 `start_llm:=false` |
| 图像识别没有触发挥手 | 确认人在画面左半边，手腕清晰可见，手抬到肩附近并上下挥动 |
| 出现 torchvision 与 torch 版本警告 | 本机使用 NVIDIA 的 PyTorch 预览版和项目内源码编译的 torchvision；CPU/CUDA NMS 已验证。保留此配套环境，使用项目入口启动 |

入口脚本也为视觉进程处理了 Conda 与 ROS 的 `libffi` 库冲突。直接运行原始 Python 节点时缺少这些设置，建议使用上述入口。

## 云端入口（可选）

默认使用本地语音模型。已有百炼服务的用户可在终端通过环境变量设置自己的 `DASHSCOPE_API_KEY`，再执行：

```bash
./project.sh ros roslaunch voice_command_ros voice_cloud.launch
```

云端模式会发送转写文字，需要有效密钥和相应模型权限；原始音频仍在本地处理。本次不进行真实云端调用。更多参数见 [云端使用说明](yolo_ws/src/voice_command_ros/CLOUD_GUIDE.md)。

## 2026-10-21：新增 `go` 的验证

本次新增 `go` 白名单、语义规则和示例；ROS 消息类型及话题不变，无需重编译模型服务。使用前重新启动语音节点。

- 新增语义样例 **15/15 通过**，包括“走”“出发”、语气词、明确方向、否定、提问和不支持的数值参数。
- 通过 `/voice/text_input` 验证 **8/8 通过**，确认 `/voice/command` 使用 `std_msgs/String` 发布 `go`，并保留原有方向和停止输出。此次未重新进行真人录音测试。
- 完整语义测试 **49/52 通过**；对照前次记录，原先通过的样例没有新增失败。剩余失败为“不要向后往前走”→`unknown`、“不要往前往后退”→`unknown`、“别停”→`stop`。
- 语音单元测试 **20/21 通过**；唯一失败仍是已有云端默认模型 `qwen-plus`/`qwen-flash` 断言差异，新增本地及云端模拟 `go` 输出测试均通过，未进行收费云端调用。
- 本次独立 ROS Master 和测试模型服务均已关闭。

记录：[新增语义与回归结果](.runtime/logs/go-semantic-suite.jsonl)、[ROS 联调结果](.runtime/logs/go-ros-results.json)、[单元测试日志](.runtime/logs/go-unit-voice.log)。

## 首次编译与启动验证记录

2026-10-20 在当前 Orin 设备上的实际结果：

| 检查 | 结果 |
| --- | --- |
| Catkin 两个功能包及自定义消息 | 编译成功，消息可导入 |
| llama-server | 编译成功，CUDA 识别到 Orin GPU；使用项目内共享库 |
| torchvision NMS | CPU、CUDA 均通过 |
| `.pt` 与现有 TensorRT 引擎 | 均通过连续两次空图推理及跟踪接口检查 |
| RealSense → 视觉节点 → ROS 输出 | 通过；历史验证收到 640×480 输入、结果图像、人体消息和 `/stop=0`（当前接口已迁移为 `/pose_stop=false`） |
| 挥手算法单元测试 | 13/13 通过 |
| 语音单元测试 | 17/18 通过；1 项已有云端默认模型断言不一致 |
| 启用 C270 麦克风并运行语音服务 | 通过；正常处理文字输入，未发生麦克风退出 |
| 通过 ROS 发送中文文字 | 6/6 通过：前进、左、右、后退、停止、未知 |
| 已有音频 → 转写 → 本地指令 | 2/4 通过；两条转写后的“不要向左往右走。”被模型输出为 `unknown` |
| 扩展语义测试 | 33/37 通过，具体失败语句见下文 |

**已知语义限制**：本次测试中，“不要向左往右走。”、“不要向后往前走”、“不要往前往后退”被输出为 `unknown`；“别停”被错误输出为 `stop`。使用时优先说清晰、直接的单个动作，如“我想往前走一下”“请停下”。此次保留现有语义算法，未修改提示词或默认模型。

语音单测的已有失败是 `test_cloud_auth_payload_no_health_or_local_parameters`：测试断言默认模型为 `qwen-plus`，实际核心类默认值为 `qwen-flash`。云端 launch 显式传入的默认值仍是 `qwen-plus`。本次没有更改这些默认值，也没有进行真实云端调用。

上述检查确认了编译、启动和消息链路。现场画面当时没有检出人体，**尚未验证真人挥手效果或真人语音准确率**；空图检查和样例测试不代表现场识别准确率。测试结束后，本次启动的服务已全部关闭。

详细记录：

- [构建日志](.runtime/logs/build.log)
- [姿态模型检查](.runtime/logs/model-results.json) 与 [真实相机联调](.runtime/logs/integration-pose-results.json)
- [语音联调与音频结果](.runtime/logs/integration-voice-results.json)
- [37 条语义测试逐条结果](.runtime/logs/semantic-suite.jsonl)
- [挥手单测日志](.runtime/logs/unit-wave.log) 与 [语音单测日志](.runtime/logs/unit-voice.log)

需要自行重新联调时，先关闭已运行的本项目服务，再执行下面命令。它会临时打开相机、麦克风和本地模型，使用独立 ROS Master，并在结束后关闭本次启动的进程。由于上述已知语义问题，当前完整联调会返回退出码 1，请结合逐条结果判断。

```bash
./project.sh ros yolo_ws/.voice_runtime/venv/bin/python scripts/verify_project.py
```
