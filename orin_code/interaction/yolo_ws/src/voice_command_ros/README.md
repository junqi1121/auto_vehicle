# 中文语音 → ROS 指令（本地 / 百炼云端语义）

SenseVoiceSmall INT8（CPU）负责中文转写，默认由本地 Qwen3-4B-Instruct-2507 Q4_K_M（llama.cpp，GPU）负责意图分类，Silero VAD 自动分句。本地模型在工作区 `.voice_runtime/models`，Python 在 `.voice_runtime/venv`；默认离线模式不访问外部服务，也不修改 `yolo_ros`。

云端模式仅将文字发给百炼，不上传原始音频；自动跳过本地 llama-server。详细的开通、密钥、模型、地域、启动和测试说明见 [CLOUD_GUIDE.md](CLOUD_GUIDE.md)。先配置密钥并完成文本测试，再运行 `roslaunch voice_command_ros voice_cloud.launch`。云端真实调用尚未验证。

## 启动

```bash
cd /home/nus/yolo_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch voice_command_ros voice.launch
```

等待 `Voice ready` 后，对 C270 说“我想往前走一下”“往左边挪一点”“请停下”。说完停顿约 0.25 秒，程序才提交整句；最短有效语音时长为 0.15 秒。首次模型加载需等待。后台 CPU/GPU 同时运行 YOLO 时延迟需再次评估。

```bash
rostopic echo /voice/text
rostopic echo /voice/command
rostopic echo /voice/result
```

- `/voice/text`：`std_msgs/String`，实际转写文本。
- `/voice/command`：`std_msgs/String`，`left/right/forward/backward/go/stop/unknown`；每句一次，非锁存。
- `/voice/result`：`std_msgs/String`，JSON 包含文本、指令、分句结束后的处理时延和 `semantic` 诊断信息。
- `/voice/text_input`：`std_msgs/String`，直接输入中文文本来测试语义模块。

程序只发布语音事件，不发布 `/stop` 或 `/cmd_vel`。`unknown` 不是停止指令，表示不应执行该语句。提问、单纯否定方向、多个动作、精确距离/角度/时间/速度参数尚不支持。需要将语音和挥手输入交给独立控制节点统一处理，不能让两个节点竞争写最终停止状态。

“走”“出发”及带语气词的“走吧”“出发吧”作为无方向的开始行动指令输出 `go`。明确方向的“向前走”“往左走”继续输出 `forward`、`left`；“继续走”仍为 `unknown`。本地和云端共用该类别定义。修改后重启语音节点生效，无需重新编译模型服务。

## 分层测试

仅测试语义，关闭麦克风：

```bash
roslaunch voice_command_ros voice.launch microphone:=false
rostopic pub -1 /voice/text_input std_msgs/String "data: '不要向左，往右走'"
```

已启动模型服务时运行语义用例：

```bash
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --suite
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --text '我想往前走一下'
```

麦克风单独录音和文件测试（先关闭使用该麦克风的语音节点）：

```bash
arecord -D plughw:CARD=WEBCAM,DEV=0 -f S16_LE -r 16000 -c 1 -d 5 /tmp/voice_test.wav
aplay /tmp/voice_test.wav
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --wav /tmp/voice_test.wav
```

若设备被占用，关闭占用的录音程序或通过 `audio_device:=...` 指定 ALSA 设备；不要同时运行多个录音节点。若已有本机 llama-server，使用 `start_llm:=false`。CPU 测试使用 `gpu_layers:=0`，但处理可能较慢。

## 行为与限制

默认离线模式中 ASR 和语义模型均常驻。提示词和语义示例要求模型只输出一个英文类别词，本地最多生成 8 tokens，百炼非思考模式最多 16 tokens。程序只接受完整白名单词（允许首尾空白），不从解释、JSON、多词或截断回复中猜动作。拒绝的回复输出 `unknown`，在 ROS 警告及 `/voice/result` 中记录原因和原始回复。当前 llama.cpp b6500 的 grammar 采样器出现过空栈崩溃，因此不发送 `response_format` 或 `grammar` 参数。ASR 或模型服务连接失败时不发布运动指令。最多保留一条待处理语句，丢弃超过默认 8 秒的结果，防止旧动作积压；麦克风失败会关闭节点。停止也需要完整识别和语义解析，不能替代硬件急停。

`semantic.status`：`ok` 为有效指令；`model_unknown` 为模型明确返回未知；`output_truncated` 为生成未正常结束；`invalid_label` 为不是单个允许类别词；`input_rejected` 为输入为空、过长或包含不支持的数值参数。模型回复还会附带 `raw_response`、`finish_reason` 和 token 用量 `usage`，可用 `rostopic echo /voice/result` 查看。

明确的距离、角度、时长等数值参数会在调用模型前被拦截，例如“前进半米”输出 `unknown`。方向语义仍由 Qwen 判断。本机测试发现请求间复用 KV 缓存会出现连续误判，因此请求设置了 `cache_prompt=false`；每句会重新计算提示词。

模型启动脚本还设置 `GGML_CUDA_DISABLE_GRAPHS=1`，关闭 CUDA Graph 捕获/重放优化，以改善当前 JetPack/llama.cpp 组合的连续推理稳定性。仍使用 Orin GPU，不需要重新导出或下载模型。修改后重新运行 launch 即可。

模型运行依赖清单：`.voice_runtime/requirements.lock.txt`；llama.cpp 固定版本 `b6500`（CUDA 11.4，Orin sm_87）。Qwen GGUF 来自 `unsloth/Qwen3-4B-Instruct-2507-GGUF`，原始模型为 `Qwen/Qwen3-4B-Instruct-2507`；SenseVoice ONNX 和 Silero 来自 k2-fsa/sherpa-onnx 官方 release。

测试是否通过以实际生成的测试记录为准，不能仅凭启动日志判断语义识别质量。真人口音、噪声、距离和摄像头同时使用均需现场验证。

2026-10-12 的最新单词输出版本测试见 [TEST_REPORT.md](TEST_REPORT.md)。扩展语义用例 29/30 通过，“她说向右走”仍误判为 `right`，使 `--suite` 返回退出码 1；60 次连续请求、四条音频链路和 ROS 联调通过。不能把用例通过率当成现场准确率。
