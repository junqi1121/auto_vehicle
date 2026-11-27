# 安装与测试记录（2026-10-12）

## 2026-10-13：云端接口准备

新增 `dashscope` 语义后端和 `voice_cloud.launch`，ASR 仍为本地 SenseVoice；原有默认离线入口保留。本次 13 项单元测试通过，Python 语法检查、本地/云端 launch 节点列表及参数展开通过。覆盖云端认证请求构造、HTTPS 配置、缺少密钥、重定向拒绝、HTTP 异常、超时、不重试与非法输出。未读取用户密钥，未发送真实云端请求；云端模型调用权限、语义正确率和延迟尚未验证。当前用户修改的八条语义示例保留，以下历史准确率不代表当前云端版本的实测结果。详细操作见 [CLOUD_GUIDE.md](CLOUD_GUIDE.md)。

本机：Jetson AGX Orin，ROS Noetic，CUDA 11.4。模型和独立 Python 环境位于 `/home/nus/yolo_ws/.voice_runtime`，未改动 `yolo_ros` 环境。

## 最新：精简提示词与单词输出部署

已将模型输出从 JSON 改为单个白名单词，保留三条语义示例；`max_tokens` 从 32 降为 8。ROS 的 `/voice/command` 值和消息类型不变，`/voice/result` 新增 `semantic` 诊断信息，包含状态、原始回复、结束原因和 token 用量。非法或截断回复只返回 `unknown`，不会提取其中的方向词执行。模型、ASR、CUDA Graph 禁用和缓存禁用设置不变。

本轮实测：

- 单元测试 7/7，Python 语法检查通过。
- 连续请求 60/60 正确，无服务崩溃。
- 语义用例 29/30；用户现场日志中的“前进。”“后退。”“，向后退。”“往前走。”均正确。尚存“她说向右走”误判为 `right`，应为 `unknown`。回归程序仍以退出码 1 如实报告这一失败。
- 四条合成音频链路 4/4；ROS 完整启动、C270 开启和六条文本注入指令 6/6。未进行真人语音准确率测试。
- 简单输入约 230 个提示 tokens（之前约 570），正常输出 2 tokens（含结束 token）；ROS 文本指令本轮约 0.275–0.287 秒，前一版本同类测试约 0.75 秒。此为本机样本测量，非所有场景的性能保证。
- 仍有三条示例参与了提示调整，因此不能将回归通过率视为独立泛化评估。

最新日志 `.voice_runtime/logs/label_semantic.jsonl`、`label_stress.log`、`label_audio.log`、`label_ros.log`、`label_unit_tests.log`。测试进程已关闭，重新运行 `roslaunch voice_command_ros voice.launch` 生效。

以下为先前版本的历史记录，当前实现和结果以上述部署为准。

## 历史：grammar 崩溃规避与复测

用户运行时遇到 `Unexpected empty grammar stack after accepting piece: ?`，llama-server 因未处理的 C++ 异常退出，随后 ROS required 节点退出触发整体关闭。源码定位到 `llama-grammar.cpp` 的空栈异常路径，未将日志中的问号认定为原始语音内容。

当前修正：不再发送 `response_format`/`grammar`，避开服务端约束采样；仍严格解析 JSON 和命令白名单。截断或非法输出记录警告并返回 `unknown`，不会提取其中的方向词作为运动指令。保留原有语义提示。启动脚本设置 `GGML_CUDA_DISABLE_GRAPHS=1`，关闭 CUDA Graph 捕获/重放；仍使用 GPU。对照测试表明此配置下连续推理表现更稳定，但未确定底层 CUDA/模型实现的具体缺陷。没有修改或重新编译 llama.cpp。

最终代码的测试：

- 单元测试 6/6，覆盖非法 JSON、额外字段、非法命令和截断回复；语法检查通过。
- 60 次连续请求：60 个结果符合预期，0 次连接/解析异常，服务仍健康。
- 四条音频到指令链路 4/4 通过。
- 完整 ROS launch、C270 采音及六条文本注入话题测试通过。一次闲聊回复被截断，由校验层转为 `unknown`，服务保持运行；约 0.75–1.64 秒。
- 扩展语义回归 **20/22**。本轮“我想往前走一下”和“不要向后往前走”得到 `unknown`，预期 `forward`；前一句在独立 ROS 联调中正确，说明仍存在识别稳定性限制。`--suite` 仍返回退出码 1。无崩溃不等于语义完全可靠。

最新日志：`.voice_runtime/logs/grammar_fix_test.log`、`grammar_fix_results.json`、`grammar_fix_semantic.jsonl`、`grammar_fix_audio.log`、`grammar_fix_ros.log`。测试服务已关闭。以下章节是首次安装时的历史记录，最新结果以上述复测为准。

## 已安装

- SenseVoiceSmall INT8 ONNX：k2-fsa/sherpa-onnx 的 `sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17` release。
- Silero VAD：同一官方仓库的 `asr-models/silero_vad.onnx`。
- Qwen3-4B-Instruct-2507 Q4_K_M：`unsloth/Qwen3-4B-Instruct-2507-GGUF`。
- Qwen GGUF SHA256 已校验：`3605803b982cb64aead44f6c1b2ae36e3acdb41d8e46c8a94c6533bc4c67e597`。
- llama.cpp b6500，commit `a7a98e0fffed794396b3fbad4dcdbbc184963645`，本机编译 CUDA sm_87，运行确认识别 Orin。
- sherpa-onnx 1.12.26、NumPy 1.24.4 等，完整清单 `.voice_runtime/requirements.lock.txt`。

模型服务监听 `127.0.0.1:18080`。加载本地模型推理，不依赖外网服务。

## 实测结果

| 项目 | 结果 |
|---|---|
| catkin 构建、Python 语法 | 通过 |
| 语音模块单元测试 | 5/5 通过 |
| 原有挥手算法测试 | 9/9 通过 |
| C270 录音 | 单声道 16 kHz 录音成功，存在非零音频信号 |
| Silero 分句 | 成功提取合成中文语音段 |
| SenseVoice 中文参考录音 | 输出“开放时间早上9点至下午5点。” |
| 文本语义测试 | 21/22 通过，其中显式运动参数由前置规则拒绝 |
| 四条音频→ASR→语义链路 | 4/4 通过：前进、否定后向右、停止，以及 VAD 切出的向右音频 |
| 完整 ROS launch + C270 | 自动加载 GPU 模型、开启麦克风、六条文本输入对应话题结果全部正确；正常关闭 |

ROS 联调使用独立测试 master（11321 端口），实际经过 `/voice/text_input` → `/voice/command`，包括 `forward/left/right/backward/stop/unknown`。联调期间开启了 C270 采音，但指令由文本注入；未验证真人对麦克风说六条指令的准确率。测试进程已关闭。

本轮短录音的 ASR 推理约 0.08–0.37 秒；四条完整音频链路约 0.86–0.97 秒，不含模型加载和等候说完的分句时间。ROS 文本指令约 0.72–0.84 秒。实时麦克风另需约 0.6 秒静音确认句子结束。不是 YOLO 并发下的性能保证。

## 已知限制与修正

- 文本“不要向后往前走”预期 `forward`，实测 `unknown`，仍保留在回归用例中。因此 `voice_test.py --suite` 目前返回 1。无标点的否定句仍可能需要重说成清晰单动作句子。
- espeak 合成音“向左走”误转写成“想左手”，“停止”误转写成“兼职”；较长的“请你停下来，不要再走了”能正确转写。合成音测试不能代替真人口音与噪声测试。
- 请求间复用提示词缓存时出现连续误判；关闭 `cache_prompt` 后重新测试，基础动作恢复正确。没有认定底层具体缺陷原因。
- 增加口语示例与明确数值参数拦截。新增的四条音频测试包含已用于调整提示词的表达，不能作为独立泛化准确率。
- 发布的是语音事件，不连接底盘，也不写原有 `/stop`。控制接入需要独立仲裁。

## 详细日志

位于 `.voice_runtime/logs/`：

- `asr_results.json`：包含成功和误转写的完整结果。
- `semantic_results.jsonl`：22 条文本语义用例结果。
- `audio_intent_results.json`：四条音频链路结果。
- `ros_results.json`、`test_roslaunch.log`：ROS 话题与完整启动记录。
- `qwen_download.log`、`build.log`：下载校验与编译记录。
