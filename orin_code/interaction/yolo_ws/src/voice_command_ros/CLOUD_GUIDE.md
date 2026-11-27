# 百炼云端语义调用说明

更新时间：2026-10-13。程序已接入阿里云百炼的 OpenAI 兼容 Chat Completions 接口。语音采集、Silero 分句和 SenseVoice 转写仍在本机，只把转写文本、分类规则和示例发送到云端。ROS 话题不变；没有连接底盘控制。

## 1. 开通接口并选择模型

1. 登录阿里云百炼控制台，开通模型服务，确认可用额度和计费设置。
2. 选择调用地域和业务空间，在该空间创建 API Key，并确认账号有目标模型的调用权限。密钥与调用地址的地域需匹配，具体步骤见[官方 API Key 文档](https://www.alibabacloud.com/help/zh/model-studio/get-api-key)。
3. 本程序默认用 `qwen-plus` 演示，显式设置 `enable_thinking=false`，采用非流式文本分类。模型名称以你的控制台实际可调用列表为准；切换到其他模型前，确认它支持这些参数。可在验证后使用平台提供的固定版本模型 ID，以便重复测试。[官方文本生成接口](https://help.aliyun.com/zh/model-studio/text-generation)
4. 复制对应的 **OpenAI 兼容 Base URL**，不是网页聊天地址、DashScope 原生 `/api/v1` 地址或应用 ID。程序会自动追加 `/chat/completions`，不要自己重复追加。

程序默认北京兼容地址：

```text
https://dashscope.aliyuncs.com/compatible-mode/v1
```

新加坡地址为 `https://dashscope-intl.aliyuncs.com/compatible-mode/v1`。若控制台提供业务空间专属地址，优先使用该地址，例如北京 `https://你的业务空间ID.cn-beijing.maas.aliyuncs.com/compatible-mode/v1`。地址和空间归属以[官方 Base URL 总览](https://help.aliyun.com/zh/model-studio/base-url)为准。

## 2. 配置当前终端

不需要安装云端模型，也不需要安装 OpenAI SDK；程序使用 Python 标准库发送 HTTPS 请求。使用现有 `.voice_runtime/venv` 即可。

```bash
cd /home/nus/yolo_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash

# 在提示出现时粘贴密钥并回车；输入不显示，也不写进命令历史。
read -rsp '请输入百炼 API Key: ' DASHSCOPE_API_KEY
export DASHSCOPE_API_KEY
printf '\n'

# 下例是北京地域；如有空间专属地址，替换此处。
export DASHSCOPE_BASE_URL='https://dashscope.aliyuncs.com/compatible-mode/v1'
```

不要把密钥填进 Python 文件、launch 参数或聊天。当前方式仅对这个终端及其子进程生效；新开终端运行云端节点或测试脚本，需要重新配置。仅执行 `rostopic echo` 的终端不需要密钥。程序不自动读取 `.env`，也不保存密钥。

可以只检查是否设置成功，不打印密钥：

```bash
.voice_runtime/venv/bin/python -c 'import os; print("密钥已设置" if os.getenv("DASHSCOPE_API_KEY") else "密钥未设置")'
```

## 3. 先测试一条文本，不启动相机或 ROS

在完成上述配置的同一终端运行：

```bash
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py \
  --backend dashscope \
  --endpoint "$DASHSCOPE_BASE_URL" \
  --model qwen-plus \
  --text '前进'
```

这一步会实际调用云端，可能产生费用。它不需要麦克风、ROS Master、本地 llama-server 或加载 SenseVoice。

预期结果中的关键字段应为：

```json
{"text":"前进","command":"forward","semantic":{"status":"ok","finish_reason":"stop","raw_response":"forward"}}
```

真实结果还包括 `usage` 和 `seconds`。这是预期格式示例，不是已测得的云端结果。

再验证你的重点问题：

```bash
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --backend dashscope --endpoint "$DASHSCOPE_BASE_URL" --model qwen-plus --text '不要停车'
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --backend dashscope --endpoint "$DASHSCOPE_BASE_URL" --model qwen-plus --text '继续走'
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py --backend dashscope --endpoint "$DASHSCOPE_BASE_URL" --model qwen-plus --text '别再走了'
```

按目前七类别（含 `go`）、无历史状态的约定，分别预期 `unknown`、`unknown`、`stop`。独立的“走”“出发”指令预期输出 `go`；带方向的语句仍输出对应方向。云端模型也可能误判，不能跳过这些验收步骤。

批量测试包含普通方向、标点、否定、继续、转述和不支持的数值参数：

```bash
.voice_runtime/venv/bin/python src/voice_command_ros/scripts/voice_test.py \
  --backend dashscope --endpoint "$DASHSCOPE_BASE_URL" --model qwen-plus \
  --suite > .voice_runtime/logs/cloud_semantic_results.jsonl
```

退出码 0 表示全部符合预期，1 表示存在误判或运行异常。记录中 `expected/actual/passed` 用于对照，`semantic` 用于定位错误。部分输入会被本地参数规则拦截，不会发起云端调用。本文件编写时未执行付费云端验收。

## 4. 启动 C270 + 本地 ASR + 云端语义

先关闭原来的语音 launch，避免重复占用麦克风或同名 ROS 节点。然后在已配置密钥的终端运行：

```bash
roslaunch voice_command_ros voice_cloud.launch model:=qwen-plus
```

此 launch 会读取 `DASHSCOPE_BASE_URL`；未设置时使用北京默认地址。它自动关闭本地 llama-server，不需要额外指定 `start_llm:=false`。

需要显式传地址时：

```bash
roslaunch voice_command_ros voice_cloud.launch \
  endpoint:="$DASHSCOPE_BASE_URL" model:=qwen-plus
```

出现 `Voice ready` 表示节点和本地模块就绪，**不代表密钥、额度及云端模型已验证成功**。云端不检查本地 `/health` 接口，实际认证在首次请求时进行。因此建议先完成第 3 节的单句测试。

另开终端：

```bash
source /home/nus/yolo_ws/devel/setup.bash
rostopic echo /voice/result
```

也可以分别查看 `/voice/text` 和 `/voice/command`。说完一句后停顿约 0.6 秒等待 VAD 分句，之后才进行 ASR 和云端请求。

## 5. 不用麦克风测试 ROS

```bash
roslaunch voice_command_ros voice_cloud.launch microphone:=false
```

另一个已 source 工作区的终端：

```bash
rostopic pub -1 /voice/text_input std_msgs/String "data: '不要停车'"
rostopic echo /voice/result
```

建议先开 echo 再发送，以免错过非锁存消息。节点仍会加载本地 ASR，但不占用麦克风。

## 6. 参数与调用行为

| 参数 | 默认值 | 含义 |
|---|---|---|
| `model` | `qwen-plus` | 百炼模型名称 |
| `endpoint` | 环境变量或北京默认地址 | 以 `/v1` 结束的 HTTPS Base URL |
| `timeout` | `5.0` 秒 | HTTPS 网络操作超时 |
| `max_command_age` | `8.0` 秒 | 语句分句完成/文本接收后，允许发布的最大年龄 |
| `microphone` | `true` | 是否开启麦克风 |
| `audio_device` | `plughw:CARD=WEBCAM,DEV=0` | ALSA 录音设备 |

云端请求使用 `Authorization: Bearer ...`、`temperature=0`、`max_tokens=16`、`enable_thinking=false`、`stream=false`。不发送 llama.cpp 专用 `cache_prompt`。不自动重试或转回本地模型，避免延迟重放指令。网络超时是网络操作超时，不是严格的整次调用硬截止；ROS 节点还会在返回后检查 `max_command_age`，超龄结果不发布。

云端使用标准证书验证及环境代理配置，不跟随 HTTP 重定向。连接、认证、限流和服务异常会记录错误且不发布新运动指令；输出截断或不是单个合法标签会发布 `unknown`。`unknown` 不是 `stop`，也不自动恢复之前的运动。程序不保存控制状态，亦不直接写 `/stop` 或 `/cmd_vel`。

当前用户已修改的提示词/八条示例继续保留，本次接口接入没有把它们替换为另一套规则。换模型本身不保证解决否定误判。

## 7. 常见错误

| 现象 | 检查 |
|---|---|
| `Missing API key environment variable` | 在启动进程的同一个终端设置并 export 密钥 |
| HTTP 400 | 模型是否支持非思考和当前参数，是否使用正确文本接口 |
| HTTP 401/403 | 密钥、地域、业务空间和模型权限 |
| HTTP 404 | Base URL 路径或模型名称，不要重复 `/chat/completions` |
| HTTP 429 | 平台额度、账户状态与限流；本程序不自动重试 |
| HTTP 5xx / connection / timeout | 网络、代理或平台状态，先单句测试 |
| `network_timeout` | 网络操作超时；命令行可临时加 `--timeout 20` 排查，先不要增大机器人指令有效期 |
| `dns_error` | 检查网络、域名和代理配置 |
| `tls_certificate_error` / `tls_error` | 检查系统时间、语音 Python 环境的证书与代理；不要关闭证书验证 |
| `invalid_response_json` | 返回内容不是有效 JSON，检查是否用了错误接口或代理返回了其他内容 |
| `invalid_request` / `API key must contain only printable ASCII` | 请求尚未得到可解析响应；检查密钥是否混入中文、空格、`Bearer` 或提示文字。重新复制完整密钥，不要把密钥发到聊天 |
| `invalid_response_schema` | 收到 JSON，但不是 Chat Completions 的响应结构，检查服务地址 |
| `output_truncated` | 查看原始回复及结束原因，确认模型处于非思考模式 |
| `invalid_label` | 模型输出了额外文字或其他格式，本地已拒绝 |
| `model_unknown` | 模型完整输出 `unknown`，属于语义判断 |
| `Discarding stale voice result` | 网络/ASR耗时超出最大指令年龄，结果已丢弃 |

诊断信息见 `/voice/result`。HTTP/网络失败只写 ROS 错误日志，不发布 `/voice/command` 或新的 `/voice/result`。请求错误不会在日志中打印 API Key 或 HTTP 响应正文。

响应解析失败的异常还会包含 `http_status`、`content_type`、`content_encoding`、`response_bytes` 和 `body_kind`。例如 `body_kind=html` 说明收到了 HTML 页面，`empty` 表示空响应；不能仅凭这些信息认定是哪一个代理或服务器产生。请求头编码错误与响应 JSON 解析错误分开报告。命令行脚本的地址由 `--endpoint` 指定；如使用已配置的业务空间地址，传入 `--endpoint "$DASHSCOPE_BASE_URL"`，否则默认使用北京公共兼容地址。

## 8. 切回离线

关闭云端语音 launch 后运行：

```bash
roslaunch voice_command_ros voice.launch
```

默认仍为 `semantic_backend=local`，会自动启动本地模型；无需删除密钥或卸载任何依赖。默认离线模式不读取云端密钥，也不调用云端。

## 验证范围

2026-10-13：13 项单元测试通过，覆盖本地输出校验、云端请求格式/认证、缺少密钥、禁止重定向、HTTP 失败、超时、不重试、输出截断等。Python 语法和本地/云端 launch 节点列表检查通过。未读取用户密钥，未发送真实云端请求，不能据此宣称云端模型准确率、费用或延迟已验证。
