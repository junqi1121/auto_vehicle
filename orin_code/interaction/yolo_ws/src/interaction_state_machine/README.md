# 交互状态机

此包包含交互状态机、站点检测和限速三个节点。状态机接收四个事件并发布状态数字；`station_handling` 根据 TF 定位自动生成入站信号；`speed_limit` 综合障碍物状态和交互状态，向原始路径跟踪节点提供速度上限。

## 输入和输出

| 方向 | 话题 | 消息类型 | 含义 |
|---|---|---|---|
| 输入 | `/enter_station` | `std_msgs/Bool` | `station_handling` 自动发布的入站信号 |
| 输入 | `/voice_stop` | `std_msgs/Bool` | 语音停止事件 |
| 输入 | `/pose_stop` | `std_msgs/Bool` | `yolo_pose_node.py` 发布的挥手停止信号 |
| 输入 | `/voice_go` | `std_msgs/Bool` | 语音出发事件 |
| 输入 | `/voice/command` | `std_msgs/String` | `"go"` 等效于 `/voice_go=true`，`"stop"` 等效于 `/voice_stop=true` |
| 输出 | `/interaction/state` | `std_msgs/Int32` | `0` 正常、`1` 减速、`2` 停止 |

启动时发布 `0`，之后仅在状态变化时发布。输出会保留最新值（ROS latch），后加入的订阅者也能立即收到当前状态。节点重启后重新从 `0` 开始。

## 转换规则

| 当前状态 | 事件 | 新状态 |
|---|---|---|
| 0 | `/enter_station` 从 false 变为 true | 1 |
| 1 | `/enter_station=false` | 0 |
| 1 | `/voice_stop=true` 或 `/pose_stop=true` | 2 |
| 2 | `/voice_go=true` | 0 |

初始入站信号视为 false，所以首次收到 true 可进入状态 1。所有状态下都会记录最近一次入站信号。出发恢复到 0 后，若入站信号仍为 true，不会立刻重新进入 1；必须收到新的 false、true 序列。

其他输入保持状态不变。停止事件在状态 0 无效；出发事件在状态 0、1 无效。停止和出发消息的 false 不触发转换。每条 true 消息视为一次事件，无效事件不保存到以后执行。多个话题接近同时到达时，按回调取得锁的顺序逐条处理，每条输入最多转换一次状态。

入站事件已由 `station_handling` 提供。状态机直接订阅已有 `/voice/command`：`"go"` 作为一次 `voice_go=true` 事件，`"stop"` 作为一次 `voice_stop=true` 事件，其他字符串忽略。保留 `/voice_go`、`/voice_stop` Bool 接口；两种输入采用相同转换规则，不额外转发或重复发布 Bool 事件。`"stop"` 仅在状态 1 转为 2，`"go"` 仅在状态 2 转为 0；状态 0 收到 `"stop"` 仍保持 0。姿态输入已与 `yolo_pose_node.py` 的 `/pose_stop`（`std_msgs/Bool`）直接连接；检测到挥手为 true，连续 10 秒无新挥手后恢复 false。限速通过 `/speed_limit` 提供给路径跟踪节点，不直接向底盘发布控制命令。

## Speed limits and the original path tracker

The `speed_limit` node subscribes to `/collision_data` (`std_msgs/Int16`), `/interaction/state` (`std_msgs/Int32`) and `/replan_manager/replan_active` (`std_msgs/Bool`). It publishes `/speed_limit` (`std_msgs/Float32`) in **metres per second**, at 10 Hz and immediately when the combined limit changes. The output is latched for new subscribers.

| Input | 3.5 m/s | 1.75 m/s | 0 m/s |
|---|---|---|---|
| `/collision_data` | 7 | 3 | 0 or 1 |
| `/interaction/state` | 0 | 1 | 2 |

The output is the **lower** of the two requested limits. Neither source can release a stop requested by the other source. Until both inputs have arrived, the output is 0. Unsupported input states also request 0; a later recognized input can restore its mapped limit. Latest values are retained between updates; there is no message-expiry timeout.

The original tracker in `/home/paper/planner_ws/src/path_tracker` subscribes to `/speed_limit`. It keeps its configured maximum and curve-based planning, then applies:

```text
speed_limit = min(collision_limit, interaction_limit, 1.75 if replan_active else infinity)
effective_max = min(configured_max_speed, speed_limit)
target_speed  = min(original_planned_speed, effective_max)
```

The cap is applied after the existing minimum-speed calculation, so a zero cap overrides `min_speed: 0.5`. The original negative endpoint/braking target is preserved. The tracker starts with a zero cap until its first limit message. Negative or nonfinite limit messages are treated as zero. Stop/release transitions reset PID history, and zero limits suppress positive throttle while preserving braking.

The original tracker still uses `map → front_link`; station detection uses `map → base_link`. This change does not change either frame or the existing `hl_ctrl_mux` obstacle braking/slowdown. The speed limit is a target-speed ceiling, not a guarantee that physical vehicle speed changes instantaneously. `/path_tracker/target_speed` remains the tracker's monitoring output and rounds to one decimal place: a 1.75 m/s target is displayed there as 1.8, while `/speed_limit` and the internal cap retain 1.75.

No local copy of `path_tracker` is required. Its original launch file remains:

```text
/home/paper/planner_ws/src/path_tracker/launch/path_tracking.launch
```

The launch exposes `speed_limit_topic` (default `/speed_limit`) and passes it to the tracker's private parameter of the same name.

## 站点检测与 YAML 配置

`station_handling` 使用 TF 中 **`map → base_link`** 的平移量 `(x, y)` 判断位置。默认以 10 Hz 发布 `/enter_station`：在任意一个站点矩形内为 true，在所有站点外为 false。输出保留最新值，方便后加入的订阅者读取。

站点保存在 `config/stations.yaml` 中，单位为米：

| 站点 | start | end | 总宽度 |
|---|---|---|---|
| station1 | `[-34.518, -121.319]` | `[-29.778, -153.40]` | 2 m |
| station2 | `[-115.731, -151.860]` | `[-124.486, -117.024]` | 2 m |
| station3 | `[-90.054, 93.313]` | `[-82.950, 67.689]` | 2 m |

每个矩形沿 start 到 end 的方向旋转；start、end 是两条短边的中心。`width: 2.0` 表示中心线两侧各 1 m，长度正好从 start 到 end，不向前后延伸；四条边和角点都算站内。不要求车辆按 start 到 end 的方向行驶，车辆朝向不影响判断。

可直接编辑 YAML 中的 start、end、width，或增删站点。修改后重启 launch 生效。该文件还可配置 `map_frame`、`robot_frame`、`publish_rate` 和等待 TF 的 `transform_timeout`。没有有效 TF 时会提示等待，不发布新的站点判定，也不会把缺少定位当作出站；如之前已有判定，保留最近一次值。

`station_handling` 同时发布 `/interaction/station_markers`（`visualization_msgs/MarkerArray`），按当前 YAML 中的坐标和宽度绘制各站点的红色矩形轮廓，无填充。线宽为 0.1 m，高度为地图平面上方 0.05 m。该输出保留最新值，不依赖车辆 TF；在 RViz 中将 **Fixed Frame** 设为 `map`（或 YAML 的 `map_frame`），添加 **MarkerArray**，将话题设为 `/interaction/station_markers` 即可。通过 `~/6_interaction.bash` 启动时也会自动发布；修改 YAML 或更新节点代码后，重启 launch 生效。

## 编译和启动

以下命令都在项目根目录执行：

```bash
cd /home/paper/interaction
./project.sh ros catkin_make -C /home/paper/interaction/yolo_ws -DPYTHON_EXECUTABLE=/usr/bin/python3 -j2
./project.sh ros roslaunch interaction_state_machine state_machine.launch
```

同一个 launch 默认同时启动 `interaction_state_machine`、`station_handling` 和 `speed_limit`。定位系统需要提供 `map → base_link` TF；此 launch 不启动定位系统本身。`speed_limit` 还需要规划系统发布 `/collision_data`，否则保持 0 m/s。

修改原始 tracker 后，只需重新编译该目标；构建日志仍放在当前项目内：

```bash
./project.sh ros bash -c 'set -o pipefail; export PATH=/usr/bin:/bin:$PATH; cmake --build /home/paper/planner_ws/build --target path_tracker_node -- -j2 2>&1 | tee "$PROJECT_STATE/logs/path-tracker-speed-limit-build.log"'
```

然后重新启动现有规划 launch。如果单独启动用户指定的 tracker launch，可在另一个终端使用：

```bash
cd /home/paper/interaction
./project.sh ros bash -c 'source /home/paper/planner_ws/devel/setup.bash; exec roslaunch /home/paper/planner_ws/src/path_tracker/launch/path_tracking.launch'
```

该 tracker launch 本身不启动障碍物检测；完整规划系统仍由现有 `5_planning.bash` 启动。已在完整规划系统运行 tracker 时，重启该系统即可。两个工作区需要连接同一个 ROS Master。

在另一个终端查看状态：

```bash
cd /home/paper/interaction
./project.sh ros rostopic echo /interaction/state
# 查看自动入站信号（需要有效 TF）
./project.sh ros rostopic echo /enter_station
# 查看合并后的速度上限，单位 m/s
./project.sh ros rostopic echo /speed_limit
# 查看 tracker 应用限速后的目标速度
./project.sh ros rostopic echo /path_tracker/target_speed
```

如需使用另一个站点配置文件：

```bash
./project.sh ros roslaunch interaction_state_machine state_machine.launch station_config:=/home/paper/interaction/yolo_ws/src/interaction_state_machine/config/stations.yaml
```

## 手动发送事件

手动测试时，先按 `Ctrl+C` 停止上面启动的节点，然后只启动状态机，避免自动入站信号与手动信号同时发布：

```bash
./project.sh ros roslaunch interaction_state_machine state_machine.launch start_station_handling:=false start_speed_limit:=false
```

保持节点运行，在另一个终端逐条执行。下面依次得到 `1 → 2 → 0 → 1 → 2 → 0`：

```bash
cd /home/paper/interaction

# 入站：0 → 1
./project.sh ros rostopic pub -1 /enter_station std_msgs/Bool 'data: true'
# 语音停止：1 → 2
./project.sh ros rostopic pub -1 /voice_stop std_msgs/Bool 'data: true'
# 语音出发：2 → 0；入站信号仍为 true，保持 0
./project.sh ros rostopic pub -1 /voice_go std_msgs/Bool 'data: true'
# 新的入站信号：0 → 1
./project.sh ros rostopic pub -1 /enter_station std_msgs/Bool 'data: false'
./project.sh ros rostopic pub -1 /enter_station std_msgs/Bool 'data: true'
# 姿态停止：1 → 2
./project.sh ros rostopic pub -1 /pose_stop std_msgs/Bool 'data: true'
# 再次出发：2 → 0
./project.sh ros rostopic pub -1 /voice_go std_msgs/Bool 'data: true'
```

在状态 1 时发送 `/enter_station=false` 也会恢复到状态 0。退出时在启动节点和查看状态的终端分别按 `Ctrl+C`。

在已入站、状态为 1 时，也可直接使用语音命令话题依次停止、出发：

```bash
./project.sh ros rostopic pub -1 /voice/command std_msgs/String 'data: "stop"'
./project.sh ros rostopic pub -1 /voice/command std_msgs/String 'data: "go"'
```

正常启动语音识别后，识别节点向同一个 `/voice/command` 话题发布结果，状态机即可接收。

## 测试

```bash
cd /home/paper/interaction
./project.sh ros catkin_make -C /home/paper/interaction/yolo_ws run_tests_interaction_state_machine -j2
./project.sh ros catkin_test_results /home/paper/interaction/yolo_ws/build/test_results/interaction_state_machine
```

测试包含状态转换、旋转矩形边界、YAML 坐标和全部 12 种限速输入组合的单元测试，以及使用独立 ROS Master 的真实节点话题测试。站点集成测试通过模拟 `map → base_link` TF 检查三个站点的进入、侧向离开、越过终点，以及自动入站与停止、出发的状态联动。

限速集成测试检查初始等待、输入冲突、状态恢复、周期发布和 latch。Tracker 集成测试执行 `/home/paper/planner_ws/devel/lib/path_tracker/path_tracker_node`，需要先按上面的命令编译；测试使用模拟 TF、里程计和路径，并把控制输出重映射到 `/speed_limit_test/*`，不启动完整规划、识别或底盘节点。测试覆盖 3.5/1.75/0 上限、低于 minimum 的上限、配置最大值、弯道低速、终点制动、非法数值和停止后恢复。通过 `project.sh` 运行时，日志、缓存、临时文件均写入当前项目内；原始 tracker 的构建产物更新在其原工作区中。

## Replanning activity ceiling

`/replan_manager/replan_active` is a latched 5 Hz Bool heartbeat. It is true
only when the tracker reports `path_source=1`, the vehicle is in autonomous
mode, and the manager is WAITING or REPLAN. Shadow preview generation alone
does not activate the 1.75 m/s ceiling. A held commitment remains in that
phase; the collision/interaction stop still takes priority through the minimum.
A successful handback publishes false and restores the remaining source limit.
The cap never raises a lower curve limit, configured maximum or stop.

The optional signal defaults to inactive if no manager is present, preserving
the original two-input operation. Once an activity message arrives, its last
value is retained during silence; losing the manager must not silently lift an
active cap. Tracker/collision watchdogs independently stop on lost/invalid
manager paths. Restart `6_interaction.bash` to reload this Python speed-limit
node after updating, and restart `5_planning.bash` for the manager/tracker.

In RViz keep the existing Marker `/ego_box`; no additional vehicle box is
published. It turns green on fresh active replanning when the collision state
allows movement; stop/fault codes 0/1 take priority and remain red. Without
active replanning, the original blue-clear/yellow-slow/grey-unknown colours
remain. `/replan_manager/ego_box` and its separate labels are removed.
Replanning activity still requires actual manager selection and autonomous
mode, not merely a running rollout preview. The 1.75 m/s cap is unchanged.
