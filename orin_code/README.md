# Orin 车端代码与标定

本目录按 Orin 上 /home/paper 的工作区布局整理。launch 和配置文件保留车端路径。工作区各自使用 ROS Noetic 的 Catkin 环境编译，传感器、定位、规划和交互之间通过 ROS 话题连接。

| 模块 | 入口与实现 |
| --- | --- |
| 建图 | [LIO-SAM 启动文件](lio_sam/src/LIO-SAM/launch/run.launch)、[FAST-LIO 建图配置与入口](localization_ws/src/FAST_LIO/launch/) |
| 里程计与定位地图 | [里程计节点](launch/3_odom.launch)、[定位与分割地图发布](launch/4_localization.launch)、[Orin 上的 FAST-LIO 定位源码](fast_lio_localization_v2/src/FAST_LIO_LOCALIZATION-ROS-NOETIC/) |
| 离线道路分割 | [方法说明](maps/road_segmentation/OFFLINE_METHOD.txt)、[分阶段运行方法](maps/road_segmentation/README.txt)、[管线入口](maps/road_segmentation/run_pipeline.py)、[道路边界说明](maps/road_segmentation/ROAD_BOUNDARY.txt) |
| 局部规划 | [整车规划入口](launch/5_planning.launch)、[双雷达地面分类](local_planner_ws/src/patchworkpp/)、[非地面障碍栅格](planner_ws/src/karcher_local_planner/src/nonground_obstacle_grid.cpp)、[候选轨迹生成](planner_ws/src/karcher_local_planner/src/rollout_replanner.cpp)、[重规划管理](planner_ws/src/karcher_local_planner/src/replan_manager.cpp)、[碰撞检测](planner_ws/src/karcher_local_planner/src/collision_detector.cpp)、[路径跟踪](planner_ws/src/path_tracker/src/path_tracker_node.cpp) |
| 交互 | [整车启动入口](launch/6_interaction.launch)、[语音及挥手识别](interaction/README.md)、[站点与状态机](interaction/yolo_ws/src/interaction_state_machine/) |
| 感知 | [检测跟踪入口](launch/7_detection_tracking.launch)、[CenterPoint 与跟踪节点](detection_tracking/ws/src/) |

## 道路分割如何接入规划

离线管线按时间将图像、激光扫描与位姿配对，补偿扫描运动，用雷达到相机的外参将点投影至图像。SegFormer-B0 输出逐像素语义概率。管线通过可见性和深度一致性检查，把多帧观测融合回地图点，再用路面高度和邻域几何约束清理路面并提取边界。阶段参数在 [config.yaml](maps/road_segmentation/config.yaml)，模型版本及权重校验值在 [provenance.json](maps/road_segmentation/.models/segformer_b0_cityscapes/provenance.json)。

定位 launch 发布定位点云、分割地图和道路边界。规划 launch 加载平滑后的参考轨迹，默认启用双雷达障碍栅格、候选轨迹和重规划管理器。仓库包含这两个 launch 默认引用的四份点云和参考轨迹。重新执行离线分割还需要车端原始 bag、pcd2 下的输入点云和语义模型权重。交互及检测推理依赖车端的姿态、语音、CenterPoint 模型和 Jetson 运行库。

## 车端标定位置

- 在线传感器与车体坐标关系见 [tf.launch](launch/tf.launch)。离线道路分割的相机内参、畸变及雷达到相机变换单独保存在 [config.yaml](maps/road_segmentation/config.yaml)。车端将这组离线外参标记为历史标定，经定性投影检查。
- 转向输出偏置见 [hardware_calibration.yaml](auto_vehicle/src/vehicle_hardware_calibration/config/hardware_calibration.yaml)。路径跟踪器通过 [path_tracking.launch](planner_ws/src/path_tracker/launch/path_tracking.launch) 加载 [油门映射](planner_ws/src/path_tracker/cfg/throttle_map.yaml)。标定采集工具及实测分析分别见 [vehicle_throttle_calibration](interaction/yolo_ws/src/vehicle_throttle_calibration/) 和 [分析目录](interaction/analysis/)。
- Helios、E1 及其融合参数见 [Patchwork++ 配置](local_planner_ws/src/patchworkpp/config/)。交互使用的站点坐标和宽度见 [stations.yaml](interaction/yolo_ws/src/interaction_state_machine/config/stations.yaml)。车端原有 test_stations.py 对三个站点仍使用另一组预期坐标和宽度，按当前车端配置执行会出现三处断言失败。
