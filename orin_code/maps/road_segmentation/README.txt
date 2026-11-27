离线道路级语义地图草稿

本项目从同一次建图的全地图、线/面特征地图以及 bag 图像和点云中提取车行道路，并以蓝色点云显示确认的道路表面。人车删除采用保守的多帧语义证据与静态结构保护。结果用于离线检查；未接入在线 localization、planner，也未完成在线导航验证。

工作区与运行约束
工作区：/home/paper/maps/road_segmentation
原始 bag 和 pcd2/ 地图只读。派生数据写 outputs/，临时文件和缓存写本目录的 .cache/；隔离依赖位于 .deps/，固定版本权重位于 .models/，已准备好，无需运行 pip。
不修改系统设置、外部配置或已有 Python 环境。运行时环境变量仅作用于本进程及子进程，所有写入均限制在本工作区。不要同时启动多个管线实例。

运行
先进入工作区，再执行：
  cd /home/paper/maps/road_segmentation
  python3 -B run_pipeline.py --stage all

导出完成后执行全量文件一致性核对：
  python3 -B verify_outputs.py
通过后保存 outputs/verification.json；该检查覆盖全部输出点和栅格，不代表语义精度或导航性能已经验收。

配置为 config.yaml；语义子进程使用配置中的现有 yolo Python。默认每 3 个关键帧抽取一次（frame_stride: 3），语义模型输入宽度为 1024（原 640×400 图像等比调整至 1024×640），概率和标签输出回原图尺寸。放大用于匹配模型尺度，不增加原始传感器细节。
管线串行处理，默认 CPU 2 线程、nice 19、空闲 I/O 优先级、约 50% 工作占空比，关闭 GPU 使用；资源繁忙时等待。这些限制不能证明在线定位规划满足实时性要求。耗时受机器负载影响，以实际日志为准。
按 Ctrl-C 可请求安全停止本管线；会在安全检查点退出并结束自己的语义子进程，不停止既有 ROS 程序。重新运行可复用有效缓存；被中断阶段可能需要重做当前批次。

分阶段运行
把 --stage all 替换为以下阶段名即可：
  sample：抽取代表帧、执行语义推理并生成检查图；可加 --sample-count 30。
  prepare：按配置抽帧，关联扫描中点与图像，保存正式 manifest 和提取缓存。
  infer：读取正式 manifest，补齐语义预测。
  fuse：将语义与几何证据融合到原地图。
  export：使用有效融合缓存或补算证据，导出点云与栅格产物。
通常按 prepare、infer、fuse、export 顺序运行，或直接使用 all。sample 使用独立样本清单，不能代替正式 prepare。提取缓存带输入/配置/位姿指纹；推理检查输入尺度，避免复用不同尺度的旧预测。

本次已生成的产物（实际统计见 outputs/RESULTS.txt 和 report.json）
  outputs/GlobalMap_road_blue.pcd：清理后的完整地图，道路纯蓝，其余保留点灰色。
  outputs/road_only.pcd：道路点云。
  outputs/removed_objects.pcd：删除候选的审查点云，红色显示。
  outputs/CornerMap_clean.pcd、outputs/SurfMap_clean.pcd：清理后的原线/面特征地图。
  outputs/labels.npz：原地图逐点标签、置信度及观测证据。
  outputs/road_grid.npz：道路栅格和几何诊断数组。
  outputs/drivable_area.pgm、outputs/drivable_area.yaml：通行区域栅格及其元信息。
  outputs/road_boundaries.json：确认道路栅格的局部边界。
  outputs/map_overview.png：全图检查图。
  outputs/report.json：实际点数、覆盖范围、跳过帧原因、验证结果与局限。
  outputs/config_used.yaml：导出时采用的配置。
  outputs/verification.json：全部点云及栅格的文件一致性检查结果。
  outputs/quality_review.json：道路连通性和保留局限的离线检查记录。

查看与解释
查看蓝色 PCD 时，点云查看器应选择 RGB 着色，而不是 intensity。原始 XYZ 和 intensity 沿用输入地图；颜色是新增显示属性。
labels.npz 的数组行号就是原始 pcd2/GlobalMap.pcd 的点索引，删除后 PCD 的行号不能直接当作原始索引。label 为 0=未知，1=已有观测但未确认道路，2=道路，3=按语义证据删除。
栅格 occupancy 为 -1=未知、0=确认道路、100=有证据禁止通行；PGM 对应灰度 205、254、0。未知区域不能当作 free，也不补造车辆遮挡后未观测到的地面。
坐标沿用原建图局部米制坐标系；栅格 origin 由原地图范围确定。original_map 只是离线坐标标识，未与在线 TF 对齐核验。边界表示道路表面范围，不提供已核验的车道方向、交通规则或规划拓扑。
当前交付已完成导出及全量文件一致性核对。最终使用 min_ground_points: 2，保持 0.20 米栅格和原有路沿/语义屏障。初始 min_ground_points: 3 的比较图、参数和统计保留在 outputs/baseline_020_min3/，该目录不包含完整初始点云。
道路仍有孔洞和断点，人车删除数量很少，尚未完成彻底去动态。实际输出点数、成功检查和覆盖缺口见 outputs/RESULTS.txt、report.json、quality_review.json；方法、局限和完整车道级 HDMAP 后续方案见 OFFLINE_METHOD.txt。重新运行后应以当次新生成的报告和核对结果为准。
