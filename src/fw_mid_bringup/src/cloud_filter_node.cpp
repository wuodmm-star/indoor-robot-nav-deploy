// FW-mid 点云过滤：CropBox（去车身）→ 高度带 + VoxelGrid → RadiusOutlierRemoval → 车身附近严格过滤。
// 算法、参数、输出话题 / 坐标系与原来"三个 pcl_ros 过滤节点串起来"的版本相同：
//   /rslidar_points_filtered = 原始点去掉车身盒里的点（全部字段原样，雷达原坐标系）            → STVL 清除
//   /rslidar_points_band     = 高度带 [band_min, band_max] 内、leaf 方块降采样（只 x/y/z，原坐标系）
//   /rslidar_points_scan     = band 再去孤立点 + 车身附近严格过滤（只 x/y/z，原坐标系）       → STVL 标记、/scan
//   near_filter = [2026-10-13 用户要求] 车身盒边缘外 near_zone_m 以内的点：near_radius_search 内（含自身）
//                 不足 near_min_neighbors 个就当噪声删掉；near_zone_m=0 时关闭
//
// 2026-10-27 降负载重写（用户："优化点云过滤"；原版 140 上占 0.60 个核 → 0.20，A/B 并行 250 帧三路输出与原版一致）：
//   原版每帧把 ~4.2 万点的全分辨率点云在 base_link / 雷达系之间来回变换 3 次（另有 2 次小的），每次连带
//   intensity/ring/timestamp 等全部字段在 ROS ⇄ PCL 格式间拷来拷去。外参是静态的，所以改成：
//   · 一次遍历原始字节：每点乘一次 4×4 外参得 base_link 坐标，判车身盒 / 高度带；
//     filtered 直接按原字节拷保留的点（原版"转过去再转回来"坐标不变，只多了浮点误差）
//   · VoxelGrid 仍用 PCL 原实现，但直接吃 base_link 下的 PointXYZ（降采样网格与原版
//     同样按输入点的包围盒对齐；邻域距离在刚体变换下不变 → 结果相同）
//   · near_filter 本来就在 base_link 判断，不再变换；最后只把降采样后的几千点变回雷达系发布
//   · 非有限点（NaN）在第一步就丢掉（原版 CropBox 也会丢，STVL inf_is_valid=false 也不用）
//   · 去孤立点 / 车身附近过滤的"半径内邻居数"：原版每点一次 KD 树半径搜索（band 降采样后仍有 ~1.7 万点）。
//     改成哈希网格计数（格子边长 = 半径，只查周围 27 格，数够门槛就停）——判据与半径搜索完全相同
//     （距离² ≤ 半径²、邻居数含自己，= 原版 RadiusOutlierRemoval<PCLPointCloud2>），只是快
//   · 每 60 s 打一行分段耗时（stats_period_s，0 = 不打）
//
// 2026-10-28 输入可换 + 兜底（机械臂自身过滤接进避障）：
//   input_topic（默认 /rslidar_points_init）= 主输入，bringup 里设成 /rslidar_points_self（self_filter 去掉臂后的点云）；
//   fallback_topic 非空时同时订阅它，主输入超过 fallback_timeout_s 没来就改用它（打 WARN），主输入一恢复就切回（打 INFO）。
//   这样 self_filter 挂了 / 没起，避障地图也不会变空。

// ---------------------------------------------------------------------------
// Implementation omitted in this public release (original: 350 lines).
// The design is described in the comment block above.
// ---------------------------------------------------------------------------
