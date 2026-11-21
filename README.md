# MSFSLAM

MSFSLAM 中 MSF 为 Multi-Sensor Fusion（多传感器融合）首字母，SLAM 指同时定位与建图。名字表达多传感器协作的方向，也为后续三维重建保留空间，不绑定某一种滤波器或优化方法。

Ubuntu 24.04 / ROS 2 Jazzy / C++17。一个 ROS 2 工程，SDK 位于 `src/sdk`，作为内部 CMake 子目录，不依赖 ROS。

## 目录

```text
MSFSLAM/
├── CMakeLists.txt
├── package.xml
├── src/
│   ├── main.cpp、msf_node.cpp  # ROS 节点与回调
│   └── sdk/             # 不依赖 ROS 的 SDK 实现
├── third_party/         # Rerun SDK、Arrow/xsimd/mimalloc 离线源码和构建入口
├── include/             # ROS 消息到 SDK 数据结构的转换
├── config/、launch/     # YAML 配置与 ROS 2 启动文件
├── scripts/             # 构建、环境加载、依赖安装
└── build/               # 自动生成，已忽略，可整体删除后重新构建
```

ROS 消息在节点和 `include/adapter.hpp` 中转换为独立 SDK 数据。默认运行 NavINST Urban01：KVH IMU、OBD 前向速度、OAK 相机、VLP-16、GPSFix 和后处理真值。初始化使用 GNSS 定位/速度与同步 IMU，ESKF 随后融合 IMU、GNSS 水平位置/高程、轮速与可选的车辆非完整约束，支持观测时间对齐、迟到观测回滚和位姿/RPY 对照显示。GNSS、相机和点云已接通输入接口；真值仅用于 SDK 位姿可视化对照。

## 构建与运行

在项目根目录中（ROS 2 包名为 `msfslam`）：

```zsh
bash scripts/install-deps-ubuntu24.sh  # 首次安装依赖时执行，需要 sudo
bash scripts/build.sh
bash scripts/run.sh      # 终端一：启动节点
# 另一个终端：
bash scripts/play_bag.sh # 默认回放 ../datasets/NavINST_Urban01_ros2
```

两个脚本自动加载 ROS 环境；播包使用原生 `ros2 bag play --clock`，无需 Python 包装或桥接进程。
可用 `bash scripts/play_bag.sh /path/to/ros2_bag --rate 2.0` 指定其他包及倍速。
节点打印 `[READY]` 时订阅已创建；每路第一次收到消息会打印 `[RX]` 和话题名。
每 5 秒的 `[STATUS]` 显示各路最近接收距今的秒数、IMU 数据进度，以及 ESKF 当前时间和相对 IMU 的延迟。
计时使用墙钟，暂停或尚未播包时也会提示“未收到”或数据多久没有更新；收到消息与滤波接受消息分别判断，无效消息仍会给出丢弃警告。
需要关闭这些周期提示可用 `bash scripts/run.sh status_period_s:=0`；首次收数提示仍保留。
需要手动运行 ROS 命令时，bash 使用 `source scripts/env.sh`，zsh 使用 `source scripts/env.zsh`。
编译按 CPU/内存自动选择并行度（最多 8 路），可使用 `BUILD_JOBS=4 bash scripts/build.sh` 调整。

应用生成内容位于 `build/`，第三方独立构建缓存位于 `.cache/dependencies/`：

- `build/msfslam`：应用编译产物和 `compile_commands.json`。
- `build/install`：ROS 2 运行目录，包含节点、共享库、配置和环境脚本。
- `build/log`：构建日志。

`build/install` 是运行所需的生成目录；删除 `build/` 后，重新构建再启动即可。
环境脚本统一加载 ROS、项目环境和 `config/fastdds-wsl.xml`。该 XML 使用本机 WSL
回环接口地址 `10.255.255.254` 做 DDS 单播发现；在其他机器运行时应调整网络配置。
ROS domain 沿用终端的 `ROS_DOMAIN_ID`，两个终端应保持一致。

默认配置为 `config/localization.yaml`（NavINST Urban01）；`config/navinst_indoor.yaml` 用于 Indoor01，
`config/m3dgr.yaml` 保留原 M3DGR 配置。两套 NavINST ROS2 包位于 `/home/wq/Project/slam/datasets/`。
详见下方 NavINST 小节。

## NavINST 数据接入与验证

依据 [官方平台](https://navinst.github.io/platform/)、[官方消息与分包工具](https://github.com/NavInst/dataset)、
[论文 III-B/III-C](https://arxiv.org/html/2502.13863v1) 和下载数据中的 `CalibrationData/ROS/setup_tf_1.launch`。
Urban01 / Indoor01 均使用 setup 1；setup 2 针对 Urban05/06、Indoor04/05，不能混用。

| 输入 | Urban01 | Indoor01 |
|---|---|---|
| IMU | `/novatel/imu`，KVH1750，200 Hz、SI | 同话题，EPSON，125 Hz、SI |
| 速度 | `/obd2/speed`，OBD，`kph / 3.6 -> m/s` | 同左 |
| 图像 | `/oak/image_raw_color/compressed` | 同左，图像在序列开始约 107 秒后才出现 |
| 点云 | `/velodyne/lidar/points`，点字段 `time` 为秒 | 同左 |
| GNSS | `/novatel/gps`，保留 GPSFix 的速度、协方差、95% 精度、状态与卫星数 | 无 GNSS 包，关闭订阅 |
| 真值 | `/novatel/reference/postprocessed/inspva`，50 Hz，LLA + ENU 速度 + 角度 | `/LMR/filtered/pose_with_euler`，50 Hz，地图 XYZ + 角度，无速度 |

转换器同时保留 Xsens/Livox IMU、Xsens GNSS、OAK CameraInfo、Livox 点云和四路 Smartmicro 点云。
未选择的 ZED 图像、扩展真值统计和其他数据仍保留在原 ROS1 包。当前节点选用表中的传感器；
保留某话题不表示已建立相应观测模型。ROS2 包共用原话题名，自定义消息更名为本包的
`ObdSpeed`、`NavinstGpsFix`、`NavinstReference`，运行时无需 ROS1 bridge。
转换只进行选题、序列化及字段展开，不改原测量值、角度、单位、ROS header 时间或记录时间。
Urban 真值的 GPS week/millisecond 也被保存，SDK 使用官方已对应到传感器时轴的 ROS header，
不再次套用 M3DGR 的 -18 秒修正。

两套默认外参都满足 `p_imu = R * p_sensor + t`。ROS TF 的 parent/child 记录是 `T_parent_child`，
其数值将 child 坐标变换到 parent，不能因箭头标题再求一次逆。Urban 的参考是 KVH：
原始 RFU 标定：相机 `Rx(-90°), t=[0,0.364263,0.0044]`，VLP-16 `Rz(90°), t=[0,0,0.21941]`；
天线杆臂 `[0,-0.288,0.1]`。Indoor 使用 `T_kvh_epson^-1 * T_kvh_sensor`，
EPSON 平移为 `[0.278,-0.011,-0.015]`。文件中的 map -> IMU 显示变换不并入传感器外参。
切换到其他 IMU 必须同时重算全部外参、前向轴和噪声；Livox HAP 的加速度还需要乘 9.8。

算法统一使用前左上 **FLU**：X 前、Y 左、Z 上。原始 `/novatel/imu` 是 RFU（X 右、Y 前、Z 上），
`imu_to_body.rotation = [[0,1,0],[-1,0,0],[0,0,1]]` 将加速度和角速度都转换为 `[y,-x,z]`。
YAML 中其余外参仍是厂家原始 RFU 标定值；加载器对相机、点云、GNSS 杆臂和参考坐标变换统一
左乘 `imu_to_body`，仅做一次。不得手工旋转 YAML 中其他标定后再保留这层转换。
转换后 VLP-16 -> body 的旋转为单位阵、平移 `[0,0,0.21941]`；OAK 光轴 Z 映射到 body X，
OAK 平移为 `[0.364263,0,0.0044]`。Indoor 先换到 EPSON 原点，再做相同的 FLU 轴旋转。
`imu_to_body` 只允许旋转，不能平移 IMU 原点而忽略角运动引起的加速度。

**单位核验**：IMU 比力为 m/s²，陀螺为 rad/s，不额外乘 π/180；INS 的原始角度为度，
只在 `adapter::ToReference` 中转弧度，显示 RPY 时再转成度。ESKF 姿态误差始终为 rad，
姿态误差协方差为 rad²。对前三分钟进行独立比对，IMU Z 角速度积分约 -1.148 rad，
INS 航向变化约 -1.154 rad；相邻 INS 姿态差分与 IMU Z 角速度的回归比例约 0.999，
不支持存在 57.3 倍单位错误。RPY yaw 显示采用连续展开，不能把 ±180° 边界当作瞬时角速度。

启用激光时使用 IMU、激光和 GNSS 联合初始化，关闭激光时使用运动 GNSS 初始化。
`LocFrontEnd` 持有 `Initializer`，`GnssProcessor` 构造观测，初始化器用 GNSS 和 IMU 准备初值并在后台求解滑窗。
静止 GNSS 固定地理原点，IMU 提供倾角和零偏种子。运动 GNSS 提供航向和速度信息，初始化器在优化和历史回放通过后交接正式位姿和地图。
`Observation` 只携带测量及线性化模型，不包含初始化函数。INS 参考不进入初始化或滤波链路。

联合初始化优先使用 GPSFix 速度提供航向初值，速度缺失时使用合格直行区间的位置差分。运动航向初始化时假设车辆前进且侧滑较小。
`gnss_initialization` 控制初始化条件及先验：

```yaml
gnss_initialization:
  min_speed_mps: 1.0
  max_angular_speed_rad_s: 0.35
  position_std_m: [3.0, 3.0, 5.0]
  velocity_std_mps: [0.5, 0.5, 0.5]
  roll_pitch_std_rad: 0.1
  gyro_bias_std: 0.001
  accel_bias_std: 0.1
  allowed_statuses: [SINGLE, PSRDIFF, PPP, RTK_FLOAT, RTK_INTEGER, OK, GOOD]
  max_position_std_m: [5.0, 5.0, 10.0]
  max_velocity_std_mps: [1.0, 1.0, 1.0]
  max_heading_std_deg: 10.0
  min_satellites: 6
  min_good_samples: 5
  min_good_duration_s: 0.5
  max_gnss_gap_s: 1.0
  max_imu_time_offset_s: 0.02
```

需要有效经纬高、ENU 速度、允许的定位状态、合格的位置/速度标准差以及时间对齐的 IMU。
默认要求至少 6 颗卫星、5 个连续合格样本且持续至少 0.5 秒，超过 1 秒的 GNSS 间隔重新计数。
航向由 `atan2(v_north, v_east)` 获取，并传播 EN 速度标准差得到航向不确定度；默认不超过 10°。
速度门限 1 m/s 只是下限，使用 0.5 m/s 的速度标准差先验时，航向门限还要求更高的速度。
无效定位或质量下降会清除连续质量统计；只有当前帧满足条件且状态有效后才设置固定原点。
IMU 不外推，不跨越超过 100 ms 的缺口；初值时刻的角速度不得超过 0.35 rad/s。
当前 Urban01 数据在这些默认条件下约第 113 秒提交初始化，停车阶段不设置世界原点。

SDK 中的 SINGLE 是当前 GPSFix 普通 FIX 的保守映射，并不证明底层接收机全程为单点解。
当前消息没有明确的 RTK 浮点/固定类型，默认通过状态白名单和精度门限兼容该输入。
需要 RTK-only 初始化时可缩小白名单，但须先接入真实的 RTK 类型元数据。
接收机没有提供逐轴标准差时使用上面明确配置的保守先验，不拿融合噪声下限作为质量证明。
`err_*` 的 95% 精度和 PVT accuracy 不直接视作逐轴 1-sigma。

初始化使用 GNSS 位置/速度并补偿天线杆臂；GNSS 时刻的 roll/pitch 和两类零偏假设为零，使用非零先验方差。
状态构造阶段不改变单例；只有初值校验通过后才设置固定世界原点。
重初始化清除质量统计，保留已经固定的世界原点。多个初始化器竞争时，失败的一方
在下一帧 GNSS 到来时根据已固定的原点构造状态，不覆盖全局坐标系。
该航向模型假设车体 X 轴沿前进方向，起步倒车或侧滑不满足条件。

GNSS 未到达、没有速度、质量或运动条件不满足时保持等待，没有 DR 回退。
NavSatFix 本身不提供速度，需要另行接入带 ENU 速度的 GNSS 源。
Indoor01 没有 GNSS，当前不会自行初始化。
关闭 `gnss_position.enabled` 只关闭后续位置融合，不影响独立的 GNSS 初始化。

OBD 为无方向的速度大小，算法 FLU 的纵向轴为 `[1,0,0]`，基本模型是
`k_w * abs(axis^T R_wb^T v_w)`，尺度作为在线状态估计，雅可比随预测速度的符号变化。它不能独立判断倒车，零速附近不可微，
当前使用正向分支。轮速标准差 `0.3 m/s` 是考虑 1 km/h 量化的初始调参值，不是实测标定。

NavINST 默认开启 `vehicle_constraints`。采用固定轮轴车辆的软约束，联合观测为
`z=[OBD_speed,0,0]`，`h=[k_w*abs(v_body.x),v_body.y,v_body.z]`；后两项是运动先验，
不是传感器实测值。侧向/竖向标准差默认各 0.2 m/s，形成一次 3 维 ESKF 更新。
约束在车体系，允许斜坡上的世界系竖向速度，不锁定世界 Z 位置或 Z 速度。
它近似忽略了轮轴到屋顶 IMU 的杆臂和悬架运动，不能代替车辆外参标定；侧滑、跳跃或其他平台应关闭
或放宽该约束。SDK 默认关闭，旧 M3DGR 配置保持原有单维轮速模型。
当前模型通过正向/倒车两分支的全 16 列数值雅可比检查。`wheel_speed_scale` 是在线尺度的初值，
`wheel_speed_scale_std/wheel_speed_scale_walk` 控制先验和随机游走。零速时尺度不可观，模型保留零速一致性。
静止检测只输入 IMU，按时间戳提供状态。前端在 IMU 判为静止且融合速度足够低时施加零速度观测，并降低等效 GNSS 信息率。详见 [静止检测、子图和杆臂诊断](docs/stationary_submaps.md)。

Urban IMU 白噪声密度取论文 KVH 指标并换成 SI；偏置随机游走没有伪造为 bias stability。
Indoor 未公布的加速度噪声保留未标定值，后续仍需标定。

GPSFix 有两个驱动约定：

- 本包 INS 辅助解的 `track` 为 `atan2(north,east)`；配置 `gnss_track_from_east: true`。
  已用全序列 988 个运动样本的位置差分检查，东轴约定的速度平均偏差约 0.29 m/s，
  按通用消息的北轴约定会达到约 10.67 m/s。通用 GPSFix 来源保持该选项为 false。
- [NovAtel 驱动](https://github.com/novatel/novatel_oem7_driver/blob/master/src/novatel_oem7_driver/src/bestpos_handler.cpp)
  输出 MSL 高度，与后处理真值的椭球高不同。SDK 标记 `height_is_ellipsoidal=false`，
  初始化时使用零椭球高投影经纬度得到局部水平坐标，Z 使用原始 MSL 高度相对首帧的差值。
  这是局部水平/相对高程近似，没有将 MSL 当作椭球高，也没有借用真值补高程；不混用高程基准。
  GPSFix 的差分状态也不能恢复为 RTK 整数解，`err_*` 的 95% 精度不冒充 1-sigma。

真值通过 `LocSystem::SetReference` 送往 SDK 显示和离线存储模块，不进入观测队列、初始化或滤波。
[NovAtel APN-037](https://hexagondownloads.blob.core.windows.net/public/Novatel/assets/Documents/Bulletins/apn037/apn037.pdf)
的 RFU 姿态转换为 `R_enu_ref = Rz(-azimuth) Rx(pitch) Ry(roll)`（角度转弧度），
再用 `reference_to_imu` 换算到选用的 IMU 原点。Urban LLA 使用 GNSS 定义的同一个世界原点转换为 ENU；
Indoor 使用官方局部地图位置，但当前没有 GNSS，保持等待初始化。
INS 与估计共用固定 GNSS 地理原点，保留标定的参考→IMU 外参，不拟合位置、航向或轨迹变换，也不等待累计路程。
参考位置线性插值、姿态 SLERP；间隔超过 100 ms 或缺少包围样本时不外推。
当前只保留 `reference/aligned` 的 XYZ/RPY 和 3D 轨迹，误差在离线评估中计算，
不再向 Rerun 发送原始参考、速度或误差诊断曲线。

日常使用：

```zsh
# Urban01：现有的启动和播包脚本，默认配置已经切换。
bash scripts/run.sh
bash scripts/play_bag.sh
# Indoor01：两个终端分别执行。
bash scripts/run.sh config_path:="$PWD/config/navinst_indoor.yaml"
bash scripts/play_bag.sh /home/wq/Project/slam/datasets/NavINST_Indoor01_ros2
# 继续使用原 M3DGR：
bash scripts/run.sh config_path:="$PWD/config/m3dgr.yaml"
bash scripts/play_bag.sh /home/wq/Project/slam/datasets/Dynamic03_ros2
```

将来下载新序列后，一次性转换（Python 环境需要 `rosbags>=0.11` 和 numpy）：

```zsh
python scripts/convert_navinst.py /path/to/sequence /path/to/new_ros2_bag
# 快速验证可用 --duration 180；仅融合输入可再加：
# --topics /novatel/imu /obd2/speed /novatel/reference/postprocessed/inspva
```

输出目录必须不存在；转换过程每 5 秒打印已处理的数据秒数和消息数。输入原包只读。
当前转换使用 sqlite3 和原生 ROS2 播包；读取较大点云时可按需要用播包的 `--topics` 限制输出。
转换结束时自动创建 `messages(topic_id,timestamp)` 联合索引，避免 Jazzy 打开大包时为统计各话题消息数扫描载荷页；
现有 Urban01/Indoor01 ROS2 包已补齐该索引，不需要重新转换。播包默认 1 倍速、打开后预留 3 秒用于 DDS 连接，避免丢失开头数据。
默认开启图像、点云、估计位姿和 INS 真值输入（`enable_image: true`、`enable_lidar: true`）。
启用 Rerun 后显示 3D 轨迹、XYZ 位置、RPY、相机画面和当前帧点云；INS 通过累计路程估计的固定变换对齐到 ENU，
不参与初始化或 ESKF 更新。显示曲线按传感器时间降采样到 20 Hz，轨迹最多 5 Hz 更新；离线位姿保存完整递推频率。

## 配置与输入

### 关闭显示并保存定位结果

关闭 Rerun、开启独立离线结果保存的配置示例：

```yaml
visualization:
  enabled: false
recording:
  enabled: true
  directory: "../output"
  map_voxel_size_m: 0.3
```

两项开关互相独立；也支持以 `MSFSLAM_WITH_RERUN=OFF` 编译后保存结果。
`directory` 相对所选 YAML 文件所在目录解析；使用 `scripts/run.sh` 和默认配置时，
结果位于项目 `output/run-<运行标识>/`，启动日志会打印绝对路径。每次重新初始化创建独立的
`session-<序号>-<初始化时间戳>/`，不会覆盖前一段轨迹和地图。

正常结束节点（例如 Ctrl+C）会等待后台保存完成。每个 session 包含：

| 文件 | 内容 |
| --- | --- |
| `trajectory.csv` / `trajectory.tum` | 最终初始化后的估计位姿，保留完整递推频率，并应用历史回放修正 |
| `reference_aligned.csv` / `reference_aligned.tum` | 变换到 ENU 系、插值到估计时间戳的真值位姿 |
| `reference_unaligned.csv` / `reference_unaligned.tum` | 应用安装外参后的原坐标系真值；地理输入转换为 ENU |
| `global_map.pcd` | 全局稀疏地图，PCL 二进制 XYZI 格式，不随局部地图裁剪 |
| `status.json` | 保存状态、点数、位姿数、坐标系、世界原点、固定变换和对齐窗口信息 |

窗口联合初始化模式下，估计轨迹、对齐真值、地图统一使用 ENU 系和 IMU 原点；
SDK 对外 ENU 位姿接口保持原有约定。CSV 包含整数纳秒、秒、XYZ、四元数 `qx,qy,qz,qw`、
角度制 roll/pitch/yaw，yaw 连续展开；TUM 使用秒时间戳和相同四元数顺序。
真值不外推，不跨越超过 100 ms 的缺口，因此没有参考覆盖的估计时刻不输出配对行。

离线真值与显示共用 `ReferenceProjector`，只投影到共同 ENU、补偿传感器外参并按时间插值。
但独立于 Rerun 显示开关和显示队列；正常结束时基于最终修正后的轨迹和固定初始化位置锚点重新求显示变换，写入 schema 2 的 `world_from_ins`。
若同步路程不足或位置几何退化，`status.json` 标为 `not_aligned` 并给出原因，
`reference_aligned` 只有表头，原始真值仍保留。`complete: true` 表示该段文件成功保存，
是否成功对齐另看 `status`。没有有效地图点时不生成空 PCD。

全局地图保留最终初始化窗口及后续接受的点云帧，按 `recording.map_voxel_size_m` 每体素保存一个代表点，
与显示地图和滤波局部地图独立；历史回放会替换受影响帧的地图贡献。
轨迹和输入真值约每秒刷新一次，地图 PCD 和对齐真值在该段结束时生成。
运行目录还包含原始输入 `reference_input.csv` 和指向最新 session 的 `status.json`，
即使尚未初始化，也可检查收到的真值输入和初始化状态。
保存线程使用有界队列并在写入压力下等待，不沿用显示队列的丢帧策略。

### Rerun 可视化（WSL2 → Windows）

SDK 与 Windows Viewer 固定为 **0.43.2**。Windows 安装该版本的
[Viewer](https://github.com/rerun-io/rerun/releases/tag/0.43.2)，在 PowerShell 中启动：

```powershell
rerun --bind 0.0.0.0 --port 9876 --memory-limit 2GB
```

上面的 `2GB` 是 Viewer 的内存预算，可按机器内存调整；SDK 不会在累计发送达到该值时停止输出。
`queue_bytes` 和 `media_frame_bytes` 仅限制待发送队列/单帧，并非全局地图总容量。
局部地图和全局子图分别发送存储坐标点云及 ENU 变换，纯导航修正不重发整批点云。
节点 `[STATUS]` 包含 `Rerun` 运行状态、`batches`、`flush_timeouts` 和 `dropped`；
网络刷新超时会等待恢复并重发当前静态快照，其他致命输出错误仍会明确打印 `Visualizer disabled`。
具体排查和测试见 [地图显示一致性说明](docs/map_visualization_consistency.md)。

在 WSL2 中用 `ip route show default` 查看网关 IP（NAT 模式下即 Windows 主机地址），
将 `config/localization.yaml` 的 `visualization.url` 改为
`rerun+http://该IP:9876/proxy`，并设置 `enabled: true`。镜像网络使用 `127.0.0.1`。
允许 Windows 防火墙接收来自 WSL 的 TCP 9876 连接；不用关闭防火墙。
网络模式说明见 [Microsoft WSL 文档](https://learn.microsoft.com/windows/wsl/networking)，
Viewer 参数见 [Rerun CLI 文档](https://rerun.io/docs/reference/cli)。

先启动 Viewer，再运行节点及原生播包脚本。默认自动加载 `config/navinst.rbl`，
左侧上方显示估计与对齐后的 INS 轨迹，下方显示相机和 IMU 坐标系中的当前帧点云；右侧六张图分别对照 X/Y/Z（米）和 roll/pitch/yaw（度）。
橙色为估计，青色为 INS。时间轴自动跟随 `sensor_time` 最新数据。
布局使用 Rerun 原生配置，运行时不需要 Python；路径相对 YAML 所在目录解析。
开发时可用 `rerun-sdk==0.43.2` 运行 `scripts/dev/create_pose_blueprint.py` 重新生成布局。

连接/发送失败会打印错误并关闭本次可视化，恢复 Viewer 后重新启动节点。
`visualization.recording_path` 非空时保存 `.rrd`，包含数据和面板布局；为空时连接 Viewer。
`bash scripts/build.sh -DMSFSLAM_WITH_RERUN=OFF` 可跳过可视化第三方依赖，
重新启用时传 `-DMSFSLAM_WITH_RERUN=ON`。CMake 开关保留在构建缓存中。

封装位于 `src/sdk/modules/system/visualizer/visualizer.hpp/.cpp`，不依赖 ROS，使用 OpenCV 编码显示图像和 PCL 点云数据。
`LocSystem` 与 `LocFrontEnd` 共享一个 `Visualizer`，数据入口为：

```cpp
visualizer_->LogStates(committed_states); // 只复制采样后的时间、位置和姿态
visualizer_->LogReference(reference); // 构造时注入共享 ReferenceProjector。
visualizer_->LogImage(image_snapshot);
visualizer_->LogPointCloud(lidar_snapshot, lidar_to_imu);
```

状态与 INS 使用相同的整数纳秒 `sensor_time`。前端在最终初始化后调用 `BeginSession(local_initial_state)`，
估计位姿、GNSS 天线位置以及两层地图直接使用 ENU 坐标。
`InsTrajectoryAlignment` 固定该初始化时刻的估计/INS 位置锚点，从该时刻收集严格同步的 ENU/INS IMU 原点位置：参考位置线性插值、姿态 SLERP，
不外推、不跨越超过 100 ms 的参考缺口；参考的地理原点或高度基准尚未就绪时暂存参考样本。

INS 的经纬度使用 GNSS 同一个固定原点投影。GNSS 与 INS 高度基准相同时直接转换；基准不同时，在原点 GNSS 时刻插值参考高度并补偿天线杆臂，固定一次高度基准差。该差值只用于输出，不进入滤波，不拟合里程计轨迹；没有同步覆盖时不伪造高度锚点。
旧 `align_ins_to_world`、`align_ins_to_lio`、`align_to_ins` 和 `ins_alignment` 配置已停用。原生 XYZ 参考须由调用者保证已在同一 ENU 世界系，不再自动拟合未知地图坐标。

位姿变换、XYZ、RPY 和两条有界轨迹保持原有降采样；图像和点云各有独立的最新帧待发送槽，
不会挤占位姿队列。图像、点云在 GNSS 初始化前也能显示；点云应用 `lidar_to_imu` 外参后显示在
`sensors/imu/points`，属于当前帧局部点云，不累计为世界地图，不进行运动去畸变或参与滤波。
相机显示路径为 `camera/image`。速度、偏置、协方差和更新诊断仍不绘制。
迟到观测成功回放提交后仍会替换受影响的采样位姿和轨迹。

位姿修正按 50 ms 时间桶合并，INS 采样独立累积，二者不使用超龄丢弃策略；历史回放以完整时间桶替换后缀。GNSS 散点辅助显示仍使用有界任务队列。
图像和点云分别最多保留一帧待显示数据，每帧原始存储上限默认 32 MiB；超龄帧丢弃，后续帧覆盖旧待显示帧。
图像默认 5 Hz、最大宽度 960、JPEG 质量 80；点云默认 5 Hz、均匀抽取最多 20000 点，按强度着色。
缩图、JPEG 编码和点云显示坐标转换在可视化工作线程执行。以下参数仅影响显示，完整 SDK 输入不降采样：

```yaml
visualization:
  image_hz: 5.0             # 0 关闭图像显示，保留数据接入
  image_max_width: 960
  image_jpeg_quality: 80
  lidar_hz: 5.0             # 0 关闭点云显示，保留数据接入
  lidar_max_points: 20000
  media_frame_bytes: 33554432
```

估计和 INS 保留完整会话的采样轨迹，INS 包括初始化前已收到的数据；同步插值缓存仍有界。轨迹每块约 200 点，历史静态块只在修正时重发，当前块最多每 200 ms 更新；块间共享端点，超过 250 ms 的采样缺口断开显示，不跨缺口画直线。`trajectory_points` 现在仅限制 GNSS 散点数量，不裁剪轨迹。静态轨迹块展示当前完整会话，不随时间轴裁剪；动态位姿和 XYZ/RPY 曲线仍使用传感器时间。
Rerun SDK 异步批量发送，显式 flush 最多每 50 ms 执行一次，单次网络等待设置为 250 ms。
这些限制减少积压，不保证 Viewer 的端到端显示延迟；图像、当前点云和 GNSS 散点允许在过载时丢弃，完整轨迹按采样桶累积。
`dropped()` 统计本地队列丢弃，不包含网络层丢包。
`Stop()` 停止接收、处理剩余有界队列并 join，可重复调用；返回 false 表示后台初始化或发送失败。
系统先析构前端，再停止可视化。

### 定位配置

默认算法配置为 `config/localization.yaml`，包含版本号、输入话题、传感器开关和外参。
加载器直接使用 yaml-cpp 读字段，异常由程序入口打印。`scripts/run.sh` 直接读取源目录配置；修改 YAML 后重启节点即可。

`extrinsics` 下的 `gnss_to_imu`、`camera_to_imu`、`lidar_to_imu` 分别表示对应传感器到 IMU 的刚体变换：`p_imu = R * p_sensor + t`。`rotation` 按行填写 3×3 旋转矩阵，`translation` 为传感器原点在 IMU 坐标系中的 `[x, y, z]`，单位米。GNSS 平移对应天线相位中心的杆臂；仅使用 GNSS 位置时旋转保留单位矩阵。

SDK 使用同名的 `Eigen::Isometry3d` 配置成员，可通过 `.rotation()`、`.translation()` 或 `.matrix()` 访问。当前默认配置已经填写 NavINST Urban01 的 KVH IMU 外参；未填写某组外参时使用单位变换。填写外参时必须同时提供旋转和平移，加载器检查尺寸、有限数值及旋转矩阵有效性。前端 GNSS 初始化已使用 `gnss_to_imu.translation()` 补偿天线杆臂，得到 IMU 原点位置；当前沿用车辆航向近似 IMU 姿态，假设 IMU 轴向与车体一致。雷达外参已用于去畸变和 LIO；图像尚未参与视觉更新。

```zsh
source scripts/env.zsh
ros2 launch msfslam msf_slam.launch.py \
  config_path:=/absolute/path/localization.yaml use_sim_time:=true
ros2 bag play /path/to/bag --clock
```

`topics.imu` 和 `topics.odom` 分别指定 IMU 和里程计话题；启动文件直接使用 YAML 中的话题。
IMU 加速度为 m/s²，角速度为 rad/s。`SetOdom` 调用 `adapter::ToCan`，将
`odom.twist.twist.linear.x` 的有符号速度直接映射到 SDK 两后轮速度，保留原始纳秒时间戳。
当前 SDK 只使用两轮平均值；此映射不重建独立轮速，沿用车体前向近似 IMU x 轴、忽略杆臂的模型。

GNSS 的 `measurement_time` 与 IMU 的 `meas_ts_ns` 均为纳秒，必须使用相同时间基准。
`SetGnss` 在当前帧时刻查找相邻 IMU，线性插值加速度和角速度；同时间戳直接使用原始 IMU，
超过 100 ms 的插值区间不用于初始化。GNSS 略超前最新 IMU 时，以最新实际 IMU 为初值时刻，
利用 GNSS 速度反向对齐位置、角速度对齐姿态，并传播位置/速度协方差；不外推 IMU。
允许超前范围由 `max_imu_time_offset_s` 控制，默认 20 ms，设置为 0 可禁止此近似。
没有可用 IMU 或超出范围时跳过当前 GNSS，后续 IMU 不会触发这帧的初始化，等待下一帧 GNSS。
初始化使用的 GNSS 不会再作为位置观测重复融合。IMU 缓存按回滚历史保留必要端点。

`Predictor` 只负责状态和协方差递推，不再提供 `Init`。通过 `SetState(sensor_state)`，或 `SetState(nominal_state, covariance, imu)` 同时设置名义状态、16×16 误差协方差和起始 IMU；状态时间戳必须与起始 IMU 一致，观测更新后也可重新设置。`Predict(imu)` 默认使用两端测量的中值积分；`Predict(imu, Predictor::IntegrationMethod::kRK4)` 对位置、速度和四元数联合进行 RK4 积分，假设区间内 IMU 线性变化。两种方法均保持名义零偏和轮速参数不变。输入加速度按比力处理，重力使用状态携带的 ENU 地理模型值。

误差状态顺序为 `[δp, δv, δθ, δbg, δba, δk_w]`，姿态采用右乘误差。两种积分方法都使用中点冻结的连续时间误差动力学，通过 Van Loan 矩阵指数计算 `Φ` 和 `Qd`，传播 `P = Φ P Φᵀ + Qd`；时变动力学下的协方差传播是二阶精度，RK4 的四阶精度仅针对名义状态。`SetNoiseCovariance(Qc)` 接收 13×13 连续时间噪声协方差，顺序为 `[陀螺白噪声(3), 加速度白噪声(3), 陀螺零偏随机游走(3), 加速度零偏随机游走(3), 轮速尺度随机游走(1)]`。对角元素填写相应噪声密度的平方，不是单帧方差，也不预乘时间间隔；支持非对角相关项。默认噪声全零，仅传播已有不确定性。输入协方差要求有限、对称、半正定；设置或递推失败时保留原值。观测更新由 `Filter::ApplyCorrection` 执行，使用 Joseph 形式及右乘姿态误差的 SO(3) 右雅可比重置协方差。
相机、GNSS、雷达均已通过 adapter 接入 SDK；ROS 节点做消息转换，当前图像和点云订阅默认开启。

### 传感器输入接口

`LocSystem::SetImage(Image)` 接收 `cv::Mat`，支持灰度、BGR、BGRA 的 8 位图像。
ROS 原始图像转换会处理行填充、RGB/BGR 通道次序，并持有独立像素；压缩图像由 OpenCV 解码。
SDK 对引用外部内存的 Mat 建立自有副本；普通 Mat 按引用计数共享，传入后按只读使用，修改前先 `clone()`。

`LocSystem::SetPointCloud(PointCloud)` 使用标准 `pcl::PointCloud<pcl::PointXYZI>` 存储在 `PointCloud::cloud`。
坐标保持雷达原始坐标系。`has_intensity` 标记强度是否存在，缺失强度填 0。
`has_point_time` 标记逐点时间；`point_time_offsets_s` 与 PCL 点逐项对应，保留相对消息时间戳的有符号秒数。
适配器支持大小端和 PointCloud2 行填充，剔除非有限点时同步剔除对应时间。没有逐点时间时该数组为空。
SDK `meas_ts_ns` 始终为纳秒，PCL `cloud.header.stamp` 按 PCL 约定使用微秒。

`LatestImage()` 返回原始图像，`LatestPointCloud()` 返回组帧后的最新点云窗口，两者都是完整数据的共享只读快照。
快照读取各自独立加锁，不进入滤波观测队列，不依赖 GNSS 初始化或可视化是否启用。
`enable_image/enable_lidar` 控制 ROS 订阅，三个数据集配置均已开启；图像和点云采用 SensorDataQoS、深度 1，
压力下优先最新帧。IMU、轮速和 GNSS 的估计器输入不受显示降采样影响。
构建依赖 PCL common 和 filters 组件，Ubuntu 可执行 `sudo apt-get install --no-install-recommends libpcl-dev`。

### 点云预处理与按图像时间组帧

点云预处理由 SDK 的独立 `PointCloudPreprocessor` 模块处理，位于 `modules/lidar/point_cloud_preprocessor.hpp/.cpp`。
该模块负责可选源头降采样、图像时间戳与点云队列、时间组帧，`LocSystem` 只持有模块指针并调度输入和输出。
`SetImage()` 接收图像并加入时间戳，`SetPointCloud()` 接收原始点云；任一路输入都可触发已就绪窗口的输出。
ROS 节点只做消息转换与调用 SDK 接口，不持有组帧器或输入队列；不经过 ROS 的接入端也具有相同处理行为。

```yaml
point_cloud_preprocess:
  window_enabled: true
  duration_ms: 100.0
  max_wait_ms: 200.0
  reorder_margin_ms: 1.0
  voxel_size_m: 0.0  # 默认关闭；设为 0.1 可启用 10 cm 体素采样。
```

`window_enabled` 和降采样独立：关闭组帧后仍可对每条输入点云降采样。
`voxel_size_m: 0` 默认保留全部原始点，正数表示体素边长（米，可配置 0.001 至 100）。
启用时使用 PCL `UniformSampling`，每个体素保留最接近体素中心的**原始点**，不合成多个采样时刻的坐标质心。
通过 PCL 返回的删除下标同步压缩点和时间数组，坐标、强度和采样时间始终来自同一次真实测量。

处理顺序为：读取原始时间覆盖范围 → 可选降采样 → 入队 → 按图像时间组帧 → 输出。
覆盖范围和启动锚点依据原始输入确定，即使最早或最晚的点被采样删除，也不会提前封闭窗口或跳过起始图像。
降采样作用于每条原始消息，跨消息合并后同一体素仍可能有多个点；当前坐标尚未去畸变，后续可再添加去畸变后的精细降采样。
PCL 体素下标范围不足以表示某帧的空间跨度时，该帧保留原始点，避免索引溢出。

窗口边界选择最接近目标时长的图像时间戳，不固定图像数量。比如图像时间为
`0、49、99、151、202 ms`，前两个点云窗口为 `[0,99)`、`[99,202)`。
选择最近边界会参考目标之后的下一帧图像；窗口开始后若已收到覆盖 `max_wait_ms` 的激光数据，
则使用已有的合适图像边界，或回退到固定 `duration_ms` 时间窗口。
这里的等待上限按激光数据时间计算，不是墙钟定时器；没有新激光时不会凭空输出数据。
启动时丢弃首个可用图像锚点之前的点；图像尚未出现时，在同一等待上限后从首个激光点起组帧。
中间图像仍全部按原始时间戳传入 SDK。

组帧支持拆开一条原始消息、拼接多条原始消息，边界点留给下一窗口，输入点云内部无需按时间排序。
不同输入消息的覆盖末端应按时间前进。相邻消息允许在 `reorder_margin_ms` 范围内交叠，
输出前保留该时间裕量的尾部，避免边界附近的后到点丢失；超过裕量的旧点输入被拒绝。
NavINST 原始包可出现约 0.1 ms 的相邻消息交叠，默认使用 1 ms 裕量。
这可能使靠近原始消息末端的窗口等待下一条消息；确认输入区间完全不交叠时可设置为 0。
内部最多缓存降采样后的 200 万个点和 1024 个图像时间戳。
SDK 使用同一个输入互斥锁串行处理图像时间戳、点云组帧与窗口发布；滤波状态递推不持有该锁。

`common/sensor/point_cloud.hpp` 中的数据类型为 `PointCloud`，其 `cloud` 直接是标准
`pcl::PointCloud<pcl::PointXYZI>`，可调用 PCL 算法，无需自定义点类型或再次转换。
输出 `meas_ts_ns` 为窗口末端；PCL header 仍以微秒记录同一时刻；逐点时间偏移重新计算为
`点采样时间 - 窗口末端时间`（负数），与输出 PCL 点一一对应。坐标、强度和 frame_id 保留。
如果原始消息没有逐点时间，SDK 仍可降采样，但跳过时间组帧，不推测扫描时间。
配置键统一使用 `point_cloud_preprocess`，加载器兼容旧的 `point_cloud_window` / `lidar_window` 键及其 `enabled` 开关；旧配置默认不启用降采样。

```cpp
sdk.SetImage(std::move(image));
sdk.SetPointCloud(std::move(raw_point_cloud));
if (auto window = sdk.LatestPointCloud()) {
  // window->cloud 是标准 pcl::PointCloud<pcl::PointXYZI>。
  // window->point_time_offsets_s 与点逐项对应，保留真实采样时间。
}
```

这里执行可选降采样与时间组帧，不执行运动补偿、配准或视觉/激光融合。原始逐点时间保留供后续去畸变使用；
PCL 算法若改变点数或顺序，也需同步维护时间侧数组，或在完成去畸变后再执行。
SDK 的 `SetImage()` / `SetPointCloud()` 支持并发调用，输入队列由系统内部保护。

追加点前已预留输出容量；有序输入通过连续区间批量复制，只有无序输入才按索引收集。
交叠消息需要重排时按置换环就地同步重排点和时间，避免复制两套完整输出数组；系统层也不再重复遍历校验同一帧。
这些优化减少分配和复制，仍需逐点处理实际测量。`push_back` 在已预留容量时为常数时间追加，不能单凭调用次数判断整体开销。

以下为保留的 M3DGR GNSS 适配说明：

默认订阅 `/ublox_driver/receiver_pvt`，ROS 2 类型为 `msfslam/msg/GnssPvt`。
转换仅将原 `gnss_comm/GnssPVTSolnMsg` 的嵌套 GNSS 时间展平为 `time_week/time_tow`，
其余字段及单位原样保留。adapter 将 GPS 周/周内秒转换为纳秒，再用
`gnss_time_offset_s=-18` 修正到本包 IMU 的 UTC 基准，速度从 NED 转成 ENU：
`[vel_e, vel_n, -vel_d]`，单位 m/s。

适配器保留 `h_acc/v_acc/vel_acc` 的原始接收机精度和有效标志；当前不绘制这些输入。
只有有效定位才进入前端，固定世界原点由首个有效 GNSS 输入确定。
其他 NavSatFix 源使用 `gnss_format: nav_sat_fix`、`gnss_ublox: false`、
`gnss_time_offset_s: 0`，通过 `topics.gnss` 设置话题。
若使用本包的旧 `/ublox_driver/receiver_lla`，需 `gnss_ublox: true` 和 -18 秒修正，
因为该驱动用 status/service 承载 UBX fixType/载波状态。NavSatFix 缺少速度、完整有效标志
和接收机精度，缺失信息保留 NaN，不生成虚假观测。

## 激光惯性窗口初始化与 LIO

联合初始化要求逐点采样时间、可靠外参和足够覆盖整帧的 IMU。缺少逐点时间的点云仍可用于显示。
图像目前仅用于已有点云组帧和显示，不进入初始化优化。

```yaml
lio:
  static_duration_s: 5.0
  window_duration_s: 30.0
  max_keyframes: 96
  keyframe_interval_s: 0.125
  voxel_size_m: 0.2
  max_points: 2000
  min_matches: 30
  correspondence_distance_m: 1.0
  geometry_sigma_m: 0.05
  registration_position_std_m: 0.1
  registration_rotation_std_deg: 0.5
```

五秒静止提供重力对齐、零速度和陀螺零偏初值，加速度零偏由平均比力与正常重力给出粗略种子。
`static_accel_std_limit` 是三轴标准差合成范数，单位 m/s²；Urban01 首五秒约 0.20，
对应配置设为 0.25，不能把发动机振动当成传感器完全静止无噪声。
`state()`/`StateAt()` 只返回联合初始化通过后的 ENU 状态；`BootstrapState()` 提供尚未收敛的 ENU 初值，用于诊断。原 `LocalState()`/`EnuFromLio()` 和位置轨迹 SVD 初始化已移除。
INS 使用共同地理原点，初始化前的完整 INS 轨迹也保留；正式定位和地图在联合优化成功后发布，无 100m 等待。

静止时 GNSS 质量合格且持续满足 `min_good_samples` / `min_good_duration_s` 后一次提交原点；原点不会随 GNSS 漂移移动，IMU 初始位置保留天线杆臂。
Urban01 允许 SINGLE，位置质量门限 `[5,5,10] m`。航向种子默认要求水平速度至少 5m/s、去零偏角速度不超过 0.05rad/s、连续合格运动 1s，并检查速度和方向不确定度。
GPSFix 速度在初始化期间同时用于航向初值和带杆臂的 ENU 速度观测。接收机速度缺失时，采用具有足够位移、信噪比且转动较小的区间位置差分，方向按 IMU 相对旋转输送到观测时刻。航向初值假设车辆向前且侧滑较小。
不再要求 50m 轨迹跨度。单独得到航向不表示初始化成功，仍须有 IMU、激光和 GNSS 联合图优化通过。

`Initializer` 在一个线程中顺序准备窗口、求解因子图和回放。它先读取静止统计，再用运动 GNSS 位置、速度和 IMU 相对旋转生成各顶点的同刻初值。求解期间各传感器继续构造观测，公共队列保留后续观测，激光线程保留待处理的原始扫描。求解成功后从图末节点启动滤波器，按时间回放后续 IMU 和观测，再交给前端。
静止阶段流式估计三路传感器的散布。IMU 检出运动或 GNSS 提供起步速度后记录起步时刻。Urban01 配置收集至少 30 秒，图窗口保留最近 30 秒内至多 96 个 GNSS 同刻节点和激光关键帧。首节点的倾角、速度和零偏使用种子先验，静止锚点滑出后解除零速度先验。

求解器以 ENU 状态建立 IMU 预积分、零偏游走、帧间 GICP 和含杆臂的 GNSS 位置与速度残差。
`lio.structural_gravity_enabled` 启用竖直立面提供的重力方向观测。静止时在 IMU 系点云中聚类平面法线，至少两个方向分离充分的法线组、且连续三帧一致时，给出静止倾角和加计零偏初值。运动时在去畸变后的点云中提取同类约束，加入初始化图和正常滤波。正常滤波的结构观测至多 2 Hz，角度共同噪声下限由 `structural_gravity_std_deg` 设置，默认 0.75°。单面墙、近乎平行或不满足一致性的结构继续采用 IMU 初值。方向筛选使用 `structural_gravity_max_angle_deg`，默认 20°。建筑立面竖直度及旋转外参精度决定这一观测的系统误差，yaw 仍由运动 GNSS 确定。
三轮外层迭代重新积分和匹配，可通过 `lio.redeskew_each_iteration` 控制重复去畸变。优化检查通过后按最终状态生成地图关键帧，用图末节点的状态和协方差回放后续观测，再将追齐的滤波历史和地图交接给前端。
详细坐标、状态机和高度基准说明见 [统一 ENU 初始化](docs/unified_enu_initialization.md)。

正常运行使用一次去畸变和同一先验下的迭代几何更新，累积 16 维信息矩阵，避免构造随点数平方增长的噪声矩阵。
历史激光观测保存观测时刻的不可变近邻候选（每点最多 4 个），迭代和回放时重新选择最近对应点，迟到观测回放时重新线性化；受影响的局部地图从保留帧重建。
地图点相关性及历史冻结对应的影响尚未完整建模，协方差属于局部线性化近似；本版不实现全局回环。

新增构建依赖 Ceres 2.1 及以上：`sudo apt-get install libceres-dev`。
使用非系统安装时，在构建命令中设置 `-DCeres_DIR=<安装目录>/lib/cmake/Ceres`，运行时确保动态库路径可见。

可选数值验证程序：

```bash
bash scripts/build.sh -DMSFSLAM_BUILD_ALGORITHM_CHECKS=ON
build/msfslam/src/sdk/msf_lio_check full sdk
```

检查覆盖预积分、右乘旋转雅可比、IMU 时间覆盖、去畸变、GICP、历史观测重放、Ceres 初始化与 SDK 异步交接，
以及非零杆臂对齐、静止/坏数据拒绝、完整协方差往返、两坐标系 GNSS 更新等价和交接后变换不变。
`msf_lio_replay` 是 NavINST 原始 CDR 回放检查程序，输入记录为小端 `uint8 类型、uint64 接收时间、uint64 字节数、CDR 数据`，
类型 1/2/3 分别表示 NovAtel IMU、NavinstGpsFix 和 Velodyne PointCloud2；4/5 为 INS/OBD CDR，6 为 8 字节图像时间戳（不含像素）。只用于开发验证，不是 SDK 输入协议。

```bash
python3 scripts/dev/checks/extract_navinst_lio.py /path/NavINST_Urban01_ros2.db3 /tmp/navinst-lio.bin --seconds 125
source scripts/env.sh
build/msfslam/msf_lio_replay config/localization.yaml /tmp/navinst-lio.bin
# 同一批数据走完整 SDK；开显示、关位姿保存，以 RRD 验证轨迹和地图发布。
build/msfslam/msf_lio_replay config/localization.yaml /tmp/navinst-lio.bin --sdk /tmp/navinst-sdk.rrd
# 运动 yaw/轮速回归应包含 OBD 和图像切帧时间戳，并继续回放到运动段。
python3 scripts/dev/checks/extract_navinst_lio.py /path/NavINST_Urban01_ros2.db3 /tmp/navinst-complete.bin --seconds 810 --with-reference --with-wheel --with-image-timestamps
build/msfslam/msf_lio_replay config/localization.yaml /tmp/navinst-complete.bin --sdk /tmp/navinst-complete.rrd --full --seconds 810
```

以下是已移除的位置轨迹对齐方案的历史结果：当时 Urban01 配置使用 50 m 门限，原始 CDR 回放约第 148.7 秒完成初始化，
对应 53.1 m 对齐跨度、2.18° 拟合航向标准差。以下为此前使用 20 m 门限时的对比结果。

此前固定变换版本在 Urban01 约第 116.7 秒完成初始化（23341 帧 IMU、1166 个点云窗口、5369 条 GNSS），
这段原始 CDR 回放用时约 24.5 秒。对齐水平基线约 20.9 m，拟合 yaw 标准差约 5.2°。
初始化窗口末帧 ENU yaw 为 176.1°，同刻 INS 为 186.1°，角差约 −10.0°；
ENU 速度为 `[-3.498, 0.306, 0.001]` m/s，INS 为 `[-3.558, -0.332, 0.015]` m/s。
这是坐标链路与初始化验证，不是完整轨迹精度或实时显示延迟评测，也没有证明剩余航向误差的具体来源。
多帧位置对齐解决固定坐标转换问题，单点定位误差、局部轨迹误差和实际安装外参仍会影响最终精度。
`msf_lio_replay` 的可选第三个参数可导出初始化窗口 ENU 状态 CSV（位置、速度、四元数），用于独立核对坐标与航向。
提取时加 `--with-reference` 可包含类型 4 的 INS；SDK 模式加 `--full` 可继续处理至文件结束，同时输出 `<RRD路径>.states.csv` 供转弯跳变排查。SDK 检查默认关闭当前帧媒体输出，仅绘制轨迹和地图。
上述角差是旧初始化方案的历史数据。当前显示直接共用 ENU 原点，不再用轨迹拟合隐藏位置或航向误差；yaw 曲线继续使用连续展开角度。
内部滤波姿态和对外状态均使用 ENU 四元数；显示角度展开不参与估计。


### 建图显示

建图采用距离/转角关键帧准入；静止期间停止插入重复关键帧。局部体素/八叉树分别限制根体素和叶节点容量。
全局地图保留局部点云与 ENU 子图锚点，历史锚点可由相对边和通过融合门限的 GNSS 因子调整。
保存结果新增 `submaps.csv`、`submaps/*.pcd` 和 `gnss_diagnostics.csv`，完整全局地图仍导出为 `global_map.pcd`。
当前实现和配置以 [静止检测、子图和杆臂诊断](docs/stationary_submaps.md) 为准。


最终初始化后，Rerun 左上方三维视图同时显示：

| 内容 | 实体路径 | 颜色 |
|---|---|---|
| 估计轨迹 | `world/estimate/trajectory` | 橙色 |
| 对齐的 INS 轨迹 | `world/ins/trajectory` | 青色 |
| 原始 GNSS 天线位置点 | `world/estimate/gnss` | 绿色 |
| 稀疏全局地图 | `world/estimate/map/global/**` | 灰蓝色 |
| 当前局部匹配地图 | `world/estimate/map/local/**` | 黄色 |

估计、GNSS 和两层地图在 `world/estimate` 下直接使用 ENU 坐标；只有 `world/ins` 应用拟合的 INS→ENU 显示变换。地图不附着在移动的 IMU 上。
在 Rerun 实体树中可分别切换全局/局部地图的可见性。已有布局包含 `world/**`，无需重新生成。
GNSS 显示滤波观测中已有的 ENU 天线位置，保留杆臂对应的偏移，不应用 INS 显示变换，也不代替更新后的状态；
原始经纬高投影到 ENU 后直接使用，关闭 GNSS 融合时仍允许显示原始 ENU 位置。
默认 5 Hz，最近点数由 `trajectory_points` 限制。无效定位不绘制，显示采样不影响 GNSS 融合。

`modules/map/display_map.hpp/.cpp` 保存显示专用全局地图：从最终初始化保留的关键帧开始，
后续每帧被 LIO 接受的去畸变点云都参与累积，旧区域不随局部裁剪删除，也不受 100 帧局部缓存限制。
滤波历史窗口内保留逐帧贡献，迟到观测修正后替换原贡献，避免累积同一帧的旧位置；
窗口外合并为每体素一个代表点。全局地图保存在当前会话的 SDK 内存中，使用 `recording_path` 可将显示结果写入 `.rrd`。
滤波重置开始新建图会话并清除旧地图，本版不做全局回环校正。
局部地图仍由 `lio.map_radius_m`（默认水平 ±50 m）和 `lio.map_height_m`（默认垂直 ±10 m）控制。

地图按约 10 m 空间块作为静态实体输出：只发送变化块，相同内容不重新发送；
全局待发送块按键合并为最新版本，局部快照仅保留最新一份，避免积压整张全局地图。
`map_voxel_size_m` 默认 0.3 m，仅影响显示；不改变配准、去畸变或滤波地图的分辨率。
`map_hz` 默认 2 Hz，设为 0 停止地图显示及全局显示缓存维护；独立的 `recording` 全局地图保存不受影响。停止时补发最后一批变化。

```yaml
visualization:
  map_hz: 2.0
  map_voxel_size_m: 0.3
  gnss_hz: 5.0
```

原始点云仍在右下传感器视图中单独显示，可将 `lidar_hz` 设为 0 减少开销。
静态地图显示当前完整内容，不支持通过拖动时间轴回看历史地图版本。

可选检查覆盖全局保留、体素稀疏、历史帧替换、完整 INS 轨迹、直接 ENU 显示、GNSS 与双层地图：

```bash
bash scripts/build.sh -DMSFSLAM_BUILD_ALGORITHM_CHECKS=ON
build/msfslam/src/sdk/msf_static_map_check /tmp/msf-map-check.rrd
build/msfslam/src/sdk/msf_lio_check full sdk /tmp/msf-sdk-check.rrd
```

第一个检查程序另生成 `.aligned.rrd` 与 `.complete.rrd`，验证同一 ENU 中直接显示参考以及保留超过 2000 点的完整历史，不创建轨迹拟合变换。

## 点地图与 GICP 邻域统计

`modules/map/voxel_map.hpp` 提供独立的世界系点地图。外层体素哈希、块内八叉树按点数细分，
保留全部有效点的坐标、强度和稳定 ID，不拟合平面方程。默认根体素边长 1 m、最大深度 3、
叶节点分裂阈值 32；达到最大深度后继续保留点。参数通过 `VoxelMapOptions` 构造传入。

```cpp
#include "modules/map/voxel_map.hpp"

SLAM::Localization::VoxelMap map;
map.Insert(world_cloud);  // pcl::PointCloud<pcl::PointXYZI>，已去畸变并转到世界系
auto neighbors = map.NearestK(Eigen::Vector3d(0, 0, 0), 20, 1.0);
if (!neighbors.empty()) {
  auto statistics = map.EstimateCovariance(neighbors.front().point.id);
  if (statistics) {
    // covariance 是真实邻域协方差；gicp_covariance 是正则后的方向权重矩阵。
  }
}
map.Crop(Eigen::Vector3d(-50, -50, -10), Eigen::Vector3d(50, 50, 10));
```

`NearestK` 在指定半径内精确查询最近 K 点，返回独立副本及距离平方，不足 K 点时返回实际数量，
包含半径边界；距离相同按 ID 排序。`Crop` 保留包围盒边界及内部点，清理空节点。
`Clear` 不复用历史 ID。地图不自行限制点数或范围，调用方负责裁剪和串行访问。
非法构造参数抛出异常；非有限坐标/强度及超出 int64 体素索引范围的输入点被跳过。
非法查询参数返回空结果，非法裁剪范围返回 false 且不修改地图。

默认协方差邻域为半径 1 m 内最近 20 点，包含查询点自身，至少需要 5 点。
`EstimateCovariance` 按当前地图重新计算，不缓存历史邻域。共线、重合、法向不明确或点数不足时返回空值。
标准 GICP 正则保留邻域主方向，按特征值升序将其替换为 `(0.001, 1, 1)`；
这隐含局部平面假设，但不生成平面对象。正则矩阵不能直接作为滤波器的测量噪声。
`modules/map/neighborhood_covariance.hpp` 中的独立统计函数也可供后续源点云处理使用。

该地图容器由 `LidarProcessor` 用于局部 LIO 配准与滤波更新；去畸变由激光处理模块负责。

## 统一观测

`common/observation.hpp` 中的 `Observation` 承载观测，可直接保存线性化结果，也可通过 `linearize_` 携带模型，在状态对齐后调用 `Linearize(state)`。视觉、激光雷达、毫米波雷达、轮速和 GNSS 模块分别完成建模，统一输出测量值 `measurement_`、残差 `residual_`、`m×16` 雅可比 `observation_matrix_` 和 `m×m` 单次测量噪声协方差 `noise_covariance_`。`m` 是残差维度，可以与测量值维度不同，例如四元数测量使用三维旋转残差。`ObservationMatrix` 的公共类型定义在 `state.hpp` 中。

残差符号为“测量减预测”，满足 `r(x ⊞ δx) ≈ r(x) - H δx`，误差状态采用现有的右乘约定。滤波更新使用 `S = H P Hᵀ + R`、`K = P Hᵀ S⁻¹` 和 `δx = K r`；实际计算应通过矩阵分解求解，并检查 `S` 是否可解。`P` 来自当前滤波状态，`R` 已在残差空间中，不是 IMU 连续时间噪声密度。

协方差更新约定使用 **Joseph 形式**：`A = I - K H`，`P_post = A P Aᵀ + K R Kᵀ`，其中 `P` 是更新前的协方差，假设观测噪声与先验误差不相关。它通过两个半正定项相加提高数值稳定性：精确算术下，`P`、`R` 半正定时结果半正定，两者均正定时结果正定。浮点计算后仍需对称化并检查数值有效性，对称化不能修复负特征值。ESKF 将修正量注入名义状态后，还需通过右乘误差的重置雅可比进行 `P_new = J_reset P_post J_resetᵀ`，再对称化并检查。这里记录的是滤波器实现约定，`Observation` 本身只承载数据。

例如，在 ENU 内部滤波的 `gnss` 兼容模式且天线与 IMU 原点重合时，可按下面方式构造位置观测（`prior` 为同刻内部状态，`position_cov` 为 ENU 测量协方差）。
窗口和 GNSS 兼容模式均直接使用 ENU 测量及协方差，不再旋转到启动局部系。存在杆臂时优先使用 `GnssProcessor` 的完整模型：

```cpp
Observation obs;
obs.timestamp_ = prior.timestamp_;
obs.type_ = ObservationType::kGnss;
obs.linearization_state_ = prior.nominal_state_;
obs.measurement_ = position_enu;
obs.residual_ = obs.measurement_ - prior.nominal_state_.p();
obs.observation_matrix_ = ObservationMatrix::Zero(3, StateLayout::ErrorStateDim);
obs.observation_matrix_.block<3, 3>(0, StateLayout::ErrorPosition).setIdentity();
obs.noise_covariance_ = position_cov;
if (obs.IsValidFor(prior)) {
  observations.push_back(obs);
}
```

`IsMeasurementValid()` 检查测量值和噪声，允许尚未生成残差及雅可比；`IsValid()` 检查完整的线性化结果；`IsValidFor(state)` 另外检查时间戳和状态快照。消费时先把滤波状态对齐到观测时刻，再调用 `Linearize(state)` 并检查返回值。即使时间戳相同，前一次更新改变了名义状态也需要重新线性化后续观测，或在同一基准下联合更新。没有携带模型的观测只能在原基准下使用，重新生成由对应观测模块负责。跨帧或地图约束需要先转成当前 16 维误差状态上的观测，并正确处理相关性。

`LocSystem::SetCan` 提交原始轮速/脉冲数据，前端主线程通过 `WheelProcessor` 将左右后轮速度取平均并构造 `kWheelSpeed` 观测。`wheel_speed_axis` 指定 IMU 系中的车体前向轴。令 `u=axis^T R_wb^T v_w`，有符号模型为 `h=k_w*u`，无方向 OBD 为 `h=k_w*|u|`。对应速度/姿态雅可比乘以尺度和速度分支符号，新增 `H_k=u`（无符号取 `|u|`）。噪声为 `R=wheel_speed_std_dev²`。旧 M3DGR 配置保留 X 前向和 `0.1 m/s` 的占位标准差；NavINST 使用 FLU X 前向、无方向速度和 `0.3 m/s` 的初始调参值。NavINST 可联合车辆侧/竖向软约束；两者尚未精确建模后轴到 IMU 的杆臂。

系统和前端共享 `common/timestamp_queue.hpp` 中的 `TimestampQueue<Observation>`，底层使用 `std::multimap`。
该通用有界容器按调用者传入的纳秒时间戳排序。观测输入队列容量为 1000 条，超出容量时淘汰最早的条目。
前端入口用各路独立的锁检查原始传感器时间戳严格递增。GNSS 与激光处理器各自持有原始数据队列，前端持有共享 IMU 历史和轮速输入队列。
前端主线程先安装初始化结果，再消费新 IMU，然后逐条取出 IMU 已覆盖时刻的观测并调用 `Filter::Update`。
时间超前的观测留在输入队列，等待后续 IMU；没有新观测时状态也随 IMU 持续推进。

`filter/filter.hpp/.cpp` 中的 `Filter` 管理 `Predictor`、ESKF 观测更新和三份持久历史：
`std::map<uint64_t, SensorState>` 状态历史、`std::multimap<uint64_t, Observation>` 原始观测历史，以及必要的原始 IMU。
队列和历史都支持同时间戳多条观测。按观测噪声协方差的平均对角方差降序处理，
方差相同按到达顺序处理，没有显式协方差的激光信息观测排在最后。
前端不再管理回放基准、观测序号或构造 `added / events / rebuilt` 等临时批次。

每次 `Update` 先检查初始化时间、测量/模型有效性和历史范围，然后将当前观测直接插入历史观测容器。
从严格早于观测时间的最近历史后验出发，沿持久观测历史逐条重新线性化、更新并递推到最新 IMU 时刻，
覆盖受影响的历史状态。未通过创新检验的观测也保留原始数据，以便较早的迟到观测改变先验后重新判断。
观测的 `linearize_` 必须无副作用并按值保存上下文，不能只携带旧残差和雅可比。

前端滤波器保留最近 256 帧原始 IMU，最早一帧对应的后验作为回放基准，随后保留其余状态和原始观测。
前端共享 IMU 历史上限为 100000 帧，供初始化取样和激光去畸变。
超过 100 ms 的 IMU 缺口或历史递推出现数值失败时，清除滤波状态并等待新的 GNSS 初始化，
保留固定世界原点及过程噪声；不发布部分重算、部分旧值的混合历史。普通观测拒绝保持对应时刻的先验。

`LocSystem::state()` 返回最新已处理 IMU 时刻的独立状态快照，`StateAt(t)` 查询已保存时刻的状态。
图像和点云仍需各自观测建模才能参与融合。`imu_noise` 的 `gyro/accel/gyro_bias/accel_bias`
是连续时间标准差密度，加载后平方填入 Qc；历史递推和重新初始化保留同一份过程噪声。
未标定项保留零值，实际评测应填写测得的噪声密度。

## GNSS 位置融合

`gnss/gnss_processor.hpp/.cpp` 中的 `GnssProcessor` 持有有界的原始定位队列。`SetGnss` 立即处理已有静止判定的样本，
测量时间超前的样本等 IMU 覆盖后继续处理。静止定位用于设置固定原点和按解状态统计噪声。运动定位经投影产生一条 ENU 三维位置观测并发布到公共队列。
主线程丢弃最终初始化时刻及之前的旧观测，后续按时间对齐处理并支持迟到回放。
窗口模式直接使用 `z_ENU` 和 `diag(sigma_ENU²)`；天线杆臂仍在 IMU 系下表达。单点解噪声下限降低为 `[1,1,2]` m，接收机报告的较大标准差仍被保留，初始化质量上限保持 `[5,5,10]` m。

位置模型为天线位置 `h(x)=p_imu + R_world_body * lever_arm_body`，残差为测量减预测。
测量向量为 3 维、`R` 为 3×3、`H` 为 3×15；右乘姿态误差下
`H_p=I`、`H_theta=-R*[lever_arm]_x`，其余状态列为零。
每轴 `sigma=max(接收机标准差, 对应状态下限)*std_scale`，ENU 下 `R=diag(sigma²)`，
水平与高程的精度差异通过这一个矩阵表达，不再拆分观测或按分量更新。
位置约束通过交叉协方差修正速度、姿态及零偏，形成 GNSS/INS 松组合；轮速/NHC 同时保留。
GNSS 速度用于初始化航向种子及运动判定，持续滤波使用三维位置观测。

```yaml
gnss_position:
  enabled: true
  single_std_floor_m: [1.0, 1.0, 2.0]
  differential_std_floor_m: [1.0, 1.0, 2.0]
  float_std_floor_m: [0.3, 0.3, 0.6]
  fixed_std_floor_m: [0.03, 0.03, 0.06]
  innovation_gate: 5.0
```

整个三维观测执行一次 `NIS=rᵀ(HPHᵀ+R)⁻¹r <= innovation_gate²` 检验，
超限则整帧保持更新前的状态和协方差。已删除独立的水平/高程开关和门限。
模型按值持有上下文，回放重新线性化和检验，不依赖可变的输入对象。
缺失标准差（NaN）使用状态下限，零值也不会产生零噪声；负值、无穷或方差溢出拒绝观测。
INVALID/PROPAGATED 和未知定位状态不参与更新。
SINGLE/OK 使用普通 FIX 下限，PSRDIFF/PPP 使用差分下限，RTK_FLOAT 使用浮点下限，RTK_INTEGER/GOOD 使用固定解下限。
这些下限是工程调参，不是接收机精度承诺；当前只使用协方差对角线，不融合非对角相关项。
其他传感器的 `Observation::max_nis_` 默认无限，原有更新行为保留。
`Observation::update_status_ == UpdateStatus::kInnovationRejected` 表示创新检验拒绝；`nis_` 保留本次计算值，运行时不增加 Rerun 诊断曲线。

坐标转换统一使用 `CoordinateTrans::GetInstance()`，前端和可视化均不持有转换器成员。
构造函数私有，原点由初始化器通过 `std::call_once` 固定；`ProjectPosition` 只读取已提交原点，不再自动创建。
后续不能覆盖原点，INS 也不能设置原点。MSL 输入使用固定基准下的相对 MSL 高程；
INS 与 GNSS 共用地理原点，高度基准差按原点时刻单独处理；不拟合轨迹、不用真值修正滤波输入。
Urban01 GPSFix 是 INS 辅助驱动输出，相邻样本可能相关；精度对照采用不参与滤波的后处理 INS，
SDK 输出与可视化统一使用 ENU，并单独将 INS 对齐到估计的初始化起点。原始绝对航向误差需从 SDK 输出或离线 CSV 评估。

## ESKF 更新

`Filter::Update` 直接遍历持久观测历史，按 `PredictTo` → `Correct` → `Predictor::SetState` 执行。
前端每轮完成 IMU 和观测处理后，只将最早修改时刻之后的历史区间送往可视化；直接传递内部 ENU 历史，不再创建临时坐标转换状态 map。
ESKF 的误差注入、Joseph 协方差更新及姿态误差重置保留。
ESKF 数值更新已合并进 `Filter`，不再单独维护更新器类或完整先验/后验诊断快照。
`Observation` 仅新增 `update_status_` 和 `nis_` 两个轻量结果；原始测量及模型仍保存在观测历史中，
残差和雅可比在每次处理时临时生成。每次历史重算都会清除旧结果并重新计算，
早期失败的 NIS 为 NaN，创新拒绝则保留有限 NIS，成功更新标记为 `kAccepted`。
`Filter::Update` 可返回本次提交观测的诊断指针，在下一次修改滤波器之前读取。
成功调用 `Observation::Linearize` 也会使旧更新结果失效；观测结构自身不修改滤波状态或协方差。

## GNSS 架构验证

逐帧构造初值及主线程安装、低质量与转弯拒绝、IMU 缺口、GNSS 略超前时的有界时间对齐、超时帧丢弃及固定原点复位保留、
三维观测的全部 15 列雅可比、状态/std 噪声、整帧异常拒绝、关闭持续融合时的独立初始化，
以及 IMU 持续递推、随机迟到/按序处理一致性、历史观测重用与窗口边界处理均通过数值检查。
Urban01 前 180 秒、35999 帧 IMU、3000 条轮速和 8281 条 GPSFix 的 5 倍速输入回放通过。

图像/点云接入已通过真实 ROS CDR 消息检查：1280×720 压缩图像、PointCloud2 大小端和行填充、
非有限点过滤与有符号逐点时间对齐、完整最新帧持有、显示帧字节上限及独立关闭显示。
180 秒、5 倍速融合回放中同时送入第 110–120 秒的 300 帧真实图像和 99 帧 VLP-16 点云，
最终状态追至最新 IMU；显示记录包含图像、局部点云及原有位姿/RPY。这是文件输出验证，未测量 Windows Viewer 显示延迟。

## 历史 GNSS 融合短段对照（本次架构和质量门限调整前）

Urban01 前 180 秒数据以 5 倍速分别回放启用/关闭 `gnss_position.enabled` 两种配置，
两组均使用 GNSS 初始化、相同的轮速/NHC 和过程噪声，初始化种子时间一致。
输入为 35999 帧 IMU、3000 条轮速、8281 条 GPSFix；约 109.26 秒满足运动条件后初始化。
以下统计初始化后约 109.3–179.9 秒的共同 20 Hz 网格（1414 点），
与后处理 INS 同时刻插值比较，统一 ENU 并仅做初始平移，不进行 yaw/尺度/全轨迹拟合。

| 指标 | GNSS 仅初始化 | 持续 GNSS 位置融合 |
|---|---:|---:|
| 位置 RMSE | 42.02 m | 2.78 m |
| 水平位置 RMSE | 41.99 m | 2.77 m |
| 高程 RMSE | 1.78 m | 0.20 m |
| 对比段末位置误差 | 109.57 m | 3.79 m |
| yaw RMSE | 13.21° | 4.11° |

初始运动航向约 110.35°，参考约 125.15°；旧的初始 yaw 拟合会掩盖这项误差，
并使 GNSS 后续将航向纠正到 ENU 时出现假性偏离；该段历史评测改为只对齐原点，当前显示策略已独立调整。
这些数字为单段回放结果，不代表完整 8.7 km 精度；真值未参与初始化、噪声设定或滤波更新。
该历史版本的数值检查覆盖全部 15 列杆臂雅可比、状态/标准差权重、XY/Z 分别拒绝跳点、
位置型 GNSS 在无轮速时推动递推、重复/过期测量，以及迟到与按序观测重放的一致性。

## 历史 NavINST 验证结果（DR 初始化与精简可视化前）

两套序列均通过原生 ROS2 短包验证。Urban01 前 180 秒、3 倍速重放中，
3000 条 OBD/车辆约束联合观测完成 ESKF 更新，9001 帧 INS 参考、38987 个状态/协方差快照
及匹配误差被记录。采用相同的固定初始 yaw/平移对齐，不做全轨迹拟合或尺度拟合：

| 指标 | 原 IMU+OBD 配置 | 当前 FLU + 静止初始化 + 车辆软约束 |
|---|---:|---:|
| 180 秒末位置误差 | 785.50 m | 15.78 m |
| 180 秒末 Z 误差绝对值 | 17.74 m | 1.94 m |
| 180 秒末 yaw 误差绝对值 | 159.32° | 2.31° |
| 前 60 秒静止段最大位置误差 | 105.66 m | 0.00431 m |

INS 始终只作参考，不进入滤波或零偏初始化。当前仍有明显运动段误差，
该历史版本中相机、LiDAR 与 GNSS 未参与观测更新；这些数字不是全 Urban01 8.7 km 的评测结果，也不代表当前 GNSS 初始化版本的精度。

输入与外参检查还包括：180 帧图像的尺寸/颜色、60 帧点云的标定变换、
INS 姿态与独立 NovAtel ROS 公式的一致性；Urban/Indoor 的 IMU Z 角速度相对参考差分的比例
分别约 0.999 与 1.00018。前左上变换已通过递推、轮速更新及协方差的坐标等价性检查；
该测试同时确认单纯水平换轴不会改变 Z 递推。合成静止偏差用例验证十秒无漂移，
1 rad/s 积分 0.1 秒得到 0.1 rad，上坡用例保留正的世界竖向速度。历史回滚和内存检查通过。

## 编译速度与缓存

日常直接执行 `bash scripts/build.sh`，脚本按 CPU/内存自动选择并行度（最多 8 路），
可用 `BUILD_JOBS=4 bash scripts/build.sh` 覆盖。已有 Makefiles 构建目录继续复用，首次新目录有 Ninja 时自动使用 Ninja。
同一构建目录的并发构建会串行等待，避免两个进程同时写对象文件。
脚本同时设置 `CMAKE_BUILD_PARALLEL_LEVEL` 和 `MAKEFLAGS`，防止 colcon 自动追加 CPU 数量覆盖 `BUILD_JOBS`。

Rerun 源码及预编译 C 库保存在 `third_party/rerun_cpp_sdk/`；Arrow 18.0.0、xsimd 13.0.0、
mimalloc 2.0.6 的原始源码包保存在 `third_party/archives/`，配置时检查 SHA256。
正常构建完全使用本地源码，不再访问下载站点；缺包立即报错。无需手动准备 `.cache/downloads`。

Rerun/Arrow 使用独立的 CMake 构建目录 `.cache/dependencies/rerun-<工具链配置指纹>/build/`，
保留自己的对象文件和 Ninja 依赖数据库。清理应用 `build/` 或切换主项目 Makefiles/Ninja 后，
仍复用第三方产物；主项目头文件改变也不会连带重编第三方。
首次源码构建仍需时间，之后每次只执行很短的增量检查，不会跳过真正的第三方源码修改。
编译器、架构、构建模式和已记录的编译选项不同会分别缓存。
不要为日常修改清理 `.cache/dependencies`；迁移位置可传 `-DMSFSLAM_DEPENDENCY_CACHE=/path/to/cache`。
依赖版本、许可证和构建入口详见 [third_party/README.md](third_party/README.md)。

默认保持 `RelWithDebInfo` 的 `-O2`，使用 `-g1` 保留调试行号和调用栈，减少 Eigen 模板的调试信息生成。
需要查看完整局部变量时执行 `bash scripts/build.sh -DMSFSLAM_FULL_DEBUG_INFO=ON`；
切回快速编译用 `-DMSFSLAM_FULL_DEBUG_INFO=OFF`。`Debug` 配置不受此开关影响。
SDK 默认预编译常用 Eigen 头，可通过 `-DMSFSLAM_PRECOMPILE_HEADERS=OFF` 关闭。

检测到 `ccache` 时自动启用，缓存默认保存在 `.cache/ccache`；可选安装命令为 `sudo apt-get install ccache`。
算法检查默认关闭，按需使用 `-DMSFSLAM_BUILD_ALGORITHM_CHECKS=ON`，日常可显式设为 `OFF`。

## 开发

- SDK 新增 `.cpp`：添加到 `src/sdk/CMakeLists.txt` 的 `add_library`。
- ROS 适配新增 `.cpp`：添加到主 CMake 的 `add_executable`。
- 新依赖：在对应 CMake 中补充 `find_package` 和链接规则。
- 日志直接使用 glog 的 `LOG(INFO/WARNING/ERROR)`，程序入口负责初始化和关闭。
- nvim 使用本机 clangd，`.clangd` 直接指向构建目录，无需复制或合并编译数据库；`.clang-format` 提供格式规则。首次构建后重启 LSP。

数值算法检查位于 `scripts/dev/checks`，通过 `MSFSLAM_BUILD_ALGORITHM_CHECKS` 按需构建；不默认运行耗时回放。

ENU 融合日志每约 5 秒传感器时间输出 GNSS 接受/拒绝数、最近 NIS、激光接受数、窗口内最大位置/航向修正和位置标准差，用于区分观测更新跳变与显示采样缺口。当前迭代激光约束仅在保存的近邻候选中重新匹配，不是全图搜索，也不等同于固定滞后轨迹平滑。

逐点几何残差另外包含同帧共享的配准扰动：`registration_position_std_m` 默认 0.1 m，`registration_rotation_std_deg` 默认 0.5°。这些是可调的保守初值，不是传感器标定精度。通过消去六维共享扰动，将几何信息替换为 `I_eff = I - I(C_frame^-1 + I)^-1 I`，避免几千个相关点把单帧位姿协方差压到毫米级。该处理不要求几何信息满秩；与逐点噪声、鲁棒权重共同使用，不替代 GNSS 创新门限。局部地图在达到 100 帧上限后一次淘汰至 90 帧，降低反复重建的开销，独立全局地图不裁剪。

本版回灌验证：Urban01 前 270 秒（包含第 253 秒起约 6°/s 的转弯），开启轨迹/地图输出、关闭位姿保存；最终初始化仍约在第 148.7 秒完成，随后融合统计最后一轮为 GNSS 接受 5531 次、拒绝 0 次；完整 INS 显示轨迹 5401 点。该检查未播放相机图像，点云组帧使用缺图像时的固定时间窗口回退。状态采样的转弯位置/速度步进残差最大约 5 mm，只用于排查更新跳变，不等同于绝对定位精度。

当前 GNSS 增权、正常重力、MSL 高程曲率和 ENU 真值对齐的实现取舍及回灌对比，见 [GNSS 与重力检查记录](docs/gnss_gravity_review.md)。
