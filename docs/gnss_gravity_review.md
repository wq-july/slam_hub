> 本文的 INS 100m 显示对齐及其配置是历史版本；当前实现见 [统一 ENU 初始化](unified_enu_initialization.md)。重力和 GNSS 权重说明仍适用。

# GNSS、高程、重力与 INS 显示对齐

## 参考工程的取舍

参考目录：`/mnt/c/Users/15317/Desktop/code/localization_sdk`，只读检查，未修改该工程。

| 参考实现 | 本次借鉴 |
| --- | --- |
| `module/src/gnss/gnss_locator.cpp` 中按轴构造位置协方差及缩放 | 新增 `gnss_position.std_scale`，显式区分手动权重和接收机报告精度 |
| `module/src/multi_sensor_fusion/msf_core_imu.cpp::CheckPcovRange` | 可配置的可信位置先验下限，合同缩放完整协方差，保留交叉项和半正定性 |
| `module/src/imu/sins.cpp::UpdateGeoParams` | 通过地理位置确定正常重力，整条惯性链路共享同一参数 |
| `module/src/initialization/initialization.cpp` 的质量、同步、PVA 初始化阶段 | 继续分离质量门限、时刻配对和运动可观性；保留现有 IMU/LiDAR/GNSS 联合窗口，不引入 DR 依赖 |

该工程的 IMU 融合主线使用 LLA/NED、不同误差态和导航地球参数，不能直接搬入当前 ENU 误差态。
其部分实现使用 `gravity_norm=9.806` 再乘正常重力纬度因子；Somigliana 公式的赤道基值应为
`9.7803253359`，本次采用 [USGS 给出的 WGS84 参数](https://pubs.usgs.gov/of/2006/1204/Gravity/computations.pdf)。
参考工程的 GNSS 航向也不能作为独立观测直接接入本包：NavINST GPSFix 的运动量来自惯导辅助解。

## 重力和初始化

```yaml
gravity:
  use_geodetic: true
  magnitude_mps2: 9.80665
```

正常重力采用纬度模型和一阶高度修正；无位置时使用显式回退值。Urban01 初始位置计算约为 `9.80525 m/s²`。
MSL 输入高度用于正常重力的一阶近似，未借用 INS 的椭球高改变 GNSS 高程基准；未知大地水准面高度会产生小的模型残差。

`SensorState.gravity_` 保存会话使用的 ENU 重力参数。中值/RK4 预测、初始化预积分因子、关键帧重建和点云去畸变使用同一参数，历史快照携带该参数。
静止初始化给出比力模长方向的加速度零偏初值 `ba = mean_acc + Rᵀg`，随后仍由运动窗口估计姿态和零偏。
重力是地理模型参数，残余误差由 `ba` 等状态承担，没有把不可分辨的静止重力误差与加速度零偏同时自由估计。滤波误差态现扩展为 16 维：原有 15 维惯性状态加轮速尺度，参见 [轮速状态与 yaw 排查](stationary_submaps.md)。
本次也没有实现完整 SINS 的地球自转、运输角速率或地球重力场异常模型。

## GNSS 权重和高程

```yaml
gnss_position:
  std_scale: [0.5, 0.5, 0.25]
  prior_position_std_floor_m: [0.1, 0.1, 0.15]
```

使用 `sigma_used = max(receiver_std, status_floor) * std_scale`，因此手动将水平测量协方差乘以 1/4、高程乘以 1/16。
`std_scale` 默认 `[1,1,1]`；本次手动增强只配置在 Urban01，未修改接收机原始 std 或初始化质量上限 `[5,5,10] m`。
缩小该参数意味着相信观测更多，不代表接收机物理精度得到提高。三维观测及创新门限继续保留。

可信位置观测更新前可用 `P <- D P D` 恢复先验位置标准差，避免先前几何更新把 GNSS 卡在过小的增益上。
默认先验下限为零（关闭），Urban01 手动设为上面的数值。它是调参策略，不是严格贝叶斯后验下限；拒绝观测不提交这次先验膨胀。
日志新增 GNSS 更新后的 ENU 各轴残差和实际使用的标准差。

MSL 高程投影保留 ECEF→ENU 的曲率项，再加原始 MSL 高差。此前直接以高差覆盖 ENU Up，
会与 INS 的完整 ENU 投影产生随距离增长的差异。同一高程表面在约 1 km 距离处应有约 8 cm 的 ENU 曲率差，10 km 约 8 m。
这是局部固定高程基准近似，不是完整的逐点大地水准面转换。

## INS 对齐

```yaml
visualization:
  ins_alignment:
    estimate_yaw: false
    distance_m: 100
```

滤波与地理真值已经都是 ENU，默认保持 `R=I`，只固定初始化位置平移：`t=p_est(t0)-p_ins(t0)`。
累计 100 m 仍用来检查和记录后续轨迹残差，不再把早期估计误差拟合成真值轨迹的永久旋转。
此前约 2.38° 的显示旋转，在 1 km 处可以产生约 42 m 的视觉偏差。
原生参考地图坐标与 ENU 不同的配置（例如 M3DGR）可显式设置 `estimate_yaw: true`，继续使用锚定起点的轨迹 yaw 拟合。
显示和离线真值对齐复用同一配置；元数据记录 `alignment_mode`、`estimate_yaw` 和 `gravity_enu_mps2`。
固定起点平移也会改变绝对误差的显示，绝对 ENU 精度应使用未对齐真值评估。

## 本轮验证

前后使用 Urban01 同一段前 270 秒原始数据，包含约第 253 秒的转弯，数据为 IMU、GNSS、LiDAR、INS；
没有回放相机和轮速，点云采用固定窗口回退。以下统计窗口是最终初始化后的同一时段，共 1203 个 SDK 状态快照。

| 指标 | 修改前 | 修改后 |
| --- | ---: | ---: |
| 对 GNSS 水平天线位置残差 RMS | 3.14 m | 1.51 m |
| 对 GNSS 高程残差 RMS | 1.35 m | 0.16 m |
| 转弯段对 GNSS 水平残差 RMS | 3.30 m | 1.79 m |
| 对齐 INS 的显示末段三维差距 | 38.69 m | 2.18 m |

修改前快照只保留 yaw，天线补偿忽略了很小的 roll/pitch 分量；修改后使用完整四元数。
这些是整组修改后的回灌对比，不能把收益单独归因于重力、权重或显示修正；GNSS 一致性指标也不等同于绝对真值精度。
数值检查覆盖正常重力参考值、非默认重力的中值/RK4 静止传播、10 km MSL/ENU 曲率、各轴权重、先验膨胀、历史回放、地图存储和两种 INS 显示模式。
