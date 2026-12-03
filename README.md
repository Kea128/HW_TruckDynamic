# TruckModel

卡车—半挂车铰接单轨模型与横向 MPC Studio。核心库是无第三方依赖的 C++17；
Windows 下额外构建实时可视化 `truck_mpc_demo`。

内部一律 SI：长度 m、质量 kg、角度 **rad**、角速度 rad/s、力 N、刚度 N/rad。
面板上的度只是显示换算。

| 模块 | 状态 | 作用 |
|---|---|---|
| 非线性运动学 (K5/K6) | 库 | 铰接点几何、\(\dot\phi\) |
| 线性 Plant (K27) | 库 / Demo 真值 | \(z=[v_{y1},r_1,r_2,\phi]^\top\) |
| 误差 MPC (K38) | 库 / Demo 控制 | \(x_c=[e_y,\dot e_y,e_\psi,\dot e_\psi,\phi,\dot\phi]^\top\) |
| Delayed EKF | 库 / Demo 可选 | 10 Hz、100–400 ms 时延雷达铰接角融合 |
| 侧偏刚度估计 | 库 / 单文件实现 | \(C_{1f},C_{1r},C_{2r}\) 的离线标定（默认：PSO 直接搜索三轴刚度；高精度选项：先验 + 稳态梯度回归 + PSO + 预测误差法 + 多步精修）与在线辨识（PSO 周期批处理优先、在线辨识器兜底）；`standalone/` 为只依赖标准库的单文件实现 |
| 多轴组项 | 库 | `Parameters::tractorRearGroupRadius / semitrailerGroupRadius`，默认 0 即原 (K27) |

## 文档

按这个顺序读即可上手；公式不要改符号。

| 文件 | 内容 |
|---|---|
| [`docs/1_truck_model_key_formula.md`](docs/1_truck_model_key_formula.md) | 几何、K5/K27/MPC 矩阵（实现对照） |
| [`docs/2_truck_model_derivation.md`](docs/2_truck_model_derivation.md) | 逐式推导 |
| [`docs/3_articulation_fusion_filter.md`](docs/3_articulation_fusion_filter.md) | **Delayed EKF：两种过程模型对照推导、接口、调参、移植清单、验收** |
| [`docs/4_hitch_force_free_derivation.md`](docs/4_hitch_force_free_derivation.md) | 不经铰接力的精确平面方程 (W43)–(W49) |
| [`docs/5_cornering_stiffness_estimation.md`](docs/5_cornering_stiffness_estimation.md) | **侧偏刚度估计：原理、逐步推导、推荐方案（PSO 直接搜索三轴刚度）与工程流程、高精度流水线、21 种方案比选、在线辨识（PSO 优先的混合方案）、真值仿真验证、移植清单与全部单文件代码（附录 D–F；自含，只沿用 docs/1、docs/2 的参数定义）** |
| [`docs/6_truck_model_longitudinal_key_formula.md`](docs/6_truck_model_longitudinal_key_formula.md) | 计入铰接纵向力 \(F_{h,x1,0}\) 的关键公式、矩阵与稳态/临界车速闭式解 |
| [`docs/7_truck_model_longitudinal_derivation.md`](docs/7_truck_model_longitudinal_derivation.md) | 计入铰接纵向力的完整推导、适用边界、数值对比与独立校核 |
| [`docs/10_longitudinal_model_migration.md`](docs/10_longitudinal_model_migration.md) | **从 docs/1 模型升级至 docs/6 模型的自含迁移交接规格与验收测试向量** |
| [`docs/11_pso_online_stiffness_identification.md`](docs/11_pso_online_stiffness_identification.md) | **只做 PSO 在线辨识侧偏刚度（不考虑横坡）的自含精简迁移版：PSO 周期批处理（带挂三轴、不带挂两轴自动切换）的原理、公式、接口、配置、平路仿真结果与迁移步骤，附两个单文件头文件及其自测（附录 B–E）** |
| [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) | Dear ImGui / ImPlot |

把融合滤波器接到其他工作区时，以第 3 份文档为准：在**已有 EKF 类上扩充**铰接角模型与时延重传播，不要另起滤波核或另起状态维。

## 环境

- Windows 10/11 或 Server，CMake ≥ 3.16，C++17 编译器（MSVC 或 MinGW-w64 GCC 均可；
  2.9.3 的发布包用 GCC 13.2 构建）
- 配置 Studio 时 CMake 会下载 ImGui v1.92.9、ImPlot v0.17（需能访问 GitHub）
- 只编核心库、不编界面：`-DTRUCK_MODEL_BUILD_DEMO=OFF`
- 编核心库与 Demo 会话、但跳过 ImGui 界面（无需 DirectX 或联网，可在 GCC/Clang 下跑全部测试）：
  `-DTRUCK_MODEL_BUILD_STUDIO=OFF`

## 构建与测试

在仓库根目录：

```powershell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

通过后应有 7 个目标：`truck_model_tests`、`truck_standalone_identifier_tests`、`truck_standalone_pso_tests`、`truck_standalone_online_tests`、
`truck_standalone_hybrid_tests`、`truck_stiffness_tests` 与 `truck_mpc_demo_tests`。
不需要刚度研究工具时加 `-DTRUCK_MODEL_BUILD_STIFFNESS_STUDY=OFF`。可执行文件一般在：

```
build\Release\truck_mpc_demo.exe
```

单配置生成器则可能是 `build\truck_mpc_demo.exe`。

## 五分钟跑通 Studio

```powershell
cmake --build build --config Release --target truck_mpc_demo
.\build\Release\truck_mpc_demo.exe
```

| 操作 | 作用 |
|---|---|
| 运行 / 空格 | 开始或暂停 |
| 重置 / `R` | 回到初始状态（含 EKF 与雷达队列） |
| `Esc` | 退出 |
| 画布右键拖、滚轮 | 平移、缩放 |
| 绘制轨迹 | 按住左键画线 → 看绿色预览 → **确认轨迹** |

默认是 **S 形路径跟踪**，巡航 15 m/s，曲率自适应降速。过弯看左侧车体和右侧
\(e_y,e_\psi,\phi\) 曲线即可。

路径过短、曲率超过约 \(0.08\,\mathrm{m}^{-1}\)，或当前车速下转不过去，会被拒绝；
按提示降低巡航车速后再确认，不必重画。横向误差很大时只警告，不会停机；出现
NaN 才会安全停止。

### 打开铰接角雷达融合

左侧「铰接角雷达融合」有三个**相互正交**的开关，先分清再动手：

| 开关 | 作用 | 说明 |
|---|---|---|
| **a 启用融合滤波** | 跑滤波器 | 过程模型在「a 过程模型」里选 |
| **b MPC 使用融合结果** | 控制器读估计值 | 关闭时控制器读 Plant 真值，**滤波器照常跑** |
| **c 启用对照估计器** | 第二个滤波器 | 吃同样的扫描和输入，**永不进回路** |

b 和 c 都依赖 a，a 关闭时会自动置灰。

推荐顺序：

1. 勾选 **a 启用融合滤波**，其余两个先不开
2. 雷达周期 `0.1` s（10 Hz）
3. 时延：工程值 **最小 0.1 / 最大 0.4** s（面板允许最大 0.5 s）
4. 雷达噪声按感知标定填（仿真常用 3°–4°）
5. 勾选 **R 跟随雷达噪声**
6. **历史窗必须不小于最大时延加两个控制周期**：默认已是 **0.55 s**，面板可调。
   一个周期给投递量化，另一个给 `trim()`（它一发现跨度合规就停，最后那次弹出会
   砍掉整整一帧）。小于 `lidarDelayMax + 2 * mpc.sampleTime` 时会在应用参数时
   直接报错，不会静默丢包
7. 应用参数后 **重置**，再运行
8. 此时 b 是关的，控制器仍用 Plant 真值 —— 这是**评估滤波质量**的正确姿势：
   估计曲线该贴住 Plant，雷达该明显滞后，而且控制器不会对估计误差作出反应
9. 确认精度达标后再打开 **b**，观察估计进回路的效果

比较两个过程模型时打开 **c**，在「c 过程模型」里选另一个
（见[融合文档](docs/3_articulation_fusion_filter.md)第 4 章的取舍表、第 6 章的
动力学推导、第 13 章的开关语义）。

> **自检**：a 和 c 选**同一**过程模型时，两条估计曲线必须完全重合。
> 不重合说明接线有问题。

**注意 b 的语义**：只有 b 打开时 MPC 才吃 \(\hat\phi,\hat{\dot\phi}\)；
b 关闭时 MPC 吃的是 Plant 真值，滤波结果只进遥测和日志。
无论哪种，MPC 都不会直接吃迟到的雷达读数。

点 **导出本次记录**，或运行结束/故障时，写入 `runs/YYYYMMDD_HHMMSS/`：

- `settings.txt` 车型、MPC、雷达、EKF
- `timeseries.csv` 逐步 Plant / 控制 / 雷达 / EKF
- `mpc_horizon.csv`、`path.csv`

接受率要用 `lidar_*_count` 逐包计数列，不要用布尔列 —— 一个控制拍可能处理多包，
布尔列描述不了。开关 a 打开时，`ekf_r2`、`ekf_r2_kin`、`ekf_b_r2` 三列恒满足
\(\hat r_2=r_{2,\text{kin}}+\hat b_{r2}\)，可当日志自检（a 关闭时 `ekf_r2` 填 Plant
真值、另两列为 0，恒等式不成立；列的含义见融合文档 5.5.2，注意 `ekf_P_br2` 的语义
随过程模型而变）。
`shadow_*` 那几列表头始终存在；c 关闭时它们只是与主滤波器同值，不是缺列。
该目录是运行产物，不要提交 git。

### 铰接角参考（可选）

「铰接角参考」可设正弦 / 周期阶跃 / 手绘 \(\phi_{\mathrm{ref}}(t)\)。
**铰接角跟踪实验**会把路径权重置零，让转角去跟 \(\phi_{\mathrm{ref}}\)。

**不要用它当融合验收。** 开关 b 打开时，这条闭环会把估计器的幅值偏差放大成
Plant 的真实超调：运动学模型的估计只读到真值的 0.865，控制器把估计压到参考，
真实铰接角就被抬到参考的 \(1/0.865=1.156\) 倍。b 关闭时同一滤波器的偏差不变，
但 Plant 完全不超调（0.992）。也就是说这个实验测的是"估计器偏差 × 控制器增益"，
不是估计精度（融合文档 14.2）。验收要用 b 关闭的开环配置（融合文档 14.1）。
路径跟踪不受影响。

## 库用法

头文件在 `include/truck_model/`。核心库不依赖 ImGui。

### 动力学与 MPC

```cpp
#include "truck_model/articulated_vehicle.hpp"
#include "truck_model/linear_discretization.hpp"
#include "truck_model/lateral_mpc.hpp"

truck_model::Parameters p;
p.m1 = 8000; p.iz1 = 25000; p.a1 = 1.5; p.b1 = 2.5;
p.c1f = 220000; p.c1r = 300000;
p.m2 = 18000; p.iz2 = 140000; p.a2 = 4; p.b2 = 3; p.c2r = 500000;
p.d1 = p.b1;   // 铰接点在后轴，(K5)→(K6)
p.vx = 15;

const auto plant = truck_model::buildDynamicModel(p);   // 4 状态 K27
const auto error = truck_model::buildErrorModel(p);     // 6 状态 MPC
truck_model::LateralMpc mpc(error);
const auto step = mpc.update(xc, curvaturePreview);     // 转角 rad
```

`discretizeZeroOrderHold()` 可单独做 ZOH；`LateralMpc` 内部已使用同一实现。

### Delayed EKF（实车对接）

```cpp
#include "truck_model/articulation_estimator.hpp"

truck_model::ArticulationEstimatorConfig cfg;
// >= 滤波器可见的最大扫描年龄 + 2 个控制周期（融合文档 9.6）
cfg.historyHorizon = 0.55;
cfg.measurementVariance = sigma * sigma;   // 雷达噪声 rad²
// 默认 kinematic：过程方程只用几何尺寸，不受载重影响（configure 仍会校验完整的
// Parameters，质量、惯量、刚度要填合法值）。载荷参数可信时可换 dynamic，
// 它的 phiDot 明显更准，代价是对 m2/I2/C2r 敏感（融合文档第 4、6 章）。
cfg.processModel = truck_model::ArticulationProcessModel::kinematic;
truck_model::ArticulationEstimator ekf(p, cfg);
ekf.reset(t0, phi0);   // 必须先 reset，未 reset 就 predict 会抛 logic_error

// 每个 IMU/控制拍（≥20 Hz）；时间不得倒退，否则抛 invalid_argument
truck_model::ArticulationInputs u;
u.time = t; u.truckYawRate = r1_imu; u.speed = U; u.steering = delta;
ekf.predict(u);

// 雷达到达时（同一拍内放在 predict 之后）：stamp 必须是扫描时刻，不是到达时刻
truck_model::ArticulationLidarMeasurement z;
z.stamp = t_scan;
z.articulation = phi_lidar;  // rad
ekf.updateLidar(z);          // 坏包返回结局码，不抛异常

const auto& e = ekf.estimate();
// e.articulation, e.articulationRate  → 写入 MPC 的 xc[4], xc[5]
```

几何 \(a_2,b_2,b_1,d_1\) 必须与实车一致。\(R\) 必须与**实际量测误差**同量级 ——
注意是实际误差而不是传感器噪声，两者在下面这种情况下差很多。

> **移植第一件事：确认你拿不拿得到可信的逐帧扫描时间戳。**
> 拿得到，上面的代码直接可用。拿不到（只知道时延大致范围），就不能只在回调里
> 减一个常数、再沿用固定的 \(R\)：最低做法是以 `到达时刻 - 标称时延` 为锚点，在该
> 历史点的更新前先验上按融合文档 (F22) 做定时量测更新。标称时延已离线标定到
> 残余均值约为 0 时，这一步只是把 \(R\) 换成有效方差；否则还要修正预测量测和量测
> 雅可比。若能拿到帧序号或未同步的源时间戳，应优先重建扫描时间网格，逐帧抖动可以
> 降一个数量级；公共偏移仍需最小时延等先验来锚定。这些情况 B 能力本库**都未实现**，
> 完整设计与原型数据见融合文档第 18 章。

完整公式、门限、coasting、移植清单：[`docs/3_articulation_fusion_filter.md`](docs/3_articulation_fusion_filter.md)。

### 侧偏刚度：离线标定与在线辨识

只依赖量产传感器：转角、牵引车横摆角速度、侧向加速度、车速，以及只有到达时刻的雷达铰接角；
不使用其他估计器（包括铰接角 EKF）的输出。

默认的离线标定只有两步：每段数据开头的直行段给出转角、陀螺、雷达零偏；PSO 在物理范围内直接搜索
三个整轴刚度 \(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r},\ln C_{2r}]\)（再用几步 Levenberg–Marquardt 精修），适应度是 (K27) 从直行起整段开环仿真的输出误差，
雷达按已知的平均时延（`lidarDelay`，规格值；数据包带扫描时刻时为 0）对齐，加速度计比例与零偏闭式消去。

```cpp
#include "truck_model/stiffness_direct_calibration.hpp"
#include "truck_model/online_stiffness_adapter.hpp"

// 离线：试验场分段数据（每段以 ≥ 2 s 直行开头）→ 三刚度、不确定度、加速度计比例与零偏
truck_model::DirectCalibrationConfig cal;          // 传感器噪声按实车填写
cal.imuLeverArm = imuAheadOfTractorCg;             // IMU 在牵引车质心前方的距离 [m]
cal.lidarDelay = lidarMeanDelayFromSpec;           // 已知的雷达平均时延 [s]
const auto result = truck_model::calibrateCorneringStiffnessDirect(vehicle, segments, cal);

// 在线适配器（可选，从离线标定出发、每趟录入载荷；量产车的在线辨识见下文）：每个控制周期喂数据，发布值变化时重建模型
truck_model::OnlineAdapterConfig online;
online.gradient.yawRateBias = gyroBiasAtStandstill;  // 停车 30 s 的陀螺均值
online.gradient.accelerometerScale = result.accelerometerScale;
online.gradient.accelerometerBias = result.accelerometerBias;
online.lidarDelay = result.lidarDelay;
truck_model::OnlineCorneringStiffnessAdapter adapter(
    vehicle, result.coordinates, result.coordinateCovariance, online);
adapter.setVehicle(vehicleWithThisPayload);        // 每趟录入载荷
adapter.addSample(sample);
adapter.addLidar(packet);
if (adapter.poll(now)) { rebuildModels(adapter.parameters()); }
```

半挂车是多轴组时要填 `semitrailerGroupRadius`（三轴等距 \(s\) 为 \(s\sqrt{2/3}\)），漏填会使 \(C_{2r}\) 偏约 +67%，
残差却几乎不变。

精度要求更高时用五级流水线 `calibrateCorneringStiffness`（`stiffness_identification.hpp`，docs/5 附录 B）：
真值仿真的 4 组数据上三轴误差 RMS 3.66%（默认方案 4.42%），2 s 预测误差两者相当。它需要静止陀螺零偏，
辨识用的过程噪声必须保持小量级（默认值即是，不要换成状态估计常用的大值）：

```cpp
#include "truck_model/stiffness_identification.hpp"

truck_model::CalibrationConfig pipeline;
pipeline.gradient.yawRateBias = gyroBiasAtStandstill;   // 必须
const auto precise = truck_model::calibrateCorneringStiffness(vehicle, segments, pipeline);
// precise.coordinates / coordinateCovariance 同样可作为在线层的起点
```

量产车上的在线辨识不需离线标定，优先用 PSO 周期批处理 `PeriodicDirectIdentifier`（`periodic_direct_identifier.hpp`，不带挂用
`calibrateTractorStiffnessDirect`）：在车上周期性地对最近的直行起始段重跑默认方案，结果通过两道门限才发布（加速度计归一化残差
`maximumAccelerometerResidual` ≤ 1.2，各刚度的统计 1σ `maximumRelativeStd` ≤ 1.3%；被挡下的批计入 `status().gatedBatches`）。
它不建模横坡，所以与在线辨识器组合成混合方案（docs/5 第 9.11 节）：每个构型阶段内先发布在线辨识器的估计，PSO 发布第一个通过门限的结果后改发布 PSO 的，
直到下一次构型切换（交接后被挡下的批不换回）。
挂接切换场景的仿真中，平路上混合方案每段结束时的 2 s 横向预测与真值刚度相当（不带挂 0.026 m，带挂 0.025 m），优于在线辨识器单独使用（0.027–0.034 m），
铰接角预测两者互有高低；有横坡时 PSO 的批全部被门限挡下，混合方案即在线辨识器（真值刚度的 1.0–1.5 倍）。对比见 docs/5 第 9.10 节（`truck_stiffness_schemes --online`）。
两道门限是在这一仿真上按逐批结果选的：模型误差更大时平路的批的加速度计归一化残差也超过 1.2（docs/5 表 8-2 的试验场数据上为 1.34–1.40），
所以要在目标车的平路数据上重新整定（docs/5 附录 E.4 第 5 步），否则 PSO 可能永远不交接，混合方案退化为在线辨识器。
库中没有混合类：规则由调用方组合两个类实现，或用下面的单文件实现。

在线辨识器 `OnlineStiffnessIdentifier`（`online_stiffness_identifier.hpp`，docs/5 第 9.1–9.9 节）从轮胎数据先验出发；
带挂时估三轴刚度，不带挂时估 \(C_{1f},C_{1r}\)，挂接状态由整车给出，半挂车质量取总质量估计减牵引车标称质量，换挂时半挂车从先验重新开始：

```cpp
#include "truck_model/online_stiffness_identifier.hpp"

truck_model::OnlineIdentifierConfig online;
online.gradient.yawRateBias = gyroBiasAtStandstill;
truck_model::OnlineStiffnessIdentifier identifier(vehicle, truck_model::VehicleConfiguration::semitrailer,
                                                  online, storedMemory);  // 上次下电保存的 memory()
// 每个控制周期：setConfiguration(挂接状态)、setTotalMass(总质量估计)、addSample、addLidar、poll
// identifier.parameters()：当前构型的参数与刚度（不带挂时 m2 = c2r = 0）
```

不想在目标工程中引入本库时，用 `standalone/` 的单文件实现（只依赖 C++17 标准库，函数单出口、不抛异常，自测不需要真值车；源码与迁移步骤在 docs/5 附录 D–F）：

| 头文件 | 类 | 内容 | 自测（CTest 目标） |
|---|---|---|---|
| `standalone/cornering_stiffness_identifier.hpp` | `csi::CorneringStiffnessIdentifier` | 默认离线标定（带挂三参数、不带挂两参数）与在线层的公共基础，与 `calibrateCorneringStiffnessDirect` 逐位一致（附录 D） | `truck_standalone_identifier_tests` |
| `standalone/periodic_pso_identifier.hpp` | `csi::PeriodicPsoIdentifier` | PSO 周期批处理与结果门限，异步批处理接口，同步使用时与 `PeriodicDirectIdentifier` 一致（附录 E） | `truck_standalone_pso_tests` |
| `standalone/online_hybrid_identifier.hpp` | `csi::HybridOnlineIdentifier` | 混合方案：PSO 优先、在线辨识器兜底（附录 E） | `truck_standalone_hybrid_tests` |
| `standalone/online_stiffness_identifier.hpp` | `csi::OnlineStiffnessIdentifier` | 在线辨识器，异步窗口求解接口，记忆导出与导入，同步使用时与库逐位相同（附录 F） | `truck_standalone_online_tests` |

在线的三个类可以把批处理与窗口求解交给控制任务之外的线程（`takeJob`/`runJob`/`handBack`/`publish`；混合方案为 `takeBatchJob`、`takeWindowJob` 等）。

全部配置项、试验规程与验收见 [`docs/5_cornering_stiffness_estimation.md`](docs/5_cornering_stiffness_estimation.md)。

研究工具在非线性真值车上端到端复现 docs/5 第 8、9 章（第 9.10、9.11 节除外）与附录 B.7.1–B.7.2 的数据和图（约 5 min），比选工具复现第 8.2 节与附录 C
（实现的 16 种候选方案，约 4.3 min；`--linear` 换成线性真值，`--sensitivity` 做视界、时延、雷达噪声敏感性；
`--direct` 只跑默认方案的变体并与流水线对照，`--direct --sensitivity` 做默认方案的雷达噪声与工况敏感性；
`--online` 做第 9.10、9.11 节三种在线方案的对比与逐批表；
`--ablation` 是默认关闭的实验性选项的开发用对照，结果不进 docs/5）：

```powershell
.\build-stiffness\truck_stiffness_study.exe   --out runs\stiffness_study  --figures docs\images
.\build-stiffness\truck_stiffness_schemes.exe --out runs\scheme_benchmark --figures docs\images
```

加 `--quick` 做冒烟测试。

## 默认演示车型

| 量 | 值 |
|---|---|
| \(m_1,I_1,a_1,b_1\) | 8000 kg，25000 kg·m²，1.5 m，2.5 m |
| \(C_{1f},C_{1r}\) | 2.2×10⁵，3.0×10⁵ N/rad |
| \(m_2,I_2,a_2,b_2\) | 18000 kg，1.4×10⁵ kg·m²，4 m，3 m |
| \(C_{2r},d_1,U\) | 5.0×10⁵ N/rad，\(d_1=b_1\)，15 m/s |
| MPC | \(\Delta t=0.05\) s，\(N=40\)，\(\lvert\delta\rvert\le 0.35\) rad |

这组刚度只用于演示，不能当实车先验：\(C_{1r}\) 约为按轴荷估算值的一半，正是它造成了
17.55 m/s 的临界车速（docs/5 第 3.5 节）。

## 源码地图

```
include/truck_model/     对外头文件（模型、EKF、MPC、参考线、离散化、刚度估计）
src/                     对应实现
examples/mpc_demo/       Studio：会话、雷达时延仿真、日志、ImGui
examples/stiffness_study/ 刚度研究：非线性真值车、工况库、传感器模型、方案比选、SVG 出图
standalone/              单文件刚度辨识：离线标定、PSO 周期批处理、混合方案、在线辨识器（只依赖标准库）与自测
tests/                   模型单测 + Demo/EKF 单测 + 刚度估计单测
docs/                    公式、推导、融合交接、刚度估计
runs/                    本地导出，不入库
```

Studio 相关实现：`demo_session.*`（仿真与雷达队列）、`session_log.*`（导出）、
`demo_imgui.cpp` / `telemetry_panel.*`（界面）、`articulation_reference.*`
（\(\phi_{\mathrm{ref}}\)）。
