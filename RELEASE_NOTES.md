# 未发布：侧偏刚度估计（拟 2.10.0）

新增 \(C_{1f},C_{1r},C_{2r}\) 的离线标定与在线辨识，只依赖量产传感器（转角、牵引车横摆角速度、
侧向加速度、车速、只有到达时刻的雷达铰接角），不使用其他估计器的输出。默认标定是两步的精简方案
（引导段零偏 + PSO 直接搜索三轴刚度，雷达平均时延取已知值），五级流水线保留为高精度选项；量产车的在线辨识优先用 PSO 周期批处理
（结果通过门限才发布），在线辨识器兜底（每个构型阶段内 PSO 第一个通过门限的结果之前由它发布）。完整原理、推导、方案比选、验证与全部单文件代码见
`docs/5_cornering_stiffness_estimation.md`（自含，只沿用 docs/1、docs/2 的参数定义）。发布时再按惯例改写本文件并提升 CMake 版本号。

## 库

- `stiffness_direct_calibration.hpp`（默认标定）：`calibrateCorneringStiffnessDirect` 在 \(C/W\in[2,12]\ \mathrm{rad^{-1}}\)
  的盒内对 \(\ln C_{1f},\ln C_{1r},\ln C_{2r}\) 做 PSO（雷达按已知平均时延 `lidarDelay` 对齐；`estimateLidarDelay` 可选地把时延作第 4 维），
  再做至多 10 步 Levenberg–Marquardt 精修；
  适应度是 (K27) 从每段开头的直行起整段开环仿真的输出误差（横摆角速度、雷达铰接角、加速度计；雷达方差计入时延抖动）。
  车速按 0.01 m/s 分档离散，任何一档 (K27) 失稳（\(\det A_p\le0\)）的候选判为不可行。零偏取直行引导段的均值，
  加速度计比例与零偏闭式消去；结果带 Gauss–Newton 统计标准差、刚度坐标协方差（在线层的输入）、逐通道与逐段归一化残差，
  以及各段引导段相对共同零偏的偏差。准则本身由 `OutputErrorProblem` 提供。`estimateNoiseLevels`、`fitOutputOffsets`、
  `lidarHuberThreshold` 是实验性选项，默认关闭。
- `particle_swarm.hpp`：通用 PSO `particleSwarm`（收缩因子、环形拓扑、相对或绝对停滞判据，随机序列跨工具链一致），
  从 `stiffness_identification` 拆出，原有接口不变。
- `stiffness_model.hpp`：静态轴荷、刚度坐标 \((K_{\rm us},K_{\rm ar},\ell)\) 及雅可比、等效轴距、临界车速、
  物理先验（随载荷变化的侧偏系数 + 转向柔度）。
- `steady_state_gradient.hpp`：准稳态门控、遗忘最小二乘的稳态梯度回归、加速度计比例与零偏标定。
- `stiffness_identification.hpp`（高精度选项）：增广 Kalman 预测误差法（一阶保持、雷达时延等效方差、四个
  传感器偏置为状态），多步预测误差准则 `MultiStepProblem`，Fisher scoring，
  一键离线标定 `calibrateCorneringStiffness`（A 先验 → B 稳态回归 → C PSO → D 预测误差法 → E 多步精修；
  E 级由 `CalibrationConfig::multiStepRefinement` 控制，默认开启，最终协方差计入 D、E 两级之差）。
- `online_stiffness_identifier.hpp`（量产车在线辨识）：`OnlineStiffnessIdentifier` 不需离线标定，从轮胎数据先验出发，
  带挂（三轴）与不带挂（两轴）切换；挂接状态由整车给出，半挂车质量取总质量估计减牵引车标称质量（\(I_2\) 同比缩放）；
  切换时牵引车按载荷敏感性迁移并记住各构型的估计，半挂车从先验重新开始；记忆可跨上电保存。带挂、载荷不变时与在线适配器逐位相同。
  `tractor_prediction_error.hpp`：不带挂的窗口预测误差准则；`buildTractorModel`、`tractorOnlyAxleLoads`、`tractorOnlyEquivalentWheelbase`、
  `buildTractorOnlyPrior`、`priorSlipPerLateralAcceleration`。
- `periodic_direct_identifier.hpp`（推荐的在线方案中优先发布的一方）：默认 PSO 方案的在线周期批处理 `PeriodicDirectIdentifier`（直行起始自动分段、
  按构型批处理、不建模横坡）；结果门限 `maximumAccelerometerResidual`（加速度计归一化残差，默认 1.2）与 `maximumRelativeStd`
  （各刚度的统计 1σ，默认 0.013），被挡下的批不发布、不记忆，计入 `status().gatedBatches`。`tractor_direct_calibration.hpp`：
  不带挂的 PSO 方案 `calibrateTractorStiffnessDirect`。与在线辨识器按"PSO 优先"组合（混合方案，即推荐的在线方案，docs/5 第 9.11 节；库中没有混合类）：
  每个构型阶段内先发布在线辨识器的估计，PSO 发布第一个通过门限的结果后改发布 PSO 的，直到下一次构型切换（交接后被挡下的批不换回）。
  挂接切换场景上，平路时混合方案每段结束的 2 s 横向预测与真值刚度相当（不带挂 0.026 m、带挂 0.025 m；在线辨识器单独使用 0.027–0.034 m），
  铰接角预测两者互有高低，交接在切换后 249–571 s；有横坡时 PSO 的批全部被挡下（加速度计归一化残差 2.1–3.5，平路 1.04–1.09），
  混合方案即在线辨识器（真值刚度的 1.0–1.5 倍）。
  两道门限是在这一仿真上按逐批结果选的：模型误差更大时平路的批的加速度计归一化残差也超过 1.2（docs/5 表 8-2 的试验场数据上为 1.34–1.40），
  须在目标车的平路数据上重新整定（docs/5 附录 E.4 第 5 步），否则 PSO 可能永远不交接，混合方案退化为在线辨识器。
- `online_stiffness_adapter.hpp`：遗忘 RLS 跟踪 \(K_{\rm us},K_{\rm ar}\)（遗忘时间默认 600 s），激励足够时窗口 PEM 修正 \(\ell\)，
  步长与偏离双限幅发布，换载迁移；从离线标定出发、由调用方录入载荷时使用。
- 刚度模块的类型与字段按牵引车 / 半挂车命名：`AxleLoads`、`CorneringStiffness`、`StiffnessPriorConfig`
  的 `tractorFront`、`tractorRear`、`semitrailer`，`EquivalentWheelbases::tractor`，`LateralSample::tractorYawRate`。
- `Parameters` 增加 `tractorRearGroupRadius`、`semitrailerGroupRadius`，`buildDynamicModel` 计入多轴组的
  偏航阻尼 \(C\lambda^2/U\)。默认 0，已有模型、MPC、EKF 的行为逐位不变。
- `standalone/`：供不引入本库的工程直接迁移的单文件实现，只依赖 C++17 标准库，函数单出口、不抛异常，自测程序不需要真值车，
  源码全文在 docs/5 附录 D–F。`cornering_stiffness_identifier.hpp`：`csi::CorneringStiffnessIdentifier`，默认离线标定（带挂三参数、
  不带挂两参数），与 `calibrateCorneringStiffnessDirect` 逐位一致（准则值、估计值与 PSO 路径相同），CTest 目标
  `truck_standalone_identifier_tests`（附录 D）。`periodic_pso_identifier.hpp`：`csi::PeriodicPsoIdentifier`，PSO 周期批处理与结果门限，
  同步使用时与 `PeriodicDirectIdentifier` 一致，`truck_standalone_pso_tests`；`online_hybrid_identifier.hpp`：`csi::HybridOnlineIdentifier`，
  混合方案，`truck_standalone_hybrid_tests`（附录 E）。`online_stiffness_identifier.hpp`：`csi::OnlineStiffnessIdentifier`，在线辨识器，
  同步使用时与库逐位相同，`truck_standalone_online_tests`（附录 F）。在线的三个类有异步接口，批处理与窗口求解可在控制任务之外的线程上运行。
- 流水线的 Fisher scoring 差分不再计入在两次评估间改变了更新次序的量测槽（雷达帧越过采样时刻时残差跳变），
  时延方向的信息不再偏大约 20%（docs/5 附录 B.3.4）。

## 一处物理结论

- 三轴半挂车组在稳态转弯中产生附加偏航力矩。不计入时，本车 15 m/s 下表观不足转向梯度偏 −23%、
  铰接角梯度偏 +40%；用单轴 (K27) 辨识，默认方案的 \(C_{2r}\) 偏 +67%，五级流水线偏 +17%（只用 D 级时 +57%）。
- 仓库演示参数的 \(C_{1r}\) 约为按轴荷估算值的一半，17.55 m/s 的临界车速由它造成
  （\(U_{\rm crit}=\sqrt{-L_1/K_{\rm us}}\)），不能当实车先验。

## 研究工具与测试

- `examples/stiffness_study/`：非线性真值车（docs/5 第 10 章推导的精确平面方程 + Magic-Formula 轮胎、松弛、
  载荷转移、转向柔度、三轴半挂车、横坡、滚阻），工况库，传感器模型，研究工具 `truck_stiffness_study`
  （以默认方案为主输出，流水线结果并列）。
- 方案比选工具 `truck_stiffness_schemes`：21 种候选方案中的 16 种在同一批数据上比较（线性真值、完整真值、
  视界 / 时延 / 雷达噪声敏感性）。完整真值 4 组数据的三轴误差 RMS：五级流水线 3.66%（最小），默认方案 4.42%，
  预测误差法 5.48%，最初的输出误差 + PSO 6.78%；线性真值上两者为 0.13% 与 0.17%，2 s 预测误差相当。
  `--direct` 对照默认方案的变体（不用加速度计、时延作第 4 维搜索、静止陀螺零偏），`--direct --sensitivity` 做雷达噪声、时延设错与
  有无准稳态台阶的敏感性；`--online` 在挂接切换场景上对比在线辨识器、带门限的 PSO 批处理与混合方案，并列出每一批的残差、1σ 与门限结论；
  `--ablation` 是实验性选项的开发用对照，结果不进 docs/5。
- 真值仿真上的离线标定误差：默认方案 −1.5% / −2.6% / −7.4%（约 20 s），流水线 −1.3% / −2.4% / −5.9%
  （D 级单独 −2.3% / −3.9% / −8.7%），2 s 预测误差都与真值刚度相当。在线层换载后 20 min 高速工况的终值：
  从默认方案出发 −0.1% / −0.6% / −2.2%，从流水线出发 −0.1% / −0.6% / −2.4%。
- `truck_stiffness_tests` 共 32 项（含 `testDirectCalibrationRecoversExactModel`、`testMultiStepRecoversExactModel`，
  精修、失稳候选、绝对停滞判据和独立类与库一致性的测试，以及不带挂模型、不带挂窗口准则、在线辨识与适配器一致、不带挂在线收敛、挂接切换与记忆、
  不带挂 PSO 方案、周期批处理，独立实现与库的四项等价测试 `testStandaloneFoundationMatchesLibrary`、`testStandaloneTractorModeMatchesLibrary`、
  `testStandalonePeriodicMatchesLibrary`、`testStandaloneOnlineMatchesLibrary`）。独立实现的四个自测程序各是一个 CTest 目标
  （PSO 批处理 46 项检查、混合方案 17 项、在线辨识器 31 项），CTest 共 7 个目标。
- 在线辨识器的仿真结果（有横坡的公共道路，混合方案在这里与它相同）：依次不带挂、挂 18 t、不带挂、挂 30 t（20 Hz，无离线标定，总质量估计初值偏高 15%、收敛到偏高 3%），
  每段结束时 2 s 预测接近真值刚度的水平（例如 30 t 段 0.027 m / 0.065°，真值刚度 0.025 m / 0.047°）。
  CMake 选项 `TRUCK_MODEL_BUILD_STIFFNESS_STUDY`（默认 ON）。

## 验证

- MinGW-w64 GCC 13.2：全部目标在 `-Wall -Wextra -Wpedantic` 下无警告，CTest 7/7 通过。
- MSVC 工具链不在当前机器上，MSVC 构建未验证。

---

# TruckModel MPC Studio 2.9.3

2.9.3 是融合文档与参考实现的严谨化版本，取代 2.9.2 作为新集成的基线。依据是六份
独立审查（Claude Opus 5.5 max 与 GPT-5.6 sol max 交叉），并由 GPT-5.6 sol max 分上下
两半做多轮终审，逐轮修复，直到两半都确认没有阻断或高等级问题。

## 一处物理结论被纠正

- 本仓库默认参数下，稳态转弯时卡车后轴侧偏角是挂车轴的 1.736 倍（与车速无关）。
  旧文档的前提"卡车后轴近似纯滚动"不成立，因此 \(b_{r2}\) 与 \(r_2\) **反号**：
  \(U=12\) m/s 时 \(b_{r2}\approx-0.31\,r_2\)，旧文档写的是 \(+0.42\,r_2\)。
  docs/3 第 5.5 节给出由 (K8) 稳态推出的完整增益 (F6c)，新测试
  `testTrailerYawResidualOpposesTrailerYawRate` 用 K27 被控对象核对。
- 简化模型 (F7) 的时间常数只属于 \(\alpha_{1r}\equiv0\) 的假设；(K27) 在 17.55 m/s
  以上开环不稳定。

## 参考实现

以下改动都服务于一个可证明的性质：延迟滤波器与"在细化网格上逐时刻准时融合"的
EKF 执行相同的运算序列（docs/3 第 9.8 节）。

- 未 `reset` 就 `predict` 改为抛 `std::logic_error`，不再静默以 \(\phi=0\) 自启。
- `predict` 时间倒退抛 `std::invalid_argument`；同一时刻的第二个样本不再改写已传播
  帧的输入（demo 的自适应车速会发这种样本），只用于重算依赖最新输入的输出字段
  （\(\dot\phi\)、`truckYawResidual` 等）。
- 动力学模型的调度车速改为样本车速的纯函数（量化到 `modelRefreshSpeedStep`），
  重推回访旧区间时重建出完全相同的矩阵；缓存命中与否（包括跨 `reset`）不再影响结果。
- 每次传播之后对 \(P\) 做对称平均。
- 亚帧扫描先在临时切分帧上做马氏门限判定，接受后才插入历史；被拒的扫描不再留下
  切分帧。`update` 插帧后执行 `maximumFrames` 上限。
- 更新增加硬年龄检查：早于最新帧 − `historyHorizon` 的扫描判 `staleBeyondWindow`
  （修补时间大跳后的漏洞）。
- `coastingProcessNoiseScale`、`maximumFrames`、`snapToNearestFrame` 经
  `ArticulationEstimatorConfig` 暴露并校验；`coasting` 直接由开环条件判定；
  新增 `hasAcceptedMeasurement`；三个初始方差改为精确的 \((2°)^2\)。
- `DelayedEkf::reset` 校验协方差有限、对称、对角非负。

## 文档（docs/3）

- 补齐所有跳步推导：一般情形的 Van Loan 闭式与交叉项、\(P_{10}\) 的来源、F19 的块矩阵
  推导与分段复合、Joseph 误差传播、误拒率、可观行列式与 \(a_{31}\)、时延 RMS 等。
- 纠正多处表述：`arrivalGap` 是滤波器时钟上距上次接受的间隔，不是墙钟链路健康；
  "固定区间平滑"改为"细化网格上的准时滤波"；1° 安装偏差造成的 2.14°/s 只是瞬态上限。
- 规范补全：生命周期、全部数值容差、结局码的计数与消费戳规则、trim 与窗口伪代码、
  步长与车速契约、矩阵指数常数、更新开销、同拍顺序、`ArticulationEstimate` 逐字段表、
  会影响实测数字的 demo 约定（按到达顺序投递约 13% 扫描被判乱序、扫描戳落在网格上、
  从真值起步等）。
- 情况 B（没有扫描时间戳）改写为独立的第 18 章：严格的一阶 LMMSE 更新、公共偏移的
  可观性条件、五类方案、网格重建与原型验证数据（`tools/case_b_probe.cpp`）、决策树、
  感知团队确认清单。未同步的源时间戳只恢复顺序与相对间隔，绝对偏移仍需最小时延、
  PPS 或标定等锚点。周期未知时的冲突判据改为对全部允许斜率的联合可行性检验 (F35a)，
  前提是扫描相位抖动为零或有硬上界（有上界时按上界放宽）：原型实测先验正确时从不
  报警，先验偏 20 ms 时判 99% 以上的扫描不可行；原型在冲突后继续运行只是敏感性实验，
  生产实现必须停用或降级。当前扫描时刻的可行区间按联合可行域求 (F35b)，不再在单一
  斜率上取（那样有 9.8% / 36.3% 的扫描宽度为负）。原型 B4 的"单斜率端点加 \(w^2/3\)"
  被明确为保守近似；按 (F35b) 取中点、\(w^2/12\) 的诊断行戳误差减半，角度精度与 B4
  几乎相同。
- 终审补充：非默认吸附模式下健康字段的语义、全部参数校验规则、多槽丢帧时聚合过程
  噪声的方差、历史窗条件需要 `maximumFrames` 不先绑定、移植清单里情况 B 的历史窗
  按方案区分、`reset` 的时刻必须是初值角度的有效时刻、原型结论按数据集与噪声档
  分别给出。

## 测试与工具

- 新增 11 个测试，包括两个模型的"延迟融合等于准时融合"逐位比较与调度车速的
  中点舍入；加强 Van Loan、分段复合、200 ms 时延、亚帧对齐和 demo 乱序投递五个原本
  区分力不足的测试（乱序投递现在断言被超车的扫描确实被拒）；动力学测试补上转角输入。
  关键测试经人为回退修复做过验证，确认能抓到对应缺陷。
- `tools/fusion_probe.cpp` 增加接受率与过程噪声密度敏感性；新增情况 B 原型
  `tools/case_b_probe.cpp`（含严格可行性检验与联合可行区间中点诊断行）。

## 验证

- 两套测试在常规构建、`_GLIBCXX_ASSERTIONS` 边界断言构建和 Release（`-O3`）构建下
  全部通过。
- Release Studio GUI 构建通过；README 示例可编译运行；`tools/` 下五个工具均可编译
  运行，输出与文档引用的数字一致。
- docs/3 引用的测试名、函数、配置字段、CSV 列、公式编号与章节交叉引用均通过脚本核对。

移植与验收以 `docs/3_articulation_fusion_filter.md` 为准。
