# 牵引车—半挂车侧偏刚度估计：原理、推导、方案比选与实现

本文给出牵引车—半挂车三个整轴侧偏刚度 \(C_{1f},C_{1r},C_{2r}\) 的估计方法。主线是工程上推荐的**精简方案**：
用粒子群（PSO）直接搜索三个刚度（雷达平均时延取已知值），适应度是 docs/1 §6 (K27) 模型从直行状态开环仿真每一整段试验的
输出误差；只需"求零偏、跑 PSO"两步（第 6–8 章）。原来的五级高精度流水线保留为可选项（附录 B），20 余种候选方案的
推导与数值比选见附录 C；推荐方案的单文件 C++ 实现（只依赖标准库，带自测）见附录 D。量产车上同一台牵引车会带挂（三轴）、
不带挂（两轴）、换挂和变载，用第 9 章的在线辨识：不需离线标定，只读量产信号、挂接状态和总质量估计；每个构型阶段内先发布在线辨识器的估计，
PSO 周期批处理的结果第一次通过门限后改发布 PSO 的，直到下一次构型切换（第 9.11 节的混合方案；门限须在目标车上重新整定；单文件实现见附录 E、F）。

**记号约定。** 车辆参数、坐标系、力分量下标与 (K…)、(D…) 公式编号只沿用
[`1_truck_model_key_formula.md`](1_truck_model_key_formula.md)（下称 docs/1）与
[`2_truck_model_derivation.md`](2_truck_model_derivation.md)（下称 docs/2）；两车分别称**牵引车**（车体标号 1）
和**半挂车**（车体标号 2）。本文新增的量在首次出现处定义，主要的量列于第 1.1 节，全部符号汇总于附录 A。
本文公式编号：正文用前缀 S，附录 B 用前缀 B，附录 C 用前缀 C。**引用外部公式时一律写明文件与章节**，
格式为"docs/1 §6 (K27)"；本文用到的外部公式原文摘录在第 1.5 节，不必翻阅原文即可核对推导。
全文 SI 单位；梯度类量在表格中换算为 \(^\circ/(\mathrm{m/s^2})\) 仅为便于阅读。

**自洽性。** 本方案不使用任何其他模块的估计结果（例如铰接角融合滤波器的输出），也不依赖
本仓库其他文档的推导：所需的稳态关系、传感器模型、估计器和真值仿真方程都在本文内推导。
推荐方案的代码只依赖本仓库的 docs/1 §6 (K27) 矩阵构造（含 (S13b) 轴组项）、零阶保持离散化（矩阵指数）、通用 PSO（确定性随机数）、
Cholesky 分解，以及轴荷、刚度坐标换算与数据校验等辅助函数（完整列表见第 11.3 节）。

---

## 0. 结论摘要

### 0.1 推荐方案：PSO 直接搜索三轴刚度

```text
试验场分段数据（每段以 ≥2 s 直行开始）
  │
  ├─ 第 1 步  零偏：直行引导段上的均值 → 转角零偏 δ0、陀螺零偏 b_r、雷达零偏 φ0          (S22)
  │
  └─ 第 2 步  PSO：在 θ = [ln C1f, ln C1r, ln C2r] 上最小化输出误差 𝒥(θ)                 (S31)(S32)
              𝒥(θ)：(K27) 模型（有多轴组时含轴组项 (S13b)）从零初值、按实测转角开环仿真每一整段，与实测横摆角速度、
                    铰接角（按已知平均时延对齐）、侧向加速度比较；
                    加速度计比例与零偏在内部闭式求出                                    (S30)
              PSO 停止后以 Levenberg–Marquardt 精修收尾                                (S33a)
  ↓
C1f, C1r, C2r；加速度计比例与零偏；统计不确定度与拟合质量指标                          (S34)–(S36)
```

不需要轮胎先验、稳态回归、Kalman 滤波器和多级精修。能这样做的前提是：每段试验从直行开始，初始状态已知（为零）；
牵引车—半挂车的横向动力学在临界车速以下是稳定的，开环仿真误差不会累积发散（第 6.3、6.8 节）。

### 0.2 主要结论

1. **精简方案的精度**（4 组试验场数据，每组 12 段、644 s、50 Hz，含轮胎非线性、松弛、载荷转移与三轴组的完整真值）：
   三轴误差 RMS 4.42%，最差 7.8%；2 s 开环预测误差 0.024 m / 0.045°（4 组平均，第 8.2 节），与使用真值刚度相当。在与 docs/1 §6 (K27) 模型结构一致的
   线性真值上 RMS 0.17%（无偏）。名义 18 t：\(C_{1f}\) −1.5%、\(C_{1r}\) −2.6%、\(C_{2r}\) −7.4%；重载 30 t：−0.3%、−1.9%、−6.5%；
   雷达平均时延取已知的 0.25 s；设错 ±0.1 s 时 \(C_{2r}\) 的估计移动约 0.8（完整真值）到 1.8 个百分点（线性真值），时延设小则 \(C_{2r}\) 偏大；时延规格不明时先把它作第 4 维搜索一次（第 8.5 节）。
2. **与高精度流水线（附录 B）相比**：五级流水线 RMS 3.66%、最差 6.2%，2 s 预测误差相当（0.024 m / 0.044°）；差别几乎全在 \(C_{2r}\)
   （平均 7.2% 对 5.8%）。精简方案只有 2 步，耗时约 18 s（流水线约 19 s），没有先验、回归与滤波器的整定。
   附录 C 比选过的原"输出误差 + PSO"为 6.78%、最差 15.4%，精简方案靠适应度构造的四处改进超过了它（第 6.1 节）。
3. **三个刚度天然分成两组。** 稳态数据只能确定牵引车不足转向梯度 \(K_{\rm us}=D_{1f}-D_{1r}\) 和铰接角梯度
   \(K_{\rm ar}=D_{1r}-D_{2r}\)；"公共水平" \(\ell=D_{1r}\) 等价于质心侧偏角，只能由瞬态数据给出（第 3.6、8.4 节）。
   试验矩阵必须同时含准稳态与瞬态工况。
4. **三轴半挂车组必须进模型**（第 3.4 节）：不计入时，精简方案估出的 \(C_{2r}\) 偏 +67%，铰接角 2 s 预测误差从 0.046° 变为 0.22°（名义 18 t，表 8-4）；
   而拟合残差只有铰接角通道从 1.01 升到 1.15，与雷达噪声规格的误差无法区分，残差不能可靠地发现这一缺项，轴组几何必须按实车填写（第 8.6 节）。
5. **仓库演示参数** \(C_{1r}=3\times10^5\) N/rad 只有按轴荷估算值的一半，正是它造成了 17.55 m/s 的临界车速（第 3.5 节）。
6. **量产车用在线辨识（第 9 章）。** 不带挂时驱动轴载荷降到带 18 t 挂时的 28%，\(C_{1r}\) 降 67%，\(K_{\rm us}\) 从 0.225 升到 0.391 °/(m/s²)；
   载荷从 7 t 到 30 t，\(C_{1r}\)、\(C_{2r}\) 分别变化 2.1 倍、3.7 倍。两种构型必须分别辨识。在线辨识用 PSO 优先的混合方案（第 9.11 节）：第 6 章的方案在车上
   周期性地批处理最近的直行起始段（PSO 周期批处理），结果须通过两道门限（加速度计归一化残差 ≤ 1.2、各刚度的统计 1σ ≤ 1.3%）才发布；每个构型阶段内先发布在线辨识器的估计，
   PSO 的批处理结果第一次通过门限后（交接）改发布 PSO 的，直到下一次构型切换，交接后被挡下的批不换回。依次不带挂、挂 18 t、不带挂、挂 30 t 的公共道路仿真中，
   平路上混合方案每段结束时的 2 s 横向预测与真值刚度相当（不带挂 0.026 m，带挂 0.025 m），优于在线辨识器单独使用（0.031–0.034 m；0.027–0.029 m），
   铰接角预测两者互有高低（0.046°–0.047° 对 0.042°–0.055°，真值刚度 0.046°–0.047°），交接在切换后 249–571 s；
   有 ±2% 横坡、4% 超高时 PSO 的结果有偏（加速度计归一化残差 2.1–3.5），全部被门限挡下，混合方案即在线辨识器，每段结束时为真值刚度水平的 1.0–1.5 倍（第 9.10 节）。
   PSO 批处理不建模横坡；两道门限是在这一仿真上按逐批结果选的，模型误差更大时平路的批的加速度计归一化残差也超过 1.2（第 8.1 节试验场数据上为 1.34–1.40，表 8-2），
   所以门限须在目标车的平路数据上重新整定（附录 E.4 第 5 步），否则 PSO 可能永远不交接，混合方案退化为在线辨识器。
   在线辨识器从轮胎数据先验出发，不带挂时估 \(C_{1f},C_{1r}\)，带挂时估三轴；半挂车质量取总质量估计减牵引车标称质量；切换时牵引车按载荷敏感性迁移并记住各构型的估计，
   半挂车从先验重新开始。质量估计偏 ±10% 时刚度按比例偏离、预测基本不受影响，半挂车质心与惯量的误差则吸收不掉（第 9.7、9.9 节）。

### 0.3 何时改用高精度流水线

需要更小的 \(C_{2r}\) 偏差（\(C_{2r}\) 平均绝对误差 5.8% 对 7.2%；三轴 RMS 3.66% 对 4.42%）、需要计入模型误差的协方差（例如用作在线层的严格先验），
或数据段不能从直行开始、初始状态要由 Kalman 滤波估计时，用附录 B 的五级流水线（接口 `calibrateCorneringStiffness`）。
雷达噪声大不是改用的理由：雷达 3.5° 时精简方案只退化 0.3 个百分点（第 8.5 节）。两者使用相同的数据和试验规程。

### 0.4 阅读顺序

- 只想用：第 0、6.1、7、8 章；量产车在线使用（带挂 / 不带挂切换）：第 9 章，先读第 9 章开头与第 9.11 节（PSO 优先、在线辨识器兜底的混合方案）。
- 只做 PSO 在线辨识（不考虑横坡）时，看 docs/11 的精简迁移版（[`11_pso_online_stiffness_identification.md`](11_pso_online_stiffness_identification.md)）。
- 想弄懂：第 2–5 章是原理，第 6 章是推荐方案的完整推导。
- 要移植：第 11 章（代码地图）和第 12 章（逐步清单，每步带验收条件）；只要推荐方案时，直接用附录 D 的单文件 C++ 类（只依赖标准库，带自测）；
  在线方案用附录 E（PSO 周期批处理与混合方案）与附录 F（在线辨识器）的单文件代码。
- 查符号：附录 A；查引用的外部公式：第 1.5 节（docs/1、docs/2 原文摘录及位置）。

---

## 1. 问题定义

### 1.1 参数、记号与本文新增的量

docs/1 §1.1 的坐标约定全部沿用：航向角 \(\theta_1,\theta_2\)（逆时针为正），铰接角 \(\phi=\theta_1-\theta_2\)，偏航角速度
\(r_1=\dot\theta_1\)、\(r_2=\dot\theta_2\)；车体 \(x\) 轴向前、\(y\) 轴向左。docs/1 §1.2 的参数全部沿用：质量 \(m_1,m_2\)，偏航转动惯量 \(I_1,I_2\)，
牵引车质心到前轴、后轴的距离 \(a_1,b_1\)，牵引车质心到铰接点 \(P_h\) 的向后距离 \(d_1\)，半挂车质心到铰接点、到半挂车轴的距离 \(a_2,b_2\)，
两车质心 \(O_1,O_2\)（坐标系 \(\{O_1;x_1,y_1\}\)、\(\{O_2;x_2,y_2\}\) 的原点）；docs/1 §1.2 (K1) 的轴距 \(L_1=a_1+b_1\)、\(L_2=a_2+b_2\)；
两车直线平衡点的共同名义纵速 \(U\)（\(U>0\)）；前轮转角 \(\delta\)（左转为正；本文中的含义见本节末）。
docs/1 §3.1 (K7) 的两车质心横向速度 \(v_{y1}\)（牵引车系 \(y_1\) 轴）、\(v_{y2}\)（半挂车系 \(y_2\) 轴）与轴侧偏力 \(F_{1f},F_{1r},F_{2r}\)；
docs/2 §2.1 (D1)–(D4) 的车体单位向量 \(\boldsymbol e_{x1},\boldsymbol e_{y1},\boldsymbol e_{x2},\boldsymbol e_{y2}\)；docs/1 §1.2 (K1a) 与 docs/2 §2.4 (D7a) 的铰接力分量（两文件记号相同）：
半挂车作用于牵引车的铰接力在牵引车系中的纵向分量 \(F_{h,x1}\)（向前为正）与横向分量 \(F_{h,y1}\)（向左为正；代码注释 `DynamicLinearModel::hitchState` 中记作 H）；
牵引车横向加速度 \(a_{y1}=\dot v_{y1}+Ur_1\)（docs/2 §4 (D32)）；\(g=9.81\ \mathrm{m/s^2}\) 为重力加速度。

docs/1 §3.1 (K7) 用三个整轴侧偏刚度描述线性轮胎（侧偏角 = 车轮指向角 − 接地点速度方向角）：

\[
F_{1f}=C_{1f}\alpha_{1f},\qquad F_{1r}=C_{1r}\alpha_{1r},\qquad F_{2r}=C_{2r}\alpha_{2r},
\]
\[
\alpha_{1f}=\delta-\frac{v_{y1}+a_1r_1}{U},\qquad
\alpha_{1r}=-\frac{v_{y1}-b_1r_1}{U},\qquad
\alpha_{2r}=-\frac{v_{y1}-d_1r_1-L_2r_2+U\phi}{U},
\tag{S1}
\]

其中 \(\alpha_{1f},\alpha_{1r},\alpha_{2r}\) 为三根轴的侧偏角，\(C_{1f},C_{1r},C_{2r}>0\) 为整轴侧偏刚度（N/rad）。
docs/1 §3.1 (K7) 的半挂车侧偏角原式为 \(\alpha_{2r}=-(v_{y2}-b_2r_2)/U\)；代入 docs/1 §4 (K11)
\(v_{y2}=v_{y1}-d_1r_1-a_2r_2+U\phi\) 并用 \(a_2+b_2=L_2\)：

\[
\alpha_{2r}=-\frac{(v_{y1}-d_1r_1-a_2r_2+U\phi)-b_2r_2}{U}=-\frac{v_{y1}-d_1r_1-L_2r_2+U\phi}{U},
\]

即 (S1) 第三式，三个侧偏角都只含牵引车状态 \(v_{y1},r_1\) 与 \(r_2,\phi\)。

本文估计的是**等效**整轴刚度：使 docs/1 §6 (K27) 的线性模型（下称"(K27) 模型"；有多轴组时，本文的"(K27) 模型"一律含第 3.4 节的
轴组偏航阻尼项 (S13b)，即代码 `buildDynamicModel`，漏掉它会使 \(C_{2r}\) 偏 +67%，第 8.6 节）最好地描述这台车的参数，
自动包含转向系统柔度、工作载荷下的轮胎值和双胎效应。\(C_{1f}\) 是相对于**转角传感器读数**的刚度，不是轮胎台架值：
docs/1 §1.2 的 \(\delta\) 是车轮实际转角（本文记作 \(\delta_w\)），本文的 \(\delta\) 是转角传感器按名义传动比折算的转角，
二者相差转向柔度项 \(\delta=\delta_w+n_{\rm t}F_{1f}/K_{\rm st}\)（附录 B.1.2，\(n_{\rm t}\) 为总拖距、\(K_{\rm st}\) 为转向系统刚度）。
这一项与 \(F_{1f}\) 成正比，并入等效 \(C_{1f}\)（附录 B.1.2 (B3)）后 docs/1 (K7)–(K27) 的形式不变。

本文新增的主要量（均在正文中由上述参数定义；完整符号表见附录 A）：

| 符号 | 含义 | 定义处 |
|---|---|---|
| \(W_{1f},W_{1r},W_{2r}\)；\(W_h\) | 三根轴的静载荷；牵引销载荷 | (S6) |
| \(D_{1f},D_{1r},D_{2r}\) | 单位侧向加速度下的轴侧偏角 \(W_i/(gC_i)\) | (S8) |
| \(K_{\rm us},K_{\rm ar}\) | 牵引车不足转向梯度、铰接角梯度 | (S10)(S11) |
| \(\ell\) | 公共水平 \(=D_{1r}\) | (S12) |
| \(\boldsymbol k=[K_{\rm us},K_{\rm ar},\ell]^T\)；\(\Pi\) | 刚度坐标及其映射矩阵（与 docs/1 §5.3 (K19) 的 \(\boldsymbol k_\phi\) 无关） | (S12) |
| \(\boldsymbol\theta\)；\(\mathcal J\)；\(\rho_c\) | 推荐方案的待估量 \([\ln C_{1f},\ln C_{1r},\ln C_{2r}]^T\)；输出误差准则；归一化残差 | 第 6.1 节；(S31)；(S36) |
| \(\lambda_{1r},\lambda_{2r}\)；\(J_{1r},J_{2r}\) | 轴组刚度回转半径；轴组偏航刚度 \(C\lambda^2\) | (S13a) |
| \(L_{1,\rm eq},L_{\rm ar,eq}\) | 等效轴距 | (S14) |
| \(c_\alpha,s_\alpha\)；\(n_{\rm t},K_{\rm st}\) | 侧偏系数及其载荷敏感性；转向总拖距、转向系统刚度 | (B1)(B3) |
| \(f_{y1}\)；\(g_{\rm b}\)；\(\gamma_{\rm b}\) | 牵引车质心沿 \(y_1\) 的比力；面内横坡场；横坡角 | (B11)(B12)(B15) |
| \(\delta_0,b_r,c_a,b_a,\phi_0\) | 转角零偏、陀螺零偏、加速度计比例与零偏、雷达零偏 | (S21)；\(c_a\) 的推导见 (B11) |
| \(\bar\tau,\tilde\tau_p,\sigma_\tau\) | 雷达平均时延、第 \(p\) 帧的时延偏差及其标准差 | (S21)(S28)；(B23) |
| \(\boldsymbol x_{\rm a}\) | 附录 B 的 9 维增广状态 | (B16) |
| \(\boldsymbol\vartheta=[\boldsymbol k;\bar\tau]\) | 动态估计的待估量（注意与航向角 \(\theta_1,\theta_2\) 区分） | (S19) |
| \(V_{\rm D},V_{\rm E},V_{\rm B}\)；\(V_{\rm ID},V_{\rm FD},V_{\rm OE}\) | 预测误差准则、多步预测误差准则、滑窗批量代价；附录 C 中逆动力学、频域、输出误差方案的准则（与轴组偏航刚度 \(J\) 区分） | (B27)(B41)(B29)；(C3)(C7)(C8) |
| \(\mu_{\rm p},s_\mu\)；\(B_{\rm M},C_{\rm M},D_{\rm M},E_{\rm M}\)；\(\sigma_\alpha\)；\(f_{\rm rr}\)；\(h_{\rm cg},B_{\rm t}\) | 仅用于真值车：峰值附着系数及其载荷敏感性；魔术公式系数；轮胎松弛长度；滚阻系数；质心高度、轮距 | (S44)，第 10.3 节 |

### 1.2 传感器与数据

| 量 | 来源 | 频率 | 进入估计器的方式 |
|---|---|---|---|
| 转角 \(\delta_{\rm m}\) | 方向盘转角 / 名义传动比 | 控制周期 | 输入，含零偏 \(\delta_0\) |
| 牵引车横摆角速度 \(r_{1,\rm m}\) | 牵引车 IMU | 控制周期 | 量测，含零偏 \(b_r\) |
| 牵引车侧向比力 \(a_{{\rm m},y1}\) | 牵引车 IMU 加速度计 | 控制周期 | 量测，含比例 \(c_a\) 与零偏 \(b_a\) |
| 车速 \(U\) | 轮速 | 控制周期 | 调度变量：docs/1 §6 (K27) 模型中的名义纵速 \(U\) 取各采样时刻的实测车速（准恒速） |
| 铰接角 \(\phi_{\rm m}\) | 激光雷达 | 约 10 Hz | 量测，含零偏 \(\phi_0\)；**只有到达时刻**，时延 100–400 ms |

没有半挂车 IMU、铰接角编码器和质心侧偏角，雷达也没有可信的扫描时间戳。代码中的数据结构：

```cpp
struct LateralSample {          // 每个控制周期一条
    double time, steering, tractorYawRate, speed, lateralAcceleration;
};
struct LidarPacket {            // 每帧雷达一条
    double arrivalTime, articulation;
};
struct IdentificationSegment {  // 一段连续记录
    std::string label;
    std::vector<LateralSample> samples;  // 时间严格递增
    std::vector<LidarPacket> lidar;      // 任意顺序
};
```

**字段约定**（SI 单位；按字段名赋值）：

| 字段 | 单位 | 含义与符号 |
|---|---|---|
| `time` | s | 采样时刻，与雷达 `arrivalTime` 同一时钟 |
| `steering` | rad | 方向盘转角除以名义传动比（不是实测车轮转角，第 1.1 节），左转为正 |
| `tractorYawRate` | rad/s | 牵引车 IMU 横摆角速度，逆时针（左转）为正 |
| `speed` | m/s | 轮速换算的纵向车速，须 > 0 |
| `lateralAcceleration` | m/s² | 牵引车 IMU 加速度计沿 \(y_1\) 的原始比力读数，向左为正，不扣除重力分量（横坡与车身侧倾的影响见附录 B.2.5） |
| `arrivalTime` | s | 雷达帧的接收时刻；名义扫描时刻为它减去平均时延 \(\bar\tau\)（(S28)） |
| `articulation` | rad | \(\phi=\theta_1-\theta_2\)，稳态左转时为正（见 (S11)） |

**极性自检**：左转准稳态台阶上，\(\delta_{\rm m}-\hat\delta_0\)、\(r_{1,\rm m}-\hat b_r\)、\(a_{{\rm m},y1}\)、\(\phi_{\rm m}-\hat\phi_0\) 都应为正且彼此强相关；
粗算 \(K_{\rm us}\approx\big(\delta_{\rm m}-\hat\delta_0-L_1(r_{1,\rm m}-\hat b_r)/U\big)/a_{{\rm m},y1}\) 应为 0.1–0.5 °/(m/s²) 量级（本研究真值 0.08–0.39），
得到几十 °/(m/s²) 说明送入的是未除传动比的方向盘转角。库的 `LateralSample` 与附录 D 的 `csi::Sample` 字段顺序不同
（后者为 time、steering、yawRate、lateralAcceleration、speed），必须按字段名赋值，不能按位置聚合初始化。

`segmentValidationError` 校验：至少 2 个采样、各通道有限、车速 > 0、采样时间严格递增、雷达帧有限；不校验等间隔。
推荐方案按实际步长 \(\Delta_k\) 递推（(S25)），数学上不要求等间隔，但离散矩阵按（车速档，步长取整到 1 μs）缓存（第 6.3 节）：
时间戳有抖动时几乎每一步都是新的缓存键，每次评估要重算大量矩阵指数，计算慢得多，所以应先把采样时间戳重采样到名义周期（雷达到达时刻不动）；
附录 B 的 D 级同样按实际步长递推，E 级（多步准则）按平均采样周期定位雷达帧与预测视界，要求等间隔记录。

### 1.3 目标与评价口径

1. **离线标定**：试验场一次性得到每种车型的 \(\boldsymbol k\)、三刚度及其不确定度、加速度计比例和四个零偏。
   雷达平均时延默认是已知输入（规格值）；规格不明时可作第 4 维一并搜索（第 8.5 节），附录 B 的流水线也估计它。
2. **在线辨识**：只用量产传感器、挂接状态和总质量估计，不需离线标定；带挂（三轴）与不带挂（两轴）切换，跟踪换挂、载荷、轮胎磨损、
   温度引起的变化（第 9 章，第 9.11 节的混合方案：每个构型阶段内先发布在线辨识器（限幅发布）的估计，PSO 周期批处理的结果第一次通过门限后
   改发布 PSO 的，直到下一次构型切换）。
3. **评价口径**：最终用户是 MPC，所以除了刚度误差，主要指标是 docs/1 §6 (K27) 模型在独立数据上的 2 s 开环预测误差
   （与 MPC 预测时域一致）。

### 1.4 适用边界

| 条件 | 范围 | 理由 |
|---|---|---|
| 侧向加速度 | \(\lvert a_{y1}\rvert\le 2.2\ \mathrm{m/s^2}\) | 线性轮胎区（docs/1 §3.1 (K7) 的前提） |
| 车速 | 稳态回归 \(U\ge 8\) m/s；动态估计 \(U\ge 3\) m/s | 稳态判据与 \(1/U\) 项 |
| 加减速 | 准恒速 | docs/1 §1.4.3 |
| 铰接纵向力 | 满足 docs/1 §1.4.2 (K8a) | docs/1 §1.4.2 |
| 挂接形式 | 带一辆半挂车（三轴组）或不带挂；挂接状态由整车给出 | 第 9 章；全挂、双挂未覆盖 |
| 加速度计标定 | 平坦路面 | 横坡会被读成比例误差（附录 B.2.5） |

### 1.5 外部公式摘录与位置

本文只调用下列外部公式，原文照录；铰接力分量 \(F_{h,x1},F_{h,y1}\) 及基值 \(F_{h,x1,0}\) 在 docs/1 §1.2 (K1a) 与 docs/2 §2.4 (D7a) 中记号相同，
本文照用（第 1.1 节）。正文引用时写作"文件 §章节 (编号)"。

| 编号 | 位置 | 内容 |
|---|---|---|
| (K1) | docs/1 §1.2 参数 | \(L_1=a_1+b_1,\quad L_2=a_2+b_2\) |
| (K5) | docs/1 §2 精确非线性运动学 | 纯滚动运动学，本文只用铰接角一式：\(\dot\phi=r_1-\big[U_1\sin\phi+(b_1-d_1)r_1\cos\phi\big]/L_2\)，\(U_1\) 为牵引车实际纵速 |
| (K7) | docs/1 §3.1 轮胎侧偏角与横向力 | \(\alpha_{1f}=\delta-(v_{y1}+a_1r_1)/U,\ \alpha_{1r}=-(v_{y1}-b_1r_1)/U,\ \alpha_{2r}=-(v_{y2}-b_2r_2)/U\)；\(F_i=C_i\alpha_i\) |
| (K8) | docs/1 §3.2 两车受力与偏航方程 | 见下方 (K8) |
| (K8a) | docs/1 §1.4.2 纵向铰接力 | \(F_{h,x1,0}=0\) 或 \(F_{h,x1}=O(\varepsilon)\)：铰接纵向力 \(F_{h,x1}\) 在直线平衡点的基值 \(F_{h,x1,0}\) 为零，或其本身为一阶小量，(K8) 才成立；\(\varepsilon\) 为 docs/1 §1.3 的小量阶。docs/2 §5.3 (D45a) 为同一式 |
| (K9) | docs/1 §4 正确的铰接点速度约束 | \(v_{y2}+a_2r_2=U_1\sin\phi+(v_{y1}-d_1r_1)\cos\phi\)（精确投影） |
| (K11) | docs/1 §4 | \(v_{y2}=v_{y1}-d_1r_1-a_2r_2+U\phi\)（(K9) 的一阶线性化） |
| (K13) | docs/1 §4 | \(\dot v_{y2}=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+U(r_1-r_2)\)（(K11) 在 \(U\) 恒定时求导） |
| (K15) | docs/1 §5 直接消除铰接力 | \(\boldsymbol\eta=[v_{y1},\ r_1,\ r_2]^T\) |
| (K16) | docs/1 §5 | \(M_e\dot{\boldsymbol\eta}=K_e\boldsymbol\eta+\boldsymbol k_\phi\phi+\boldsymbol G_e\delta\) |
| (K17) | docs/1 §5.1 有效质量矩阵 | 见下方 \(M_e\) |
| (K18) | docs/1 §5.2 完整速度系数矩阵 | 见下方 \(K_e\) |
| (K19) | docs/1 §5.3 铰接角列与输入列 | \(\boldsymbol k_\phi=C_{2r}[-1,\ d_1,\ L_2]^T,\quad \boldsymbol G_e=[C_{1f},\ a_1C_{1f},\ 0]^T\) |
| (K20) | docs/1 §5.4 四状态描述矩阵形式 | \(\boldsymbol x_p=[v_{y1},\ r_1,\ r_2,\ \phi]^T\) |
| (K24)(K25) | docs/1 §6 标准四状态模型 | \(A_v=M_e^{-1}K_e=[a_{ij}]_{3\times3}\)，\([a_{14},a_{24},a_{34}]^T=M_e^{-1}\boldsymbol k_\phi\)，\([\beta_1,\beta_2,\beta_3]^T=M_e^{-1}\boldsymbol G_e\) |
| (K26)(K27) | docs/1 §6 | \(\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+B_p\delta\)，\(A_p\) 前三行为 \([a_{i1},a_{i2},a_{i3},a_{i4}]\)、第四行为 \([0,1,-1,0]\)；\(B_p=[\beta_1,\beta_2,\beta_3,0]^T\) |
| (D1)–(D4) | docs/2 §2.1 全局与车体方向 | \(\boldsymbol e_{x i}=[\cos\theta_i,\ \sin\theta_i]^T,\ \boldsymbol e_{y i}=[-\sin\theta_i,\ \cos\theta_i]^T\)（\(i=1,2\)，全局坐标中的车体单位向量） |
| (D5)(D6) | docs/2 §2.1 | \(r_i=\dot\theta_i\)；\(\dot{\boldsymbol e}_{x i}=r_i\boldsymbol e_{y i},\ \dot{\boldsymbol e}_{y i}=-r_i\boldsymbol e_{x i}\)（用于第 10.2 节） |
| (D32) | docs/2 §4 车体坐标中的横向加速度 | \(a_{y1}=\dot v_{y1}+Ur_1\)（牵引车质心加速度在 \(y_1\) 轴上的分量，\(U\) 恒定） |
| (D73) | docs/2 §8.1 第一行：两车横向方程相加 | \(\dot v_{y2}+Ur_2=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\)（(K13) 代入半挂车质心横向加速度，即第 2.1 节第 1 步） |
| (D74) | docs/2 §8.1 | 即 (S2) 第一行 |
| (D77) | docs/2 §8.2 第二行 | \(I_1\dot r_1=a_1F_{1f}-b_1F_{1r}-d_1F_{h,y1}\)（牵引车偏航方程，同 (K8) 第二式） |
| (D79) | docs/2 §8.2 | 即 (S2) 第二行 |
| (D80) | docs/2 §8.3 第三行 | \(I_2\dot r_2=-b_2F_{2r}-a_2F_{h,y1}\)（半挂车偏航方程，同 (K8) 第四式） |
| (D82) | docs/2 §8.3 | 即 (S2) 第三行 |

docs/1 §3.2 (K8)（牵引车两式沿 \(y_1\) 轴、半挂车两式沿 \(y_2\) 轴列写，\(\cos\delta\approx1\)，在 docs/1 §1.4.2 (K8a) 下
半挂车所受铰接横向力近似为 \(-F_{h,y1}\)）：

\[
m_1(\dot v_{y1}+Ur_1)=F_{1f}+F_{1r}+F_{h,y1},\quad
I_1\dot r_1=a_1F_{1f}-b_1F_{1r}-d_1F_{h,y1},\quad
m_2(\dot v_{y2}+Ur_2)=F_{2r}-F_{h,y1},\quad
I_2\dot r_2=-b_2F_{2r}-a_2F_{h,y1}.
\]

docs/1 §5.1 (K17) 与 §5.2 (K18)：

\[
M_e=\begin{bmatrix}
m_1+m_2&-m_2d_1&-m_2a_2\\
-m_2d_1&I_1+m_2d_1^2&m_2d_1a_2\\
-m_2a_2&m_2d_1a_2&I_2+m_2a_2^2
\end{bmatrix},
\]
\[
K_e=\begin{bmatrix}
-\dfrac{C_{1f}+C_{1r}+C_{2r}}U&\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U-(m_1+m_2)U&\dfrac{L_2C_{2r}}U\\[2mm]
\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U&-\dfrac{a_1^2C_{1f}+b_1^2C_{1r}+d_1^2C_{2r}}U+m_2d_1U&-\dfrac{d_1L_2C_{2r}}U\\[2mm]
\dfrac{L_2C_{2r}}U&-\dfrac{d_1L_2C_{2r}}U+m_2a_2U&-\dfrac{L_2^2C_{2r}}U
\end{bmatrix}.
\]

下文记 \(A_{p,i}\) 为 \(A_p\) 的第 \(i\) 行、\(B_{p,i}\) 为 \(B_p\) 的第 \(i\) 个元素，\(\boldsymbol e_i\) 为第 \(i\) 个单位列向量
（维数由上下文确定）。

---

## 2. 刚度在方程中线性出现

### 2.1 消去铰接力后的三行

出发点是 docs/1 §3.2 (K8) 的四个方程（原文见第 1.5 节）。铰接力 \(F_{h,y1}\) 测不到，下面分四步把它消去。

**第 1 步：半挂车横向加速度。** 记 \(a_{y2}\equiv\dot v_{y2}+Ur_2\)（半挂车质心加速度在 \(y_2\) 轴上的分量）。
代入 docs/1 §4 (K13) \(\dot v_{y2}=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+U(r_1-r_2)\)：

\[
a_{y2}=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1-Ur_2+Ur_2=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1 .
\]

（即 docs/2 §8.1 (D73)。）

**第 2 步：两车横向方程相加。** docs/1 §3.2 (K8) 第一式与第三式相加，\(+F_{h,y1}\) 与 \(-F_{h,y1}\) 抵消：
\(m_1(\dot v_{y1}+Ur_1)+m_2a_{y2}=F_{1f}+F_{1r}+F_{2r}\)。代入第 1 步，把加速度项留在左边、\(Ur_1\) 项移到右边：
\((m_1+m_2)\dot v_{y1}-m_2d_1\dot r_1-m_2a_2\dot r_2=F_{1f}+F_{1r}+F_{2r}-(m_1+m_2)Ur_1\)，即下式第一行
（docs/2 §8.1 (D74)）。

**第 3 步：用半挂车横向方程表示铰接力。** 由 docs/1 §3.2 (K8) 第三式和第 1 步：

\[
F_{h,y1}=F_{2r}-m_2a_{y2}=F_{2r}-m_2(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1).
\]

**第 4 步：代入两个偏航方程。** 代入 docs/1 §3.2 (K8) 第二式（即 docs/2 §8.2 (D77)）：
\(I_1\dot r_1=a_1F_{1f}-b_1F_{1r}-d_1F_{2r}+m_2d_1(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1)\)，把含导数的项移到左边，
得第二行（docs/2 §8.2 (D79)）。代入 (K8) 第四式（docs/2 §8.3 (D80)）：
\(I_2\dot r_2=-b_2F_{2r}-a_2F_{2r}+m_2a_2(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1)\)，用 \(a_2+b_2=L_2\) 并移项，
得第三行（docs/2 §8.3 (D82)）：

\[
\begin{aligned}
(m_1+m_2)\dot v_{y1}-m_2d_1\dot r_1-m_2a_2\dot r_2&=F_{1f}+F_{1r}+F_{2r}-(m_1+m_2)Ur_1,\\
-m_2d_1\dot v_{y1}+(I_1+m_2d_1^2)\dot r_1+m_2d_1a_2\dot r_2&=a_1F_{1f}-b_1F_{1r}-d_1F_{2r}+m_2d_1Ur_1,\\
-m_2a_2\dot v_{y1}+m_2a_2d_1\dot r_1+(I_2+m_2a_2^2)\dot r_2&=-L_2F_{2r}+m_2a_2Ur_1 .
\end{aligned}
\tag{S2}
\]

左边系数矩阵就是 docs/1 §5.1 (K17) 的有效质量矩阵 \(M_e\)，左边即 \(M_e\dot{\boldsymbol\eta}\)，
\(\boldsymbol\eta=[v_{y1},r_1,r_2]^T\)（docs/1 §5 (K15)）。等价的看法：第一行是两车横向方程之和；第二行是牵引车偏航方程
减去 \(d_1\) 乘半挂车横向方程；第三行是半挂车偏航方程减去 \(a_2\) 乘半挂车横向方程。三种组合都使 \(F_{h,y1}\) 抵消。

### 2.2 回归形式

把 (S1) 的 \(F_i=C_i\alpha_i\) 代入 (S2) 右边，并把不含刚度的 \(Ur_1\) 项移到左边：

\[
\boxed{
M_e\dot{\boldsymbol\eta}
+Ur_1\begin{bmatrix}m_1+m_2\\-m_2d_1\\-m_2a_2\end{bmatrix}
=\underbrace{\begin{bmatrix}
\alpha_{1f}&\alpha_{1r}&\alpha_{2r}\\
a_1\alpha_{1f}&-b_1\alpha_{1r}&-d_1\alpha_{2r}\\
0&0&-L_2\alpha_{2r}
\end{bmatrix}}_{\mathcal A(\boldsymbol\eta,\phi,\delta)}
\begin{bmatrix}C_{1f}\\C_{1r}\\C_{2r}\end{bmatrix}.}
\tag{S3}
\]

逐行核对：第一行 \(\alpha_{1f}C_{1f}+\alpha_{1r}C_{1r}+\alpha_{2r}C_{2r}=F_{1f}+F_{1r}+F_{2r}\)；
第二行 \(a_1F_{1f}-b_1F_{1r}-d_1F_{2r}\)；第三行 \(-L_2F_{2r}\)。与 (S2) 一致。
有多轴组时（第 3.4 节），轴组力矩只进入两个偏航行：\(\mathcal A\) 的 \((2,2)\) 元变为 \(-(b_1\alpha_{1r}+\lambda_{1r}^2r_1/U)\)，
\((3,3)\) 元变为 \(-(L_2\alpha_{2r}+\lambda_{2r}^2r_2/U)\)（即 (S13b)），第一行不变。

如果 \(v_{y1},r_2,\dot{\boldsymbol\eta}\) 都能测到，(S3) 就是普通线性回归。困难在于 \(v_{y1}\)（质心侧偏）
和 \(r_2\) 测不到，\(\phi\) 只有 10 Hz、带时延的读数。所有候选方案的区别，归根结底是"测不到的量
用什么代替"（附录 C）。

---

## 3. 稳态关系

### 3.1 稳态的定义

恒定 \(\delta\)、恒定 \(U\)，所有导数为零：\(\dot v_{y1}=\dot r_1=\dot r_2=\dot\phi=0\)。由
\(\dot\phi=r_1-r_2=0\) 得 \(r_1=r_2\equiv r\)（稳态横摆角速度）；由 docs/2 §4 (D32)，\(a_{y1}=\dot v_{y1}+Ur_1=Ur\)，
下文简记稳态侧向加速度 \(a\equiv a_{y1}=Ur\)。由 docs/1 §4 (K13)，\(\dot v_{y2}=0+0+0+U(r-r)=0\)，
半挂车横向加速度 \(a_{y2}=\dot v_{y2}+Ur_2=Ur=a\)：两车侧向加速度相同。

### 3.2 稳态轴力等于静轴荷乘 \(a/g\)

**半挂车。** docs/1 §3.2 (K8) 第三、四式在稳态下（\(\dot v_{y2}+Ur_2=a\)，\(\dot r_2=0\)）为

\[
m_2a=F_{2r}-F_{h,y1},\qquad 0=-b_2F_{2r}-a_2F_{h,y1}.
\tag{S4}
\]

由第二式 \(F_{h,y1}=-(b_2/a_2)F_{2r}\)，代入第一式：\(m_2a=F_{2r}(1+b_2/a_2)=F_{2r}L_2/a_2\)，所以

\[
F_{2r}=\frac{a_2m_2}{L_2}\,a,\qquad F_{h,y1}=-\frac{b_2m_2}{L_2}\,a .
\tag{S5}
\]

**牵引车。** docs/1 §3.2 (K8) 第一、二式在稳态下（\(\dot v_{y1}+Ur_1=a\)，\(\dot r_1=0\)）为 \(F_{1f}+F_{1r}=m_1a-F_{h,y1}\) 与
\(a_1F_{1f}-b_1F_{1r}=d_1F_{h,y1}\)。第一式乘 \(b_1\) 加第二式：\((a_1+b_1)F_{1f}=b_1m_1a-b_1F_{h,y1}+d_1F_{h,y1}\)，即
\(L_1F_{1f}=b_1m_1a-(b_1-d_1)F_{h,y1}\)；第一式乘 \(a_1\) 减第二式：\((a_1+b_1)F_{1r}=a_1m_1a-a_1F_{h,y1}-d_1F_{h,y1}\)，即
\(L_1F_{1r}=a_1m_1a-(a_1+d_1)F_{h,y1}\)。代入 (S5) 的 \(F_{h,y1}=-(b_2m_2/L_2)a\)：

\[
F_{1f}=\frac{a}{L_1}\Big[b_1m_1+(b_1-d_1)\frac{b_2m_2}{L_2}\Big],\qquad
F_{1r}=\frac{a}{L_1}\Big[a_1m_1+(a_1+d_1)\frac{b_2m_2}{L_2}\Big].
\]

**静态轴荷。** 半挂车对牵引销的压力 \(W_h=m_2gb_2/L_2\)（对半挂车轴取矩），半挂车轴载荷
\(W_{2r}=m_2ga_2/L_2\)（对牵引销取矩）。牵引销在牵引车后轴前方 \(b_1-d_1\)、前轴后方 \(a_1+d_1\)，
对牵引车两轴取矩：

\[
\boxed{
W_{1f}=\frac{m_1gb_1}{L_1}+W_h\frac{b_1-d_1}{L_1},\qquad
W_{1r}=\frac{m_1ga_1}{L_1}+W_h\frac{a_1+d_1}{L_1},\qquad
W_{2r}=\frac{m_2ga_2}{L_2},\qquad
W_h=\frac{m_2gb_2}{L_2}.}
\tag{S6}
\]

校核：\(W_{1f}+W_{1r}=m_1g(a_1+b_1)/L_1+W_h(a_1+b_1)/L_1=m_1g+W_h\)，\(W_h+W_{2r}=m_2g(a_2+b_2)/L_2=m_2g\)。
把 (S6) 除以 \(g\)：\(W_{1f}/g=\big[b_1m_1+(b_1-d_1)b_2m_2/L_2\big]/L_1\)，\(W_{1r}/g=\big[a_1m_1+(a_1+d_1)b_2m_2/L_2\big]/L_1\)，
\(W_{2r}/g=a_2m_2/L_2\)，与上面三个轴力中乘 \(a\) 的系数逐项相同，所以

\[
\boxed{F_i=\frac{W_i}{g}\,a,\qquad i\in\{1f,1r,2r\}.}
\tag{S7}
\]

即稳态转弯时每根轴分担的侧向力与它分担的静载荷成正比：惯性力 \(m_ka\) 与重力 \(m_kg\)
作用在同一组质心上，在各轴之间的分配比例相同。

本文数值算例取仓库几何（`examples/stiffness_study/campaign.cpp` 的 `studyGeometry`，与仓库演示车
`DemoSession::defaultSettings`、README"默认演示车型"相同）：\(m_1=8000\) kg、\(I_1=25000\) kg·m²、\(a_1=1.5\) m、\(b_1=d_1=2.5\) m
（牵引销在后轴正上方，\(b_1-d_1=0\)）、\(a_2=4.0\) m、\(b_2=3.0\) m；名义半挂车 \(m_2=18\) t、
\(I_2=1.4\times10^5\) kg·m²，重载 \(m_2=30\) t、\(I_2\) 按质量同比放大。名义车
\(W_{1f}=49.05\) kN、\(W_{1r}=105.11\) kN、\(W_{2r}=100.90\) kN、\(W_h=75.68\) kN。

### 3.3 稳态梯度

由 (S7) 和 \(F_i=C_i\alpha_i\)：

\[
\alpha_i=D_ia,\qquad D_i\equiv\frac{W_i}{gC_i}\quad[\mathrm{rad\,s^2/m}].
\tag{S8}
\]

另一方面，由 (S1) 两两相减，\(v_{y1}\) 消去：

\[
\alpha_{1f}-\alpha_{1r}=\delta-\frac{L_1r_1}{U},\qquad
\alpha_{1r}-\alpha_{2r}
=-\frac{v_{y1}-b_1r_1}{U}+\frac{v_{y1}-d_1r_1-L_2r_2+U\phi}{U}
=\phi+\frac{(b_1-d_1)r_1-L_2r_2}{U}.
\tag{S9}
\]

在稳态 \(r_1=r_2=r\) 下代入 (S8)：

\[
\boxed{\delta-\frac{L_1r}{U}=K_{\rm us}a,\qquad K_{\rm us}\equiv D_{1f}-D_{1r},}
\tag{S10}
\]
\[
\boxed{\phi-\frac{(L_2-b_1+d_1)r}{U}=K_{\rm ar}a,\qquad K_{\rm ar}\equiv D_{1r}-D_{2r}.}
\tag{S11}
\]

推导细节：(S9) 第一式在稳态下左边为 \((D_{1f}-D_{1r})a\)，右边为 \(\delta-L_1r/U\)，即 (S10)；第二式左边为
\((D_{1r}-D_{2r})a\)，右边为 \(\phi+(b_1-d_1-L_2)r/U\)，移项即 (S11)。

(S10) 左边是转角超出运动学转角 \(L_1r/U\) 的部分，\(K_{\rm us}\) 是牵引车的不足转向梯度。(S11) 左边是铰接角超出
纯滚动铰接角的部分：docs/1 §2 (K5) 的铰接角方程在稳态 \(\dot\phi=0\)、\(r_1=r\)、小角度
（\(\sin\phi\approx\phi\)，\(\cos\phi\approx1\)，\(U_1\approx U\)）下为 \(0=r-[U\phi+(b_1-d_1)r]/L_2\)，解得纯滚动铰接角
\(\phi=(L_2-b_1+d_1)r/U\)；\(K_{\rm ar}\) 是铰接角梯度。两个梯度与 \(I_1,I_2\)、车速都无关；
左边的 \(r/U\) 和右边的 \(a\) 都可由传感器算出，质心侧偏 \(v_{y1}\) 不出现。

定义刚度坐标

\[
\boxed{
\boldsymbol k=\begin{bmatrix}K_{\rm us}\\K_{\rm ar}\\\ell\end{bmatrix}
=\Pi\begin{bmatrix}D_{1f}\\D_{1r}\\D_{2r}\end{bmatrix},\qquad
\Pi=\begin{bmatrix}1&-1&0\\0&1&-1\\0&1&0\end{bmatrix},\qquad
\ell\equiv D_{1r}.}
\tag{S12}
\]

逆映射 \(D_{1f}=K_{\rm us}+\ell\)，\(D_{1r}=\ell\)，\(D_{2r}=\ell-K_{\rm ar}\)，\(C_i=W_i/(gD_i)\)；
要求三个 \(D_i>0\)（代码 `coordinatesAdmissible`）。

| 参数集 | \(D_{1f}\) | \(D_{1r}\) | \(D_{2r}\) | \(K_{\rm us}\) | \(K_{\rm ar}\) | 单位 |
|---|---|---|---|---|---|---|
| 仓库默认 \((2.2,3.0,5.0)\times10^5\) | 1.302 | 2.046 | 1.179 | −0.744 | +0.868 | \(^\circ/(\mathrm{m/s^2})\) |
| 真值车 18 t（第 10 章） | 1.274 | 1.048 | 0.814 | +0.225 | +0.234 | \(^\circ/(\mathrm{m/s^2})\) |

梯度是两个约 1° 的量相减得到的约 0.2° 的小量：由 \(D_i\propto1/C_i\)，\(C_{1f}\) 偏 10% 使 \(D_{1f}\) 变化约
\(0.1\times1.274=0.127^\circ/(\mathrm{m/s^2})\)，\(K_{\rm us}\) 随之变化 \(0.127/0.225\approx57\%\)；任一刚度 10% 的误差就能使梯度改变约一半。

### 3.4 多轴组的附加偏航力矩

半挂车轴组通常是三轴，牵引车可能是双驱动轴。设某车体上一个轴组由若干根轴组成（第 \(j\) 根，\(j=1,2,\dots\)），各轴位于
\(x_j=x_c+\Delta x_j\)（相对本车质心的纵坐标，向前为正；\(x_c\) 是 docs/1 §6 (K27) 模型中的等效轴位置：牵引车后轴组
\(x_c=-b_1\)，半挂车轴组 \(x_c=-b_2\)；\(\Delta x_j\) 为第 \(j\) 轴相对形心的偏移），第 \(j\) 轴刚度 \(C_j\)，
轴组总刚度 \(C=\sum_jC_j\)（即 \(C_{1r}\) 或 \(C_{2r}\)），且刚度形心与载荷形心重合：\(\sum_jC_j\Delta x_j=0\)。

**各轴侧偏角。** 记本车质心横向速度为 \(v\)（牵引车为 \(v_{y1}\)，半挂车为 \(v_{y2}\)）、偏航角速度为 \(r\)
（\(r_1\) 或 \(r_2\)）。刚体上纵坐标 \(x\) 处的横向速度为 \(v+xr\)，后轴无转角，所以
\(\alpha_j=-(v+x_jr)/U=-(v+x_cr)/U-\Delta x_j\,r/U=\alpha_c-\Delta x_j\,r/U\)，\(\alpha_c\equiv-(v+x_cr)/U\) 是形心处的侧偏角
（即 (S1) 中的 \(\alpha_{1r}\) 或 \(\alpha_{2r}\)）。

**合力。** \(\sum_jC_j\alpha_j=C\alpha_c-\frac rU\sum_jC_j\Delta x_j=C\alpha_c\)，与单轴等效相同。

**对本车质心的力矩。**

\[
\sum_jx_jC_j\alpha_j=\sum_j(x_c+\Delta x_j)C_j\Big(\alpha_c-\Delta x_j\frac rU\Big)
=x_cC\alpha_c+\alpha_c\sum_jC_j\Delta x_j-\frac rU\Big(x_c\sum_jC_j\Delta x_j+\sum_jC_j\Delta x_j^2\Big)
=x_cC\alpha_c-J\frac rU,
\]

两个交叉项都含 \(\sum_jC_j\Delta x_j=0\)，故消去。
\[
\boxed{J\equiv\sum_jC_j\Delta x_j^2=C\lambda^2 .}
\tag{S13a}
\]

\(J\) 称轴组偏航刚度（N·m²/rad），\(\lambda\) 是轴组刚度关于形心的回转半径（m）：单轴 \(\lambda=0\)；轴距 \(s\) 的等刚度双轴
\(\Delta x_j=\pm s/2\)，\(J=2\cdot\tfrac C2(s/2)^2=Cs^2/4\)，\(\lambda=s/2\)；轴距 \(s\) 的等刚度三轴 \(\Delta x_j\in\{s,0,-s\}\)，
\(J=\tfrac C3(s^2+0+s^2)=\tfrac23Cs^2\)，\(\lambda=s\sqrt{2/3}\)（\(s=1.31\) m 时 \(\lambda_{2r}=1.0696\) m）。下标 \(1r\)、\(2r\)
分别指牵引车后轴组、半挂车轴组：\(J_{1r}=C_{1r}\lambda_{1r}^2\)，\(J_{2r}=C_{2r}\lambda_{2r}^2\)。

**进入矩阵。** 偏航方程右边的轮胎力矩原为 \(x_cC\alpha_c\)，现为 \(x_cC\alpha_c-J\,r/U\)。牵引车后轴组的力矩项属于牵引车偏航方程
（docs/2 §8.2 (D77)），半挂车轴组的属于半挂车偏航方程（docs/2 §8.3 (D80)）；由第 2.1 节第 4 步，这两个方程只分别进入
(S2) 的第二、三行，且各自的系数为 1。附加项 \(-J_{1r}r_1/U\)、\(-J_{2r}r_2/U\) 正比于 \(r_1\)、\(r_2\)，所以只改变 docs/1 §5.2 (K18)
速度系数矩阵 \(K_e\) 的两个对角元：

\[
(K_e)_{22}\ \text{加上}\ -\frac{C_{1r}\lambda_{1r}^2}{U},\qquad
(K_e)_{33}\ \text{加上}\ -\frac{C_{2r}\lambda_{2r}^2}{U}.
\tag{S13b}
\]

这是纯偏航阻尼项。代码 `buildDynamicModel` 在 `Parameters::tractorRearGroupRadius`（\(\lambda_{1r}\)）、
`semitrailerGroupRadius`（\(\lambda_{2r}\)）非零时加入它；默认为零，此时即 docs/1 §6 (K27)（代码以约束投影形式构造 \(A_p\)，
与 \(M_e^{-1}K_e\) 代数等价；回转半径为零时与不含轴组项的原实现逐位一致）。

**稳态。** 重做第 3.2 节，偏航方程右边多出 \(-J\,r/U\)：半挂车 \(0=-b_2F_{2r}-a_2F_{h,y1}-J_{2r}r/U\)，
牵引车 \(0=a_1F_{1f}-b_1F_{1r}-d_1F_{h,y1}-J_{1r}r/U\)。由半挂车两式：
\(F_{h,y1}=-(b_2F_{2r}+J_{2r}r/U)/a_2\)，代入 \(m_2a=F_{2r}-F_{h,y1}\) 得
\(a_2m_2a=F_{2r}L_2+J_{2r}r/U\)，于是 \(F_{2r}=(a_2m_2a-J_{2r}r/U)/L_2\)；再代回：
\(b_2F_{2r}+J_{2r}r/U=a_2(b_2m_2a+J_{2r}r/U)/L_2\)，所以
\(F_{h,y1}=-(b_2m_2a+J_{2r}r/U)/L_2\)。牵引车：
\(L_1F_{1f}=b_1(m_1a-F_{h,y1})+d_1F_{h,y1}+J_{1r}r/U\)，
\(L_1F_{1r}=a_1(m_1a-F_{h,y1})-d_1F_{h,y1}-J_{1r}r/U\)。代入 \(F_{h,y1}\)：

\[
\boxed{
\begin{aligned}
F_{1f}&=\frac{W_{1f}}{g}a+\frac{r}{UL_1}\Big[(b_1-d_1)\frac{J_{2r}}{L_2}+J_{1r}\Big],\\
F_{1r}&=\frac{W_{1r}}{g}a+\frac{r}{UL_1}\Big[(a_1+d_1)\frac{J_{2r}}{L_2}-J_{1r}\Big],\\
F_{2r}&=\frac{W_{2r}}{g}a-\frac{J_{2r}}{L_2}\frac rU .
\end{aligned}}
\tag{S13c}
\]

**等效轴距。** 把 (S13c) 各式除以 \(C_i\)，用 \(D_i=W_i/(gC_i)\)（(S8)）得各轴稳态侧偏角

\[
\alpha_i=\frac{F_i}{C_i}=D_ia+\Delta L_i\frac rU,\qquad
\Delta L_{1f}=\frac{(b_1-d_1)J_{2r}/L_2+J_{1r}}{L_1C_{1f}},\quad
\Delta L_{1r}=\frac{(a_1+d_1)J_{2r}/L_2-J_{1r}}{L_1C_{1r}},\quad
\Delta L_{2r}=-\frac{J_{2r}}{L_2C_{2r}},
\]

\(\Delta L_i\)（m）是轴组力矩引起的长度修正。代入 (S9)（稳态 \(r_1=r_2=r\)）：
\(\alpha_{1f}-\alpha_{1r}=K_{\rm us}a+(\Delta L_{1f}-\Delta L_{1r})r/U=\delta-L_1r/U\)，
\(\alpha_{1r}-\alpha_{2r}=K_{\rm ar}a+(\Delta L_{1r}-\Delta L_{2r})r/U=\phi-(L_2-b_1+d_1)r/U\)。把 \(r/U\) 项并入左边的运动学项：

\[
\boxed{
\begin{aligned}
&\delta-L_{1,\rm eq}\frac rU=K_{\rm us}a,\qquad
\phi-L_{\rm ar,eq}\frac rU=K_{\rm ar}a,\\
&L_{1,\rm eq}=L_1+\Delta L_{1f}-\Delta L_{1r}
=L_1+\frac{(b_1-d_1)J_{2r}/L_2+J_{1r}}{L_1C_{1f}}-\frac{(a_1+d_1)J_{2r}/L_2-J_{1r}}{L_1C_{1r}},\\
&L_{\rm ar,eq}=L_2-b_1+d_1+\Delta L_{1r}-\Delta L_{2r}
=L_2-b_1+d_1+\frac{(a_1+d_1)J_{2r}/L_2-J_{1r}}{L_1C_{1r}}+\frac{J_{2r}}{L_2C_{2r}} .
\end{aligned}}
\tag{S14}
\]

\(L_{1,\rm eq}\)、\(L_{\rm ar,eq}\) 称等效轴距（m），\(J=0\) 时退化为 \(L_1\) 与 \(L_2-b_1+d_1\)，(S14) 退化为 (S10)(S11)。
由 \(J_{2r}/C_{2r}=\lambda_{2r}^2\)、\(J_{1r}/C_{1r}=\lambda_{1r}^2\)，各修正项只含刚度比值（如 \(J_{2r}/C_{1f}=\lambda_{2r}^2C_{2r}/C_{1f}\)），
并与比值成正比。所以用参考刚度计算等效轴距（代码 `equivalentWheelbases`）时，比值误差直接传给梯度：等效轴距多算 \(\delta L\)，
(S14) 左边就少 \(\delta L\,r/U=\delta L\,a/U^2\)（稳态 \(r=a/U\)），梯度偏 \(-\delta L/U^2\)。名义真值车若用附录 B.1 先验的比值
（\(C_{2r}/C_{1r}\) 偏 −16%），\(L_{1,\rm eq}\) 多算 0.033 m、\(L_{\rm ar,eq}\) 少算 0.033 m，10、15、20 m/s 下 \(K_{\rm us}\) 偏 −8%、−4%、−2%，
\(K_{\rm ar}\) 偏 +8%、+4%、+2%。推荐方案直接用含 (S13b) 的完整模型，不经过等效轴距；附录 B 的稳态回归以参考刚度计算等效轴距，
参考刚度越准，这一偏差越小。

**量级。** 名义真值车（\(\lambda_{1r}=0\)，\(\lambda_{2r}=1.0696\) m）：\(L_{1,\rm eq}=3.798\) m（比 \(L_1\) 短 0.202 m），
\(L_{\rm ar,eq}=7.366\) m（比 \(L_2-b_1+d_1\) 长 0.366 m）。若仍按单轴关系 (S10) 解释稳态数据，由 (S14) 与 \(r/U=a/U^2\)：
\(\delta-L_1r/U=K_{\rm us}a+(L_{1,\rm eq}-L_1)r/U=\big[K_{\rm us}+(L_{1,\rm eq}-L_1)/U^2\big]a\)，所以表观梯度为
\(K_{\rm us}+(L_{1,\rm eq}-L_1)/U^2\)；同理 (S11) 的表观梯度为 \(K_{\rm ar}+(L_{\rm ar,eq}-L_2+b_1-d_1)/U^2\)。
15 m/s 下 \(K_{\rm us}\) 从 0.2252 变为 \(0.2252+(-0.202/15^2)\cdot(180/\pi)=0.174\)（−23%），\(K_{\rm ar}\) 从 0.2345 变为
\(0.2345+(0.366/15^2)\cdot(180/\pi)=0.328\)（+40%）（\(180/\pi\) 把 rad 换算为度）。(S14) 本身由测试 `testSteadyStateRelationsMatchK27` 核对：在含 (S13b) 的 (K27) 模型的稳态解上
（仓库参数、\(d_1=2.1\) m、单轴与双驱动轴 + 三轴组两种布置，8、12、16 m/s），(S14) 两式的相对误差不超过 \(10^{-9}\)。

### 3.5 稳态横摆增益与临界车速

由 (S14) 第一式和 \(a=Ur\)：\(\delta=L_{1,\rm eq}r/U+K_{\rm us}Ur=r(L_{1,\rm eq}/U+K_{\rm us}U)\)，两边除以
\(\delta(L_{1,\rm eq}/U+K_{\rm us}U)\) 并分子分母同乘 \(U\)：

\[
\boxed{\frac r\delta=\frac{U}{L_{1,\rm eq}+K_{\rm us}U^2},\qquad
U_{\rm crit}=\sqrt{-L_{1,\rm eq}/K_{\rm us}}\quad(K_{\rm us}<0).}
\tag{S15}
\]

\(K_{\rm us}<0\)（过度转向）时分母在 \(U^2=-L_{1,\rm eq}/K_{\rm us}\) 处为零，稳态横摆增益发散，这一车速 \(U_{\rm crit}\) 称临界车速；
\(K_{\rm us}\ge0\) 时不存在临界车速。

仓库演示车的默认参数（刚度 \((2.2,3.0,5.0)\times10^5\) N/rad，单轴，\(L_{1,\rm eq}=L_1=4\) m）：\(K_{\rm us}=-0.744^\circ/(\mathrm{m/s^2})=-0.012987\ \mathrm{rad\,s^2/m}\)，
\(U_{\rm crit}=\sqrt{4/0.012987}=17.55\) m/s；在这一车速 \(\det A_p\) 变号（测试 `testCriticalSpeedFromUndersteerGradient`）。
单轴时 \(K_{\rm us}\) 与 \(L_{1,\rm eq}=L_1\) 都只含两根牵引车轴，临界车速与 \(C_{2r}\) 无关；有半挂车轴组时 \(L_{1,\rm eq}\) 经
\(J_{2r}=C_{2r}\lambda_{2r}^2\) 弱依赖 \(C_{2r}\)：同一组刚度配 \(\lambda_{2r}=1.0696\) m 时，(S14) 给出 \(L_{1,\rm eq}=3.728\) m、\(U_{\rm crit}=16.94\) m/s，
\(C_{2r}\) 乘 1.5 后为 16.63 m/s。仓库默认的 \(C_{1r}/W_{1r}=2.85\ \mathrm{rad^{-1}}\)，约为重型车轮胎常见值
（约 5.7 rad\(^{-1}\)，即 0.1/°）的一半；只把 \(C_{1r}\) 换成 \(5.73\,W_{1r}\)，临界车速就消失。
演示参数不能当实车先验。

### 3.6 稳态数据不可辨识的方向

先看单轴情形（\(J=0\)）。稳态量测 \((r,\phi)\) 随 \(\delta\) 的关系由 (S10)(S11) 完全确定，只依赖
\(K_{\rm us},K_{\rm ar}\)。令三个 \(D_i\) 同时加上同一个 \(\varepsilon_\ell\)：

\[
(D_{1f},D_{1r},D_{2r})\to(D_{1f}+\varepsilon_\ell,\ D_{1r}+\varepsilon_\ell,\ D_{2r}+\varepsilon_\ell)
\ \Longrightarrow\ K_{\rm us},K_{\rm ar}\ \text{不变},\ \ell\to\ell+\varepsilon_\ell .
\tag{S16}
\]

\(\varepsilon_\ell\) 为任意小量（rad·s²/m）。由定义 \(K_{\rm us}=D_{1f}-D_{1r}\)、\(K_{\rm ar}=D_{1r}-D_{2r}\)，两个差值中
\(\varepsilon_\ell\) 相互抵消；只有 \(\ell=D_{1r}\) 改变。稳态响应完全不变，所以**任何稳态数据都无法确定 \(\ell\)**。
物理意义：由 (S1) 第二式 \(\alpha_{1r}=-(v_{y1}-b_1r)/U\) 解出 \(v_{y1}=b_1r-U\alpha_{1r}\)，再用 \(\alpha_{1r}=D_{1r}a=\ell a\)：
\(v_{y1}=b_1r-U\ell a\)。\(\ell\) 决定稳态质心侧偏角 \(v_{y1}/U\)，而质心侧偏角没有传感器（铰接重型车的质心侧偏估计见参考文献 [24]）。

在 \(\ln C\) 空间里看这个方向：\(\ln C_i=\ln W_i-\ln g-\ln D_i\)，所以
\(\partial\ln C_i/\partial D_i=-1/D_i=-gC_i/W_i\)；三个 \(D_i\) 同加 \(\varepsilon_\ell\) 时
\(\partial\ln C_i/\partial\varepsilon_\ell=-gC_i/W_i\)，正比于各轴的侧偏系数 \(C_i/W_i\)；三轴侧偏系数相同时，
它就是"三个刚度同比例缩放"。

有轴组时，等效轴距通过刚度比值对 \(\ell\) 有很弱的依赖，严格说不再是零空间，但实际仍不可用：
附录 B.7.2 的代价剖面中，\(\ell\) 偏 ±10% 时，准稳态数据的代价增量只有瞬态数据的约 1/38–1/66。

**结论**：\(K_{\rm us},K_{\rm ar}\) 来自稳态数据，\(\ell\) 来自瞬态数据。推荐方案（第 6 章）把准稳态台阶段与瞬态段放在同一个输出误差准则里，
两类信息自动各司其职（第 8.4 节）；高精度流水线（附录 B）则由稳态回归（方案 B）给梯度、由预测误差法（方案 D、E）给 \(\ell\)，或用先验（方案 A）。

---

## 4. 参数化、雅可比与载荷

### 4.1 映射与雅可比

记 \(\boldsymbol D=[D_{1f},D_{1r},D_{2r}]^T\)、\(\boldsymbol C=[C_{1f},C_{1r},C_{2r}]^T\)。由 \(C_i=W_i/(gD_i)\)：
\(\partial C_i/\partial D_i=-W_i/(gD_i^2)=-C_i/D_i\)，且 \(C_i\) 只依赖 \(D_i\)。由 (S12) 的逆映射，

\[
\boldsymbol D=\Pi^{-1}\boldsymbol k,\qquad
\Pi^{-1}=\begin{bmatrix}1&0&1\\0&0&1\\0&-1&1\end{bmatrix}
\quad(\text{即 }D_{1f}=K_{\rm us}+\ell,\ D_{1r}=\ell,\ D_{2r}=\ell-K_{\rm ar}),
\]

可以直接验算 \(\Pi\,\Pi^{-1}=I\)。由链式法则 \(\partial\boldsymbol C/\partial\boldsymbol k=\operatorname{diag}(-C_i/D_i)\,\Pi^{-1}\)，逐行展开：

\[
\boxed{
\frac{\partial\boldsymbol C}{\partial\boldsymbol k}=
\begin{bmatrix}
-C_{1f}/D_{1f}&0&-C_{1f}/D_{1f}\\
0&0&-C_{1r}/D_{1r}\\
0&C_{2r}/D_{2r}&-C_{2r}/D_{2r}
\end{bmatrix},\qquad
\Sigma_C=\frac{\partial\boldsymbol C}{\partial\boldsymbol k}\,\Sigma_k\,
\frac{\partial\boldsymbol C}{\partial\boldsymbol k}^T .}
\tag{S17}
\]

第二式是一阶误差传播：\(\delta\boldsymbol C\approx(\partial\boldsymbol C/\partial\boldsymbol k)\,\delta\boldsymbol k\)，两边取外积的期望，
\(\Sigma_k=\operatorname{Cov}(\boldsymbol k)\) 为坐标协方差，\(\Sigma_C=\operatorname{Cov}(\boldsymbol C)\) 为刚度协方差。代码 `stiffnessJacobian`。

### 4.2 载荷鲁棒性

若刚度与载荷成正比，\(C_i=c_{\alpha,i}W_i\)（\(c_{\alpha,i}\) 为第 \(i\) 轴的整轴侧偏系数，rad\(^{-1}\)），代入 (S8)
\(D_i=W_i/(gc_{\alpha,i}W_i)\)，则

\[
D_i=\frac{1}{gc_{\alpha,i}},
\tag{S18}
\]

与载荷无关。真实轮胎的侧偏系数随载荷略降（(B1)），所以 \(D_i\) 只是近似不随载荷变化：真值车从
18 t 换到 30 t，\(D_{1r}=\ell\) 从 1.048 变为 1.198（+14%），同期 \(C_{1r}\)、\(C_{2r}\) 变化 +30%、+54%，\(D_i\) 的相对变化小于刚度本身。
但两个梯度是 \(D_i\) 的差值，对单个 \(D_i\) 的变化很敏感：\(K_{\rm us}\) 从 0.225 变为 0.076（−66%）。所以换载时坐标仍须迁移，
在线层用先验轮胎模型的载荷敏感性完成这一迁移（(S40)）。

选这组坐标的三个好处：可辨识的 \((K_{\rm us},K_{\rm ar})\) 与不可辨识的 \(\ell\) 分开；先验与搜索框
可以按方向分别给；换载时各 \(D_i\)（含 \(\ell\)）的相对变化比刚度本身小（上例 \(\ell\) +14%，而 \(C_{1r}\)、\(C_{2r}\) 分别 +30%、+54%）。
但两个梯度是 \(D_i\) 之差，换载时变化仍大（上例 \(K_{\rm us}\) −66%、\(K_{\rm ar}\) +36%），所以换载必须按 (S40) 迁移，不能沿用旧值。

---

## 5. 动态可辨识性

### 5.1 信息矩阵

方案 D（附录 B.3）把 Kalman 滤波器的新息 \(\nu_k\)（第 \(k\) 个标量量测减去其一步预测，定义见附录 B.3.5）看作相互独立的高斯量
\(\nu_k\sim\mathcal N(0,S_k)\)，\(S_k\) 为新息方差，二者都是待估量 \(\boldsymbol\vartheta=[\boldsymbol k;\bar\tau]\)（刚度坐标与雷达平均时延，
\(\bar\tau\) 见附录 B.3）的函数。单个新息的对数似然为

\[
l_k=-\tfrac12\Big[\ln(2\pi S_k)+\frac{\nu_k^2}{S_k}\Big].
\]

记 \(\nu_{k,i}=\partial\nu_k/\partial\vartheta_i\)、\(S_{k,i}=\partial S_k/\partial\vartheta_i\)，二阶导数类推。逐项求导：

\[
\frac{\partial l_k}{\partial\vartheta_i}=-\frac12\Big[\frac{S_{k,i}}{S_k}+\frac{2\nu_k\nu_{k,i}}{S_k}-\frac{\nu_k^2S_{k,i}}{S_k^2}\Big],
\]
\[
-\frac{\partial^2 l_k}{\partial\vartheta_i\partial\vartheta_j}=\frac12\Big[\frac{S_{k,ij}}{S_k}-\frac{S_{k,i}S_{k,j}}{S_k^2}
+\frac{2\nu_{k,i}\nu_{k,j}+2\nu_k\nu_{k,ij}}{S_k}-\frac{2\nu_k\nu_{k,i}S_{k,j}+2\nu_k\nu_{k,j}S_{k,i}+\nu_k^2S_{k,ij}}{S_k^2}
+\frac{2\nu_k^2S_{k,i}S_{k,j}}{S_k^3}\Big].
\]

\(\nu_{k,i},S_{k,i}\) 只依赖第 \(k\) 个量测之前的数据；以这些数据为条件对 \(\nu_k\) 取期望，用 \(\mathrm E[\nu_k\mid\cdot]=0\)、\(\mathrm E[\nu_k^2\mid\cdot]=S_k\)：
含 \(\nu_k\) 一次方的项为零，\(S_{k,ij}/S_k\) 与 \(-S_kS_{k,ij}/S_k^2\) 抵消，\(-S_{k,i}S_{k,j}/S_k^2+2S_kS_{k,i}S_{k,j}/S_k^3=S_{k,i}S_{k,j}/S_k^2\)。
对所有量测求和，得到下式的条件信息。严格的 Fisher 信息是它再对过去数据取期望；实际计算用实现数据上的灵敏度代替这一期望
（scoring 用的就是这一近似，附录 B.4.1），下文仍记作 \(\mathcal I\)：

\[
\mathcal I_{ij}=\sum_k\mathrm E\Big[-\frac{\partial^2l_k}{\partial\vartheta_i\partial\vartheta_j}\Big]
=\sum_k\Big[\frac{\partial\nu_k}{\partial\vartheta_i}\frac{1}{S_k}\frac{\partial\nu_k}{\partial\vartheta_j}
+\frac{1}{2S_k^2}\frac{\partial S_k}{\partial\vartheta_i}\frac{\partial S_k}{\partial\vartheta_j}\Big],
\qquad \mathrm E\big[(\hat{\boldsymbol\vartheta}-\boldsymbol\vartheta)(\hat{\boldsymbol\vartheta}-\boldsymbol\vartheta)^T\big]\succeq\big(\mathrm E_{\boldsymbol\vartheta}\mathcal I+\Sigma_{\rm p}^{-1}\big)^{-1},
\tag{S19}
\]

第二式是贝叶斯形式的 Cramér–Rao 下界（Van Trees 不等式，高斯先验）：左边是估计误差的均方矩阵，\(\mathrm E_{\boldsymbol\vartheta}\mathcal I\) 是信息对先验的平均，
\(\Sigma_{\rm p}\) 为 \(\boldsymbol\vartheta\) 的先验协方差（附录 B.1、B.3），\(\succeq\) 表示两边之差半正定；实际计算以 \(\mathcal I(\hat{\boldsymbol\vartheta})\) 近似 \(\mathrm E_{\boldsymbol\vartheta}\mathcal I\)。
标定结果报告 \(\mathcal I\) 在先验尺度坐标 \(\vartheta_i/\sigma_{{\rm p},i}\)
（\(\sigma_{{\rm p},i}=\sqrt{(\Sigma_{\rm p})_{ii}}\) 为第 \(i\) 个待估量的先验标准差）下的特征分解：

\[
\tilde{\mathcal I}=\operatorname{diag}(\sigma_{\rm p})\,\mathcal I\,\operatorname{diag}(\sigma_{\rm p})=\mathcal V\Lambda_{\mathcal I}\mathcal V^T ,
\tag{S20}
\]

\(\mathcal V\) 的列为单位正交特征向量，\(\Lambda_{\mathcal I}\) 为特征值组成的对角阵。最小特征值对应的特征向量就是最弱方向。
先验在尺度坐标中的信息是先验相关矩阵的逆 \(R_{\rm p}^{-1}\)（\(R_{\rm p}=\operatorname{diag}(\sigma_{\rm p})^{-1}\Sigma_{\rm p}\operatorname{diag}(\sigma_{\rm p})^{-1}\)），
只有先验各分量不相关时才是单位阵。名义车的先验相关系数为 \(\rho(K_{\rm us},K_{\rm ar})=-0.49\)、\(\rho(K_{\rm us},\ell)=-0.66\)、\(\rho(K_{\rm ar},\ell)=+0.73\)
（时延与刚度先验不相关），\(R_{\rm p}^{-1}\) 的特征值为 0.44、1.00、1.93、4.54；\(\tilde{\mathcal I}\) 的特征值远大于 4.5 时，
可以说数据在该方向上远比先验有信息。

### 5.2 本车的结果

名义 18 t、0.5° 雷达的试验场数据（附录 B.7.1），顺序 \((K_{\rm us},K_{\rm ar},\ell,\bar\tau)\)：

- \(\tilde{\mathcal I}\) 的特征值 \(5.94\times10^2,\ 5.38\times10^3,\ 9.55\times10^4,\ 2.13\times10^6\)，全部远大于先验信息的特征值（≤ 4.54）：
  四个量都由数据决定，先验只起正则作用。
- 最弱方向 \((-0.003,-0.051,0.003,0.999)\) 几乎就是 \(\bar\tau\)。尺度坐标中后验信息为 \(\tilde{\mathcal I}+R_{\rm p}^{-1}\)，
  数据项远大于先验项时沿特征向量的后验方差约为对应特征值的倒数，换回原单位乘先验标准差（时延先验 0.1 s）：后验
  \(\sigma_{\bar\tau}\approx0.1/\sqrt{594}=0.0041\) s，与表 B-2 的 0.004 s 一致。
- \(C_{2r}\) 的统计不确定度（0.55%）比两根牵引车轴（0.06%、0.08%）大一个数量级：它的信息几乎全部
  来自铰接角，半挂车只通过铰接力影响牵引车。

在本试验设计（含正弦和伪随机转向，第 7 章）下，第 3.6 节的稳态不可辨识方向 \(\ell\) 已被瞬态数据
很好地确定。激励不足时情况相反：在线层在高速公路数据上 51 次窗口求解只有 2 次通过信息增益门限
（第 9.9 节）。

这些 σ 是"模型正确、噪声白"前提下的渐近值，不含模型结构误差造成的偏差；完整真值上的实际误差由模型结构误差主导（附录 B.3 与附录 C）。

---

## 6. 推荐方案：PSO 直接搜索三轴刚度

### 6.1 思路

已知初始状态的线性系统，给定输入就能算出全部输出。试验场每段数据都从直行开始，docs/1 §6 (K27) 模型的初始状态为零；用实测转角
驱动模型开环仿真整段，把预测的横摆角速度、铰接角、侧向加速度与实测比较，误差最小的刚度就是估计值。待估量只有

\[
\boldsymbol\theta=[\ln C_{1f},\ \ln C_{1r},\ \ln C_{2r}]^T ,
\]

用 PSO 在一个按物理范围给定的盒子里搜索。雷达平均时延 \(\bar\tau\) 取已知值，不参与搜索：用雷达规格的平均时延，数据包带扫描时刻时取 0
（配置 `lidarDelay`；可选地把它作为第 4 维一并搜索，配置 `estimateLidarDelay`；时延设错的影响见第 8.5 节）。与附录 B 的五级流水线相比，
每一级为什么可以省掉：

| 流水线中的环节 | 精简方案中的替代 |
|---|---|
| A 轮胎先验（均值与协方差） | 搜索盒：侧偏系数的物理范围（第 6.6 节） |
| B 稳态梯度回归 | 准稳态台阶段本身就在输出误差里，稳态增益由它决定 |
| D 中的 Kalman 滤波（估计测不到的 \(v_{y1},r_2\)、处理零偏） | 初始状态已知且动力学稳定，开环仿真即可（第 6.3 节）；零偏取直行引导段均值（第 6.2 节） |
| D 中的加速度计零偏状态与取自 B 级的比例 \(c_a\)（(B26)） | 二者都线性出现，在适应度内部闭式求出（第 6.4 节） |
| E 多步预测误差精修 | 整段开环比较本身就是长视界准则（第 6.8 节） |

附录 C 比选过的"输出误差 + PSO"（P6，RMS 6.78%）没有做到这几点：它把每段切成 10 s 窗口、窗口初值要由 Kalman 滤波
消去，在刚度坐标而不是 \(\ln C\) 上搜索，加速度计比例取自稳态回归，PSO（24 粒子）至多 60 代并按相对判据提前停止
（连续 15 代最优值的相对下降不超过 \(10^{-6}\)；名义 18 t 第 2、3 组只跑了 17 代，\(C_{2r}\) −15.4%）。本方案的四处改进是：整段从零初值仿真；
在 \(\ln C\) 上搜索；加速度计比例与零偏闭式求解；PSO 跑到停滞为止，再以 Levenberg–Marquardt 精修收尾（第 6.6 节）。

### 6.2 传感器模型与零偏

传感器模型（与附录 B.3 的 (B14) 相同，这里在正文重写以便自洽）：

\[
\delta_{\rm m}=\delta+\delta_0+n_\delta,\qquad
r_{1,\rm m}=r_1+b_r+n_r,\qquad
a_{{\rm m},y1}=c_af_{{\rm imu},y1}+b_a+n_a,\qquad
\phi_{{\rm m},p}=\phi\big(t_{{\rm arr},p}-\bar\tau-\tilde\tau_p\big)+\phi_0+n_\phi ,
\tag{S21}
\]

其中 \(\delta_{\rm m},r_{1,\rm m},a_{{\rm m},y1}\) 为每个采样时刻的转角、牵引车横摆角速度、侧向比力量测，\(\phi_{{\rm m},p}\) 为第 \(p\) 帧雷达的铰接角读数，
\(t_{{\rm arr},p}\) 为其到达时刻；\(\delta_0,b_r,b_a,\phi_0\) 为转角、陀螺、加速度计、雷达零偏；\(c_a=1+gk_{\rm r}\) 为加速度计比例（车身侧倾造成，
推导见附录 B.2.5 (B11)）；\(f_{{\rm imu},y1}\) 为加速度计安装点比力的 \(y_1\) 分量（第 6.4 节）；\(\bar\tau\) 为雷达平均时延（已知值，第 6.1 节），\(\tilde\tau_p\) 为第 \(p\) 帧时延相对均值的
随机偏差（方差 \(\sigma_\tau^2\)）；\(n_\delta,n_r,n_a,n_\phi\) 为相互独立的零均值白噪声，标准差 \(\sigma_\delta,\sigma_r,\sigma_a,\sigma_\phi\)。

**直行引导段。** 规定每段数据的开头 \(T_L\)（默认 2 s）为直行：转角保持为零、车速稳定。此时车辆处于直线平衡，
\(\delta=r_1=r_2=\phi=v_{y1}=0\)。记第 \(s\) 段的起始时刻为 \(t_{0,s}\)，所有段引导段内的采样序号组成集合 \(\mathcal L\)（共 \(N_L\) 个），
到达时刻满足 \(t_{{\rm arr},p}-t_{0,s}\in[\tau_{\max},T_L]\) 的雷达帧组成集合 \(\mathcal L_\phi\)（共 \(P_L\) 帧），\(\tau_{\max}\)（默认 0.6 s，配置 `maximumLidarDelay`）
为真实时延的上界（可选的时延搜索也以它为上限），须不小于实际时延的最大值。零偏取均值：

\[
\hat\delta_0=\frac1{N_L}\sum_{k\in\mathcal L}\delta_{{\rm m},k},\qquad
\hat b_r=\frac1{N_L}\sum_{k\in\mathcal L}r_{1,{\rm m},k},\qquad
\hat\phi_0=\frac1{P_L}\sum_{p\in\mathcal L_\phi}\phi_{{\rm m},p}.
\tag{S22}
\]

推导：引导段内 \(\delta=0\)，由 (S21) \(\delta_{{\rm m},k}=\delta_0+n_{\delta,k}\)，样本均值的期望为 \(\delta_0\)；\(b_r\) 同理。雷达帧 \(p\) 的扫描时刻为
\(t_{{\rm arr},p}-\bar\tau-\tilde\tau_p\)，真实时延在 \([0,\tau_{\max}]\) 内，所以 \(t_{{\rm arr},p}-t_{0,s}\in[\tau_{\max},T_L]\) 保证扫描时刻落在 \([t_{0,s},t_{0,s}+T_L]\)
内，那里 \(\phi=0\)，读数的期望为 \(\phi_0\)（这要求 \(T_L>\tau_{\max}\)）。各项噪声独立，均值的方差为

\[
\operatorname{Var}\hat\delta_0=\frac{\sigma_\delta^2}{N_L},\qquad
\operatorname{Var}\hat b_r=\frac{\sigma_r^2}{N_L},\qquad
\operatorname{Var}\hat\phi_0=\frac{\sigma_\phi^2}{P_L}.
\tag{S23}
\]

试验场 12 段、50 Hz、\(T_L=2\) s：\(N_L\approx1212\)，\(\sigma(\hat\delta_0)=0.02^\circ/\sqrt{1212}=0.0006^\circ\)，\(\sigma(\hat b_r)=0.1/\sqrt{1212}=0.003^\circ\)/s；
10 Hz 雷达每段约 14 帧，\(P_L=167\)，\(\sigma(\hat\phi_0)=0.5^\circ/\sqrt{167}=0.04^\circ\)。陀螺零偏也可以改用停车静止标定（配置 `estimateYawRateBias = false`）。
加速度计零偏不从引导段取：它和比例 \(c_a\) 一起在适应度内闭式求出（第 6.4 节）。

### 6.3 模型与开环仿真

\(\boldsymbol x_p=[v_{y1},r_1,r_2,\phi]^T\)（docs/1 §5.4 (K20)），\(A_p(\boldsymbol C,U)\)、\(\boldsymbol B_p(\boldsymbol C,U)\) 为 docs/1 §6 (K27) 的矩阵，刚度为
\(\boldsymbol C=[e^{\theta_1},e^{\theta_2},e^{\theta_3}]^T\)，含第 3.4 节 (S13b) 的轴组项。输入与初值：

\[
u_k=\delta_{{\rm m},k}-\hat\delta_0,\qquad \boldsymbol x_p(t_{0,s})=\boldsymbol 0 ,
\tag{S24}
\]

\(k\) 为采样序号，\(t_k\) 为采样时刻，\(U_k\) 为实测车速。第二式来自引导段的直线平衡。相邻两次采样之间把车速与输入当作常数
（车速取两端均值 \(\bar U_k=(U_k+U_{k+1})/2\)，输入取区间均值；转角在两次采样间线性变化时，区间均值等于两端均值 \(\bar u_k=(u_k+u_{k+1})/2\)），
由线性常微分方程的常数变易公式（\(\Delta_k=t_{k+1}-t_k\)，换元 \(t''=\Delta_k-t'\)）：

\[
\boldsymbol x_{k+1}=\Phi_k\boldsymbol x_k+\boldsymbol\Gamma_k\bar u_k,\qquad
\Phi_k=e^{A_p(\bar U_k)\Delta_k},\qquad
\boldsymbol\Gamma_k=\int_0^{\Delta_k}e^{A_p(\bar U_k)t''}dt''\,\boldsymbol B_p(\bar U_k),
\tag{S25}
\]

\(\boldsymbol x_k\) 为第 \(k\) 个采样处的仿真状态。\(\Phi_k,\boldsymbol\Gamma_k\) 用一次 5×5 矩阵指数同时求出：把常值输入当作状态，\(\frac{\mathrm d}{\mathrm dt}[\boldsymbol x_p;\bar u]=\begin{bmatrix}A_p&\boldsymbol B_p\\0&0\end{bmatrix}[\boldsymbol x_p;\bar u]\)，其解在 \(\Delta_k\) 处给出

\[
\exp\!\Big(\begin{bmatrix}A_p&\boldsymbol B_p\\0&0\end{bmatrix}\Delta_k\Big)=\begin{bmatrix}\Phi_k&\boldsymbol\Gamma_k\\0&1\end{bmatrix}.
\tag{S26}
\]

（即 Van Loan 的增广矩阵指数法，参考文献 [28]；代码 `discretizeZeroOrderHold`，矩阵指数算法见第 11.3 节。）

**车速分档。** \(A_p,\boldsymbol B_p\) 与 \(\Phi_k,\boldsymbol\Gamma_k\) 在 0.01 m/s 车速档的档中心计算并缓存（\(\bar U_k\)、\(U_k\) 取最近的档中心），
(S29) 中运动学项 \(U_k\,\boldsymbol e_2^T\boldsymbol x_k\) 用实测车速本身（不取档中心）；所有车速（含这一项）先按 `minimumSpeed`（默认 3 m/s）钳位，低于它的车速取该值。车速的系统误差会直接传给刚度：线性真值上把全部实测车速加 0.05 m/s，\(C_{1r}\) 估计移动 +0.20%（约 3.6σ）、
\(C_{1f}\) −0.07%（约 1.5σ）、\(C_{2r}\) −0.20%（约 0.4σ，不显著）。档内车速误差至多 0.005 m/s，对估计的影响约为它的十分之一（0.1 m/s 档时可达 0.2%）。
缓存键是（车速档，步长取整到 1 μs）：等步长时每次评估的矩阵指数次数等于数据中出现的车速档数（本研究 46 档，车速噪声 0.02 m/s），
步长不等时每个不同的步长另算（第 1.2 节）；单次评估约 6 ms。

**区间均值输入的误差。** 设转角在一个采样区间内线性变化，\(u(t_k+t)=u_k+t\,\Delta u_k/\Delta_k\)（\(\Delta u_k=u_{k+1}-u_k\)，\(0\le t\le\Delta_k\)），
\(A_p,\boldsymbol B_p\) 在区间内取常值。精确解与 (S25) 之差为常数变易公式中输入之差 \(\big(t-\Delta_k/2\big)\Delta u_k/\Delta_k\) 的贡献：

\[
\boldsymbol x_{k+1}^{\rm exact}-\boldsymbol x_{k+1}=\frac{\Delta u_k}{\Delta_k}\int_0^{\Delta_k}e^{A_p(\Delta_k-t)}\Big(t-\frac{\Delta_k}2\Big)dt\,\boldsymbol B_p .
\]

展开 \(e^{A_p(\Delta_k-t)}=I+A_p(\Delta_k-t)+O(\Delta_k^2)\)：零阶项 \(\int_0^{\Delta_k}(t-\Delta_k/2)\,dt=0\)，一阶项
\(\int_0^{\Delta_k}(\Delta_k-t)(t-\Delta_k/2)\,dt=\big[\tfrac{\Delta_k}2t^2-\tfrac{\Delta_k^2}2t-\tfrac{t^3}3+\tfrac{\Delta_k}4t^2\big]_0^{\Delta_k}=-\Delta_k^3/12\)，所以

\[
\boldsymbol x_{k+1}^{\rm exact}-\boldsymbol x_{k+1}=-\frac{\Delta_k^2}{12}A_p\boldsymbol B_p\,\Delta u_k+O(\Delta_k^3\Delta u_k),
\]

即每步误差为 \(O(\Delta_k^3\dot u)\)，累积到整段为 \(O(\Delta_k^2\dot u)\)。附录 B.3.3 的一阶保持对线性输入精确，但对本方案没有可测的差别
（线性真值上误差 RMS 0.17%；按一阶保持处理为 0.18%）。

**为什么开环仿真不会漂移。** 由 (S25) 递推，\(\boldsymbol x_k=\Phi_{k-1}\cdots\Phi_0\boldsymbol x_0+\sum_j\Phi_{k-1}\cdots\Phi_{j+1}\boldsymbol\Gamma_j\bar u_j\)。车速低于该组刚度的临界车速
（(S15)）时 \(A_p\) 的特征值实部全为负，\(\Phi\) 的谱半径小于 1：初值误差按 \(e^{-\varsigma t}\) 衰减（\(\varsigma\) 为 \(A_p\) 特征值实部绝对值的最小值，即最慢模态的衰减率）。
真值刚度下名义 18 t 在 10、15、20 m/s 时 \(\varsigma=1.33\)、2.17、2.19 s\(^{-1}\)，重载 30 t 为 1.24、1.59、1.74 s\(^{-1}\)，时间常数 0.46–0.81 s。
有界输入产生有界输出，所以模型误差和小的零偏误差只造成有界的输出误差，不会随段长累积；候选刚度使车速接近其临界车速时 \(\varsigma\to0\)，这一性质随之减弱。

**不可行候选。** 候选刚度在某个车速档上 \(\det A_p\le0\) 时判为不可行，适应度取 \(+\infty\)。\(\det A_p\) 是四个特征值之积，稳定时为正；
它在 (S15) 的临界车速处变号（第 3.5 节），对应一个实特征值穿过零点。对搜索盒 (S32) 内 \(25^3\) 个网格点、名义与重载两种载荷、10–25 m/s 的检查表明，
失稳（盒内 2–35% 的点，随车速增加）全部属于这一类。
另以 \(\lvert\hat r_1\rvert\ge5\) rad/s 或 \(\lvert\hat\phi\rvert\ge1.5\) rad 作为数值溢出保护。

### 6.4 输出与误差

**横摆角速度**（每个采样，\(\boldsymbol e_i\) 为四维单位向量，\(\boldsymbol e_2\) 取 \(r_1\)）：

\[
e_{r,k}=\big(r_{1,{\rm m},k}-\hat b_r\big)-\boldsymbol e_2^T\boldsymbol x_k,\qquad \text{方差}\ \sigma_r^2 .
\tag{S27}
\]

**铰接角**（每帧雷达）。名义扫描时刻 \(t_{s,p}=t_{{\rm arr},p}-\bar\tau\)，取 \(k_p\) 使 \(t_{k_p}\le t_{s,p}<t_{k_p+1}\)，线性插值权 \(w_p=(t_{s,p}-t_{k_p})/(t_{k_p+1}-t_{k_p})\)：

\[
\hat\phi_p=(1-w_p)\boldsymbol e_4^T\boldsymbol x_{k_p}+w_p\boldsymbol e_4^T\boldsymbol x_{k_p+1},\qquad
e_{\phi,p}=\big(\phi_{{\rm m},p}-\hat\phi_0\big)-\hat\phi_p,\qquad
S_{\phi,p}=\sigma_\phi^2+\sigma_\tau^2\,\hat{\dot\phi}_p^2 ,
\tag{S28}
\]

\(\hat{\dot\phi}_p\) 为 \(\hat{\dot\phi}=(\boldsymbol e_2-\boldsymbol e_3)^T\boldsymbol x=r_1-r_2\) 的同样插值。\(S_{\phi,p}\) 的推导：数据包是真实扫描时刻 \(t_{s,p}-\tilde\tau_p\) 的铰接角，
一阶 Taylor 展开 \(\phi(t_{s,p}-\tilde\tau_p)\approx\phi(t_{s,p})-\tilde\tau_p\dot\phi(t_{s,p})\)，等效噪声 \(n_\phi-\tilde\tau_p\dot\phi\) 的方差为 \(\sigma_\phi^2+\sigma_\tau^2\dot\phi^2\)
（同附录 B.3.4 (B23)）；时延在 \([\tau_{\rm lo},\tau_{\rm hi}]\) 上均匀分布时 \(\sigma_\tau=(\tau_{\rm hi}-\tau_{\rm lo})/\sqrt{12}\)，\(\tau_{\rm lo},\tau_{\rm hi}\) 为实际时延分布的下、上界（规格 0.1、0.4 s 时 \(\sigma_\tau=0.0866\) s；与第 6.2 节的时延上界 \(\tau_{\max}\) 不同）。
只比较到达时刻在 \([t_{0,s}+\tau_{\max},\,t_{{\rm end},s}]\) 内的帧（\(t_{{\rm end},s}\) 为该段最后一个采样时刻）：真实时延不超过 \(\tau_{\max}\)，它们的扫描时刻都落在段内；
可选的第 4 维时延搜索中，这也保证每个候选比较的是同一组数据，插值则使准则对 \(\bar\tau\) 连续。

**侧向加速度**（每个采样）。加速度计安装在牵引车中心线上、质心前方 \(x_{\rm imu}\) 处（相对 \(O_1\) 的位置矢量 \(x_{\rm imu}\boldsymbol e_{x1}\)），平路上它的比力等于加速度。
刚体上两点的加速度关系为（\(\boldsymbol e_z\) 铅垂向上）

\[
\boldsymbol a_{\rm imu}=\boldsymbol a_{O1}+\dot r_1\boldsymbol e_z\times x_{\rm imu}\boldsymbol e_{x1}+r_1\boldsymbol e_z\times(r_1\boldsymbol e_z\times x_{\rm imu}\boldsymbol e_{x1})
=\boldsymbol a_{O1}+x_{\rm imu}\dot r_1\boldsymbol e_{y1}-x_{\rm imu}r_1^2\boldsymbol e_{x1},
\]

向心项沿 \(\boldsymbol e_{x1}\)、在 \(y_1\) 上没有分量；
由 docs/2 §4 (D32) \(\boldsymbol a_{O1}\cdot\boldsymbol e_{y1}=\dot v_{y1}+Ur_1\)，得 \(f_{{\rm imu},y1}=\dot v_{y1}+Ur_1+x_{\rm imu}\dot r_1\)；再用 docs/1 §6 (K27) 的前两行 \(\dot v_{y1}=A_{p,1}\boldsymbol x_p+B_{p,1}u\)、
\(\dot r_1=A_{p,2}\boldsymbol x_p+B_{p,2}u\)（\(A_{p,i}\) 为 \(A_p\) 的第 \(i\) 行，\(B_{p,i}\) 为 \(\boldsymbol B_p\) 的第 \(i\) 元），得预测比力

\[
\hat f_k=\big(A_{p,1}+x_{\rm imu}A_{p,2}\big)\boldsymbol x_k+\big(B_{p,1}+x_{\rm imu}B_{p,2}\big)u_k+U_k\,\boldsymbol e_2^T\boldsymbol x_k .
\tag{S29}
\]

由 (S21)，\(a_{{\rm m},y1,k}=c_a\hat f_k+b_a+n_a\)，比例 \(c_a\) 与零偏 \(b_a\) 线性出现。对给定的 \(\boldsymbol\theta\)，以 \(\tilde c,\tilde b\) 表示比例与零偏的候选值，
最小化 \(\sum_k(a_{{\rm m},y1,k}-\tilde c\hat f_k-\tilde b)^2\)：对 \(\tilde c,\tilde b\) 求偏导并令其为零，
得法方程 \(\begin{bmatrix}\sum\hat f_k^2&\sum\hat f_k\\\sum\hat f_k&N_a\end{bmatrix}\begin{bmatrix}\tilde c\\\tilde b\end{bmatrix}=\begin{bmatrix}\sum a_{{\rm m},y1,k}\hat f_k\\\sum a_{{\rm m},y1,k}\end{bmatrix}\)（\(N_a\) 为采样数），由 Cramer 法则：

\[
\hat c_a=\frac{N_a\sum a_{{\rm m},y1,k}\hat f_k-\sum\hat f_k\sum a_{{\rm m},y1,k}}{\Delta_f},\quad
\hat b_a=\frac{\sum\hat f_k^2\sum a_{{\rm m},y1,k}-\sum\hat f_k\sum a_{{\rm m},y1,k}\hat f_k}{\Delta_f},\quad
\Delta_f=N_a\sum\hat f_k^2-\Big(\sum\hat f_k\Big)^2,
\tag{S30}
\]

误差 \(e_{a,k}=a_{{\rm m},y1,k}-\hat c_a\hat f_k-\hat b_a\)，方差 \(\sigma_a^2\)。这相当于先对 \((\tilde c,\tilde b)\) 求最小、再把结果作为 \(\boldsymbol\theta\) 的函数交给 PSO（变量投影），
与把 \(\tilde c,\tilde b\) 也放进搜索得到同一个极小点，但搜索维数不增加；加速度计不需要事先标定。

### 6.5 适应度

\[
\boxed{\mathcal J(\boldsymbol\theta)=\sum_k\frac{e_{r,k}^2}{\sigma_r^2}+\sum_p\Big(\frac{e_{\phi,p}^2}{S_{\phi,p}}+\ln S_{\phi,p}\Big)+\sum_k\frac{e_{a,k}^2}{\sigma_a^2}.}
\tag{S31}
\]

求和遍及所有段的采样与雷达帧。推导：若各误差相互独立、服从零均值正态分布，方差为 \(S_m\)，则观测数据的似然为
\(\prod_m(2\pi S_m)^{-1/2}\exp(-e_m^2/(2S_m))\)，取 \(-2\ln\) 得 \(\sum_m(e_m^2/S_m+\ln S_m)+\text{常数}\)。横摆角速度与加速度计的方差是常数，
\(\ln\) 项不影响极小点，省去（代码中保留了这两项常数 \(N_r\ln\sigma_r^2+N_a\ln\sigma_a^2\)，\(N_r,N_a\) 为两个通道的误差个数；它们不影响极小点，
也不影响第 6.6 节的绝对停止判据）；雷达的 \(S_{\phi,p}\) 通过 \(\hat{\dot\phi}_p\) 依赖 \(\boldsymbol\theta\)，\(\ln S_{\phi,p}\) 必须保留，否则准则会偏向预测铰接角速率偏大的候选。
所以 \(\mathcal J\) 就是输出误差模型下的 \(-2\) 倍对数似然，最小化 \(\mathcal J\) 即最大似然估计。它等于附录 B 的预测误差准则 (B27) 在过程噪声为零、
初值与 \(\delta_0,b_r,\phi_0\) 已知时的值，再按 (S30) 消去 \(c_a,b_a\)（附录 C 的 (C9)：\(Q=0\) 时 Kalman 新息即开环输出误差）。

### 6.6 搜索空间与 PSO

记 \(W_{1f},W_{1r},W_{2r}\) 为三根轴的静载荷（(S6)），搜索盒为

\[
\boldsymbol\theta\in\Theta=\prod_{i\in\{1f,1r,2r\}}\big[\ln(c_{\min}W_i),\ \ln(c_{\max}W_i)\big],\qquad c_{\min}=2,\ c_{\max}=12\ \mathrm{rad^{-1}}
\tag{S32}
\]

在 \(\ln C\) 上搜索的理由：刚度自动为正；三根轴的量级不同（约 220–1100 kN/rad），在对数坐标里同样的步长意味着同样的相对变化；
不确定度本来就是相对量。盒子来自整轴侧偏系数 \(C/W\) 的物理范围：重型车轮胎约 0.05–0.17/°（3–10 rad\(^{-1}\)），转向柔度再使前轴降低约 13%（附录 B.1.2），
取 \([2,12]\) 足够宽；每维宽度 \(\ln6=1.79\)。可选的时延搜索在盒子上再乘一维 \([0,\tau_{\max}]\)。

PSO 采用收缩因子形式（Clerc–Kennedy，参考文献 [29]）与环形拓扑（同附录 B.4.2 (B38)）。第 \(i\) 个粒子的位置为 \(\boldsymbol z_i\)、速度 \(\Delta\boldsymbol z_i\)、个体最优 \(\boldsymbol z_i^{\rm p}\)、邻域（自身与环上左右两个粒子）最优 \(\boldsymbol z_i^{\rm n}\)，
逐维 \(d\)：

\[
\Delta z_i^d\leftarrow\chi\Delta z_i^d+c_{\rm p}\xi_1\big(z_i^{{\rm p},d}-z_i^d\big)+c_{\rm n}\xi_2\big(z_i^{{\rm n},d}-z_i^d\big),\quad z_i^d\leftarrow z_i^d+\Delta z_i^d,\qquad
\chi=\frac{2}{\big\lvert2-c_\Sigma-\sqrt{c_\Sigma^2-4c_\Sigma}\big\rvert},
\tag{S33}
\]

\(c_\Sigma=4.1\) 时 \(\chi=0.7298\)，\(c_{\rm p}=c_{\rm n}=2.05\chi=1.49618\)，\(\xi_1,\xi_2\sim U(0,1)\) 逐维独立；速度限幅为盒宽的 20%，越界时镜像反射并反转速度。
默认 32 个粒子、最多 150 代；连续 25 代最优值的下降都不超过 1 即停止。判据用绝对量（\(\mathcal J\) 是 \(-2\) 倍对数似然）而不是相对量：
\(\mathcal J\) 的量级由与 \(\boldsymbol\theta\) 无关的项（\(N_r\ln\sigma_r^2+N_a\ln\sigma_a^2\) 等）决定（本研究最优点处 \(\mathcal J\approx-4.4\times10^5\)），相对判据的实际门限会随噪声规格和数据量变化。门限 1 不要求 PSO 收敛到底，
PSO 只需进入极小点所在的谷，余下由下述精修完成：门限 0.1 与 1 的最终结果相差不超过 0.04 个百分点（\(\mathcal J\) 相差不到 0.1，远小于统计波动），后者少 0–27% 的评估。
随机数用 xoshiro256\*\*，同一工具链上结果逐位可复现；随机序列跨平台相同，但适应度中的 \(\exp\)、\(\ln\) 在不同数学库上可能差末位，PSO 轨迹可能因此分叉
（MSVC 构建未验证）。

**复现细节**（`particleSwarm`）：xoshiro256\*\* 的 4 个状态字由 splitmix64 从种子（`SwarmOptions::seed`，默认 7）依次生成，
\(U[0,1)\) 取输出的高 53 位乘 \(2^{-53}\)。初始化时逐粒子、逐维先抽位置（盒内均匀）、再抽速度（\(\pm0.1\) 倍盒宽内均匀），然后依次评估各粒子。
每一代开始时由当前个体最优固定各粒子的邻域最优（自身、左邻、右邻中严格更小者，平局时自身优先、其次左邻）；随后逐粒子、逐维先抽 \(\xi_1\) 再抽 \(\xi_2\)，
按 (S33) 更新速度、限幅、更新位置，越界时以越过的边界为镜面反射（反射后仍不超出另一边界），速度反号；
一个粒子的各维更新完立即评估，严格更小时立即更新其个体最优与全局最优。每代末记录全局最优：它比上一代的下降不超过门限 `stallTolerance`（精简方案为绝对量，`absoluteStall`）时停滞计数加 1，
否则清零，计数达到 `stallIterations` 时停止。不可行或非有限的适应度一律按 \(+\infty\) 处理。

**Levenberg–Marquardt 精修。** PSO 在狭长谷底收敛很慢，停止时可能离谷底还有统计上可分辨的距离：改进前（相对停止判据、不精修），
线性真值上 5 个随机种子单用 PSO 的 \(C_{2r}\) 散布 0.28 个百分点，有一次停在 \(\mathcal J\) 比最优点高 1.7 处。
所以从 PSO 的最优点出发做至多 10 步 Levenberg–Marquardt。记 \(\boldsymbol g_m=\partial e_m/\partial\boldsymbol\theta\)
（(S34) 的前向差分灵敏度），\(\mathcal I_\theta=\sum_m\boldsymbol g_m\boldsymbol g_m^T/S_m\)，每步解

\[
\big(\mathcal I_\theta+\mu\operatorname{diag}\mathcal I_\theta\big)\Delta\boldsymbol\theta=-\sum_m\frac{\boldsymbol g_me_m}{S_m},\qquad
\boldsymbol\theta\leftarrow\operatorname{clip}_\Theta(\boldsymbol\theta+\Delta\boldsymbol\theta),
\tag{S33a}
\]

\(\mu=0\) 时它就是 \(\sum_m(e_m+\boldsymbol g_m^T\Delta\boldsymbol\theta)^2/S_m\) 对 \(\Delta\boldsymbol\theta\) 的极小条件（Gauss–Newton），\(\mu>0\) 为 Marquardt 阻尼；
\(\operatorname{clip}_\Theta\) 把越界分量截到 (S32) 的边界上。步长只在 \(\mathcal J\) 下降时接受，接受后 \(\mu\leftarrow\max(\mu/10,10^{-9})\)，否则 \(\mu\leftarrow10\mu\) 重试
（每步至多 8 次，初值 \(\mu=10^{-3}\)）；\(\mathcal J\) 的下降小于 \(10^{-6}\) 或无法下降时停止。
每一步都在当前点重新计算全部 \(\boldsymbol g_m\) 与 \(S_m\)：灵敏度用前向差分（步长 \(h=10^{-3}\)，加 \(h\) 后越过上界的分量改用 \(-h\)），
每个扰动点重新按 (S30) 闭式求 \(\hat c_a,\hat b_a\)，权重 \(S_m\) 取未扰动点的值；法方程忽略 \(S_{\phi,p}\) 对 \(\boldsymbol\theta\) 的导数，
步长是否接受则按含 \(\ln S_{\phi,p}\) 的完整 \(\mathcal J\)（(S31)）判断；阻尼矩阵的 Cholesky 分解失败按未下降处理（\(\mu\leftarrow10\mu\)）；\(\mu\) 在各步之间保留。改进后（绝对判据加精修），完整真值与线性真值上
各 5 个种子的 \(C_{2r}\) 散布都不超过 0.04 个百分点。
本研究中 PSO 在 53–119 代停止，精修 1–4 步，共约 1800–3900 次评估；每次评估约 6 ms（644 s、50 Hz 数据），总计约 11–24 s。

### 6.7 不确定度与拟合质量

在最优点 \(\hat{\boldsymbol\theta}\) 用前向差分（步长 \(h=10^{-3}\)，即 \(\ln C\) 上 0.1%；可选的时延维上为 1 ms；越过上界时取 \(-h\)，每个扰动点重新求 (S30)）求每个误差的灵敏度，方差 \(S_m\) 保持在最优点的值，
得 Gauss–Newton 信息矩阵与协方差：

\[
\mathcal I_\theta=\sum_m\frac{1}{S_m}\frac{\partial e_m}{\partial\boldsymbol\theta}\frac{\partial e_m}{\partial\boldsymbol\theta}^T,\qquad
\frac{\partial e_m}{\partial\theta_j}\approx\frac{e_m(\hat{\boldsymbol\theta}+h\boldsymbol e_j)-e_m(\hat{\boldsymbol\theta})}{h},\qquad
\operatorname{Cov}(\hat{\boldsymbol\theta})\approx\mathcal I_\theta^{-1},
\tag{S34}
\]

\(m\) 遍及 (S31) 的全部误差，\(\boldsymbol e_j\) 为 \(\boldsymbol\theta\) 空间的单位向量。推导：(S31) 是 \(-2\ln p\)，\(-\ln p\) 的期望 Hessian 中保留 \(\partial e\,\partial e^T/S\) 项（即第 5.1 节 (S19) 的第一项，
方差导数项在此忽略）即 \(\mathcal I_\theta\)。由 \(\delta C_i/C_i=\delta\ln C_i\)，\(\sqrt{(\operatorname{Cov})_{ii}}\) 就是刚度的相对标准差。在线层需要刚度坐标的协方差：
由 \(D_i=W_i/(gC_i)\)，\(\delta D_i=-D_i\,\delta\ln C_i\)，再按 (S12) \(\boldsymbol k=\Pi\boldsymbol D\)：

\[
\operatorname{Cov}(\boldsymbol D)_{ij}=D_iD_j\operatorname{Cov}(\hat{\boldsymbol\theta})_{ij},\qquad
\operatorname{Cov}(\boldsymbol k)=\Pi\operatorname{Cov}(\boldsymbol D)\Pi^T .
\tag{S35}
\]

拟合质量用各通道的归一化残差衡量（\(c\in\{r,\phi,a\}\) 表示横摆角速度、铰接角、加速度计通道，\(N_c\) 为该通道误差个数）：

\[
\rho_c=\sqrt{\frac1{N_c}\sum_{m\in c}\frac{e_m^2}{S_m}} .
\tag{S36}
\]

模型正确、噪声标定准确时 \(\rho_c\approx1\)。注意两点：(1) (S34) 是模型正确、噪声为白噪声时的渐近协方差（略去 (S19) 的方差导数项，略偏保守），不含模型结构误差造成的偏差——名义车给出
0.05%、0.06%、0.44%，实际误差 1.5%、2.6%、7.4%（为 1σ 的 17–43 倍）；工程上应以重复试验（或数据分两半分别标定）的离散度作为不确定度。
(2) 完整真值上横摆角速度通道 \(\rho_r=2.15\)，反映的是 docs/1 §6 (K27) 的结构误差（轮胎非线性与松弛）而不是噪声；\(\rho\) 对漏掉轴组项这类缺项并不敏感
（第 8.6 节：漏掉后 \(\rho_\phi\) 只从 1.01 升到 1.15，与雷达噪声规格的误差无法区分），不能代替正确的模型。

### 6.8 为什么可行、为什么稳健

**可行。** 初始状态已知、动力学稳定（第 6.3 节），开环仿真误差有界；零偏由直行段给出，比例与零偏闭式求解，雷达时延取已知值；剩下 3 个未知数，
PSO 在低维盒子里找到全局最小所在的谷，Levenberg–Marquardt 精修落到谷底（第 6.6 节）。

**对模型结构误差稳健。** 模型结构有误时，估计值收敛到使准则期望值最小的"伪真值"，准则在频域上如何加权模型误差决定了伪真值偏多少。
设真车从转角到某一输出的传递函数为 \(G_0\)，模型为 \(G(\boldsymbol\theta)\)，输入谱为 \(\Phi_u(\omega)\)，输出端噪声谱为 \(\Phi_v(\omega)\)。
数据量很大、输入与噪声独立时，预测误差类准则的极限为（Ljung，参考文献 [26] 第 2 版第 8.5 节；该式针对单输入单输出、等间隔采样，
用于本方案三个通道、雷达不等间隔的准则时只作定性说明）

\[
\frac1N \mathcal J(\boldsymbol\theta)\ \to\ \frac1{2\pi\sigma_\nu^2}\int_{-\pi}^{\pi}
\frac{\big\lvert G_0(e^{j\omega})-G(e^{j\omega},\boldsymbol\theta)\big\rvert^2\,\Phi_u(\omega)+\Phi_v(\omega)}{\big\lvert H(e^{j\omega},\boldsymbol\theta)\big\rvert^2}\,d\omega ,
\tag{S37}
\]

\(N\) 为数据点数，\(H\) 为准则隐含的噪声模型（新息形式的传递函数），\(\sigma_\nu^2\) 为新息方差，\(\omega\) 为归一化角频率，\(j\) 为虚数单位。
输出误差准则 (S31) 对应 \(H\equiv1\)，第二项是常数：
模型误差按输入谱加权，集中在试验激励所在的 1.5 Hz 以下，也就是 MPC 的 2 s 预测真正依赖的频段。附录 B 的一步预测误差法带随机游走的横坡场和
过程噪声，\(\lvert H\rvert\) 在低频很大，\(1/\lvert H\rvert^2\) 把权重推向高频——那里正是 docs/1 §6 (K27) 与真车差别最大的地方（轮胎松弛的时间常数 \(\sigma_\alpha/U\approx40\) ms）。
这解释了附录 C 的排序：一步预测误差法 5.48%，精简方案 4.42%，多步预测误差精修 3.66%（它每 0.5 s 从滤波状态重新出发，去掉了缓慢累积的误差，
同时仍按低频加权）。

**可辨识。** 稳态部分（台阶段）决定 \(K_{\rm us},K_{\rm ar}\)，瞬态部分（正弦、伪随机）决定 \(\ell\)；沿 \(\ell\) 方向的准则剖面见第 8.4 节，瞬态数据给出的曲率
是准稳态数据的约 30 倍。

---

## 7. 工程流程

### 7.1 试验矩阵

每个载荷状态（建议空载、半载、满载，轴荷秤称重）重复（重型车辆组合的横向稳定性试验方法另见 ISO 14791，参考文献 [33]）：

| 项目 | 车速 | 内容 | 时长 | 用途 |
|---|---|---|---|---|
| 静止（可选） | 0 | 发动机怠速、车辆静止 | 开始、结束各 30 s | 陀螺零偏的另一来源、漂移检查 |
| 准稳态台阶 | 10、15、20 m/s | 直行 3 s 后左右各 0.5/1.0/1.5/2.0 m/s²，保持 6 s，过渡 3 s | 每车速约 90 s | 稳态增益：\(K_{\rm us},K_{\rm ar}\) |
| 正弦转向 | 同上 | 直行 2 s 后峰值 1.5 m/s²，0.3 Hz，4 周期 | 每车速约 20 s | 瞬态：\(\ell\) |
| 伪随机转向 | 同上 | 直行 2 s 后 RMS 1.0 m/s²，0.05–1.5 Hz（转向机器人或驾驶员跟踪显示目标） | 每车速 90 s 以上 | 瞬态：\(\ell\)、\(C_{2r}\) |
| 直线 | 同上 | 保持直线 | 每车速 15 s | 零偏 |
| 留出验证 | 12、18 m/s | 双移线、角阶跃、另一组伪随机 | 每车速约 2 min | 第 7.5 节验收 |

两条硬性要求：**每段以至少 2 s 直行开始**（转角为零、车速稳定），它同时提供零初值 (S24) 与零偏 (S22)；**准稳态台阶段不能省**，
去掉它们后铰接角 2 s 预测误差从 0.046° 变差到 0.062°（第 8.5 节）。全部在平坦干燥路面上进行。

### 7.2 数据要求

- 转角、横摆角速度、加速度计、车速同一时钟、等间隔、**50 Hz** 记录（20 Hz 时输入噪声的影响增大，附录 B.7.3）；雷达铰接角记录**接收时刻**（同一时钟）。
- 时间戳：采样时间戳取整到名义周期，有抖动时重采样到名义周期（离散矩阵按步长缓存，第 1.2 节）；雷达到达时刻不动。
- 通道对齐：时间戳必须是量测时刻，扣除总线与滤波器的群时延；通道间残余偏斜小于半个采样周期（附录 B.3.3：半个采样的输入延迟会被误读成动态特性）。
- 雷达数据包带扫描时刻时：把扫描时刻填入 `arrivalTime`，`lidarDelay` 取 0，`lidarDelayJitterStd` 取约 0。
- 每段数据以直行开始；明显加减速（\(\lvert\dot U\rvert>0.3\ \mathrm{m/s^2}\) 量级）的片段剔除或单独成段。切段不拼接：从一段中切出的部分必须重新以 ≥ 2 s 直行开始；
  在停车或强加减速处切开。
- 车辆参数（docs/1 §1.2 的定义，由轴荷秤数据按 (S6) 的静力平衡求出）：牵引车单独称重得前、后轴（组）载荷 \(W_{1f}^0,W_{1r}^0\)，
  \(m_1g=W_{1f}^0+W_{1r}^0\)、\(a_1=L_1W_{1r}^0/(m_1g)\)、\(b_1=L_1-a_1\)（\(L_1\) 量到后轴组形心）；牵引销在后轴组形心前方 \(e_{\rm h}\) 处时 \(d_1=b_1-e_{\rm h}\)；
  带挂称重得牵引销载荷 \(W_h=W_{1f}+W_{1r}-m_1g\) 与半挂车轴组载荷 \(W_{2r}\)，\(m_2g=W_h+W_{2r}\)、\(a_2=L_2W_{2r}/(m_2g)\)、\(b_2=L_2-a_2\)
  （\(L_2\) 为牵引销到半挂车轴组形心的距离）。
- 轴组：\(\lambda^2=\sum_jC_j\Delta x_j^2/\sum_jC_j\)（(S13a)，对轴组内各轴求和，\(\Delta x_j\) 相对形心；等刚度双轴 \(\lambda=s/2\)、三轴 \(\lambda=s\sqrt{2/3}\)），
  据此填写 \(\lambda_{1r},\lambda_{2r}\)（漏填 \(\lambda_{2r}\) 会使 \(C_{2r}\) 偏 +67%，残差只有 \(\rho_\phi\) 从 1.01 升到 1.15，第 8.6 节）；
  提升轴抬起时按剩余各轴重新计算 \(\lambda\) 与轴组形心位置（\(b_1\) 或 \(b_2\)）。
- \(I_2\)：空挂车惯量加货物惯量（质量 \(m_{\rm c}\)、长 \(l_{\rm c}\)、宽 \(w_{\rm c}\) 的货物按均质长方体取 \(m_{\rm c}(l_{\rm c}^2+w_{\rm c}^2)/12\)），各自用平行轴定理移到合成质心后相加；
  \(I_2\) 误差的影响见第 9.7 节。
- 转向传动比已标定（\(C_{1f}\) 是相对 \(\delta\) 的等效值）；量出加速度计在质心前方的距离 \(x_{\rm imu}\)。
- 车速的系统误差会直接传给刚度（0.05 m/s 使 \(C_{1r}\) 偏约 0.2%，第 6.3 节）：轮速换算用的轮胎滚动半径应按实车标定。
- 雷达野值（建议）：准则是二次的（Huber 选项为实验性且默认关闭，第 7.4 节），对野值敏感。标定前剔除变化率超过物理极限的帧；必要时按第一次标定结果
  剔除 \(\lvert e_{\phi,p}\rvert/\sqrt{S_{\phi,p}}>5\) 的帧后重跑一次（`OutputErrorProblem::evaluate` 取 `keepErrors = true` 时 `errors`、`variances` 中的雷达部分）；
  剔除超过 1% 时先检查雷达。

### 7.3 标定步骤与代码

```text
1. 采集（第 7.1 节），切成 IdentificationSegment，每段从直行开始
2. calibrateCorneringStiffnessDirect：零偏 (S22) → PSO 最小化 (S31) → LM 精修 (S33a) → 不确定度与残差 (S34)–(S36)
3. 验收（第 7.5 节）；通过后保存刚度、加速度计比例与零偏、三个零偏、所用的雷达时延、标定时的轴荷
```

```cpp
#include "truck_model/stiffness_direct_calibration.hpp"

#include <cmath>
#include <vector>

// standstillBias：停车静止标定的陀螺零偏 [rad/s]；传 NaN 时取引导段均值（默认做法）
truck_model::DirectCalibrationResult calibrate(
    const std::vector<truck_model::IdentificationSegment>& segments, double standstillBias) {
    constexpr double kDeg = 0.017453292519943295;                  // 1° [rad]

    truck_model::Parameters vehicle;           // docs/1 §1.2，SI 单位；此处为第 3.2 节的算例，按实车填写（第 7.2 节）
    vehicle.m1 = 8000.0;
    vehicle.iz1 = 25000.0;
    vehicle.a1 = 1.5;
    vehicle.b1 = 2.5;
    vehicle.d1 = 2.5;                                              // 牵引销在后轴正上方
    vehicle.m2 = 18000.0;
    vehicle.iz2 = 1.4e5;
    vehicle.a2 = 4.0;
    vehicle.b2 = 3.0;
    vehicle.tractorRearGroupRadius = 0.0;                          // λ1r：单驱动轴
    vehicle.semitrailerGroupRadius = 1.31 * std::sqrt(2.0 / 3.0);  // λ2r：等刚度三轴、轴距 1.31 m，(S13a)
    vehicle.c1f = vehicle.c1r = vehicle.c2r = 1.0;                 // 占位：不使用，但 validationError 要求 > 0
    vehicle.vx = 1.0;                                              // 占位：不使用（按实测车速分档），但须 > 0

    truck_model::DirectCalibrationConfig config;
    config.yawRateNoiseStd = 0.1 * kDeg;                           // 按实际传感器填写
    config.accelerationNoiseStd = 0.05;
    config.lidarNoiseStd = 0.5 * kDeg;
    config.lidarDelayJitterStd = (0.4 - 0.1) / std::sqrt(12.0);    // 时延 100–400 ms 均匀分布
    config.imuLeverArm = 0.0;                                      // IMU 在质心前方的距离 [m]
    config.lidarDelay = 0.25;                                      // 已知的雷达平均时延（规格值）；数据包带扫描时刻时为 0
    // config.estimateLidarDelay = true;                           // 可选：时延作第 4 维一并搜索
    if (std::isfinite(standstillBias)) {                           // 用静止标定的陀螺零偏时
        config.estimateYawRateBias = false;
        config.yawRateBias = standstillBias;
    }
    return truck_model::calibrateCorneringStiffnessDirect(vehicle, segments, config);
}
// 结果：stiffness（C1f、C1r、C2r）；relativeStd（统计相对标准差，不含模型结构偏差，(S34)）
// lidarDelay / lidarDelayStd、accelerometerScale / accelerometerBias、offsets（δ0、b_r、φ0）
// normalizedResidual：(S36)；coordinates / coordinateCovariance：在线层的输入（第 9 章、第 12.2 节第 7 步）
// segments：各段引导段均值与共同零偏之差、分段归一化残差（第 7.5 节第 6 条）
```

**失败处理。** `calibrateCorneringStiffnessDirect` 在下列情况抛 `std::invalid_argument`：配置无效（`DirectCalibrationConfig::validationError()` 非空）、
车辆参数无效（`Parameters::validationError()` 非空，或 `staticAxleLoads` 得到非正轴荷）、没有数据段、某段 `segmentValidationError` 非空、
所有段的引导段窗口 \([t_{0,s}+\tau_{\max},t_{0,s}+T_L]\) 内都没有雷达帧；搜索盒内没有可行候选（PSO 最优值为 \(+\infty\)）时抛 `std::runtime_error`。
Levenberg–Marquardt 精修中某个扰动点不可行（灵敏度算不出）、8 次阻尼尝试仍不下降或下降小于 \(10^{-6}\) 时停止精修，保留当前最优点。
最优点的灵敏度算不出或信息矩阵不正定时，`relativeStd` 与 `coordinateCovariance` 为 NaN（`lidarDelayStd` 只在搜索时延时为 NaN，否则为 0）。
(S30) 退化（\(\Delta_f\le10^{-12}N_a^2\)，例如 \(\hat f_k\) 全为零）时取 \(\hat c_a=1\)、\(\hat b_a\) 为 \(a_{{\rm m},y1,k}-\hat f_k\) 的均值。
附录 D 的独立类不抛异常，以 `ok == false` 与 `message` 报告同类错误。

### 7.4 配置项

代码字段一律用 SI 单位（rad、rad/s、m/s²、m、s）；下表中角度类默认值换算成度只为便于阅读。

| 配置 | 默认 | 含义与何时修改 |
|---|---|---|
| `leadIn` | 2.0 s | 每段开头的直行时长；雷达零偏取自引导段（默认）时必须大于 `maximumLidarDelay` |
| `yawRateNoiseStd`、`accelerationNoiseStd`、`lidarNoiseStd` | 0.1°/s、0.05 m/s²、0.5° | (S31) 的权重，按传感器规格填写 |
| `lidarDelayJitterStd` | 0.0866 s | (S28) 的 \(\sigma_\tau\)，按时延分布填写 |
| `useAccelerometer` | true | 加速度计通道；不可靠时关闭（RMS 4.42% → 4.63%） |
| `imuLeverArm` | 0 m | (S29) 的 \(x_{\rm imu}\)：IMU 在牵引车质心前方的距离 |
| `lidarDelay`、`maximumLidarDelay` | 0.25 s、0.6 s | 已知的雷达平均时延（规格值；数据包带扫描时刻时为 0）；真实时延的上界，决定参与比较的雷达帧与引导段内取雷达零偏的帧。`validationError` 要求：不搜时延时 0 ≤ `lidarDelay` ≤ `maximumLidarDelay`；雷达零偏取自引导段时 `maximumLidarDelay` < `leadIn` |
| `estimateLidarDelay` | false | 可选：时延在 \([0,\tau_{\max}]\) 内作第 4 维一并搜索；时延规格不明时用（第 8.2、8.5 节） |
| `estimateYawRateBias`、`yawRateBias` | true、0 rad/s | 陀螺零偏取引导段均值，或填静止标定值（rad/s） |
| `minimumCoefficient`、`maximumCoefficient` | 2、12 rad\(^{-1}\) | 搜索盒 (S32)：整轴 \(C/W\) 的范围 |
| `minimumSpeed` | 3 m/s | 低于该值的实测车速按该值代入 docs/1 §6 (K27) 与 (S29) 的运动学项 \(U_kr_1\)（钳位，采样不剔除）；(K27) 含 \(1/U\) 项 |
| `swarm` | 32 粒子、150 代；连续 25 代下降 ≤ 1 即停止（绝对判据） | PSO 规模与停止条件 (S33)、第 6.6 节 |
| `refinementIterations` | 10 | (S33a) 的 Levenberg–Marquardt 步数上限；0 为不精修 |
| `estimateNoiseLevels`、`fitOutputOffsets`、`lidarHuberThreshold` | false、false、0 | 实验性选项（通道噪声水平估计、雷达与陀螺零偏的全数据闭式估计、雷达 Huber 稳健损失），评估尚未完成，保持关闭；本文结果均在关闭时得到 |

### 7.5 验收（建议值）

1. 三个刚度离搜索盒边界至少 5%；贴边说明盒子太窄或数据有问题。
2. 各通道归一化残差 \(\rho_c\le2.5\)（完整真值上为 2.15 / 1.01 / 1.40）；明显更大说明几何、质量参数或传感器规格有误。
3. 同一车况两次试验（或数据分成两半分别标定），三个刚度相差 ≤ 5%。(S34) 的统计标准差偏小，不能代替这一条。
4. 平路试验场的留出数据上 2 s 开环预测：横向误差 ≤ 0.05 m，铰接角误差 ≤ 0.1°（公共道路有横坡，开环预测器不知道横坡，横向误差不适用这一门限，第 8.3 节）。
   第 8.3 节的定义从真值状态出发、比较真值横向位置，只能在仿真中计算。实车上：取以 ≥ 2 s 直行开始的留出段，以标定的刚度与时延从零状态
   按 (S24)–(S30) 开环仿真整段（即在留出段上构造 `OutputErrorProblem` 并调用 `evaluate`：零偏取留出段自己的引导段均值，\(\hat c_a,\hat b_a\) 闭式重解），
   由返回的 `channelSquares`/`channelCount` 按 (S36) 得到横摆角速度与铰接角通道的 \(\rho_c\)，应不高于标定值的约 1.2 倍；
   有 RTK-GNSS/INS 基准时，再从直行时刻（状态为零）起做 2 s 开环预测，按上述门限检查横向与铰接角误差。
5. 采用引导段陀螺零偏时，与静止标定相差 ≤ 0.01°/s；时延作第 4 维搜索时，估出的时延应在规格范围内（100–400 ms）。
6. 各段引导段均值与共同零偏 (S22) 之差（`result.segments` 的 `leadInSteering`、`leadInYawRate`）不超过 \(4\sigma_\delta/\sqrt{N_s}\)、\(4\sigma_r/\sqrt{N_s}\)，
   \(N_s\) 为该段引导段采样数（50 Hz、2 s 时约 100，对应 0.008°、0.04°/s；完整真值上 12 段最大为 0.0035°、0.023°/s）。
   超出说明该段开头不是稳定直行（仍在转向或回正、侧风、横坡）或零偏在试验中漂移，(S22) 的前提不成立；剔除该段或加长直行后重做。
   分段归一化残差 `segments[s].normalizedResidual` 只用于定位，不设统一门限：模型结构误差集中在强激励段，
   完整真值上 10 m/s 伪随机转向段的 \(\rho_r\) 为 4.5，而 12 段的中位数为 1.2。
7. 加速度计比例：安装正确的 IMU 上 \(\hat c_a\) 约为 1.0–1.1（\(c_a=1+gk_{\rm r}\)，本研究 1.06）。\(\hat c_a<0\) 说明加速度计 \(y\) 轴装反：
   (S30) 把符号吸收进 \(\hat c_a,\hat b_a\)（\(\mathcal J\) 与刚度都不变），但交给在线层等下游之前应改正安装或符号。
8. `relativeStd` 或 `coordinateCovariance` 为 NaN：最优点的信息矩阵不正定（激励不足或数据有问题），拒绝该次标定。

---

## 8. 结果与分析

数据来源（命令见第 13.8 节）：`truck_stiffness_study` 一次运行（约 5 min）生成第 8.1、8.3、8.4、8.6 节与第 9 章（第 9.10、9.11 节除外）的数据和图；
`truck_stiffness_schemes` 生成第 8.2 节主表与附录 C 的比选（完整真值约 4.3 min；加 `--linear` 为线性真值，约 4.1 min），
`--direct`、`--direct --linear` 生成第 8.2 节的变体，`--direct --sensitivity` 生成第 8.5 节的表，`--online` 生成第 9.10、9.11 节。
第 8.5 节线性真值上的时延设错数值、两种真值上 \(\mathcal J\) 的升高与估出的时延，以及第 6.6 节的种子与停止门限对比，来自构建之外的开发探针
（build-tools 目录下的 delay_error_probe.cpp、direct_seed_probe2.cpp、stall_tolerance_probe.cpp），不随仓库提供。
数据来自第 10 章的真值车，不是 docs/1 §6 (K27) 模型本身。

### 8.1 标定结果

**试验场数据。** 车速 10/15/20 m/s，每个车速四段：准稳态台阶（±0.5/1.0/1.5/2.0 m/s²，保持 6 s）、正弦转向（1.5 m/s²，0.3 Hz，4 周期）、
伪随机转向（RMS 1.0 m/s²，40 个余弦 0.05–1.5 Hz，90 s）、直线（15 s）；每段以 2–3 s 直行开始；共 12 段、644 s、50 Hz。
真值车的转角零偏 0.12°、陀螺零偏 0.15°/s、雷达零偏 0.3°、加速度计比例 1.0589、零偏 0.04 m/s²，雷达时延在 100–400 ms 均匀分布（第 10.4 节）。

**表 8-1 三刚度**（kN/rad；误差相对第 10.5 节定义的真值；1σ 为 (S34) 的统计相对标准差）

| 工况 | 轴 | 真值 | 估计 | 误差 | 1σ |
|---|---|---|---|---|---|
| 名义 18 t，雷达 0.5° | \(C_{1f}\) | 224.9 | 221.6 | −1.46% | 0.05% |
| | \(C_{1r}\) | 585.5 | 570.5 | −2.57% | 0.06% |
| | \(C_{2r}\) | 724.1 | 670.8 | −7.36% | 0.44% |
| 名义 18 t，雷达 3.5° | \(C_{1f}\) | 224.9 | 221.6 | −1.46% | 0.05% |
| | \(C_{1r}\) | 585.5 | 570.4 | −2.58% | 0.06% |
| | \(C_{2r}\) | 724.1 | 666.3 | −7.98% | 0.53% |
| 重载 30 t，雷达 0.5° | \(C_{1f}\) | 224.9 | 224.2 | −0.33% | 0.05% |
| | \(C_{1r}\) | 758.4 | 743.9 | −1.91% | 0.05% |
| | \(C_{2r}\) | 1118.3 | 1045.4 | −6.51% | 0.36% |

**表 8-2 其他估计量**（梯度单位 °/(m/s²)；\(K_{\rm us}\)、\(K_{\rm ar}\)、\(\ell\) 与三个零偏列为"估计 / 真值"；\(\hat c_a\) / \(\hat b_a\) 列为两个估计值
（真值 1.0589 / 0.040 m/s²）；\(\rho\) 列为三个通道的值；耗时为单线程）

| 工况 | \(K_{\rm us}\) | \(K_{\rm ar}\) | \(\ell\) | \(\hat c_a\) / \(\hat b_a\) | \(\hat\delta_0\) [°] | \(\hat b_r\) [°/s] | \(\hat\phi_0\) [°] | \(\rho_r/\rho_\phi/\rho_a\) | 评估 / 代 | 耗时 [s] |
|---|---|---|---|---|---|---|---|---|---|---|
| 名义，0.5° | 0.217 / 0.225 | 0.197 / 0.234 | 1.076 / 1.048 | 1.0608 / 0.040 | 0.119 / 0.120 | 0.146 / 0.150 | 0.339 / 0.300 | 2.15 / 1.01 / 1.40 | 3351 / 103 | 19.6 |
| 名义，3.5° | 0.216 / 0.225 | 0.192 / 0.234 | 1.076 / 1.048 | 1.0608 / 0.040 | 0.119 / 0.120 | 0.146 / 0.150 | 0.571 / 0.300 | 2.15 / 1.01 / 1.40 | 3703 / 114 | 21.7 |
| 重载，0.5° | 0.057 / 0.076 | 0.282 / 0.320 | 1.221 / 1.198 | 1.0606 / 0.039 | 0.119 / 0.120 | 0.146 / 0.150 | 0.339 / 0.300 | 2.07 / 1.01 / 1.34 | 3062 / 94 | 18.8 |

雷达平均时延取已知的 0.25 s（真值时延在 100–400 ms 均匀分布的均值）。三个零偏都在 (S23) 的 1σ 量级内（雷达 3.5° 时 \(\hat\phi_0\) 的 1σ 为 \(3.5^\circ/\sqrt{167}=0.27^\circ\)）；加速度计比例与零偏闭式解接近真值。
\(C_{2r}\) 的偏差来自 \(D_{2r}=\ell-K_{\rm ar}\)：估计 \(1.076-0.197=0.879\)，真值 \(1.048-0.234=0.814\)，偏大 8.0%，\(C_{2r}\propto1/D_{2r}\) 于是偏小 7.4%；
\(K_{\rm ar}\) 偏小与 \(\ell\) 偏大两项同向叠加。横摆角速度通道 \(\rho_r\approx2.1\) 反映 docs/1 §6 (K27) 的结构误差（第 6.7 节）。

![精简方案的 PSO 收敛曲线](images/stiffness_pso_convergence.svg)

### 8.2 与其他方案的比较

4 组试验场数据（名义 18 t 三组不同的噪声与伪随机种子，重载 30 t 一组）上的平均值；附录 C 给出全部 21 种方案。

**表 8-3**

| 方案 | 线性真值 RMS | 完整真值平均 \(\lvert e\rvert\) \(C_{1f}/C_{1r}/C_{2r}\) | RMS | 最差 | 2 s 预测（横向 / \(\phi\)） | 耗时 [s] |
|---|---|---|---|---|---|---|
| **精简方案（本章）** | 0.17% | 1.14 / 2.38 / 7.17% | 4.42% | 7.78% | 0.024 m / 0.045° | 17.6 |
| 高精度流水线 A+B+C+D+E（附录 B） | 0.13% | 0.99 / 2.25 / 5.82% | 3.66% | 6.24% | 0.024 m / 0.044° | 19.1 |
| 预测误差法（流水线 D 级） | 0.15% | 2.05 / 3.71 / 8.49% | 5.48% | 8.86% | 0.024 m / 0.044° | 16.9 |
| 增广 EKF 联合估计 | 0.14% | 1.67 / 3.17 / 5.47% | 3.78% | 6.71% | 0.024 m / 0.045° | 0.3 |
| 原输出误差 + PSO（附录 C 的 P6） | 0.48% | 1.33 / 3.05 / 11.25% | 6.78% | 15.41% | 0.024 m / 0.057° | 51.5 |

4 组数据上精简方案的有符号误差为 −1.5/−2.6/−7.4%、−1.4/−2.5/−7.0%、−1.4/−2.5/−7.8%、−0.3/−1.9/−6.5%，不同噪声与激励种子之间的离散
很小（\(C_{2r}\) 约 0.8%）。变体：不用加速度计 4.63%（线性真值 0.23%），时延作第 4 维搜索 4.45%（0.16%），改用静止陀螺零偏 4.43%（0.17%）。时延取对时，多搜一维对精度没有可见的好处，耗时多约 20%；时延设错的影响见第 8.5 节。

### 8.3 预测误差

验证数据独立于标定数据：12、18 m/s 下的双移线、角阶跃、伪随机（60 s，不同种子），50 Hz；另有 300 s 高速公路数据（20 Hz，含弯道超高、横坡、换道）。
每隔 0.5 s 以真值状态为初值、按给定转角用 docs/1 §6 (K27) 模型做 2 s 开环预测，统计第 2 s 时的 RMS 误差："横向"为牵引车质心在预测起点航向坐标系中的
横向位置误差，"\(\phi\)"为铰接角误差。

**表 8-4 2 s 开环预测误差（名义 18 t）**

| 参数集 | \(C_{1f}/C_{1r}/C_{2r}\) [kN/rad] | 试验场横向 [m] | 试验场 \(\phi\) [°] | 高速横向 [m] | 高速 \(\phi\) [°] |
|---|---|---|---|---|---|
| 仓库默认 (K27) | 220.0 / 300.0 / 500.0 | 0.539 | 2.616 | 0.500 | 3.125 |
| 先验 A（附录 B.1） | 258.9 / 623.5 / 646.2 | 0.107 | 0.066 | 0.143 | 0.043 |
| 精简方案，单轴 (K27) 模型 | 218.0 / 537.9 / 1210.8 | 0.025 | 0.223 | 0.202 | 0.236 |
| **精简方案** | **221.6 / 570.5 / 670.8** | **0.025** | **0.046** | **0.204** | **0.051** |
| 高精度流水线 | 222.1 / 571.5 / 681.1 | 0.024 | 0.044 | 0.203 | 0.043 |
| 真值（线性化） | 224.9 / 585.5 / 724.1 | 0.025 | 0.046 | 0.203 | 0.037 |

![2 s 开环预测的横向误差](images/stiffness_prediction_lateral.svg)

![2 s 开环预测的铰接角误差](images/stiffness_prediction_articulation.svg)

仓库默认参数的 \(C_{1r}\) 只有实际值的一半，18 m/s 验证工况已超过其 17.55 m/s 的临界车速，误差达 0.54 m / 2.6°。试验场上精简方案与真值刚度一样好（0.025 m / 0.046°），
高速工况的铰接角误差 0.051° 则大于真值刚度的 0.037° 与流水线的 0.043°。高速工况下开环预测器不知道横坡，除仓库演示参数外，各参数集的横向误差都在 0.14–0.21 m，横坡掩盖了刚度差异。

### 8.4 可辨识性：沿公共水平 \(\ell\) 的准则剖面

固定 \(K_{\rm us},K_{\rm ar}\) 为精简方案的估计值、只改变 \(\ell\)，分别在准稳态台阶段（3 段）和正弦 + 伪随机段（6 段）上计算准则 (S31)，
表中为相对剖面最小值的增量（无量纲）：

| \(\ell\) 相对估计值 | −20% | −10% | −5% | −2.5% | 0 | +2.5% | +5% | +10% | +20% |
|---|---|---|---|---|---|---|---|---|---|
| 准稳态 \(\Delta\mathcal J\) | 4271 | 1042 | 257 | 64 | 0 | 65 | 256 | 1015 | 3995 |
| 瞬态 \(\Delta\mathcal J\) | 152954 | 37325 | 9698 | 2706 | 0 | 1393 | 6704 | 28378 | 111390 |

![沿公共水平 ℓ 的输出误差准则剖面](images/stiffness_cost_profile.svg)

两条曲线在 2.5% 的网格上都在估计值处取最小；±10% 处瞬态数据的增量是准稳态的 28–36 倍：\(\ell\) 主要由瞬态数据决定，与第 3.6 节的结论一致。
剖面在两个子集上分别计算：子集的零偏取自本子集的引导段，加速度计比例与零偏按本子集闭式求出，所以子集剖面的极小点与全数据估计略有差别
（瞬态剖面过 0、±2.5% 三点的抛物线极小点约在 +0.4%，准稳态剖面约在 0）。

### 8.5 敏感性

名义 18 t 第 1 组数据（完整真值）：

| 情形 | 精简方案 \(C_{1f}/C_{1r}/C_{2r}\) 误差 [%] | RMS | \(\phi\) 2 s [°] | 流水线 RMS | 流水线 \(\phi\) 2 s [°] |
|---|---|---|---|---|---|
| 雷达 0.5°，完整试验矩阵 | −1.46 / −2.57 / −7.36 | 4.58 | 0.046 | 3.76 | 0.044 |
| 雷达 0.5°，完整，时延设为 0 s | −1.53 / −2.56 / −5.43 | 3.57 | 0.044 | — | — |
| 雷达 0.5°，完整，时延设为 0.15 s | −1.49 / −2.56 / −6.58 | 4.16 | 0.045 | — | — |
| 雷达 0.5°，完整，时延设为 0.35 s | −1.45 / −2.59 / −8.18 | 5.02 | 0.048 | — | — |
| 雷达 3.5°，完整试验矩阵 | −1.46 / −2.58 / −7.98 | 4.92 | 0.047 | 4.02 | 0.044 |
| 雷达 0.5°，去掉准稳态台阶 | −1.13 / −3.00 / −0.97 | 1.93 | 0.062 | 1.11 | 0.063 |
| 雷达 3.5°，去掉准稳态台阶 | −1.13 / −2.98 / +0.16 | 1.84 | 0.067 | 3.79 | 0.095 |

雷达噪声增大 7 倍，精简方案只退化 0.3 个百分点。去掉台阶段后，相对"小侧偏角线性化"真值的刚度误差反而变小，但 2 s 铰接角预测从 0.046° 变差到
0.062°：台阶段覆盖了 MPC 常用的中等侧向加速度，使估计值代表这一区间的等效刚度。试验矩阵应保留台阶段（第 7.1 节）。

时延设错基本只影响 \(C_{2r}\)（\(C_{1f}\)、\(C_{1r}\) 的变化不超过 0.15 个百分点），且近似线性：完整真值上每错 0.1 s 约 0.8 个百分点；同一组数据的线性真值上约 1.8 个百分点，
设为 0、0.15、0.25、0.35 s 时 \(C_{2r}\) 误差为 +4.63%、+1.82%、+0.03%、−1.70%。完整真值上把时延设小反而使 RMS 变小（设为 0 时 3.57%），
这只是时延误差恰好抵消了一部分结构偏差（\(C_{2r}\) 偏 −7.4%），不是改进：线性真值上没有可抵消的偏差，同样设错直接带来 +4.6% 的偏差。
适应度在正确时延处最小，设错 0.1 s 时 \(\mathcal J\) 升高约 500–660，远超统计波动。所以雷达时延规格不明时，先在一次标定中把它作第 4 维搜索
（`estimateLidarDelay`；这组数据上估出线性真值 0.252 ± 0.004 s、完整真值 0.256 ± 0.004 s），再把结果固定为 `lidarDelay`。

### 8.6 单轴模型对照

同一批数据，不计半挂车三轴组的 (S13b) 项（\(\lambda_{2r}=0\)）：\(C_{1f}\) −3.07%、\(C_{1r}\) −8.14%、\(C_{2r}\) +67.2%，铰接角 2 s 预测误差 0.223°（正确模型 0.046°）。
归一化残差为 2.18 / 1.15 / 1.41（正确模型 2.15 / 1.01 / 1.40），只有铰接角通道上升：约 6370 帧雷达上 \(\sum e^2/S\) 增加约
\(6370\times(1.15^2-1.01^2)\approx1.9\times10^3\)，是其抽样标准差 \(\sqrt{2\times6370}\approx113\) 的约 17 倍，雷达噪声规格准确已知时统计上显著；
但 \(\rho_\phi=1.15\) 远低于第 7.5 节的门限 2.5，也与把雷达噪声规格设小约 12% 的效果无法区分。**残差不能可靠地发现这类模型缺项**，轴组几何必须按实车填写。
高精度流水线用单轴模型时 \(C_{2r}\) 偏 +17%（附录 B.7.1）。

### 8.7 局限

1. **\(C_{2r}\) 偏差约 −7%**（流水线约 −6%），来自 docs/1 §6 (K27) 模型的结构局限（未含轮胎非线性、松弛、载荷转移）与第 10.5 节的定义差异。半挂车轴刚度对列车稳定性的影响占比远小于牵引车两轴（参考文献 [23]）。
2. **不确定度。** (S34) 只是统计不确定度，不含模型结构偏差；以重复试验的离散度作为工程不确定度（第 7.5 节第 3 条）。
3. **适用条件。** 每段以直行开始、平坦路面、车速低于临界车速、准恒速；动态参数 \(I_1,I_2,a_2\) 视为已知，其误差会被刚度吸收。
4. **只有仿真验证**，实车试验（第 7 章）尚未进行。
5. **工具链。** 本机只有 MinGW-w64 GCC 13.2，MSVC 构建（CMake 已配置 `/W4 /permissive- /utf-8`）未能验证。
6. **在线辨识**（第 9 章）是独立模块，MPC Studio 尚未接入；它的局限见第 9.9 节末与第 9.11 节。

---

## 9. 在线辨识：带挂与不带挂切换

量产车上，同一台牵引车会挂不同载荷、甚至不同的半挂车，也会不带挂行驶。在线辨识只读量产信号、挂接状态和总质量估计，不需要离线标定。

**推荐的在线方案：PSO 优先、在线辨识器兜底（第 9.11 节）。** 第 6 章的 PSO 方案在车上周期性地批处理最近的直行起始段（第 9.10 节），结果通过两道门限
（加速度计归一化残差 ≤ 1.2，各刚度的统计 1σ ≤ 1.3%）才发布；平路上它每段结束时的 2 s 横向预测与真值刚度相当，优于在线辨识器，铰接角预测两者互有高低。
它不建模横坡，有横坡时结果被门限挡下。每个构型阶段内先发布在线辨识器的估计；PSO 的批处理结果第一次通过门限后（交接，平路仿真中为切换后 4–10 min）改发布 PSO 的，
直到下一次构型切换，交接后被挡下的批不换回；横坡从阶段开始就存在、每批都被挡下时，整个阶段发布的都是在线辨识器的估计。两者同时运行，批处理与窗口求解放在控制任务之外。
两道门限是在第 9.10 节的仿真上按逐批结果选的：模型误差更大时平路的批的 \(\rho_a\) 也超过 1.2（第 8.1 节试验场数据上为 1.34–1.40，表 8-2），
所以门限须在目标车的平路数据上重新整定（附录 E.4 第 5 步），否则 PSO 可能永远不交接，混合方案退化为在线辨识器。

第 9.1–9.9 节描述在线辨识器 `OnlineStiffnessIdentifier`（`online_stiffness_identifier.hpp`；混合方案中的兜底，也可单独使用）：从轮胎数据先验（附录 B.1）出发，
在公共道路上收敛；挂接状态切换时沿用牵引车已学到的知识，半挂车从先验重新开始。第 6 章的离线标定若有，可作为更好的起点（第 9.6 节的记忆），但不是必需的。
第 9.10 节描述 PSO 批处理及三种方案的对比，第 9.11 节描述组合规则、结果与车上的架构。独立实现：PSO 批处理与混合方案见附录 E，在线辨识器见附录 F。

### 9.1 结构

本节至第 9.9 节描述在线辨识器。推荐的在线方案中它是兜底（第 9.11 节）：每个构型阶段内，PSO 周期批处理（第 9.10 节）第一次发布通过门限的结果之前发布本辨识器的估计，
此后到下一次构型切换不再发布它的（交接后被挡下的批不换回）；它也可以单独使用。三种方案的对比见第 9.10 节：平路上 PSO 批处理的横向预测更准，
有横坡时它的结果被门限挡下，横坡从阶段开始就存在、每批都被挡下时整个阶段由本辨识器给出估计。

```text
LateralSample（控制周期）─┬─> 稳态梯度回归：遗忘 600 s、门控（K_us；带挂时另有 K_ar）───┐
LidarPacket（带挂时）    ─┘                                                             │
挂接状态、总质量估计 ─> 构型与轴荷：带挂 (K27)/(S6)，不带挂 (S37b)/(S37a)；m2 由 (S40b) ▼
          起点（先验或记忆，(S40a)）⊕ 回归 (S39) ─> 候选 k ─> [窗口预测误差求解] ─> 限幅 ─> 发布 C
                                                                                    │
                               调用方：按构型重建 (K27) 或 (S37b) 及其下游模型（如 MPC） <─┘
```

| 构型 | 待估刚度 | 坐标 | 稳态回归 | 窗口求解 | 雷达 |
|---|---|---|---|---|---|
| 带挂（三轴） | \(C_{1f},C_{1r},C_{2r}\) | \(K_{\rm us},K_{\rm ar},\ell\) | (B6)，等效轴距 (S14) 取当前发布的刚度 | 附录 B.3 的 9 维滤波 | 用 |
| 不带挂（两轴） | \(C_{1f},C_{1r}\) | \(K_{\rm us},\ell\) | (B6) 第一式，等效轴距 (S37c) 取当前发布的刚度 | 第 9.4 节的 6 维滤波 | 不用 |

量产信号之外只要两项输入。挂接状态由整车给出（例如挂车电气连接或第五轮锁止信号），不从数据推断。总质量估计
（例如纵向动力学估计）给出带挂时的半挂车质量 (S40b)；半挂车几何 \(a_2,b_2,\lambda_{2r}\) 用名义值，\(I_2\) 随 \(m_2\) 等比缩放。
MPC 必须使用辨识器给出的同一组参数（`parameters()`），第 9.7 节说明原因。

带挂且载荷不变时，若此前的在线适配器 `OnlineCorneringStiffnessAdapter` 以先验 A 的坐标与协方差（`buildStiffnessPrior`）构造、`windowEnabled = true`、
`gradient`/`prediction`/`lidarDelay` 与辨识器相同，两者每次轮询的发布逐位相同（测试 `testOnlineIdentifierMatchesAdapterWhenCoupled`）；
适配器的默认值不同（`windowEnabled = false`、`prediction` 为试验场默认值、`loadChangeThreshold` 为 0.02）。适配器保留，用于从离线标定出发、由调用方录入载荷的场合。

### 9.2 不带挂的牵引车

不带挂时没有铰接力，docs/1 §6 (K27) 退化为牵引车的两自由度单车模型。静轴荷只来自牵引车本身：

\[
W_{1f}=\frac{m_1gb_1}{L_1},\qquad W_{1r}=\frac{m_1ga_1}{L_1}.
\tag{S37a}
\]

状态 \(\boldsymbol z=[v_{y1},r_1]^T\)，侧偏角取 (S1) 前两式，后轴组的偏航阻尼取 (S13b)：
\(m_1(\dot v_{y1}+Ur_1)=F_{1f}+F_{1r}\)，\(I_1\dot r_1=a_1F_{1f}-b_1F_{1r}-C_{1r}\lambda_{1r}^2r_1/U\)，即

\[
\dot{\boldsymbol z}=
\begin{bmatrix}
-\dfrac{C_{1f}+C_{1r}}{m_1U} & \dfrac{b_1C_{1r}-a_1C_{1f}}{m_1U}-U\\[3mm]
\dfrac{b_1C_{1r}-a_1C_{1f}}{I_1U} & -\dfrac{a_1^2C_{1f}+b_1^2C_{1r}+C_{1r}\lambda_{1r}^2}{I_1U}
\end{bmatrix}\boldsymbol z+
\begin{bmatrix}C_{1f}/m_1\\[1mm] a_1C_{1f}/I_1\end{bmatrix}\delta ,
\tag{S37b}
\]

也就是 (K27) 取 \(m_2=0\)、去掉铰接约束后牵引车的两行（代码 `buildTractorModel`）。稳态（\(\dot{\boldsymbol z}=0\)，\(a_{y1}=Ur_1\)）时，
两式解出 \(F_{1f}=(W_{1f}/g)a_{y1}+c\,r_1/U\)、\(F_{1r}=(W_{1r}/g)a_{y1}-c\,r_1/U\)，\(c=C_{1r}\lambda_{1r}^2/L_1\)；由 (S1) 前两式相减，
\(\delta=F_{1f}/C_{1f}-F_{1r}/C_{1r}+L_1r_1/U\)，代入得

\[
\delta-L^{0}_{1,\rm eq}\frac{r_1}{U}=K_{\rm us}a_{y1},\qquad
K_{\rm us}=D_{1f}-D_{1r},\qquad
L^{0}_{1,\rm eq}=L_1+\frac{\lambda_{1r}^2}{L_1}\Big(1+\frac{C_{1r}}{C_{1f}}\Big),
\tag{S37c}
\]

形式与 (S10) 相同，只是 \(D_i=W_i/(gC_i)\) 用 (S37a) 的轴荷，\(L^{0}_{1,\rm eq}\) 是 (S14) 去掉半挂车轴组项（代码 `tractorOnlyEquivalentWheelbase`）。
坐标只剩 \((K_{\rm us},\ell)\)，\(\ell=D_{1r}\)；先验 `buildTractorOnlyPrior` 即 (B1)–(B5) 用 (S37a) 的轴荷。

挂接状态和载荷对刚度的影响很大（研究用车真值，牵引销在驱动轴正上方）：

| 状态 | \(W_{1f}/W_{1r}/W_{2r}\) [kN] | \(C_{1f}/C_{1r}/C_{2r}\) [kN/rad] | \(K_{\rm us}\) [°/(m/s²)] | \(K_{\rm ar}\) [°/(m/s²)] |
|---|---|---|---|---|
| 不带挂 | 49.0 / 29.4 / — | 224.9 / 194.7 / — | 0.391 | — |
| 空挂 7 t | 49.0 / 58.9 / 39.2 | 224.9 / 365.4 / 300.5 | 0.333 | 0.178 |
| 名义 18 t | 49.0 / 105.1 / 100.9 | 224.9 / 585.5 / 724.1 | 0.225 | 0.234 |
| 满载 30 t | 49.0 / 155.6 / 168.2 | 224.9 / 758.4 / 1118.3 | 0.076 | 0.320 |

摘挂后驱动轴载荷降到 28%，\(C_{1r}\) 降 67%；直接沿用 18 t 带挂的刚度，不带挂时 \(K_{\rm us}\) 会被算成 0.98（真值 0.39），稳态侧向加速度增益
在 15、20 m/s 下偏低 30%、38%。本车 \(C_{1f}\) 不变只因牵引销恰在驱动轴上方；第五轮在驱动轴前 0.4 m 时，满载的 \(C_{1f}\) 比不带挂高 15%。
所以两种构型分别辨识，切换时按载荷敏感性迁移（第 9.6 节）。

### 9.3 回归与融合

在线回归即 (B6)–(B9) 加遗忘：

\[
\big(\hat\delta_0,\hat K_{\rm us}^{\rm B}\big)=\arg\min_{o,K}\sum_{k\le n}e^{-(t_n-t_k)/T_f}\big(z_{1,k}-o-Ka_k\big)^2,\qquad T_f=600\ \mathrm s,
\tag{S38}
\]

\(t_k\) 为第 \(k\) 条转角记录的时刻，\(t_n\) 为该回归最新一条记录的时刻，\(z_{1,k}\)、\(a_k\) 为该记录的左边量与回归量（(B6)），\(T_f\) 为遗忘时间常数；
递推实现即 (B9)(B7)：衰减在加入新记录时施加，评估时不再衰减，所以没有新记录（例如长时间直行）时各记录的权与有效条件保持不变（附录 B.2.4）。
带挂时 \(K_{\rm ar}^{\rm B}\) 同理（\(t_n\) 为最新铰接角记录的名义扫描时刻）；等效轴距取当前发布的刚度，不带挂时用 (S37c)。

融合时以 \(K\) 代表 \(K_{\rm us}\) 或 \(K_{\rm ar}\)：把起点值 \(K_c\)（标准差 \(\sigma_c\)；起点是先验、记忆或离线标定，第 9.6 节）当先验 \(\mathcal N(K_c,\sigma_c^2)\)，
在线回归值 \(K_B\)（标准差 \(\sigma_B\)，取自 (B8)）当量测 \(\mathcal N(K_B;K,\sigma_B^2)\)。两个高斯密度相乘，指数为
\(-\tfrac12\big[(K-K_c)^2/\sigma_c^2+(K-K_B)^2/\sigma_B^2\big]=-\tfrac12\big[K^2(1/\sigma_c^2+1/\sigma_B^2)-2K(K_c/\sigma_c^2+K_B/\sigma_B^2)\big]+\text{常数}\)。
对 \(K\) 配方：二次项系数给出后验方差 \(1/\sigma^2=1/\sigma_c^2+1/\sigma_B^2\)，一次项给出后验均值 \(\hat K/\sigma^2=K_c/\sigma_c^2+K_B/\sigma_B^2\)，
即 \(\hat K=(K_c\sigma_B^2+K_B\sigma_c^2)/(\sigma_c^2+\sigma_B^2)\)，整理为

\[
\boxed{\hat K=K_c+\frac{\sigma_c^2}{\sigma_c^2+\sigma_B^2}(K_B-K_c),\qquad \sigma^2=\frac{\sigma_c^2\sigma_B^2}{\sigma_c^2+\sigma_B^2}.}
\tag{S39}
\]

两个下限：\(\sigma_c\ge0.05\)°/(m/s²)（`understeerGradientStdFloor`、`articulationGradientStdFloor`，在每次起步时施加于起点方差；否则换载或磨损后回归推不动梯度）；
\(\sigma_B\ge0.01\)°/(m/s²)（`regressionStdFloor`，抵消记录相关导致的过度自信）。回归无效（附录 B.2.3 的有效条件不满足）时该梯度直接取起点值。
每次评估都从起点值重新融合，避免同一批数据重复计入。\(\ell\) 不参与融合：取上次发布的值及当前方差，
只由被接受的窗口（经限幅发布后）、换载与构型切换改变（第 9.5 节）。

### 9.4 窗口求解与公共道路扰动

**调度。** 每次评估（第 9.5 节）时，若距上一次窗口求解已有 `windowPeriod`（20 s），取最近 `windowLength`（40 s）内的样本：至少 40 个、首尾跨度 ≥ 0.8×40 = 32 s、
原始加速度计读数 \(a_{{\rm m},y1}\) 的标准差（除以样本数）≥ 0.3 m/s²（`windowMinimumAccelerationStd`）时才求解并计为一次求解，否则下次评估再查。
雷达帧取缓存中的全部帧（到达时刻不早于最新样本前 41 s），按附录 B.3.8 的规则取舍。

**求解与接受。** 在该窗口上解 (B33)：先验均值取当前候选值（第 9.5 节），信息阵取候选方差对角元的倒数（坐标间的相关被忽略），scoring 的尺度取其平方根，
坐标不设界，时延固定为 `lidarDelay`；每个窗口单独构成一个问题，偏置初值取 `prediction.initialOffsets`、\(c_a\) 取 `prediction.accelerometerScale`，窗口之间不继承。
Fisher scoring 收敛（附录 B.4.1）、解可行（各 \(D_i>0\)）且 (B36b) 给出的后验标准差 \(\sigma_\ell\) 小于先验的 0.7 倍（`windowInformationGain`）才接受；
求解抛异常（例如窗口内有 \(U\le0\) 或时间不严格递增的样本）时视为不接受。\(\operatorname{Var}\ell\) 不随时间增长（没有随机游走项）：只在窗口被接受时换成其后验，
换载时按 (S40) 加 \(v_{1r}\)，构型切换时由 (S40a) 重新给出。

带挂时用附录 B.3 的 9 维增广滤波，估 \((K_{\rm us},K_{\rm ar},\ell)\)。不带挂时用 `TractorPredictionErrorProblem`：(S37b) 增广横坡场 \(g_{\rm b}\)（同 (B16)）
与转角、陀螺、加速度计三个偏置，状态 \([v_{y1},r_1,g_{\rm b},\delta_0,b_r,b_a]\)；一阶保持离散化、量测行与准则同 (B20)–(B27)，去掉半挂车状态与雷达行，
只估 \((K_{\rm us},\ell)\)（测试 `testTractorPredictionErrorRecoversExactModel`）。公共道路横坡沿路线变化，横坡场密度
\(q_{\rm b}\) 要从试验场的 \(10^{-4}\) 调大到 \(2\times10^{-3}\)（经验整定，`defaultOnlinePrediction` 的默认值）。

### 9.5 发布与限幅

`poll(t)` 每 `publishPeriod`（5 s）评估一次；构造、构型切换与应用一次质量变化（统称重启）之后的下一次 `poll` 立即评估，并且在重启后首次发布之前每次 `poll` 都评估。每次评估：

1. **候选。** \(K_{\rm us}\)（带挂时还有 \(K_{\rm ar}\)）由起点值与当前回归按 (S39) 重新融合（\(K_c,\sigma_c\) 为起点值及其标准差，第 9.6 节；\(K_B,\sigma_B\) 为 (S38) 的斜率及其 (B8) 标准差）；
   \(\ell\) 取上次发布的坐标（换载后为其按 (S40) 迁移的值；尚未发布时为起点值），方差取当前 \(\operatorname{Var}\ell\)。
2. **窗口。** 第 9.4 节的窗口求解被接受时，候选整体换成窗口解（全部坐标），方差换成其后验对角元，\(\operatorname{Var}\ell\) 从此取窗口后验。
3. **可行性。** 候选不可行（某个 \(D_i\le0\)）时本次不发布；否则它成为最新融合值，`memory()` 存的就是它（含被接受的窗口解）。
4. **限幅。** 由候选坐标与当前轴荷算目标刚度，每根轴（带挂三根、不带挂两根）先限制在上次发布值的 ±5%（`maximumRelativeStep`；重启后首次发布之前以"起点值按当前轴荷换算"代替上次发布值），
   再限制在该起点值的 ±50% 以内（`maximumRelativeDeviation`）。
5. **发布。** 各轴相对上次发布值的最大相对变化 ≥ 1%（`minimumRelativeChange`）或重启后首次发布时（`restarted` 为 true）发布；发布的刚度确定下一次评估所用的 \(\ell\)
   与回归的等效轴距。不带挂时发布的 \(C_{2r}\) 为 0。

### 9.6 挂接、摘挂与换载

由 (S18)，\(D_i\) 只通过侧偏系数的载荷敏感性随载荷变化。记 \(W^{\rm old},W^{\rm new}\) 为变化前后的轴荷（(S6) 或 (S37a)），\(D_i^{\rm old},D_i^{\rm new}\) 为变化前后的
\(D_i\)，\(D_{i,\rm A}(W)\) 为方案 A 的先验轮胎模型（(B1)–(B3)）在轴荷 \(W\) 下给出的 \(D_i\)。假设标定值与先验之比 \(D_i/D_{i,\rm A}\) 与载荷无关，
即 \(D_i^{\rm new}/D_{i,\rm A}(W^{\rm new})=D_i^{\rm old}/D_{i,\rm A}(W^{\rm old})\)，解出 \(D_i^{\rm new}\)；再给每个 \(D_i\) 加上相对标准差 \(s_L\) 的迁移不确定度：

\[
\boxed{D_i^{\rm new}=D_i^{\rm old}\,\frac{D_{i,\rm A}(W^{\rm new})}{D_{i,\rm A}(W^{\rm old})},\qquad
\operatorname{Var}D_i\mathrel{+}=(s_LD_i^{\rm new})^2,\quad s_L=0.05,}
\tag{S40}
\]

记 \(v_i=(s_LD_i^{\rm new})^2\)，方差增量经 \(\Pi\) 映射到坐标（只取对角）：\(\operatorname{Var}K_{\rm us}\mathrel{+}=v_{1f}+v_{1r}\)，
\(\operatorname{Var}K_{\rm ar}\mathrel{+}=v_{1r}+v_{2r}\)，\(\operatorname{Var}\ell\mathrel{+}=v_{1r}\)。

**换载。** 带挂时半挂车质量来自总质量估计 \(\hat m\)：

\[
m_2=\min\big(\max(\hat m-m_1,\ 2\ \mathrm t),\ 50\ \mathrm t\big),\qquad I_2=I_{2,\rm nom}\,\frac{m_2}{m_{2,\rm nom}},
\tag{S40b}
\]

\(m_1\) 为牵引车标称质量，\(m_{2,\rm nom},I_{2,\rm nom}\) 为构造时给定的名义半挂车。某根轴的静载荷相对当前已应用的轴荷变化达到 5%（`loadChangeThreshold`）才应用
（估计值的小幅波动不触发）。应用时按 (S40) 迁移三组坐标：起点值、上次发布的坐标与最新融合值；方差增量 \(v_i\)（按迁移后的起点值计算）加到起点值的方差、
当前 \(\operatorname{Var}\ell\) 与融合值的方差上；清空回归，窗口缓存保留，并按第 9.5 节重启。此后 \(K_{\rm us},K_{\rm ar}\) 回到迁移后的起点值，待回归重新积累后再融合；
\(\ell\) 沿用迁移后的发布值。挂接前的质量估计描述的是牵引车本身，所以挂接后、第一个新估计到来之前用名义 \(m_2\)；不带挂时总质量估计被忽略。

**挂接与摘挂。** 切换构型时，先把当前构型的最新融合值（\(D_i\) 及方差、对应轴荷）记下；新构型的牵引车两轴从该构型上次的记忆出发，
没有记忆时从刚离开的构型出发，按 (S40) 的比例迁移到新轴荷，并加上更大的不确定度：

\[
D_i^{\rm start}=D_i^{\rm src}\,\frac{D_{i,\rm A}(W^{\rm new})}{D_{i,\rm A}(W^{\rm src})},\qquad
\operatorname{Var}D_i^{\rm start}=\operatorname{Var}D_i^{\rm src}\Big(\frac{D_{i,\rm A}(W^{\rm new})}{D_{i,\rm A}(W^{\rm src})}\Big)^2+(s_cD_i^{\rm start})^2,\quad i\in\{1f,1r\},\ s_c=0.10,
\tag{S40a}
\]

\(D_i^{\rm src}\)、\(W^{\rm src}\) 为出发点的值与轴荷。挂接时 \(D_{2r}\) 取先验 \(D_{2r,\rm A}(W_{2r})\)、相对标准差 0.25（挂上的可能是另一辆半挂车；
确知是同一辆时可设 `rememberSemitrailer`，与牵引车两轴同样处理）。起点坐标 \(K_{\rm us}=D_{1f}-D_{1r}\)、\(K_{\rm ar}=D_{1r}-D_{2r}\)、\(\ell=D_{1r}\)，
方差按对角相加；回归与窗口缓存清空。驱动轴载荷在两种构型间相差 2–5 倍，用通用先验的载荷敏感性跨越这一差距，迁移误差明显
（第 9.9 节）；有了该构型的记忆，迁移只跨越同一构型内的载荷差。

**跨上电的记忆。** `memory()` 给出两种构型各自的条目 `StiffnessMemoryEntry`：`valid`、`loads`（\(W_{1f},W_{1r},W_{2r}\) [N]）、`slip`（\(D_{1f},D_{1r},D_{2r}\) [rad·s²/m]）
与 `variance`（各 \(D_i\) 的方差）。当前构型的条目为最新融合值（第 9.5 节第 3 步），方差由坐标方差按对角映射：\(\operatorname{Var}D_{1f}=\operatorname{Var}K_{\rm us}+\operatorname{Var}\ell\)、
\(\operatorname{Var}D_{1r}=\operatorname{Var}\ell\)、\(\operatorname{Var}D_{2r}=\operatorname{Var}K_{\rm ar}+\operatorname{Var}\ell\)（不带挂时 \(D_{2r}\) 与其方差为 0）；另一构型的条目为最近一次离开它时记下的值
（本次上电未进入过时为构造时传入的条目）。下电前保存，上电时传给构造函数：当前构型有有效条目时，起点按 (S40a) 从条目迁移到构造时的名义轴荷
（轴荷相同也加 \((s_cD_i)^2\)），再施加第 9.3 节的下限；\(D_{2r}\) 只在 `rememberSemitrailer` 时使用。没有记忆的构型从先验出发。构造函数不校验条目（第 9.8 节）。
离线标定（第 6 章）可以换算成带挂条目：\(D_{1f}=K_{\rm us}+\ell\)、\(D_{1r}=\ell\)、\(D_{2r}=\ell-K_{\rm ar}\)，轴荷取标定时的轴荷，方差的取法见第 12.2 节第 7 步。

### 9.7 载荷与几何参数的误差

辨识器和 MPC 用的是同一组质量与几何参数；参数有误时，辨识出的刚度会部分吸收误差。用第 6 章的方案在满载 30 t 的试验数据上、以错误的半挂车参数辨识，
再用同一组错误参数做 2 s 预测（真值刚度、正确参数：0.025 m / 0.047°）：

| 填错的参数 | \(C_{1f}/C_{1r}/C_{2r}\) 误差 [%] | 重新辨识后的预测 [m / °] | 保留真值刚度的预测 [m / °] |
|---|---|---|---|
| \(m_2\) −10%（\(I_2\) 同比） | −0.6 / −10.2 / −15.4 | 0.023 / 0.041 | 0.066 / 0.143 |
| \(m_2\) +10%（\(I_2\) 同比） | −0.1 / +6.4 / +2.4 | 0.024 / 0.047 | 0.052 / 0.139 |
| 质心前移 0.5 m | −0.9 / +10.2 / −5.6 | 0.022 / 0.086 | 0.090 / 0.421 |
| 质心后移 0.5 m | −0.5 / −14.9 / −10.6 | 0.023 / 0.121 | 0.100 / 0.354 |
| \(I_2\) −20% | +2.3 / +1.0 / +4.5 | 0.032 / 0.099 | 0.034 / 0.101 |
| \(I_2\) +20% | −2.6 / −4.3 / −14.4 | 0.020 / 0.077 | 0.023 / 0.050 |
| 载荷未更新（按 18 t） | −2.0 / −35.0 / −42.0 | 0.022 / 0.041 | 0.217 / 0.432 |

三点结论：

1. **质量误差被刚度吸收。** 只要惯量随质量同比、质心对，重新辨识后预测仍在真值水平，刚度值本身则按比例偏离；横向数据分不开质量与刚度，
   载荷只能由外部给出。反过来，参数变了而刚度不重新辨识（右列），预测误差是真值的 2–9 倍。所以在线辨识器自己用总质量估计 (S40b)，并把同一组参数交给 MPC。
2. **质心与惯量误差吸收不掉。** 质心错 0.5 m 或惯量错 20%，重新辨识后铰接角预测仍是真值的 1.6–2.6 倍。总质量估计不含质心位置，
   这一项只能用名义值；有轴荷信号或挂车资料时应据此给出名义半挂车。
3. **在线时同样成立。** 第 9.9 节的在线回放中，所填半挂车质量偏 ±10%（\(I_2\) 同比）时终值刚度偏 −10.6% 到 +10.0%，2 s 预测仍接近真值水平。

### 9.8 集成

```cpp
#include "truck_model/online_stiffness_identifier.hpp"

#include <cmath>

constexpr double kDeg = 0.017453292519943295;
truck_model::OnlineIdentifierConfig config;               // 默认：公共道路扰动密度、窗口求解开
config.gradient.yawRateBias = standstillGyroBias;         // 静止标定（第 9.8.1 节），构造后不能再改
config.prediction.initialOffsets[1] = standstillGyroBias;
config.prediction.yawRateBiasStd = 0.02 * kDeg;           // 静止标定的精度
config.prediction.yawRateNoiseStd = 0.1 * kDeg;           // 量测噪声：按实际传感器填写
config.prediction.accelerationNoiseStd = 0.05;
config.prediction.lidarNoiseStd = 0.5 * kDeg;
config.lidarDelay = 0.25;                                 // 雷达规格的平均时延；覆盖 gradient.lidarDelay，
                                                          // 须在 [prediction.delayLower, prediction.delayUpper] 内
config.gradient.lidarDelayJitter = 0.5 * (0.4 - 0.1);     // 时延分布的半宽
config.prediction.lidarDelayJitterStd = (0.4 - 0.1) / std::sqrt(12.0);  // (B23)
// 有离线标定时填标定值（c_a、b_a 与时延）：
//   config.gradient.accelerometerScale = c_a;   config.gradient.accelerometerBias = b_a;
//   config.prediction.accelerometerScale = c_a; config.prediction.initialOffsets[2] = b_a;
//   config.lidarDelay = 标定所用的时延;

truck_model::OnlineStiffnessIdentifier identifier(
    vehicle,                                    // 牵引车参数 + 名义半挂车（质量、惯量、几何、轴组）
    trailerConnected ? truck_model::VehicleConfiguration::semitrailer
                     : truck_model::VehicleConfiguration::tractorOnly,
    config, storedMemory);                      // 上次下电保存的 memory()；没有时省略

// 每个控制周期：先送构型（构型改变时清空回归与窗口缓存），再送质量估计、采样与雷达帧
identifier.setConfiguration(trailerConnected ? truck_model::VehicleConfiguration::semitrailer
                                             : truck_model::VehicleConfiguration::tractorOnly);
if (massEstimateValid) {
    identifier.setTotalMass(massEstimate);      // 只送本次挂接之后的估计
}
identifier.addSample(sample);
for (const auto& packet : newLidarPackets) {
    identifier.addLidar(packet);                // 不带挂时被忽略
}
if (const auto update = identifier.poll(now)) {
    const auto p = identifier.parameters();     // 不带挂时 m2 = c2r = 0：用 (S37b)
}

// 下电前
storedMemory = identifier.memory();
```

**表 9-1 `OnlineIdentifierConfig` 的字段**（角度类默认值在代码中为弧度，°/(m/s²) 的量在代码中为 rad·s²/m）

| 字段 | 默认 | 含义 |
|---|---|---|
| `publishPeriod` | 5 s | 评估周期（第 9.5 节） |
| `minimumRelativeChange` | 0.01 | 发布门限：各轴相对上次发布值的最大相对变化 |
| `maximumRelativeStep` | 0.05 | 每次发布、每根轴的相对步长限幅 |
| `maximumRelativeDeviation` | 0.5（须 < 1） | 相对"起点值按当前轴荷换算"的偏离限幅 |
| `understeerGradientStdFloor`、`articulationGradientStdFloor` | 0.05°/(m/s²) | 起点 \(\sigma_c\) 的下限（第 9.3 节） |
| `regressionStdFloor` | 0.01°/(m/s²) | 回归 \(\sigma_B\) 的下限 |
| `windowEnabled` | true | 窗口求解开关（第 9.4 节） |
| `windowLength`、`windowPeriod` | 40 s、20 s | 窗口长度；两次求解的最小间隔 |
| `windowMinimumAccelerationStd` | 0.3 m/s² | 激励门限（窗口内原始加速度计读数的标准差） |
| `windowInformationGain` | 0.7（取值 (0, 1]） | 接受条件：后验 \(\sigma_\ell\) 小于先验的该倍数 |
| `lidarDelay` | 0.25 s | 名义雷达时延：覆盖 `gradient.lidarDelay`，窗口求解固定用它；须在 [`prediction.delayLower`, `prediction.delayUpper`] 内 |
| `scoring` | `ScoringOptions{}` | 窗口求解的 Fisher scoring（附录 B.4.1）：最多 25 次迭代、初始阻尼 \(10^{-3}\)、收敛门限 \(10^{-8}\)（相对下降）与 \(10^{-4}\)（步长）、差分步长 \(10^{-3}\)；`scale` 为空时取窗口先验的标准差，`lower`、`upper` 为空时不设界 |
| `prior` | `StiffnessPriorConfig{}` | 先验与载荷敏感性 (B1)–(B5)、(S40)、(S40a)，字段见附录 B.6 |
| `loadChangeThreshold` | 0.05 | 应用质量估计所需的轴荷相对变化 |
| `loadChangeRelativeStd` | 0.05 | (S40) 的 \(s_L\) |
| `configurationChangeRelativeStd` | 0.10 | (S40a) 的 \(s_c\) |
| `rememberSemitrailer` | false | 挂接时半挂车从上次带挂的条目出发（只在确知是同一辆时设 true） |
| `minimumSemitrailerMass`、`maximumSemitrailerMass` | 2000 kg、50000 kg | (S40b) 的截断 |
| `gradient` | `defaultOnlineGradient()` | 稳态回归（附录 B.2），见下 |
| `prediction` | `defaultOnlinePrediction()` | 窗口滤波（附录 B.3），见下 |

`gradient`（`GradientRegressionConfig`；`defaultOnlineGradient()` 只把 `forgettingTime` 由离线默认的 ∞ 改为 600 s，`OnlineAdapterConfig` 也用它）：`steadinessWindow` 1.5 s、
`maximumYawRateSpread` 0.6°/s、`maximumAccelerationSpread` 0.3 m/s²、`maximumSpeedSpread` 0.5 m/s、`minimumSpeed` 8 m/s、`maximumLateralAcceleration` 2.2 m/s²、`articulationSettling` 1.0 s、
`lidarDelay` 0.25 s（被覆盖）、`lidarDelayJitter` 0.15 s（时延分布的半宽）、`decimation` 0.25 s、`forgettingTime` 600 s、`accelerometerScale` 1、`accelerometerBias` 0 m/s²、`yawRateBias` 0 rad/s、
`minimumWeight` 20、`minimumSideWeight` 5、`sideThreshold` 0.3 m/s²（含义见附录 B.2.1、B.2.3）。

`prediction`（`PredictionErrorConfig`；`defaultOnlinePrediction()` 只把 `disturbanceDensity` 由 \(10^{-4}\) 改为 \(2\times10^{-3}\)）：量测噪声 `yawRateNoiseStd` 0.1°/s、`accelerationNoiseStd` 0.05 m/s²、
`lidarNoiseStd` 0.5°、`lidarDelayJitterStd` 0.0866 s；`useAccelerometer` true、`accelerometerScale` 1、`imuLeverArm` 0 m；过程噪声 `disturbanceDensity` \(2\times10^{-3}\) (m/s²)²/s、
`lateralVelocityDensity` \(10^{-4}\) m²/s³、`yawRateDensity` 与 `semitrailerYawRateDensity` \(10^{-6}\) rad²/s³；初始标准差 `initialLateralVelocityStd` 0.3 m/s、`initialYawRateStd` 0.02 rad/s、
`initialArticulationStd` 0.05 rad、`initialDisturbanceStd` 0.3 m/s²；每个窗口的偏置先验 `initialOffsets` 0（\(\delta_0,b_r,b_a,\phi_0\)）与 `steeringOffsetStd` 0.5°、`yawRateBiasStd` 0.5°/s、
`accelerationBiasStd` 0.2 m/s²、`lidarOffsetStd` 3°；`shareOffsetsAcrossSegments` true（窗口只有一段，不起作用）；`minimumSpeed` 3 m/s；`delayLower`、`delayUpper` 0、0.6 s。

#### 9.8.1 运行前提与故障处理

参考实现假定输入已在整车侧检查过。移植或上车时：

1. **静止陀螺零偏。** `gradient.yawRateBias` 与 `prediction.initialOffsets[1]` 在构造时固定，之后不能修改。每次上电在第一次持续 ≥ 30 s 的停车中取横摆角速度均值
   （附录 B.2.6）后再构造辨识器；做不到时用上次保存的值。
2. **挂接信号去抖。** 每次构型切换都清空回归与窗口缓存并重新起步（第 9.6 节），挂接信号应先去抖（例如新状态持续数秒才调用 `setConfiguration`）；
   `setConfiguration` 在同一周期的 `addSample`、`addLidar` 之前调用，否则本周期的采样随之被清掉。
3. **输入清洗。** 参考实现不检查样本是否有限。非有限值一旦成为回归记录，累加量就一直是 NaN（遗忘消除不了），直到下一次清空回归：视通道不同，
   回归或给出 NaN 梯度（候选不可行，不再发布），或一直无效（梯度停在起点值）。送入前丢弃含非有限值、时间倒退或时间重复的样本，以及非有限的雷达帧：
   后者虽被回归忽略，但进入窗口缓存后会使窗口求解失败（到达时刻为 NaN 的帧永远不会移出缓存，直到下一次构型切换）。
4. **异常。** 时间倒退的样本使 `addSample` 抛 `std::invalid_argument`；构造时配置非法（`validationError()` 非空）、惯量非正或轴荷不可算都抛异常；
   `setTotalMass` 收到非有限或非正的值抛异常。窗口内有 \(U\le0\) 或时间重复的样本时，窗口求解在内部抛异常，被捕获后记为不接受（仍计一次求解）。
5. **记忆条目。** 构造函数不校验传入的条目：使用前按附录 F 的条件检查（F.2）：各项有限、`variance` 非负，带挂条目的三个轴荷与 \(D_i\) 都为正（与 `rememberSemitrailer` 无关），
   不带挂条目的前两项为正、第三项非负（`memory()` 给出 0），先验 \(D_{i,\rm A}\) 在这些轴荷下可算；不合格的条目置 `valid = false`。
6. **质量估计。** 只送已收敛的估计：每次被应用的变化都清空回归（第 9.6 节）。
7. **计算与线程。** 窗口求解（Fisher scoring，最多 25 次迭代，每次迭代要把 40 s 窗口的滤波器跑若干遍）在 `poll()` 内同步执行，类本身不是线程安全的；
   车上应在控制任务之外运行辨识器，只把发布结果交给控制任务。

### 9.9 结果

**带挂，满载 30 t。** 量产传感器 20 Hz，1200 s 高速公路（车速 15–22 m/s，55% 路段为 0.4–1.8 m/s² 的弯道、超高 4%，其余直道横坡 ±2%、
部分有换道，叠加车道保持修正）。2 s 预测在 30 t 留出数据上计算，真值刚度为 0.025 m / 0.047°。
下表各行是在线适配器 `OnlineCorneringStiffnessAdapter` 的回放（`truck_stiffness_study`），设置同第 9.8 节的示例（静止陀螺零偏、公共道路扰动密度、窗口求解开；"关闭窗口求解"一行除外）；
加速度计比例、零偏与雷达时延取离线标定值（第 1、3 行取精简方案的，第 2 行取流水线的），其余各行取 1、0、0.25 s。前两行以 18 t 离线标定的坐标与协方差构造适配器，
再由调用方把载荷切换到 30 t（`setVehicle`，按 (S40) 迁移）；其余各行以所填车辆的先验 A 的坐标与协方差构造、载荷不变，此时与窗口设置相同的在线辨识器逐位相同（第 9.1 节）。
"所填半挂车质量偏 ±10%"两行把告诉适配器的 \(m_2\) 设为 27 t、33 t（\(I_2\) 同比，先验也按该质量计算），数据仍来自 30 t 的车，不经过 (S40b)。

| 起点与条件 | 发布次数 | 窗口求解 / 接受 | 终值 \(C_{1f}\) | 终值 \(C_{1r}\) | 终值 \(C_{2r}\) | 2 s 预测 [m / °] |
|---|---|---|---|---|---|---|
| 18 t 精简方案标定（第 6 章）+ (S40) | 20 | 51 / 2 | −0.11% | −0.65% | −2.23% | 0.024 / 0.046 |
| 18 t 高精度流水线标定（附录 B）+ (S40) | 20 | 51 / 2 | −0.09% | −0.64% | −2.35% | 0.024 / 0.046 |
| 先验 A，加速度计取离线标定值 | 29 | 51 / 2 | +2.44% | +2.02% | +1.83% | 0.026 / 0.044 |
| 先验 A，无任何离线标定 | 26 | 51 / 2 | +3.02% | +2.20% | −2.64% | 0.027 / 0.052 |
| 同上，关闭窗口求解 | 23 | 0 / 0 | +12.85% | +12.75% | +10.56% | 0.058 / 0.063 |
| 同上，所填半挂车质量偏 −10% | 27 | 51 / 2 | +4.58% | −4.64% | −10.55% | 0.031 / 0.052 |
| 同上，所填半挂车质量偏 +10% | 28 | 51 / 2 | +2.55% | +10.04% | +6.45% | 0.026 / 0.053 |

![在线层发布值的误差随时间](images/stiffness_online_adaptation.svg)

从精简方案出发，迁移后的初值误差为 −1.5% / +3.2% / −4.6%，\(K_{\rm us}=0.131\)、\(K_{\rm ar}=0.241\)（30 t 真值 0.076、0.320）。40 s、60 s 两次窗口求解被接受，
\(\ell\) 随之更新，\(C_{1r}\) 误差变为 −0.65% 并保持到结束；高速公路激励弱，51 次窗口求解只接受了这 2 次。窗口求解给出的梯度只用于当次发布，
之后每次评估都从起点值重新融合（第 9.3 节），所以在回归积累到足够的准稳态记录之前，\(K_{\rm us},K_{\rm ar}\) 回到迁移后的标定值（120 s 时
\(C_{1f}\) 误差 −4.7%）；\(K_{\rm us}\) 约 145 s 起、\(K_{\rm ar}\) 约 230 s 起由回归给出（此后 \(K_{\rm us}\approx0.064\)–\(0.074\)、\(K_{\rm ar}\approx0.29\)–\(0.35\)），
\(C_{2r}\) 误差随之在 −4.4% 到 +2.3% 之间变化（300 s 时 −1.6%、600 s 时 −0.4%），终值 −2.2%（终值 \(K_{\rm us}=0.069\)、\(K_{\rm ar}=0.308\)）。两种离线标定作起点的终值几乎相同：在线层上 \(\ell\) 来自离线标定、(S40) 和少数
被接受的窗口，梯度来自回归。

没有任何离线标定时（加速度计比例按 1、零偏按 0，时延取标称 0.25 s），从先验出发的终值误差约 3%，预测接近真值水平：梯度由回归给出，
\(\ell\) 由两次被接受的窗口从先验的 1.06 移到 1.17（真值 1.20）。关闭窗口求解后 \(\ell\) 停在先验，三个刚度都偏高约 11%–13%，横向预测误差是真值的 2.3 倍，
所以窗口求解不可省。所填半挂车质量偏 ±10% 时刚度按比例偏离，预测基本不受影响（第 9.7 节）。

**挂接切换。** 同一台牵引车依次不带挂 600 s、挂 18 t 1200 s、不带挂 600 s、挂 30 t 1200 s，每段之间停车 60 s；全程从先验出发，
无离线标定。总质量估计在挂接 30 s 后才有，初值偏高 15%，以 60 s 时间常数收敛到偏高 3%，叠加 1% 波动。

| 阶段 | 应用的 \(m_2\) [kg] | 60 s：误差 [%] | 60 s：2 s 预测 [m / °] | 终值误差 [%] | 终值 2 s 预测 [m / °] | 真值刚度的预测 [m / °] | 窗口接受 / 求解 |
|---|---|---|---|---|---|---|---|
| 不带挂 | — | +9.1 / −0.6 / — | 0.101 / — | +2.7 / −0.2 / — | 0.039 / — | 0.026 / — | 3 / 25 |
| 挂 18 t | 18672 | +0.2 / +14.2 / +0.4 | 0.035 / 0.146 | +1.2 / +2.9 / −0.4 | 0.026 / 0.044 | 0.025 / 0.046 | 6 / 48 |
| 不带挂 | — | +2.1 / −0.5 / — | 0.035 / — | +2.7 / +1.1 / — | 0.035 / — | 0.026 / — | 3 / 29 |
| 挂 30 t | 32103 | +1.7 / +15.4 / +3.0 | 0.034 / 0.148 | +2.0 / +6.4 / +12.8 | 0.027 / 0.065 | 0.025 / 0.047 | 4 / 46 |

![挂接切换时发布值的误差](images/stiffness_online_switching.svg)

误差依次为 \(C_{1f}/C_{1r}/C_{2r}\)。每段结束时 2 s 预测为真值刚度水平的 1.0–1.5 倍。第二次不带挂从第一次的记忆出发，60 s 时的横向预测误差 0.035 m，
第一次从先验出发时为 0.101 m。挂接后的头一分钟 \(C_{1r}\) 偏高 14%–15%：一部分来自质量估计在挂接初期偏高（60 s 时仍偏高约 10%，刚度随轴荷按比例偏高），
一部分来自先验载荷敏感性与真实轮胎的差别；\(C_{2r}\) 从先验出发，铰接角预测在这段时间是真值的约 3 倍。30 t 段终值 \(C_{2r}\) 偏 +12.8% 主要来自这段路线本身
（同一路线、精确质量、从先验出发时终值为 +8.3%），其余来自应用的 \(m_2\) 偏高 7%（32103 kg：总质量估计最终偏高 3%，但轴荷变化不足 5% 的估计不再应用，
\(m_2\) 停在较早应用的值）。终值铰接角预测 0.065° 是真值刚度（0.047°）的 1.4 倍，与精确质量的对照（0.031 m / 0.064°）相当，所以这部分预测误差来自路线而不是质量。

**不带挂，20 min。** 从先验出发、无离线标定，结束时 \(C_{1f},C_{1r}\) 误差在 5% 以内，2 s 横向预测不超过真值刚度的 1.25 倍（测试 `testOnlineIdentifierTractorAlone`）。

**局限。**

1. 只有仿真验证；挂接状态、总质量估计按理想信号接入，实车信号的时延与误判未考虑。
2. 半挂车几何用名义值；换挂几何差别大的挂车时，质心与惯量误差会留在预测里（第 9.7 节）。
3. 挂接后的头几分钟，\(C_{2r}\) 来自先验、\(C_{1r}\) 受迁移误差与质量估计初值影响，预测比收敛后差约 3 倍；记忆只改善牵引车两轴。
4. 公共道路激励弱，窗口求解接受率约 4%–13%；长时间直行时 \(\ell\) 只靠起点与先前接受的窗口。

### 9.10 PSO 周期批处理（混合方案中优先发布的一方）

把第 6 章的 PSO 方案搬上车，周期性地在最近的数据上重跑（库 `PeriodicDirectIdentifier`，`periodic_direct_identifier.hpp`；独立实现 `csi::PeriodicPsoIdentifier`，附录 E）。
推荐的在线方案是它与在线辨识器的组合，即第 9.11 节的混合方案，其中它优先发布：平路上它每段结束时的 2 s 横向预测与真值刚度相当，优于在线辨识器，铰接角预测两者互有高低
（下文结论 1）。它不建模横坡，所以批处理结果先过两道门限（第 5 条）才发布。混合方案在每个构型阶段内先发布在线辨识器的估计，批处理结果第一次通过门限后改发布它的，
直到下一次构型切换（交接后被挡下的批不换回）；下文场景中有横坡时结果全部被门限挡下，发布的始终是在线辨识器。规则如下（括号内为配置字段；全部字段与默认值见附录 E.2；
库与独立实现的默认值相同，字段名除独立实现 `direct` 中展开的 PSO 参数（附录 D.2；库为 `direct.swarm.*`）外相同）：

1. **分段。** 每个采样检查最近 `direct.leadIn`（2 s）：转角、横摆角速度、加速度计的标准差（除以样本数）分别不超过 0.1°、0.25°/s、0.12 m/s²
   （`straightSteeringStd`、`straightYawRateStd`、`straightAccelerationStd`；横摆角速度、加速度计约为传感器噪声的 2.5 倍，转角约 5 倍，只有噪声时能通过），
   平均横摆角速度与 `yawRateReference` 之差不超过 0.2°/s（`straightYawRateLevel`），其间每个样本车速 ≥ 5 m/s（`minimumSpeed`）。满足即开一段，这 2 s 作引导段；
   此后新样本与上一样本的间隔 ≥ 0.5 s、时间不增（库；独立实现拒收这样的样本，附录 E.1）或车速 < 5 m/s 时在上一样本处结束该段（该样本不计入），段长（含引导段）达到 60 s（`segmentLength`）时也结束。
   短于 10 s（`minimumSegmentLength`）的段丢弃；保留的段附上到达时刻在段首、段末采样时刻之间的雷达帧，最多保留最新的 20 段（`maximumSegments`）。
   `yawRateReference`（默认 0）应填静止陀螺零偏，否则零偏超过 0.2°/s 时永远开不了段。
2. **批处理。** 当前构型（或装卸清空后）新攒够 120 s 的段（`batchPeriod`，段时长含引导段）、且保留段（含以前批处理用过的）不少于 3 段（`minimumSegments`）时，
   在全部保留段上运行第 6 章方案：带挂用 `calibrateCorneringStiffnessDirect`；不带挂用 `calibrateTractorStiffnessDirect`（第 9.10.1 节）。结果通过第 5 条的门限才发布
   （原样发布，没有步长限幅），并记为该构型的批处理结果。批处理失败（库函数抛异常，例如搜索盒内没有可行刚度或数据不可用）时保留已发布的值，计入 `failedBatches`。
   无论结果如何，待处理时长都清零。带挂时库函数检查 `Parameters::validationError()`，所以构造时给的名义车辆必须带正的 `c1f`、`c1r`、`c2r`、`vx` 占位值，
   否则每次带挂批处理都抛异常而被静默跳过（独立实现没有这一要求）。库在 `poll()` 内同步运行批处理（本机每次 2–19 s），车上必须放到控制任务之外：
   库的类整体放在单独的任务中运行，或用附录 E 的异步接口（`takeJob`/`runJob`/`handBack`/`publish`）。
3. **切换与载荷。** 挂接状态切换时清空段与缓存，重新发布起点值：该构型上次发布的批处理结果按 (S40a) 的比例迁移到当前轴荷（只迁移数值，没有方差），没有则用先验；
   半挂车总用先验。批处理结果只保存在内存中，不跨上电。总质量估计按 (S40b) 应用，轴荷相对变化不足 5%（`loadChangeThreshold`）的估计不应用；每次应用都把已发布的值
   按 (S40) 迁移到新轴荷并重新发布。同一次挂接内第一次应用不清空段；此后新的 \(m_2\) 与当前已应用的 \(m_2\) 相差 ≥ 20%（`payloadResetThreshold`）才视为装卸并清空段
   （所以每步不足 20% 的逐步变化永远不清空）。
4. **不建模横坡，没有先验约束。** 每批只用保留段独立求解。
5. **结果门限。** 批处理结果同时满足两条才发布：(a) 加速度计归一化残差 \(\rho_a\)（(S36)）≤ 1.2（`maximumAccelerometerResidual`；只在 `direct.useAccelerometer` 时检查）；
   (b) 每个被辨识刚度（不带挂 \(C_{1f},C_{1r}\)，带挂另有 \(C_{2r}\)）的 Gauss–Newton 相对 1σ（(S34)，结果的 `relativeStd`）≤ 1.3%（`maximumRelativeStd`），NaN 不通过。
   门限设为 +∞ 即关闭。未通过的批不发布、不记忆（不作为下次切换回来的起点），计入 `gatedBatches`；最近一个有结果的批（发布或被挡下）存于 `status().lastResult`，供诊断。
   含义：横坡的重力分量是模型里没有的侧向力，模型只能用偏了的刚度与加速度计比例、零偏去凑，\(\rho_a\) 因此明显大于 1（下文场景中有横坡的批全部被挡下，
   它们估出的加速度计比例为 0.66–0.86，平路的批为 1.058–1.076，真值 1.059）；1σ 大说明这批数据的信息不够（段少、激励弱），刚度、尤其 \(C_{2r}\) 定不准。

**门限怎样选的。** `truck_stiffness_schemes --online` 给出下文场景中每一批的残差、1σ、误差与门限结论（输出目录中 online_comparison.md 的逐批表；命令见第 13.8 节）：

- 平路的 19 批 \(\rho_a\) 为 1.040–1.091，有横坡的 18 批为 2.09–3.55。门限 1.2 在两者之间，离平路一侧留约 10% 的余量；有横坡的批全部因它被挡下。
- 平路带挂阶段的头两批（3、5 段）\(C_{2r}\) 的 1σ 为 1.37%–2.50%，其中三批 \(C_{2r}\) 偏 +16.3% 到 +20.6%（另一批 +3.8%）；之后各批（7–15 段）1σ 为 0.77%–1.24%，
  \(C_{2r}\) 误差 +3.8% 到 +9.6%。门限 1.3% 挡住前者、放过后者。不带挂的批 1σ 为 0.27%–0.73%，都在门限内。

两个门限是在这一仿真场景上选的。模型误差大的工况 \(\rho_a\) 本身就高（第 8.1 节试验场数据上为 1.34–1.40，表 8-2）；1σ 与噪声标准差成正比、约与数据量的平方根成反比。
换车、换传感器时要在目标车的平路数据上重新整定（附录 E.4 第 5 步）。

**三种方案的对比。** 在第 9.9 节的挂接切换场景上（依次不带挂 600 s、挂 18 t 1200 s、不带挂 600 s、挂 30 t 1200 s，量产传感器 20 Hz，无离线标定），三种方案用同一批数据
和同一总质量估计：在线辨识器（设置同第 9.9 节）、带门限的 PSO 批处理（默认配置，噪声按传感器填写，`yawRateReference` 为静止陀螺零偏）与第 9.11 节的混合方案；
另把同一路线的横坡置零做对照。下表为每段结束时的刚度误差（\(C_{1f}/C_{1r}/C_{2r}\)）与 2 s 预测（横向 [m] / 铰接角 [°]）；混合方案的误差与括号中的成员相同：

| 路面 | 阶段 | 在线辨识器：误差 [%] | 在线辨识器：预测 | PSO 批处理：误差 [%] | PSO 批处理：预测 | 混合方案：预测 | 真值刚度的预测 |
|---|---|---|---|---|---|---|---|
| 有横坡 | 不带挂 600 s | +2.7 / −0.2 / — | 0.039 / — | +15.1 / −0.4 / — | 0.161 / — | 0.039 / —（辨识器） | 0.026 / — |
| 有横坡 | 挂 18 t 1200 s | +1.2 / +2.9 / −0.4 | 0.026 / 0.044 | +15.1 / +8.9 / −7.7 | 0.110 / 0.064 | 0.026 / 0.044（辨识器） | 0.025 / 0.046 |
| 有横坡 | 不带挂 600 s | +2.7 / +1.1 / — | 0.035 / — | +15.1 / −0.4 / — | 0.161 / — | 0.035 / —（辨识器） | 0.026 / — |
| 有横坡 | 挂 30 t 1200 s | +2.0 / +6.4 / +12.8 | 0.027 / 0.065 | +15.1 / +17.5 / −2.4 | 0.075 / 0.126 | 0.027 / 0.065（辨识器） | 0.025 / 0.047 |
| 平路 | 不带挂 600 s | +1.4 / −0.8 / — | 0.031 / — | −0.2 / −0.2 / — | 0.026 / — | 0.026 / —（PSO） | 0.026 / — |
| 平路 | 挂 18 t 1200 s | +1.4 / +3.0 / +0.1 | 0.027 / 0.042 | +0.3 / +2.8 / +4.1 | 0.025 / 0.047 | 0.025 / 0.047（PSO） | 0.025 / 0.046 |
| 平路 | 不带挂 600 s | +2.6 / +1.3 / — | 0.034 / — | −0.6 / −0.7 / — | 0.026 / — | 0.026 / —（PSO） | 0.026 / — |
| 平路 | 挂 30 t 1200 s | +2.7 / +6.9 / +10.8 | 0.029 / 0.055 | +1.4 / +6.2 / +7.6 | 0.025 / 0.046 | 0.025 / 0.046（PSO） | 0.025 / 0.047 |

![三种在线方案发布的 C1r 误差（在线辨识器、带门限的 PSO 批处理、混合方案）](images/stiffness_online_comparison.svg)

图中实线为有横坡、虚线为平路；蓝线为在线辨识器，红线为带门限的 PSO 批处理，绿线为混合方案（交接前与蓝线重合，交接后与红线重合；有横坡时始终与蓝线重合）。

**时效与计算量。** 平路上 PSO 批处理第一个发布的批在切换后 249、464、263、571 s（带挂阶段的头两批被 1σ 门限挡下），之前发布的是起点值；四个阶段发布 / 被挡下的批
为 2/0、5/2、3/0、5/2。有横坡时为 0/2、0/6、0/3、0/7，全部因 \(\rho_a\) 被挡下，PSO 批处理各段停在起点值：不带挂两段都是先验（没有可记忆的批），带挂为先验按质量估计 (S40)
迁移后的值。不带挂的 600 s 内保留 6–7 段（360–420 s），带挂的 1200 s 内 14–16 段（840–960 s）。在线辨识器的第一个基于数据的结果（用到回归或窗口的更新）在切换后 35–53 s。
每次批处理在本机耗时至多 18.7 s，随保留段数增加；一个 1200 s 带挂阶段的批处理合计 55.7–74.2 s，不带挂阶段 5.5–11.1 s；在线辨识器处理同样的带挂数据约 2.4–2.7 s，
不带挂约 0.1–0.2 s。结论：

1. **平路上 PSO 批处理的横向预测最准。** 每段结束时横向预测都与真值刚度相当（不带挂 0.026 m，在线辨识器 0.031–0.034 m；带挂 0.025 m，在线辨识器 0.027–0.029 m）。
   它用全部保留段做输出误差，并自己估出加速度计比例与零偏。PSO 的铰接角预测也与真值刚度相当（挂 18 t、30 t 时 0.047°、0.046°，真值刚度 0.046°、0.047°），
   与在线辨识器则互有高低：挂 18 t 时在线辨识器为 0.042°（\(C_{2r}\) +0.1%，PSO +4.1%），挂 30 t 时为 0.055°（+10.8%，PSO +7.6%）。
2. **有横坡时 PSO 批处理的结果有偏，门限把它们挡下。** 直道 ±2% 的排水横坡和弯道 4% 的超高在它的模型里没有对应项。被挡下的批若发布：不带挂 \(C_{1f}\) 偏 +15.2% 到 +18.0%、
   \(C_{1r}\) 偏 +8.5% 到 +12.3%，横向预测 0.113–0.123 m（真值刚度 0.026 m）；带挂横向预测为真值的 1.4–3.2 倍。在线辨识器的窗口滤波带横坡场，同一路线上每段结束时为
   真值刚度的 1.0–1.5 倍。
3. **时效与计算量。** 每次切换后 PSO 批处理要 4–10 min 才有通过门限的结果；在线辨识器从第一段准稳态弯道起就逐步修正。带挂阶段批处理的计算量约为在线辨识器的 20–30 倍，
   必须放在控制任务之外。

所以在线辨识优先用 PSO 批处理，但不单独使用：按第 9.11 节与在线辨识器组合，每个构型阶段内第一个通过门限的结果之前由在线辨识器给出估计（横坡从阶段开始就存在、
每批都被挡下时即整个阶段），之后发布 PSO 批处理的，直到下一次构型切换。
只在横坡可以忽略的场地（试验场、园区、港区）才可以单独用 PSO 批处理。

#### 9.10.1 不带挂的两参数方案

`calibrateTractorStiffnessDirect`（`tractor_direct_calibration.hpp`）是第 6 章方案的不带挂版本，配置同 `DirectCalibrationConfig`（雷达字段不用），
车辆只用牵引车的字段，不做 `Parameters::validationError()` 检查：

- **待估量与搜索盒。** \(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r}]\)，盒子按 (S32) 取不带挂轴荷 (S37a)：\(\ln(c_{\min}W_i)\le\theta_i\le\ln(c_{\max}W_i)\)；PSO 与精修 (S33a) 的设置同第 6 章。
- **零偏。** \(\hat\delta_0\) 为所有段引导段（每段开头 `leadIn` 内的采样）转角的均值，\(\hat b_r\) 为同样的横摆角速度均值（`estimateYawRateBias` 为 false 时取 `yawRateBias`）；
  没有雷达，也没有 \(\hat\phi_0\)。
- **模型。** (S37b)（含轴组项），状态 \(\boldsymbol z=[v_{y1},r_1]^T\)，每段从零状态开始，按 (S25) 用区间均值车速与区间均值输入、0.01 m/s 车速档、零阶保持递推；
  车速低于 `minimumSpeed`（3 m/s）时取 3 m/s。
- **不可行。** 候选刚度不是有限正数；或递推用到的任一车速档上 (S37b) 的 2×2 状态矩阵行列式 ≤ 0（迹恒为负，所以这就是失稳，在牵引车的临界车速处变号）；
  或 \(\lvert r_1\rvert\ge5\) rad/s。不可行的候选准则为 \(+\infty\)。
- **误差。** \(e_{r,k}=(r_{1,{\rm m},k}-\hat b_r)-\boldsymbol e_2^T\boldsymbol z_k\)；加速度计按 (S29)：\(\hat f_k=(A_1+x_{\rm imu}A_2)\boldsymbol z_k+(B_1+x_{\rm imu}B_2)u_k+U_k\boldsymbol e_2^T\boldsymbol z_k\)，
  \(A_i,B_i\) 为 (S37b) 在第 \(k\) 个采样自身车速档上的第 \(i\) 行（即安装点的 \(\dot v_{y1}+Ur_1+x_{\rm imu}\dot r_1\)），比例与零偏按 (S30) 闭式求出。
- **准则。** (S31) 去掉雷达项：\(\sum_ke_{r,k}^2/\sigma_r^2+\sum_ke_{a,k}^2/\sigma_a^2\)（代码同样保留常数 \(N_r\ln\sigma_r^2+N_a\ln\sigma_a^2\)）。
- **输出。** `stiffness` 为 \((C_{1f},C_{1r},0)\)，`lidarDelay` 与 `lidarDelayStd` 为 0；`coordinates` 为 \((K_{\rm us},0,\ell)\)，\(D_i\) 用 (S37a) 的轴荷；`relativeStd` 的第三个分量
  与 `coordinateCovariance` 中 \(K_{\rm ar}\) 的行、列为 NaN（Gauss–Newton 信息不正定时其余分量也为 NaN）；`normalizedResidual` 的雷达分量为 0。
  线性真值上的验证见测试 `testTractorDirectCalibrationRecoversExactModel`（第 11.5 节）。

### 9.11 混合方案：PSO 优先、在线辨识器兜底

推荐的车上做法是同时运行 PSO 批处理（第 9.10 节）与在线辨识器（第 9.1–9.8 节），按下面的规则决定发布谁的估计。独立实现是附录 E 的 `csi::HybridOnlineIdentifier`；
库中没有混合类。

**规则。** 两者送入相同的样本、雷达帧、挂接状态与总质量估计，对总质量估计用相同的 (S40b) 规则（截断与 5% 门限），使两者应用同样的 \(m_2\)。每个构型阶段
（构造或上一次构型切换之后）内：

1. PSO 批处理在本阶段发布第一个通过门限的批处理结果之前，发布在线辨识器的更新；
2. 从这个结果起（交接），发布 PSO 批处理的更新（之后通过门限的批处理结果，以及按 (S40) 随质量估计迁移的值），直到下一次构型切换；
3. 在线辨识器一直运行（回归、窗口求解与记忆照常更新），PSO 掌管时它的更新不发布；PSO 批处理在交接之前发布的起点值（及其按 (S40) 的迁移）也不发布。

每个更新注明来源（`source`），交接的那次带 `handover`。

**为什么这样组合。**

1. **平路上 PSO 批处理的横向预测最准**（第 9.10 节结论 1；铰接角预测两者互有高低）：本阶段的数据一旦给出通过门限的结果就用它。
2. **有横坡时门限挡下 PSO 的结果**：被挡下的批不发布、不交接；横坡从阶段开始就存在、每批都被挡下时，发布的始终是带横坡场的在线辨识器；
   交接之后才出现的横坡见局限第 2 条。
3. **切换后第一个通过门限的批之前用在线辨识器**：PSO 批处理此时只有起点值（记忆或先验），要攒够 120 s 的段，带挂时还要等 1σ 降到门限以下（下文场景要 7 段）；
   在线辨识器从第一段准稳态弯道起就用数据修正（第一个基于数据的结果在切换后 35–53 s），并有跨构型、跨上电的记忆。

**结果**（第 9.10 节的场景与表）。

- 平路：交接在切换后 249、464、263、571 s。每段结束时混合方案的预测与真值刚度相当（不带挂 0.026 m；带挂 0.025 m / 0.047°、0.025 m / 0.046°，真值刚度为
  0.025 m / 0.046°、0.025 m / 0.047°）；横向预测优于在线辨识器单独使用（0.031 m、0.034 m；0.027 m、0.029 m），铰接角预测互有高低（在线辨识器 0.042°、0.055°）。
- 有横坡：PSO 的 18 批全部被挡下，没有交接，混合方案即在线辨识器（每段结束时 0.039 m、0.026 m / 0.044°、0.035 m、0.027 m / 0.065°，为真值刚度的 1.0–1.5 倍）；
  PSO 批处理单独使用时则停在起点值（0.075–0.161 m）。
- 切换后、交接之前与在线辨识器相同。例如平路带挂阶段 60 s 时为 0.031 m / 0.071°（18 t）、0.033 m / 0.146°（30 t），这时 PSO 批处理的起点值为 0.117 m / 0.064°、0.041 m / 0.160°。
- 计算量为两者之和：一个 1200 s 带挂阶段 58.4–76.7 s（其中批处理 55.7–74.2 s），不带挂阶段 5.7–11.3 s。

**局限。**

1. 只有仿真验证；门限是在第 9.10 节的场景上选的，实车上要重新整定（附录 E.4 第 5 步）。
2. 交接在一个阶段内只发生一次：交接后路面变为有横坡时，被挡下的批不会把发布换回在线辨识器，发布值停在最近一次通过门限的结果（及其按 (S40) 的迁移）。
3. 再次进入同一构型时，PSO 批处理的起点值（上次的批处理结果按 (S40a) 迁移）可能比在线辨识器更准（平路第二次不带挂，60 s 时 0.026 m 对 0.033 m），规则仍先用在线辨识器，
   直到本阶段的数据给出通过门限的结果。
4. 横坡持续存在的道路上 PSO 的结果全部被挡下，混合方案即在线辨识器，批处理的计算照样花掉。
5. PSO 批处理的结果不跨上电；上电后的第一个阶段在交接之前由带记忆的在线辨识器给出估计。
6. 仿真只比较了全程有横坡与全程平路两种路线。实车上一批的保留段（最多 20 段，约 20 min）可能平路与横坡混杂，\(\rho_a\) 是全部保留段上的均方根，
   少数横坡段可以使一批结果有偏而仍通过门限；回放时检查通过门限的批的逐段残差，并在已知有横坡的路段上确认偏差（附录 E.4 第 5 步）。

**车上的架构。**

```text
控制任务（每个控制周期）                                       后台任务（低优先级，批处理与窗口求解各一个线程）
  setConfiguration（去抖后的挂接状态）、setTotalMass（已收敛的估计）
  addSample、addLidar
  takeBatchJob() ──────────────────────────────────────────> runBatchJob：PSO 批处理（本机每次 2–19 s）
  takeWindowJob(now) ──────────────────────────────────────> runWindowJob：窗口求解（本机约 28 ms）
  handBackBatch、handBackWindow <─────────────────────────── 已算完的结果
  publish(now) ─> stiffness 与 vehicle() ─> 按构型重建 (K27) 或 (S37b) 与 MPC 的模型
上电：以保存的 memory() 构造；下电前：保存 memory()（在线辨识器的记忆；PSO 批处理的结果不保存）
```

1. 两个辨识器一直同时运行；控制任务只送输入、交出任务、交回结果、取发布值，批处理与窗口求解都在控制任务之外（调用顺序见附录 E.2，接入示例见附录 E.4 第 9 步）。
2. MPC 用发布的刚度与 `vehicle()`（掌管者的当前车辆，含已应用的 \(m_2\)），按构型重建 (K27) 或 (S37b)：辨识与控制用同一组参数（第 9.7 节）。
3. 挂接信号去抖、静止陀螺零偏、总质量估计与输入清洗同第 9.8.1 节；门限按附录 E.4 第 5 步整定。
4. 用库实现时：按上面的规则组合 `PeriodicDirectIdentifier` 与 `OnlineStiffnessIdentifier`（研究工具 `online_switching.cpp` 中的 `PeriodicAndHybrid` 即如此，
   第 9.10 节的结果来自它）；库的批处理在 `poll()` 内同步运行，`PeriodicDirectIdentifier` 要整体放在单独的任务中。

---

## 10. 真值仿真

### 10.1 为什么不用 (K27) 生成数据

用 docs/1 §6 (K27) 模型生成数据再用 (K27) 模型辨识（"逆犯罪"），任何方法都显得完美，模型误差被完全掩盖。真值车刻意与
(K27) 模型不同，不同之处正是实车会有的那些（多自由度牵引车—半挂车模型的背景见参考文献 [25]）；它的方程在本节由牛顿—欧拉定律直接推出。

### 10.2 平面两刚体方程

**状态与给定量。** 状态：牵引车质心在地面系中的位置 \(X,Y\)、牵引车航向 \(\theta_1\)、铰接角 \(\phi\)、\(v_{y1},r_1,r_2\)，以及每根轴一个滞后侧偏角
\(\alpha_j\)（第 10.3 节）。给定量：车速 \(U(t)\)（牵引车质心纵速）及其导数 \(\dot U\)、运动学转角 \(\delta\)、横坡场 \(g_{\rm b}(t)\)。
\(\boldsymbol e_z\) 为铅垂向上的单位向量；车体系单位向量随车体转动：\(\dot{\boldsymbol e}_{x1}=r_1\boldsymbol e_{y1}\)、\(\dot{\boldsymbol e}_{y1}=-r_1\boldsymbol e_{x1}\)，
半挂车同理（用 \(r_2\)；docs/2 §2.1 (D6)）。

**速度。** 牵引车质心速度在牵引车系为 \((U,v_{y1})\)；铰接点 \(P_h\) 在质心后方 \(d_1\)，其速度为
\(U\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}+r_1\boldsymbol e_z\times(-d_1\boldsymbol e_{x1})=U\boldsymbol e_{x1}+(v_{y1}-d_1r_1)\boldsymbol e_{y1}\)，记
\(v_h\equiv v_{y1}-d_1r_1\)。由 \(\phi=\theta_1-\theta_2\)，半挂车纵轴方向在牵引车系中为 \(\boldsymbol e_{x2}=(\cos\phi,-\sin\phi)\)，
\(\boldsymbol e_{y2}=(\sin\phi,\cos\phi)\)；半挂车质心在铰接点后方 \(a_2\)，速度为铰接点速度加
\(r_2\boldsymbol e_z\times(-a_2\boldsymbol e_{x2})=-a_2r_2\boldsymbol e_{y2}\)。投影到 \(\boldsymbol e_{x2}\)、\(\boldsymbol e_{y2}\)
（\(\boldsymbol e_{x1}\cdot\boldsymbol e_{x2}=\cos\phi\)，\(\boldsymbol e_{y1}\cdot\boldsymbol e_{x2}=-\sin\phi\)，\(\boldsymbol e_{x1}\cdot\boldsymbol e_{y2}=\sin\phi\)，\(\boldsymbol e_{y1}\cdot\boldsymbol e_{y2}=\cos\phi\)），
得半挂车质心的纵向速度 \(U_2\) 与横向速度 \(v_{y2}\)：

\[
U_2=U\cos\phi-v_h\sin\phi,\qquad v_{y2}=U\sin\phi+v_h\cos\phi-a_2r_2 .
\tag{S41}
\]

（\(-a_2r_2\boldsymbol e_{y2}\) 在 \(\boldsymbol e_{x2}\) 上没有分量，所以 \(U_2\) 只来自铰接点速度；第二式即 docs/1 §4 (K9)，其中 \(U_1=U\)。）

**加速度。** 对 \(\boldsymbol v_{O1}=U\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}\) 求导并用单位向量的导数：牵引车质心
\(\boldsymbol a_{O1}=\dot U\boldsymbol e_{x1}+Ur_1\boldsymbol e_{y1}+\dot v_{y1}\boldsymbol e_{y1}-v_{y1}r_1\boldsymbol e_{x1}=(\dot U-v_{y1}r_1)\boldsymbol e_{x1}+(\dot v_{y1}+Ur_1)\boldsymbol e_{y1}\)。
铰接点位置为 \(O_1-d_1\boldsymbol e_{x1}\)，\(\ddot{\boldsymbol e}_{x1}=\frac{\mathrm d}{\mathrm dt}(r_1\boldsymbol e_{y1})=\dot r_1\boldsymbol e_{y1}-r_1^2\boldsymbol e_{x1}\)，所以
\(\boldsymbol a_{P_h}=\boldsymbol a_{O1}-d_1\dot r_1\boldsymbol e_{y1}+d_1r_1^2\boldsymbol e_{x1}\)；半挂车质心位置为 \(P_h-a_2\boldsymbol e_{x2}\)，同理
\(\boldsymbol a_{O2}=\boldsymbol a_{P_h}-a_2\dot r_2\boldsymbol e_{y2}+a_2r_2^2\boldsymbol e_{x2}\)。

**消去铰接力的三个方程。** 受力：牵引车前轮侧向力 \(F_{1f}\)（沿前轮左向法线 \(\boldsymbol n_f=(-\sin\delta_w,\cos\delta_w)\)，\(\delta_w\) 为车轮实际转角），
牵引车后轴组第 \(j\) 轴侧向力 \(F_{1r,j}\)（沿 \(\boldsymbol e_{y1}\)）、半挂车轴组第 \(j\) 轴侧向力 \(F_{2,j}\)（沿 \(\boldsymbol e_{y2}\)），\(x_j\) 为该轴相对本车质心的纵坐标
（向前为正，两个轴组各自编号）；半挂车所受的纵向外力 \(F_{{\rm ext},x2}\)（本文新增：沿 \(\boldsymbol e_{x2}\)、作用在中心线上，本文只含滚阻，第 10.3 节）；
两车受面内重力场 \(m_1g_{\rm b}\boldsymbol e_{y1}\)、\(m_2g_{\rm b}\boldsymbol e_{y1}\)；牵引车的驱动力与纵向阻力沿 \(\boldsymbol e_{x1}\) 作用在中心线上；
铰接力 \(\boldsymbol F_h\)（半挂车作用于牵引车，牵引车受 \(+\boldsymbol F_h\)，半挂车受 \(-\boldsymbol F_h\)）作用在 \(P_h\)。对任一点 \(P\) 取矩用
\(\sum M_P=I\dot r+\big(\boldsymbol r_{G/P}\times m\boldsymbol a_G\big)\cdot\boldsymbol e_z\)（\(G\) 为该车体质心，\(\boldsymbol r_{G/P}\) 为从 \(P\) 指向 \(G\) 的矢量），
并注意对平面矢量 \(\boldsymbol e_x\times\boldsymbol v\cdot\boldsymbol e_z=\boldsymbol v\cdot\boldsymbol e_y\)。

1. *两车合力沿 \(\boldsymbol e_{y1}\)*（两车牛顿方程相加，\(\pm\boldsymbol F_h\) 抵消；\(\boldsymbol n_f\cdot\boldsymbol e_{y1}=\cos\delta_w\)，沿 \(\boldsymbol e_{x1}\) 的力无 \(y_1\) 分量）：
   \(m_1\boldsymbol a_{O1}\cdot\boldsymbol e_{y1}+m_2\boldsymbol a_{O2}\cdot\boldsymbol e_{y1}=F_{1f}\cos\delta_w+\sum F_{1r,j}+\cos\phi\sum F_{2,j}-F_{{\rm ext},x2}\sin\phi+(m_1+m_2)g_{\rm b}\)，
   其中 \(\boldsymbol a_{O2}\cdot\boldsymbol e_{y1}=\dot v_{y1}+Ur_1-d_1\dot r_1-a_2\dot r_2\cos\phi-a_2r_2^2\sin\phi\)
   （用了 \(\boldsymbol e_{y2}\cdot\boldsymbol e_{y1}=\cos\phi\)、\(\boldsymbol e_{x2}\cdot\boldsymbol e_{y1}=-\sin\phi\)）。
2. *牵引车对铰接点的力矩*（\(\boldsymbol F_h\) 过该点，无力矩；\(\boldsymbol r_{O1/P_h}=d_1\boldsymbol e_{x1}\)，所以惯性项为 \(d_1m_1\boldsymbol a_{O1}\cdot\boldsymbol e_{y1}\)；
   前轮在 \(P_h\) 前方 \(a_1+d_1\) 处，只有 \(\boldsymbol n_f\) 的 \(y_1\) 分量产生力矩；后轴在 \(P_h\) 前方 \(x_j+d_1\) 处；场力作用在 \(O_1\)；中心线上的纵向力无力矩）：
   \(I_1\dot r_1+d_1m_1(\dot v_{y1}+Ur_1)=(a_1+d_1)F_{1f}\cos\delta_w+\sum(x_j+d_1)F_{1r,j}+d_1m_1g_{\rm b}\)。
3. *半挂车对铰接点的力矩*（\(\boldsymbol r_{O2/P_h}=-a_2\boldsymbol e_{x2}\)，惯性项为 \(-a_2m_2\boldsymbol a_{O2}\cdot\boldsymbol e_{y2}\)；第 \(j\) 轴在 \(P_h\) 后方 \(a_2-x_j\) 处；
   场力 \(m_2g_{\rm b}\boldsymbol e_{y1}\) 作用在 \(O_2\)，力矩为 \(-a_2\boldsymbol e_{x2}\times m_2g_{\rm b}\boldsymbol e_{y1}\cdot\boldsymbol e_z=-a_2m_2g_{\rm b}\cos\phi\)）：
   \(I_2\dot r_2-a_2m_2\,\boldsymbol a_{O2}\cdot\boldsymbol e_{y2}=-\sum(a_2-x_j)F_{2,j}-a_2m_2g_{\rm b}\cos\phi\)，
   其中 \(\boldsymbol a_{O2}\cdot\boldsymbol e_{y2}=\dot v_{y2}+U_2r_2=\dot U\sin\phi+Ur_1\cos\phi+(\dot v_{y1}-d_1\dot r_1)\cos\phi-v_hr_1\sin\phi-a_2\dot r_2\)
   （由 (S41) 求导并代入 \(\dot\phi=r_1-r_2\) 化简）；滚阻沿 \(\boldsymbol e_{x2}\) 过铰接点所在的中心线，对铰接点无力矩。

把三式中含 \(\dot v_{y1},\dot r_1,\dot r_2\) 的项留在左边、其余移到右边，整理成矩阵形式（\(Q_1,Q_2,Q_3\) 为右边的广义力）：

\[
\begin{bmatrix}
m_1+m_2&-m_2d_1&-m_2a_2\cos\phi\\
m_1d_1&I_1&0\\
-m_2a_2\cos\phi&m_2a_2d_1\cos\phi&I_2+m_2a_2^2
\end{bmatrix}
\begin{bmatrix}\dot v_{y1}\\\dot r_1\\\dot r_2\end{bmatrix}
=\begin{bmatrix}Q_1\\Q_2\\Q_3\end{bmatrix},
\tag{S42}
\]
\[
\begin{aligned}
Q_1&=F_{1f}\cos\delta_w+\textstyle\sum F_{1r,j}+\cos\phi\sum F_{2,j}-F_{{\rm ext},x2}\sin\phi-(m_1+m_2)Ur_1+m_2a_2r_2^2\sin\phi+(m_1+m_2)g_{\rm b},\\
Q_2&=(a_1+d_1)F_{1f}\cos\delta_w+\textstyle\sum(x_j+d_1)F_{1r,j}-m_1d_1Ur_1+m_1d_1g_{\rm b},\\
Q_3&=-\textstyle\sum(a_2-x_j)F_{2,j}+m_2a_2Ur_1\cos\phi-m_2a_2v_hr_1\sin\phi-m_2a_2g_{\rm b}\cos\phi+m_2a_2\dot U\sin\phi .
\end{aligned}
\tag{S43}
\]

车速给定，纵向方程只决定驱动力和铰接纵向力，不需要求解。三行中的场项恰好是质量矩阵第一列乘 \(g_{\rm b}\)，
所以在非线性模型中横坡场同样只进入 \(\dot v_{y1}\)（附录 B.3.1）。

**与线性模型的关系。** 取单轴（\(x_j=-b_1\) 或 \(-b_2\)）、小角度（\(\cos\phi\approx1\)、\(\sin\phi\approx\phi\)、\(\cos\delta_w\approx1\)）、恒速（\(\dot U=0\)）、
\(F_{{\rm ext},x2}=0\)、\(g_{\rm b}=0\)，并略去二阶小量 \(r_2^2\phi\)、\(v_hr_1\phi\)：第一、三行与 (S2) 第一、三行逐项相同（\(-\sum(a_2-x_j)F_{2,j}=-L_2F_{2r}\)）；
第二行左边 \([m_1d_1,\ I_1,\ 0]\)、右边 \((a_1+d_1)F_{1f}+(d_1-b_1)F_{1r}-m_1d_1Ur_1\)，恰为 (S2) 第二行加 \(d_1\) 倍第一行
（左边 \([-m_2d_1+d_1(m_1+m_2),\ I_1+m_2d_1^2-m_2d_1^2,\ m_2d_1a_2-m_2a_2d_1]\)）。所以线性化后的 (S42)(S43) 与 (S2) 等价。

**不带挂。** 半挂车轴组为空时真值车即不带挂的牵引车（第 9.2 节）：取 \(m_2=0\)，(S42) 第一行与"第二行减 \(d_1\) 乘第一行"化为牵引车质心处的牛顿—欧拉方程
\(m_1(\dot v_{y1}+Ur_1)=F_{1f}\cos\delta_w+\sum F_{1r,j}+m_1g_{\rm b}\)、\(I_1\dot r_1=a_1F_{1f}\cos\delta_w+\sum x_jF_{1r,j}\)；\(\phi\equiv r_2\equiv0\)，轴荷取 (S37a)，传感器不产生雷达帧。

### 10.3 在 (S42) 上加入的效应

| 效应 | 模型 |
|---|---|
| 多轴组 | 牵引车后轴组、半挂车轴组逐轴求和，\(x_j\) 为各轴相对本车质心的位置 |
| 横坡 | 面内重力分量 \(g_{\rm b}=g\sin\gamma_{\rm b}\)，作用在两车上 |
| 滚动阻力 | \(F_{{\rm ext},x2}=-f_{\rm rr}m_2g\)，\(f_{\rm rr}=0.006\) |
| 非线性轮胎 | 魔术公式形状 (S44) |
| 横向载荷转移 | 准静态：每轴内外侧载荷各变化 \((h_{\rm cg}/B_{\rm t})\lvert F_{\rm axle}\rvert\)（\(F_{\rm axle}\) 为该轴侧向力），两次不动点迭代 |
| 轮胎松弛 | \(\dot\alpha_j=(U_j/\sigma_{\alpha,j})(\alpha_{{\rm ss},j}-\alpha_j)\)：\(\alpha_j\) 为第 \(j\) 轴的滞后侧偏角（状态），\(\alpha_{{\rm ss},j}\) 为按接地点速度方向算出的瞬时侧偏角，\(\sigma_{\alpha,j}\) 为松弛长度，\(U_j\) 取本车纵速（牵引车 \(U\)、半挂车 \(U_2\)） |
| 转向柔度 | \(\delta_w=\delta-(n_{\rm t}/K_{\rm st})F_{1f}\)，(B3) 的动态版本 |

单胎侧向力（魔术公式形状）：

\[
F_y=D_{\rm M}\sin\!\big\{C_{\rm M}\arctan[B_{\rm M}\alpha-E_{\rm M}(B_{\rm M}\alpha-\arctan B_{\rm M}\alpha)]\big\},\quad
D_{\rm M}=\mu_{\rm p}(F_z)F_z,\quad B_{\rm M}C_{\rm M}D_{\rm M}=c_\alpha(F_z)F_z,
\tag{S44}
\]

\(\alpha\) 为该胎的侧偏角（取所在轴的 \(\alpha_j\)），\(F_z\) 为该胎垂直载荷（含载荷转移）；\(D_{\rm M}\) 为峰值力，\(C_{\rm M}\) 为形状因子，\(E_{\rm M}\) 为曲率因子，
\(B_{\rm M}\) 为刚度因子。\(\alpha\to0\) 时 \(F_y\approx D_{\rm M}\sin(C_{\rm M}B_{\rm M}\alpha)\approx B_{\rm M}C_{\rm M}D_{\rm M}\alpha\)，所以第三式使初始斜率等于 (B1) 的单胎刚度，
由它解出 \(B_{\rm M}=c_\alpha(F_z)F_z/(C_{\rm M}D_{\rm M})\)。\(c_\alpha\) 按 (B1)，峰值附着系数同样随载荷线性变化：
\(\mu_{\rm p}(F_z)=\mu_{\rm p,nom}\big[1+s_\mu(F_z/F_{z,\rm nom}-1)\big]\)（\(s_\mu\) 为其载荷敏感性）。积分用经典 RK4，步长 2 ms。

| 轴 | 每侧胎数 | 轮距 \(B_{\rm t}\) [m] | 单胎 \(F_{z,\rm nom}\) [kN] | \(c_{\alpha,\rm nom}\) [1/rad] | \(s_\alpha\) | \(\mu_{\rm p,nom}\) | \(s_\mu\) | \(C_{\rm M}\) | \(E_{\rm M}\) | \(\sigma_\alpha\) [m] |
|---|---|---|---|---|---|---|---|---|---|---|
| 牵引车前轴 | 1 | 2.05 | 36 | 5.4 | −0.30 | 0.90 | −0.10 | 1.3 | −0.5 | 0.55 |
| 牵引车后轴 | 2（双胎） | 1.85 | 33 | 5.2 | −0.35 | 0.85 | −0.10 | 1.3 | −0.5 | 0.60 |
| 半挂车三轴（间距 1.31 m） | 1（宽基） | 2.04 | 44 | 5.9 | −0.35 | 0.85 | −0.10 | 1.3 | −0.5 | 0.65 |

牵引车后轴组是一根双胎驱动轴，位于 \(x=-b_1\)；半挂车三轴位于 \(x_j=-b_2+1.31,\ -b_2,\ -b_2-1.31\) m，各承担轴组静载荷 \(W_{2r}\) 的 1/3（静轴荷按 (S6)，不带挂按 (S37a)）；
每轴静载荷左右均分，再由本侧各胎均分。质心高度 1.1 m / 1.7 m；\(n_{\rm t}=0.05\) m，\(K_{\rm st}=5\times10^4\) N·m/rad。轮胎参数刻意与方案 A 的默认值不同。

### 10.4 传感器模型与一致性检查

| 通道 | 噪声 1σ | 偏置 | 其他 |
|---|---|---|---|
| 转角 | 0.02° | +0.12° | 量测运动学转角 \(\delta\)（转向柔度之前，第 10.3 节） |
| 横摆角速度 | 0.1°/s | +0.15°/s | — |
| 加速度计 | 0.05 m/s² | +0.04 m/s² | 读数 \(c_a(f_{y1}+x_{\rm imu}\dot r_1)+b_a+n_a\)，\(f_{y1}=\dot v_{y1}+Ur_1-g\sin\gamma_{\rm b}\) 为牵引车质心处的比力，\(x_{\rm imu}\) 默认 0；比例 \(c_a=1+gk_{\rm r}\)，\(k_{\rm r}=0.006\) rad/(m/s²) |
| 车速 | 0.02 m/s | — | — |
| 雷达铰接角 | 0.5°（或 3.5°） | +0.3° | 10 Hz，相位随机；时延 \(U(0.1,0.4)\) s；只给到达时刻，晚于最后一个采样到达的帧丢弃；不带挂时没有 |

试验场记录 50 Hz，量产 20 Hz。一致性检查：(1) 线性真值与使用其线性化刚度的 docs/1 §6 (K27) 模型相比，\(r_1\)、\(\phi\)
相对 RMS 误差 < 1%（`testTruthVehicleMatchesK27WhenLinear`）；(2) 恢复三轴组后，含 (S13b) 的 (K27) 模型
误差 < 1%，单轴 (K27) 模型 > 3%（`testTriAxleGroupNeedsGroupTerm`）。

### 10.5 "真值刚度"的定义

误差的参照值是**静态载荷、直线行驶处的线性化**：每轴 \(\sum c_\alpha(F_z)F_z\)，前轴再经 (B3)；轴组回转半径由
轴的布置算出（半挂车 \(\lambda_{2r}=1.0696\) m）。轮胎非线性且有滞后时，对某组工况拟合最好的 docs/1 §6 (K27) 模型刚度
并不严格等于它，所以完整真值上的残余误差有一部分属于定义差异。

---

## 11. 代码实现

### 11.1 推荐方案（库）

| 文件 | 内容 | 章节 |
|---|---|---|
| `include/truck_model/stiffness_direct_calibration.hpp`、`src/stiffness_direct_calibration.cpp` | `DirectCalibrationConfig`、`OutputErrorProblem`（引导段零偏、开环仿真、误差与准则）、`calibrateCorneringStiffnessDirect`（PSO、Levenberg–Marquardt 精修、不确定度、残差、分段诊断） | 6 |
| `include/truck_model/particle_swarm.hpp`、`src/particle_swarm.cpp` | `particleSwarm`：收缩因子、环形拓扑、停滞判据（相对或绝对） | 6.6 |
| `include/truck_model/stiffness_data.hpp`、`src/stiffness_data.cpp` | `LateralSample`、`LidarPacket`、`IdentificationSegment` 与数据校验 | 1.2 |
| `include/truck_model/stiffness_model.hpp`、`src/stiffness_model.cpp` | 轴荷 (S6)、坐标映射 (S12)、雅可比 (S17)、等效轴距 (S14)、临界车速 (S15)、先验 (B1)–(B5) | 3、4、附录 B.1 |
| `include/truck_model/articulated_vehicle.hpp`、`src/articulated_vehicle.cpp` | `Parameters` 的 `tractorRearGroupRadius`、`semitrailerGroupRadius`；`buildDynamicModel` 的 (S13b) | 3.4 |
| `include/truck_model/linear_discretization.hpp`、`src/linear_discretization.cpp`、`include/truck_model/matrix_exponential.hpp` | 零阶保持离散化 (S26)、矩阵指数 | 6.3 |
| `include/truck_model/deterministic_random.hpp`、`include/truck_model/dense_linear_algebra.hpp` | xoshiro256\*\* 随机数；Cholesky 分解与求逆（(S34)） | 6.6、6.7 |

### 11.2 在线辨识与高精度流水线（库）

| 文件 | 内容 | 章节 |
|---|---|---|
| `include/truck_model/online_stiffness_identifier.hpp`、`src/online_stiffness_identifier.cpp` | `OnlineStiffnessIdentifier`（混合方案的兜底，也可单独使用）：带挂 / 不带挂切换、总质量估计 (S40b)、构型记忆 (S40a)、回归融合、窗口求解、限幅发布；`defaultOnlinePrediction` | 9 |
| `include/truck_model/tractor_prediction_error.hpp`、`src/tractor_prediction_error.cpp` | `TractorPredictionErrorProblem`：不带挂的窗口预测误差准则 | 9.4 |
| `include/truck_model/periodic_direct_identifier.hpp`、`src/periodic_direct_identifier.cpp` | `PeriodicDirectIdentifier`：第 6 章方案的在线周期批处理，混合方案（推荐的在线方案）中优先发布的一方（直行起始分段、按构型批处理、起点值与质量估计；结果门限 `PeriodicDirectConfig::maximumAccelerometerResidual`、`maximumRelativeStd`，被挡下的批计入 `PeriodicDirectStatus::gatedBatches`、结果留在 `lastResult`）。库中没有混合类：第 9.11 节的规则由调用方组合本类与 `OnlineStiffnessIdentifier` | 9.10、9.11 |
| `include/truck_model/tractor_direct_calibration.hpp`、`src/tractor_direct_calibration.cpp` | `TractorOutputErrorProblem`、`calibrateTractorStiffnessDirect`：不带挂的 PSO 方案 | 9.10 |
| `articulated_vehicle.hpp`、`stiffness_model.hpp` 中的不带挂函数 | `buildTractorModel` (S37b)、`tractorOnlyAxleLoads` (S37a)、`tractorOnlyEquivalentWheelbase` (S37c)、`buildTractorOnlyPrior`、`priorSlipPerLateralAcceleration` | 9.2、9.6 |
| `include/truck_model/steady_state_gradient.hpp`、`src/steady_state_gradient.cpp` | `SteadyStateGradientEstimator`：门控、遗忘最小二乘、加速度计标定；`setWheelbases` 供不带挂使用 | 附录 B.2、9.3 |
| `include/truck_model/stiffness_identification.hpp`、`src/stiffness_identification.cpp` | `PredictionErrorProblem`、`MultiStepProblem`、`fisherScoring`、`calibrateCorneringStiffness` | 附录 B.3–B.6 |
| `include/truck_model/online_stiffness_adapter.hpp`、`src/online_stiffness_adapter.cpp` | `OnlineCorneringStiffnessAdapter`：从离线标定出发、调用方录入载荷的在线层（带挂、载荷不变时，若以先验坐标与协方差构造、`windowEnabled = true`、`gradient`/`prediction`/`lidarDelay` 与辨识器相同，则与在线辨识器逐位相同；适配器默认 `windowEnabled = false`、`prediction` 为试验场默认值） | 9.1 |

### 11.3 依赖

推荐方案只依赖 C++17 标准库与第 11.1 节的文件：`articulated_vehicle.hpp` 的 `buildDynamicModel`（(K27) 与 (S13b)）与 `Parameters::validationError`；
`linear_discretization.hpp` 的零阶保持离散化 `discretizeZeroOrderHold`（内部调用 `matrixExponential`）；`particle_swarm.hpp` 的通用 PSO `particleSwarm`
（随机数 `DeterministicRandom`，`deterministic_random.hpp`）；`stiffness_model.hpp` 的 `staticAxleLoads`（搜索盒 (S32)）、`withStiffness`、
`coordinatesFromStiffness`、`slipPerLateralAcceleration`（(S35)）；`stiffness_data.hpp` 的 `segmentValidationError`；`dense_linear_algebra.hpp` 的
`choleskyFactor`、`choleskySolve`、`choleskyInverse`（(S33a)(S34)）。不依赖高精度流水线的代码。
矩阵指数 `matrixExponential`（`matrix_exponential.hpp`）用 Taylor 级数 + 缩放平方：先除以 \(2^s\) 使行和范数 ≤ 0.5，Taylor 展开到新增项的最大元素
< \(10^{-15}\)，再平方 \(s\) 次。不使用任何其他估计器（包括铰接角融合滤波器）的输出；不用 `<random>` 的分布，随机序列跨工具链相同；结果在同一工具链上逐位可复现，跨工具链可能因数学库末位差异而分叉（第 6.6 节）。

### 11.4 研究与比选工具

| 文件 | 内容 | 章节 |
|---|---|---|
| `examples/stiffness_study/truth_vehicle.*` | 真值车 (S41)–(S44)；半挂车轴组为空即不带挂的牵引车 | 10、9.2 |
| `examples/stiffness_study/manoeuvres.*`、`sensor_model.*` | 工况库、传感器模型（不带挂时无雷达） | 7.1、10.4 |
| `examples/stiffness_study/campaign.*` | 试验场 / 验证数据、线性真值、2 s 预测误差评估（\(m_2=0\) 时用 (S37b)） | 8 |
| `examples/stiffness_study/online_switching.*` | 挂接切换场景：不带挂 → 18 t → 不带挂 → 30 t，总质量估计模型；三种在线方案的对比：在线辨识器、带门限的 PSO 批处理与混合方案（`PeriodicAndHybrid`：两个库类按第 9.11 节的规则组合），以及每一批的残差、1σ、误差与门限结论（`truck_stiffness_schemes --online`） | 9.9–9.11 |
| `examples/stiffness_study/study_main.cpp` | `truck_stiffness_study`：第 8.1、8.3、8.4、8.6 节与第 9 章（第 9.10、9.11 节除外）的数据与图 | 8、9 |
| `examples/stiffness_study/schemes.hpp`、`scheme_*.cpp` | `truck_stiffness_schemes`：附录 C 各方案的参考实现与比选（`--linear`、`--sensitivity`、`--direct`）；`--online` 为第 9.10、9.11 节的在线对比 | 8.2、9.10、附录 C |
| `examples/stiffness_study/svg_plot.*` | 无依赖的折线 / 散点 / 柱状图 | 8 |
| `tests/test_stiffness_estimation.cpp` | 32 项测试 | 全文 |

### 11.5 测试

| 测试 | 验证内容 |
|---|---|
| `testDirectCalibrationRecoversExactModel` | 第 6 章：线性真值上恢复三刚度（≤2%、≤2%、≤4%）；用的是已知时延（结果的 `lidarDelay` 等于配置值、`lidarDelayStd` 为 0）；引导段零偏、加速度计比例；残差约为 1、统计标准差可用；分段诊断；引导段短于时延上界时拒绝 |
| `testAxleLoadsBalance` | (S6) 三轴载荷之和等于总重 |
| `testCoordinateRoundTripAndJacobian` | (S12) 往返一致，(S17) 与中心差分一致 |
| `testSteadyStateRelationsMatchK27` | (S10)(S11)(S14) 与 docs/1 §6 (K27) 模型的稳态解一致，含轴组项 |
| `testCriticalSpeedFromUndersteerGradient` | (S15)：17.55 m/s 且 \(\det A_p\) 在此变号 |
| `testSteadyStateNullDirection` | (S16) |
| `testPriorMatchesHandComputation` | (B1)–(B5) |
| `testTruthVehicleMatchesK27WhenLinear`、`testTriAxleGroupNeedsGroupTerm` | 第 10.4 节一致性检查 |
| `testSensorModelTiming` | 第 10.4 节传感器时序 |
| `testGradientRegressionRecoversGradients` | 附录 B.2 |
| `testInnovationCostEqualsBatchLeastSquares` | (B30)，相对精度 \(10^{-9}\) |
| `testPredictionErrorRecoversExactModel` | 附录 B.3（单个种子，线性真值上恢复刚度，归一化新息平方和约为 1） |
| `testMultiStepRecoversExactModel` | 附录 B.5 |
| `testDirectRefinementFinishesDescent` | (S33a)：时延作第 4 维搜索（`estimateLidarDelay = true`），只跑 8 粒子 × 12 代的 PSO 后，精修至少接受一步且使 \(\mathcal J\) 下降 1 以上；三刚度 ≤2%、≤2%、≤4%，估出的时延在 0.25 s ± 30 ms 内 |
| `testDirectCalibrationRejectsUnstableCandidates` | 第 6.3 节：车速高于候选刚度的临界车速（\(\det A_p\le0\)）时判为不可行，稳定的真值刚度可行 |
| `testStandaloneIdentifierMatchesLibrary` | 附录 D：独立类在完整真值车（含三轴组）数据上的准则值、估计值、PSO 路径与库一致 |
| `testParticleSwarmFindsGlobalMinimum` | 第 6.6 节（及附录 B.4.2）：环形拓扑越过欺骗性局部极小 |
| `testSwarmAbsoluteStallIgnoresCostConstants` | 第 6.6 节：代价含大常数时相对停滞判据过早停止，绝对判据继续到改进确实很小 |
| `testFisherScoringFitsExponential` | (B33)–(B36b) |
| `testOnlineAdapterConvergesWithinLimits` | 第 9.3、9.5 节：瞬态段不发布、步长限幅、梯度收敛 |
| `testTractorModelMatchesLinearTruth` | (S37a)(S37b)：不带挂轴荷之和为 \(m_1g\)、先验坐标自洽，线性真值车与 (S37b) 的相对 RMS 差 < 1%（\(r_1\)）、< 2%（\(v_{y1}\)） |
| `testTractorPredictionErrorRecoversExactModel` | 第 9.4 节：不带挂的窗口准则从偏 15% 的起点恢复 \(C_{1f},C_{1r}\)（≤2%），归一化新息约为 1 |
| `testOnlineIdentifierMatchesAdapterWhenCoupled` | 第 9.1 节：带挂、载荷不变，适配器以先验（`buildStiffnessPrior`）构造、`windowEnabled = true`、`gradient`/`prediction`/`lidarDelay` 取辨识器的值时，两者每次轮询的发布逐位相同（覆盖发布与窗口求解） |
| `testOnlineIdentifierTractorAlone` | 第 9.9 节：不带挂 20 min、从先验出发，\(C_{1f},C_{1r}\) ≤5%，2 s 横向预测 ≤ 真值刚度的 1.25 倍 |
| `testOnlineIdentifierRemembersAcrossCoupling` | 第 9.6 节：挂接从先验起 \(C_{2r}\)；总质量估计被应用；带挂 20 min 后三刚度 ≤8%、预测 ≤1.3 倍；摘挂后按记忆重启（相对差 ≤ \(10^{-12}\)）；记忆跨重新构造保留 |
| `testTractorDirectCalibrationRecoversExactModel` | 第 9.10 节：不带挂的 PSO 方案在线性真值上恢复 \(C_{1f},C_{1r}\)（≤2%）、加速度计比例与零偏，残差约为 1 |
| `testPeriodicDirectIdentifierRunsBatches` | 第 9.10 节：周期批处理先发布先验，按直行起始分段（各段引导段均值离共同零偏 ≤ 0.3°、0.3°/s），攒够数据后批处理，默认门限下有批发布（平路，\(C_{1f},C_{1r}\) ≤6%），挂接时清空并从先验起半挂车 |
| `testStandaloneFoundationMatchesLibrary` | 附录 D：独立头文件的公共基础与库的对应函数一致（相对差 ≤ \(10^{-12}\)）：轴荷 (S6)(S37a)、先验 (B1)–(B5) 与 \(D_{i,\rm A}\)、坐标 (S12) 与雅可比 (S17)、等效轴距 (S14)(S37c)、4 个车速下的 (S37b) 与 (K27)；先验默认值相同；附录 E 的 `PeriodicPsoConfig` 默认值（含 `direct` 的全部字段与两个门限）与库的 `PeriodicDirectConfig` 相同 |
| `testStandaloneTractorModeMatchesLibrary` | 附录 D、第 9.10.1 节：独立类的不带挂模式与 `calibrateTractorStiffnessDirect` 一致：准则相对差 ≤ \(10^{-12}\)，刚度与 \(\mathcal J\) ≤ \(10^{-9}\)，评估次数、PSO 代数与精修步数相同 |
| `testStandalonePeriodicMatchesLibrary` | 附录 E、第 9.10 节：`csi::PeriodicPsoIdentifier` 经 `poll()` 与 `PeriodicDirectIdentifier` 在同一输入（完整真值车上的试验场工况：不带挂—带挂（总质量估计，100 s 起装卸 +30%）—不带挂—再挂接）下每个周期的发布（有无、时刻、构型、来源，刚度相对差 ≤ \(10^{-9}\)）与各阶段末的状态（计数、段、\(m_2\) 相同；最近结果 ≤ \(10^{-9}\)，1σ ≤ \(10^{-6}\)）一致；默认门限（每批都被挡下）与放宽的门限（\(\rho_a\le1.27\)、1σ ≤ 3.4%）各一遍，覆盖被挡下与发布的批、起点值、质量迁移与装卸 |
| `testStandaloneOnlineMatchesLibrary` | 附录 F：`csi::OnlineStiffnessIdentifier` 经 `poll()` 与经异步接口（`takeJob`/`runJob`/`handBack`/`publish`）的每次发布与各阶段末的状态都与库的在线辨识器一致，`poll()` 路径的记忆也一致（断言相对 \(10^{-9}\)，实测差为 0）：第 9.9 节的切换场景缩短为 1/4，含不可解的窗口、换载、构型切换与记忆导入；默认配置相同 |

上表 32 项测试编译为 CTest 目标 `truck_stiffness_tests`（需要 CMake 选项 `TRUCK_MODEL_BUILD_STIFFNESS_STUDY`，默认 ON；包含路径另加 `standalone` 目录，供比较独立实现）。CTest 共 7 个目标：
`truck_model_tests`（原有模型测试）；四个独立实现的自测程序 `truck_standalone_identifier_tests`（附录 D）、`truck_standalone_pso_tests`（附录 E，PSO 周期批处理）、
`truck_standalone_online_tests`（附录 F）与 `truck_standalone_hybrid_tests`（附录 E，混合方案），不需要 `TRUCK_MODEL_BUILD_STIFFNESS_STUDY`，各自只编译自测程序与它包含的
`standalone/` 头文件、不链接其他库（后三个链接线程库），编译选项为 `-Wall -Wextra -Wpedantic`（MSVC 为 `/W4 /permissive-`）；`truck_stiffness_tests`；
`truck_mpc_demo_tests`（需要 `TRUCK_MODEL_BUILD_DEMO`，默认 ON）。

### 11.6 独立实现（附录 D、E、F）

| 文件 | 内容 | 章节 |
|---|---|---|
| `standalone/cornering_stiffness_identifier.hpp` | 单文件类 `csi::CorneringStiffnessIdentifier`：推荐方案（带挂三参数）与不带挂两参数方案的完整实现；在线层的公共基础（不带挂轴荷与模型、轮胎数据先验、刚度坐标、等效轴距）与 `csi::detail` 的通用数值工具（xoshiro256\*\*、矩阵指数、Cholesky、PSO）；只依赖 C++17 标准库，函数单出口、不抛异常 | 6、9.10.1、附录 D |
| `standalone/cornering_stiffness_identifier_test.cpp` | 自测：(K27) 与 docs/1 原式逐元素一致、(K27) 仿真数据上恢复已知刚度、非法输入的报告 | 附录 D.3 |
| `standalone/periodic_pso_identifier.hpp` | `csi::PeriodicPsoIdentifier`：第 9.10 节 PSO 周期批处理的独立实现（同步使用时与库一致），结果门限、异步批处理接口（`takeJob`、`runJob`、`handBack`、`publish`）、代次与拒收计数；只依赖 C++17 标准库与 `cornering_stiffness_identifier.hpp`，函数单出口、不抛异常 | 9.10、附录 E |
| `standalone/periodic_pso_identifier_test.cpp` | 自测（46 项检查）：不带挂—带挂（总质量估计）—不带挂的仿真上分段与批处理、门限（横坡与信息不足的批被挡下）、起点值与记忆、质量估计与装卸、异步结果与同步逐位相同、过时结果被丢弃、非法输入被拒收并计数 | 附录 E.3 |
| `standalone/online_hybrid_identifier.hpp` | `csi::HybridOnlineIdentifier`：第 9.11 节的混合方案（PSO 优先、在线辨识器兜底），两个成员的异步接口、记忆的导出与导入；只依赖 C++17 标准库与 `periodic_pso_identifier.hpp`、`online_stiffness_identifier.hpp`，函数单出口、不抛异常 | 9.11、附录 E |
| `standalone/online_hybrid_identifier_test.cpp` | 自测（17 项检查）：平路上的交接规则（在线辨识器直到第一个通过门限的批，带挂的头两批被挡下）、构型切换回到在线辨识器、横坡上全部由在线辨识器发布、异步结果与同步逐位相同、记忆导入、非法输入被拒收并计数 | 附录 E.3 |
| `standalone/online_stiffness_identifier.hpp` | `csi::OnlineStiffnessIdentifier`：第 9 章在线辨识器的独立实现（同步使用时与库逐位相同），另有异步窗口求解接口（`takeJob`、`runJob`、`handBack`、`publish`）、记忆的导出、导入与校验、拒收计数；只依赖 C++17 标准库与 `cornering_stiffness_identifier.hpp`，函数单出口、不抛异常 | 9、附录 F |
| `standalone/online_stiffness_identifier_test.cpp` | 自测（31 项检查）：不带挂—带挂（总质量估计）—不带挂—带挂（更重）的仿真上从先验收敛、步长限幅、记忆迁移与导入、异步结果与同步逐位相同、过时结果被丢弃、非法输入被拒收并计数 | 附录 F.3 |

---

## 12. 移植清单

本文自含：目标环境只有本文时，按第 12.1 节用附录 D、E、F 的单文件代码迁移（推荐）；能拿到本仓库时也可按第 12.2 节移植库代码。
附录中的代码与仓库文件逐字相同（文档检查脚本逐字比对），自测程序只依赖 C++17 标准库，不需要真值车。在线辨识优先用 PSO 周期批处理，
在线辨识器作兜底（第 9.11 节的混合方案）。

### 12.1 只凭本文迁移（推荐）

| 步 | 内容 | 依据 | 验收 |
|---|---|---|---|
| 1 | 从附录 D.5、D.6 取出 `cornering_stiffness_identifier.hpp` 与自测程序，以 C++17 编译运行 | 附录 D.3、D.4 | 输出 "All standalone identifier checks passed." 并返回 0（同一工具链上结果逐位复现，换编译器时以各项判据为准） |
| 2 | 数据适配：量产信号 → `csi::Sample`、`csi::LidarPacket`（按字段名赋值，字段顺序与库的结构不同）；单位、符号、时间基准与极性自检见第 1.2 节，时间戳规整、通道对齐、切段与雷达野值见第 7.2 节，雷达时延的配置见附录 D.4 | 第 1.2、7.2 节 | 极性自检通过；`validationError()` 为空 |
| 3 | 车辆参数：质量、质心、铰接点、轴组回转半径与转动惯量按第 7.2 节测定；多轴组必须填回转半径（漏填 \(\lambda_{2r}\) 使 \(C_{2r}\) 偏约 +67%） | 第 3.4、7.2 节 | 静轴荷与称重一致（称重精度内） |
| 4 | 离线标定（建议，给在线层更好的起点与传感器标定）：试验场按第 7.1 节采集，`identify()` 求三刚度、零偏与加速度计比例、零偏。交给在线层：\(\hat c_a,\hat b_a\) 与时延填入混合方案的 `identifier` 配置（附录 F.4 第 3 步）；三刚度按第 12.2 节第 7 步换算成带挂记忆条目，作为构造函数的 `memory` 传入（附录 F.4 第 7 步；半挂车仍从先验起步，除非 `rememberSemitrailer` 为 true）；PSO 批处理不用离线的刚度与 \(\hat c_a,\hat b_a\)，每批自己估计（附录 E.4 第 2 步） | 第 6、7 章，附录 D | 第 7.5 节第 1–8 条 |
| 5 | 在线（默认，PSO 优先）：从附录 E 取出 PSO 周期批处理 `periodic_pso_identifier.hpp`、混合方案 `online_hybrid_identifier.hpp` 与两个自测程序，与附录 D.5、F.5 的头文件放在同一目录（混合方案包含在线辨识器）；批处理与窗口求解用异步接口放到控制任务之外（附录 E.2 的调用顺序）；结果门限先用默认值（第 9.10 节第 5 条），再按附录 E.4 第 5 步在目标车的平路数据上整定 | 第 9.10、9.11 节，附录 E | 两个自测程序分别输出 "All periodic PSO identifier checks passed." 与 "All hybrid identifier checks passed." 并返回 0 |
| 6 | 在线辨识器（混合方案的兜底，也可单独使用）：附录 F 的 `online_stiffness_identifier.hpp`（第 5 步已用到）与自测程序；单独使用时窗口求解用异步接口；上电导入、下电导出记忆（混合方案经 `memory()`、`importMemory()` 转给它） | 第 9.1–9.8 节，附录 F | 自测输出 "All online identifier checks passed." 并返回 0 |
| 7 | 接入：每个控制周期按附录 E.2 的顺序调用混合方案：送入挂接状态（去抖后）、总质量估计、样本与雷达包，交出批处理与窗口任务、交回已算完的结果，`publish(now)` 有发布时用 `update->stiffness` 与 `vehicle()` 按构型重建 MPC 的模型（带挂 (K27)，不带挂 (S37b)）；下电前保存 `memory()`（接入示例见附录 E.4 第 9 步） | 第 9.8、9.11 节，附录 E.4、F.4 | 回放实车日志：`source` 为 `identifier` 的相邻两次发布单轴相对步长 ≤ `maximumRelativeStep`（后一次是构造、构型切换、应用质量估计或导入记忆之后的首次发布时除外；交接与 PSO 的发布没有步长限幅）；门限通过情况（`pso().status()` 的 `gatedBatches` 与 `lastResult`）、交接时刻与 2 s 预测（第 7.5 节第 4 条）合理；没有 RTK-GNSS/INS 基准时，以 `vehicle()`、当前构型与 `config.pso.direct` 构造附录 D 的类，在同一组平路留出段上比较 `CorneringStiffnessIdentifier::criterion(留出段, 刚度, lidarDelay)`：交接后发布的刚度（`status().stiffness`）的 \(\mathcal J\) 不大于同一时刻在线辨识器的刚度（`identifier().status().stiffness`）的 \(\mathcal J\)；有横坡的路段批被挡下：交接之前的发布来自在线辨识器（`source` 为 `identifier`），交接之后不换回，发布值停在最近一次通过门限的结果 |

### 12.2 移植库代码（能拿到本仓库时）

离线标定也可直接用附录 D 的单文件类（步骤见附录 D.4）；在线辨识或高精度流水线按下表移植库文件（需要第 11.1、11.2 节的库文件）。

| 步 | 动作 | 验收 |
|---|---|---|
| 1 | 复制第 11.1 节的库文件（在线辨识或高精度流水线另加第 11.2 节的库文件），加入目标工程的构建 | 编译通过，无新警告 |
| 2 | 若目标工程有自己的 docs/1 §6 (K27) 实现，按 (S13b) 在 \(K_e\)（docs/1 §5.2 (K18)）的 \((2,2)\)、\((3,3)\) 元分别加入 \(-C_{1r}\lambda_{1r}^2/U\)、\(-C_{2r}\lambda_{2r}^2/U\)，再按 (K24) 左乘 \(M_e^{-1}\)；不能直接加到 \(A_p\) 的对角元上 | 回转半径为 0 时矩阵与原实现逐位一致；回转半径非 0 时 \(A_p,\boldsymbol B_p\) 与 `buildDynamicModel` 的相对差在 \(10^{-12}\) 量级以内。不一致时先把两个回转半径都设为 0 比较：此时一致，说明差别只来自 (S13b)。缺 (S13b) 时，对方减本库 \(=M_e^{-1}\operatorname{diag}(0,C_{1r}\lambda_{1r}^2/U,C_{2r}\lambda_{2r}^2/U)\)，出现在 \(A_p\) 前三行的 \(r_1\)、\(r_2\) 两列（\(\lambda_{1r}=0\) 时只有 \(r_2\) 列），并不集中在对角元 |
| 3 | 数据适配：日志 → `LateralSample`/`LidarPacket`（按字段名赋值，单位与符号见第 1.2 节），按工况切段，每段从直行开始。SI 单位；左为正；\(\phi=\theta_1-\theta_2\)；转角为方向盘转角除以名义传动比（不是实测车轮转角，第 1.1 节）；雷达 `arrivalTime` 用接收时刻，`lidarDelay` 取规格的平均时延（数据包带扫描时刻时把扫描时刻填入 `arrivalTime`、`lidarDelay` 取 0）；`maximumLidarDelay` 不小于真实时延的最大值且小于 `leadIn` | `segmentValidationError` 与 `DirectCalibrationConfig::validationError()` 都返回空；引导段窗口 \([t_{0,s}+\tau_{\max},t_{0,s}+T_L]\) 内有雷达帧（所有段都没有时抛异常） |
| 4 | 移植单元测试 `testDirectCalibrationRecoversExactModel`（需要 `examples/stiffness_study` 的真值车与传感器模型）并运行；没有真值车时，按附录 D.3 的做法用 RK4 积分 (K27) 生成数据自建同类测试，或在同一批数据上与附录 D 的独立类比较（附录 D 的自测程序只检验独立类本身，不检验移植的库） | 通过；与独立类比较时准则相对差 ≤ \(10^{-12}\)、三刚度相对差 ≤ \(10^{-9}\)、PSO 代数与评估次数相同 |
| 5 | 按第 7 章采集试验场数据，调用 `calibrateCorneringStiffnessDirect` | 第 7.5 节第 1–3、5–8 条 |
| 6 | 用留出数据验证 2 s 开环预测：实车按第 7.5 节第 4 条（从零状态开环仿真留出段、比较 \(\rho_c\)；有 RTK-GNSS/INS 基准时再算 2 s 预测）；第 8.3 节的定义需要真值状态，只用于仿真 | 第 7.5 节第 4 条 |
| 7 | 保存标定结果：刚度、时延、\(\hat c_a,\hat b_a\)、零偏、标定时的轴荷。在线层：`OnlineCorneringStiffnessAdapter` 直接用 `coordinates` 与 `coordinateCovariance` 构造；`OnlineStiffnessIdentifier` 则用 `OnlineIdentifierMemory` 的带挂条目（`valid` 为 true，`loads` 为标定时的轴荷，`slip` 为 \(D_i=(K_{\rm us}+\ell,\ \ell,\ \ell-K_{\rm ar})\)，`variance` 为 \(D_i^2\) 乘 `relativeStd` 对应分量的平方，即 (S35) 的对角元），半挂车仍从先验起步，除非 `rememberSemitrailer = true`（第 9.6 节）。两者都把 \(\hat c_a,\hat b_a\) 填入 `gradient.accelerometerScale`、`gradient.accelerometerBias`、`prediction.accelerometerScale`、`prediction.initialOffsets[2]`，时延填入 `lidarDelay` | — |
| 8 | 在线辨识：目标工程实现 (S37b) 的不带挂模型；构造 `OnlineStiffnessIdentifier`（上电时传入上次保存的 `memory()`），每周期 `setConfiguration`、`setTotalMass`、`addSample`/`addLidar`/`poll`，有更新时按构型重建模型，下电前保存 `memory()`（第 9.8 节） | 移植第 11.5 节的三项在线辨识测试（`testOnlineIdentifierMatchesAdapterWhenCoupled`、`testOnlineIdentifierTractorAlone`、`testOnlineIdentifierRemembersAcrossCoupling`）并通过；回放：相邻两次发布的单轴相对步长 ≤ 5%（`restarted` 为 true 的更新除外）；辨识器默认开启窗口求解（`windowEnabled`），激励足够的路段在窗口被接受时也会发布，只有关闭窗口求解时瞬态段才不发布（启动、切换后的首次发布除外） |
| 8a | PSO 周期批处理：`PeriodicDirectIdentifier`（第 9.10 节），`yawRateReference` 填静止陀螺零偏，名义车辆带正的 `c1f`、`c1r`、`c2r`、`vx` 占位值；结果门限 `maximumAccelerometerResidual`（默认 1.2）、`maximumRelativeStd`（默认 0.013）先用默认值，再按附录 E.4 第 5 步在目标车的平路数据上整定，被挡下的批计入 `status().gatedBatches`、结果留在 `status().lastResult`；批处理放到控制任务之外（库在 `poll()` 内同步运行，单次 2–19 s，类整体放在单独的任务中）；与在线辨识器按第 9.11 节的规则组合（库中没有混合类，规则由调用方实现，或用附录 E 的独立类） | 移植 `testTractorDirectCalibrationRecoversExactModel`、`testPeriodicDirectIdentifierRunsBatches` 并通过；回放：平路的批通过门限，有横坡的批被 \(\rho_a\) 门限挡下 |
| 9 | （可选）高精度流水线：`calibrateCorneringStiffness`（附录 B），同一批数据 | `multiStepApplied` 为 true；第 7.5 节第 3–5 条（统计不确定度取 (B43) 映射得到的 `stiffnessCovariance`；流水线默认估计时延，第 5 条的时延范围适用）；移植后的单元测试判据见附录 B.6 末 |

---

## 13. 改动清单

### 13.1 本次修订：迁移完备性（全文校核、独立在线代码、PSO 优先）

目标：另一台机器上只凭本文就能迁移全部内容（离线标定与在线辨识）。

1. **全文校核**：逐节对照代码与运行输出复核，改正约 110 处，类别：过时的数值与耗时；舍入；结果的出处（哪个工具、哪次运行、哪组配置）；错误的表述
   （例如 (S13b) 进入模型的位置、转角的定义）；测试的描述；推荐方案改为已知时延后残留的时延搜索表述；在线辨识器与 PSO 批处理缺失的规格（调度、接受与发布规则、
   记忆格式、故障处理）；单位、符号与引用。
2. **复核的数值**（例）：全部实测车速加 0.05 m/s 时 \(C_{1r}\) +0.20%（约 3.6σ）、\(C_{2r}\) −0.20%（不显著）；本研究数据共 46 个车速档；线性真值误差 RMS 0.17%
   （按一阶保持处理为 0.18%）（以上第 6.3 节）；在线辨识器处理 1200 s 带挂数据约 2.5 s（第 9.10 节）。
3. **独立代码**（只依赖 C++17 标准库，函数单出口、不抛异常，自测不需要真值车）：附录 D 的离线类扩展了不带挂两参数模式，并公开在线层所用的公共基础（附录 D 更新）；
   新增 PSO 周期批处理 `csi::PeriodicPsoIdentifier`（结果门限、异步批处理接口）与混合方案 `csi::HybridOnlineIdentifier`（附录 E），在线辨识器 `csi::OnlineStiffnessIdentifier`
   （异步窗口求解接口、记忆的导出导入与校验，附录 F）。附录中的代码与仓库文件逐字相同。
4. **在线辨识改为 PSO 优先**：第 9.10 节的 PSO 周期批处理改为推荐的在线方案中优先发布的一方并增加两道结果门限（门限按逐批结果选定），
   新增第 9.11 节的混合方案（PSO 优先、在线辨识器兜底），即推荐的在线方案；
   第 0、9、11、12 章与附录 C.16 相应更新。
5. **库**：`PeriodicDirectConfig` 增加结果门限 `maximumAccelerometerResidual`（默认 1.2）与 `maximumRelativeStd`（默认 0.013），`PeriodicDirectStatus` 增加 `gatedBatches`；
   被挡下的批不发布、不记忆。其余接口与数值不变。
6. **研究工具**：`truck_stiffness_schemes --online` 增加混合方案与逐批表（每一批的残差、1σ、误差与门限结论），对比图增加混合方案的曲线。
7. **测试**：新增 `testStandaloneFoundationMatchesLibrary`、`testStandaloneTractorModeMatchesLibrary`、`testStandalonePeriodicMatchesLibrary`、`testStandaloneOnlineMatchesLibrary`
   （共 32 项）；新增 CTest 目标 `truck_standalone_pso_tests`、`truck_standalone_online_tests`、`truck_standalone_hybrid_tests`，CTest 共 7 个目标：`truck_model_tests`、
   `truck_standalone_identifier_tests`、`truck_standalone_pso_tests`、`truck_standalone_online_tests`、`truck_standalone_hybrid_tests`、`truck_stiffness_tests`、`truck_mpc_demo_tests`。
8. **文件与复现**：第 13.7 节的文件表与第 13.8 节的复现命令按新增的文件与目标更新。

### 13.2 上一次修订：推荐方案的搜索空间改为三维

1. **方案**：第 6 章的推荐方案不再搜索雷达平均时延，\(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r},\ln C_{2r}]\)；雷达按已知的平均时延（`lidarDelay`，
   雷达规格值；数据包带扫描时刻时为 0）对齐。时延作第 4 维一并搜索保留为可选项（`estimateLidarDelay`，默认 false）。
2. **库与独立类**：`DirectCalibrationConfig::estimateLidarDelay` 与附录 D 的 `csi::Config::estimateLidarDelay` 默认改为 false；不带挂的 PSO 方案本来就不搜时延。
3. **比选工具**：`--direct` 的时延变体改为"时延作第 4 维搜索"；`--direct --sensitivity` 增加时延设错的三种情形（0、0.15、0.35 s，真值均值 0.25 s）。
4. **数值**：第 0、6–9 章与附录 C、D 中精简方案的数值按新默认重算（完整真值 RMS 4.45% → 4.42%，线性真值 0.16% → 0.17%，耗时 22.0 s → 17.6 s），
   其余方案不变。
5. **测试**：精简方案测试检查所用的是已知时延；精修测试改用可选的时延搜索并检查估出的时延，保留该路径的覆盖；独立类自测检查所用时延。

### 13.3 更早的修订：在线辨识（带挂与不带挂切换）

1. **需求**：量产车上同一台牵引车会带挂（三轴）、不带挂（两轴）、换挂和变载，只能拿到总质量估计和牵引车标称质量，不做离线标定。
   原第 9 章的在线层要以离线标定为起点、由调用方录入载荷，也不支持不带挂。
2. **分析**（第 9.2、9.7 节）：真值刚度随挂接状态与载荷的变化（不带挂 \(C_{1r}\) −67%）；以错误的半挂车质量、质心、惯量辨识的影响；
   沿用标定值不重新辨识的预测误差。
3. **库**（新增，原有接口与数值不变）：`OnlineStiffnessIdentifier`（构型切换、总质量估计 (S40b)、构型记忆与跨上电记忆 (S40a)、
   `defaultOnlinePrediction`）；`TractorPredictionErrorProblem`；`buildTractorModel` (S37b)、`tractorOnlyAxleLoads` (S37a)、
   `tractorOnlyEquivalentWheelbase` (S37c)、`buildTractorOnlyPrior`、`priorSlipPerLateralAcceleration`；`SteadyStateGradientEstimator::setWheelbases`。
4. **真值仿真与研究工具**：真值车支持不带挂（半挂车轴组为空），不带挂时无雷达，2 s 预测误差支持 (S37b)；新增挂接切换场景 `online_switching.*`；
   研究工具新增在线回放变体（无离线标定、关闭窗口求解、质量估计偏差）、挂接状态真值表、错误参数辨识表与切换场景图。
5. **PSO 方案作在线批处理（对照）**：`PeriodicDirectIdentifier`（直行起始分段、按构型周期批处理、起点值与质量估计）；不带挂的 PSO 方案
   `calibrateTractorStiffnessDirect`；`truck_stiffness_schemes --online` 在挂接切换场景上对比两种在线方案（有横坡与平路，第 9.10 节）。
6. **测试**：新增 7 项（共 28 项）：不带挂模型与线性真值、不带挂窗口准则、带挂时与在线适配器逐位相同、不带挂在线收敛、挂接切换与记忆、
   不带挂 PSO 方案、周期批处理。
7. **文档**：第 9 章重写为在线辨识（9.2 不带挂模型、9.6 挂接与换载、9.7 参数误差、9.9 结果、9.10 与 PSO 批处理的对比）；第 0、1、11、12 章与附录 A.11、D 相应更新。

### 13.4 更早的修订：校核问题修正与独立实现

1. **流水线（库）**：`fisherScoring` 的有限差分不再计入在两次评估间改变了更新次序的量测槽（`PredictionErrorEvaluation::slotOrder`，附录 B.3.4）。
   \(\bar\tau\) 方向的信息不再偏大：第 5.2 节的最小特征值由 718 改为 594，\(\sigma_{\bar\tau}\) 由 0.0037 s 改为 0.0041 s；流水线与沿用其时延的方案重新计算，
   变化在第二位小数（例如 P11 最差误差 6.23% → 6.24%、线性真值 0.14% → 0.13%），结论不变。
2. **测试**：新增 `testDirectRefinementFinishesDescent`、`testDirectCalibrationRejectsUnstableCandidates`、`testSwarmAbsoluteStallIgnoresCostConstants`、
   `testStandaloneIdentifierMatchesLibrary`，精简方案测试增加分段诊断的断言（共 21 项）；新增 CTest 目标 `truck_standalone_identifier_tests`。
3. **独立实现**：新增单文件类 `standalone/cornering_stiffness_identifier.hpp` 与自测程序（附录 D），与库逐位一致。
4. **文档**：第 4.2 节换载时坐标变化的表述；附录 B.6 示例补 `kDeg` 的定义；附录 B.3.4 改为修正后的做法；第 0、11、12 章增加独立实现；新增附录 D。
5. **文件**：`include/truck_model/stiffness_identification.hpp`、`src/stiffness_identification.cpp`、`tests/test_stiffness_estimation.cpp`、`CMakeLists.txt`、
   `standalone/`（新增）、本文、`README.md`、`RELEASE_NOTES.md`；`docs/images/stiffness_*.svg` 与运行输出重新生成。

### 13.5 更早的修订：二次独立校核

对第 1–5 章推导、推荐方案与代码、全部数值和附录 B 做了二次独立校核（四路独立审查，主审逐条复核后修改），没有发现改变结论的错误。

1. **推荐方案（库）**：PSO 之后增加 Levenberg–Marquardt 精修 (S33a)（`refinementIterations`，默认 10）；PSO 停止判据改为与准则常数无关的绝对判据
   （`SwarmOptions::absoluteStall`，精简方案默认连续 25 代下降 ≤ 1）；车速档由 0.1 m/s 改为 0.01 m/s，缓存键改为二元组；每个车速档检查 \(\det A_p>0\)，
   失稳候选判为不可行（原来只有幅值阈值）；结果增加分段诊断 `segments`。数值随之重算（完整真值 RMS 4.39% → 4.45%，结论不变）。
2. **在线层（库）**：`OnlineAdapterConfig` 的回归遗忘时间默认改为 600 s（原为 ∞，示例代码不设置时在线层不会遗忘旧数据）。
3. **实验性选项（库）**：`estimateNoiseLevels`、`fitOutputOffsets`、`lidarHuberThreshold` 默认关闭（第 7.4 节）；比选工具中对应的实验移到 `--ablation`，
   `--direct` 恢复为第 8.2、8.5 节的变体对照。
4. **研究工具**：单轴对照表增加 D 级结果，附录 B.7.1 的"+57%"由此可复现。
5. **文档**：
   - 理论：(S13a) 推导补项；等效轴距对刚度比值误差的敏感度改为定量；临界车速与 \(C_{2r}\) 的关系、换载时坐标的变化、先验信息矩阵（\(R_{\rm p}^{-1}\)）
     与 (S19) 的表述改为严格；
   - 外部公式：第 1.5 节写明 docs/1 与 docs/2 的铰接力记号对照（当时 docs/1 记作 \(H\)、\(F_{hx}\)；现两文件都用 \(F_{h,y1}\)、\(F_{h,x1}\)），补 (D1)–(D6)、(D73)，改正 (K1) 的位置与附录 A.1 的定义处；
   - 推荐方案：补杆臂项与区间均值输入的推导、车速分档与不可行判据；\(\tau_{\max}\)（当时为搜索上界；第 13.2 节起为真实时延上界）与时延分布上下界 \(\tau_{\rm lo},\tau_{\rm hi}\) 分记；
     准则 \(\mathcal J\) 与轴组偏航刚度 \(J\) 分记；(S34) 不确定度的含义；(S37) 的出处与适用范围；第 7.5 节增加分段诊断；
   - 附录 B：\(\bar\tau\) 有限差分的局限、陀螺零偏先验标准差、首段偏置协方差、\(Q_d\) 的奇异分量、(B8) 在遗忘权下的含义、名义时延、车速调度；
   - 数值：耗时、第 9.7 节的区间、先验 \(D_{1f}\)、附录 B.7 的数据来源、单轴对照、各处舍入；代码注释中残缺或过时的编号。
6. **文件**：`include/truck_model/stiffness_direct_calibration.hpp`、`src/stiffness_direct_calibration.cpp`、`include/truck_model/particle_swarm.hpp`、
   `src/particle_swarm.cpp`、`include/truck_model/online_stiffness_adapter.hpp`；`examples/stiffness_study/scheme_benchmark.cpp`、`study_main.cpp`、`manoeuvres.hpp`（注释）；
   `src/stiffness_model.cpp`、`tests/test_stiffness_estimation.cpp`、`CMakeLists.txt`（注释）；本文、`README.md`、`RELEASE_NOTES.md`；`docs/images/stiffness_*.svg`（重新生成）。

### 13.6 更早的修订：精简方案落库并成为主线

1. **库**：新增 `stiffness_direct_calibration.*`（`DirectCalibrationConfig`、`OutputErrorProblem`、`calibrateCorneringStiffnessDirect`），作为默认的离线标定接口；
   PSO 拆为独立模块 `particle_swarm.*`（接口不变，`stiffness_identification.hpp` 仍包含它）；五级流水线 `calibrateCorneringStiffness` 保留为高精度选项。
2. **比选工具**：`scheme_direct_swarm.cpp` 调用库函数；新增 `--direct`（精简方案的变体对照）与 `--direct --sensitivity`；精简方案加入完整比选（附录 C 的 P21）。
3. **研究工具**：以精简方案为主输出标定、预测、准则剖面、PSO 收敛与在线回放；流水线结果保留在附录 B。
4. **测试**：新增 `testDirectCalibrationRecoversExactModel`（共 17 项）。
5. **文档**：主线改为精简方案（第 6–8 章：原理、推导、流程、结果）；五级流水线压缩为附录 B，方案比选移至附录 C；公式重新编号
   （正文 S、附录 B 前缀 B、附录 C 前缀 C），代码注释同步。

### 13.7 文件

相对上一发布版本 v2.9.3（git 标签），刚度模块整体是新增的；与它有关的原有文件只改动了"修改"一行所列的几个。

| 类别 | 文件 |
|---|---|
| 新增（库，推荐方案，第 11.1 节） | `include/truck_model/` 与 `src/` 下的 `stiffness_direct_calibration`、`particle_swarm`、`stiffness_data`、`stiffness_model`（各一对 .hpp/.cpp）；`include/truck_model/deterministic_random.hpp`、`include/truck_model/dense_linear_algebra.hpp`（`linear_discretization.*`、`matrix_exponential.hpp` 为原有文件，未改动） |
| 新增（库，在线辨识与流水线，第 11.2 节） | 同上目录下的 `online_stiffness_identifier`、`online_stiffness_adapter`、`tractor_prediction_error`、`periodic_direct_identifier`、`tractor_direct_calibration`、`steady_state_gradient`、`stiffness_identification`（各一对 .hpp/.cpp） |
| 修改（原有文件） | `include/truck_model/articulated_vehicle.hpp`、`src/articulated_vehicle.cpp`（轴组回转半径与 (S13b)、`buildTractorModel`）；`CMakeLists.txt`（新源文件、选项 `TRUCK_MODEL_BUILD_STIFFNESS_STUDY`、研究工具与测试目标，含独立实现的 4 个自测目标）；`README.md`、`RELEASE_NOTES.md` |
| 新增（研究、测试与工具） | `examples/stiffness_study/`（真值车、工况、传感器模型、研究与比选工具）、`tests/test_stiffness_estimation.cpp`、`tools/stiffness_from_k.cpp` |
| 新增（独立实现，附录 D、E、F） | `standalone/cornering_stiffness_identifier.hpp`、`standalone/cornering_stiffness_identifier_test.cpp`（附录 D）；`standalone/periodic_pso_identifier.hpp`、`standalone/periodic_pso_identifier_test.cpp`、`standalone/online_hybrid_identifier.hpp`、`standalone/online_hybrid_identifier_test.cpp`（附录 E）；`standalone/online_stiffness_identifier.hpp`、`standalone/online_stiffness_identifier_test.cpp`（附录 F） |
| 新增（文档） | 本文、`docs/images/stiffness_*.svg` |

### 13.8 复现

```powershell
cmake -S . -B build-stiffness -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release -DTRUCK_MODEL_BUILD_STUDIO=OFF
cmake --build build-stiffness -j 8
ctest --test-dir build-stiffness --output-on-failure   # 7 个目标；需要 CMake ≥ 3.20（本工程只要求 ≥ 3.16）；否则：cd build-stiffness; ctest --output-on-failure; cd ..
build-stiffness\truck_standalone_pso_tests.exe         # 单独运行附录 E 的两个自测（各约 10 s）；附录 D、F 的为 truck_standalone_identifier_tests、truck_standalone_online_tests
build-stiffness\truck_standalone_hybrid_tests.exe
build-stiffness\truck_stiffness_study.exe   --out runs\stiffness_study    --figures docs\images
build-stiffness\truck_stiffness_schemes.exe --out runs\scheme_benchmark   --figures docs\images
build-stiffness\truck_stiffness_schemes.exe --linear              --out runs\scheme_benchmark_linear
build-stiffness\truck_stiffness_schemes.exe --sensitivity         --out runs\scheme_sensitivity
build-stiffness\truck_stiffness_schemes.exe --direct              --out runs\scheme_direct
build-stiffness\truck_stiffness_schemes.exe --direct --linear     --out runs\scheme_direct_linear
build-stiffness\truck_stiffness_schemes.exe --direct --sensitivity --out runs\scheme_direct_sensitivity
build-stiffness\truck_stiffness_schemes.exe --online              --out runs\scheme_online --figures docs\images
```

### 13.9 此前的修订（摘要）

刚度模块按牵引车 / 半挂车重新命名（`tractorRearGroupRadius`、`semitrailerGroupRadius` 等）；方案自洽化，不使用其他估计器的输出，
真值车方程自行推导；新增 20 种候选方案的推导与比选；流水线新增 E 级多步预测误差精修；全文公式补全推导、符号显式定义、外部公式注明位置。

---

## 14. 参考文献

**近 5 年（2021–2026）的估计方法**

1. MDPI *Actuators* 2024, 13(9):360（遗传算法离线辨识）。
2. 曾小华等，《吉林大学学报（工学版）》2025, 55(12)（遗传算法初值 + 遗忘因子 RLS）。
3. MDPI *Machines* 2022, 10(11):1015（自适应惯性权重 PSO + EFRLS，滑移转向无人车）。
4. AVEC 2022：用 PSO 调 EKF 噪声参数（实车数据）。
5. *Journal of Vibration and Control* 2025：用混沌 PSO 调 MPC 参数。
6. Shah、Fosse，Chalmers 理工大学硕士论文，2026（铰接车 UKF，局部可观测 Gramian）。
7. Shahirpour、Weseloh、Abel，*IFAC-PapersOnLine* 2023, 56(2)（铰接自卸车联合 EKF）。
8. Ehlers 等，ACC 2022（半挂车 UKF，结构可观性分析）。
9. Devos、Uva、Naets，*Vehicle System Dynamics* 2025, 63(10)（在线 MHE）。
10. Miyakoshi 等，LPV-MHE 估计车辆状态与侧偏刚度，IEEJ/Wiley 2024。
11. Xia 等，SAE 2026-01-0618（矿用卡车三轴 MHE）。
12. 在线轮胎模型迭代学习，*Proc. IMechE Part D* 2023（用 SVD 判断激励）。
13. Wittmer、Henning、Sawodny，IEEE SMC 2023（免质心侧偏角）。
14. 房玉莹等，《科学技术与工程》2025, 25(18)（免质心侧偏角）。
15. Bascetta、Ferretti，*IEEE TVT* 2022, 71(2)（LFT 灰箱在线辨识）。
16. Chen、Lv，SAE 2023-01-0121（DMD）。
17. Park，*IEEE TVT* 2022, 71(6)；Xiong 等，*MSSP* 2021, 150；不变 EKF 估计侧偏角，*Proc. IMechE Part D* 2023（GNSS/INS 侧偏角）。
18. Hegedűs 等，MED 2024（PINN）；Koysuren 等，ACC 2023；ANN 辅助 EKF，arXiv:2406.14028（2024）。
19. Korayem、Khajepour、Fidan，*IEEE T-ITS* 2022, 23(7)（按传感器配置讨论（半）挂车参数的可估性）。
20. Collares Pereira，KTH 博士论文 2023（Scania 重卡，在线估计曲率响应表）。
21. Kharrazi、Hjort，IAVSD 2023（2024 出版）；ISO 23373:2024（重型车组合横向轮胎模型）。

**仓库 `docs/papers` 中与本题直接相关的文献**（后两篇早于近 5 年，作为模型背景）

22. 赵晋海、武秀恒、宋正河、孙浩，基于改进粒子滤波的半挂汽车列车状态估计，《湖南大学学报（自然科学版）》2025, 52(6)
    （17 自由度模型，自适应遗传算法增强粒子多样性、系统重采样抑制贫化；估计的是状态，P13 的背景）。
23. 周猛、宁一高、赵轩、王姝、付子扬，半挂汽车列车关键参数对动力学稳定性影响的量化分析，《汽车工程》2025, 47(7)
    （对稳定性的影响占比：牵引车前轴侧偏刚度 20.87%–30.38%、后轴 21.67%–33.72%、半挂车轴 5.74%–8.48%；
    与本文"\(C_{2r}\) 最难估计、对预测影响最小"一致）。
24. G. Morrison, D. Cebon, Sideslip estimation for articulated heavy vehicles at the limits of adhesion,
    *Vehicle System Dynamics* 2016, 54(11):1601–1628（质心侧偏即本文不可辨识方向 \(\ell\) 的物理量）。
25. M. Gäfvert, O. Lindgärde, A 9-DOF Tractor-Semitrailer Dynamic Handling Model for Advanced Chassis Control Studies,
    Lund 理工学院技术报告 TFRT-7597, 2001（多自由度真值模型的背景）。

**方法基础与标准（教科书内容）**

26. L. Ljung, *System Identification: Theory for the User*, 2nd ed., Prentice Hall, 1999（第 2 版；预测误差法、输出误差法、伪真值）。
27. D. S. Shook, C. Mohtadi, S. L. Shah, Identification for long-range predictive control, *IEE Proceedings D* 1991
    （为预测控制辨识模型时采用多步预测误差准则，附录 B.5 E 级的方法来源）。
28. C. F. Van Loan, Computing integrals involving the matrix exponential, *IEEE TAC* 1978。
29. M. Clerc, J. Kennedy, The particle swarm—explosion, stability, and convergence, *IEEE TEC* 2002。
30. J. Liu, M. West, Combined parameter and state estimation in simulation-based filtering, 2001。
31. H. Haario 等，An adaptive Metropolis algorithm, *Bernoulli* 2001。
32. J. S. Bendat, A. G. Piersol, *Random Data*（频响估计误差）。
33. ISO 14791（重型商用车组合横向稳定性试验方法）。

---

## 附录 A 符号总表

按出现章节分组。"定义处"给出本文公式编号、章节，或外部文件的章节与公式编号（第 1.5 节摘录了外部公式原文）。
同一字母在不同章节有局部含义时分别列出；梯度类量的 SI 单位为 rad·s²/m，表格与正文中常换算为 °/(m/s²)。

### A.1 沿用 docs/1、docs/2 的量

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(m_1,m_2\) | 牵引车、半挂车质量 | kg | docs/1 §1.2 |
| \(I_1,I_2\) | 牵引车、半挂车绕各自质心的偏航转动惯量 | kg·m² | docs/1 §1.2 |
| \(a_1,b_1\) | 牵引车质心到前轴、后轴的距离 | m | docs/1 §1.2 |
| \(d_1\) | 牵引车质心到铰接点 \(P_h\) 的向后距离 | m | docs/1 §1.2 |
| \(a_2,b_2\) | 半挂车质心到铰接点、到半挂车轴的距离 | m | docs/1 §1.2 |
| \(L_1,L_2\) | 轴距 \(a_1+b_1\)、\(a_2+b_2\) | m | docs/1 §1.2 (K1) |
| \(U\) | 两车共同名义纵速；估计器中取各采样时刻的实测车速 | m/s | docs/1 §1.2；第 1.2 节 |
| \(U_1,U_2\) | 牵引车、半挂车沿各自车体前向的纵向速度 | m/s | docs/1 §1.2；(S41) |
| \(\delta\) | 前轮转角（左转为正）。docs/1 中为车轮实际转角；本文为转角传感器按名义传动比折算的值 | rad | docs/1 §1.2；第 1.1 节 |
| \(\theta_1,\theta_2\)；\(\phi\) | 两车航向角；铰接角 \(\theta_1-\theta_2\) | rad | docs/1 §1.1 |
| \(r_1,r_2\) | 两车偏航角速度 \(\dot\theta_1,\dot\theta_2\)（逆时针为正） | rad/s | docs/1 §1.1 |
| \(v_{y1},v_{y2}\) | 牵引车质心沿 \(y_1\)、半挂车质心沿 \(y_2\) 的横向速度 | m/s | docs/1 §3.1 |
| \(a_{y1}\)；\(a_{y2}\) | 牵引车横向加速度 \(\dot v_{y1}+Ur_1\)；半挂车横向加速度 \(\dot v_{y2}+Ur_2\) | m/s² | docs/2 §4 (D32)；第 2.1 节 |
| \(F_{1f},F_{1r},F_{2r}\) | 牵引车前轴、牵引车后轴、半挂车轴的侧偏力 | N | docs/1 §3.1 (K7) |
| \(F_{h,y1}\)；\(\boldsymbol F_h\) | 半挂车作用于牵引车的铰接力的 \(y_1\) 分量（向左为正）；铰接力矢量 | N | docs/1 §1.2 (K1a)、docs/2 §2.4 (D7a)；第 10.2 节 |
| \(F_{h,x1}\)；\(F_{h,x1,0}\) | 铰接力的 \(x_1\) 分量（向前为正）；其直线平衡点基值 | N | docs/1 §1.2 (K1a)、docs/2 §2.4 (D7a)；docs/1 §1.4.2 (K8a) |
| \(\varepsilon\) | 小量阶（线性化的阶次记号） | — | docs/1 §1.3 |
| \(C_{1f},C_{1r},C_{2r}\)；\(\boldsymbol C\) | 三个整轴侧偏刚度；其列向量 | N/rad | docs/1 §3.1 (K7) |
| \(\alpha_{1f},\alpha_{1r},\alpha_{2r}\) | 三根轴的侧偏角 | rad | (S1)；docs/1 §3.1 (K7) |
| \(\boldsymbol\eta\)；\(\boldsymbol x_p\) | \([v_{y1},r_1,r_2]^T\)；\([v_{y1},r_1,r_2,\phi]^T\) | — | docs/1 §5 (K15)；§5.4 (K20) |
| \(M_e,K_e\)；\(\boldsymbol k_\phi,\boldsymbol G_e\) | 有效质量矩阵、速度系数矩阵；铰接角列、输入列 | — | docs/1 §5.1–§5.3 (K17)–(K19) |
| \(A_p,\boldsymbol B_p\)；\(A_{p,i},B_{p,i}\)；\(a_{ij},\beta_i\) | 四状态模型矩阵；\(A_p\) 第 \(i\) 行、\(\boldsymbol B_p\) 第 \(i\) 元；矩阵元素 | — | docs/1 §6 (K24)–(K27)；第 1.5 节 |
| \(O_1,O_2\)；\(P_h\) | 两车质心；铰接点 | — | docs/1 §1.2 |
| \(\boldsymbol e_{x1},\boldsymbol e_{y1},\boldsymbol e_{x2},\boldsymbol e_{y2}\)；\(\boldsymbol e_z\) | 车体系单位向量（\(x\) 向前、\(y\) 向左）；铅垂向上单位向量 | — | docs/2 §2.1 (D1)–(D4)；第 10.2 节 |
| \(\boldsymbol e_i\) | 第 \(i\) 个单位列向量（维数由上下文确定） | — | 第 1.5 节 |
| \(g\) | 重力加速度 9.81 | m/s² | 第 1.1 节 |

### A.2 回归形式、稳态关系与参数化（第 2–4 章）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(\mathcal A(\boldsymbol\eta,\phi,\delta)\) | 刚度线性回归的 \(3\times3\) 回归矩阵（元素为各轴侧偏角及其力臂乘积） | rad、m·rad | (S3) |
| \(v\)；\(r\)（第 3.4 节） | 本车质心横向速度（\(v_{y1}\) 或 \(v_{y2}\)）；本车偏航角速度（\(r_1\) 或 \(r_2\)，不限稳态） | m/s；rad/s | 第 3.4 节 |
| \(W_{1f},W_{1r},W_{2r}\)；\(W_h\) | 三根轴的静载荷；牵引销载荷 | N | (S6) |
| \(a\)；\(r\) | 稳态侧向加速度 \(Ur\)（附录 B.2 起为校正后的加速度计读数）；稳态横摆角速度 | m/s²；rad/s | 第 3.1 节；(B11) |
| \(D_{1f},D_{1r},D_{2r}\)；\(\boldsymbol D\) | 单位侧向加速度下的轴侧偏角 \(W_i/(gC_i)\)；其列向量 | rad·s²/m | (S8) |
| \(K_{\rm us},K_{\rm ar}\) | 牵引车不足转向梯度 \(D_{1f}-D_{1r}\)、铰接角梯度 \(D_{1r}-D_{2r}\) | rad·s²/m | (S10)(S11) |
| \(\ell\) | 公共水平 \(D_{1r}\) | rad·s²/m | (S12) |
| \(\boldsymbol k\)；\(\Pi\) | 刚度坐标 \([K_{\rm us},K_{\rm ar},\ell]^T\)；映射矩阵 \(\boldsymbol k=\Pi\boldsymbol D\) | — | (S12) |
| \(\varepsilon_\ell\) | 三个 \(D_i\) 的公共平移量 | rad·s²/m | (S16) |
| \(x_j,x_c,\Delta x_j\) | 轴组第 \(j\) 轴的纵坐标、形心纵坐标、相对形心偏移（向前为正） | m | 第 3.4 节 |
| \(C_j\)；\(C\) | 轴组第 \(j\) 轴刚度；轴组总刚度 | N/rad | 第 3.4 节 |
| \(\alpha_j\)（第 3.4 节）；\(\alpha_c\) | 轴组第 \(j\) 轴侧偏角；形心处侧偏角 | rad | 第 3.4 节 |
| \(J\)；\(J_{1r},J_{2r}\) | 轴组偏航刚度 \(C\lambda^2\)；牵引车后轴组、半挂车轴组的值 | N·m²/rad | (S13a) |
| \(\lambda\)；\(\lambda_{1r},\lambda_{2r}\) | 轴组刚度关于形心的回转半径；两个轴组的值 | m | (S13a) |
| \(s\)（第 3.4 节） | 轴组相邻轴间距 | m | 第 3.4 节 |
| \(\Delta L_{1f},\Delta L_{1r},\Delta L_{2r}\) | 轴组力矩引起的长度修正 | m | (S14) |
| \(L_{1,\rm eq},L_{\rm ar,eq}\) | 等效轴距 | m | (S14) |
| \(U_{\rm crit}\) | 临界车速 | m/s | (S15) |
| \(\Sigma_k,\Sigma_C\) | 坐标协方差、刚度协方差 | — | (S17) |
| \(c_{\alpha,i}\) | 第 \(i\) 轴整轴侧偏系数 \(C_i/W_i\) | rad\(^{-1}\) | (S18) |

### A.3 推荐方案（第 6 章）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(\boldsymbol\theta\) | 待估量 \([\ln C_{1f},\ln C_{1r},\ln C_{2r}]^T\)（可选的时延搜索时再加 \(\bar\tau\)） | — | 第 6.1 节 |
| \(T_L\)；\(t_{0,s}\)；\(t_{{\rm end},s}\) | 直行引导段时长；第 \(s\) 段的起始时刻、最后一个采样时刻 | s | 第 6.2、6.4 节 |
| \(\mathcal L,N_L\)；\(\mathcal L_\phi,P_L\) | 引导段采样序号集合及其个数；引导段内扫描的雷达帧集合及其个数 | — | (S22) |
| \(\hat\delta_0,\hat b_r,\hat\phi_0\) | 由引导段均值得到的转角、陀螺、雷达零偏 | rad、rad/s、rad | (S22) |
| \(\bar\tau\)（第 6 章） | 雷达平均时延：已知的配置值（`lidarDelay`），可选地作第 4 维搜索 | s | (S21)；第 6.1 节 |
| \(\tau_{\max}\) | 雷达真实时延的上界（默认 0.6 s，配置 `maximumLidarDelay`；可选的时延搜索的上限） | s | 第 6.2 节、第 6.6 节 |
| \(\tau_{\rm lo},\tau_{\rm hi}\) | 实际时延分布的下、上界（规格 0.1、0.4 s） | s | (S28) |
| \(t_{{\rm arr},p}\)；\(\phi_{{\rm m},p}\)；\(\tilde\tau_p\) | 第 \(p\) 帧雷达的到达时刻、读数、时延相对均值的偏差 | s、rad、s | (S21) |
| \(\delta_{\rm m},r_{1,\rm m},a_{{\rm m},y1}\)；\(n_\delta,n_r,n_a,n_\phi\)；\(\sigma_\delta,\sigma_r,\sigma_a,\sigma_\phi,\sigma_\tau\) | 转角、横摆角速度、侧向比力的量测；各量测的白噪声；其标准差与时延抖动的标准差 | — | (S21)（同附录 B.3 (B14)） |
| \(u_k\)；\(\bar u_k\)；\(U_k,\bar U_k\)；\(\Delta_k\) | 去零偏的转角输入；区间均值；实测车速及其区间均值；采样步长 | rad；rad；m/s；s | (S24)(S25) |
| \(\boldsymbol x_k\)；\(\Phi_k,\boldsymbol\Gamma_k\) | 第 \(k\) 个采样处的仿真状态；第 \(k\) 步的状态转移矩阵与输入增益 | — | (S25)(S26) |
| \(t_k\)；\(\Delta u_k\)；\(\varsigma\) | 第 \(k\) 个采样时刻；一个采样区间内转角输入的增量；\(A_p\) 最慢模态的衰减率（特征值实部绝对值的最小值） | s；rad；s\(^{-1}\) | 第 6.3 节 |
| \(e_{r,k},e_{\phi,p},e_{a,k}\)；\(S_{\phi,p}\) | 横摆角速度、铰接角、加速度计误差；雷达等效量测方差 | rad/s、rad、m/s²；rad² | (S27)(S28)(S30) |
| \(t_{s,p},k_p,w_p\)；\(\hat\phi_p,\hat{\dot\phi}_p\) | 名义扫描时刻、所在采样区间、插值权；预测铰接角与铰接角速率 | s、—、—；rad、rad/s | (S28) |
| \(\boldsymbol a_{\rm imu}\) | 加速度计安装点的加速度（\(\boldsymbol a_{O1}\) 见附录 A.10） | m/s² | 第 6.4 节 |
| \(\hat f_k\)；\(x_{\rm imu}\) | 加速度计安装点的预测比力；安装点在质心前方的距离 | m/s²；m | (S29) |
| \(\tilde c,\tilde b\)；\(\hat c_a,\hat b_a\)；\(N_a\)；\(\Delta_f\) | 加速度计比例与零偏的候选值、闭式解；采样数；法方程行列式 | —、m/s²；—；— | (S30) |
| \(\mathcal J\)；\(m\)；\(e_m,S_m\)；\(N_r,N_a\) | 输出误差准则（\(-2\) 倍对数似然）；(S31) 中全部误差的统一序号；第 \(m\) 个误差及其方差；横摆角速度、加速度计通道的误差个数 | — | (S31) |
| \(\Theta\)；\(c_{\min},c_{\max}\) | 搜索盒；整轴侧偏系数 \(C/W\) 的范围 | —；rad\(^{-1}\) | (S32) |
| \(\boldsymbol z_i,\Delta\boldsymbol z_i,\boldsymbol z_i^{\rm p},\boldsymbol z_i^{\rm n}\)；\(\chi,c_\Sigma,c_{\rm p},c_{\rm n},\xi_1,\xi_2\) | PSO 粒子的位置、速度、个体最优、邻域最优；收缩因子、收缩前加速系数之和、个体与邻域加速系数、均匀随机数 | — | (S33)（同附录 B.4.2 (B38)） |
| \(\boldsymbol g_m\)；\(\mu\)；\(\operatorname{clip}_\Theta\) | 第 \(m\) 个误差对 \(\boldsymbol\theta\) 的灵敏度；Marquardt 阻尼；截到搜索盒边界 | — | (S33a) |
| \(\mathcal I_\theta\)；\(h\) | Gauss–Newton 信息矩阵；有限差分步长 | — | (S34) |
| \(\rho_c\)；\(N_c\) | 通道 \(c\in\{r,\phi,a\}\) 的归一化残差；该通道误差个数 | — | (S36) |
| \(N_s\) | 第 \(s\) 段引导段的采样数 | — | 第 7.5 节 |
| \(W_{1f}^0,W_{1r}^0\)；\(e_{\rm h}\)；\(m_{\rm c},l_{\rm c},w_{\rm c}\) | 牵引车单独称重的前、后轴（组）载荷；牵引销在牵引车后轴组形心前方的距离；货物的质量、长、宽 | N；m；kg、m、m | 第 7.2 节 |
| \(G_0,G\)；\(H\)；\(\Phi_u,\Phi_v\)；\(\sigma_\nu^2\)；\(N,\omega,j\) | 真车与模型的传递函数；准则隐含的噪声模型；输入谱、噪声谱；新息方差；数据点数、归一化角频率、虚数单位 | — | (S37) |

### A.4 物理先验（附录 B.1）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(F_z\)；\(F_{z,\rm nom}\) | 单胎垂直载荷；名义单胎载荷 | N | (B1) |
| \(C_\alpha\) | 单胎侧偏刚度 | N/rad | (B1) |
| \(c_\alpha\)；\(c_{\alpha,\rm nom}\)；\(s_\alpha\) | 单胎侧偏系数；名义值；载荷敏感性 | rad\(^{-1}\)；rad\(^{-1}\)；— | (B1) |
| \(n\)；\(C_{\rm axle}\) | 一根轴（轴组）的胎数；整轴刚度 | —；N/rad | (B2) |
| \(C_{1f}^{\rm t}\) | 前轴轮胎刚度（两胎合计，未计转向柔度） | N/rad | (B3) |
| \(\delta_w\) | 车轮实际转角 | rad | 附录 B.1.2 |
| \(n_{\rm t}\)；\(K_{\rm st}\) | 转向总拖距；转向系统扭转刚度 | m；N·m/rad | (B3) |
| \(\sigma_{\ln C}\) | 先验 \(\ln C_i\) 的标准差 | — | (B4) |
| \(\boldsymbol k_{\rm A}\)；\(\ell^{\rm A}\) | 方案 A 先验刚度对应的坐标；其 \(\ell\) 分量 | rad·s²/m | 附录 B.3.8；附录 B.6 |

### A.5 传感器与稳态回归（附录 B.2）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(\delta_{\rm m},r_{1,\rm m},a_{{\rm m},y1},\phi_{\rm m}\) | 转角、牵引车横摆角速度、侧向比力、铰接角的量测 | rad、rad/s、m/s²、rad | (B14)；第 1.2 节 |
| \(\delta_0,b_r,b_a,\phi_0\) | 转角、陀螺、加速度计、雷达的零偏 | rad、rad/s、m/s²、rad | (B14) |
| \(c_a\) | 加速度计比例因子 \(1+gk_{\rm r}\) | — | (B11) |
| \(k_{\rm r}\) | 车身侧倾梯度 | rad·s²/m | (B11) |
| \(f_{y1}\) | 牵引车质心比力（加速度减重力加速度）的 \(y_1\) 分量 | m/s² | (B11) |
| \(g_{\rm b}\)；\(\gamma_{\rm b}\) | 面内横坡场 \(g\sin\gamma_{\rm b}\)（沿 \(\boldsymbol e_{y1}\) 向左为正）；横坡角 | m/s²；rad | 附录 B.2.5 |
| \(W_{\rm s},T_{\rm settle},\tau_{\rm jit}\) | 准稳态窗口长度、半挂车偏航趋稳时间、时延抖动半宽 | s | 附录 B.2.1 |
| \(t_{\rm arr},t_s\) | 雷达帧到达时刻、名义扫描时刻（附录 B.2 中为 \(t_{\rm arr}-\tau_{\rm nom}\)，附录 B.3 中为 \(t_{\rm arr}-\bar\tau\)） | s | 附录 B.2.1、B.3.4 |
| \(\tau_{\rm nom}\) | 配置的名义雷达时延（`lidarDelay`） | s | 附录 B.2.1 |
| \(z_1,z_2\)；\(\varepsilon_1,\varepsilon_2\) | 稳态回归左边量；残差 | rad | (B6) |
| \(\sigma_x,\sigma_a\) | 回归量真值分布标准差；加速度计噪声标准差 | m/s² | 附录 B.2.2 |
| \(x_k,z_k,w_k\) | 第 \(k\) 条记录的回归量、左边量、权 | — | 附录 B.2.3 |
| \(o,K\) | 回归直线的截距（零偏）、斜率（梯度） | — | 附录 B.2.3 |
| \(N_0,N_1,N_2,M_0,M_1\)；\(N\)（附录 B.2）；\(\Delta_N\) | 加权矩；法方程矩阵；其行列式 | — | (B7) |
| \(\mathrm{SSR}\)；\(\hat\sigma^2\) | 加权残差平方和；残差方差估计 | — | (B8) |
| \(T_f\)；\(\zeta_n\) | 遗忘时间常数；遗忘因子 | s；— | (B9) |
| \(\boldsymbol\psi_n\)；\(\boldsymbol M\)；\(\boldsymbol\theta_n\)；\(P_n\)；\(\boldsymbol g_n\) | 回归向量 \([1,x_n]^T\)；加权右端 \([M_0,M_1]^T\)；参数 \([o,K]^T\)；\(N^{-1}\)；递推增益 | — | (B9)(B10) |
| \(\Delta\tau\) | 真实与名义扫描时刻之差 | s | 附录 B.2.7 |

### A.6 预测误差法（附录 B.3）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(n_\delta,n_r,n_a,n_\phi\)；\(\sigma_\delta,\sigma_r,\sigma_a,\sigma_\phi\) | 量测白噪声；其标准差 | 同对应量测 | (B14) |
| \(\bar\tau\)；\(\tilde\tau_j\)；\(\sigma_\tau\) | 雷达平均时延；第 \(j\) 帧时延偏差；时延抖动标准差 | s | (B14)(B23) |
| \(\tau_{\rm lo},\tau_{\rm hi}\) | 实际时延分布的下、上界 | s | (B23) |
| \(\tau_{\rm nom}\)；\(\sigma_{\tau,\rm p}\) | 时延先验均值、先验标准差 | s | 附录 B.3.8；附录 B.6 |
| \(f_{{\rm imu},y1}\)；\(x_{\rm imu}\) | 加速度计安装点比力的 \(y_1\) 分量；安装点在质心前方的距离 | m/s²；m | (B25) |
| \(\boldsymbol Q_{\rm b}\) | 横坡场在 (S2) 右边引起的增量列 \(g_{\rm b}M_e\boldsymbol e_1\) | N、N·m | (B15) |
| \(\boldsymbol x_{\rm a}\) | 9 维增广状态 \([v_{y1},r_1,r_2,\phi,g_{\rm b},\delta_0,b_r,b_a,\phi_0]^T\) | — | (B16) |
| \(\boldsymbol w_p,w_{\rm b}\) | 动力学过程噪声、横坡场随机游走噪声 | — | (B17) |
| \(\Delta\)；\(t_k\)；\(u_k\)；\(s_k\) | 采样周期；第 \(k\) 次采样时刻；该时刻转角量测；转角斜率 | s；s；rad；rad/s | 附录 B.3.3 |
| \(\Phi\)；\(\boldsymbol\Gamma_{\rm b},\boldsymbol\Gamma_0,\boldsymbol\Gamma_1\) | 4 维状态转移矩阵；横坡场、转角、转角斜率的输入增益 | — | (B18)(B19) |
| \(\Xi\)；\(\boldsymbol x_\Xi\) | 7×7 生成矩阵；其 7 维状态 \([\boldsymbol x_p;g_{\rm b};u;s]\) | — | (B20) |
| \(\Phi_{\rm a}\) | 9 维转移矩阵 | — | (B20a) |
| \(\boldsymbol x_{\rm a}^-,\boldsymbol x_{\rm a}^+\)；\(P^-,P^+\)；\(P_0\) | 更新前、后的状态；更新前、后的误差协方差；初始协方差 | — | (B20a)；附录 B.3.5 |
| \(Q_c\)；\(q_v\)；\(q_{r1},q_{r2}\)；\(q_{\rm b}\) | 连续过程噪声谱密度；其 \(v_{y1}\)、\(r_1,r_2\)、\(g_{\rm b}\) 分量 | —；m²/s³；rad²/s³；(m/s²)²/s | (B21) |
| \(A_5,\Phi_5\)；\(Q_d\) | 5 维子系统的生成元与转移矩阵；离散过程噪声协方差 | — | (B21) |
| \(y,\boldsymbol h,c,R\) | 标量量测、量测行向量、已知项、噪声方差 | — | 附录 B.3.4 |
| \(R_\phi\) | 雷达等效量测噪声方差 | rad² | (B23) |
| \(\boldsymbol h_a\) | 加速度计量测行向量 | — | 附录 B.3.4 |
| \(\nu_k,S_k\) | 第 \(k\) 个标量量测的新息、新息方差 | — | 附录 B.3.5 |
| \(N\)（附录 B.3）；\(\boldsymbol y_{1:N}\)；\(\hat y_{k\mid k-1}\) | 标量量测总数；全部量测；一步预测 | — | (B27) |
| \(V_{\rm D}\) | 预测误差准则 | — | (B27) |
| \(\boldsymbol\vartheta\) | 待估量 \([\boldsymbol k;\bar\tau]\) | — | 第 5.1 节 |
| \(\boldsymbol m_{\rm p},\Sigma_{\rm p}\)；\(\sigma_{{\rm p},i}\) | \(\boldsymbol\vartheta\) 的先验均值、先验协方差；第 \(i\) 个分量的先验标准差 | — | 附录 B.3.8；第 5.1 节 |
| \(X,Y\)（附录 B.3.7） | 窗口内的状态轨迹、量测序列 | — | (B29) |
| \(\boldsymbol m_0\)；\(\boldsymbol w_k\)；\(\boldsymbol u_k^{\rm a}\) | 初值均值；过程噪声样本；已知输入项 | — | (B29) |
| \(V_{\rm B}\)；\(\hat X,P_X\)；\(c_1,\kappa_0\) | 批量代价；平滑解及其协方差；与数据无关的常数 | — | (B29)(B30) |

### A.7 可辨识性与优化（第 5 章、附录 B.4）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(l_k\) | 单个新息的对数似然 | — | 第 5.1 节 |
| \(\mathcal I\)；\(\tilde{\mathcal I}\)；\(\mathcal V,\Lambda_{\mathcal I}\) | Fisher 信息矩阵；先验尺度坐标下的信息矩阵；其特征向量矩阵与特征值对角阵 | — | (S19)(S20) |
| \(R_{\rm p}\) | 先验相关矩阵 \(\operatorname{diag}(\sigma_{\rm p})^{-1}\Sigma_{\rm p}\operatorname{diag}(\sigma_{\rm p})^{-1}\)，其逆为尺度坐标中的先验信息 | — | 第 5.1 节 |
| \(\nu_{k,i},S_{k,i}\)；\(\nu_{k,ij},S_{k,ij}\) | 新息、新息方差对 \(\vartheta_i\) 的一阶偏导；二阶偏导 | — | 第 5.1 节；(B31) |
| \(h_i\) | 有限差分步长 | — | (B31) |
| \(V\) | 带先验的准则 | — | (B33)(B42) |
| \(g_i\)；\(\boldsymbol g\)；\(H\) | 准则梯度分量；梯度向量；期望 Hessian | — | (B34)(B35) |
| \(\Lambda\)；\(\Delta\boldsymbol\vartheta\)；\(\Sigma_\vartheta\) | Levenberg–Marquardt 阻尼因子；迭代步；后验协方差 | — | (B36a)(B36b) |
| \(\boldsymbol\vartheta_0\) | 优化起点（方案 B 的梯度与方案 A 的 \(\ell\)） | — | (B37) |
| \(\boldsymbol z_i,\Delta\boldsymbol z_i,\boldsymbol z_i^{\rm p},\boldsymbol z_i^{\rm n}\) | 第 \(i\) 个粒子的位置、速度、个体最优、邻域最优 | — | (B38) |
| \(\chi\)；\(c_{\rm p},c_{\rm n}\)；\(c_\Sigma\)；\(\xi_1,\xi_2\) | 收缩因子；收缩后的加速系数；收缩前系数之和；\(U(0,1)\) 随机数 | — | (B38) |
| \(\boldsymbol z^\ast,\boldsymbol z^\circ\) | 测试函数的全局极小点、局部极小点 | — | 附录 B.4.2 |

### A.8 候选方案（附录 C）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(a'_2\)；\(M_1,M_2\) | 半挂车横向加速度；由量测算出的牵引车、半挂车力矩组合 | m/s²；N·m | (C1) |
| \(e_{1,k},e_{2,k}\)；\(\hat\sigma_1,\hat\sigma_2\)；\(V_{\rm ID}\) | (C2) 两式的残差；其标准差估计；逆动力学准则 | — | (C3) |
| \(s_i,h,n\)；\(c_0,c_1,c_2\) | 局部拟合的时间坐标、半窗长、点数；二次拟合系数 | s、s、— | (C4) |
| \(\hat S_{uy},\hat S_{uu},\hat S_{yy}\)；\(\hat H\)；\(\hat\gamma^2\)；\(n_d\) | 互谱与自谱估计；频响估计；相干函数；Welch 平均段数 | — | (C5) |
| \(\omega\)；\(j\)（附录 C.5） | 角频率；虚数单位 | rad/s；— | (C5) |
| \(G_r,G_a,G_\phi\)；\(w_\tau\)；\(T_g\) | 模型频响；时延分布宽度；插值间隔 | —；s；s | (C6) |
| \(V_{\rm FD}\) | 频域准则 | — | (C7) |
| \(w\)；\(\boldsymbol x_0^{(w)}\)；\(\hat y_k,R_k\)；\(V_{\rm OE}\) | 窗口编号；窗口初始状态；开环预测及其噪声方差；输出误差准则 | — | (C8) |
| \(K^{\rm B},\sigma^{\rm B}\) | 方案 B 的梯度及其放大后的标准差 | rad·s²/m | (C11) |
| \(\boldsymbol z\)（附录 C.10）；\(\Phi_{\rm z},\boldsymbol h_{\rm z}\)；\(\hat y\) | 12 维联合状态；联合转移矩阵与量测行向量；量测预测 | — | (C12)(C13) |
| \(N_{\rm p}\)；\(\varpi_i\)；\(\boldsymbol\vartheta_i\)；\(V_{\rm D}^{(w)}\)；\(\mathrm{ESS}\) | 粒子数；粒子权；粒子参数；窗口准则；有效样本数 | — | (C15)(C16) |
| \(a_{\rm LW}\)；\(\bar{\boldsymbol\vartheta},\hat V\) | Liu–West 收缩系数；粒子云的加权均值与协方差 | — | (C17) |
| 上标 \((i)\)；\(\boldsymbol\varepsilon\) | EM 迭代次数；(C19) 的方程误差 | — | (C18)(C19) |
| \(p_{\rm acc}\)；\(\boldsymbol\epsilon\)；\(\hat\Sigma_{\rm chain}\)；\(d\)（附录 C.13） | 接受概率；提议增量；链的经验协方差；维数 | — | (C20)(C21) |
| \(\boldsymbol\psi_k,\boldsymbol p,e_k\) | ARX 回归向量、多项式系数、方程误差 | — | (C22) |
| \(\varsigma_3,\dots,\varsigma_0\)；\(s\)（附录 C.14） | 特征多项式系数；Laplace 变量 | — | (C23) |
| \(y_v,n_v\) | 质心横向速度量测及其噪声 | m/s | (C24) |

### A.9 多步预测误差法（附录 B.5）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(\mathcal W\)；\(j\)（附录 B.5） | 窗口起点的采样序号集合；窗口起点序号 | — | 附录 B.5.1 |
| \(H\)（附录 B.5）；\(N_h\) | 预测视界；视界步数 \(H/\Delta\) | s；— | (B39) |
| \(\hat{\boldsymbol x}_{{\rm a},j\mid j}\)；\(\tilde{\boldsymbol x}_{j+i}\) | 窗口起点的滤波状态；开环预测状态 | — | (B39) |
| \(e_{r,j+i},e_{a,j+i},e_{\phi,p}\)；\(p\) | 横摆角速度、加速度计、铰接角的多步预测误差；雷达帧序号 | — | (B40) |
| \(\mathcal T\) | 每 0.1 s 取一点的步数集合 | — | (B41) |
| \(V_{\rm E}\) | 多步预测误差准则 | — | (B41) |
| \(e_n,\sigma_n,e_{n,i}\)；\(H^{\rm E}\) | 统一编号的误差、其标准差、其对 \(k_i\) 的偏导；E 级的期望（Gauss–Newton）Hessian | — | 附录 B.5.2 |
| \(\boldsymbol k_{\rm D},\boldsymbol k_{\rm E}\)；\(\boldsymbol d\) | D 级、E 级坐标估计；二者之差 | rad·s²/m | (B43) |
| \(\Sigma_{{\rm p},k}\) | \(\boldsymbol k\) 的先验协方差（即 (B5)） | (rad·s²/m)² | (B42) |
| \(\Sigma_k^{\rm D},\Sigma_k^{\rm final}\) | D 级坐标协方差；最终坐标协方差 | — | (B43) |
| \(T_\sigma\) | 轮胎松弛时间常数 \(\sigma_\alpha/U\) | s | 附录 B.5.4 |

### A.10 真值车（第 10 章）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(X,Y\)（第 10 章） | 牵引车质心在地面系中的位置 | m | 第 10.2 节 |
| \(\dot U\) | 给定的纵向加速度 | m/s² | 第 10.2 节 |
| \(v_h\) | 铰接点横向速度 \(v_{y1}-d_1r_1\) | m/s | 第 10.2 节 |
| \(\boldsymbol a_{O1},\boldsymbol a_{P_h},\boldsymbol a_{O2}\) | 牵引车质心、铰接点、半挂车质心的加速度 | m/s² | 第 10.2 节 |
| \(\boldsymbol n_f\) | 前轮左向法线 \((-\sin\delta_w,\cos\delta_w)\) | — | 第 10.2 节 |
| \(F_{1r,j},F_{2,j}\) | 牵引车后轴组、半挂车轴组第 \(j\) 轴的侧向力 | N | 第 10.2 节 |
| \(F_{{\rm ext},x2}\) | 半挂车除铰接力外的纵向外力（沿 \(\boldsymbol e_{x2}\)，本文只含滚阻 \(-f_{\rm rr}m_2g\)） | N | 第 10.2、10.3 节 |
| \(Q_1,Q_2,Q_3\) | 广义力 | N、N·m、N·m | (S43) |
| \(F_y\)；\(\alpha\)（第 10 章） | 单胎侧向力；单胎侧偏角 | N；rad | (S44) |
| \(B_{\rm M},C_{\rm M},D_{\rm M},E_{\rm M}\) | 魔术公式的刚度、形状、峰值、曲率因子 | rad\(^{-1}\)、—、N、— | (S44) |
| \(\mu_{\rm p}\)；\(\mu_{\rm p,nom}\)；\(s_\mu\) | 峰值附着系数；名义值；载荷敏感性 | — | (S44) |
| \(\alpha_j\)（第 10 章）；\(\alpha_{{\rm ss},j}\)；\(\sigma_{\alpha,j}\)（\(\sigma_\alpha\)）；\(U_j\) | 第 \(j\) 轴滞后侧偏角；瞬时侧偏角；轮胎松弛长度；本车纵速 | rad；rad；m；m/s | 第 10.3 节 |
| \(f_{\rm rr}\) | 滚阻系数 | — | 第 10.3 节 |
| \(h_{\rm cg},B_{\rm t},F_{\rm axle}\) | 质心高度、轮距、轴侧向力 | m、m、N | 第 10.3 节 |

### A.11 在线辨识（第 9 章）

| 符号 | 含义 | 单位 | 定义处 |
|---|---|---|---|
| \(\boldsymbol z=[v_{y1},r_1]^T\) | 不带挂牵引车的状态 | m/s；rad/s | (S37b) |
| \(L^{0}_{1,\rm eq}\)；\(c\) | 不带挂的等效轴距；轴组附加的稳态横向力系数 \(C_{1r}\lambda_{1r}^2/L_1\)（乘 \(r_1/U\)） | m；N·m/rad | (S37c) |
| \(t_n,t_k\) | 该回归最新一条记录的时刻、第 \(k\) 条记录的时刻 | s | (S38) |
| \(K\)；\(K_c,\sigma_c\)；\(K_B,\sigma_B\)；\(\hat K,\sigma\) | 梯度（\(K_{\rm us}\) 或 \(K_{\rm ar}\)）；起点值与标准差；回归值与标准差；融合值与标准差 | rad·s²/m | (S39) |
| \(\sigma_\ell\) | \(\ell\) 的后验标准差 | rad·s²/m | 第 9.4 节 |
| \(W^{\rm old},W^{\rm new}\)；\(D_i^{\rm old},D_i^{\rm new}\)；\(D_{i,\rm A}(W)\) | 变化前、后的轴荷；变化前、后的 \(D_i\)；先验模型在轴荷 \(W\) 下的 \(D_i\) | N；rad·s²/m；rad·s²/m | (S40) |
| \(s_L\)；\(v_i\) | 换载迁移的相对标准差；\(D_i\) 的方差增量 | —；(rad·s²/m)² | (S40) |
| \(D_i^{\rm src},W^{\rm src}\)；\(D_i^{\rm start}\)；\(s_c\) | 构型切换的出发值与其轴荷；新构型的起点值；切换迁移的相对标准差 | rad·s²/m、N；rad·s²/m；— | (S40a) |
| \(\hat m\)；\(m_{2,\rm nom},I_{2,\rm nom}\) | 总质量估计；名义半挂车质量与偏航转动惯量 | kg；kg、kg·m² | (S40b) |

---

## 附录 B 高精度选项：五级流水线（A+B+C+D+E）

本附录是此前的完整方案，接口 `calibrateCorneringStiffness`，与第 6 章使用相同的数据。它由五级组成：A 物理先验给出刚度坐标的均值与协方差；
B 稳态梯度回归定准两个梯度与零偏、标定加速度计；C 用 PSO 在先验框内找全局初值；D 用增广 Kalman 滤波的预测误差法同时估计刚度坐标、
雷达时延和四个偏置；E 在 D 的时延下用 2 s 多步预测误差精修刚度。完整真值上三轴误差 RMS 的 4 组平均为 3.66%（精简方案 4.42%，表 C-1；
附录 B.7 的名义 18 t、雷达 0.5° 数据上为 3.76% 与 4.58%），并给出计入准则差异的协方差。需要更小的 \(C_{2r}\) 偏差或计入模型误差的协方差时使用它（第 0.3 节）。

### B.1 方案 A：物理先验

#### B.1.1 轮胎与整轴

单胎侧偏刚度写成"侧偏系数 × 垂直载荷"，侧偏系数随载荷线性变化（ISO 23373:2024 重型车轮胎模型
采用的形式，参考文献 [21]）：

\[
C_\alpha(F_z)=c_\alpha(F_z)\,F_z,\qquad
c_\alpha(F_z)=c_{\alpha,\rm nom}\Big[1+s_\alpha\Big(\frac{F_z}{F_{z,\rm nom}}-1\Big)\Big],
\tag{B1}
\]

其中 \(F_z\) 为单胎垂直载荷（N），\(C_\alpha\) 为单胎侧偏刚度（N/rad），\(c_\alpha\) 为侧偏系数（rad\(^{-1}\)），
\(c_{\alpha,\rm nom}\) 为名义单胎载荷 \(F_{z,\rm nom}\) 处的侧偏系数，\(s_\alpha=\mathrm d(c_\alpha/c_{\alpha,\rm nom})/\mathrm d(F_z/F_{z,\rm nom})\)
为载荷敏感性（无量纲），\(s_\alpha<0\) 表示递减特性。一根轴（或一个轴组）有 \(n\) 条胎、静载荷 \(W\)（由 (S6)），
载荷均分，每胎 \(W/n\)：

\[
C_{\rm axle}=n\,C_\alpha(W/n).
\tag{B2}
\]

#### B.1.2 转向柔度

转角传感器测的是方向盘转角折算到车轮的角度 \(\delta\)；车轮实际转角 \(\delta_w\) 还要扣除转向系统
在回正力矩下的扭转。记前轴侧向力为 \(F_{1f}\)，前轴轮胎（两胎合计，按 (B2)）的侧偏刚度为 \(C_{1f}^{\rm t}\)（N/rad）。
\(F_{1f}\) 作用在主销后方总拖距 \(n_{\rm t}\)（m，主销后倾拖距 + 轮胎拖距）处，回正力矩为 \(n_{\rm t}F_{1f}\)；
从传感器到车轮的转向系统扭转刚度为 \(K_{\rm st}\)（N·m/rad），扭转角为 \(n_{\rm t}F_{1f}/K_{\rm st}\)。前轮接地点速度方向角为
\((v_{y1}+a_1r_1)/U\)（docs/1 §3.1 (K7)），于是

\[
\delta_w=\delta-\frac{n_{\rm t}F_{1f}}{K_{\rm st}},\qquad F_{1f}=C_{1f}^{\rm t}\Big(\delta_w-\frac{v_{y1}+a_1r_1}{U}\Big).
\]

第一式代入第二式：\(F_{1f}=C_{1f}^{\rm t}\big(\delta-\frac{v_{y1}+a_1r_1}{U}\big)-\dfrac{C_{1f}^{\rm t}n_{\rm t}}{K_{\rm st}}F_{1f}\)，移项得
\(F_{1f}(1+C_{1f}^{\rm t}n_{\rm t}/K_{\rm st})=C_{1f}^{\rm t}\big(\delta-\frac{v_{y1}+a_1r_1}{U}\big)=C_{1f}^{\rm t}\alpha_{1f}\)
（\(\alpha_{1f}\) 按传感器转角 \(\delta\) 计算，(S1)）。与 \(F_{1f}=C_{1f}\alpha_{1f}\) 比较，相对传感器转角的等效刚度为

\[
\boxed{C_{1f}=\frac{C_{1f}^{\rm t}}{1+C_{1f}^{\rm t}n_{\rm t}/K_{\rm st}}.}
\tag{B3}
\]

默认 \(n_{\rm t}=0.05\) m、\(K_{\rm st}=10^5\) N·m/rad，\(C_{1f}^{\rm t}\approx297\) kN/rad 时
\(C_{1f}^{\rm t}n_{\rm t}/K_{\rm st}=297\times10^3\times0.05/10^5=0.149\)，等效刚度降低 \(1-1/1.149=13\%\)。
转向柔度总是增加不足转向（\(C_{1f}\) 变小，\(D_{1f}\) 变大）。(B3) 是准静态关系，适用于远低于转向系统固有频率的转向输入。

#### B.1.3 先验协方差

设各轴 \(\ln C_i\) 相互独立、标准差为 \(\sigma_{\ln C}\)（`relativeStd`，默认 0.25，即每个刚度约 25% 的相对不确定度）。由
\(\ln D_i=\ln W_i-\ln g-\ln C_i\)（\(W_i\) 视为已知），\(\delta\ln D_i=-\delta\ln C_i\)；一阶近似 \(\delta\ln D_i=\delta D_i/D_i\)，
即 \(\delta D_i=-D_i\,\delta\ln C_i\)，所以 \(\operatorname{Var}D_i=D_i^2\sigma_{\ln C}^2\)、各 \(D_i\) 互不相关：

\[
\operatorname{Cov}(\boldsymbol D)=\sigma_{\ln C}^2\operatorname{diag}(D_{1f}^2,D_{1r}^2,D_{2r}^2),
\tag{B4}
\]
\[
\operatorname{Cov}(\boldsymbol k)=\Pi\operatorname{Cov}(\boldsymbol D)\Pi^T
=\sigma_{\ln C}^2\begin{bmatrix}
D_{1f}^2+D_{1r}^2&-D_{1r}^2&-D_{1r}^2\\
-D_{1r}^2&D_{1r}^2+D_{2r}^2&D_{1r}^2\\
-D_{1r}^2&D_{1r}^2&D_{1r}^2
\end{bmatrix}.
\tag{B5}
\]

逐元素核对（\(\operatorname{Cov}(\boldsymbol D)\) 为对角阵，所以 \(\operatorname{Cov}(\boldsymbol k)_{pq}=\sum_m\Pi_{pm}\Pi_{qm}\operatorname{Var}D_m\)，
\(m\) 依次取 \(1f,1r,2r\)）：\(\operatorname{Var}K_{\rm us}=(1)^2D_{1f}^2+(-1)^2D_{1r}^2\)，\(\operatorname{Var}K_{\rm ar}=D_{1r}^2+D_{2r}^2\)，
\(\operatorname{Var}\ell=D_{1r}^2\)（均乘 \(\sigma_{\ln C}^2\)）；\(\operatorname{Cov}(K_{\rm us},K_{\rm ar})=(-1)(1)D_{1r}^2\sigma_{\ln C}^2\)；
\(\operatorname{Cov}(K_{\rm us},\ell)=(-1)(1)D_{1r}^2\sigma_{\ln C}^2\)；\(\operatorname{Cov}(K_{\rm ar},\ell)=(1)(1)D_{1r}^2\sigma_{\ln C}^2\)。
取对数正态的理由：刚度必须为正，误差以相对量表述，"25%"在三根轴上含义一致。

#### B.1.4 默认值与数值

| 轴 | 胎数 | \(F_{z,\rm nom}\) [kN] | \(c_{\alpha,\rm nom}\) [1/rad] | \(s_\alpha\) |
|---|---|---|---|---|
| 牵引车前轴 | 2 | 36 | 5.7（约 0.1/°） | −0.2 |
| 牵引车后轴（双胎） | 4 | 33 | 5.7 | −0.2 |
| 半挂车三轴组（宽基单胎） | 6 | 44 | 5.7 | −0.2 |

名义车逐步计算（静载荷取第 3.2 节的数值）：

- 前轴：每胎 \(F_z=49.05/2=24.53\) kN，\(F_z/F_{z,\rm nom}-1=-0.319\)，\(c_\alpha=5.7[1+(-0.2)(-0.319)]=6.063\ \mathrm{rad^{-1}}\)，
  两胎合计 \(C_{1f}^{\rm t}=2\times6.063\times24.53=297.4\) kN/rad，经 (B3) 得 \(C_{1f}=297.4/1.149=258.9\) kN/rad；
- 后轴：每胎 \(105.11/4=26.28\) kN，\(c_\alpha=5.7[1+(-0.2)(-0.204)]=5.932\)，\(C_{1r}=4\times5.932\times26.28=623.5\) kN/rad；
- 半挂车轴组：每胎 \(100.90/6=16.82\) kN，\(c_\alpha=5.7[1+(-0.2)(-0.618)]=6.404\)，\(C_{2r}=6\times6.404\times16.82=646.2\) kN/rad。

相对真值车（第 10 章）误差 +15.1%、+6.5%、−10.8%。由 (S8)：\(D_{1f}=1.106\)、\(D_{1r}=0.985\)、\(D_{2r}=0.912\)°/(m/s²)，
对应坐标 \(K_{\rm us}=0.122\)、\(K_{\rm ar}=0.073\)、\(\ell=0.985\)°/(m/s²)；由 (B5)，1σ 为
\(0.25\sqrt{1.106^2+0.985^2}=0.370\)、\(0.25\sqrt{0.985^2+0.912^2}=0.336\)、\(0.25\times0.985=0.246\)°/(m/s²)：
**先验几乎不约束两个梯度**（σ 是梯度本身的 3–5 倍），真值都落在 0.5σ 以内。

替换默认值的途径（按可靠度排序）：轮胎供应商在工作载荷下的侧偏刚度或 ISO 23373 参数；台架实测；
同型车的历史标定。对数据越有把握，`relativeStd` 设得越小。

### B.2 方案 B：稳态梯度回归

#### B.2.1 准稳态判据

"记录"指参与回归的一个数据点 \((x,z)\)（定义见 (B6)、(B11)）。一条转角记录在时刻 \(t\) 生成的条件是其前
\(W_{\rm s}=1.5\) s（准稳态窗口长度）内：每个样本 \(U\ge8\) m/s、\(\lvert a\rvert\le2.2\ \mathrm{m/s^2}\)；窗口内极差
（最大值减最小值）\(r_{1,\rm m}\) 不超过 0.6°/s、\(a\) 不超过 0.3 m/s²、\(U\) 不超过 0.5 m/s；与上一条记录相隔至少 0.25 s。
一条铰接角记录对应一帧雷达：记该帧的到达时刻为 \(t_{\rm arr}\)，名义扫描时刻
\(t_s=t_{\rm arr}-\tau_{\rm nom}\)（\(\tau_{\rm nom}\) 为配置的名义时延 `lidarDelay`：方案 B 在 D 级估计 \(\bar\tau\) 之前运行；在线层取标定值），要求 \([t_s-W_{\rm s}-T_{\rm settle},\ t_s+\tau_{\rm jit}]\) 内准稳态
（\(T_{\rm settle}=1.0\) s 留给半挂车偏航衰减，\(\tau_{\rm jit}=0.15\) s 为时延波动的半幅，覆盖扫描时刻的不确定），
车辆通道在 \(t_s\) 处线性插值。

#### B.2.2 回归模型

传感器模型（(B14) 去掉噪声）：转角 \(\delta_{\rm m}=\delta+\delta_0\)，横摆角速度 \(r_{1,\rm m}=r_1+b_r\)，铰接角
\(\phi_{\rm m}=\phi(t_s)+\phi_0\)；\(\delta_0,b_r,\phi_0\) 为三个零偏（rad、rad/s、rad），\(b_r\) 取静止标定值（附录 B.2.6）。
加速度计经 (B11) 校正得侧向加速度 \(a\)。把 \(\delta=\delta_{\rm m}-\delta_0\)、\(r=r_{1,\rm m}-b_r\)、\(\phi=\phi_{\rm m}-\phi_0\)
代入 (S14)：\(\delta_{\rm m}-\delta_0-L_{1,\rm eq}(r_{1,\rm m}-b_r)/U=K_{\rm us}a\)，\(\phi_{\rm m}-\phi_0-L_{\rm ar,eq}(r_{1,\rm m}-b_r)/U=K_{\rm ar}a\)，
把零偏移到右边：

\[
\boxed{
\begin{aligned}
z_1&\equiv\delta_{\rm m}-L_{1,\rm eq}\frac{r_{1,\rm m}-b_r}{U}=\delta_0+K_{\rm us}a+\varepsilon_1,\\
z_2&\equiv\phi_{\rm m}-L_{\rm ar,eq}\frac{r_{1,\rm m}-b_r}{U}=\phi_0+K_{\rm ar}a+\varepsilon_2 .
\end{aligned}}
\tag{B6}
\]

\(z_1,z_2\)（rad）为由传感器算出的回归左边，\(\varepsilon_1,\varepsilon_2\) 为残差（量测噪声与偏离稳态、线性的模型误差）。
两条都是直线：截距是零偏，斜率是梯度。回归量 \(a\) 本身带噪声（变量误差），最小二乘斜率按因子
\(\sigma_x^2/(\sigma_x^2+\sigma_a^2)\) 衰减，\(\sigma_x\approx1.3\ \mathrm{m/s^2}\) 为回归量真值在数据中的分布宽度（标准差），
\(\sigma_a=0.05\ \mathrm{m/s^2}\) 为加速度计噪声标准差：因子 \(1.69/(1.69+0.0025)=0.9985\)，可忽略。

#### B.2.3 最小二乘解

把 (B6) 两式（及 (B11) 的标定式）统一记为直线 \(z=o+Kx\)：\(z\) 为回归左边，\(x\) 为回归量（(B6) 中 \(x=a\)），
\(o\) 为截距，\(K\) 为斜率。第 \(k\) 条记录 \((x_k,z_k)\) 的权为 \(w_k>0\)（离线 \(w_k=1\)，在线见附录 B.2.4）。最小化
\(\sum_kw_k(z_k-o-Kx_k)^2\)，对 \(o\)、\(K\) 求偏导并令其为零，得法方程。记 \(N_0=\sum w_k\)、\(N_1=\sum w_kx_k\)、
\(N_2=\sum w_kx_k^2\)、\(M_0=\sum w_kz_k\)、\(M_1=\sum w_kx_kz_k\)，法方程矩阵 \(N=\begin{bmatrix}N_0&N_1\\N_1&N_2\end{bmatrix}\)：
\(N\begin{bmatrix}o\\K\end{bmatrix}=\begin{bmatrix}M_0\\M_1\end{bmatrix}\)。由克莱姆法则：

\[
\Delta_N=N_0N_2-N_1^2,\qquad K=\frac{N_0M_1-N_1M_0}{\Delta_N},\qquad o=\frac{N_2M_0-N_1M_1}{\Delta_N}.
\tag{B7}
\]

残差平方和展开为
\(\mathrm{SSR}=\sum w(z-o-Kx)^2=\sum wz^2-2(oM_0+KM_1)+(o^2N_0+2oKN_1+K^2N_2)=\sum wz^2-2[o,K][M_0,M_1]^T+[o,K]N[o,K]^T\)；
由法方程 \(N[o,K]^T=[M_0,M_1]^T\)，最后一项等于 \([o,K][M_0,M_1]^T\)，所以 \(\mathrm{SSR}=\sum wz^2-oM_0-KM_1\)。
参数估计的协方差为 \(\hat\sigma^2N^{-1}\)，\(N^{-1}=\Delta_N^{-1}\begin{bmatrix}N_2&-N_1\\-N_1&N_0\end{bmatrix}\)，扣除两个参数的自由度估计残差方差，于是

\[
\hat\sigma^2=\frac{\mathrm{SSR}}{N_0-2},\qquad
\operatorname{Var}K=\hat\sigma^2\frac{N_0}{\Delta_N},\quad
\operatorname{Var}o=\hat\sigma^2\frac{N_2}{\Delta_N},\quad
\operatorname{Cov}(o,K)=-\hat\sigma^2\frac{N_1}{\Delta_N}.
\tag{B8}
\]

有效条件：\(N_0\ge20\)（`minimumWeight`），左、右转（\(x>0.3\)、\(x<-0.3\)，`sideThreshold`）的权和各至少 5（`minimumSideWeight`）；遗忘时这些都是衰减后的权和。
数值保护：\(N_0>2\) 且 \(\Delta_N>10^{-12}N_0\max(N_2,10^{-300})\) 时才求解，SSR 取 \(\max(\mathrm{SSR},0)\)。相邻记录误差相关，(B8) 偏乐观。
(B8) 只在等权（\(w_k=1\)）时是估计量的抽样协方差。遗忘时（附录 B.2.4），常参数假设下的抽样协方差为 \(\sigma^2N^{-1}\big(\sum_kw_k^2\boldsymbol\psi_k\boldsymbol\psi_k^T\big)N^{-1}\)
（\(\boldsymbol\psi_k=[1,x_k]^T\)），由 \(w_k^2\le w_k\) 它不大于 \(\sigma^2N^{-1}\)；此时 (B8) 应理解为参数随机游走意义下的跟踪协方差，偏保守
（二次校核的蒙特卡洛中，\(T_f=600\) s 时 (B8) 约为实测方差的 1.9 倍），第 9.3 节的融合中回归因此权重偏小。

#### B.2.4 遗忘与递推最小二乘

在线用按时间指数遗忘的权：在第 \(n\) 条记录的时刻 \(t_n\)，第 \(k\) 条记录（\(k\le n\)）的权为
\(w_k(t_n)=e^{-(t_n-t_k)/T_f}\)，\(T_f\)（s）为遗忘时间常数。由
\(w_k(t_n)=e^{-(t_n-t_{n-1})/T_f}w_k(t_{n-1})\)（\(k<n\)）与 \(w_n(t_n)=1\)，附录 B.2.3的累加量可递推。记回归向量
\(\boldsymbol\psi_n=[1,x_n]^T\)、\(\boldsymbol M=[M_0,M_1]^T\)，则 \(N=\sum w_k\boldsymbol\psi_k\boldsymbol\psi_k^T\)、\(\boldsymbol M=\sum w_k\boldsymbol\psi_kz_k\)，

\[
N(t_n)=\zeta_nN(t_{n-1})+\boldsymbol\psi_n\boldsymbol\psi_n^T,\quad
\boldsymbol M(t_n)=\zeta_n\boldsymbol M(t_{n-1})+\boldsymbol\psi_nz_n,\qquad
\zeta_n=e^{-(t_n-t_{n-1})/T_f}\ (\text{遗忘因子}).
\tag{B9}
\]

令 \(P_n=N(t_n)^{-1}\)、\(\boldsymbol\theta_n=[o,K]^T_n=P_n\boldsymbol M(t_n)\)。对 (B9) 第一式用矩阵求逆引理
\((\zeta N+\boldsymbol\psi\boldsymbol\psi^T)^{-1}=\zeta^{-1}\big[N^{-1}-N^{-1}\boldsymbol\psi(\zeta+\boldsymbol\psi^TN^{-1}\boldsymbol\psi)^{-1}\boldsymbol\psi^TN^{-1}\big]\)，
记增益 \(\boldsymbol g_n=P_{n-1}\boldsymbol\psi_n/(\zeta_n+\boldsymbol\psi_n^TP_{n-1}\boldsymbol\psi_n)\)，得 \(P_n=(P_{n-1}-\boldsymbol g_n\boldsymbol\psi_n^TP_{n-1})/\zeta_n\)。
由此可验证 \(P_n\boldsymbol\psi_n=\big[P_{n-1}\boldsymbol\psi_n-\boldsymbol g_n(\boldsymbol\psi_n^TP_{n-1}\boldsymbol\psi_n)\big]/\zeta_n=\boldsymbol g_n\)
（把 \(P_{n-1}\boldsymbol\psi_n=\boldsymbol g_n(\zeta_n+\boldsymbol\psi_n^TP_{n-1}\boldsymbol\psi_n)\) 代入）。再由 (B9) 第二式与
\(\zeta_n\boldsymbol M(t_{n-1})=\zeta_nN(t_{n-1})\boldsymbol\theta_{n-1}=\big(N(t_n)-\boldsymbol\psi_n\boldsymbol\psi_n^T\big)\boldsymbol\theta_{n-1}\)：
\(\boldsymbol\theta_n=P_n\big(N(t_n)-\boldsymbol\psi_n\boldsymbol\psi_n^T\big)\boldsymbol\theta_{n-1}+P_n\boldsymbol\psi_nz_n=\boldsymbol\theta_{n-1}-\boldsymbol g_n\boldsymbol\psi_n^T\boldsymbol\theta_{n-1}+\boldsymbol g_nz_n\)。这就是遗忘因子为 \(\zeta_n\) 的递推最小二乘：

\[
\boldsymbol g_n=\frac{P_{n-1}\boldsymbol\psi_n}{\zeta_n+\boldsymbol\psi_n^TP_{n-1}\boldsymbol\psi_n},\quad
\begin{bmatrix}o\\K\end{bmatrix}_n=\begin{bmatrix}o\\K\end{bmatrix}_{n-1}+\boldsymbol g_n\Big(z_n-\boldsymbol\psi_n^T\begin{bmatrix}o\\K\end{bmatrix}_{n-1}\Big),\quad
P_n=\frac{P_{n-1}-\boldsymbol g_n\boldsymbol\psi_n^TP_{n-1}}{\zeta_n}.
\tag{B10}
\]

代码保留信息形式 (B9)，每次直接解 (B7)：数值上更稳，且能给出 (B8)。衰减在加入第 \(n\) 条记录时施加于全部累加量（\(N_0,N_1,N_2,M_0,M_1,\sum wz^2\) 与左、右转的权和），
评估时不再衰减，所以 (B8) 与有效条件都以最新记录的时刻 \(t_n\) 为参照；\(t_n\) 对转角回归（及加速度计标定）取采样时刻，对铰接角回归取名义扫描时刻 \(t_s\)。
时刻早于上一条记录的记录（乱序到达的雷达帧）不衰减已有累加量，直接以权 1 加入。离线 \(T_f=\infty\)（`GradientRegressionConfig` 的默认值）；在线默认 600 s
（`defaultOnlineGradient()`，`OnlineIdentifierConfig` 与 `OnlineAdapterConfig` 都用它）。

#### B.2.5 加速度计：比例、零偏与横坡

**侧倾污染。** 比力（加速度减去重力加速度，加速度计测量的量）在牵引车 \(y_1\) 轴上的分量记为 \(f_{y1}\)（m/s²）。
转弯时车身向弯道外侧侧倾，侧倾角为 \(k_{\rm r}f_{y1}\)（\(k_{\rm r}\) 为侧倾梯度，rad/(m/s²)）。固连车身的加速度计 \(y\) 轴随车身
倾斜，其正方向（弯道内侧）被抬高 \(k_{\rm r}f_{y1}\)，于是在水平比力 \(f_{y1}\) 之外还感受到竖直比力 \(g\)（静止时加速度计读到向上的
\(g\)）的分量：读数为 \(f_{y1}\cos(k_{\rm r}f_{y1})+g\sin(k_{\rm r}f_{y1})\approx f_{y1}+gk_{\rm r}f_{y1}=(1+gk_{\rm r})f_{y1}\)（小角度）。
加上零偏 \(b_a\) 与白噪声 \(n_a\)：

\[
\boxed{a_{{\rm m},y1}=c_af_{y1}+b_a+n_a,\quad c_a=1+gk_{\rm r};\qquad
a=\frac{a_{{\rm m},y1}-b_a}{c_a};\qquad
\text{平路准稳态：}\ a_{{\rm m},y1}=b_a+c_a\,U(r_{1,\rm m}-b_r).}
\tag{B11}
\]

\(c_a\) 为加速度计比例因子，第二式是校正公式。最后一式是标定回归：平路上重力没有 \(y_1\) 分量，比力等于加速度，
稳态 \(\dot v_{y1}=0\) 时由 docs/2 §4 (D32) \(f_{y1}=a_{y1}=Ur_1\)，再用 \(r_1=r_{1,\rm m}-b_r\)。仿真取
\(k_{\rm r}=0.006\) rad/(m/s²)（约 0.34°/(m/s²)），\(c_a=1+9.81\times0.006=1.0589\)，标定得 1.0577。

**横坡。** 横坡角 \(\gamma_{\rm b}\)（rad）时，重力在路面平面内的分量 \(g_{\rm b}=g\sin\gamma_{\rm b}\)（m/s²，称面内横坡场，
沿 \(\boldsymbol e_{y1}\) 向左为正）作用在两车质心上。加速度计感受不到重力，读到 \(f_{y1}=a_{y1}-g_{\rm b}\)；每个车体的牛顿方程为
\(m\,a_{y}=\sum F+mg_{\rm b}\)，即轮胎力与铰接力平衡的恰好是 \(m(a_{y}-g_{\rm b})\)：把第 3.2、3.4 节的推导中 \(a\) 换成
\(a_{y1}-g_{\rm b}\)，每一步照样成立，所以

\[
F_i=\frac{W_i}{g}\,f_{y1},\qquad\text{(S10)、(S11)、(S14) 中的 } a \text{ 换成 } f_{y1} \text{ 后在横坡上仍成立}.
\tag{B12}
\]

第一式对单轴成立；有轴组时轴力按 (S13c)，其中 \(a\) 换成 \(f_{y1}\)、附加的 \(r/U\) 项不变，(S14) 的结论相同。
(S9) 是纯运动学，与横坡无关。推论：标定 (B11) 必须在平路上做；回归 (B6) 的回归量必须用加速度计而不是 \(Ur\)，这样方案 B 在有横坡的公共道路上仍然无偏。

**标定流程（`calibrateCorneringStiffness`）。** 每条转角记录同时生成一条标定记录 \((x,z)=\big(U(r_{1,\rm m}-b_r),\ a_{{\rm m},y1}\big)\)（同一门控与抽稀，门控用当时配置的比例与零偏校正的 \(a\)），
按 (B7)(B8) 拟合 (B11) 最后一式。第一遍以配置的 `gradient.accelerometerScale`、`gradient.accelerometerBias`（默认 1、0）对全部段回归；`calibrateAccelerometer` 为 true、
标定拟合有效且斜率 > 0 时，取斜率为 \(c_a\)、截距为 \(b_a\)，用校正后的 \(a\) 第二遍重做全部回归（门控随之变化），结果中的标定拟合保留第一遍的。否则沿用第一遍的结果，
`accelerometerCalibrated` 为 false，D、E 级用配置的 `prediction.accelerometerScale` 与 `prediction.initialOffsets[2]`。离线回归每段开始时清空准稳态窗口与待处理的雷达帧，
累加量跨段保留；在线回归不分段，只在起步或换载时整体清空。

#### B.2.6 陀螺零偏

若不扣除 \(b_r\)，把 \(r_{1,\rm m}=r_1+b_r\) 直接当作 \(r_1\) 使用：\(z_1=\delta_{\rm m}-L_{1,\rm eq}r_{1,\rm m}/U=(\delta-L_{1,\rm eq}r_1/U)+\delta_0-L_{1,\rm eq}b_r/U\)，第一个括号由 (S14) 等于 \(K_{\rm us}a\)；加速度计标定式
\(a_{{\rm m},y1}=b_a+c_aUr_1=b_a+c_aU(r_{1,\rm m}-b_r)\)。于是

\[
z_1=\delta_0-\frac{L_{1,\rm eq}b_r}{U}+K_{\rm us}a,\qquad
a_{{\rm m},y1}=(b_a-c_aUb_r)+c_aUr_{1,\rm m}.
\tag{B13}
\]

转角回归的截距随车速变化；加速度计标定的截距被拉偏 \(c_aUb_r\)（\(b_r=0.15\)°/s \(=2.62\times10^{-3}\) rad/s、15 m/s 时为
\(1.0589\times15\times2.62\times10^{-3}=0.042\ \mathrm{m/s^2}\)，与零偏本身同量级）。所以陀螺零偏必须来自**静止标定**：停车 30 s 取均值，
20 Hz 下 600 个样本、陀螺噪声 0.1°/s，均值的标准差 \(0.1/\sqrt{600}=0.004\)°/s，经 \(c_aU\) 泄漏到加速度计截距约 0.001 m/s²。
方案 D、E 中 \(b_r\) 仍是状态，先验均值取静止标定值；先验标准差由配置 `prediction.yawRateBiasStd` 给出，默认 0.5°/s（相当于未知），用静止标定值时应改为其精度（本研究 0.02°/s）。

#### B.2.7 雷达时延

雷达帧的真实扫描时刻与名义扫描时刻相差 \(\Delta\tau\)（平均时延误差与抖动之和）时，读数误差为 \(\dot\phi\,\Delta\tau\)（一阶）。
准稳态下 \(\dot\phi\approx0\)，所以误差 \(\approx0\)；窗口向后延伸 \(\tau_{\rm jit}\)，保证真实扫描时刻可能落入的区间都是稳态的。
方案 B 不需要知道准确时延。

### B.3 方案 D：预测误差法

方案 D 从瞬态数据中拿到 \(\ell\)，同时处理测不到的 \(v_{y1},r_2\)、带时延的雷达和四个传感器偏置：
把 docs/1 §6 (K27) 的线性模型写成增广的 Kalman 预测器，以新息（量测减去其一步预测）的负对数似然为准则。传感器模型：

\[
\delta_{\rm m}=\delta+\delta_0+n_\delta,\quad
r_{1,\rm m}=r_1+b_r+n_r,\quad
a_{{\rm m},y1}=c_af_{{\rm imu},y1}+b_a+n_a,\quad
\phi_{\rm m}=\phi(t_{\rm arr}-\bar\tau-\tilde\tau_j)+\phi_0+n_\phi .
\tag{B14}
\]

\(n_\delta,n_r,n_a,n_\phi\) 为相互独立的零均值白噪声，标准差记为 \(\sigma_\delta,\sigma_r,\sigma_a,\sigma_\phi\)；\(c_a,b_a\) 为加速度计比例与零偏
（(B11)），\(f_{{\rm imu},y1}\) 为加速度计安装点的比力（(B25)）；第 \(j\) 帧雷达在 \(t_{\rm arr}\) 到达，真实时延为 \(\bar\tau+\tilde\tau_j\)，
\(\bar\tau\) 为平均时延（待估），\(\tilde\tau_j\) 是第 \(j\) 帧时延相对均值的随机偏差。

#### B.3.1 横坡与均匀侧向场

两车都受到沿 \(\boldsymbol e_{y1}\) 的均匀面内场 \(g_{\rm b}\)（单位质量的力，附录 B.2.5）：作用在牵引车质心的 \(m_1g_{\rm b}\) 与
作用在半挂车质心的 \(m_2g_{\rm b}\)（线性化后其沿 \(y_2\) 轴的分量为 \(m_2g_{\rm b}\cos\phi\approx m_2g_{\rm b}\)）。把它们加入
docs/1 §3.2 (K8)：牵引车横向式右边加 \(m_1g_{\rm b}\)，半挂车横向式右边加 \(m_2g_{\rm b}\)；两个力都过各自质心，偏航式不变。
再按第 2.1 节的组合得到 (S2) 右边的增量：第一行（两车横向式之和）加 \((m_1+m_2)g_{\rm b}\)；第二行（牵引车偏航式减 \(d_1\) 乘半挂车横向式）
加 \(-d_1m_2g_{\rm b}\)；第三行（半挂车偏航式减 \(a_2\) 乘半挂车横向式）加 \(-a_2m_2g_{\rm b}\)。这个增量列恰好是 \(M_e\)（docs/1 §5.1 (K17)）
的第一列乘 \(g_{\rm b}\)，于是（\(\boldsymbol e_1=[1,0,0]^T\)）

\[
\boldsymbol Q_{\rm b}=g_{\rm b}\begin{bmatrix}m_1+m_2\\-m_2d_1\\-m_2a_2\end{bmatrix}=g_{\rm b}M_e\boldsymbol e_1
\ \Longrightarrow\ M_e\dot{\boldsymbol\eta}=K_e\boldsymbol\eta+\boldsymbol k_\phi\phi+\boldsymbol G_e\delta+g_{\rm b}M_e\boldsymbol e_1
\ \Longrightarrow\ \dot{\boldsymbol\eta}=M_e^{-1}(K_e\boldsymbol\eta+\boldsymbol k_\phi\phi+\boldsymbol G_e\delta)+g_{\rm b}\boldsymbol e_1 .
\tag{B15}
\]

（方程见 docs/1 §5 (K16)；\(K_e\) 见 §5.2 (K18)；\(\boldsymbol k_\phi,\boldsymbol G_e\) 见 §5.3 (K19)。）

**均匀场只进入 \(\dot v_{y1}\)，增益为 1，不引起转动。** 第 10 章真值车的非线性方程同样满足：场项恰好是
质量矩阵第一列乘 \(g_{\rm b}\)。\(g_{\rm b}\) 建模为随机游走，吸收横坡以及其他慢变的均匀侧向扰动。

#### B.3.2 增广状态

\[
\boxed{\boldsymbol x_{\rm a}=[\,v_{y1},\ r_1,\ r_2,\ \phi,\ g_{\rm b},\ \delta_0,\ b_r,\ b_a,\ \phi_0\,]^T,}
\tag{B16}
\]
\[
\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+\boldsymbol B_p(\delta_{\rm m}-\delta_0)+\boldsymbol e_1g_{\rm b}+\boldsymbol w_p,\qquad
\dot g_{\rm b}=w_{\rm b},\qquad \dot\delta_0=\dot b_r=\dot b_a=\dot\phi_0=0,
\tag{B17}
\]

\(\boldsymbol x_p=[v_{y1},r_1,r_2,\phi]^T\) 即 docs/1 §5.4 (K20)，是 \(\boldsymbol x_{\rm a}\) 的前四个分量；\(A_p(\boldsymbol k,U)\)、
\(\boldsymbol B_p(\boldsymbol k,U)\) 即 docs/1 §6 (K27)（刚度由 \(\boldsymbol k\) 经 (S12) 逆映射得到，含 (S13b) 轴组项），\(\boldsymbol e_1\) 为四维单位向量
\([1,0,0,0]^T\)（由 (B15)，\(g_{\rm b}\) 只进入 \(\dot v_{y1}\)；第四行 \(\dot\phi=r_1-r_2\) 不受影响）。由 (B14)，车轮转角为
\(\delta=\delta_{\rm m}-\delta_0\)（忽略 \(n_\delta\)），所以转角量测 \(\delta_{\rm m}\) 作输入、\(\delta_0\) 作状态。\(\boldsymbol w_p\) 为四维过程噪声
（白噪声，附录 B.3.3的 \(Q_c\)），\(w_{\rm b}\) 为横坡场的随机游走驱动噪声。四个偏置作为常值状态，由 Kalman 滤波解析地积分掉。

#### B.3.3 一阶保持离散化

采样周期为 \(\Delta\)（试验场 0.02 s，量产 0.05 s），第 \(k\) 次采样时刻为 \(t_k\)，记 \(u_k\equiv\delta_{{\rm m},k}\) 为该时刻的转角量测。
两次采样 \(t_k\)、\(t_k+\Delta\) 之间把转角线性插值（一阶保持）：\(u(t)=u_k+s_k(t-t_k)\)，\(s_k=(u_{k+1}-u_k)/\Delta\) 为斜率。
暂不计过程噪声与 \(\delta_0\)（后面单独加入），把 (B17) 写成 \(\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+\boldsymbol e_1g_{\rm b}+\boldsymbol B_pu(t)\)，
\(g_{\rm b}\) 在一步内视为常数。线性常微分方程的常数变易公式（以 \(t'=t-t_k\) 为积分变量）：

\[
\boldsymbol x_p(\Delta)=e^{A_p\Delta}\boldsymbol x_p(0)+\int_0^\Delta e^{A_p(\Delta-t')}\big[\boldsymbol e_1g_{\rm b}+\boldsymbol B_p(u_k+s_kt')\big]dt'
=\Phi\boldsymbol x_p(0)+\boldsymbol\Gamma_{\rm b}g_{\rm b}+\boldsymbol\Gamma_0u_k+\boldsymbol\Gamma_1s_k,
\tag{B18}
\]
\[
\Phi=e^{A_p\Delta},\quad
\boldsymbol\Gamma_{\rm b}=\int_0^\Delta e^{A_pt'}dt'\,\boldsymbol e_1,\quad
\boldsymbol\Gamma_0=\int_0^\Delta e^{A_pt'}dt'\,\boldsymbol B_p,\quad
\boldsymbol\Gamma_1=\int_0^\Delta e^{A_p(\Delta-t')}\boldsymbol B_pt'\,dt'
\tag{B19}
\]

（\(\boldsymbol\Gamma_{\rm b},\boldsymbol\Gamma_0\) 由换元 \(t''=\Delta-t'\)：\(\int_0^\Delta e^{A_p(\Delta-t')}dt'=\int_0^\Delta e^{A_pt''}dt''\) 得到；
\(\boldsymbol\Gamma_1\) 中的 \(t'\) 来自 \(u(t)\) 的斜率项 \(s_kt'\)。）\(\Phi\)（4×4）为状态转移矩阵，\(\boldsymbol\Gamma_{\rm b},\boldsymbol\Gamma_0,\boldsymbol\Gamma_1\)
（4×1）分别为横坡场、转角、转角斜率的输入增益。四个量用一次 7×7 矩阵指数同时得到：令 \(\boldsymbol x_\Xi=[\boldsymbol x_p;g_{\rm b};u;s]\)
（7 维，\(u\)、\(s\) 为一步内的转角与斜率），它满足 \(\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+\boldsymbol e_1g_{\rm b}+\boldsymbol B_pu\)、
\(\dot g_{\rm b}=0\)、\(\dot u=s\)、\(\dot s=0\)，即 \(\dot{\boldsymbol x}_\Xi=\Xi\boldsymbol x_\Xi\)（\(\Xi\) 为 7×7 生成矩阵），其解为 \(\boldsymbol x_\Xi(\Delta)=e^{\Xi\Delta}\boldsymbol x_\Xi(0)\)：

\[
\Xi=\begin{bmatrix}A_p&\boldsymbol e_1&\boldsymbol B_p&\boldsymbol 0\\
0&0&0&0\\0&0&0&1\\0&0&0&0\end{bmatrix},\qquad
e^{\Xi\Delta}=\begin{bmatrix}\Phi&\boldsymbol\Gamma_{\rm b}&\boldsymbol\Gamma_0&\boldsymbol\Gamma_1\\
0&1&0&0\\0&0&1&\Delta\\0&0&0&1\end{bmatrix}.
\tag{B20}
\]

\(e^{\Xi\Delta}\) 的下三块行由 \(g_{\rm b}\)、\(s\) 不变、\(u(\Delta)=u_k+\Delta s_k\) 直接得到；第一块行与 (B18) 比较（解唯一），
即为 \(\Phi,\boldsymbol\Gamma_{\rm b},\boldsymbol\Gamma_0,\boldsymbol\Gamma_1\)。代码用 `matrixExponential` 计算 \(e^{\Xi\Delta}\)（第 11.3 节；增广矩阵指数法见 Van Loan，参考文献 [28]）。

再加入常值 \(\delta_0\)：输入为 \(u-\delta_0\)，\(\delta_0\) 不随时间变化，只改变常数部分 \(u_k\)，所以贡献 \(-\boldsymbol\Gamma_0\delta_0\)
（斜率 \(s_k\) 由量测差分算出，不含 \(\delta_0\)）。按 (B16) 的分块 \([\boldsymbol x_p;g_{\rm b};\delta_0;b_r;b_a;\phi_0]\)，9 维转移矩阵与预测式为

\[
\Phi_{\rm a}=\begin{bmatrix}\Phi&\boldsymbol\Gamma_{\rm b}&-\boldsymbol\Gamma_0&0&0&0\\
0&1&0&0&0&0\\0&0&1&0&0&0\\0&0&0&1&0&0\\0&0&0&0&1&0\\0&0&0&0&0&1\end{bmatrix},\qquad
\boldsymbol x_{{\rm a},k+1}^-=\Phi_{\rm a}\boldsymbol x_{{\rm a},k}^++\begin{bmatrix}\boldsymbol\Gamma_0\\0\end{bmatrix}u_k+\begin{bmatrix}\boldsymbol\Gamma_1\\0\end{bmatrix}s_k ,
\tag{B20a}
\]

上标 \(-\)、\(+\) 分别表示量测更新前（预测值）、更新后（滤波值），\(\begin{bmatrix}\boldsymbol\Gamma_0\\0\end{bmatrix}\) 表示在
\(\boldsymbol\Gamma_0\) 下补 5 个零成为 9 维列。

一阶保持对分段线性输入是精确的；零阶保持相当于把输入延迟 \(\Delta/2\)，会被误读成动态特性。

**过程噪声。** 连续白噪声 \([\boldsymbol w_p;w_{\rm b}]\) 的功率谱密度为 \(Q_c=\operatorname{diag}(q_v,q_{r1},q_{r2},0,q_{\rm b})\)，
作用在 5 维状态 \([\boldsymbol x_p;g_{\rm b}]\) 上：\(q_v\)（m²/s³）、\(q_{r1},q_{r2}\)（rad²/s³）、\(q_{\rm b}\)（(m/s²)²/s）分别对应
\(v_{y1},r_1,r_2,g_{\rm b}\)，\(\phi\) 由运动学 \(\dot\phi=r_1-r_2\) 精确给出，不加噪声；四个偏置也不加噪声。这 5 维子系统的连续生成元为
\(A_5=\begin{bmatrix}A_p&\boldsymbol e_1\\0&0\end{bmatrix}\)，一步内噪声引起的状态增量为 \(\int_0^\Delta e^{A_5(\Delta-t')}\boldsymbol w(t')dt'\)，
其协方差（白噪声在不同时刻不相关）为 \(\int_0^\Delta e^{A_5(\Delta-t')}Q_ce^{A_5^T(\Delta-t')}dt'=\int_0^\Delta e^{A_5t''}Q_ce^{A_5^Tt''}dt''\)。
用梯形公式近似，两端被积函数为 \(Q_c\)（\(t''=0\)）与 \(\Phi_5Q_c\Phi_5^T\)（\(t''=\Delta\)）：

\[
Q_d\approx\frac\Delta2\big(\Phi_5Q_c\Phi_5^T+Q_c\big),\qquad \Phi_5=e^{A_5\Delta}.
\tag{B21}
\]

梯形公式每步误差 \(O(\Delta^3)\)，远小于对 \(Q_c\) 本身的了解程度。9 维滤波器的过程噪声矩阵把 \(Q_d\) 放在左上 5×5 块，其余为零。

**车速调度。** 每一步的 \(A_p,\boldsymbol B_p\) 及其离散矩阵用该步两端实测车速的均值计算，按 0.01 m/s 分档（低于 `minimumSpeed` = 3 m/s 时取 3 m/s）；
第 \(k+1\) 个采样的加速度计行 (B26) 用第 \(k\to k+1\) 步的 \(A_p,\boldsymbol B_p\)（每段首个采样用它自己车速下的矩阵），(B25) 中的运动学项 \(Ur_1\) 用该采样时刻的实测车速。
恒速试验段上二者的差别可以忽略。

#### B.3.4 量测

每个标量量测写成 \(y=\boldsymbol h^T\boldsymbol x_{\rm a}+c+n\)：\(\boldsymbol h\)（9 维）为量测行向量，\(c\) 为已知项，\(n\) 为零均值噪声、方差 \(R\)；
\(\boldsymbol e_i\) 为 9 维单位向量（按 (B16) 的顺序，\(\boldsymbol e_4\) 取 \(\phi\)，\(\boldsymbol e_9\) 取 \(\phi_0\)，等等）。

**雷达。** 名义扫描时刻 \(t_s=t_{\rm arr}-\bar\tau\)：

\[
y_\phi=\phi(t_s)+\phi_0+n_\phi,\qquad \boldsymbol h_\phi=\boldsymbol e_4+\boldsymbol e_9 .
\tag{B22}
\]

每帧真实时延为 \(\bar\tau+\tilde\tau_j\)，\(\mathrm E\tilde\tau_j=0\)，\(\operatorname{Var}\tilde\tau_j=\sigma_\tau^2\)（\(\sigma_\tau\) 为时延抖动标准差），
\(\tilde\tau_j\) 与 \(n_\phi\) 独立。数据包的值是真实扫描时刻 \(t_s-\tilde\tau_j\) 的铰接角，在 \(t_s\) 处 Taylor 展开：
\(\phi(t_s-\tilde\tau_j)=\phi(t_s)-\tilde\tau_j\dot\phi(t_s)+\tfrac12\tilde\tau_j^2\ddot\phi+\cdots\)。保留一阶项，量测为
\(\phi(t_s)+\phi_0+(n_\phi-\tilde\tau_j\dot\phi)\)，括号内为等效噪声，均值为零，方差为两独立项方差之和，所以等效量测噪声方差为

\[
\boxed{R_\phi=\sigma_\phi^2+\sigma_\tau^2\dot\phi^2,\qquad \dot\phi=r_1-r_2\ \text{取预测值};\qquad
\sigma_\tau=\frac{\tau_{\rm hi}-\tau_{\rm lo}}{\sqrt{12}}\ (\text{均匀分布}).}
\tag{B23}
\]

\(\tau_{\rm lo},\tau_{\rm hi}\) 为实际时延分布的下、上界；区间 \([\tau_{\rm lo},\tau_{\rm hi}]\) 上均匀分布的方差为 \((\tau_{\rm hi}-\tau_{\rm lo})^2/12\)。
100–400 ms 均匀分布时 \(\sigma_\tau=0.3/\sqrt{12}=0.0866\) s；二阶项的均值 \(\tfrac12\sigma_\tau^2\ddot\phi\) 在
\(\ddot\phi=0.05\ \mathrm{rad/s^2}\) 时为 \(0.5\times0.0866^2\times0.05=1.9\times10^{-4}\) rad（约 0.01°），可忽略。
雷达事件按 \(t_s\) 插入两次采样之间：\(t_k<t_s\le t_{k+1}\) 时先用步长 \(t_s-t_k\) 的 (B18)–(B20a) 预测到 \(t_s\)（转角按一阶保持取插值），
在 \(t_s\) 做量测更新，再用步长 \(t_{k+1}-t_s\) 预测剩余部分。于是准则对 \(\bar\tau\) 近似连续，可用梯度法估计 \(\bar\tau\)。
"近似"是因为某帧的 \(t_s\) 越过采样时刻 \(t_{k+1}\) 时，它与该时刻横摆角速度、加速度计更新的先后次序交换：同一时刻的线性高斯量测按任何次序处理，
后验相同，总似然也只因 \(R_\phi\) 用当时预测的 \(\dot\phi\) 而有 \(10^{-4}\)–\(10^{-3}\) 量级的跳变，但每个量测各自的新息与方差会跳变。
(B31) 对 \(\bar\tau\) 的前向差分步长为 \(10^{-3}\sigma_{\rm p}=0.1\) ms，名义数据参与比较的约 6370 帧（644 s × 10 Hz，减去每段开头 0.6 s 内到达而不用的帧
与段末之后才到达而未记录的帧，附录 B.3.8）、采样间隔 20 ms，约有 \(6370\times0.1/20\approx32\) 帧越过采样时刻。
这些帧及其所在采样时刻的两行的差分是跳变除以步长，不是灵敏度；缩小步长不能根治：越界的帧变少，但每帧的伪灵敏度按步长的倒数放大。
所以评估时为每个量测槽记下它在更新次序中的位置（雷达帧：所在采样区间号；采样的两行：此前已处理的雷达帧数），
差分时位置变了的槽在这一参数列上不计入（灵敏度取 0，约占雷达帧的 0.5%，只出现在 \(\bar\tau\) 列）。不这样处理时名义数据上 \(\bar\tau\) 方向的信息偏大约 20%
（第 5.2 节的最小特征值由 594 误为 718），\(\sigma_{\bar\tau}\) 偏小约 9%。推荐方案按插值比较铰接角（(S28)），每个误差对 \(\bar\tau\) 连续，不受此影响。

**横摆角速度。**

\[
y_r=r_1+b_r+n_r,\qquad \boldsymbol h_r=\boldsymbol e_2+\boldsymbol e_7 ,\qquad R=\sigma_r^2 .
\tag{B24}
\]

（\(\boldsymbol e_2\) 取 \(r_1\)，\(\boldsymbol e_7\) 取 \(b_r\)；雷达的 \(R\) 即 (B23) 的 \(R_\phi\)。）

**加速度计。** 安装在牵引车中心线上、质心前方 \(x_{\rm imu}\)（m）处。刚体上该点的加速度为
\(\boldsymbol a_{O1}+\dot r_1\boldsymbol e_z\times x_{\rm imu}\boldsymbol e_{x1}-r_1^2x_{\rm imu}\boldsymbol e_{x1}\)，其 \(y_1\) 分量为
\(a_{y1}+x_{\rm imu}\dot r_1=\dot v_{y1}+Ur_1+x_{\rm imu}\dot r_1\)（docs/2 §4 (D32)）；比力 = 加速度 − 重力场，场 \(g_{\rm b}\) 是重力，
不被感受，于是第一个等号。再把 (B17) 前两行（不计噪声）\(\dot v_{y1}=A_{p,1}\boldsymbol x_p+B_{p,1}(\delta_{\rm m}-\delta_0)+g_{\rm b}\)、
\(\dot r_1=A_{p,2}\boldsymbol x_p+B_{p,2}(\delta_{\rm m}-\delta_0)\) 代入，\(g_{\rm b}\) 恰好抵消：

\[
f_{{\rm imu},y1}=(\dot v_{y1}-g_{\rm b})+Ur_1+x_{\rm imu}\dot r_1
=(A_{p,1}+x_{\rm imu}A_{p,2})\boldsymbol x_p+Ur_1+(B_{p,1}+x_{\rm imu}B_{p,2})(\delta_{\rm m}-\delta_0),
\tag{B25}
\]

\(A_{p,i}\) 是 \(A_p\) 的第 \(i\) 行，\(B_{p,i}\) 是 \(\boldsymbol B_p\) 的第 \(i\) 个元素（第 1.5 节）。量测为

\[
y_a=c_af_{{\rm imu},y1}+b_a+n_a ,
\tag{B26}
\]

\(c_a\) 取方案 B 的标定值（(B11)；未标定时与在线窗口中取 `prediction.accelerometerScale`），视为已知。(B26) 对 \(\boldsymbol x_{\rm a}\) 线性：按 (B16) 的分块，
\(\boldsymbol h_a^T=\big[c_a(A_{p,1}+x_{\rm imu}A_{p,2}+U\boldsymbol e_2^T),\ 0,\ -c_a(B_{p,1}+x_{\rm imu}B_{p,2}),\ 0,\ 1,\ 0\big]\)
（\(\boldsymbol e_2\) 为四维单位向量，取 \(r_1\)；后五项依次对应 \(g_{\rm b},\delta_0,b_r,b_a,\phi_0\)），已知项 \(c=c_a(B_{p,1}+x_{\rm imu}B_{p,2})\delta_{\rm m}\)，
噪声方差 \(R=\sigma_a^2\)。

#### B.3.5 滤波递推与初始化

\(P\)（9×9）为状态估计误差协方差，上标 \(-\)、\(+\) 同 (B20a)。预测：\(\boldsymbol x_{\rm a}^-\) 按 (B20a)，\(P^-=\Phi_{\rm a}P^+\Phi_{\rm a}^T+Q_d\)
（\(Q_d\) 按 (B21) 嵌入 9×9）。同一时刻的多个标量量测依次处理，对每个标量量测 \((y,\boldsymbol h,R,c)\)（附录 B.3.4）：

\[
S=\boldsymbol h^TP^-\boldsymbol h+R,\quad \nu=y-\boldsymbol h^T\boldsymbol x_{\rm a}^--c,\quad
\boldsymbol x_{\rm a}^+=\boldsymbol x_{\rm a}^-+P^-\boldsymbol h\,\nu/S,\quad
P^+=P^--P^-\boldsymbol h\boldsymbol h^TP^-/S .
\]

\(\nu\) 为新息（量测减其一步预测），\(S\) 为新息方差，\(P^-\boldsymbol h/S\) 为 Kalman 增益；处理下一个标量量测时以本次的 "+" 量作为 "−" 量。
处理顺序：区间 \((t_k,t_{k+1}]\) 内的雷达帧按 \(t_s\) 升序（扫描时刻恰为 \(t_{k+1}\) 的帧排在该采样之前），然后是第 \(k+1\) 个采样的横摆角速度行、加速度计行。
\(S\) 非有限或不为正的量测跳过（不更新状态，也不计入准则）。

每段数据开始时：\(r_1=r_2=r_{1,\rm m}(0)-b_r\)，\(\phi=\phi_{\rm m}(\text{首帧})-\phi_0\)，\(v_{y1}=g_{\rm b}=0\)；
\(P_0=\operatorname{diag}(0.3^2,0.02^2,0.02^2,0.05^2,0.3^2)\)（依次为 \(v_{y1}\) [m/s]、\(r_1,r_2\) [rad/s]、\(\phi\) [rad]、\(g_{\rm b}\) [m/s²]
的初始方差）；其中 \(b_r,\phi_0\) 取当前的偏置估计，"首帧"为本段按到达时刻排序后第一帧被采用的雷达帧（没有时 \(\phi=0\)）。偏置的均值与 4×4 协方差从上一段继承
（`shareOffsetsAcrossSegments` 为 false 时每段都回到首段的值），动态状态与偏置之间的互协方差每段开始时为零。首段的均值取方案 B 的估计：\(\delta_0\)、\(\phi_0\)
取转角、铰接角回归的截距（回归无效时取 `prediction.initialOffsets` 的对应值），\(b_r\) 取静止标定值 `gradient.yawRateBias`（覆盖 `prediction.initialOffsets[1]`），
\(b_a\) 取加速度计标定的截距（未标定时取 `prediction.initialOffsets[2]`）；标准差取配置
`prediction.steeringOffsetStd`、`yawRateBiasStd`、`accelerationBiasStd`、`lidarOffsetStd`（默认 0.5°、0.5°/s、0.2 m/s²、3°），不使用 (B8) 的回归协方差。
在线窗口（第 9.4 节）没有方案 B：偏置初值直接取 `prediction.initialOffsets`，窗口之间不继承。

#### B.3.6 准则

\[
\boxed{V_{\rm D}(\boldsymbol\vartheta)=\sum_k\Big(\frac{\nu_k^2}{S_k}+\ln S_k\Big),}
\tag{B27}
\]

\(k\) 按时间顺序编号所有被采用的标量量测（共 \(N\) 个），\(\nu_k,S_k\) 为附录 B.3.5在参数 \(\boldsymbol\vartheta\) 下算出的新息与新息方差。
推导：记 \(\boldsymbol y_{1:N}=(y_1,\dots,y_N)\)，由概率链式法则
\(p(\boldsymbol y_{1:N}\mid\boldsymbol\vartheta)=\prod_kp(y_k\mid\boldsymbol y_{1:k-1},\boldsymbol\vartheta)\)；线性高斯状态空间模型中每个
因子是 \(\mathcal N(y_k;\hat y_{k|k-1},S_k)\)，\(\hat y_{k|k-1}=\boldsymbol h_k^T\boldsymbol x_{\rm a}^-+c_k\) 为一步预测，其均值和方差正是
Kalman 滤波的预测值与新息方差，\(y_k-\hat y_{k|k-1}=\nu_k\)。每个因子的 \(-2\ln\) 为 \(\nu_k^2/S_k+\ln S_k+\ln2\pi\)，求和：

\[
-2\ln p(\boldsymbol y_{1:N}\mid\boldsymbol\vartheta)=\sum_k\Big(\frac{\nu_k^2}{S_k}+\ln S_k\Big)+N\ln2\pi=V_{\rm D}+N\ln2\pi .
\tag{B28}
\]

所以最小化 \(V_{\rm D}\) 就是最大似然。\(\ln S\) 项不能省：\(S\) 通过 \(P\) 和 (B23) 依赖参数。加上先验即得最大
后验准则 (B33)。坐标不可行（某个 \(D_i\le0\)）、\(\bar\tau\) 在 [`delayLower`, `delayUpper`] 之外、没有任何被采用的量测或准则非有限时，评估记为无效，按 \(+\infty\) 处理。

#### B.3.7 与滑窗批量最小二乘等价

窗口内状态 \(X=(\boldsymbol x_0,\dots,\boldsymbol x_{N-1})\) 的批量代价

\[
V_{\rm B}(X)=(\boldsymbol x_0-\boldsymbol m_0)^TP_0^{-1}(\boldsymbol x_0-\boldsymbol m_0)
+\sum_k\frac{(y_k-\boldsymbol h_k^T\boldsymbol x_k)^2}{R_k}
+\sum_k\boldsymbol w_k^TQ_d^{-1}\boldsymbol w_k,\qquad
\boldsymbol w_k=\boldsymbol x_{k+1}-\Phi_{\rm a}\boldsymbol x_k-\boldsymbol u_k^{\rm a} ,
\tag{B29}
\]

\(\boldsymbol x_k\) 为第 \(k\) 步的 9 维增广状态（为简洁，这里每步一个标量量测 \(y_k\)，行向量 \(\boldsymbol h_k\)、方差 \(R_k\)，已知项并入 \(y_k\)），
\(\boldsymbol m_0,P_0\) 为初值的均值与协方差，\(\boldsymbol w_k\) 为第 \(k\) 步的过程噪声样本，\(\boldsymbol u_k^{\rm a}=\begin{bmatrix}\boldsymbol\Gamma_0\\0\end{bmatrix}u_k+\begin{bmatrix}\boldsymbol\Gamma_1\\0\end{bmatrix}s_k\)
是已知输入项（(B20a)）。\(Q_d\) 对四个偏置分量奇异（\(\phi\) 在连续时间里没有过程噪声，但一步之内 \(r_1-r_2\) 的噪声积分进 \(\phi\)，所以 \((Q_d)_{\phi\phi}>0\)），
第三项对偏置分量理解为等式约束 \(\boldsymbol w_k=0\)（相当于对应方差趋于零的极限）。(B23) 的 \(R_\phi\) 取预测值，相当于给定的时变 \(R_k\)。**命题：**

\[
\boxed{\min_XV_{\rm B}(X)=\sum_k\frac{\nu_k^2}{S_k}.}
\tag{B30}
\]

**证明。** 记 \(Y=(y_0,\dots,y_{N-1})\)。(1) 状态轨迹与量测的联合密度 \(p(X,Y)=p(\boldsymbol x_0)\prod_kp(y_k\mid\boldsymbol x_k)\prod_kp(\boldsymbol x_{k+1}\mid\boldsymbol x_k)\)
是三类高斯密度之积，取 \(-2\ln\)，指数部分恰为 (B29) 的三项，所以 \(V_{\rm B}(X)=-2\ln p(X,Y)-c_1\)，
\(c_1=\ln\det(2\pi P_0)+\sum_k\ln(2\pi R_k)+\sum_k\ln\det(2\pi Q_d)\) 只含各协方差，与 \(X,Y\) 无关。
(2) \(p(X,Y)=p(Y)p(X\mid Y)\)。(3) 由 (B28)，\(-2\ln p(Y)=\sum\nu_k^2/S_k+\sum\ln S_k+N\ln2\pi\)。
(4) \(p(X\mid Y)\) 是均值 \(\hat X\)（平滑解）、协方差 \(P_X\) 的高斯分布，
\(-2\ln p(X\mid Y)=(X-\hat X)^TP_X^{-1}(X-\hat X)+\ln\det(2\pi P_X)\)。(5) 合并：
\(V_{\rm B}(X)=\sum\nu_k^2/S_k+(X-\hat X)^TP_X^{-1}(X-\hat X)+\kappa_0\)，其中
\(\kappa_0=\sum\ln S_k+N\ln2\pi+\ln\det(2\pi P_X)-c_1\)；线性高斯模型中 \(S_k\)、\(P_X\) 只由模型和协方差决定，所以 \(\kappa_0\) 与数据无关。
(6) 对 \(X\) 取最小：\(\min V_{\rm B}=\sum\nu_k^2/S_k+\kappa_0\)。(7) 取一组特殊数据，使 \(y_k\) 恰好等于由
\(\boldsymbol m_0\)、\(\boldsymbol u_k^{\rm a}\) 无噪声推出的轨迹的输出：此时该轨迹使 \(V_{\rm B}\) 每一项为零，滤波器新息也全为零，
代入 (6) 得 \(\kappa_0=0\)；\(\kappa_0\) 与数据无关，所以对任何数据都为零。∎

测试 `testInnovationCostEqualsBatchLeastSquares` 以 \(10^{-9}\) 的相对精度验证 (B30)。**推论**：预测误差法就是
滑窗批量最小二乘（"状态 + 参数"联合估计）把状态解析消去后的形式，\(\ln S\) 项使它成为精确的边缘似然。

#### B.3.8 待估量与固定槽位

优化变量 \(\boldsymbol\vartheta=(K_{\rm us},K_{\rm ar},\ell,\bar\tau)\)。先验：\(\boldsymbol k\sim\mathcal N(\boldsymbol k_{\rm A},(\text{B5}))\)，\(\boldsymbol k_{\rm A}\) 为
方案 A 先验刚度对应的坐标；\(\bar\tau\sim\mathcal N(\tau_{\rm nom},0.1^2)\)，\(\tau_{\rm nom}\) 为时延的名义值（配置 `lidarDelay`）。合起来记先验均值
\(\boldsymbol m_{\rm p}=[\boldsymbol k_{\rm A};\tau_{\rm nom}]\)、先验协方差 \(\Sigma_{\rm p}=\operatorname{blkdiag}\big((\text{B5}),\ 0.1^2\big)\)。
有限差分（(B31)）要求每个残差在所有 \(\boldsymbol\vartheta\) 下对应同一个量测：一帧雷达只有在 \(\bar\tau\in[0,0.6]\) s 的任何取值下扫描时刻
都落在本段内时才被采用，每个量测有固定的残差槽位（在残差向量中的固定下标）。车速低于 3 m/s 的量测不参与
（采样按其自身车速判断，雷达帧按所在采样区间两端车速的均值判断）。

### B.4 优化：Fisher scoring 与 PSO 初值（方案 C）

#### B.4.1 Fisher scoring

**灵敏度。** 前向有限差分（碰到上界改后向）：

\[
\nu_{k,i}=\frac{\partial\nu_k}{\partial\vartheta_i}\approx\frac{\nu_k(\boldsymbol\vartheta+h_i\boldsymbol e_i)-\nu_k(\boldsymbol\vartheta)}{h_i},\qquad
S_{k,i}\ \text{同理},\qquad h_i=10^{-3}\sigma_{{\rm p},i}.
\tag{B31}
\]

\(h_i\) 为第 \(i\) 个待估量的差分步长，\(\boldsymbol e_i\) 这里是 4 维单位向量，\(\sigma_{{\rm p},i}\) 为先验标准差（第 5.1 节）。每个 \(\vartheta_i\)
需要重跑一次滤波器（附录 B.3.5），所以一次梯度需要 5 次准则评估。

**两个性质。** 在真参数处，\(\nu_k\) 与过去数据正交，而 \(\nu_{k,i},S_k,S_{k,i}\) 都只是过去数据的函数：

\[
\mathrm E[\nu_k\mid\boldsymbol y_{1:k-1}]=0,\qquad \mathrm E[\nu_k^2\mid\boldsymbol y_{1:k-1}]=S_k .
\tag{B32}
\]

**目标函数。**

\[
V(\boldsymbol\vartheta)=V_{\rm D}(\boldsymbol\vartheta)+(\boldsymbol\vartheta-\boldsymbol m_{\rm p})^T\Sigma_{\rm p}^{-1}(\boldsymbol\vartheta-\boldsymbol m_{\rm p}).
\tag{B33}
\]

\(\boldsymbol m_{\rm p},\Sigma_{\rm p}\) 见附录 B.3.8。由 (B28)，\(V\) 等于 \(-2\ln\) 后验密度加常数，最小化 \(V\) 即最大后验估计。

**梯度。** 记 \(g_i=\partial V/\partial\vartheta_i\)（梯度分量，与重力加速度 \(g\) 无关），\(\boldsymbol g=[g_i]\)。由 \(d(\nu^2/S)=2\nu\,d\nu/S-\nu^2dS/S^2\)、
\(d\ln S=dS/S\) 与二次型的梯度 \(\partial[(\boldsymbol\vartheta-\boldsymbol m_{\rm p})^T\Sigma_{\rm p}^{-1}(\boldsymbol\vartheta-\boldsymbol m_{\rm p})]/\partial\boldsymbol\vartheta=2\Sigma_{\rm p}^{-1}(\boldsymbol\vartheta-\boldsymbol m_{\rm p})\)：

\[
g_i=\sum_k\Big[\frac{2\nu_k\nu_{k,i}}{S_k}-\frac{\nu_k^2S_{k,i}}{S_k^2}+\frac{S_{k,i}}{S_k}\Big]+2\big[\Sigma_{\rm p}^{-1}(\boldsymbol\vartheta-\boldsymbol m_{\rm p})\big]_i .
\tag{B34}
\]

**期望 Hessian。** 对 (B34) 方括号内各项再对 \(\vartheta_j\) 求导（\(\nu_{ij},S_{ij}\) 为二阶偏导，下标 \(k\) 略去）：

\[
\frac{\partial^2}{\partial\vartheta_i\partial\vartheta_j}\Big(\frac{\nu^2}S+\ln S\Big)
=\frac{2\nu_i\nu_j}S+\frac{2\nu\nu_{ij}}S-\frac{2\nu\nu_iS_j+2\nu\nu_jS_i}{S^2}
-\frac{\nu^2S_{ij}}{S^2}+\frac{2\nu^2S_iS_j}{S^3}+\frac{S_{ij}}S-\frac{S_iS_j}{S^2}.
\]

按 (B32) 取条件期望：含一次 \(\nu\) 的三项为零；\(\nu^2\) 换成 \(S\) 后 \(-S_{ij}/S+S_{ij}/S=0\)，
\(2S_iS_j/S^2-S_iS_j/S^2=S_iS_j/S^2\)，于是

\[
\boxed{H_{ij}=\sum_k\Big[\frac{2\nu_{k,i}\nu_{k,j}}{S_k}+\frac{S_{k,i}S_{k,j}}{S_k^2}\Big]+2(\Sigma_{\rm p}^{-1})_{ij}.}
\tag{B35}
\]

数据部分的一半就是 (S19)。\(H\) 按构造半正定（各项是外积之和），只用一阶灵敏度，不需要二阶导；用期望 Hessian 代替真实
Hessian 的牛顿法即 Fisher scoring。

**阻尼步与协方差。** 在当前点把 \(V\) 近似为二次函数 \(V+\boldsymbol g^T\Delta\boldsymbol\vartheta+\tfrac12\Delta\boldsymbol\vartheta^TH\Delta\boldsymbol\vartheta\)，
其极小点满足 \(H\Delta\boldsymbol\vartheta=-\boldsymbol g\)；为保证远离极小点时仍下降，加 Levenberg–Marquardt 阻尼
（\(\Lambda\ge0\) 为阻尼因子，\(\operatorname{diag}H\) 为 \(H\) 的对角部分）：

\[
\big(H+\Lambda\operatorname{diag}H\big)\Delta\boldsymbol\vartheta=-\boldsymbol g,
\tag{B36a}
\]
\[
\Sigma_\vartheta\approx(H/2)^{-1}=(\mathcal I+\Sigma_{\rm p}^{-1})^{-1}.
\tag{B36b}
\]

(B36b) 的来由：\(V=-2\ln p(\boldsymbol\vartheta\mid\boldsymbol y)+\text{常数}\)，在极小点附近把后验近似为高斯（Laplace 近似），其信息矩阵是
\(-\ln p\) 的 Hessian，即 \(H/2\)；由 (B35) 与 (S19)，\(H/2=\mathcal I+\Sigma_{\rm p}^{-1}\)，取逆即后验协方差 \(\Sigma_\vartheta\) 的 Laplace 近似；以 \(\mathcal I(\hat{\boldsymbol\vartheta})\) 代替 (S19) 中的 \(\mathrm E_{\boldsymbol\vartheta}\mathcal I\) 时，它就是 (S19) 右边的界。

试探点 \(\boldsymbol\vartheta+\Delta\boldsymbol\vartheta\)（截到 [`lower`, `upper`]：刚度坐标不设界，估计时延时 \(\bar\tau\) 截到 [`delayLower`, `delayUpper`]）使 \(V\) 下降则接受并
\(\Lambda\leftarrow\max(\Lambda/3,10^{-9})\)，否则（或阻尼矩阵的 Cholesky 分解失败）\(\Lambda\leftarrow10\Lambda\) 重试；\(\Lambda\) 初值 \(10^{-3}\)（`initialDamping`），跨迭代保留。
只在被接受的步上检查收敛：下降量 \(\le10^{-8}(1+\lvert V\rvert)\)（`costTolerance`，\(V\) 取新值）或 \(\max_i\lvert\Delta\vartheta_i\rvert/\sigma_{{\rm p},i}\le10^{-4}\)
（`stepTolerance`；分母为 `scoring.scale`，默认取先验标准差）。\(\Lambda\) 增大到 \(10^{10}\) 仍找不到下降步时停止，也算收敛（有限差分分辨率内的驻点）；
迭代 25 次（`maximumIterations`）仍未满足收敛判据时 `converged` 为 false。每次迭代约 5–6 次准则评估。起点评估无效时抛异常；差分点无效时改向另一侧差分，
两侧都无效时抛异常；在两次评估间改变了更新次序的量测槽不计入差分（附录 B.3.4）。结束时在最终点重新线性化，按 (B36b) 求协方差（矩阵不正定时抛异常）。
刚度协方差由 (S17) 映射（取 \(\Sigma_\vartheta\) 中 \(\boldsymbol k\) 对应的 3×3 块作 \(\Sigma_k\)）。

#### B.4.2 PSO：搜什么、怎么搜、适应度是什么

**搜索空间。** \(\boldsymbol\vartheta=(K_{\rm us},K_{\rm ar},\ell,\bar\tau)\)；前三维的盒子以先验均值 \(m_{{\rm p},i}\) 为中心、按先验标准差
\(\sigma_{{\rm p},i}\) 度量，并包住起点 \(\boldsymbol\vartheta_0\)（方案 B 的梯度与方案 A 的 \(\ell\)，附录 B.6）：

\[
[\,\min(m_{{\rm p},i}-3\sigma_{{\rm p},i},\ \vartheta_{0,i}-0.5\sigma_{{\rm p},i}),\ \max(m_{{\rm p},i}+3\sigma_{{\rm p},i},\ \vartheta_{0,i}+0.5\sigma_{{\rm p},i})\,],
\qquad \bar\tau\in[0.02,\,0.58]\ \mathrm s .
\tag{B37}
\]

在刚度坐标而不是刚度本身中搜索：可辨识与不可辨识方向在这里是坐标轴，先验标准差给出各方向的自然尺度。
使某个 \(D_i\le0\) 的点适应度记为 \(+\infty\)。

**适应度。** 与 scoring 相同的 (B33)，只在数据子集上计算（15 m/s 的正弦与伪随机两段，共 113 s；即本研究的 `swarmSegments = {5, 6}`，默认为空，表示全部数据）。

**更新。** Clerc–Kennedy 收缩形式，粒子位置 \(\boldsymbol z_i\)、速度 \(\Delta\boldsymbol z_i\)、个体最优 \(\boldsymbol z_i^{\rm p}\)、邻域最优
\(\boldsymbol z_i^{\rm n}\)：

\[
\Delta z_i^d\leftarrow\chi\Delta z_i^d+c_{\rm p}\xi_1(z_i^{{\rm p},d}-z_i^d)+c_{\rm n}\xi_2(z_i^{{\rm n},d}-z_i^d),\qquad z_i^d\leftarrow z_i^d+\Delta z_i^d,
\tag{B38}
\]

\(i\) 为粒子编号，\(d\) 为维度编号，上标 \(d\) 表示第 \(d\) 个分量。\(\chi\) 为收缩因子：取收缩前的个体、邻域加速系数之和 \(c_\Sigma=2.05+2.05=4.1\)，
\(\chi=2/\lvert2-c_\Sigma-\sqrt{c_\Sigma^2-4c_\Sigma}\rvert=2/\lvert2-4.1-0.6403\rvert=0.7298\)，它保证粒子轨迹收敛而不发散；
\(c_{\rm p}=c_{\rm n}=2.05\chi=1.49618\) 为收缩后的个体、邻域加速系数；\(\xi_1,\xi_2\sim U(0,1)\) 逐维独立。速度限幅为盒宽的 20%；越界时
镜像反射并反转速度；24 个粒子；0 号粒子放在起点（B + A）。**环形拓扑**：\(\boldsymbol z_i^{\rm n}\) 取
\(\{i-1,i,i+1\}\)（编号循环）三者个体最优中最好的一个。开发中观察到，全局最优拓扑在种子粒子所在的局部盆地里会让整群塌缩：
用欺骗函数 \(f(\boldsymbol z)=\min(\|\boldsymbol z-\boldsymbol z^\ast\|^2,\|\boldsymbol z-\boldsymbol z^\circ\|^2+0.5)\)
（全局极小在 \(\boldsymbol z^\ast\)，值 0；局部极小在 \(\boldsymbol z^\circ\)，值 0.5）并把种子放在 \(\boldsymbol z^\circ\) 时，全局最优拓扑 200 代停在 0.5，
环形拓扑找到全局极小。库中只实现环形拓扑，测试 `testParticleSwarmFindsGlobalMinimum` 用同一函数验证环形拓扑越过局部极小。停止条件：60 代，或连续 15 代相对改进
\((V_{\rm prev}-V_{\rm best})/\lvert V_{\rm prev}\rvert\le10^{-6}\)（流水线中 PSO 只作初值器，相对判据足够）。随机数用 xoshiro256\*\*，种子 7（`SwarmOptions::seed`）：
初始位置在盒内均匀抽样、初速度在 ±10% 盒宽内均匀抽样（按粒子、维度的顺序，每维先位置后速度），再把 0 号粒子换成起点（截到盒内）；非有限的适应度按 \(+\infty\) 处理。
评估次数为 24×(1+代数)（表 B-2 的 1464 即跑满 60 代）。同一工具链上可复现（第 6.6 节）。PSO 只当全局初值器：起点与 PSO 最优点按全数据
准则取较好者交给 scoring。

### B.5 E 级：多步预测误差精修

#### B.5.1 多步准则

为预测控制辨识模型时采用多步预测误差准则（参考文献 [27]）。在方案 D 的滤波器（同一 \(\boldsymbol k\)、D 级估出的 \(\bar\tau\)）上，每段数据跳过开头 2 s 后每 0.5 s 取一个窗口起点；窗口起点的采样序号
\(j\) 组成集合 \(\mathcal W\)。从滤波状态 \(\hat{\boldsymbol x}_{{\rm a},j\mid j}\)（用到第 \(j\) 个采样为止全部量测的滤波值，即附录 B.3.5在 \(t_j\) 的
\(\boldsymbol x_{\rm a}^+\)）出发，按 (B20a) 的预测式开环传播 \(N_h=H/\Delta\) 步，\(H=2\) s 为预测视界（取 MPC 预测时域），\(\Delta\) 为采样周期，
\(u,s\) 为附录 B.3.3的转角量测与斜率；\(\tilde{\boldsymbol x}_{j+i}\) 为第 \(j+i\) 个采样处的开环预测状态：

\[
\tilde{\boldsymbol x}_{j}=\hat{\boldsymbol x}_{{\rm a},j\mid j},\qquad
\tilde{\boldsymbol x}_{j+i}=\Phi_{\rm a}\tilde{\boldsymbol x}_{j+i-1}+\begin{bmatrix}\boldsymbol\Gamma_0\\0\end{bmatrix}u_{j+i-1}+\begin{bmatrix}\boldsymbol\Gamma_1\\0\end{bmatrix}s_{j+i-1},\quad i=1,\dots,N_h .
\tag{B39}
\]

传播中不做任何量测更新；四个偏置和横坡场的转移是单位阵，保持窗口起点的滤波值。记 \(\tilde r_1,\tilde\phi,\tilde b_r,\tilde b_a,\tilde\phi_0\)
为 \(\tilde{\boldsymbol x}_{j+i}\) 的相应分量，预测输出与误差（量测取第 \(j+i\) 个采样的值）：

\[
e_{r,j+i}=r_{1,\rm m}-(\tilde r_1+\tilde b_r),\qquad
e_{a,j+i}=a_{{\rm m},y1}-\big(c_af_{{\rm imu},y1}(\tilde{\boldsymbol x},\delta_{\rm m})+\tilde b_a\big),\qquad
e_{\phi,p}=\phi_{{\rm m},p}-(\tilde\phi+\tilde\phi_0),
\tag{B40}
\]

\(f_{{\rm imu},y1}(\tilde{\boldsymbol x},\delta_{\rm m})\) 按 (B25) 由预测状态与转角量测算出（含 \(\tilde\delta_0\)）；\(p\) 为雷达帧序号，\(\phi_{{\rm m},p}\) 为其读数，
该帧在距其名义扫描时刻 \(t_{\rm arr}-\bar\tau\) 最近的采样点与预测状态比较。准则：

\[
\boxed{
V_{\rm E}(\boldsymbol k)=\sum_{j\in\mathcal W}\Big[\sum_{i\in\mathcal T}\Big(\frac{e_{r,j+i}^2}{\sigma_r^2}+\frac{e_{a,j+i}^2}{\sigma_a^2}\Big)
+\sum_{p\in(j,\,j+N_h]}\frac{e_{\phi,p}^2}{\sigma_\phi^2}\Big],}
\tag{B41}
\]

\(\mathcal T\subset\{1,\dots,N_h\}\) 为每 0.1 s 取一个点的步数集合（50 Hz 时 \(i=5,10,\dots,100\)），\(p\in(j,j+N_h]\) 表示比较点落在该窗口内的雷达帧；
\(\sigma_r,\sigma_a,\sigma_\phi\) 为 (B14) 的量测噪声标准差，作为固定权重。代码 `MultiStepProblem`；每个误差有固定槽位，与 (B31) 的有限差分兼容。

**时间网格。** 每段取平均步长 \(\Delta=(t_{N-1}-t_0)/(N-1)\)（\(N\) 为该段采样数），\(N_h=\operatorname{round}(H/\Delta)\)；输出间隔、窗口步距与开头跳过的步数分别为
\(\max(1,\operatorname{round}(0.1/\Delta))\)、\(\max(1,\operatorname{round}(0.5/\Delta))\)、\(\operatorname{round}(2/\Delta)\)（`outputPeriod`、`windowStride`、`settling`）。
窗口起点从跳过的步数开始，只保留 \(j+N_h<N\)（整个视界在段内）的窗口。雷达帧的比较点序号为 \(\operatorname{round}\big((t_{\rm arr}-\bar\tau-t_0)/\Delta\big)\)，落在 \([0,N)\) 之外的帧不用。
开环传播用实际步长 \(t_{j+i}-t_{j+i-1}\) 与该步两端车速均值下的矩阵（同附录 B.3.3）；第 \(j+i\) 个采样车速低于 3 m/s 时，该点的误差（含比较点在该点的雷达帧）不计入，槽位保留。
每次评估先在同一 \(\boldsymbol k\)、\(\bar\tau\) 下跑一遍附录 B.3.5 的滤波，取各窗口起点的滤波状态；滤波无效时整个评估无效。

#### B.5.2 求解

\[
V(\boldsymbol k)=V_{\rm E}(\boldsymbol k)+(\boldsymbol k-\boldsymbol k_{\rm A})^T\Sigma_{{\rm p},k}^{-1}(\boldsymbol k-\boldsymbol k_{\rm A}).
\tag{B42}
\]

先验取 (B33) 中 \(\boldsymbol k\) 的部分（均值 \(\boldsymbol k_{\rm A}\)，协方差 \(\Sigma_{{\rm p},k}\) 即 (B5)）。把 (B41) 的全部误差统一记为 \(e_n\)、
对应标准差 \(\sigma_n\)（取 \(\sigma_r,\sigma_a\) 或 \(\sigma_\phi\)），\(e_{n,i}=\partial e_n/\partial k_i\) 由 (B31) 的有限差分求得。与 (B34)(B35) 相比，权重 \(1/\sigma_n^2\) 是常数
（相当于 \(S_{k,i}=0\) 且无 \(\ln S\) 项），梯度与期望 Hessian（记作 \(H^{\rm E}\)，以免与预测视界 \(H\) 混淆）为

\[
g_i=\sum_n\frac{2e_ne_{n,i}}{\sigma_n^2}+2\big[\Sigma_{{\rm p},k}^{-1}(\boldsymbol k-\boldsymbol k_{\rm A})\big]_i,\qquad
H^{\rm E}_{ij}=\sum_n\frac{2e_{n,i}e_{n,j}}{\sigma_n^2}+2(\Sigma_{{\rm p},k}^{-1})_{ij},
\]

后者略去了真实 Hessian 中的 \(2e_ne_{n,ij}/\sigma_n^2\) 项（残差小或在极小点附近正负相消时可忽略），即 Gauss–Newton 近似；按 (B36a) 阻尼。
起点为 D 级的 \(\boldsymbol k\)，时延固定为 D 级估计值。
每次评估都在新的 \(\boldsymbol k\) 下重跑滤波器，窗口起点状态随 \(\boldsymbol k\) 变化。通常 5–8 次迭代收敛；
结果不满足 (S12) 的可行性条件时保留 D 级结果（`multiStepApplied = false`）。

#### B.5.3 不确定度

相邻窗口的预测误差重叠且相关，Gauss–Newton 给出的协方差没有意义。最终协方差取

\[
\Sigma_k^{\rm final}=\Sigma_k^{\rm D}+\boldsymbol d\boldsymbol d^T,\qquad \boldsymbol d=\boldsymbol k_{\rm E}-\boldsymbol k_{\rm D},
\tag{B43}
\]

\(\boldsymbol k_{\rm D}\)、\(\boldsymbol k_{\rm E}\) 分别为 D 级与 E 级的坐标估计，\(\Sigma_k^{\rm D}\) 是 D 级的统计不确定度（(B36b) 中 \(\boldsymbol k\) 对应的 3×3 块），
\(\boldsymbol d\boldsymbol d^T\) 把两种准则的差异（模型误差的一个可观测指标）计入；刚度协方差再按 (S17) 由 \(\Sigma_k^{\rm final}\) 映射。
名义车由此给出 \(C_{1f},C_{1r},C_{2r}\) 的 1σ 为 1.1%、1.5%、3.1%，与实际误差（1.3%、2.4%、5.9%）同量级；
只用 \(\Sigma_k^{\rm D}\) 时 1σ 只有 0.06%、0.08%、0.55%，比 D 级自己的实际误差（2.3%、3.9%、8.7%）小 15–50 倍（表 B-1）。

#### B.5.4 为什么多步准则对模型误差更稳健

模型结构有误时，估计值收敛到使**准则期望值**最小的"伪真值"，不同准则的伪真值不同。

- 一步预测误差（D 级）比较的是一个采样周期（50 Hz 时 20 ms）后的预测：新息主要反映输入变化后最初一瞬间的响应，正是 docs/1 §6 (K27) 模型
  与真车差别最大的地方（轮胎力瞬时建立 vs. 松弛滞后、转向柔度的瞬态）。准则把这部分失配也当作
  信息拟合，误差被最弱的 \(\ell\) 和 \(K_{\rm ar}\) 吸收。
- 多步预测误差比较的是开环 2 s 的累积误差：增益和慢动态的误差在 2 s 内不断累积，主导了准则，
  而高频失配在累积中相互抵消。从频域看，开环累积相当于对模型误差 \(G_0-G(\boldsymbol\theta)\)（(S37) 的记号）加了一个低通权重，
  权重集中在 2 s 预测真正依赖的频段——这也是 MPC 所需要的。
- 量级示例：阶跃转向后，轮胎松弛使真车侧向力按 \(1-e^{-t/T_\sigma}\) 建立（\(T_\sigma=\sigma_\alpha/U\approx40\) ms，\(\sigma_\alpha\) 为轮胎松弛长度，
  第 10.3 节），(K27) 模型瞬时建立，二者之差只在最初约 \(3T_\sigma\approx0.12\) s 内显著。一步预测每步都从滤波状态重新出发，每次转向变化后的
  前几个新息几乎全由这一差异构成，而增益误差在一步内只造成 \(\Delta\) 量级的漂移；2 s 开环预测中快动态差异 0.12 s 后即消失，增益误差则在整个
  视界内持续累积，二者在准则中的权重比约为 \(H/(3T_\sigma)\approx17\)。
- 三种准则可以统一看成"预测视界"不同：一个采样（D 级）、2 s（E 级）、整个窗口且初值联合拟合（输出误差 P7）。
  表 C-3 显示视界从 0.5 s 到 4 s 结果几乎不变，收益主要来自"多步"本身。

### B.6 流水线、接口与配置

```text
输入：Parameters（几何、质量、惯量、轴组回转半径；刚度字段被忽略）
      vector<IdentificationSegment>（试验场分段数据）
      CalibrationConfig

1. A  先验        buildStiffnessPrior                                          (B1)-(B5)
2. B  稳态回归    参考刚度取先验，计算等效轴距 (S14)；先标定加速度计 (B11)，
                  再用校正后的加速度计做梯度回归 (B6)
3.    起点        (K_us^B, K_ar^B, ℓ^A)；B 无效或不可行时退回先验
4. D  预测误差    偏置初值 (δ0^B, b_r 静止标定, b_a^B, φ0^B)，比例 c_a           (B14)-(B30)
5.    先验        均值 m_p = (k_A, τ_nom)，协方差 Σ_p = blkdiag((B5), σ_τ,p²)    (附录 B.3.8)
6. C  PSO         在子集上搜 (B37)(B38)，按全数据准则取较好的起点
7. D  scoring     全部数据 → k_D, τ̄, Σ_k^D                                    (B33)-(B36b)
8. E  多步精修    从 k_D 出发，时延固定为 τ̄                                     (B39)-(B42)
9.    输出        C = W/(gD)；Σ_C 由 (B43) 的 Σ_k^final 经 (S17) 映射；最终偏置；信息矩阵特征分解 (S20)
```

其中 \(\sigma_{\tau,{\rm p}}=0.1\) s 为时延先验标准差（配置 `lidarDelayPriorStd`），\(\delta_0^{\rm B},b_a^{\rm B},\phi_0^{\rm B}\) 为方案 B 回归给出的零偏，
\(\ell^{\rm A}\) 为方案 A 先验的 \(\ell\)。

```cpp
#include "truck_model/stiffness_identification.hpp"

constexpr double kDeg = 0.017453292519943295;               // 1° [rad]
truck_model::CalibrationConfig config;
config.gradient.yawRateBias = standstillGyroBias;          // 附录 B.2.6，必须提供
config.prediction.yawRateNoiseStd = 0.1 * kDeg;            // 按实际传感器填写
config.prediction.accelerationNoiseStd = 0.05;
config.prediction.lidarNoiseStd = 0.5 * kDeg;
config.prediction.lidarDelayJitterStd = (0.4 - 0.1) / std::sqrt(12.0);  // (B23)
config.prediction.yawRateBiasStd = 0.02 * kDeg;            // 静止标定的精度
config.lidarDelay = 0.25;                                  // 时延先验均值
config.swarmSegments = {5, 6};                             // PSO 用的段；空 = 全部
// config.multiStepRefinement = true;  config.multiStep.horizon = 2.0;  // 默认即是

const auto result = truck_model::calibrateCorneringStiffness(vehicle, segments, config);
// result.stiffness / stiffnessCovariance：最终三刚度及协方差（E 级，(B43)）
// result.coordinates / coordinateCovariance：(K_us, K_ar, l) → 在线层的输入
// result.predictionErrorCoordinates：D 级单独的结果；result.multiStepApplied
// result.lidarDelay / lidarDelayStd、accelerometerScale / accelerometerBias、offsets
// result.informationEigenvalues / informationEigenvectors：可辨识性诊断
```

| 配置 | 默认 | 含义与何时修改 |
|---|---|---|
| `prior.relativeStd` | 0.25 | 先验 \(\ln C\) 的标准差；轮胎数据可靠时调小 |
| `prior.tractorFront/tractorRear/semitrailer` | 见附录 B.1.4 | 各轴组的 `tyres`（胎数）、`nominalTyreLoad`（名义单胎载荷，单位 N，如 36000）、`corneringCoefficient`（1/rad）、`loadSensitivity` |
| `prior.steering.totalTrail / steeringStiffness` | 0.05 m / \(10^5\) N·m/rad | (B3) 的 \(n_{\rm t}\)、\(K_{\rm st}\)；`steeringStiffness` ≤ 0 时不计转向柔度 |
| `gradient.yawRateBias` | 0 | **必须**填静止标定值 |
| `gradient` 的其余字段 | 见表 9-1 下的列表 | 门控、抽稀与有效条件（附录 B.2.1、B.2.3）；离线 `forgettingTime` 为 ∞ |
| `prediction.yawRateNoiseStd / accelerationNoiseStd / lidarNoiseStd` | 0.1°/s / 0.05 m/s² / 0.5° | (B14) 的量测噪声，按实际传感器填写 |
| `prediction.yawRateBiasStd` | 0.5°/s | D、E 级陀螺零偏的先验标准差；用静止标定值时改为其精度（本研究 0.02°/s） |
| `prediction.steeringOffsetStd / accelerationBiasStd / lidarOffsetStd` | 0.5° / 0.2 m/s² / 3° | 首段其余三个偏置的先验标准差（附录 B.3.5） |
| `prediction.disturbanceDensity / lateralVelocityDensity / yawRateDensity / semitrailerYawRateDensity` | \(10^{-4}\) / \(10^{-4}\) / \(10^{-6}\) / \(10^{-6}\) | 过程噪声 \(q_{\rm b},q_v,q_{r1},q_{r2}\)（(B21)）；**辨识时必须小**（附录 B.7.4） |
| `prediction.initialLateralVelocityStd / initialYawRateStd / initialArticulationStd / initialDisturbanceStd` | 0.3 m/s / 0.02 rad/s / 0.05 rad / 0.3 m/s² | 每段的初始协方差 \(P_0\)（附录 B.3.5） |
| `prediction.shareOffsetsAcrossSegments` | true | 偏置在段间继承 |
| `prediction.minimumSpeed` | 3 m/s | 车速调度的下限与参与量测的最低车速 |
| `prediction.delayLower / delayUpper` | 0 / 0.6 s | 时延的允许区间：决定采用哪些雷达帧（附录 B.3.8）与 scoring 的时延边界；`lidarDelay` 须在其内 |
| `prediction.lidarDelayJitterStd` | 0.0866 s | (B23)，按时延分布填写 |
| `prediction.imuLeverArm` | 0 | IMU 在质心前方的距离 |
| `prediction.useAccelerometer / accelerometerScale / initialOffsets` | true / 1 / 0 | 加速度计行开关；未标定时用的 \(c_a\)；方案 B 给不出时的偏置初值（附录 B.3.5） |
| `calibrateAccelerometer` | true | 只在平路上为 true（附录 B.2.5） |
| `runSwarm / swarm / swarmSegments` | true / 24×60 / 全部 | PSO 开关、规模（种子等见附录 B.4.2）、子集 |
| `swarmPriorWidth` | 3.0 | PSO 盒子的半宽，单位为先验标准差（(B37)） |
| `scoring.maximumIterations / initialDamping / costTolerance / stepTolerance / finiteDifferenceStep` | 25 / \(10^{-3}\) / \(10^{-8}\) / \(10^{-4}\) / \(10^{-3}\) | Fisher scoring（附录 B.4.1）；`scoring.scale` 为空时取先验标准差 |
| `estimateLidarDelay / lidarDelay / lidarDelayPriorStd` | true / 0.25 / 0.1 | 时延估计 |
| `multiStepRefinement / multiStep.horizon` | true / 2.0 s | E 级开关与视界（取 MPC 预测时域） |
| `multiStep.windowStride / settling / outputPeriod` | 0.5 s / 2.0 s / 0.1 s | E 级窗口步距、每段开头跳过的时长、输出误差的间隔（附录 B.5.1） |
| `steadyStatePrior / steadyStatePriorInflation / steadyStatePriorFloor` | false / 3 / 0.01°/(m/s²) | P9 变体，附录 C.8，不推荐 |

**移植验收（单元测试）。** 移植流水线时至少移植并通过 `tests/test_stiffness_estimation.cpp` 中的以下测试（"线性真值"为第 10 章真值车去掉轮胎非线性、松弛、载荷转移、
滚阻并只留一根半挂车轴的版本，几何为仓库演示车，传感器 20 Hz）：

1. `testPriorMatchesHandComputation`：(B1)–(B5) 与手算一致（相对 \(10^{-12}\)），(B3) 的转向柔度使 \(K_{\rm us}>0\)。
2. `testGradientRegressionRecoversGradients`：12、18 m/s 准稳态台阶上加速度计比例相对误差 ≤1%、零偏 ≤0.02 m/s²；\(K_{\rm us},K_{\rm ar}\) ≤0.03°/(m/s²)，转角零偏 ≤0.05°，雷达零偏 ≤0.15°。
3. `testInnovationCostEqualsBatchLeastSquares`：(B30) 两边相对差 ≤ \(10^{-9}\)。
4. `testPredictionErrorRecoversExactModel`：15 m/s 伪随机 60 s 加正弦，时延固定 0.25 s，从三轴各偏 15% 的起点、几乎无信息的先验出发：收敛；\(C_{1f},C_{1r}\) ≤2%，
   \(C_{2r}\) 在 \(\max(3\sigma,1\%)\) 内；\(\sum\nu^2/S\) 除以量测数在 (0.8, 1.3) 内。
5. `testMultiStepRecoversExactModel`：同一数据上窗口数在 (140, 160) 内；真值处的 \(V_{\rm E}\) 小于 \(\ell\) 放大 10% 处；不可行坐标被拒绝；从偏 15% 的起点收敛，
   \(C_{1f},C_{1r}\) ≤2%、\(C_{2r}\) ≤4%。
6. `testFisherScoringFitsExponential`：\(y=ae^{-bt}\) 的两个参数误差 ≤1%。
7. `testParticleSwarmFindsGlobalMinimum`：越过欺骗性局部极小（最优值 < \(10^{-6}\)，极小点误差 ≤ \(10^{-3}\)），同一种子两次运行逐位相同。

### B.7 结果

B.7.1、B.7.2 的数据与第 8.1 节相同（名义 18 t、雷达 0.5°/3.5°，重载 30 t），由 `truck_stiffness_study` 同一次运行给出；
B.7.3 的蒙特卡洛与 B.7.4 是开发阶段的独立实验和记录，当前工具不复现。

#### B.7.1 离线标定

**试验场数据。** 车速 10/15/20 m/s，每个车速四段：准稳态台阶（±0.5/1.0/1.5/2.0 m/s²，保持 6 s）、正弦转向
（1.5 m/s²，0.3 Hz，4 周期）、伪随机转向（RMS 1.0 m/s²，40 个余弦 0.05–1.5 Hz，90 s）、直线（15 s）；共 12 段、644 s、
50 Hz。时延先验均值故意设为 0.2 s（真值 0.25 s）。

**表 B-1 三刚度**（kN/rad；误差相对第 10.5 节的真值；D 级 1σ 按 (B36b)，最终 1σ 按 (B43)）

| 工况 | 轴 | 真值 | 先验 A | D 级 | 误差 | 1σ | 最终 D+E | 误差 | 1σ |
|---|---|---|---|---|---|---|---|---|---|
| 名义 18 t，雷达 0.5° | \(C_{1f}\) | 224.9 | 258.9（+15.1%） | 219.7 | −2.32% | 0.06% | 222.1 | −1.26% | 1.08% |
| | \(C_{1r}\) | 585.5 | 623.5（+6.5%） | 562.8 | −3.89% | 0.08% | 571.5 | −2.40% | 1.55% |
| | \(C_{2r}\) | 724.1 | 646.2（−10.8%） | 661.0 | −8.70% | 0.55% | 681.1 | −5.93% | 3.09% |
| 名义 18 t，雷达 3.5° | \(C_{1f}\) | 224.9 | 258.9 | 219.7 | −2.32% | 0.06% | 222.1 | −1.26% | 1.09% |
| | \(C_{1r}\) | 585.5 | 623.5 | 562.5 | −3.92% | 0.08% | 571.4 | −2.41% | 1.58% |
| | \(C_{2r}\) | 724.1 | 646.2 | 654.1 | −9.66% | 0.75% | 677.6 | −6.42% | 3.68% |
| 重载 30 t，雷达 0.5° | \(C_{1f}\) | 224.9 | 258.9（+15.1%） | 221.7 | −1.43% | 0.07% | 224.7 | −0.10% | 1.36% |
| | \(C_{1r}\) | 758.4 | 855.0（+12.7%） | 733.6 | −3.26% | 0.08% | 745.3 | −1.73% | 1.59% |
| | \(C_{2r}\) | 1118.3 | 1028.2（−8.1%） | 1033.2 | −7.61% | 0.50% | 1063.0 | −4.94% | 2.93% |

**表 B-2 坐标与其他标定量**（梯度单位 °/(m/s²)；耗时含数据仿真）

| 工况 | \(K_{\rm us}\) 真值/估计 | \(K_{\rm ar}\) 真值/估计 | \(\ell\) 真值/估计 | 时延 [s] | \(c_a\) | PSO 评估 | 迭代 D/E | 耗时 [s] |
|---|---|---|---|---|---|---|---|---|
| 名义，0.5° | 0.225 / 0.216 | 0.234 / 0.209 | 1.048 / 1.074 | 0.255 ± 0.004 | 1.0577 | 1464 | 9 / 5 | 24.2 |
| 名义，3.5° | 0.225 / 0.216 | 0.234 / 0.205 | 1.048 / 1.074 | 0.259 ± 0.022 | 1.0577 | 552 | 13 / 8 | 17.4 |
| 重载，0.5° | 0.076 / 0.056 | 0.320 / 0.295 | 1.198 / 1.219 | 0.253 ± 0.004 | 1.0575 | 1320 | 6 / 5 | 22.1 |

加速度计比例真值 1.0589。E 级把三轴误差减小了约 1/3 到一半（重载 \(C_{1f}\) 几乎消除：−1.43% → −0.10%）：\(C_{2r}\) 对应的 \(D_{2r}=\ell-K_{\rm ar}\) 从 D 级的
\(1.091-0.199=0.892\) 变为 \(1.074-0.209=0.865\)（真值 0.814），\(\ell\) 与 \(K_{\rm ar}\) 两项误差同时缩小。

![方案 B 的准稳态记录与拟合直线](images/stiffness_steady_state_fit.svg)

**单轴 docs/1 §6 (K27) 模型对照。** 同一批数据不计轴组项（即 (S13b) 的 \(\lambda_{2r}=0\)）：\(C_{1f}\) −2.41%、\(C_{1r}\) −7.67%、\(C_{2r}\) +17.3%（只用 D 级时为 +57.1%），
铰接角 2 s 预测误差 0.097°（正确模型 0.044°）。D 级的统计协方差不会报警（单轴模型时 \(C_{2r}\) 的 1σ 仍只有 1.2%）；(B43) 的最终 1σ 能提示这类缺项：
\(C_{2r}\) 的 1σ 从正确模型的 3.1% 升到 25.4%，+17% 的误差落在 1σ 之内（D、E 两级之差 \(\boldsymbol d\boldsymbol d^T\) 变大）。这一点与精简方案不同，
后者的残差 \(\rho\) 对缺项不敏感（第 8.6 节）。E 级降低了偏差，但不能代替正确的模型。

#### B.7.2 可辨识性（预测误差准则）

固定 \(K_{\rm us},K_{\rm ar}\) 为最终值、只改变 \(\ell\)，分别在准稳态台阶段（3 段，261 s）和正弦 + 伪随机段（6 段，338 s）上
计算 D 级准则 (B27)，表中 \(\Delta V_{\rm D}\) 为相对该剖面最小值的增量（无量纲）：

| \(\ell\) 相对最终值 | −20% | −10% | −5% | 0 | +2.5% | +5% | +10% | +20% |
|---|---|---|---|---|---|---|---|---|
| 准稳态 \(\Delta V_{\rm D}\) | 2783 | 770 | 267 | 31 | 0 | 21 | 204 | 1036 |
| 瞬态 \(\Delta V_{\rm D}\) | 116014 | 28925 | 8344 | 93 | 0 | 2314 | 13409 | 56912 |

两条曲线在 2.5% 步长的网格上都在 +2.5% 处最小，接近 D 级自己的 \(\ell\)（比最终值大 1.5%）；±10% 处瞬态数据的增量是
准稳态的 38–66 倍：\(\ell\) 主要来自瞬态。E 级把 \(\ell\) 从 D 级准则的极小点向真值方向移动了 1.5%。

#### B.7.3 一致性与采样率

开发阶段在线性真值上对 D 级做过蒙特卡洛（15 m/s 伪随机 60 s + 正弦，雷达 0.5°，8 个种子，从真值起步，先验几乎无信息；
当前工具不复现，单元测试 `testPredictionErrorRecoversExactModel` 只检查同一工况在 20 Hz 下的单个种子）：

| 采样率 | \(C_{2r}\) 误差均值 | 实测标准差 | 报告的 1σ（平均） |
|---|---|---|---|
| 20 Hz | −0.37% | 1.47% | 2.16% |
| 50 Hz | −0.50% | 1.71% | 1.86% |

估计器无偏，协方差一致（略保守）。20 Hz 下单独施加转角噪声时 \(C_{1f},C_{1r}\) 偏低约 1%（输入的变量误差，带内噪声功率
与采样率成反比），个别种子 \(C_{2r}\) 可偏 +9.5%（约 4σ）；因此**试验场按 50 Hz 记录**。E 级在线性真值上同样无偏
（表 C-2；单元测试 `testMultiStepRecoversExactModel`）。

#### B.7.4 实现中的教训

- **过程噪声。** 最初按状态估计的常用量级取值（\(q_v=0.02\ \mathrm{m^2/s^3}\)、\(q_r=2\times10^{-4}\)、\(q_{\rm b}=0.01\)），完整流水线在线性真值上
  就给出 −26% / −30% / −33% 的误差，完整真值上 \(\ell\) 估成 1.575（真值 1.048）：\(q_v=0.02\) 允许 \(v_{y1}\) 每秒随机游走 \(\sqrt{0.02}=0.14\) m/s，
  滤波器用过程噪声"解释"侧向运动，似然不再约束 \(\ell\)。改为辨识量级（\(q_v,q_{r1},q_{r2},q_{\rm b}=10^{-4},10^{-6},10^{-6},10^{-4}\)，单位见附录 B.3.3）后问题消失。
  **规则：辨识用的 \(Q\) 只反映真实的模型误差。** 这一点在附录 C以另一种形式重现：\(Q=0\) 的输出误差法和多步法都比一步预测更稳健。
- **多轴组。** 见第 3.4 节与附录 B.7.1的单轴对照。
- **陀螺零偏。** 不扣静止零偏时，加速度计零偏被估成 −0.006（真值 0.04）（附录 B.2.6）。
- **PSO 拓扑。** 全局最优拓扑在种子粒子所在的局部盆地里停滞；环形拓扑解决（附录 B.4.2）。

---

## 附录 C 候选方案的推导与比选

本附录回答"有没有比现有方案更好的方案"：列出 21 种候选方案，逐一推导；其中 16 种在相同数据上实现并
数值比较，5 种因需要额外传感器或明显被其他方案支配而只做分析。P21 即正文第 6 章的推荐方案，推导见正文，
这里只列结果。结论在 C.16 节。

### C.1 比选口径

- **数据**：4 组试验场数据（名义 18 t 三组不同的噪声与伪随机转向种子，重载 30 t 一组），每组 12 段、
  644 s、50 Hz，雷达 0.5°、时延 \(U(0.1,0.4)\) s 且只有到达时刻（工况见第 7.1 节）。
- **两种真值**（第 10 章）：**线性真值**与 (K27) 模型（docs/1 §6）结构一致（线性轮胎、无松弛、无载荷转移、单轴半挂车），
  只检验估计器本身的统计性质；**完整真值**含轮胎非线性与载荷敏感、松弛、载荷转移、转向柔度、三轴组、
  滚阻，检验对模型结构误差的敏感程度。
- **共同预处理**（所有方案相同）：静止陀螺零偏；方案 A 的先验；方案 B 的加速度计标定与梯度，
  给出起点 \((K_{\rm us}^{\rm B},K_{\rm ar}^{\rm B},\ell^{\rm A})\) 与偏置初值。不能估计时延的方案使用方案 D 估出的 \(\bar\tau\)。
  P21 不用这些预处理：零偏取自引导段（(S22)），起点是搜索盒（(S32)），时延取已知值（可选地作第 4 维搜索）。
- **指标**：三轴误差绝对值的 4 组平均；三轴误差 RMS 的 4 组平均；4 组中的最差误差；独立验证工况上
  2 s 开环预测的横向与铰接角 RMS（第 8.3 节）；单线程耗时。

### C.2 方案一览

| 编号 | 方案 | 类别 | 关键公式 | 在线 | 状态 |
|---|---|---|---|---|---|
| P1 | 物理先验 A | 先验 | (B1)–(B5) | — | 实现 |
| P2 | 稳态梯度回归 B + 先验水平 | 稳态回归 | (B6)–(B13) | 可（遗忘 RLS） | 实现 |
| P3 | 逆动力学免侧偏回归 | 瞬态直接回归 | (C1)–(C4) | 可 | 实现 |
| P4 | 频域响应拟合（≤1.5 Hz） | 频域 | (C5)–(C7) | 否 | 实现 |
| P5 | 频域响应拟合（≤0.8 Hz） | 频域 | 同上 | 否 | 实现 |
| P6 | 输出误差 + PSO（最初设想） | 时域批量 | (C8)–(C10) | 否 | 实现 |
| P7 | 输出误差 + PSO + 局部精修 | 时域批量 | (C8)–(C10)、(B33)–(B36b) | 否 | 实现 |
| P8 | 预测误差法（A+B+C+D） | 时域批量 | (B14)–(B38) | 窗口 | 实现 |
| P9 | 稳态约束预测误差法 | 时域批量 | (C11) | 窗口 | 实现 |
| P10 | 多步预测误差法（单独） | 时域批量 | (B39)–(B42) | 窗口 | 实现 |
| P11 | 预测误差 + 多步精修（A+B+C+D+E） | 时域批量 | 附录 B.5 | 窗口 | 实现（高精度选项） |
| P12 | 增广状态 EKF 联合估计 | 递推滤波 | (C12)–(C14) | 是 | 实现 |
| P13 | 参数粒子滤波（边缘化） | 序贯蒙特卡洛 | (C15)–(C17) | 是 | 实现 |
| P14 | 平滑—回归交替（EM 型） | 交替优化 | (C18)(C19) | 否 | 实现 |
| P15 | 贝叶斯 MCMC | 后验抽样 | (C20)(C21) | 否 | 实现 |
| P16 | ARX / 子空间两步法 | 黑箱 + 映射 | (C22) | — | 分析 |
| P17 | 模态参数匹配 | 特征值反演 | (C23) | — | 分析 |
| P18 | GNSS/INS 侧偏直测 | 附加传感器 | (C24) | — | 分析 |
| P19 | 学习类（PINN、ANN 辅助滤波） | 数据驱动 | — | — | 分析 |
| P20 | UKF / CKF 联合估计 | 递推滤波 | P12 的 sigma 点版本 | 是 | 分析 |
| P21 | **直接 PSO：整段开环输出误差（第 6 章）** | 时域批量 | (S21)–(S36) | 周期批处理（第 9.10 节） | 实现（推荐） |

近年文献中与各类方案对应的做法（第 14 章）：进化算法 / PSO 离线辨识 [1]–[3]（P6、P7、P21）；遗忘因子最小二乘在线回归 [2][3]、
在线曲率响应表估计 [20]（与 P2 同属稳态响应）；免质心侧偏回归 [13][14]（P3）；联合 EKF [7]、UKF [6][8]（P12、P20）；灰箱在线辨识 [15]；
滚动时域（滑窗）估计 [9]–[11]（附录 B.3.7 的滑窗批量等价、第 9.4 节的窗口求解）；数据驱动的模态分解 [16]（与 P16、P17 同类）；
GNSS/INS 侧偏测量 [17]（P18）；学习类 [18]（P19）；可观性与可估性分析 [6][8][19]（第 5 章）；用奇异值判断激励 [12]（第 5.1 节的信息矩阵分解）；
PSO 用于整定滤波器或控制器参数 [4][5]（不是本文的用法）。

### C.3 P1、P2：物理先验与稳态回归

推导见附录 B.1、B.2。P1 零数据，但完整真值上每轴误差 6–15%（线性真值上 30 t 的 \(C_{2r}\) 达 +52%），且梯度几乎未知；P2 用稳态数据把两个梯度定准
（名义车 \(K_{\rm us}=0.213\)，真值 0.225；\(K_{\rm ar}=0.233\)，真值 0.234），但 \(\ell\) 仍来自先验，
所以三个刚度仍有同向误差（完整真值上 18 t 为 +4%–+9%，30 t 为 +13%–+18%；第 3.6 节的不可辨识方向）。

### C.4 P3：逆动力学免侧偏回归

**思路。** (S9) 是纯运动学（只用了 (S1) 的侧偏角定义），在线性模型中**任何时刻**都成立，不只在稳态；只要知道各轴力，
由 \(\alpha_i=F_i/C_i\) 它对 \(1/C_i\) 就是线性方程，而且不含测不到的 \(v_{y1}\)。轴力可以由 docs/1 §3.2 (K8) 反解。

**轴力。** 记 \(a'_2\equiv a_{y1}-d_1\dot r_1-a_2\dot r_2\)。由 docs/1 §4 (K13) 与 docs/2 §4 (D32)，
\(\dot v_{y2}+Ur_2=\dot v_{y1}+Ur_1-d_1\dot r_1-a_2\dot r_2=a'_2\)（即第 2.1 节第 1 步的半挂车横向加速度 \(a_{y2}\)）。
docs/1 §3.2 (K8) 第三式给出 \(F_{2r}-F_{h,y1}=m_2a'_2\)；第四式加上轴组力矩 \(-J_{2r}r_2/U\)（(S13a)）为
\(I_2\dot r_2=-b_2F_{2r}-a_2F_{h,y1}-J_{2r}r_2/U\)，即 \(-b_2F_{2r}-a_2F_{h,y1}=I_2\dot r_2+J_{2r}r_2/U\equiv M_2\)（N·m，可由量测算出）。
把 \(F_{2r}=F_{h,y1}+m_2a'_2\) 代入：\(-b_2F_{h,y1}-b_2m_2a'_2-a_2F_{h,y1}=-L_2F_{h,y1}-b_2m_2a'_2=M_2\)，解出 \(F_{h,y1}\)。
牵引车两式：\(F_{1f}+F_{1r}=m_1a_{y1}-F_{h,y1}\)；偏航式加轴组力矩为 \(a_1F_{1f}-b_1F_{1r}=I_1\dot r_1+J_{1r}r_1/U+d_1F_{h,y1}\equiv M_1\)。
与第 3.2 节同样，前式乘 \(b_1\) 加后式、前式乘 \(a_1\) 减后式：

\[
F_{h,y1}=-\frac{M_2+b_2m_2a'_2}{L_2},\quad F_{2r}=F_{h,y1}+m_2a'_2,\quad
F_{1f}=\frac{b_1(m_1a_{y1}-F_{h,y1})+M_1}{L_1},\quad F_{1r}=\frac{a_1(m_1a_{y1}-F_{h,y1})-M_1}{L_1}.
\tag{C1}
\]

**回归。** 把 \(\alpha_i=F_i/C_i\)、\(\delta=\delta_{\rm m}-\delta_0\)、\(\phi=\phi_{\rm m}-\phi_0\) 代入 (S9)，零偏移到左边：

\[
\frac{F_{1f}}{C_{1f}}-\frac{F_{1r}}{C_{1r}}+\delta_0=\delta_{\rm m}-\frac{L_1r_1}{U},\qquad
\frac{F_{1r}}{C_{1r}}-\frac{F_{2r}}{C_{2r}}+\phi_0=\phi_{\rm m}+\frac{(b_1-d_1)r_1-L_2r_2}{U},
\tag{C2}
\]

对 \([1/C_{1f},1/C_{1r},1/C_{2r},\delta_0,\phi_0]\) 线性。所需的 \(\dot r_1\) 由陀螺局部二次拟合求导，
\(r_2=r_1-\dot\phi\)、\(\dot r_2=\dot r_1-\ddot\phi\) 由雷达序列局部二次拟合得到；\(\bar\tau\) 网格搜索，
两类方程按各自残差加权，\(J_{2r}\) 随 \(C_{2r}\) 迭代：

\[
V_{\rm ID}=\min\sum_k\Big[\frac{e_{1,k}^2}{\hat\sigma_1^2}+\frac{e_{2,k}^2}{\hat\sigma_2^2}\Big],\qquad e_{1,k},e_{2,k}\ \text{为第 }k\text{ 个样本上 (C2) 两式的残差},
\tag{C3}
\]

\(\hat\sigma_1,\hat\sigma_2\) 为两类方程残差的标准差估计（交替地由上一轮残差算出）。

**误差分析。** 设局部窗口内 \(n\) 个等间隔点的时间坐标为 \(s_i\in[-h,h]\)（\(h\) 为半窗长，以窗口中心为原点），量测噪声方差 \(\sigma^2\)，
做二次拟合 \(c_0+c_1s+c_2s^2\)。由对称性 \(\sum s_i=\sum s_i^3=0\)，\(c_1\) 与 \(c_0,c_2\) 解耦；连续近似下
\(\sum1=n\)、\(\sum s_i^2\approx nh^2/3\)、\(\sum s_i^4\approx nh^4/5\)。\((c_0,c_2)\) 的最小二乘协方差为
\(\sigma^2\begin{bmatrix}n&nh^2/3\\nh^2/3&nh^4/5\end{bmatrix}^{-1}\)，其 (2,2) 元为
\(\sigma^2n/\big(n\cdot nh^4/5-(nh^2/3)^2\big)=\sigma^2/\big(nh^4(1/5-1/9)\big)=45\sigma^2/(4nh^4)\)。二阶导数估计为 \(2c_2\)，于是

\[
\operatorname{Var}\ddot\phi=\operatorname{Var}(2c_2)=\frac{45\sigma_\phi^2}{nh^4}.
\tag{C4}
\]

\(\sigma_\phi=0.5^\circ=8.73\times10^{-3}\) rad、\(h=0.6\) s、\(n\approx12\)（10 Hz 雷达）时
\(\sigma_{\ddot\phi}=\sqrt{45\times(8.73\times10^{-3})^2/(12\times0.6^4)}\approx0.047\ \mathrm{rad/s^2}\)；此外 1.2 s 窗口的平滑会扭曲
0.5 Hz 以上的分量，扫描时刻还有 \(\sigma_\tau=0.087\) s 的不确定。这些误差通过 \(I_2\dot r_2\)、\(m_2a_2\dot r_2\) 进入
\(F_{2r}\) 和 \(F_{h,y1}\)，回归量带误差（变量误差），\(1/C_{2r}\) 的系数被压缩，\(C_{2r}\) 系统性偏大。

**结果。** 线性真值上 \(C_{2r}\) 仍偏 +36%，完整真值上偏 +26% 且 2 组给出非正柔度。**结论**：思路优雅
（闭式、不需要 \(v_{y1}\)），但需要可靠的 \(\ddot\phi\)；如果半挂车装有陀螺（直接测 \(r_2\)），它会是很好的在线方案，
本车传感器条件下不可用。

### C.5 P4、P5：频域响应拟合

**谱估计。** 伪随机转向段（两端各去掉 4 s）用 Welch 法（1024 点即 50 Hz 下 20.5 s 的 Hann 窗、50% 重叠，每段先去均值，\(n_d\) 段平均）求输入 \(u=\delta_{\rm m}\) 与某一输出 \(y\)
（\(r_{1,\rm m}\)、\(a_{{\rm m},y1}\) 或 \(\phi_{\rm m}\)）的互谱 \(\hat S_{uy}\) 与自谱 \(\hat S_{uu},\hat S_{yy}\)；\(\omega\)（rad/s）为角频率，\(j\) 为虚数单位
（本节中不作下标），\(\hat H\) 为频响估计，\(\hat\gamma^2\) 为相干函数：

\[
\hat H(j\omega)=\frac{\hat S_{uy}}{\hat S_{uu}},\qquad
\hat\gamma^2=\frac{\lvert\hat S_{uy}\rvert^2}{\hat S_{uu}\hat S_{yy}},\qquad
\operatorname{Var}\hat H\approx\frac{1-\hat\gamma^2}{2n_d\hat\gamma^2}\lvert\hat H\rvert^2 .
\tag{C5}
\]

第三式是频响估计的方差近似（Bendat–Piersol，参考文献 [32]），其中的相对方差不小于 \(10^{-6}\)。雷达序列按到达时刻、转角按采样时刻线性插值到 10 Hz 网格后
同样处理（256 点即 25.6 s 的窗）。只保留 ≥ 0.04 Hz 且 \(\hat\gamma^2\ge0.5\) 的频点。

**模型频响。** 对 docs/1 §6 (K27) \(\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+\boldsymbol B_p\delta\) 取 Fourier 变换，
\(\boldsymbol X_p(j\omega)=(j\omega I-A_p)^{-1}\boldsymbol B_p\,\delta(j\omega)\)；输出 \(r_1=\boldsymbol e_2^T\boldsymbol x_p\)、\(\phi=\boldsymbol e_4^T\boldsymbol x_p\)
（四维单位向量），加速度计按 (B25)(B26)（零偏只在直流，略去）：

\[
\begin{aligned}
G_r&=\boldsymbol e_2^T(j\omega I-A_p)^{-1}\boldsymbol B_p,\qquad
G_a=c_a\big[(A_{p,1}+x_{\rm imu}A_{p,2}+U\boldsymbol e_2^T)(j\omega I-A_p)^{-1}\boldsymbol B_p+B_{p,1}+x_{\rm imu}B_{p,2}\big],\\
G_\phi&=\boldsymbol e_4^T(j\omega I-A_p)^{-1}\boldsymbol B_p\cdot e^{-j\omega\bar\tau}\cdot\frac{\sin(\omega w_\tau/2)}{\omega w_\tau/2}\cdot\Big[\frac{\sin(\omega T_g/2)}{\omega T_g/2}\Big]^2 .
\end{aligned}
\tag{C6}
\]

\(e^{-j\omega\bar\tau}\) 是平均时延的纯滞后；最后两个因子的来历：时延偏差 \(\tilde\tau\sim U(-w_\tau/2,w_\tau/2)\)（\(w_\tau=\tau_{\rm hi}-\tau_{\rm lo}\) 为时延分布宽度）时
平均响应乘以 \(\mathrm E[e^{-j\omega\tilde\tau}]=\frac1{w_\tau}\int_{-w_\tau/2}^{w_\tau/2}e^{-j\omega t}dt=\frac{e^{j\omega w_\tau/2}-e^{-j\omega w_\tau/2}}{j\omega w_\tau}=\frac{\sin(\omega w_\tau/2)}{\omega w_\tau/2}\)；
间隔 \(T_g\)（约 0.1 s，雷达帧间隔）的线性插值相当于与半宽 \(T_g\) 的三角形核卷积，三角形核是两个宽 \(T_g\) 的矩形核的卷积，
每个矩形核的频响为 \(\sin(\omega T_g/2)/(\omega T_g/2)\)，所以为其平方。准则（\(G\) 取对应通道的 \(G_r,G_a,G_\phi\)）：

\[
V_{\rm FD}(\boldsymbol\vartheta)=\sum_{\text{通道,频点}}\frac{\lvert\hat H(j\omega)-G(j\omega;\boldsymbol\vartheta)\rvert^2}{\operatorname{Var}\hat H}.
\tag{C7}
\]

求解时在 \(V_{\rm FD}\) 上加先验（与 (B33) 同形）：\(\boldsymbol k\) 取 (B5)，\(\bar\tau\sim\mathcal N(0.2,0.1^2)\) s；从方案 B 的起点与 \(\bar\tau=0.2\) s 出发用 Fisher scoring（附录 B.4.1）求解，
\(\bar\tau\) 限在 [0, 0.6] s。

**评价。** 优点是零偏、横坡、加速度计零偏都在直流，自然消失。缺点是 (C5) 让每个频点按自己的信噪比
加权：高频点的相干性同样很高，权重很大，而轮胎松弛滞后（时间常数 \(\sigma_\alpha/U\approx40\) ms，1 Hz 处
相位约 0.25 rad）恰好集中在高频。结果：线性真值上 RMS 1.7%，但 4 组的 12 个误差全为正（\(C_{2r}\) 平均 +2.9%），即有偏，精度也低于时域方法；
完整真值上 \(C_{2r}\) 偏 −46%。只用 0.8 Hz 以下时偏差降到 −7%，但直流附近信息不足，2 s 横向预测误差变差到 0.045 m。
它只能用试验矩阵中的伪随机（多正弦）转向段，准稳态台阶与正弦段用不上。

### C.6 P6、P7：输出误差 + PSO

这是方案讨论最初提出的思路："用 PSO 搜刚度，适应度怎么构造"。构造的要点是：适应度只用可测量
\((r_{1,\rm m},a_{{\rm m},y1},\phi_{\rm m})\)；把每段数据切成 10 s 窗口（多重打靶，避免长时间开环积分），
每个窗口的初始状态和全局偏置作为"讨厌参数"消去；时延作为第 4 维一起搜。记 \(w\) 为窗口编号，\(\boldsymbol x_0^{(w)}\) 为窗口 \(w\) 的初始状态，
\(\hat y_k\) 为由 docs/1 §6 (K27) 模型从 \(\boldsymbol x_0^{(w)}\) 开环（无过程噪声）推出、再按 (B22)(B24)(B26) 加上偏置得到的第 \(k\) 个量测的预测，
\(R_k\) 为其噪声方差：

\[
V_{\rm OE}(\boldsymbol\vartheta)=\min_{\{\boldsymbol x_0^{(w)}\},\ \delta_0,b_r,b_a,\phi_0}\ \sum_w\sum_{k\in w}\frac{\big(y_k-\hat y_k(\boldsymbol\vartheta,\boldsymbol x_0^{(w)},\text{偏置})\big)^2}{R_k}.
\tag{C8}
\]

**命题**：(C8) 等于过程噪声取零的 Kalman 滤波器的归一化新息平方和，

\[
V_{\rm OE}(\boldsymbol\vartheta)=\sum_k\frac{\nu_k^2}{S_k}\Big|_{Q_d=0}.
\tag{C9}
\]

**证明**：在 (B30) 中令 \(Q_d=0\)，批量代价里没有过程噪声项，状态轨迹完全由初值和偏置决定，
对 \(X\) 取最小就是对初值和偏置取最小，即 (C8)（初值上的弱先验趋于零权重）。∎ 所以"消去讨厌参数"
不需要额外的线性最小二乘，滤波器自动完成（变量投影），输出误差法就是 \(Q=0\) 的预测误差法。

PSO 设置同 (B37)(B38)，适应度为

\[
\text{fitness}(\boldsymbol\vartheta)=V_{\rm OE}(\boldsymbol\vartheta)\quad(\text{无先验}),\qquad 24\ \text{粒子},\ \text{至多}\ 60\ \text{代}.
\tag{C10}
\]

时延作为第 4 维在 [0.02, 0.58] s 内搜索（(B37)），停止判据同附录 B.4.2（连续 15 代相对改进 ≤ \(10^{-6}\)）。
**结果**（全部数据上搜索；18 t 第 1 组与 30 t 组跑满 60 代，1464 次评估、约 80 s；18 t 第 2、3 组按相对停滞判据在第 17 代停止，432 次评估、约 23 s；平均 51.5 s，
每次评估约 55 ms）：只用 PSO 时，完整真值 RMS 6.78%（最差 15.4%），线性真值 0.48%；加上局部精修（P7）后为 4.67% 与 0.15%。**结论**：(1) 适应度定义对了，
输出误差法是一致的；(2) PSO 单独使用受其收敛判据限制，必须接局部精修，而且给不出不确定度；(3) 计算量大（平均耗时仅次于 MCMC 的 84.5 s）。
P7 在完整真值上比预测误差法（5.48%）偏差小，原因与多步法相同：\(Q=0\) 时滤波器不能用过程噪声吸收模型误差，
参数必须独自解释长时间的响应。

**P21（正文第 6 章）是 P6 的工程化版本**，改了四处（第 6.1 节）：(1) 不分窗、不打靶，每段从直行引导段的零初值开环仿真到底，
零偏取引导段均值（(S22)），每次评估只是一遍 (S25) 的递推，不需要滤波器（每次约 6 ms，P6 约 55 ms）；
(2) 在 \(\ln C\) 的物理范围盒内搜索（(S32)），不需要方案 A、B 给起点；(3) 加速度计比例与零偏在适应度内部闭式求出（(S30)），
不取自稳态回归；(4) 32 粒子、最多 150 代并带绝对停滞判据（(S33)），跑到停滞为止，再以 Levenberg–Marquardt 精修收尾（(S33a)）。不确定度另由有限差分
Gauss–Newton 信息给出（(S34)(S35)）。此外 P6 把时延作为第 4 维搜索，P21 取已知的平均时延（本研究 0.25 s）。结果：完整真值 RMS 4.42%（P6 为 6.78%，P7 为 4.67%），
线性真值 0.17%，耗时 17.6 s。
整段开环比 10 s 窗口更强调稳态增益与慢动态，这也是它在完整真值上比 P7 略好的原因（第 6.8 节）。

### C.7 P8：预测误差法

推导见附录 B.3、B.4。线性真值上 RMS 0.15%，是统计上最有效的一类；完整真值上 5.48%（\(C_{2r}\) −8.5%）。
一步预测（20 ms）准则逐个新息地比较，高频处的模型失配（松弛滞后等）被当作信息拟合，误差主要被
最弱的 \(\ell\) 与 \(K_{\rm ar}\) 吸收。

### C.8 P9：稳态约束预测误差法

把 (B33) 中 \((K_{\rm us},K_{\rm ar})\) 的先验换成方案 B 的结果：

\[
(K_{\rm us},K_{\rm ar})\sim\mathcal N\big((K_{\rm us}^{\rm B},K_{\rm ar}^{\rm B}),\ \operatorname{diag}(\sigma_{K_{\rm us}}^{{\rm B}2},\sigma_{K_{\rm ar}}^{{\rm B}2})\big),\qquad \ell\ \text{仍用 (B5)}.
\tag{C11}
\]

\(K^{\rm B}\) 为方案 B 的回归斜率，\(\sigma^{\rm B}\) 为 (B8) 的斜率标准差乘放大系数（默认 3）后与下限 0.01°/(m/s²) 取大者
（配置 `steadyStatePriorInflation`、`steadyStatePriorFloor`）。比选中用的是强约束形式：放大系数 1、下限 \(10^{-7}\) rad·s²/m，即直接用 (B8) 的标准差
（`examples/stiffness_study/scheme_library.cpp`）。

结果 5.35%，与 P8 几乎相同：瞬态数据对两个梯度的信息本来就多于稳态回归，强加稳态约束移动不了多少；
而且稳态回归在 2 m/s² 附近同样受轮胎非线性影响。库中保留此选项（`steadyStatePrior`，默认关闭）。

### C.9 P10、P11：多步预测误差法

推导见附录 B.5。准则比较的是从滤波状态出发、开环预测 2 s 的输出与量测之差，正是 MPC 使用模型的方式。
线性真值上 0.13%，与 P8 同样有效；完整真值上 3.66%，所有方案中最小。P10 从 B 的起点单独求解，
P11 从 P8 的解出发，两者收敛到几乎同一点（4 组数据上三轴误差相差不到 0.001 个百分点），说明这个准则在初值附近是良态的。

### C.10 P12：增广状态 EKF 联合估计

把刚度坐标当作常值状态：

\[
\boldsymbol z=\begin{bmatrix}\boldsymbol x_{\rm a}\\\boldsymbol k\end{bmatrix},\qquad \dot{\boldsymbol k}=\boldsymbol 0 .
\tag{C12}
\]

\(\boldsymbol z\)（12 维）为联合状态。\(\boldsymbol k\) 通过 \(A_p,\boldsymbol B_p\) 进入状态方程，系统是双线性的（状态与参数相乘），
扩展 Kalman 滤波在当前估计处线性化，雅可比用有限差分求：

\[
\Phi_{\rm z}=\begin{bmatrix}\Phi_{\rm a}(\boldsymbol k)&\dfrac{\partial}{\partial\boldsymbol k}\Big(\Phi_{\rm a}\boldsymbol x_{\rm a}+\begin{bmatrix}\boldsymbol\Gamma_0\\0\end{bmatrix}u_k+\begin{bmatrix}\boldsymbol\Gamma_1\\0\end{bmatrix}s_k\Big)\\0&I_3\end{bmatrix},
\qquad
\boldsymbol h_{\rm z}^T=\Big[\boldsymbol h^T,\ \frac{\partial\hat y}{\partial\boldsymbol k}\Big].
\tag{C13}
\]

\(\Phi_{\rm z}\) 为联合转移矩阵（右上块是 (B20a) 的预测式对 \(\boldsymbol k\) 的偏导），\(\boldsymbol h_{\rm z}\) 为联合量测行向量，\(\hat y=\boldsymbol h^T\boldsymbol x_{\rm a}+c\)
为量测预测（加速度计行的 \(\boldsymbol h\) 与 \(c\) 含 \(A_p,\boldsymbol B_p\)，所以对 \(\boldsymbol k\) 有偏导；其余行为零）。初值取 B 的起点、协方差取 (B5)，
雷达事件落在最近采样点，时延取 P8 的估计；整批数据只过一遍，取最后一个样本处联合状态的后三个分量：

\[
\hat{\boldsymbol k}=[z_{10},z_{11},z_{12}]^T\big|_{\text{最后一个样本}} .
\tag{C14}
\]

**结果**：线性真值 0.14%，完整真值 3.78%（第二），每组只需约 0.3 s，天然可在线。**不足**：不能估计时延；
结果依赖初始协方差与数据顺序，线性化误差没有保证；滤波协方差通常过于乐观；在线使用时需要给 \(\boldsymbol k\)
加随机游走并整定其强度。可作为在线层的候选引擎，但离线标定的可复现性不如批量方法。

### C.11 P13：参数粒子滤波（边缘化）

粒子只携带 \(\boldsymbol\vartheta\)，状态由每个粒子各自的 Kalman 滤波解析处理（Rao–Blackwell 化）。共 \(N_{\rm p}\) 个粒子，第 \(i\) 个粒子的参数为
\(\boldsymbol\vartheta_i\)、权为 \(\varpi_i\)。数据切成约 10 s 的窗口，每个窗口单独构成一个预测误差问题：滤波状态按附录 B.3.5 重新初始化，偏置回到方案 B 给出的初值，
不从上一窗口继承。按窗口依次更新权重，窗口 \(w\) 的似然取 \(\exp(-\tfrac12V_{\rm D}^{(w)})\)，\(V_{\rm D}^{(w)}\) 为 (B27) 在这个单独的问题上的值。
这不是 (B28) 的精确分解：精确的因子应以此前全部数据为条件，窗口似然之积丢掉了状态与偏置跨窗口携带的信息，只是近似：

\[
\varpi_i\leftarrow\varpi_i\exp\!\big(-\tfrac12V_{\rm D}^{(w)}(\boldsymbol\vartheta_i)\big),\qquad \text{再归一化使}\ \sum_i\varpi_i=1,
\tag{C15}
\]
\[
\mathrm{ESS}=1\Big/\sum_i\varpi_i^2,\qquad \mathrm{ESS}<N_{\rm p}/2\ \text{时系统重采样},
\tag{C16}
\]

ESS 为有效样本数（权重全相等时为 \(N_{\rm p}\)，全部集中在一个粒子时为 1）。重采样后用 Liu–West 核移动保持多样性（参考文献 [30]）：

\[
\boldsymbol\vartheta_i\leftarrow a_{\rm LW}\boldsymbol\vartheta_i+(1-a_{\rm LW})\bar{\boldsymbol\vartheta}+\sqrt{1-a_{\rm LW}^2}\,\mathcal N(\boldsymbol 0,\hat V),
\tag{C17}
\]

\(a_{\rm LW}=0.98\) 为收缩系数，\(\bar{\boldsymbol\vartheta}\)、\(\hat V\) 为粒子云的加权均值与协方差。移动后均值为
\(a_{\rm LW}\bar{\boldsymbol\vartheta}+(1-a_{\rm LW})\bar{\boldsymbol\vartheta}=\bar{\boldsymbol\vartheta}\)，协方差为 \(a_{\rm LW}^2\hat V+(1-a_{\rm LW}^2)\hat V=\hat V\)：粒子云的均值和方差不变。

**结果**（128 粒子）：线性真值 3.75%，完整真值 6.12%，计算量是一次 PEM 评估的 128 倍。窗口似然非常尖锐，
权重很快退化，核移动只能在已坍缩的粒子云附近抖动（粒子贫化；赵晋海等 2025（参考文献 [22]）用自适应遗传操作缓解的正是
这一问题）。对 3 个静态参数，抽样方法远不如基于梯度的最大似然有效。

### C.12 P14：平滑—回归交替（EM 型）

固定 \(\boldsymbol k\) 时用 RTS（Rauch–Tung–Striebel）固定区间平滑得到状态；固定状态时 (S3) 对 \(\boldsymbol C=[C_{1f},C_{1r},C_{2r}]^T\) 是线性回归。
上标 \((i)\) 为迭代次数：

\[
\text{E 步：}\ \hat{\boldsymbol x}_{{\rm a},k}=\mathrm E[\boldsymbol x_{{\rm a},k}\mid\boldsymbol y_{1:N};\boldsymbol k^{(i)}];
\tag{C18}
\]
\[
\text{M 步：}\ \boldsymbol C^{(i+1)}=\arg\min_{\boldsymbol C}\sum_k\Big\lVert M_e\begin{bmatrix}f_{y1}-Ur_1\\\dot r_1\\\dot r_2\end{bmatrix}_k+Ur_1\begin{bmatrix}m_1+m_2\\-m_2d_1\\-m_2a_2\end{bmatrix}-\mathcal A(\hat{\boldsymbol x}_k)\boldsymbol C\Big\rVert^2,
\tag{C19}
\]

其中 \(f_{y1}\) 由加速度计经 (B11) 校正得到。推导：有横坡时，(S3) 的右边按 (B15) 多出 \(g_{\rm b}M_e\boldsymbol e_1\)，移到左边得
\(M_e(\dot{\boldsymbol\eta}-g_{\rm b}\boldsymbol e_1)+Ur_1[\cdots]=\mathcal A\boldsymbol C\)；\(\dot{\boldsymbol\eta}-g_{\rm b}\boldsymbol e_1\) 的第一个分量
\(\dot v_{y1}-g_{\rm b}\) 由 (B11) 的 \(f_{y1}=a_{y1}-g_{\rm b}=\dot v_{y1}+Ur_1-g_{\rm b}\) 得 \(f_{y1}-Ur_1\)，即横坡项恰好抵消，不需要知道 \(g_{\rm b}\)。
\(\dot r_1,\dot r_2\)（平滑状态的中心差分）与 \(\mathcal A\) 中的 \(v_{y1},r_2,\phi\) 取平滑状态，\(\mathcal A\) 含轴组项；第 \(j\) 行按 \(1/(M_e)_{jj}^2\) 加权（三行都化为加速度量级），
只用 \(U\ge8\) m/s 的样本。
**问题**：回归量 \(\mathcal A(\hat{\boldsymbol x})\) 由已按当前 \(\boldsymbol k\) 平滑过的状态构成，与方程误差相关，
\(\mathrm E[\mathcal A^T\boldsymbol\varepsilon]\ne0\)（\(\boldsymbol\varepsilon\) 为 (C19) 的方程误差），交替的不动点不是最大似然点，也没有似然单调上升的保证（\(\boldsymbol k\) 以非线性
方式进入 \(\Phi_{\rm a}\)，(C19) 不是精确的 M 步）。**结果**：线性真值 6.27%，完整真值 4 组中 3 组发散。

### C.13 P15：贝叶斯 MCMC

在 (B33) 的后验上做自适应 Metropolis（Haario 等，参考文献 [31]）。由 (B33) 的说明，后验密度 \(\propto\exp(-V/2)\)；从当前点 \(\boldsymbol\vartheta\) 提议
\(\boldsymbol\vartheta'=\boldsymbol\vartheta+\boldsymbol\epsilon\)（对称提议），以概率 \(p_{\rm acc}\) 接受（否则留在原处），后验密度之比即：

\[
p_{\rm acc}=\min\Big(1,\exp\big(-\tfrac12[V(\boldsymbol\vartheta')-V(\boldsymbol\vartheta)]\big)\Big),\qquad \boldsymbol\vartheta'=\boldsymbol\vartheta+\boldsymbol\epsilon,
\tag{C20}
\]
\[
\boldsymbol\epsilon\sim\mathcal N\big(\boldsymbol 0,\ (2.38^2/4)\,\hat\Sigma_{\rm chain}\big)\quad(\text{每 200 步用链的经验协方差更新}).
\tag{C21}
\]

\(\hat\Sigma_{\rm chain}\) 为已生成链的经验协方差；\(2.38^2/d\)（\(d=4\) 为维数）是高斯目标下随机游走 Metropolis 的最优尺度。

**结果**：后验均值与 P8 的最大后验点几乎相同（RMS 5.46% 对 5.48%），1500 步（约 1500 次评估）平均 84.5 s。后验极其集中，均值与众数
几乎重合；MCMC 只在需要完整后验形状时才有价值，对点估计没有帮助。

### C.14 P16–P20：未实现方案的分析

- **P16 ARX / 子空间两步法**：先辨识 \(\delta\to(r_1,a_{y1})\) 的传递函数，再映射到刚度。ARX 模型写成
  \(y_k=\boldsymbol\psi_k^T\boldsymbol p+e_k\)（\(\boldsymbol\psi_k\) 为由过去的输出与输入组成的回归向量，\(\boldsymbol p\) 为多项式系数，\(e_k\) 为方程误差）。
  输出带白噪声时，\(e_k\) 是该噪声经 \(A(q)\) 多项式滤波后的有色序列，与 \(\boldsymbol\psi_k\) 中带噪的过去输出相关，最小二乘有偏：
  \[
  \mathrm E[\boldsymbol\psi_ke_k]\ne\boldsymbol 0\quad(\boldsymbol\psi_k\ \text{含带噪的过去输出}),
  \tag{C22}
  \]
  并且牵引车通道对 \(C_{2r}\) 不敏感，系数到刚度的映射病态。它是 P6/P8 的粗糙版本，被它们支配。
- **P17 模态参数匹配**：由阶跃响应辨识模态频率和阻尼，再反解
  \[
  \det\big(sI-A_p(\boldsymbol k)\big)=s^4+\varsigma_3s^3+\varsigma_2s^2+\varsigma_1s+\varsigma_0
  \tag{C23}
  \]
  的系数 \(\varsigma_3,\dots,\varsigma_0\)（\(s\) 为 Laplace 变量；四个特征值由辨识出的模态频率和阻尼给出，\(\varsigma_{4-k}\) 等于
  它们的第 \(k\) 个初等对称函数乘 \((-1)^k\)，\(k=1,\dots,4\)，例如 \(\varsigma_3\) 为特征值之和的相反数、\(\varsigma_0\) 为特征值之积）。
  只用到少数几个特征量，对噪声敏感，需要干净的阶跃试验；信息量少于 P4，被支配。
- **P18 GNSS/INS 侧偏直测**（GNSS/INS 侧偏测量见参考文献 [17]，铰接重型车的质心侧偏估计见 [24]）：增加质心横向速度量测 \(y_v=v_{y1}+n_v\)（\(n_v\) 为其噪声）后，由第 3.6 节的 \(v_{y1}=b_1r-U\ell a\)（稳态）解出
  \[
  \ell=\frac{b_1r-v_{y1}}{Ua}\quad(\text{稳态}),
  \tag{C24}
  \]
  不可辨识方向 (S16) 直接被消除。量产车没有此传感器；试验场若能租用 RT 级组合导航，可作为验证手段。
- **P19 学习类（PINN、ANN 辅助滤波）**：需要覆盖各载荷的大量数据，外推能力差，不输出物理参数；只有 3 个参数时得不偿失。
- **P20 UKF / CKF**：P12 的 sigma 点版本。\(\boldsymbol k\) 以双线性方式进入，非线性很弱，预期精度与 P12 相同而计算量约 25 倍。

### C.15 数值结果

**表 C-1 完整真值**（4 组平均；预测误差为独立验证工况，真值刚度为 0.025 m、0.046°）

| 编号 | 方案 | 平均 \(\lvert e\rvert\) \(C_{1f}/C_{1r}/C_{2r}\) [%] | RMS [%] | 最差 [%] | 横向 2 s [m] | \(\phi\) 2 s [°] | 耗时 [s] |
|---|---|---|---|---|---|---|---|
| P1 | 物理先验 | 15.11 / 8.05 / 10.08 | 11.59 | 15.11 | 0.098 | 0.087 | 0.0 |
| P2 | 稳态回归 + 先验水平 | 8.39 / 8.05 / 9.91 | 8.88 | 17.67 | 0.047 | 0.049 | 0.0 |
| P3 | 逆动力学回归（2 组无效） | 1.02 / 1.37 / 26.38 | 15.27 | 31.69 | 0.026 | 0.136 | 0.6 |
| P4 | 频域 ≤1.5 Hz | 3.14 / 10.36 / 46.20 | 27.40 | 52.38 | 0.029 | 0.366 | 0.1 |
| P5 | 频域 ≤0.8 Hz | 1.63 / 4.24 / 7.19 | 5.43 | 16.21 | 0.045 | 0.081 | 0.0 |
| P6 | 输出误差 + PSO | 1.33 / 3.05 / 11.25 | 6.78 | 15.41 | 0.024 | 0.057 | 51.5 |
| P7 | 输出误差 + PSO + 精修 | 1.13 / 2.50 / 7.60 | 4.67 | 8.81 | 0.024 | 0.045 | 53.6 |
| P8 | 预测误差法 | 2.05 / 3.71 / 8.49 | 5.48 | 8.86 | 0.024 | 0.044 | 16.9 |
| P9 | 稳态约束预测误差 | 2.05 / 3.70 / 8.23 | 5.35 | 8.61 | 0.024 | 0.044 | 17.3 |
| P10 | 多步预测误差（单独） | 0.99 / 2.25 / 5.82 | 3.66 | 6.24 | 0.024 | 0.044 | 2.5 |
| **P11** | **预测误差 + 多步精修（附录 B，精度最高）** | **0.99 / 2.25 / 5.82** | **3.66** | **6.24** | **0.024** | **0.044** | **19.1** |
| P12 | 增广 EKF | 1.67 / 3.17 / 5.47 | 3.78 | 6.71 | 0.024 | 0.045 | 0.3 |
| P13 | 参数粒子滤波 | 1.60 / 3.39 / 9.82 | 6.12 | 11.06 | 0.025 | 0.060 | 7.1 |
| P14 | 平滑—回归交替 | 发散（3/4 组） | 254.9 | 735.8 | 0.180 | 0.318 | 1.1 |
| P15 | MCMC | 2.05 / 3.72 / 8.45 | 5.46 | 8.81 | 0.024 | 0.044 | 84.5 |
| **P21** | **直接 PSO（第 6 章，推荐）** | **1.14 / 2.38 / 7.17** | **4.42** | **7.78** | **0.024** | **0.045** | **17.6** |

P10 的耗时不含为它提供时延的 P8。

**表 C-2 线性真值**（同样 4 组，与 docs/1 §6 (K27) 模型结构一致）

| 编号 | 方案 | 平均 \(\lvert e\rvert\) \(C_{1f}/C_{1r}/C_{2r}\) [%] | RMS [%] | 最差 [%] |
|---|---|---|---|---|
| P1 | 物理先验 | 15.11 / 8.05 / 23.85 | 17.52 | 52.13 |
| P2 | 稳态回归 + 先验水平 | 6.76 / 8.05 / 6.32 | 7.13 | 12.75 |
| P3 | 逆动力学回归 | 2.11 / 4.01 / 35.58 | 20.75 | 45.48 |
| P4 | 频域 ≤1.5 Hz | 0.30 / 0.60 / 2.86 | 1.71 | 5.92 |
| P5 | 频域 ≤0.8 Hz | 0.39 / 0.59 / 2.82 | 1.69 | 4.67 |
| P6 | 输出误差 + PSO | 0.13 / 0.08 / 0.82 | 0.48 | 1.36 |
| P7 | 输出误差 + PSO + 精修 | 0.05 / 0.10 / 0.22 | 0.15 | 0.40 |
| P8 | 预测误差法 | 0.05 / 0.13 / 0.20 | 0.15 | 0.36 |
| P9 | 稳态约束预测误差 | 0.05 / 0.13 / 0.38 | 0.24 | 0.84 |
| P10/P11 | 多步预测误差 | 0.04 / 0.14 / 0.16 | 0.13 | 0.32 |
| P12 | 增广 EKF | 0.06 / 0.12 / 0.16 | 0.14 | 0.44 |
| P13 | 参数粒子滤波 | 1.08 / 1.74 / 5.94 | 3.75 | 6.71 |
| P14 | 平滑—回归交替 | 1.26 / 2.03 / 10.56 | 6.27 | 12.36 |
| P15 | MCMC | 0.05 / 0.13 / 0.16 | 0.13 | 0.35 |
| P21 | 直接 PSO（推荐） | 0.03 / 0.14 / 0.23 | 0.17 | 0.50 |

![各方案的三轴刚度误差（完整真值，4 组平均）](images/stiffness_schemes_error.svg)

![各方案的 2 s 开环预测误差（完整真值，4 组平均）](images/stiffness_schemes_prediction.svg)

**表 C-3 领先方案的敏感性**（名义 18 t 第 1 组，完整真值）

| 情形 | 方案 | \(C_{1f}/C_{1r}/C_{2r}\) 误差 [%] | RMS [%] |
|---|---|---|---|
| 雷达 0.5° | P8 预测误差法 | −2.32 / −3.89 / −8.70 | 5.66 |
| 视界 0.5 s | 多步法 | −1.49 / −2.69 / −6.05 | 3.92 |
| 视界 1.0 s | 多步法 | −1.35 / −2.52 / −5.94 | 3.81 |
| 视界 2.0 s | 多步法 | −1.26 / −2.40 / −5.93 | 3.76 |
| 视界 3.0 s | 多步法 | −1.27 / −2.41 / −6.12 | 3.87 |
| 视界 4.0 s | 多步法 | −1.28 / −2.41 / −6.17 | 3.89 |
| 时延 −50 ms | 多步法 / 增广 EKF | −1.33 / −2.41 / −4.46；−1.96 / −3.37 / −6.00 | 3.03；4.13 |
| 时延 +50 ms | 多步法 / 增广 EKF | −1.19 / −2.39 / −7.42；−1.93 / −3.41 / −7.47 | 4.55；4.87 |
| 雷达 0.5° | 增广 EKF | −1.95 / −3.39 / −6.71 | 4.49 |
| 雷达 3.5° | P8 / 多步法 / 增广 EKF | −2.32 / −3.92 / −9.66；−1.26 / −2.41 / −6.42；−2.02 / −3.68 / −9.72 | 6.17；4.02；6.11 |
| 雷达 0.5° / 3.5° | P21 直接 PSO | −1.46 / −2.57 / −7.36；−1.46 / −2.58 / −7.98 | 4.58；4.92 |

P8、多步法与增广 EKF 的各行来自 `--sensitivity` 运行；P21 两行来自 `--direct --sensitivity` 运行，与第 8.5 节是同一次运行（该运行中 P11 为 3.76%、4.02%）。

### C.16 综合比选与结论

**观察。**

1. **两类误差要分开看。** 线性真值上，P7、P8、P10/P11、P12、P15、P21 都在 0.13–0.17%，统计效率相同；P4/P5、P6、
   P13 受方法本身的效率或收敛限制，在 0.5–4% 之间；P3、P14 即使在模型完全正确时也有系统偏差，方法上不成立。
2. **完整真值上的差别全部来自模型结构误差的处理方式。** 一步预测（P8）把高频失配当作信息拟合；频域按信噪比
   逐频加权（P4）更甚；多步预测（P10/P11）比较 2 s 的累积误差，主要由稳态增益和慢动态决定，偏差最小；
   \(Q=0\) 的输出误差（P7）介于两者之间；P21 同为 \(Q=0\)，但整段开环、不分窗，偏差比 P7 小（4.42% 对 4.67%）。
3. **多步法对视界不敏感**（0.5–4 s 的 RMS 都在 3.8–3.9%），对雷达噪声稳健（3.5° 时 4.02%，P8 为 6.17%），
   对时延误差的敏感度约为每 50 ms 改变 \(C_{2r}\) 1.5%；而 P8 估出的时延精度为 ±4 ms。P21 取已知时延，设错时每 50 ms 改变 \(C_{2r}\)
   约 0.4 个百分点（线性真值上约 0.9 个百分点，第 8.5 节）；规格不明时先把时延作第 4 维搜索一次再固定。
4. **2 s 预测误差上，收敛充分的一致时域方法（P7、P8、P10/P11、P12、P15、P21）都与真值刚度相当**（0.024 m、0.044–0.045°；P6、P13 受收敛限制，为 0.057°、0.060°）：对 MPC 的预测精度
   而言，它们之间没有实质差别；刚度本身的精度和稳健性才是区分点。
5. **工程实现量差别很大。** P11 由五级串联（先验、稳态回归、PSO、9 维增广滤波器上的预测误差法、多步精修），
   涉及加速度计标定、横坡、过程噪声整定等环节；P21 只有"引导段零偏、PSO 搜三个刚度"两步（时延取已知值），没有滤波器和
   过程噪声，配置项都是有物理意义的量（噪声标准差、引导段时长、搜索范围）。

**多准则比选**（★ 越多越好）

| 准则 | P21 直接 PSO | P8 预测误差 | P11 预测误差 + 多步 | P12 增广 EKF | P7 输出误差 + PSO + 精修 | P2 稳态回归 |
|---|---|---|---|---|---|---|
| 完整真值精度 | ★★★★ | ★★★ | ★★★★★ | ★★★★ | ★★★★ | ★★ |
| 统计效率（线性真值） | ★★★★★ | ★★★★★ | ★★★★★ | ★★★★★ | ★★★★★ | ★★ |
| 稳健性（雷达噪声、视界、种子） | ★★★★ | ★★★ | ★★★★★ | ★★★ | ★★★★ | ★★★★ |
| 估计时延与偏置 | ★★★（时延取已知值，可选搜索） | ★★★★★ | ★★★★★（由 D 级提供） | ★★ | ★★★★ | ★★★ |
| 不确定度 | ★★★ | ★★★★★ | ★★★★（含准则差异项） | ★★ | ★★★ | ★★★ |
| 计算量 | ★★★★ | ★★★★ | ★★★★ | ★★★★★ | ★★ | ★★★★★ |
| 在线能力 | ★★（周期批处理，带结果门限，与在线辨识器组合，第 9.10、9.11 节） | ★★★（窗口） | ★★★（窗口） | ★★★★★ | ★ | ★★★★★ |
| 实现与复现 | ★★★★★ | ★★★★ | ★★★★ | ★★★ | ★★★ | ★★★★★ |

**结论：数值上最优为 P11（A+B+C+D+E），工程上推荐 P21（正文第 6 章）。** P11 中 D 级（预测误差法）负责统计一致地估计时延、四个偏置和起点，并给出
有依据的协方差；E 级（多步预测误差）在 D 级的时延下把刚度精修到最符合 2 s 预测的值，完整真值上三轴误差
RMS 从 5.48% 降到 3.66%，最差误差从 8.86% 降到 6.24%，雷达 3.5° 时从 6.17% 降到 4.02%，代价只是多约 2.2 s 计算。
P21 的刚度精度略逊（RMS 4.42% 对 3.66%，最差 7.78% 对 6.24%），但 2 s 预测误差与 P11 相当（0.024 m、0.045° 对 0.044°），
链路只有两步、没有滤波器、不需要整定过程噪声，耗时相近（17.6 s 对 19.1 s），所以作为库的默认标定接口；
P11 保留为高精度选项（附录 B）。在线辨识（第 9 章）优先用 P21 的周期批处理（结果通过门限才发布），在线辨识器兜底（第 9.11 节）；在线辨识器继续用稳态回归（P2）
跟踪梯度，窗口求解保留预测误差法（其接受准则需要有依据的协方差），两种离线标定都可作为它的起点。P12 是在线引擎的备选，留作后续工作。

---

## 附录 D 独立实现：单文件 C++ 类

本附录给出推荐方案（第 6 章）及其不带挂两参数版本（第 9.10.1 节）的完整独立实现：头文件 `standalone/cornering_stiffness_identifier.hpp`（命名空间 `csi`，类 `CorneringStiffnessIdentifier`）
与自测程序 `standalone/cornering_stiffness_identifier_test.cpp`。头文件同时提供在线辨识（第 9 章，独立实现见附录 E、F）所依赖的公共基础：
不带挂轴荷与模型、轮胎数据先验、刚度坐标与等效轴距，以及 `csi::detail` 中的通用数值工具。两者只用 C++17 标准库，不依赖本仓库的任何其他代码，
可以原样拷到另一个工程或另一台机器上编译、自测、使用。

### D.1 范围与约定

- **包含（带挂离线标定）**：引导段零偏 (S22)；docs/1 §6 (K27) 与轴组项 (S13b) 的模型矩阵；零阶保持离散化 (S25)(S26)，0.01 m/s 车速档，每档检查
  \(\det A_p>0\)（第 6.3 节）；误差与加速度计比例、零偏的闭式解 (S27)–(S30)；准则 (S31)；搜索盒 (S32)；PSO (S33)（环形拓扑、绝对停滞判据）；
  Levenberg–Marquardt 精修 (S33a)；Gauss–Newton 不确定度 (S34)、刚度坐标 (S12) 及其协方差 (S35)；归一化残差与分段诊断 (S36)。可选项：时延在
  \([0,\tau_{\max}]\) 内作第 4 维搜索（`estimateLidarDelay`，结果另给 `lidarDelayStd`；不搜时为 0）；用已知的静止陀螺零偏代替引导段均值（`estimateYawRateBias` 为 false 时取 `yawRateBias`）。
  默认配置与第 7.4 节相同。
- **包含（不带挂离线标定）**：第 9.10.1 节的两参数方案，构造时传 `VehicleConfiguration::tractorOnly`：\(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r}]\)，搜索盒按 (S37a) 的轴荷，
  模型 (S37b)（含轴组项，判稳用其 2×2 状态矩阵的行列式），只比较横摆角速度与加速度计两个通道；零偏只有 \(\hat\delta_0,\hat b_r\)，雷达帧不用也不校验，`estimateLidarDelay` 不起作用。
- **包含（公共基础）**：不带挂轴荷 (S37a) 与模型 (S37b)；轮胎数据先验 (B1)–(B5)（附录 B.1）及换载、构型切换迁移所用的先验 \(D_{i,\rm A}(W)\)（(S40)(S40a)）；
  刚度坐标 (S12) 的正反变换、可行性判断与雅可比 (S17)；等效轴距 (S14)（含 (S13c)）与 (S37c)；`csi::detail` 中的 xoshiro256\*\*、矩阵指数、4×4 行列式、Cholesky 分解与 PSO。
  附录 F 的在线辨识器用到这些类型与函数以及 `model`、`axleLoads`、`vehicleError`，不调用 `identify`；附录 E 的 PSO 周期批处理（`periodic_pso_identifier.hpp`）
  也建立在本头文件之上：构造时用 `vehicleError`、`axleLoads` 与两种先验检查车辆，`runJob` 中以任务的车辆、构型与配置构造本类并调用 `identify()`。
- **不包含**：第 7.4 节的三个实验性开关（库中默认关闭）、附录 B 的高精度流水线。第 9 章的在线辨识器在附录 F（`standalone/online_stiffness_identifier.hpp`），
  PSO 周期批处理与混合方案在附录 E（`standalone/periodic_pso_identifier.hpp`、`standalone/online_hybrid_identifier.hpp`），都建立在本头文件之上。
- **代码约定**：单个头文件；每个函数（包括 lambda）只在末尾返回一次；不抛异常：`identify` 的非法输入通过 `Result::ok` 与 `Result::message` 报告，
  车辆与配置的错误由 `validationError()`、`vehicleError()`、`StiffnessPriorConfig::validationError()` 以文字给出（空串表示可用），先验由 `StiffnessPrior` 的 `ok` 与 `message` 报告，
  坐标、轮胎刚度、先验 \(D_{i,\rm A}\) 与等效轴距函数在不可计算时返回 NaN，轴荷与模型函数不检查输入（D.2）；随机数用 xoshiro256\*\*（splitmix64 播种），同一工具链上结果逐位可复现。
- **与库一致**：每一步运算与库相同：带挂对应 `calibrateCorneringStiffnessDirect`，不带挂对应 `calibrateTractorStiffnessDirect`，基础函数对应库中的同名函数
  （`axleLoads`、`tractorModel`、`model` 分别对应 `staticAxleLoads`、`buildTractorModel`、`buildDynamicModel`；参数 `configuration` 是独立实现新增的）。核对见 D.3。

### D.2 接口

| 类型或函数 | 内容 | 对应 |
|---|---|---|
| `Mat2`、`Vec2`、`Mat3`、`Vec3`、`Mat4`、`Vec4` | `std::array` 构成的 2–4 维方阵（`a[行][列]`）与向量 | — |
| `kStiffnessGravity` | \(g=9.81\) m/s²：轴荷 (S6)(S37a) 与 \(D=W/(gC)\) 所用；交换 \(D_i\) 的各处必须相同（类内 `kGravity` 同值） | (S8) |
| `Vehicle` | \(m_1\) [kg]、\(I_1\) [kg·m²]、\(a_1,b_1,d_1\) [m]、\(m_2\) [kg]、\(I_2\) [kg·m²]、\(a_2,b_2\) [m]；轴组回转半径 \(\lambda_{1r},\lambda_{2r}\) [m]（单轴为 0） | docs/1 §1.2；(S13a) |
| `VehicleConfiguration` | `tractorOnly`（不带挂：(S37a)(S37b)，不用 \(d_1\) 与半挂车字段）、`semitrailer`（带挂） | 第 9.1、9.2 节 |
| `Sample` | `time` [s]、`steering`（按转角传感器折算的车轮转角）[rad]、`yawRate`（牵引车）[rad/s]、`lateralAcceleration`（加速度计沿 \(y_1\) 的读数）[m/s²]、`speed` [m/s]（> 0）；时刻严格递增 | 第 1.2 节、(S21) |
| `LidarPacket` | `arrivalTime`（到达时刻，与采样同一时钟）[s]、`articulation`（\(\phi=\theta_1-\theta_2\)）[rad] | (S21) |
| `Segment` | 一段连续记录的 `samples` 与 `lidar`，开头至少 `leadIn` 秒直行 | 第 7.1 节 |
| `Stiffness` | `tractorFront`、`tractorRear`、`semitrailer`：\(C_{1f},C_{1r},C_{2r}\) [N/rad] | — |
| `Config` | 第 7.4 节的配置项，PSO 参数展开为字段（`particles`、`swarmIterations`、`stallIterations`、`stallTolerance`、`inertia`、`cognitive`、`social`、`velocityLimit`、`seed`）；`validationError()` 为空串时可用，雷达字段在两种构型下都检查 | 第 7.4 节 |
| `Result` | `ok`、`message`；`stiffness`；`relativeStd`（\(\ln C_i\) 的统计标准差，即相对误差）；`lidarDelay`、`lidarDelayStd` [s]；`steeringOffset` [rad]、`yawRateBias` [rad/s]、`lidarOffset` [rad]；`accelerometerScale`、`accelerometerBias` [m/s²]；`normalizedResidual`（(S36)：横摆角速度、雷达、加速度计）；`coordinates`（\(K_{\rm us},K_{\rm ar},\ell\) [rad·s²/m]）与 `coordinateCovariance`；`segments`；`cost`、`swarmCost`；`evaluations`、`iterations`（PSO 代数）、`refinementSteps`、`swarmHistory`。不带挂时 \(C_{2r}\)、时延、雷达零偏与雷达残差为 0，坐标为 \((K_{\rm us},0,\ell)\)，`relativeStd[2]` 与协方差中 \(K_{\rm ar}\) 的行、列为 NaN | 第 6 章、第 9.10.1 节 |
| `SegmentDiagnostics` | 每段的 `normalizedResidual`（(S36)）与 `leadInSteering` [rad]、`leadInYawRate` [rad/s]（该段引导段均值减共同零偏） | (S36)、第 7.5 节 |
| `LinearModel` | `a`、`b`：(K27) 的 \(A_p,\boldsymbol B_p\)，\(\boldsymbol x=[v_{y1},r_1,r_2,\phi]^T\) | docs/1 §6 (K27) |
| `TractorLinearModel` | `a`、`b`：(S37b) 的 2×2 状态矩阵与输入列，\(\boldsymbol z=[v_{y1},r_1]^T\) | (S37b) |
| `TyreAxleSpec` | 一根轴或轴组的轮胎：`tyres`（胎数）、`nominalTyreLoad`（名义单胎载荷）[N]、`corneringCoefficient` [1/rad]、`loadSensitivity` [—] | (B1)(B2) |
| `SteeringComplianceSpec` | `totalTrail`（\(n_{\rm t}\)）[m]、`steeringStiffness`（\(K_{\rm st}\)；≤ 0 时不计转向柔度）[N·m/rad] | (B3) |
| `StiffnessPriorConfig` | `tractorFront`、`tractorRear`、`semitrailer`（默认见附录 B.1.4）、`steering`、`relativeStd`（\(\sigma_{\ln C}\)，默认 0.25）；`validationError()` | 附录 B.1、B.6 |
| `StiffnessPrior` | `ok`、`message`；`loads` [N]、`stiffness` [N/rad]、`coordinates` [rad·s²/m]、`coordinateCovariance`（(B5)）[(rad·s²/m)²]；`ok` 为 false 时数值为 0 | (B1)–(B5) |
| `EquivalentWheelbases` | `tractor`（\(L_{1,\rm eq}\)）、`articulation`（\(L_{\rm ar,eq}\)）[m] | (S14) |
| `CorneringStiffnessIdentifier(vehicle, config)` | 带挂，三参数；`config` 缺省为 `Config{}` | 第 6 章 |
| `CorneringStiffnessIdentifier(vehicle, configuration, config)` | 按构型构造；`tractorOnly` 为两参数方案，\(d_1\)、半挂车字段与雷达帧不用、不必有效；`configuration()` 返回构型 | 第 9.10.1 节 |
| `validationError()` | 车辆（`vehicleError`）、配置（`Config::validationError`）与该构型的静轴荷（(S6) 或 (S37a) 为正）的错误；空串表示可用 | — |
| `identify(segments)` | 标定，返回 `Result` | 第 6 章、第 9.10.1 节 |
| `criterion(segments, stiffness, lidarDelay)` | 给定刚度与时延 [s] 时的 \(\mathcal J\)：(S31) 加上与刚度无关的常数 \(N_r\ln\sigma_r^2+N_a\ln\sigma_a^2\)（同库，第 6.5 节），通常为负；零偏由传入的段重新计算；数据不可用或候选不可行（刚度非正、时延非有限、某个车速档 \(\det A_p\le0\) 或响应发散）时为 \(+\infty\)；不带挂时不用 \(C_{2r}\) 与时延，判稳用 (S37b) 的行列式 | (S31) |
| `model(vehicle, stiffness, speed)`（静态） | (K27) 的 \(A_p,\boldsymbol B_p\)，含 (S13b)；`speed` [m/s] | docs/1 §6 (K27) |
| `tractorModel(vehicle, stiffness, speed)`（静态） | (S37b)，含轴组项；不用 \(C_{2r}\) 与半挂车字段 | (S37b) |
| `axleLoads(vehicle)`、`tractorOnlyAxleLoads(vehicle)`、`axleLoads(vehicle, configuration)`（静态） | 静轴荷 \(W_{1f},W_{1r},W_{2r}\) [N]：(S6)；(S37a)（\(W_{2r}=0\)）；按构型取其一 | (S6)、(S37a) |
| `vehicleError(vehicle, configuration)`（静态） | 该构型用到的车辆字段有限且合理（质量、惯量、\(a_i,b_i\) 为正，\(d_1\) 与回转半径非负）时为空串；不检查轴荷 | — |
| `tyreCorneringStiffness(spec, tyreLoad)` | (B1) 的单胎 \(c_\alpha(F_z)F_z\) [N/rad]；\(c_\alpha\le0\) 时为 NaN | (B1) |
| `axleCorneringStiffness(spec, axleLoad)` | (B2)：轴荷 [N] 均分到各胎 [N/rad]；轴荷不是有限正数或 \(c_\alpha\le0\) 时为 NaN | (B2) |
| `compliantFrontStiffness(tyreStiffness, steering)` | (B3)：相对转角传感器的前轴刚度 [N/rad] | (B3) |
| `buildStiffnessPrior(vehicle, config)` | (S6) 轴荷下的先验 (B1)–(B5) | 附录 B.1 |
| `buildTractorOnlyPrior(vehicle, config)` | (S37a) 轴荷下的同一先验：\(C_{2r}\)、\(K_{\rm ar}\) 及协方差中 \(K_{\rm ar}\) 的行、列为 0 | 第 9.2 节 |
| `priorSlipPerLateralAcceleration(loads, config)` | 先验轮胎模型在轴荷 \(W\) [N] 下的 \(D_{i,\rm A}(W)\) [rad·s²/m]（\(W_{2r}\) 不为正（含 NaN）时 \(D_{2r}=0\)）；不可算时为 NaN | (S40)、(S40a) |
| `slipPerLateralAcceleration(loads, stiffness)` | \(D_i=W_i/(gC_i)\) [rad·s²/m]；\(C_i\) 不是有限正数时为 NaN | (S8) |
| `coordinatesFromStiffness(loads, stiffness, configuration)` | (S12) 的 \((K_{\rm us},K_{\rm ar},\ell)\) [rad·s²/m]；不带挂为 \((D_{1f}-D_{1r},0,D_{1r})\)；`configuration` 缺省为带挂 | (S12) |
| `coordinatesAdmissible(coordinates, configuration)` | 坐标对应的 \(D_i\) 有限且为正（不带挂只看 \(D_{1f},D_{1r}\)） | (S12) |
| `stiffnessFromCoordinates(loads, coordinates, configuration)` | (S12) 的逆 [N/rad]（不带挂 \(C_{2r}=0\)）；坐标不可行时为 NaN | (S12) |
| `stiffnessJacobian(loads, coordinates)` | 带挂的 \(\partial\boldsymbol C/\partial(K_{\rm us},K_{\rm ar},\ell)\)，行依次为 \(C_{1f},C_{1r},C_{2r}\) [(N/rad)/(rad·s²/m)]；坐标不可行时为 NaN | (S17) |
| `equivalentWheelbases(vehicle, stiffness)` | (S14)（含 (S13c) 轴组项）[m]；三个刚度不全是有限正数时为 NaN | (S14) |
| `tractorOnlyEquivalentWheelbase(vehicle, stiffness)` | (S37c) 的 \(L^{0}_{1,\rm eq}\) [m]；\(C_{1f},C_{1r}\) 不是有限正数时为 NaN | (S37c) |
| `detail::kSlipToCoordinates` | (S12) 的 \(\Pi\)：行 \(K_{\rm us},K_{\rm ar},\ell\)，列 \(D_{1f},D_{1r},D_{2r}\) | (S12) |
| `detail::Random` | xoshiro256\*\*，splitmix64 播种：`next()`（64 位整数）、`uniform()`（[0, 1) 上 53 位）、`uniform(lower, upper)` | 第 6.6 节 |
| `detail::matrixExponential<N>(value)` | \(N\times N\) 矩阵指数：缩放到行和范数 ≤ 0.5，Taylor 展开到新增项 < \(10^{-15}\)（至多 40 阶），再平方回去 | (S26)、第 11.3 节 |
| `detail::determinant(a)` | 4×4 行列式（部分选主元消元，奇异时为 0）；\(\det A_p\) 在临界车速处变号 | 第 6.3 节、(S15) |
| `detail::choleskyFactor(matrix, n, lower)`、`choleskySolve(lower, n, rhs)`、`choleskyInverse(lower, n)` | 行优先 \(n\times n\) 矩阵的下三角因子（主元不是有限正数时返回 false）；解 \(LL^T\boldsymbol x=\boldsymbol b\)；求 \((LL^T)^{-1}\) | (S33a)、(S34) |
| `detail::SwarmOptions`、`SwarmOutcome`、`particleSwarm(cost, lower, upper, options)` | PSO：收缩系数、环形拓扑、速度限幅（盒宽的比例）、越界镜像反射、绝对停滞判据；非有限代价按 \(+\infty\)；返回 `best`、`bestCost`、`iterations`、`history` | (S33)、第 6.6 节 |

所有量用 SI 单位，角度用弧度，左转为正。`csi::Sample` 的字段顺序（`time`、`steering`、`yawRate`、`lateralAcceleration`、`speed`）与库的 `LateralSample`
（`time`、`steering`、`tractorYawRate`、`speed`、`lateralAcceleration`）不同，互相转换时按字段名赋值；库的轴荷与坐标是结构体（`AxleLoads`、`StiffnessCoordinates`），
这里是 `Vec3`，分量依次为 \(W_{1f},W_{1r},W_{2r}\) 与 \(K_{\rm us},K_{\rm ar},\ell\)。库中的对应函数遇到不可用的输入时抛 `std::invalid_argument`（例如 `staticAxleLoads`、`stiffnessFromCoordinates`、`tyreCorneringStiffness`）；
这里的轴荷与模型函数不检查输入，其余函数返回 NaN 或由 `ok`、`message` 报告。
`model` 用约束投影形式构造 (K27)：先写出两车的冗余速度 \(\boldsymbol q=[v_{y1},r_1,v_{y2},r_2]^T\)
与铰接点约束 docs/1 §4 (K11)，再投影到 \(\boldsymbol x_p\)。它与 docs/1 §5–§6 (K17)–(K27) 的 \(M_e^{-1}K_e\) 形式代数等价，
自测在 4 个车速上逐元素比较两者，\(\lvert\Delta\rvert/\max(1,\lvert a_{\rm ref}\rvert)\)（\(a_{\rm ref}\) 为原式的元素）的最大值为 \(3.5\times10^{-15}\)（判据 \(10^{-10}\)）。
`tractorModel` 按 (S37b) 直接写出。

### D.3 验证

自测程序同样只用标准库，检验带挂模式，21 项检查分三组：

1. **模型**（2 项）：按 docs/1 (K17)–(K27) 与 (S13b) 独立构造 \(A_p,\boldsymbol B_p\)，在 5、12、20、27 m/s 下与 `model()` 逐元素比较（取 \(d_1\ne b_1\)、两车都有轴组），
   \(\lvert\Delta\rvert/\max(1,\lvert a_{\rm ref}\rvert)\) 的最大值为 \(3.5\times10^{-15}\)（判据 \(10^{-10}\)）；静轴荷之和等于总重（相对 \(10^{-6}\)）。
2. **辨识**（16 项）：用 RK4（步长 2 ms）积分 (K27)，按第 10.4 节的方式采样：50 Hz；转角、陀螺、雷达零偏 0.12°、0.15°/s、0.3°；
   加速度计比例 1.0589、零偏 0.04 m/s²；雷达 10 Hz，时延在 100–400 ms 均匀分布，只记到达时刻。10、15、20 m/s 各三段
   （准稳态台阶、正弦、伪随机，各以直行开始）。检查：`ok`；\(C_{1f},C_{1r},C_{2r}\) 误差 +0.14%、+0.24%、+1.07%（判据 1%、1%、2%）；
   所用时延为配置的已知值 0.25 s、`lidarDelayStd` 为 0；转角、陀螺、雷达零偏与真值之差在 0.01°、0.02°/s、0.15° 以内；加速度计比例相对误差 < 1%；
   三个通道的归一化残差在 (0.8, 1.25) 内；三个刚度的 Gauss–Newton 1σ（`relativeStd`）有限且在 (0, 2%) 内；分段诊断每段一项。
3. **非法输入**（3 项）：没有数据、质量为零、引导段内没有雷达帧，都返回 `ok == false` 与说明，不抛异常。

全部通过时输出 "All standalone identifier checks passed." 并返回 0，本机约 12 s。本仓库把它注册为 CTest 目标
`truck_standalone_identifier_tests`：只编译这两个文件，不链接其他任何库。

不带挂模式与公共基础由本仓库 `truck_stiffness_tests` 中与库的比较测试核对（需要库与第 10 章的真值车，不随本附录迁移；
目标工程中的替代检验见 D.4 第 7 步，以及用到这些基础函数的附录 F.3 在线自测）：

1. `testStandaloneIdentifierMatchesLibrary`（带挂，对 `calibrateCorneringStiffnessDirect`）：完整真值车（含三轴组）的数据上准则值相对差 ≤ \(10^{-12}\)，
   三刚度与加速度计比例相对差 ≤ \(10^{-9}\)，时延绝对差 ≤ \(10^{-9}\) s，\(C_{2r}\) 的 1σ（`relativeStd[2]`）相对差 ≤ \(10^{-6}\)，PSO 的代数与评估次数相同，即两者走的是同一条搜索路径。
2. `testStandaloneTractorModeMatchesLibrary`（不带挂，对 `calibrateTractorStiffnessDirect`）：第 10 章真值牵引车上 15 m/s 准稳态台阶、18 m/s 伪随机、12 m/s 正弦三段，
   辨识模型取 \(\lambda_{1r}=0.3\) m 以覆盖 (S37b) 的轴组项。库的估计处的准则值相对差 ≤ \(10^{-12}\)；\(C_{1f},C_{1r}\)、\(\mathcal J\)、加速度计比例与 \(K_{\rm us},\ell\) ≤ \(10^{-9}\)；
   陀螺零偏绝对差 ≤ \(10^{-15}\) rad/s；评估次数、PSO 代数与精修步数相同；`relativeStd` 与坐标协方差 ≤ \(10^{-6}\)，NaN 的位置相同；\(C_{2r}\)、时延与雷达残差为 0。
3. `testStandaloneFoundationMatchesLibrary`（公共基础）：在 \(d_1=2.1\) m（牵引销在驱动轴前方）、\(\lambda_{1r}=0.66\) m 的研究车上比较 (S6)(S37a) 的轴荷；
   默认的与一组改动过的 `StiffnessPriorConfig`（驱动轴载荷敏感性 −0.35、半挂车侧偏系数 6.1、不计转向柔度、`relativeStd` 0.3）下的 (B1)(B2)(B3)（各 3 个载荷）、
   两种先验的轴荷、刚度、坐标与协方差 (B5)、\(D_{i,\rm A}\)（(S40)）；(S12) 的正反变换、(S17)、4 组坐标的可行性判断、不带挂坐标的往返；(S14)(S37c)；
   5、12、20、27 m/s 下的 (S37b) 与 (K27)。相对差均 ≤ \(10^{-12}\)，先验默认值逐字段相同。另核对 `Config{}` 与库的 `DirectCalibrationConfig{}` 逐字段相同
   （库的三个实验性开关关闭）、`PeriodicPsoConfig{}` 的其余默认值与库的 `PeriodicDirectConfig{}` 相同；D.1 所说"默认配置与第 7.4 节相同"即由此核对（第 7.4 节列的是库的默认值）。

本机（GCC 13.2，`-O3`）上这三项比较的实测最大相对差都是 0。

### D.4 迁移到其他工程

1. 拷贝两个文件，以 C++17 编译并运行自测程序（例如 `g++ -std=c++17 -O2 cornering_stiffness_identifier_test.cpp`；MSVC 的命令行为
   cl /std:c++17 /O2 /EHsc cornering_stiffness_identifier_test.cpp），确认全部通过。结果只在同一工具链内逐位可复现（第 6.6 节）。
2. 把工程参数填入 `Vehicle`。目标工程已有自己的 docs/1 (K27) 实现时，在几个车速下比较其 \(A_p,\boldsymbol B_p\) 与 `model()`：
   应一致到 \(10^{-12}\) 量级。不一致时先把两个回转半径都设为 0 再比较：此时一致，说明差别只来自 (S13b)。(S13b) 加在 \(K_e\) 的 \((2,2)\)、\((3,3)\) 元上，
   再按 (K24) 左乘 \(M_e^{-1}\)，所以对方缺这一项时，对方减 `model()` 等于 \(M_e^{-1}\operatorname{diag}(0,C_{1r}\lambda_{1r}^2/U,C_{2r}\lambda_{2r}^2/U)\)，
   出现在 \(A_p\) 前三行的 \(r_1\)、\(r_2\) 两列（\(\lambda_{1r}=0\) 时只有 \(r_2\) 列），并不集中在对角元。对方有不带挂模型时，同样比较其 (S37b) 与 `tractorModel()`。
3. 按第 1.2 节把日志转成 `Segment`：SI 单位，左为正，\(\phi=\theta_1-\theta_2\)，转角为按传感器折算的车轮转角，
   雷达用接收时刻（与采样同一时钟），工况按第 7.1 节。一次 `identify()` 的所有段共用同一组 \(\hat\delta_0,\hat b_r,\hat\phi_0\)（全部引导段的均值），
   所以一次标定的数据应来自同一次安装、同一次上电。至少一段，每段至少 2 个采样；采样各字段有限、时刻严格递增、车速 > 0（停车须切掉），带挂时雷达帧也须有限，
   否则 `identify()` 返回 `ok == false`；\(0<U<\) `minimumSpeed`（3 m/s）的车速在模型中按 3 m/s 计算。每段以至少 `leadIn`（2 s）直行开始，
   引导段窗口 \([t_{0,s}+\tau_{\max},t_{0,s}+T_L]\) 内的雷达帧全部段合计至少一帧（建议每段都有），否则 `ok` 也为 false。
4. 按传感器规格设置 `Config` 的噪声标准差、IMU 杆臂与雷达时序：`lidarDelay` 取规格的平均时延，`lidarDelayJitterStd` 取 \((\tau_{\rm hi}-\tau_{\rm lo})/\sqrt{12}\)；
   数据包带扫描时刻时把扫描时刻填入 `arrivalTime`、`lidarDelay` 取 0、`lidarDelayJitterStd` 取约 0。`maximumLidarDelay` 不小于真实时延的最大值，
   且总须 `maximumLidarDelay` < `leadIn`；不搜时延时还须 0 ≤ `lidarDelay` ≤ `maximumLidarDelay`；否则 `validationError()` 非空、`ok` 为 false。每段开头 \(\tau_{\max}\) 内到达的帧不参与比较，
   到达时刻（相对段首）在 \([\tau_{\max},T_L]\) 内的帧给出 \(\hat\phi_0\)。时延规格不明时先以 `estimateLidarDelay = true` 标定一次，再把估出的值固定为 `lidarDelay`（第 8.5 节）。
5. 调用 `identify()`，先检查 `ok`；`relativeStd`、`coordinateCovariance`（搜索时延时还有 `lidarDelayStd`）在信息矩阵不正定时为 NaN，使用前用 `std::isfinite` 检查；
   `coordinates` 的单位是 rad·s²/m（乘 \(180/\pi\) 得 °/(m/s²)）。再按第 7.5 节第 1–8 条验收：离搜索盒边界、\(\rho_c\)、重复试验的一致性、留出数据上的 2 s 预测、
   陀螺零偏与时延、分段诊断、加速度计比例、NaN 协方差。实车上的 2 s 预测验收按第 4 条；独立类没有按通道的评估接口（`criterion()` 只返回总的 \(\mathcal J\)），
   这一步由集成方实现：以标定的刚度与时延，零偏取留出段自己的引导段均值，用 `model()` 与 `detail::matrixExponential` 按 (S24)–(S26) 从零状态开环仿真留出段
   （车速与输入取区间均值，0.01 m/s 车速档，第 6.3 节），雷达按 (S28) 插值，\(\hat c_a,\hat b_a\) 按 (S30) 重解，再按 (S36) 求横摆角速度与铰接角通道的 \(\rho_c\)，
   应不高于标定值的约 1.2 倍。
6. 交给在线层（第 9 章；独立实现见附录 F）：\(\hat c_a,\hat b_a\)（`accelerometerScale`、`accelerometerBias`）、所用的 `lidarDelay` 与标定时的轴荷（`axleLoads()`）；
   `coordinates` 与 `coordinateCovariance` 是库中在线适配器的输入；换算成在线辨识器（库或附录 F）带挂记忆条目的方法见第 12.2 节第 7 步：
   \(D_i=(K_{\rm us}+\ell,\ \ell,\ \ell-K_{\rm ar})\)，方差为 \(D_i^2\) 乘 `relativeStd` 对应分量的平方，轴荷为标定时的 `axleLoads(vehicle)`（附录 F.4 第 7 步）。
7. **不带挂的牵引车（两参数，第 9.10.1 节）。** 构造 `CorneringStiffnessIdentifier(vehicle, VehicleConfiguration::tractorOnly, config)`：`Vehicle` 只需 \(m_1,I_1,a_1,b_1,\lambda_{1r}\)；
   数据按第 3 步，每段同样以至少 `leadIn` 直行开始，不需要雷达帧（有也被忽略）；`Config` 的雷达字段不用，但仍须通过 `validationError()`（保持默认即可）。
   结果中 \(C_{2r}\)、时延与雷达零偏为 0，坐标为 \((K_{\rm us},0,\ell)\)（D.2 的 `Result`），验收用第 7.5 节中与雷达无关的各条。换算成不带挂记忆条目：
   `valid` 为 true，`loads` 为 `tractorOnlyAxleLoads(vehicle)`，`slip` 为 \((K_{\rm us}+\ell,\ \ell,\ 0)\)，`variance` 为 \(D_{1f}^2\)、\(D_{1r}^2\) 分别乘 `relativeStd[0]`、`relativeStd[1]` 的平方，
   第三项直接取 0：`relativeStd[2]` 为 NaN，按带挂的写法乘出的 \(0\cdot\mathrm{NaN}^2\) 仍是 NaN，附录 F 的在线辨识器会拒收该条目并计入 `rejectedMemoryEntries`。
   自测程序不检验这一模式：没有本库时，仿照 D.3 自测第 2 项，
   用 `tractorModel()` 积分生成带噪声的数据，确认恢复已知的 \(C_{1f},C_{1r}\)（库的同类测试 `testTractorDirectCalibrationRecoversExactModel` 在线性真值上要求 ≤ 2%）。
8. **只用公共基础。** 目标工程自己实现在线层时，可以单独调用 D.2 的轴荷、先验、坐标与等效轴距函数：除 `buildStiffnessPrior`、`buildTractorOnlyPrior`
   （检查车辆与配置，失败时 `ok` 为 false）外，它们不检查车辆：轴荷与模型函数照算，坐标、轮胎刚度、先验 \(D_{i,\rm A}\) 与等效轴距函数在不可计算时返回 NaN，
   所以调用前先用 `vehicleError()` 检查车辆。与对方交换 \(D_i\) 时，两边的 \(g\) 必须相同（`kStiffnessGravity`，9.81 m/s²）。

### D.5 头文件 `cornering_stiffness_identifier.hpp`

```cpp
// cornering_stiffness_identifier.hpp
//
// Self-contained identification of the axle cornering stiffnesses C1f, C1r,
// C2r of a tractor-semitrailer, or C1f, C1r of the tractor running alone
// (docs/5, chapter 6 and section 9.10; appendix D).
//
// Each test segment starts with straight running. The steering, gyro and
// lidar offsets are the means over those lead-ins (S22). A particle swarm
// then searches theta = [ln C1f, ln C1r, ln C2r] in a box of physical
// coefficients (S32) against the output error of the linear (K27) model of
// docs/1, simulated open loop from the zero state over every whole segment
// (S24)-(S31), the lidar compared at arrival minus the known mean delay;
// Levenberg-Marquardt finishes the descent (S33a) and Gauss-Newton gives the
// statistical uncertainty (S34)-(S36). The tractor alone searches
// theta = [ln C1f, ln C1r] against (S37b), yaw-rate and accelerometer only.
//
// The header also holds what the online layer of docs/5 chapter 9 builds on:
// the tractor-alone loads (S37a) and model (S37b), the tyre-data prior of
// appendix B.1, the stiffness coordinates (S12) and the equivalent wheelbases
// (S14), (S37c); and in csi::detail the generic numerics (xoshiro256**,
// matrix exponential, Cholesky, particle swarm).
//
// C++17 standard library only, header only. No function returns before its
// end and none throws: invalid input is reported in Result::ok / message, or
// as NaN where noted. The numerics follow the reference implementation step by
// step, so both give the same estimate on the same data.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

using Mat2 = std::array<std::array<double, 2>, 2>;
using Vec2 = std::array<double, 2>;
using Mat3 = std::array<std::array<double, 3>, 3>;
using Vec3 = std::array<double, 3>;
using Mat4 = std::array<std::array<double, 4>, 4>;
using Vec4 = std::array<double, 4>;

// Turns static axle loads into steady lateral forces. D = W / (g C) depends on
// it, so it must be the same wherever D is exchanged. [m/s^2]
inline constexpr double kStiffnessGravity = 9.81;

// ---- Input ----------------------------------------------------------------

// Parameters of docs/1 section 1.2, SI units. Tractor = body 1, semitrailer =
// body 2. A multi-axle group is described by its stiffness-weighted radius of
// gyration about its load centroid (docs/5 (S13a)), which stays at -b1 / -b2:
// 0 for a single axle, s/2 for a tandem, s*sqrt(2/3) for three axles at
// spacing s.
struct Vehicle {
    double m1{};  // tractor mass [kg]
    double i1{};  // tractor yaw inertia [kg m^2]
    double a1{};  // tractor CG to front axle [m]
    double b1{};  // tractor CG to rear axle (group centroid) [m]
    double d1{};  // tractor CG to the hitch, rearwards [m]
    double m2{};  // semitrailer mass [kg]
    double i2{};  // semitrailer yaw inertia [kg m^2]
    double a2{};  // semitrailer CG to the hitch [m]
    double b2{};  // semitrailer CG to its axle (group centroid) [m]
    double tractorRearGroupRadius{};  // lambda_1r [m]
    double semitrailerGroupRadius{};  // lambda_2r [m]
};

// Coupling state (docs/5 section 9.1). Alone the tractor follows (S37b) with
// the loads (S37a); d1 and the semitrailer fields of Vehicle are not used.
enum class VehicleConfiguration { tractorOnly, semitrailer };

// One logged sample (docs/5 section 1.2). Steering is the road-wheel angle as
// the steering sensor reports it (left positive); yaw rate is the tractor's;
// lateral acceleration is the accelerometer reading along y1. Sample times
// strictly increase; 50 Hz is recommended.
struct Sample {
    double time{};                 // [s]
    double steering{};             // [rad]
    double yawRate{};              // [rad/s]
    double lateralAcceleration{};  // [m/s^2]
    double speed{};                // [m/s], > 0
};

// One lidar articulation packet, stamped with its ARRIVAL time on the same
// clock as the samples.
struct LidarPacket {
    double arrivalTime{};   // [s]
    double articulation{};  // theta1 - theta2 [rad]
};

// A continuous record starting with at least Config::leadIn seconds of
// straight running (zero steering, steady speed).
struct Segment {
    std::vector<Sample> samples;
    std::vector<LidarPacket> lidar;
};

struct Stiffness {
    double tractorFront{};  // C1f [N/rad]
    double tractorRear{};   // C1r [N/rad]
    double semitrailer{};   // C2r [N/rad]
};

// Defaults of docs/5 section 7.4.
struct Config {
    double leadIn{2.0};                                  // straight start of each segment [s]
    double yawRateNoiseStd{0.1 * 0.017453292519943295};  // [rad/s]
    double accelerationNoiseStd{0.05};                   // [m/s^2]
    double lidarNoiseStd{0.5 * 0.017453292519943295};    // [rad]
    double lidarDelayJitterStd{0.0866};  // (tau_hi - tau_lo) / sqrt(12) [s]
    bool useAccelerometer{true};
    double imuLeverArm{0.0};             // IMU ahead of the tractor CG [m]
    double lidarDelay{0.25};             // known mean delay; 0 if packets carry the scan time [s]
    double maximumLidarDelay{0.6};       // upper bound of the true delay [s]
    bool estimateLidarDelay{false};      // optional: search the delay as a 4th element
    bool estimateYawRateBias{true};      // false: yawRateBias below is used
    double yawRateBias{};                // e.g. a standstill calibration [rad/s]
    double minimumCoefficient{2.0};      // search box of C / W [1/rad]
    double maximumCoefficient{12.0};
    double minimumSpeed{3.0};            // (K27) scheduling floor [m/s]
    // Particle swarm (S33): constriction form, ring topology.
    std::size_t particles{32};
    std::size_t swarmIterations{150};
    std::size_t stallIterations{25};     // stop after this many iterations ...
    double stallTolerance{1.0};          // ... that lower the best J by <= this
    double inertia{0.7298};
    double cognitive{1.49618};
    double social{1.49618};
    double velocityLimit{0.2};           // fraction of the box width
    std::uint64_t seed{7};
    std::size_t refinementIterations{10};  // Levenberg-Marquardt (S33a); 0: none

    // Empty when usable. The lidar fields are checked in both configurations.
    [[nodiscard]] std::string validationError() const;
};

// ---- Output ---------------------------------------------------------------

struct SegmentDiagnostics {
    // (S36) of this segment: yaw rate, lidar, accelerometer.
    std::array<double, 3> normalizedResidual{};
    // Lead-in mean of the steering minus delta0, of the yaw rate minus b_r:
    // near zero when the segment really starts in straight running.
    double leadInSteering{};  // [rad]
    double leadInYawRate{};   // [rad/s]
};

// Tractor alone: semitrailer stiffness, lidar delay and offset 0, no lidar
// residual, coordinates (K_us, 0, l); the C2r entry of relativeStd and the
// K_ar row and column of coordinateCovariance are NaN.
struct Result {
    bool ok{};
    std::string message;  // why ok is false
    Stiffness stiffness{};
    // Statistical 1 sigma of ln C1f, ln C1r, ln C2r (relative errors) from the
    // Gauss-Newton information (S34); a lower bound, model error excluded.
    std::array<double, 3> relativeStd{};
    double lidarDelay{};     // mean lidar delay used: the known one, or searched [s]
    double lidarDelayStd{};  // 0 when known [s]
    double steeringOffset{};  // delta0 [rad]
    double yawRateBias{};     // b_r [rad/s]
    double lidarOffset{};     // phi0 [rad]
    double accelerometerScale{1.0};
    double accelerometerBias{};  // [m/s^2]
    // (S36): RMS of e / sqrt(S) per channel; about 1 when model and noise fit.
    std::array<double, 3> normalizedResidual{};
    // Stiffness coordinates (S12): K_us, K_ar, l [rad s^2/m] and their
    // covariance (S35), the input of the online layer of docs/5 chapter 9.
    std::array<double, 3> coordinates{};
    Mat3 coordinateCovariance{};
    std::vector<SegmentDiagnostics> segments;
    double cost{};       // J at the estimate
    double swarmCost{};  // J at the swarm optimum, before the refinement
    std::size_t evaluations{};
    std::size_t iterations{};       // swarm iterations
    std::size_t refinementSteps{};  // accepted Levenberg-Marquardt steps
    std::vector<double> swarmHistory;  // best J after each swarm iteration
};

// (K27) of docs/1 at one speed: xDot = a x + b delta, x = [vy1, r1, r2, phi].
struct LinearModel {
    Mat4 a{};
    Vec4 b{};
};

// (S37b) at one speed: zDot = a z + b delta, z = [vy1, r1].
struct TractorLinearModel {
    Mat2 a{};
    Vec2 b{};
};

// ---- Tyre-data prior and stiffness coordinates (docs/5 ch. 3-4, B.1) ------

// Tyres of one axle or axle group, every side and axle counted. The cornering
// coefficient C_tyre / Fz varies linearly with the tyre load (B1). Generic
// defaults, to be replaced with supplier data.
struct TyreAxleSpec {
    int tyres{2};
    double nominalTyreLoad{36000.0};   // load at which the coefficient is quoted, per tyre [N]
    double corneringCoefficient{5.7};  // [1/rad]; 5.73 is 0.1 per degree
    double loadSensitivity{-0.2};      // d(kappa / kappa_nom) / d(Fz / Fz_nom); < 0 degressive
};

// The aligning moment e F1f twists the steering by e F1f / Ks between the
// steering sensor and the road wheels (B3).
struct SteeringComplianceSpec {
    double totalTrail{0.05};          // pneumatic plus caster trail [m]
    double steeringStiffness{1.0e5};  // referred to the road wheels; <= 0 disables [N m/rad]
};

struct StiffnessPriorConfig {
    TyreAxleSpec tractorFront{2, 36000.0, 5.7, -0.2};
    TyreAxleSpec tractorRear{4, 33000.0, 5.7, -0.2};
    TyreAxleSpec semitrailer{6, 44000.0, 5.7, -0.2};
    SteeringComplianceSpec steering{};
    double relativeStd{0.25};  // independent log-normal spread of each C

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

struct StiffnessPrior {
    bool ok{};
    std::string message;  // why ok is false; the numbers are then zero
    Vec3 loads{};         // W1f, W1r, W2r [N]
    Stiffness stiffness{};
    Vec3 coordinates{};   // K_us, K_ar, l (S12) [rad s^2/m]
    Mat3 coordinateCovariance{};  // (B5) [(rad s^2/m)^2]
};

struct EquivalentWheelbases {
    double tractor{};       // L1,eq [m]
    double articulation{};  // Lar,eq [m]
};

// kappa(Fz) Fz of one tyre (B1); NaN when the load drives kappa <= 0. [N/rad]
[[nodiscard]] double tyreCorneringStiffness(const TyreAxleSpec& spec, double tyreLoad);
// The tyres sharing axleLoad equally; NaN unless axleLoad is finite and > 0
// and every kappa > 0. [N/rad]
[[nodiscard]] double axleCorneringStiffness(const TyreAxleSpec& spec, double axleLoad);
// C / (1 + C e / Ks): the front axle seen from the steering sensor (B3). [N/rad]
[[nodiscard]] double compliantFrontStiffness(double tyreStiffness,
                                             const SteeringComplianceSpec& steering);
// (B1)-(B5) at the loads (S6).
[[nodiscard]] StiffnessPrior buildStiffnessPrior(
    const Vehicle& vehicle, const StiffnessPriorConfig& config = StiffnessPriorConfig{});
// The same for the tractor alone at the loads (S37a): C2r, K_ar and the K_ar
// row and column of the covariance zero.
[[nodiscard]] StiffnessPrior buildTractorOnlyPrior(
    const Vehicle& vehicle, const StiffnessPriorConfig& config = StiffnessPriorConfig{});
// D_i = W_i / (g C_i) of the tyre model at the loads W1f, W1r, W2r; a zero
// semitrailer load gives a zero D2r. A load change carries a calibrated D_i by
// the ratio of these at the new and the old loads (S40). NaN where not
// computable (invalid config, tractor load <= 0, kappa <= 0).
[[nodiscard]] Vec3 priorSlipPerLateralAcceleration(
    const Vec3& loads, const StiffnessPriorConfig& config = StiffnessPriorConfig{});

// D = W / (g C), NaN where C is not finite and > 0. [rad s^2/m]
[[nodiscard]] Vec3 slipPerLateralAcceleration(const Vec3& loads, const Stiffness& stiffness);
// (S12): K_us = D1f - D1r, K_ar = D1r - D2r, l = D1r; alone (D1f - D1r, 0, D1r).
[[nodiscard]] Vec3 coordinatesFromStiffness(
    const Vec3& loads, const Stiffness& stiffness,
    VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// True when the D_i implied by the coordinates are finite and > 0 (alone D1f
// and D1r only).
[[nodiscard]] bool coordinatesAdmissible(
    const Vec3& coordinates, VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// Inverse of coordinatesFromStiffness (alone C2r = 0); NaN when the
// coordinates are not admissible.
[[nodiscard]] Stiffness stiffnessFromCoordinates(
    const Vec3& loads, const Vec3& coordinates,
    VehicleConfiguration configuration = VehicleConfiguration::semitrailer);
// dC / d(K_us, K_ar, l) with the semitrailer (S17): rows C1f, C1r, C2r; NaN
// when the coordinates are not admissible.
[[nodiscard]] Mat3 stiffnessJacobian(const Vec3& loads, const Vec3& coordinates);
// (S14) with the group terms (S13c); NaN unless every C is finite and > 0.
[[nodiscard]] EquivalentWheelbases equivalentWheelbases(const Vehicle& vehicle,
                                                        const Stiffness& stiffness);
// (S37c): L1 + lambda_1r^2 (1 + C1r / C1f) / L1; NaN unless C1f, C1r are
// finite and > 0. [m]
[[nodiscard]] double tractorOnlyEquivalentWheelbase(const Vehicle& vehicle,
                                                    const Stiffness& stiffness);

// ---- Generic numerics -----------------------------------------------------

namespace detail {

// Rows K_us, K_ar, l; columns D1f, D1r, D2r (S12).
inline constexpr Mat3 kSlipToCoordinates{{{1.0, -1.0, 0.0}, {0.0, 1.0, -1.0}, {0.0, 1.0, 0.0}}};

// xoshiro256** seeded through splitmix64: the same sequence on every
// toolchain, unlike the <random> distributions.
class Random {
public:
    explicit Random(std::uint64_t seed) {
        std::uint64_t mixer = seed;
        for (auto& word : state_) {
            word = splitMix(mixer);
        }
    }
    [[nodiscard]] std::uint64_t next() {
        const std::uint64_t result = rotateLeft(state_[1] * 5u, 7) * 9u;
        const std::uint64_t shifted = state_[1] << 17;
        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];
        state_[2] ^= shifted;
        state_[3] = rotateLeft(state_[3], 45);
        return result;
    }
    // Uniform on [0, 1) with 53 random bits.
    [[nodiscard]] double uniform() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }
    [[nodiscard]] double uniform(double lower, double upper) {
        return lower + (upper - lower) * uniform();
    }

private:
    static std::uint64_t rotateLeft(std::uint64_t value, int shift) {
        return (value << shift) | (value >> (64 - shift));
    }
    static std::uint64_t splitMix(std::uint64_t& state) {
        state += 0x9e3779b97f4a7c15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    std::uint64_t state_[4]{};
};

// Taylor series with scaling and squaring: scaled to a row-sum norm <= 0.5,
// summed until the new term is below 1e-15, squared back.
template <std::size_t N>
[[nodiscard]] std::array<std::array<double, N>, N> matrixExponential(
    std::array<std::array<double, N>, N> value) {
    using Matrix = std::array<std::array<double, N>, N>;
    const auto product = [](const Matrix& lhs, const Matrix& rhs) {
        Matrix out{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t k = 0; k < N; ++k) {
                for (std::size_t column = 0; column < N; ++column) {
                    out[row][column] += lhs[row][k] * rhs[k][column];
                }
            }
        }
        return out;
    };
    double norm = 0.0;
    for (const auto& row : value) {
        double rowSum = 0.0;
        for (const double element : row) {
            rowSum += std::abs(element);
        }
        norm = std::max(norm, rowSum);
    }
    int squarings = 0;
    if (norm > 0.5) {
        squarings = static_cast<int>(std::ceil(std::log2(norm / 0.5)));
        const double scale = std::ldexp(1.0, squarings);
        for (auto& row : value) {
            for (double& element : row) {
                element /= scale;
            }
        }
    }
    Matrix result{};
    Matrix term{};
    for (std::size_t i = 0; i < N; ++i) {
        result[i][i] = 1.0;
        term[i][i] = 1.0;
    }
    bool converged = false;
    for (std::size_t order = 1; order <= 40 && !converged; ++order) {
        term = product(term, value);
        double largest = 0.0;
        for (auto& row : term) {
            for (double& element : row) {
                element /= static_cast<double>(order);
                largest = std::max(largest, std::abs(element));
            }
        }
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t column = 0; column < N; ++column) {
                result[row][column] += term[row][column];
            }
        }
        converged = largest < 1.0e-15;
    }
    for (int i = 0; i < squarings; ++i) {
        result = product(result, result);
    }
    return result;
}

// Gaussian elimination with partial pivoting; 0 when singular. det A_p of
// (K27) is the product of the four eigenvalues: positive when stable; it
// changes sign at the critical speed (S15).
[[nodiscard]] inline double determinant(const Mat4& a) {
    Mat4 m = a;
    double det = 1.0;
    bool singular = false;
    for (std::size_t c = 0; c < 4 && !singular; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                pivot = r;
            }
        }
        if (m[pivot][c] == 0.0) {
            singular = true;
        } else {
            if (pivot != c) {
                std::swap(m[c], m[pivot]);
                det = -det;
            }
            det *= m[c][c];
            for (std::size_t r = c + 1; r < 4; ++r) {
                const double f = m[r][c] / m[c][c];
                for (std::size_t j = c; j < 4; ++j) {
                    m[r][j] -= f * m[c][j];
                }
            }
        }
    }
    return singular ? 0.0 : det;
}

// Lower Cholesky factor of an n x n row-major matrix; false if a pivot is not
// strictly positive.
[[nodiscard]] inline bool choleskyFactor(const std::vector<double>& matrix, std::size_t n,
                                         std::vector<double>& lower) {
    lower.assign(n * n, 0.0);
    bool positive = true;
    for (std::size_t j = 0; j < n && positive; ++j) {
        double pivot = matrix[j * n + j];
        for (std::size_t k = 0; k < j; ++k) {
            pivot -= lower[j * n + k] * lower[j * n + k];
        }
        if (!(pivot > 0.0) || !std::isfinite(pivot)) {
            positive = false;
        } else {
            lower[j * n + j] = std::sqrt(pivot);
            for (std::size_t i = j + 1; i < n; ++i) {
                double value = matrix[i * n + j];
                for (std::size_t k = 0; k < j; ++k) {
                    value -= lower[i * n + k] * lower[j * n + k];
                }
                lower[i * n + j] = value / lower[j * n + j];
            }
        }
    }
    return positive;
}

// Solves L L^T x = rhs.
[[nodiscard]] inline std::vector<double> choleskySolve(const std::vector<double>& lower,
                                                       std::size_t n,
                                                       const std::vector<double>& rhs) {
    std::vector<double> y(n);
    for (std::size_t i = 0; i < n; ++i) {
        double value = rhs[i];
        for (std::size_t k = 0; k < i; ++k) {
            value -= lower[i * n + k] * y[k];
        }
        y[i] = value / lower[i * n + i];
    }
    std::vector<double> x(n);
    for (std::size_t ii = n; ii-- > 0;) {
        double value = y[ii];
        for (std::size_t k = ii + 1; k < n; ++k) {
            value -= lower[k * n + ii] * x[k];
        }
        x[ii] = value / lower[ii * n + ii];
    }
    return x;
}

// (L L^T)^-1, row-major, solved column by column.
[[nodiscard]] inline std::vector<double> choleskyInverse(const std::vector<double>& lower,
                                                         std::size_t n) {
    std::vector<double> inverse(n * n);
    for (std::size_t column = 0; column < n; ++column) {
        std::vector<double> unit(n, 0.0);
        unit[column] = 1.0;
        const auto solved = choleskySolve(lower, n, unit);
        for (std::size_t row = 0; row < n; ++row) {
            inverse[row * n + column] = solved[row];
        }
    }
    return inverse;
}

// Particle swarm (S33): constriction coefficients, ring topology (each
// particle follows the best personal best of itself and its two neighbours),
// velocity clamp, mirror reflection at the box, absolute stall criterion.
struct SwarmOptions {
    std::size_t particles{32};
    std::size_t iterations{150};
    std::size_t stallIterations{25};  // stop after this many iterations ...
    double stallTolerance{1.0};       // ... that lower the best cost by <= this
    double inertia{0.7298};
    double cognitive{1.49618};
    double social{1.49618};
    double velocityLimit{0.2};        // fraction of the box width
    std::uint64_t seed{7};
};

struct SwarmOutcome {
    std::vector<double> best;
    double bestCost{std::numeric_limits<double>::infinity()};
    std::size_t iterations{};
    std::vector<double> history;  // best cost after each iteration
};

// Minimizes cost over the box [lower, upper]; non-finite costs count as
// +infinity. Without particles or dimensions bestCost stays +infinity.
template <class Cost>
[[nodiscard]] SwarmOutcome particleSwarm(const Cost& cost, const std::vector<double>& lower,
                                         const std::vector<double>& upper,
                                         const SwarmOptions& options) {
    const std::size_t n = lower.size();
    const std::size_t count = options.particles;
    SwarmOutcome result;
    if (n > 0 && upper.size() == n && count > 0) {
        std::vector<double> width(n);
        for (std::size_t d = 0; d < n; ++d) {
            width[d] = upper[d] - lower[d];
        }
        Random random(options.seed);
        const auto evaluate = [&](const std::vector<double>& x) {
            const double value = cost(x);
            return std::isfinite(value) ? value : std::numeric_limits<double>::infinity();
        };
        std::vector<std::vector<double>> position(count, std::vector<double>(n));
        std::vector<std::vector<double>> velocity(count, std::vector<double>(n));
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t d = 0; d < n; ++d) {
                position[i][d] = random.uniform(lower[d], upper[d]);
                velocity[i][d] = 0.1 * width[d] * random.uniform(-1.0, 1.0);
            }
        }
        auto personal = position;
        std::vector<double> personalCost(count);
        std::size_t bestIndex = 0;
        for (std::size_t i = 0; i < count; ++i) {
            personalCost[i] = evaluate(position[i]);
            if (personalCost[i] < personalCost[bestIndex]) {
                bestIndex = i;
            }
        }
        result.best = personal[bestIndex];
        result.bestCost = personalCost[bestIndex];
        const auto neighbourhoodBest = [&](std::size_t i) {
            const std::size_t left = (i + count - 1) % count;
            const std::size_t right = (i + 1) % count;
            std::size_t best = i;
            if (personalCost[left] < personalCost[best]) {
                best = left;
            }
            if (personalCost[right] < personalCost[best]) {
                best = right;
            }
            return best;
        };
        std::size_t stall = 0;
        for (std::size_t iteration = 0;
             iteration < options.iterations && stall < options.stallIterations; ++iteration) {
            const double previous = result.bestCost;
            std::vector<std::size_t> leader(count);
            for (std::size_t i = 0; i < count; ++i) {
                leader[i] = neighbourhoodBest(i);
            }
            for (std::size_t i = 0; i < count; ++i) {
                const auto& attractor = personal[leader[i]];
                for (std::size_t d = 0; d < n; ++d) {
                    const double r1 = random.uniform();
                    const double r2 = random.uniform();
                    double v = options.inertia * velocity[i][d] +
                               options.cognitive * r1 * (personal[i][d] - position[i][d]) +
                               options.social * r2 * (attractor[d] - position[i][d]);
                    const double limit = options.velocityLimit * width[d];
                    v = std::clamp(v, -limit, limit);
                    double x = position[i][d] + v;
                    if (x < lower[d]) {
                        x = std::min(lower[d] + (lower[d] - x), upper[d]);
                        v = -v;
                    } else if (x > upper[d]) {
                        x = std::max(upper[d] - (x - upper[d]), lower[d]);
                        v = -v;
                    }
                    position[i][d] = x;
                    velocity[i][d] = v;
                }
                const double value = evaluate(position[i]);
                if (value < personalCost[i]) {
                    personalCost[i] = value;
                    personal[i] = position[i];
                    if (value < result.bestCost) {
                        result.bestCost = value;
                        result.best = position[i];
                    }
                }
            }
            result.history.push_back(result.bestCost);
            result.iterations = iteration + 1;
            const double improvement = std::isfinite(previous)
                                           ? previous - result.bestCost
                                           : std::numeric_limits<double>::infinity();
            stall = improvement <= options.stallTolerance ? stall + 1 : 0;
        }
    }
    return result;
}

}  // namespace detail

// ---- Identifier -------------------------------------------------------------

class CorneringStiffnessIdentifier {
public:
    static constexpr double kGravity = kStiffnessGravity;  // [m/s^2]

    explicit CorneringStiffnessIdentifier(const Vehicle& vehicle, const Config& config = Config{})
        : vehicle_(vehicle), config_(config) {}
    // Tractor alone: theta = [ln C1f, ln C1r] on (S37b) with the yaw-rate and
    // accelerometer channels; d1, the semitrailer fields and the lidar packets
    // are not used and need not be valid.
    CorneringStiffnessIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                                 const Config& config = Config{})
        : vehicle_(vehicle), config_(config), configuration_(configuration) {}

    [[nodiscard]] VehicleConfiguration configuration() const { return configuration_; }

    // Empty when the vehicle and the configuration are usable.
    [[nodiscard]] std::string validationError() const;

    // The calibration of docs/5 chapter 6 (alone section 9.10).
    [[nodiscard]] Result identify(const std::vector<Segment>& segments) const;

    // J of (S31) on these segments; +infinity when the data are not usable or
    // the candidate is not admissible. Alone C2r and the delay are not used.
    [[nodiscard]] double criterion(const std::vector<Segment>& segments,
                                   const Stiffness& stiffness, double lidarDelay) const;

    // (K27) with the axle-group yaw damping (S13b), for checks against another
    // implementation of docs/1.
    [[nodiscard]] static LinearModel model(const Vehicle& vehicle, const Stiffness& stiffness,
                                           double speed);
    // (S37b) with the group term (S13b): the tractor rows of (K27) without the
    // hitch force. C2r and the semitrailer fields are not used.
    [[nodiscard]] static TractorLinearModel tractorModel(const Vehicle& vehicle,
                                                         const Stiffness& stiffness, double speed);

    // Static axle loads W1f, W1r, W2r of (S6) [N].
    [[nodiscard]] static std::array<double, 3> axleLoads(const Vehicle& vehicle);
    // (S37a): W1f, W1r of the tractor alone, W2r zero [N].
    [[nodiscard]] static Vec3 tractorOnlyAxleLoads(const Vehicle& vehicle);
    [[nodiscard]] static Vec3 axleLoads(const Vehicle& vehicle, VehicleConfiguration configuration);

    // Empty when the vehicle fields that `configuration` uses are finite and
    // physical; the axle loads are not checked.
    [[nodiscard]] static std::string vehicleError(const Vehicle& vehicle,
                                                  VehicleConfiguration configuration);

private:
    using Mat5 = std::array<std::array<double, 5>, 5>;

    // One segment after the lead-in offsets are removed (S24).
    struct PreparedSegment {
        std::vector<double> time;     // from the segment start [s]
        std::vector<double> speed;    // floored at minimumSpeed [m/s]
        std::vector<double> input;    // delta_m - delta0 [rad]
        std::vector<double> yawRate;  // r1_m - b_r [rad/s]
        std::vector<double> lateral;  // a_m [m/s^2]
        std::vector<double> arrival;  // lidar arrival from the start [s]
        std::vector<double> lidar;    // phi_m - phi0 [rad]
        double leadInSteering{};      // lead-in means [rad], [rad/s]
        double leadInYawRate{};
    };

    struct Prepared {
        bool ok{};
        std::string message;
        std::array<double, 3> loads{};
        double steeringOffset{};
        double yawRateBias{};
        double lidarOffset{};
        std::vector<PreparedSegment> segments;
        std::size_t slots{};
    };

    struct Evaluation {
        bool valid{};
        double cost{std::numeric_limits<double>::infinity()};
        std::array<double, 3> channelSquares{};  // sum e^2 / S per channel
        std::array<std::size_t, 3> channelCount{};
        double accelerometerScale{1.0};
        double accelerometerBias{};
        // When requested: errors and variances, yaw-rate samples, then lidar
        // packets, then accelerometer samples; per-segment channel sums.
        std::vector<double> errors;
        std::vector<double> variances;
        std::vector<std::array<double, 3>> segmentSquares;
        std::vector<std::array<std::size_t, 3>> segmentCounts;
    };

    struct SpeedModel {
        LinearModel continuous{};  // alone (S37b) in the first two rows
        Mat4 phi{};    // Phi_k of (S25)
        Vec4 gamma{};  // Gamma_k of (S25)
        bool stable{};
    };

    [[nodiscard]] bool tractorOnly() const {
        return configuration_ == VehicleConfiguration::tractorOnly;
    }
    [[nodiscard]] detail::SwarmOptions swarmOptions() const;
    [[nodiscard]] Prepared prepare(const std::vector<Segment>& segments) const;
    [[nodiscard]] Evaluation evaluate(const Prepared& data, const Stiffness& stiffness,
                                      double lidarDelay, bool keepErrors) const;
    [[nodiscard]] static std::string segmentError(const Segment& segment, std::size_t index,
                                                  bool checkLidar);

    Vehicle vehicle_{};
    Config config_{};
    VehicleConfiguration configuration_{VehicleConfiguration::semitrailer};
};

// ---- Implementation ---------------------------------------------------------

inline std::string Config::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(leadIn, "leadIn");
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    nonNegative(lidarDelayJitterStd, "lidarDelayJitterStd");
    positive(maximumLidarDelay, "maximumLidarDelay");
    positive(minimumCoefficient, "minimumCoefficient");
    positive(minimumSpeed, "minimumSpeed");
    positive(stallTolerance, "stallTolerance");
    positive(velocityLimit, "velocityLimit");
    if (!(leadIn > maximumLidarDelay)) {
        errors << "leadIn must exceed maximumLidarDelay; ";
    }
    if (!estimateLidarDelay && !(lidarDelay >= 0.0 && lidarDelay <= maximumLidarDelay)) {
        errors << "lidarDelay must lie in [0, maximumLidarDelay]; ";
    }
    if (!std::isfinite(yawRateBias) || !std::isfinite(imuLeverArm)) {
        errors << "yawRateBias and imuLeverArm must be finite; ";
    }
    if (!(maximumCoefficient > minimumCoefficient) || !std::isfinite(maximumCoefficient)) {
        errors << "maximumCoefficient must be finite and > minimumCoefficient; ";
    }
    if (particles < 3 || swarmIterations == 0) {
        errors << "the swarm needs at least 3 particles and 1 iteration; ";
    }
    return errors.str();
}

inline std::string StiffnessPriorConfig::validationError() const {
    std::ostringstream errors;
    const auto checkAxle = [&errors](const TyreAxleSpec& spec, const char* name) {
        if (spec.tyres <= 0) {
            errors << name << ".tyres must be > 0; ";
        }
        if (!(spec.nominalTyreLoad > 0.0) || !std::isfinite(spec.nominalTyreLoad)) {
            errors << name << ".nominalTyreLoad must be finite and > 0; ";
        }
        if (!(spec.corneringCoefficient > 0.0) || !std::isfinite(spec.corneringCoefficient)) {
            errors << name << ".corneringCoefficient must be finite and > 0; ";
        }
        if (!std::isfinite(spec.loadSensitivity)) {
            errors << name << ".loadSensitivity must be finite; ";
        }
    };
    checkAxle(tractorFront, "tractorFront");
    checkAxle(tractorRear, "tractorRear");
    checkAxle(semitrailer, "semitrailer");
    if (!(steering.totalTrail >= 0.0) || !std::isfinite(steering.totalTrail)) {
        errors << "steering.totalTrail must be finite and >= 0; ";
    }
    if (!std::isfinite(steering.steeringStiffness)) {
        errors << "steering.steeringStiffness must be finite; ";
    }
    if (!(relativeStd > 0.0) || !std::isfinite(relativeStd)) {
        errors << "relativeStd must be finite and > 0; ";
    }
    return errors.str();
}

inline std::string CorneringStiffnessIdentifier::vehicleError(const Vehicle& vehicle,
                                                              VehicleConfiguration configuration) {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    const bool coupled = configuration == VehicleConfiguration::semitrailer;
    positive(vehicle.m1, "m1");
    positive(vehicle.i1, "i1");
    positive(vehicle.a1, "a1");
    positive(vehicle.b1, "b1");
    if (coupled) {
        nonNegative(vehicle.d1, "d1");
        positive(vehicle.m2, "m2");
        positive(vehicle.i2, "i2");
        positive(vehicle.a2, "a2");
        positive(vehicle.b2, "b2");
    }
    nonNegative(vehicle.tractorRearGroupRadius, "tractorRearGroupRadius");
    if (coupled) {
        nonNegative(vehicle.semitrailerGroupRadius, "semitrailerGroupRadius");
    }
    return errors.str();
}

inline std::string CorneringStiffnessIdentifier::validationError() const {
    std::ostringstream errors;
    errors << vehicleError(vehicle_, configuration_) << config_.validationError();
    if (errors.str().empty()) {
        const auto loads = axleLoads(vehicle_, configuration_);
        if (!(loads[0] > 0.0) || !(loads[1] > 0.0) || (!tractorOnly() && !(loads[2] > 0.0))) {
            errors << (tractorOnly() ? "the static axle loads (S37a) must be positive; "
                                     : "the static axle loads (S6) must be positive; ");
        }
    }
    return errors.str();
}

inline std::array<double, 3> CorneringStiffnessIdentifier::axleLoads(const Vehicle& v) {
    const double tractorWheelbase = v.a1 + v.b1;
    const double semitrailerWheelbase = v.a2 + v.b2;
    const double kingpin = v.m2 * kGravity * v.b2 / semitrailerWheelbase;
    return {v.m1 * kGravity * v.b1 / tractorWheelbase +
                kingpin * (v.b1 - v.d1) / tractorWheelbase,
            v.m1 * kGravity * v.a1 / tractorWheelbase +
                kingpin * (v.a1 + v.d1) / tractorWheelbase,
            v.m2 * kGravity * v.a2 / semitrailerWheelbase};
}

inline Vec3 CorneringStiffnessIdentifier::tractorOnlyAxleLoads(const Vehicle& v) {
    const double tractorWheelbase = v.a1 + v.b1;
    return {v.m1 * kGravity * v.b1 / tractorWheelbase, v.m1 * kGravity * v.a1 / tractorWheelbase,
            0.0};
}

inline Vec3 CorneringStiffnessIdentifier::axleLoads(const Vehicle& vehicle,
                                                    VehicleConfiguration configuration) {
    return configuration == VehicleConfiguration::tractorOnly ? tractorOnlyAxleLoads(vehicle)
                                                              : axleLoads(vehicle);
}

// (K27) built from the redundant velocities q = [vy1, r1, vy2, r2] of the two
// bodies and the hitch constraint vy2 = vy1 - d1 r1 - a2 r2 + U phi (K11),
// which is algebraically the same as A_v = M_e^-1 K_e, a_phi = M_e^-1 k_phi,
// beta = M_e^-1 G_e of docs/1 (K17)-(K25). The group terms are (S13b).
inline LinearModel CorneringStiffnessIdentifier::model(const Vehicle& p, const Stiffness& c,
                                                       double speed) {
    const Vec4 inverseMass{1.0 / p.m1, 1.0 / p.i1, 1.0 / p.m2, 1.0 / p.i2};
    const Vec4 constraintGradient{1.0, -p.d1, -1.0, -p.a2};
    Vec4 weightedGradient{};
    double schur = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        weightedGradient[i] = inverseMass[i] * constraintGradient[i];
        schur += constraintGradient[i] * weightedGradient[i];
    }
    Mat4 projection{};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            const double diagonal = row == column ? inverseMass[row] : 0.0;
            projection[row][column] =
                diagonal - weightedGradient[row] * weightedGradient[column] / schur;
        }
    }
    // Generalized forces f = l q + fDelta delta of the free bodies.
    Mat4 l{};
    l[0][0] = -(c.tractorFront + c.tractorRear) / speed;
    l[0][1] = (-p.a1 * c.tractorFront + p.b1 * c.tractorRear) / speed - p.m1 * speed;
    l[1][0] = (-p.a1 * c.tractorFront + p.b1 * c.tractorRear) / speed;
    const double tractorGroup =
        c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    const double semitrailerGroup =
        c.semitrailer * p.semitrailerGroupRadius * p.semitrailerGroupRadius;
    l[1][1] = -(p.a1 * p.a1 * c.tractorFront + p.b1 * p.b1 * c.tractorRear + tractorGroup) / speed;
    l[2][2] = -c.semitrailer / speed;
    l[2][3] = p.b2 * c.semitrailer / speed - p.m2 * speed;
    l[3][2] = p.b2 * c.semitrailer / speed;
    l[3][3] = -(p.b2 * p.b2 * c.semitrailer + semitrailerGroup) / speed;
    const Vec4 fDelta{c.tractorFront, p.a1 * c.tractorFront, 0.0, 0.0};
    // g^T qDot = s^T q is the time derivative of the hitch constraint.
    const Vec4 s{0.0, -speed, 0.0, speed};
    Mat4 aRedundant{};
    Vec4 bRedundant{};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            for (std::size_t k = 0; k < 4; ++k) {
                aRedundant[row][column] += projection[row][k] * l[k][column];
            }
            aRedundant[row][column] += weightedGradient[row] * s[column] / schur;
        }
        for (std::size_t k = 0; k < 4; ++k) {
            bRedundant[row] += projection[row][k] * fDelta[k];
        }
    }
    // q = R x with x = [vy1, r1, r2, phi].
    Mat4 reconstruction{};
    reconstruction[0] = {1.0, 0.0, 0.0, 0.0};
    reconstruction[1] = {0.0, 1.0, 0.0, 0.0};
    reconstruction[2] = {1.0, -p.d1, -p.a2, speed};
    reconstruction[3] = {0.0, 0.0, 1.0, 0.0};
    LinearModel result;
    const std::array<std::size_t, 3> selectedRows{0, 1, 3};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 4; ++column) {
            for (std::size_t k = 0; k < 4; ++k) {
                result.a[row][column] += aRedundant[selectedRows[row]][k] * reconstruction[k][column];
            }
        }
        result.b[row] = bRedundant[selectedRows[row]];
    }
    result.a[3] = {0.0, 1.0, -1.0, 0.0};  // phiDot = r1 - r2
    return result;
}

// m1 (vy1dot + U r1) = F1f + F1r, I1 r1dot = a1 F1f - b1 F1r - C1r lambda_1r^2
// r1 / U with the slip angles of (S1).
inline TractorLinearModel CorneringStiffnessIdentifier::tractorModel(const Vehicle& p,
                                                                     const Stiffness& c,
                                                                     double speed) {
    const double cornering = -p.a1 * c.tractorFront + p.b1 * c.tractorRear;
    const double tractorGroup =
        c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    TractorLinearModel result;
    result.a[0][0] = -(c.tractorFront + c.tractorRear) / (p.m1 * speed);
    result.a[0][1] = cornering / (p.m1 * speed) - speed;
    result.a[1][0] = cornering / (p.i1 * speed);
    result.a[1][1] =
        -(p.a1 * p.a1 * c.tractorFront + p.b1 * p.b1 * c.tractorRear + tractorGroup) /
        (p.i1 * speed);
    result.b[0] = c.tractorFront / p.m1;
    result.b[1] = p.a1 * c.tractorFront / p.i1;
    return result;
}

inline detail::SwarmOptions CorneringStiffnessIdentifier::swarmOptions() const {
    detail::SwarmOptions options;
    options.particles = config_.particles;
    options.iterations = config_.swarmIterations;
    options.stallIterations = config_.stallIterations;
    options.stallTolerance = config_.stallTolerance;
    options.inertia = config_.inertia;
    options.cognitive = config_.cognitive;
    options.social = config_.social;
    options.velocityLimit = config_.velocityLimit;
    options.seed = config_.seed;
    return options;
}

inline std::string CorneringStiffnessIdentifier::segmentError(const Segment& segment,
                                                              std::size_t index, bool checkLidar) {
    std::ostringstream errors;
    if (segment.samples.size() < 2) {
        errors << "segment " << index << " needs at least two samples; ";
    }
    bool sampleIssue = false;
    for (std::size_t i = 0; i < segment.samples.size() && !sampleIssue; ++i) {
        const auto& s = segment.samples[i];
        if (!std::isfinite(s.time) || !std::isfinite(s.steering) || !std::isfinite(s.yawRate) ||
            !std::isfinite(s.speed) || !std::isfinite(s.lateralAcceleration)) {
            errors << "segment " << index << ", sample " << i << " is not finite; ";
            sampleIssue = true;
        } else if (!(s.speed > 0.0)) {
            errors << "segment " << index << ", sample " << i << " has speed <= 0; ";
            sampleIssue = true;
        } else if (i > 0 && !(s.time > segment.samples[i - 1].time)) {
            errors << "segment " << index << ": sample times must strictly increase at " << i
                   << "; ";
            sampleIssue = true;
        }
    }
    bool packetIssue = !checkLidar;
    for (std::size_t i = 0; i < segment.lidar.size() && !packetIssue; ++i) {
        if (!std::isfinite(segment.lidar[i].arrivalTime) ||
            !std::isfinite(segment.lidar[i].articulation)) {
            errors << "segment " << index << ", lidar packet " << i << " is not finite; ";
            packetIssue = true;
        }
    }
    return errors.str();
}

// Lead-in offsets (S22) and the data of (S24); the lidar packets kept are
// those whose scan instant lies inside the segment for every candidate delay.
// Alone the packets are not used.
inline CorneringStiffnessIdentifier::Prepared CorneringStiffnessIdentifier::prepare(
    const std::vector<Segment>& segments) const {
    const bool alone = tractorOnly();
    Prepared data;
    std::ostringstream errors;
    errors << validationError();
    if (segments.empty()) {
        errors << "no segments; ";
    }
    for (std::size_t s = 0; s < segments.size(); ++s) {
        errors << segmentError(segments[s], s, !alone);
    }
    std::vector<double> segmentSteering;
    std::vector<double> segmentYawRate;
    std::vector<std::size_t> segmentSamples;
    double steeringSum = 0.0;
    double yawRateSum = 0.0;
    double lidarSum = 0.0;
    std::size_t leadInSamples = 0;
    std::size_t leadInPackets = 0;
    if (errors.str().empty()) {
        for (const auto& segment : segments) {
            const double t0 = segment.samples.front().time;
            double steering = 0.0;
            double yawRate = 0.0;
            std::size_t count = 0;
            for (std::size_t k = 0;
                 k < segment.samples.size() && segment.samples[k].time - t0 <= config_.leadIn;
                 ++k) {
                steering += segment.samples[k].steering;
                yawRate += segment.samples[k].yawRate;
                ++count;
            }
            steeringSum += steering;
            yawRateSum += yawRate;
            leadInSamples += count;
            segmentSteering.push_back(steering / static_cast<double>(count));
            segmentYawRate.push_back(yawRate / static_cast<double>(count));
            for (std::size_t p = 0; p < segment.lidar.size() && !alone; ++p) {
                // Scanned inside the lead-in for every delay up to the maximum.
                const double t = segment.lidar[p].arrivalTime - t0;
                if (t >= config_.maximumLidarDelay && t <= config_.leadIn) {
                    lidarSum += segment.lidar[p].articulation;
                    ++leadInPackets;
                }
            }
        }
        if (!alone && leadInPackets == 0) {
            errors << "no lidar packet arrives inside the lead-ins after maximumLidarDelay; ";
        }
    }
    data.ok = errors.str().empty();
    data.message = errors.str();
    if (data.ok) {
        data.loads = axleLoads(vehicle_, configuration_);
        const double samples = static_cast<double>(leadInSamples);
        data.steeringOffset = steeringSum / samples;
        data.yawRateBias =
            config_.estimateYawRateBias ? yawRateSum / samples : config_.yawRateBias;
        data.lidarOffset = alone ? 0.0 : lidarSum / static_cast<double>(leadInPackets);
        for (std::size_t s = 0; s < segments.size(); ++s) {
            const auto& segment = segments[s];
            PreparedSegment out;
            const double t0 = segment.samples.front().time;
            const double end = segment.samples.back().time - t0;
            for (const auto& sample : segment.samples) {
                out.time.push_back(sample.time - t0);
                out.speed.push_back(std::max(sample.speed, config_.minimumSpeed));
                out.input.push_back(sample.steering - data.steeringOffset);
                out.yawRate.push_back(sample.yawRate - data.yawRateBias);
                out.lateral.push_back(sample.lateralAcceleration);
            }
            for (std::size_t p = 0; p < segment.lidar.size() && !alone; ++p) {
                const double t = segment.lidar[p].arrivalTime - t0;
                if (t >= config_.maximumLidarDelay && t <= end) {
                    out.arrival.push_back(t);
                    out.lidar.push_back(segment.lidar[p].articulation - data.lidarOffset);
                }
            }
            out.leadInSteering = segmentSteering[s];
            out.leadInYawRate = segmentYawRate[s];
            data.slots += out.yawRate.size() + out.arrival.size() +
                          (config_.useAccelerometer ? out.lateral.size() : 0);
            data.segments.push_back(std::move(out));
        }
    }
    return data;
}

// Open-loop simulation (S25), errors (S27)-(S29), accelerometer scale and bias
// in closed form (S30) and J of (S31) for one candidate. Alone (S37b) is
// embedded in the four-state structure, which keeps r2 and phi at zero.
inline CorneringStiffnessIdentifier::Evaluation CorneringStiffnessIdentifier::evaluate(
    const Prepared& data, const Stiffness& stiffness, double lidarDelay, bool keepErrors) const {
    // Beyond these the response has diverged (overflow guard behind det A_p).
    constexpr double kDivergedYawRate = 5.0;       // [rad/s]
    constexpr double kDivergedArticulation = 1.5;  // [rad]
    // (K27) and its step matrices are computed in 0.01 m/s speed bins.
    constexpr double kSpeedBin = 0.01;  // [m/s]
    const bool alone = tractorOnly();
    const std::size_t states = alone ? 2 : 4;
    Evaluation result;
    bool admissible = data.ok && stiffness.tractorFront > 0.0 && stiffness.tractorRear > 0.0 &&
                      (alone ? std::isfinite(stiffness.tractorFront) &&
                                   std::isfinite(stiffness.tractorRear)
                             : stiffness.semitrailer > 0.0 && std::isfinite(lidarDelay));
    bool unstable = false;
    std::map<std::pair<long long, long long>, SpeedModel> cache;
    const auto modelFor = [&](double speed, double step) -> const SpeedModel& {
        const std::pair<long long, long long> key{std::llround(speed / kSpeedBin),
                                                  std::llround(step * 1.0e6)};
        auto it = cache.find(key);
        if (it == cache.end()) {
            SpeedModel entry;
            const double binSpeed = static_cast<double>(key.first) * kSpeedBin;
            if (alone) {
                const auto tractor = tractorModel(vehicle_, stiffness, binSpeed);
                for (std::size_t row = 0; row < 2; ++row) {
                    entry.continuous.a[row][0] = tractor.a[row][0];
                    entry.continuous.a[row][1] = tractor.a[row][1];
                    entry.continuous.b[row] = tractor.b[row];
                }
                // The trace is negative, so det > 0 is stability; it changes
                // sign at the tractor's critical speed.
                entry.stable =
                    tractor.a[0][0] * tractor.a[1][1] - tractor.a[0][1] * tractor.a[1][0] > 0.0;
            } else {
                entry.continuous = model(vehicle_, stiffness, binSpeed);
                entry.stable = detail::determinant(entry.continuous.a) > 0.0;
            }
            Mat5 generator{};
            for (std::size_t row = 0; row < 4; ++row) {
                for (std::size_t column = 0; column < 4; ++column) {
                    generator[row][column] = entry.continuous.a[row][column] * step;
                }
                generator[row][4] = entry.continuous.b[row] * step;
            }
            const auto zoh = detail::matrixExponential(generator);  // (S26)
            for (std::size_t row = 0; row < 4; ++row) {
                for (std::size_t column = 0; column < 4; ++column) {
                    entry.phi[row][column] = zoh[row][column];
                }
                entry.gamma[row] = zoh[row][4];
            }
            it = cache.emplace(key, entry).first;
        }
        unstable = unstable || !it->second.stable;
        return it->second;
    };

    const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
    const double accelerationVariance = config_.accelerationNoiseStd * config_.accelerationNoiseStd;
    const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
    const double jitterVariance = config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;
    std::vector<double> yawErrors;
    std::vector<double> lidarErrors;
    std::vector<double> lidarVariances;
    std::vector<double> predicted;
    std::vector<double> measured;
    std::array<std::vector<std::size_t>, 3> segmentOf;
    for (std::size_t s = 0; s < data.segments.size() && admissible; ++s) {
        const auto& segment = data.segments[s];
        const std::size_t n = segment.time.size();
        std::vector<double> articulation(n);
        std::vector<double> articulationRate(n);
        Vec4 x{};  // (S24): straight-line equilibrium at the segment start
        for (std::size_t k = 0; k < n && admissible; ++k) {
            const double step = k + 1 < n ? segment.time[k + 1] - segment.time[k]
                                          : segment.time[k] - segment.time[k - 1];
            yawErrors.push_back(segment.yawRate[k] - x[1]);  // (S27)
            if (config_.useAccelerometer) {
                // (S29): vy1dot + U r1 + x_imu r1dot from the rows of (K27).
                const auto& at = modelFor(segment.speed[k], step).continuous;
                const double arm = config_.imuLeverArm;
                double lateral = (at.b[0] + arm * at.b[1]) * segment.input[k];
                for (std::size_t j = 0; j < states; ++j) {
                    lateral += (at.a[0][j] + arm * at.a[1][j]) * x[j];
                }
                predicted.push_back(lateral + segment.speed[k] * x[1]);
                measured.push_back(segment.lateral[k]);
            }
            articulation[k] = x[3];
            articulationRate[k] = x[1] - x[2];
            if (k + 1 < n) {
                // (S25): interval means of the speed and of the input.
                const auto& interval = modelFor(0.5 * (segment.speed[k] + segment.speed[k + 1]), step);
                const double input = 0.5 * (segment.input[k] + segment.input[k + 1]);
                Vec4 next{};
                for (std::size_t row = 0; row < 4; ++row) {
                    for (std::size_t column = 0; column < 4; ++column) {
                        next[row] += interval.phi[row][column] * x[column];
                    }
                }
                for (std::size_t j = 0; j < 4; ++j) {
                    next[j] += interval.gamma[j] * input;
                }
                x = next;
                admissible = !unstable && std::abs(x[1]) < kDivergedYawRate &&
                             std::abs(x[3]) < kDivergedArticulation;
            }
        }
        for (std::size_t p = 0; p < segment.arrival.size() && admissible; ++p) {
            // (S28): interpolated at the nominal scan instant.
            const double scan = segment.arrival[p] - lidarDelay;
            const auto after = std::upper_bound(segment.time.begin(), segment.time.end(), scan);
            std::size_t k = after == segment.time.begin()
                                ? 0
                                : static_cast<std::size_t>(after - segment.time.begin()) - 1;
            k = std::min(k, n - 2);
            const double w = std::clamp(
                (scan - segment.time[k]) / (segment.time[k + 1] - segment.time[k]), 0.0, 1.0);
            const double phi = articulation[k] + w * (articulation[k + 1] - articulation[k]);
            const double rate =
                articulationRate[k] + w * (articulationRate[k + 1] - articulationRate[k]);
            lidarErrors.push_back(segment.lidar[p] - phi);
            lidarVariances.push_back(lidarVariance + jitterVariance * rate * rate);
        }
        if (keepErrors) {
            segmentOf[0].insert(segmentOf[0].end(), n, s);
            segmentOf[1].insert(segmentOf[1].end(), segment.arrival.size(), s);
            if (config_.useAccelerometer) {
                segmentOf[2].insert(segmentOf[2].end(), n, s);
            }
        }
    }
    admissible = admissible && !unstable;

    if (admissible) {
        std::vector<double> accelerationErrors;
        if (config_.useAccelerometer && !predicted.empty()) {
            // (S30): scale and bias by least squares.
            double count = 0.0;
            double sp = 0.0;
            double spp = 0.0;
            double sm = 0.0;
            double smp = 0.0;
            for (std::size_t i = 0; i < predicted.size(); ++i) {
                count += 1.0;
                sp += predicted[i];
                spp += predicted[i] * predicted[i];
                sm += measured[i];
                smp += measured[i] * predicted[i];
            }
            const double det = count * spp - sp * sp;
            if (det > 1.0e-12 * count * count) {
                result.accelerometerScale = (count * smp - sp * sm) / det;
                result.accelerometerBias = (spp * sm - sp * smp) / det;
            } else {
                result.accelerometerScale = 1.0;
                result.accelerometerBias = (sm - sp) / count;
            }
            accelerationErrors.resize(predicted.size());
            for (std::size_t i = 0; i < predicted.size(); ++i) {
                accelerationErrors[i] =
                    measured[i] - (result.accelerometerScale * predicted[i] + result.accelerometerBias);
            }
        }
        // (S31): sum of e^2 / S + ln S per channel.
        const std::array<const std::vector<double>*, 3> channelErrors{&yawErrors, &lidarErrors,
                                                                       &accelerationErrors};
        const auto variance = [&](std::size_t c, std::size_t m) {
            return c == 0 ? yawVariance : c == 1 ? lidarVariances[m] : accelerationVariance;
        };
        std::array<double, 3> channelCost{};
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& errors = *channelErrors[c];
            for (std::size_t m = 0; m < errors.size(); ++m) {
                const double v = variance(c, m);
                const double e = errors[m];
                channelCost[c] += e * e / v + std::log(v);
            }
        }
        result.cost = channelCost[0] + channelCost[1] + channelCost[2];
        result.valid = std::isfinite(result.cost);
        if (keepErrors) {
            result.errors.reserve(data.slots);
            result.variances.reserve(data.slots);
            result.segmentSquares.assign(data.segments.size(), {});
            result.segmentCounts.assign(data.segments.size(), {});
        }
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& errors = *channelErrors[c];
            result.channelCount[c] = errors.size();
            for (std::size_t m = 0; m < errors.size(); ++m) {
                const double e = errors[m];
                const double v = variance(c, m);
                result.channelSquares[c] += e * e / v;
                if (keepErrors) {
                    result.errors.push_back(e);
                    result.variances.push_back(v);
                    result.segmentSquares[segmentOf[c][m]][c] += e * e / v;
                    ++result.segmentCounts[segmentOf[c][m]][c];
                }
            }
        }
    }
    if (!result.valid) {
        result = Evaluation{};
    }
    return result;
}

inline double CorneringStiffnessIdentifier::criterion(const std::vector<Segment>& segments,
                                                      const Stiffness& stiffness,
                                                      double lidarDelay) const {
    const auto data = prepare(segments);
    const auto e = evaluate(data, stiffness, lidarDelay, false);
    return e.valid ? e.cost : std::numeric_limits<double>::infinity();
}

inline Result CorneringStiffnessIdentifier::identify(const std::vector<Segment>& segments) const {
    Result result;
    const Prepared data = prepare(segments);
    result.message = data.message;
    const bool alone = tractorOnly();
    const std::size_t axles = alone ? 2 : 3;
    const std::size_t n = alone ? 2 : config_.estimateLidarDelay ? 4 : 3;
    std::vector<double> lower(n);
    std::vector<double> upper(n);
    for (std::size_t i = 0; i < axles; ++i) {
        // (S32): physical box of the axle coefficient C / W.
        lower[i] = std::log(config_.minimumCoefficient * data.loads[i]);
        upper[i] = std::log(config_.maximumCoefficient * data.loads[i]);
    }
    if (n == 4) {
        lower[3] = 0.0;
        upper[3] = config_.maximumLidarDelay;
    }
    const auto stiffnessOf = [alone](const std::vector<double>& t) {
        return Stiffness{std::exp(t[0]), std::exp(t[1]), alone ? 0.0 : std::exp(t[2])};
    };
    const auto delayOf = [this, n](const std::vector<double>& t) {
        return n == 4 ? t[3] : tractorOnly() ? 0.0 : config_.lidarDelay;
    };
    const auto cost = [&](const std::vector<double>& t) {
        ++result.evaluations;
        const auto e = evaluate(data, stiffnessOf(t), delayOf(t), false);
        return e.valid ? e.cost : std::numeric_limits<double>::infinity();
    };
    // Forward-difference sensitivities of every error (0.1 % in ln C, 1 ms in
    // the delay; inward at the upper bound).
    const auto sensitivities = [&](const std::vector<double>& t, const Evaluation& at,
                                   std::vector<std::vector<double>>& out) {
        out.assign(n, {});
        bool usable = true;
        for (std::size_t j = 0; j < n && usable; ++j) {
            double step = 1.0e-3;
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            const auto e = evaluate(data, stiffnessOf(shifted), delayOf(shifted), true);
            ++result.evaluations;
            usable = e.valid && e.errors.size() == at.errors.size();
            if (usable) {
                out[j].resize(at.errors.size());
                for (std::size_t m = 0; m < at.errors.size(); ++m) {
                    out[j][m] = (e.errors[m] - at.errors[m]) / step;
                }
            }
        }
        return usable;
    };
    // Information sum g g^T / V (row-major n x n) and gradient sum g e / V.
    const auto normalEquations = [&](const Evaluation& at,
                                     const std::vector<std::vector<double>>& g,
                                     std::vector<double>& information, std::vector<double>& gradient) {
        information.assign(n * n, 0.0);
        gradient.assign(n, 0.0);
        for (std::size_t m = 0; m < at.errors.size(); ++m) {
            for (std::size_t i = 0; i < n; ++i) {
                gradient[i] += g[i][m] * at.errors[m] / at.variances[m];
                for (std::size_t j = 0; j < n; ++j) {
                    information[i * n + j] += g[i][m] * g[j][m] / at.variances[m];
                }
            }
        }
    };

    if (data.ok) {
        const auto found = detail::particleSwarm(cost, lower, upper, swarmOptions());
        result.iterations = found.iterations;
        result.swarmHistory = found.history;
        result.swarmCost = found.bestCost;
        result.ok = std::isfinite(found.bestCost);
        if (!result.ok) {
            result.message = "no admissible stiffness in the search box";
        }
        std::vector<double> best = found.best;
        double bestCost = found.bestCost;
        // (S33a): Gauss-Newton steps with Marquardt damping, each kept only
        // if it lowers J.
        double damping = 1.0e-3;
        bool refining = result.ok;
        for (std::size_t iteration = 0; iteration < config_.refinementIterations && refining;
             ++iteration) {
            const auto at = evaluate(data, stiffnessOf(best), delayOf(best), true);
            ++result.evaluations;
            std::vector<std::vector<double>> g;
            refining = at.valid && sensitivities(best, at, g);
            if (refining) {
                std::vector<double> information;
                std::vector<double> gradient;
                normalEquations(at, g, information, gradient);
                bool accepted = false;
                double decrease = 0.0;
                for (int attempt = 0; attempt < 8 && !accepted; ++attempt) {
                    std::vector<double> damped = information;
                    for (std::size_t i = 0; i < n; ++i) {
                        damped[i * n + i] *= 1.0 + damping;
                    }
                    std::vector<double> factor;
                    if (!detail::choleskyFactor(damped, n, factor)) {
                        damping *= 10.0;
                    } else {
                        std::vector<double> rhs(n);
                        for (std::size_t i = 0; i < n; ++i) {
                            rhs[i] = -gradient[i];
                        }
                        const auto step = detail::choleskySolve(factor, n, rhs);
                        auto trial = best;
                        for (std::size_t i = 0; i < n; ++i) {
                            trial[i] = std::clamp(best[i] + step[i], lower[i], upper[i]);
                        }
                        const double trialCost = cost(trial);
                        if (trialCost < bestCost) {
                            decrease = bestCost - trialCost;
                            best = trial;
                            bestCost = trialCost;
                            damping = std::max(0.1 * damping, 1.0e-9);
                            accepted = true;
                            ++result.refinementSteps;
                        } else {
                            damping *= 10.0;
                        }
                    }
                }
                // A decrease of 1e-6 in -2 ln L has no statistical meaning.
                refining = accepted && decrease >= 1.0e-6;
            }
        }

        if (result.ok) {
            result.stiffness = stiffnessOf(best);
            result.lidarDelay = delayOf(best);
            result.steeringOffset = data.steeringOffset;
            result.yawRateBias = data.yawRateBias;
            result.lidarOffset = data.lidarOffset;
            const auto base = evaluate(data, result.stiffness, result.lidarDelay, true);
            ++result.evaluations;
            result.cost = base.cost;
            result.accelerometerScale = base.accelerometerScale;
            result.accelerometerBias = base.accelerometerBias;
            for (std::size_t c = 0; c < 3; ++c) {
                result.normalizedResidual[c] =
                    base.channelCount[c] > 0
                        ? std::sqrt(base.channelSquares[c] / static_cast<double>(base.channelCount[c]))
                        : 0.0;
            }
            result.segments.resize(data.segments.size());
            for (std::size_t s = 0; s < data.segments.size(); ++s) {
                auto& out = result.segments[s];
                for (std::size_t c = 0; c < 3; ++c) {
                    const auto counted = base.segmentCounts[s][c];
                    out.normalizedResidual[c] =
                        counted > 0
                            ? std::sqrt(base.segmentSquares[s][c] / static_cast<double>(counted))
                            : 0.0;
                }
                out.leadInSteering = data.segments[s].leadInSteering - result.steeringOffset;
                out.leadInYawRate = data.segments[s].leadInYawRate - result.yawRateBias;
            }
            // (S12): D_i = W_i / (g C_i); K_us = D1f - D1r, K_ar = D1r - D2r, l = D1r.
            const std::array<double, 3> d{
                data.loads[0] / (kGravity * result.stiffness.tractorFront),
                data.loads[1] / (kGravity * result.stiffness.tractorRear),
                alone ? 0.0 : data.loads[2] / (kGravity * result.stiffness.semitrailer)};
            const double pi[3][3] = {{1.0, -1.0, 0.0}, {0.0, 1.0, -1.0}, {0.0, 1.0, 0.0}};
            if (alone) {
                result.coordinates = {d[0] - d[1], 0.0, d[1]};
            } else {
                for (std::size_t i = 0; i < 3; ++i) {
                    double sum = 0.0;
                    for (std::size_t k = 0; k < 3; ++k) {
                        sum += pi[i][k] * d[k];
                    }
                    result.coordinates[i] = sum;
                }
            }
            // (S34)-(S35): Gauss-Newton covariance of theta, mapped to (K_us, K_ar, l).
            const double nan = std::numeric_limits<double>::quiet_NaN();
            result.relativeStd = {nan, nan, nan};
            result.lidarDelayStd = n == 4 ? nan : 0.0;
            for (auto& row : result.coordinateCovariance) {
                row = {nan, nan, nan};
            }
            std::vector<std::vector<double>> g;
            if (base.valid && sensitivities(best, base, g)) {
                std::vector<double> information;
                std::vector<double> gradient;
                normalEquations(base, g, information, gradient);
                std::vector<double> factor;
                if (detail::choleskyFactor(information, n, factor)) {
                    const auto covariance = detail::choleskyInverse(factor, n);
                    for (std::size_t i = 0; i < axles; ++i) {
                        result.relativeStd[i] = std::sqrt(covariance[i * n + i]);
                    }
                    if (n == 4) {
                        result.lidarDelayStd = std::sqrt(covariance[3 * n + 3]);
                    }
                    if (alone) {
                        // delta D_i = -D_i delta ln C_i; (K_us, l) = (D1f - D1r, D1r).
                        const double vf = d[0] * d[0] * covariance[0];
                        const double vr = d[1] * d[1] * covariance[n + 1];
                        const double cfr = d[0] * d[1] * covariance[1];
                        result.coordinateCovariance[0][0] = vf - 2.0 * cfr + vr;
                        result.coordinateCovariance[0][2] = cfr - vr;
                        result.coordinateCovariance[2][0] = cfr - vr;
                        result.coordinateCovariance[2][2] = vr;
                    } else {
                        // delta D_i = -D_i delta ln C_i, then k = Pi D.
                        Mat3 covarianceD{};
                        for (std::size_t i = 0; i < 3; ++i) {
                            for (std::size_t j = 0; j < 3; ++j) {
                                covarianceD[i][j] = d[i] * d[j] * covariance[i * n + j];
                            }
                        }
                        for (std::size_t i = 0; i < 3; ++i) {
                            for (std::size_t j = 0; j < 3; ++j) {
                                double sum = 0.0;
                                for (std::size_t a = 0; a < 3; ++a) {
                                    for (std::size_t b = 0; b < 3; ++b) {
                                        sum += pi[i][a] * covarianceD[a][b] * pi[j][b];
                                    }
                                }
                                result.coordinateCovariance[i][j] = sum;
                            }
                        }
                    }
                }
            }
        }
    }
    return result;
}

// ---- Prior and coordinates --------------------------------------------------

inline double tyreCorneringStiffness(const TyreAxleSpec& spec, double tyreLoad) {
    const double ratio = tyreLoad / spec.nominalTyreLoad;
    const double coefficient =
        spec.corneringCoefficient * (1.0 + spec.loadSensitivity * (ratio - 1.0));
    return coefficient > 0.0 ? coefficient * tyreLoad : std::numeric_limits<double>::quiet_NaN();
}

inline double axleCorneringStiffness(const TyreAxleSpec& spec, double axleLoad) {
    const double tyres = static_cast<double>(spec.tyres);
    return axleLoad > 0.0 && std::isfinite(axleLoad)
               ? tyres * tyreCorneringStiffness(spec, axleLoad / tyres)
               : std::numeric_limits<double>::quiet_NaN();
}

inline double compliantFrontStiffness(double tyreStiffness,
                                      const SteeringComplianceSpec& steering) {
    return steering.steeringStiffness > 0.0
               ? tyreStiffness /
                     (1.0 + tyreStiffness * steering.totalTrail / steering.steeringStiffness)
               : tyreStiffness;
}

inline StiffnessPrior buildStiffnessPrior(const Vehicle& vehicle,
                                          const StiffnessPriorConfig& config) {
    StiffnessPrior prior;
    std::ostringstream errors;
    errors << config.validationError()
           << CorneringStiffnessIdentifier::vehicleError(vehicle, VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        prior.loads = CorneringStiffnessIdentifier::axleLoads(vehicle);
        if (!(prior.loads[0] > 0.0) || !(prior.loads[1] > 0.0) || !(prior.loads[2] > 0.0)) {
            errors << "the static axle loads (S6) must be positive; ";
        } else {
            prior.stiffness.tractorFront = compliantFrontStiffness(
                axleCorneringStiffness(config.tractorFront, prior.loads[0]), config.steering);
            prior.stiffness.tractorRear = axleCorneringStiffness(config.tractorRear, prior.loads[1]);
            prior.stiffness.semitrailer = axleCorneringStiffness(config.semitrailer, prior.loads[2]);
            if (!(prior.stiffness.tractorFront > 0.0) || !(prior.stiffness.tractorRear > 0.0) ||
                !(prior.stiffness.semitrailer > 0.0)) {
                errors << "load sensitivity drives a cornering coefficient non-positive; ";
            }
        }
    }
    if (errors.str().empty()) {
        prior.coordinates = coordinatesFromStiffness(prior.loads, prior.stiffness);
        // Var(ln C_i) = s^2 and dD_i / d(ln C_i) = -D_i, so Cov(D) = diag(D_i^2 s^2);
        // then Cov(k) = T Cov(D) T^T (B5).
        const auto slip = slipPerLateralAcceleration(prior.loads, prior.stiffness);
        const double variance = config.relativeStd * config.relativeStd;
        const auto& t = detail::kSlipToCoordinates;
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                double sum = 0.0;
                for (std::size_t k = 0; k < 3; ++k) {
                    sum += t[row][k] * t[column][k] * slip[k] * slip[k] * variance;
                }
                prior.coordinateCovariance[row][column] = sum;
            }
        }
    } else {
        prior = StiffnessPrior{};
    }
    prior.message = errors.str();
    prior.ok = prior.message.empty();
    return prior;
}

inline StiffnessPrior buildTractorOnlyPrior(const Vehicle& vehicle,
                                            const StiffnessPriorConfig& config) {
    StiffnessPrior prior;
    std::ostringstream errors;
    errors << config.validationError()
           << CorneringStiffnessIdentifier::vehicleError(vehicle, VehicleConfiguration::tractorOnly);
    if (errors.str().empty()) {
        prior.loads = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(vehicle);
        prior.stiffness.tractorFront = compliantFrontStiffness(
            axleCorneringStiffness(config.tractorFront, prior.loads[0]), config.steering);
        prior.stiffness.tractorRear = axleCorneringStiffness(config.tractorRear, prior.loads[1]);
        if (!(prior.stiffness.tractorFront > 0.0) || !(prior.stiffness.tractorRear > 0.0)) {
            errors << "load sensitivity drives a cornering coefficient non-positive; ";
        }
    }
    if (errors.str().empty()) {
        const double front =
            prior.loads[0] / (kStiffnessGravity * prior.stiffness.tractorFront);
        const double rear = prior.loads[1] / (kStiffnessGravity * prior.stiffness.tractorRear);
        prior.coordinates = {front - rear, 0.0, rear};
        // (K_us, l) = (D1f - D1r, D1r) with Cov(D) = diag(D_i^2 s^2).
        const double variance = config.relativeStd * config.relativeStd;
        prior.coordinateCovariance[0][0] = (front * front + rear * rear) * variance;
        prior.coordinateCovariance[0][2] = -rear * rear * variance;
        prior.coordinateCovariance[2][0] = -rear * rear * variance;
        prior.coordinateCovariance[2][2] = rear * rear * variance;
    } else {
        prior = StiffnessPrior{};
    }
    prior.message = errors.str();
    prior.ok = prior.message.empty();
    return prior;
}

inline Vec3 priorSlipPerLateralAcceleration(const Vec3& loads,
                                            const StiffnessPriorConfig& config) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Vec3 slip{nan, nan, nan};
    if (config.validationError().empty()) {
        slip[0] = loads[0] /
                  (kStiffnessGravity *
                   compliantFrontStiffness(axleCorneringStiffness(config.tractorFront, loads[0]),
                                           config.steering));
        slip[1] = loads[1] /
                  (kStiffnessGravity * axleCorneringStiffness(config.tractorRear, loads[1]));
        slip[2] = loads[2] > 0.0
                      ? loads[2] / (kStiffnessGravity *
                                    axleCorneringStiffness(config.semitrailer, loads[2]))
                      : 0.0;
    }
    return slip;
}

inline Vec3 slipPerLateralAcceleration(const Vec3& loads, const Stiffness& stiffness) {
    const auto slip = [](double load, double c) {
        return c > 0.0 && std::isfinite(c) ? load / (kStiffnessGravity * c)
                                           : std::numeric_limits<double>::quiet_NaN();
    };
    return {slip(loads[0], stiffness.tractorFront), slip(loads[1], stiffness.tractorRear),
            slip(loads[2], stiffness.semitrailer)};
}

inline Vec3 coordinatesFromStiffness(const Vec3& loads, const Stiffness& stiffness,
                                     VehicleConfiguration configuration) {
    const auto d = slipPerLateralAcceleration(loads, stiffness);
    Vec3 coordinates{d[0] - d[1], 0.0, d[1]};
    if (configuration == VehicleConfiguration::semitrailer) {
        for (std::size_t row = 0; row < 3; ++row) {
            double sum = 0.0;
            for (std::size_t column = 0; column < 3; ++column) {
                sum += detail::kSlipToCoordinates[row][column] * d[column];
            }
            coordinates[row] = sum;
        }
    }
    return coordinates;
}

inline bool coordinatesAdmissible(const Vec3& coordinates, VehicleConfiguration configuration) {
    const double front = coordinates[0] + coordinates[2];
    const double rear = coordinates[2];
    const double semitrailer = coordinates[2] - coordinates[1];
    return configuration == VehicleConfiguration::tractorOnly
               ? front > 0.0 && rear > 0.0 && std::isfinite(front) && std::isfinite(rear)
               : front > 0.0 && rear > 0.0 && semitrailer > 0.0 && std::isfinite(front) &&
                     std::isfinite(semitrailer);
}

inline Stiffness stiffnessFromCoordinates(const Vec3& loads, const Vec3& coordinates,
                                          VehicleConfiguration configuration) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Stiffness stiffness{nan, nan, nan};
    if (coordinatesAdmissible(coordinates, configuration)) {
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        const double semitrailer = coordinates[2] - coordinates[1];
        stiffness.tractorFront = loads[0] / (kStiffnessGravity * front);
        stiffness.tractorRear = loads[1] / (kStiffnessGravity * rear);
        stiffness.semitrailer = configuration == VehicleConfiguration::tractorOnly
                                    ? 0.0
                                    : loads[2] / (kStiffnessGravity * semitrailer);
    }
    return stiffness;
}

inline Mat3 stiffnessJacobian(const Vec3& loads, const Vec3& coordinates) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Mat3 jacobian{{{nan, nan, nan}, {nan, nan, nan}, {nan, nan, nan}}};
    if (coordinatesAdmissible(coordinates)) {
        const auto stiffness = stiffnessFromCoordinates(loads, coordinates);
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        const double semitrailer = coordinates[2] - coordinates[1];
        // dC_i / dD_i = -C_i / D_i; dD / d(K_us, K_ar, l) has rows
        // D1f: [1, 0, 1], D1r: [0, 0, 1], D2r: [0, -1, 1].
        const double gFront = -stiffness.tractorFront / front;
        const double gRear = -stiffness.tractorRear / rear;
        const double gSemitrailer = -stiffness.semitrailer / semitrailer;
        jacobian = {{{gFront, 0.0, gFront}, {0.0, 0.0, gRear}, {0.0, -gSemitrailer, gSemitrailer}}};
    }
    return jacobian;
}

inline EquivalentWheelbases equivalentWheelbases(const Vehicle& p, const Stiffness& c) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EquivalentWheelbases result{nan, nan};
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    if (positive(c.tractorFront) && positive(c.tractorRear) && positive(c.semitrailer)) {
        const double tractorWheelbase = p.a1 + p.b1;
        const double semitrailerWheelbase = p.a2 + p.b2;
        const double offset = p.b1 - p.d1;
        const double tractorGroup =
            c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
        const double semitrailerGroup =
            c.semitrailer * p.semitrailerGroupRadius * p.semitrailerGroupRadius;
        // (S13c): the group moments add curvature-proportional parts to the
        // steady axle forces, F_i = (W_i / g) ay + c_i r / U.
        const double frontExtra =
            (offset * semitrailerGroup / semitrailerWheelbase + tractorGroup) / tractorWheelbase;
        const double rearExtra =
            ((p.a1 + p.d1) * semitrailerGroup / semitrailerWheelbase - tractorGroup) /
            tractorWheelbase;
        const double semitrailerExtra = -semitrailerGroup / semitrailerWheelbase;
        result.tractor = tractorWheelbase + frontExtra / c.tractorFront - rearExtra / c.tractorRear;
        result.articulation = semitrailerWheelbase - offset + rearExtra / c.tractorRear -
                              semitrailerExtra / c.semitrailer;
    }
    return result;
}

inline double tractorOnlyEquivalentWheelbase(const Vehicle& p, const Stiffness& c) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    const double tractorWheelbase = p.a1 + p.b1;
    const double tractorGroup = c.tractorRear * p.tractorRearGroupRadius * p.tractorRearGroupRadius;
    return positive(c.tractorFront) && positive(c.tractorRear)
               ? tractorWheelbase +
                     tractorGroup * (1.0 / c.tractorFront + 1.0 / c.tractorRear) / tractorWheelbase
               : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace csi
```

### D.6 自测程序 `cornering_stiffness_identifier_test.cpp`

```cpp
// Self-contained test of cornering_stiffness_identifier.hpp (C++17 standard
// library only, docs/5 appendix D):
//  1. the (K27) matrices of the class against an independent build from the
//     formulas of docs/1 (K17)-(K27) with the group terms of docs/5 (S13b);
//  2. identification on data simulated from (K27) with sensor noise, offsets,
//     an accelerometer scale and lidar delays of 100-400 ms (arrival time only);
//  3. invalid input is reported in Result::ok / message, nothing is thrown.
// Exit code 0 when every check passes.
#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-52s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

// Gaussian noise from a fully specified engine and Box-Muller.
class Noise {
public:
    explicit Noise(std::uint64_t seed) : engine_(seed) {}
    double uniform() { return static_cast<double>(engine_() >> 11) * 0x1.0p-53; }
    double uniform(double lower, double upper) { return lower + (upper - lower) * uniform(); }
    double normal() {
        const double u1 = std::max(uniform(), 1.0e-300);
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::mt19937_64 engine_;
};

// (K27) straight from docs/1: M_e (K17), K_e (K18) with -C lambda^2 / U on the
// two yaw diagonals (docs/5 (S13b)), k_phi and G_e (K19), then (K24)-(K27).
csi::LinearModel docs1Model(const csi::Vehicle& v, const csi::Stiffness& c, double u) {
    const double l2 = v.a2 + v.b2;
    const double c1f = c.tractorFront;
    const double c1r = c.tractorRear;
    const double c2r = c.semitrailer;
    const double me[3][3] = {{v.m1 + v.m2, -v.m2 * v.d1, -v.m2 * v.a2},
                             {-v.m2 * v.d1, v.i1 + v.m2 * v.d1 * v.d1, v.m2 * v.d1 * v.a2},
                             {-v.m2 * v.a2, v.m2 * v.d1 * v.a2, v.i2 + v.m2 * v.a2 * v.a2}};
    const double coupling = (-v.a1 * c1f + v.b1 * c1r + v.d1 * c2r) / u;
    double ke[3][3] = {
        {-(c1f + c1r + c2r) / u, coupling - (v.m1 + v.m2) * u, l2 * c2r / u},
        {coupling, -(v.a1 * v.a1 * c1f + v.b1 * v.b1 * c1r + v.d1 * v.d1 * c2r) / u + v.m2 * v.d1 * u,
         -v.d1 * l2 * c2r / u},
        {l2 * c2r / u, -v.d1 * l2 * c2r / u + v.m2 * v.a2 * u, -l2 * l2 * c2r / u}};
    ke[1][1] -= c1r * v.tractorRearGroupRadius * v.tractorRearGroupRadius / u;
    ke[2][2] -= c2r * v.semitrailerGroupRadius * v.semitrailerGroupRadius / u;
    const double kphi[3] = {-c2r, v.d1 * c2r, l2 * c2r};
    const double ge[3] = {c1f, v.a1 * c1f, 0.0};
    // M_e^-1 by cofactors.
    const double det = me[0][0] * (me[1][1] * me[2][2] - me[1][2] * me[2][1]) -
                       me[0][1] * (me[1][0] * me[2][2] - me[1][2] * me[2][0]) +
                       me[0][2] * (me[1][0] * me[2][1] - me[1][1] * me[2][0]);
    double inv[3][3];
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const std::size_t r0 = (j + 1) % 3;
            const std::size_t r1 = (j + 2) % 3;
            const std::size_t c0 = (i + 1) % 3;
            const std::size_t c1 = (i + 2) % 3;
            inv[i][j] = (me[r0][c0] * me[r1][c1] - me[r0][c1] * me[r1][c0]) / det;
        }
    }
    csi::LinearModel out;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            for (std::size_t k = 0; k < 3; ++k) {
                out.a[i][j] += inv[i][k] * ke[k][j];
            }
        }
        for (std::size_t k = 0; k < 3; ++k) {
            out.a[i][3] += inv[i][k] * kphi[k];
            out.b[i] += inv[i][k] * ge[k];
        }
    }
    out.a[3] = {0.0, 1.0, -1.0, 0.0};
    return out;
}

void testModelAgainstDocs1() {
    std::printf("(K27) of the class against docs/1 (K17)-(K27) with (S13b)\n");
    csi::Vehicle v{8000.0, 25000.0, 1.5, 2.5, 2.2, 18000.0, 140000.0, 4.0, 3.0, 0.68, 1.0696};
    const csi::Stiffness c{224.9e3, 585.5e3, 724.1e3};
    double worst = 0.0;
    for (const double u : {5.0, 12.0, 20.0, 27.0}) {
        const auto mine = csi::CorneringStiffnessIdentifier::model(v, c, u);
        const auto reference = docs1Model(v, c, u);
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                const double scale = std::max(1.0, std::abs(reference.a[i][j]));
                worst = std::max(worst, std::abs(mine.a[i][j] - reference.a[i][j]) / scale);
            }
            const double scale = std::max(1.0, std::abs(reference.b[i]));
            worst = std::max(worst, std::abs(mine.b[i] - reference.b[i]) / scale);
        }
    }
    check(worst < 1.0e-10, "largest relative difference of A_p, B_p", worst, 1.0e-10);
    const auto loads = csi::CorneringStiffnessIdentifier::axleLoads(v);
    const double total = (v.m1 + v.m2) * csi::CorneringStiffnessIdentifier::kGravity;
    check(std::abs(loads[0] + loads[1] + loads[2] - total) < 1.0e-6 * total,
          "axle loads (S6) add up to the total weight", loads[0] + loads[1] + loads[2], total);
}

// ---- Data: (K27) integrated by RK4 at 2 ms, sampled like the real sensors.

struct Truth {
    csi::Vehicle vehicle{};
    csi::Stiffness stiffness{};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// Steady-state lateral acceleration per unit steering at speed u: U r / delta
// with A x + B delta = 0 solved by Gaussian elimination.
double lateralGain(const csi::LinearModel& m, double u) {
    double a[4][5];
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            a[i][j] = m.a[i][j];
        }
        a[i][4] = -m.b[i];
    }
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            pivot = std::abs(a[r][c]) > std::abs(a[pivot][c]) ? r : pivot;
        }
        for (std::size_t j = 0; j < 5; ++j) {
            std::swap(a[c][j], a[pivot][j]);
        }
        for (std::size_t r = 0; r < 4; ++r) {
            const double f = r == c ? 0.0 : a[r][c] / a[c][c];
            for (std::size_t j = 0; j < 5; ++j) {
                a[r][j] -= f * a[c][j];
            }
        }
    }
    const double yawRate = a[1][4] / a[1][1];
    return u * yawRate;
}

csi::Segment simulate(const Truth& truth, double speed, const std::vector<double>& steering,
                      double step, Noise& noise) {
    const auto m = docs1Model(truth.vehicle, truth.stiffness, speed);
    const auto derivative = [&](const std::array<double, 4>& x, double delta) {
        std::array<double, 4> dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        return dx;
    };
    csi::Segment segment;
    std::array<double, 4> x{};
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    const std::size_t perSample = 10;               // 50 Hz
    const std::size_t perScan = 50;                 // 10 Hz
    const std::size_t phase = static_cast<std::size_t>(noise.uniform() * perScan);
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * step;
        if (i % perSample == 0) {
            const auto dx = derivative(x, steering[i]);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            s.lateralAcceleration = truth.accelerometerScale * (dx[0] + speed * x[1]) +
                                    truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = speed + 0.02 * noise.normal();
            segment.samples.push_back(s);
        }
        if (i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        // RK4 with the steering interpolated linearly inside the step.
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const auto k1 = derivative(x, d0);
        std::array<double, 4> y{};
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * step * k1[j];
        const auto k2 = derivative(y, dm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * step * k2[j];
        const auto k3 = derivative(y, dm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + step * k3[j];
        const auto k4 = derivative(y, d1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += step / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = segment.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            segment.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(segment.lidar.begin(), segment.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return segment;
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Quasi-steady staircase, sine steer and pseudo-random steer at one speed,
// each starting with straight running (docs/5 section 7.1).
std::vector<std::vector<double>> manoeuvres(double gain, double step) {
    std::vector<std::vector<double>> out(3);
    auto& stairs = out[0];
    const auto hold = [&](double duration, double value) {
        for (int i = 0; i < static_cast<int>(std::lround(duration / step)); ++i) {
            stairs.push_back(value);
        }
    };
    const auto ramp = [&](double duration, double from, double to) {
        const int count = static_cast<int>(std::lround(duration / step));
        for (int i = 1; i <= count; ++i) {
            stairs.push_back(from + (to - from) * blend(static_cast<double>(i) / count));
        }
    };
    hold(3.0, 0.0);
    double level = 0.0;
    for (const double side : {1.0, -1.0}) {
        for (const double ay : {0.5, 1.0, 1.5}) {
            ramp(3.0, level, side * ay / gain);
            level = side * ay / gain;
            hold(4.0, level);
        }
        ramp(3.0, level, 0.0);
        level = 0.0;
        hold(3.0, 0.0);
    }
    auto& sine = out[1];
    const auto lead = static_cast<std::size_t>(std::lround(2.0 / step));
    sine.assign(lead, 0.0);
    const double active = 4.0 / 0.3;
    for (int i = 1; i <= static_cast<int>(std::lround(active / step)); ++i) {
        const double t = i * step;
        const double fade = std::min(blend(t / (0.5 / 0.3)), blend((active - t) / (0.5 / 0.3)));
        sine.push_back(1.5 / gain * fade * std::sin(2.0 * kPi * 0.3 * t));
    }
    sine.resize(sine.size() + static_cast<std::size_t>(std::lround(3.0 / step)), 0.0);
    auto& random = out[2];
    random.assign(lead, 0.0);
    Noise phases(31);
    std::vector<double> frequency(40);
    std::vector<double> phase(40);
    for (std::size_t k = 0; k < 40; ++k) {
        frequency[k] = 0.05 * std::pow(1.5 / 0.05, static_cast<double>(k) / 39.0);
        phase[k] = 2.0 * kPi * phases.uniform();
    }
    const double duration = 60.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> raw(count);
    double squares = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        double value = 0.0;
        for (std::size_t k = 0; k < 40; ++k) {
            value += std::cos(2.0 * kPi * frequency[k] * static_cast<double>(i) * step + phase[k]);
        }
        raw[i] = value;
        squares += value * value;
    }
    const double scale = 1.0 / gain / std::sqrt(squares / static_cast<double>(count));
    for (std::size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) * step;
        random.push_back(scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0)) * raw[i]);
    }
    random.resize(random.size() + static_cast<std::size_t>(std::lround(2.0 / step)), 0.0);
    return out;
}

void testIdentification() {
    std::printf("identification on (K27) data with noise, offsets and lidar delay\n");
    Truth truth;
    truth.vehicle = {8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    truth.stiffness = {224.9e3, 585.5e3, 724.1e3};
    const double step = 0.002;
    Noise noise(2026);
    std::vector<csi::Segment> segments;
    for (const double speed : {10.0, 15.0, 20.0}) {
        const double gain =
            lateralGain(docs1Model(truth.vehicle, truth.stiffness, speed), speed);
        for (const auto& steering : manoeuvres(gain, step)) {
            segments.push_back(simulate(truth, speed, steering, step, noise));
        }
    }
    csi::Config config;
    config.lidarDelayJitterStd = 0.3 / std::sqrt(12.0);
    const csi::CorneringStiffnessIdentifier identifier(truth.vehicle, config);
    const auto r = identifier.identify(segments);
    check(r.ok, "identification succeeded", r.ok ? 1.0 : 0.0, 1.0);
    const auto relative = [](double value, double reference) {
        return std::abs(value / reference - 1.0);
    };
    check(relative(r.stiffness.tractorFront, truth.stiffness.tractorFront) < 0.01,
          "C1f within 1 %", r.stiffness.tractorFront, truth.stiffness.tractorFront);
    check(relative(r.stiffness.tractorRear, truth.stiffness.tractorRear) < 0.01,
          "C1r within 1 %", r.stiffness.tractorRear, truth.stiffness.tractorRear);
    check(relative(r.stiffness.semitrailer, truth.stiffness.semitrailer) < 0.02,
          "C2r within 2 %", r.stiffness.semitrailer, truth.stiffness.semitrailer);
    check(r.lidarDelay == config.lidarDelay && r.lidarDelayStd == 0.0,
          "the known mean lidar delay is used", r.lidarDelay, config.lidarDelay);
    check(std::abs(r.steeringOffset - truth.steeringOffset) < 0.01 * kDeg,
          "steering offset from the lead-ins", r.steeringOffset, truth.steeringOffset);
    check(std::abs(r.yawRateBias - truth.yawRateBias) < 0.02 * kDeg,
          "gyro bias from the lead-ins", r.yawRateBias, truth.yawRateBias);
    check(std::abs(r.lidarOffset - truth.lidarOffset) < 0.15 * kDeg,
          "lidar offset from the lead-ins", r.lidarOffset, truth.lidarOffset);
    check(relative(r.accelerometerScale, truth.accelerometerScale) < 0.01,
          "accelerometer scale in closed form", r.accelerometerScale, truth.accelerometerScale);
    for (std::size_t c = 0; c < 3; ++c) {
        check(r.normalizedResidual[c] > 0.8 && r.normalizedResidual[c] < 1.25,
              "normalized residual near 1", r.normalizedResidual[c], 1.0);
        check(std::isfinite(r.relativeStd[c]) && r.relativeStd[c] > 0.0 && r.relativeStd[c] < 0.02,
              "Gauss-Newton 1 sigma available", r.relativeStd[c], 0.02);
    }
    check(r.segments.size() == segments.size(), "one diagnostics entry per segment",
          static_cast<double>(r.segments.size()), static_cast<double>(segments.size()));
    std::printf("  C = %.1f / %.1f / %.1f kN/rad, delay %.4f s, J %.3f, swarm %zu it, %zu LM steps, %zu evaluations\n",
                r.stiffness.tractorFront / 1e3, r.stiffness.tractorRear / 1e3,
                r.stiffness.semitrailer / 1e3, r.lidarDelay, r.cost, r.iterations,
                r.refinementSteps, r.evaluations);
}

void testInvalidInput() {
    std::printf("invalid input is reported, not thrown\n");
    const csi::Vehicle good{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 0.0};
    csi::Vehicle bad = good;
    bad.m1 = 0.0;
    const auto noSegments = csi::CorneringStiffnessIdentifier(good).identify({});
    check(!noSegments.ok && !noSegments.message.empty(), "no segments", 0.0, 0.0);
    csi::Segment segment;
    for (int i = 0; i < 300; ++i) {
        segment.samples.push_back({0.02 * i, 0.0, 0.0, 0.0, 15.0});
    }
    segment.lidar.push_back({5.9, 0.0});  // arrives after every lead-in
    const auto badVehicle = csi::CorneringStiffnessIdentifier(bad).identify({segment});
    check(!badVehicle.ok && badVehicle.message.find("m1") != std::string::npos,
          "non-positive mass", 0.0, 0.0);
    const auto noLeadIn = csi::CorneringStiffnessIdentifier(good).identify({segment});
    check(!noLeadIn.ok && noLeadIn.message.find("lead-in") != std::string::npos,
          "no lidar packet inside the lead-in", 0.0, 0.0);
}

}  // namespace

int main() {
    testModelAgainstDocs1();
    testInvalidInput();
    testIdentification();
    if (failures == 0) {
        std::printf("All standalone identifier checks passed.\n");
    } else {
        std::printf("%d standalone identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
```

---

## 附录 E 独立实现：PSO 周期批处理与混合在线辨识

本附录给出推荐的在线方案（第 9.10、9.11 节）的完整独立实现：PSO 周期批处理（库中的 `truck_model::PeriodicDirectIdentifier`）的头文件 `standalone/periodic_pso_identifier.hpp`
（命名空间 `csi`，类 `PeriodicPsoIdentifier`）与自测程序 `standalone/periodic_pso_identifier_test.cpp`；混合方案（PSO 优先、在线辨识器兜底，库中没有对应的类）的头文件
`standalone/online_hybrid_identifier.hpp`（类 `HybridOnlineIdentifier`）与自测程序 `standalone/online_hybrid_identifier_test.cpp`。PSO 批处理建立在附录 D 的
`cornering_stiffness_identifier.hpp` 之上，混合方案另含附录 F 的 `online_stiffness_identifier.hpp`；四个头文件（附录 D.5、E.5、E.7、F.5）放在同一目录即可编译，只依赖 C++17 标准库。
同步使用（`poll()`）时 PSO 批处理的发布与库一致；两个类都有把批处理（混合方案还有窗口求解）放到其他线程上的异步接口。

### E.1 范围与约定

- **包含（PSO 周期批处理，第 9.10 节）**：
  - 分段：每个采样检查最近 `direct.leadIn` 内是否直行：转角、横摆角速度、加速度计读数的标准差（除以样本数）不超过 `straightSteeringStd`、`straightYawRateStd`、
    `straightAccelerationStd`，平均横摆角速度与 `yawRateReference` 之差不超过 `straightYawRateLevel`，这段时间内每个采样车速 ≥ `minimumSpeed`；满足时以这段为引导段开一段。
    新采样车速 < `minimumSpeed` 或与上一采样相隔 ≥ 0.5 s 时在上一采样处结束该段（该采样不计入），段长（含引导段）达到 `segmentLength` 时也结束；段结束后立即重新检查直行，
    可以紧接着开下一段。短于 `minimumSegmentLength` 的段丢弃；保留的段附上到达时刻在段首、段末采样时刻之间的雷达帧，只保留最新的 `maximumSegments` 段。
  - 批处理：当前构型（装卸清空后）新攒够 `batchPeriod` 秒的段（段时长含引导段）、且保留段不少于 `minimumSegments` 时，在全部保留段上运行附录 D 的 `identify()`：
    带挂为三参数方案（第 6 章），不带挂为两参数方案（第 9.10.1 节）。
  - 结果门限：结果须同时满足 \(\rho_a\le\) `maximumAccelerometerResidual`（`direct.useAccelerometer` 为 true 时才检查）与每个被辨识刚度（不带挂 \(C_{1f},C_{1r}\)，带挂另有 \(C_{2r}\)）
    的 Gauss–Newton 相对 1σ（`Result::relativeStd`，(S34)）≤ `maximumRelativeStd`；NaN 不通过，门限为 +∞ 时不检查。通过的结果原样发布（不带挂时 \(C_{2r}\) 置 0），
    并记为该构型的批处理结果；未通过的不发布、不记忆，存入 `lastResult` 并计入 `gatedBatches`；`identify()` 失败（`ok` 为 false）时保留已发布的值，说明存入 `lastFailure`，
    计入 `failedBatches`。每取走一个批处理任务，待处理时长清零。
  - 构型切换：车辆回到名义半挂车，清空段、最近采样与雷达缓存，开始新一代，重新发布起点值：该构型上次发布的批处理结果的牵引车两轴按 (S40a) 的比例迁移到当前轴荷
    （只迁移数值，没有方差），没有时用轮胎数据先验（附录 B.1，(S6) 或 (S37a) 的轴荷）；半挂车总从先验起步。
  - 总质量估计：带挂时按 (S40b) 求 \(m_2\)、\(I_2\)；某根轴的静载荷相对已应用的轴荷变化 ≥ `loadChangeThreshold` 才应用，并把已发布的值按 (S40) 迁移到新轴荷、重新发布。
    同一次挂接内第一次应用不清空段；此后新 \(m_2\) 与已应用的 \(m_2\) 相差 ≥ `payloadResetThreshold` 才视为装卸，清空段并开始新一代。不带挂时忽略。
- **包含（混合方案，第 9.11 节）**：一个 `PeriodicPsoIdentifier` 与一个 `OnlineStiffnessIdentifier`（附录 F），全部输入同时送给两者；每个构型阶段（构造或上一次构型切换之后）内
  发布在线辨识器的更新，直到 PSO 批处理在本阶段发布第一个通过门限的批处理结果（交接），此后发布 PSO 批处理的更新；每个更新注明来源。PSO 掌管时在线辨识器照常运行，
  它的记忆保持最新。
- **不包含**：横坡模型与先验约束（PSO 批处理每批独立求解，第 9.10 节第 4 条）；PSO 批处理结果的跨上电记忆（只保存在内存中）；在线适配器。
- **依赖**：C++17 标准库（头文件不创建线程，`std::chrono::steady_clock` 只用于给批处理与窗口求解计时）。PSO 批处理用附录 D 的类型 `Config`、`Result`、`Segment`、`Sample`、
  `LidarPacket`、`Vehicle`、`VehicleConfiguration`、`Stiffness`、`StiffnessPriorConfig`、`Vec3`，函数 `CorneringStiffnessIdentifier::identify`、`axleLoads`、`vehicleError`，
  `buildStiffnessPrior`、`buildTractorOnlyPrior`、`priorSlipPerLateralAcceleration` 与常数 `kStiffnessGravity`；混合方案另用附录 F 的 `OnlineStiffnessIdentifier`、
  `OnlineIdentifierConfig`、`OnlineIdentifierMemory`、`OnlineWindowJob`、`OnlineWindowOutcome`。
- **单位与符号**：同附录 D.2：SI 单位，角度用弧度，左转为正；刚度 N/rad，轴荷 N，质量 kg。
- **时间基准**：采样时刻、雷达到达时刻与 `poll`、`publish` 的参数 `time` 用同一时钟 [s]。采样时刻必须严格递增：PSO 批处理与在线辨识器（附录 F.1）都拒收时刻不晚于
  上一个被接收采样的采样（重复或倒退）并计入各自的 `rejectedSamples`；在 PSO 批处理中这样的采样不结束正在收集的段，也不进入任何段。两者的上一个被接收采样时刻都在构型切换时保留，
  所以切换后不晚于切换前最后一个采样的采样同样被拒收。混合方案的两个成员因此接收同样的采样，送入前不必丢弃时刻重复的采样，但应监视 `rejectedSamples`（E.4 第 10 步）。
  PSO 批处理的 `takeJob()` 没有时间参数，`publish(time)` 只把 `time` 写进更新：
  它没有评估周期，有新值就发布。
- **不抛异常**：头文件中没有 `throw`、`try`、`catch`。构造时配置或车辆不可用时 `validationError()` 非空，此后所有调用都不起作用（不接收、不计数、不发布、不给任务）。
  可用时，PSO 批处理拒收非法输入并计数：`rejectedSamples`（非有限或时刻不晚于上一个被接收的采样）、`rejectedPackets`（非有限）、`rejectedMasses`（非有限、≤ 0，或新轴荷、迁移后的刚度不是有限正数）；
  混合方案把输入转发给两个成员，由它们各自拒收并计数。每个函数（包括 lambda）只在末尾返回一次。
- **与库一致**：PSO 批处理同步使用时每一步运算与 `PeriodicDirectIdentifier` 相同（批处理即附录 D 的两种模式，分别对应 `calibrateCorneringStiffnessDirect` 与
  `calibrateTractorStiffnessDirect`），核对见 E.3；有意的差别列在 E.2 末。混合方案在库中没有对应的类；研究工具 `online_switching.cpp` 中的 `PeriodicAndHybrid` 用两个库类
  按同一规则组合，第 9.10、9.11 节的结果来自它。

### E.2 接口

**PSO 批处理的类型**（`periodic_pso_identifier.hpp`）。

| 类型 | 内容 | 对应 |
|---|---|---|
| `PeriodicPsoConfig` | 配置，见下文；`validationError()` | 第 9.10 节 |
| `PeriodicPsoUpdate` | 一次发布：`time`（`poll`、`publish` 的参数）[s]、`configuration`、`stiffness`（不带挂 \(C_{2r}=0\)）、`fromBatch`（true：批处理结果或其按 (S40) 的迁移；false：本阶段还没有发布过批处理结果，为起点值或其按 (S40) 的迁移） | 第 9.10 节 |
| `PeriodicPsoStatus` | 状态，见下文 | — |
| `PeriodicPsoJob` | 批处理任务：`generation`、`sequence`（按取走的顺序为 1、2、…）、`configuration`、`vehicle`（含已应用的 \(m_2\)）、`loads`（该车辆在该构型下的轴荷 [N]）、`direct`、`segments`（全部保留段的副本） | — |
| `PeriodicPsoOutcome` | 批处理结果：`generation`、`sequence`、`configuration`、`loads`（任务的轴荷 [N]）、`result`（附录 D.2 的 `Result`）、`computeSeconds`（`runJob` 的耗时 [s]） | — |

**配置 `PeriodicPsoConfig`。** 默认值即第 9.10 节所列，与库的 `PeriodicDirectConfig` 相同（测试 `testStandaloneFoundationMatchesLibrary` 逐字段核对，含 `direct` 的全部字段）；
字段名除 `direct` 中展开的 PSO 参数（附录 D.2；库为 `direct.swarm.*`）外相同，库的 `direct` 另有独立实现没有的三个实验性开关（默认关闭）与 `swarm.absoluteStall`
（默认 true；独立实现总用绝对停滞判据）：

| 字段 | 默认 | 含义 |
|---|---|---|
| `direct` | `Config{}` | 批处理所用的附录 D 配置（第 7.4 节）：噪声标准差、IMU 杆臂与雷达时序按传感器填写 |
| `straightSteeringStd`、`straightYawRateStd`、`straightAccelerationStd` | 0.1°、0.25°/s、0.12 m/s² | 直行判据：最近 `direct.leadIn` 内三个通道标准差的上限（约为传感器噪声的 5、2.5、2.5 倍） |
| `straightYawRateLevel`、`yawRateReference` | 0.2°/s、0 rad/s | 平均横摆角速度与 `yawRateReference`（应填静止陀螺零偏）之差的上限 |
| `minimumSpeed` | 5 m/s | 段内采样的最低车速 |
| `segmentLength`、`minimumSegmentLength` | 60 s、10 s | 段长上限（含引导段）；更短的段丢弃；两者都须大于 `direct.leadIn` |
| `batchPeriod` | 120 s | 两次批处理之间新攒的段时长 |
| `minimumSegments`、`maximumSegments` | 3、20 | 批处理所需的最少保留段数；最多保留（最新的）段数 |
| `prior` | `StiffnessPriorConfig{}` | 起点值与载荷迁移所用的轮胎数据先验（附录 B.1、B.6） |
| `loadChangeThreshold` | 0.05 | 应用质量估计所需的轴荷相对变化 |
| `payloadResetThreshold` | 0.2 | 同一次挂接内视为装卸（清空段）的 \(m_2\) 相对变化 |
| `minimumSemitrailerMass`、`maximumSemitrailerMass` | 2000 kg、50000 kg | (S40b) 的截断 |
| `maximumAccelerometerResidual` | 1.2 | 结果门限：\(\rho_a\) 的上限（`direct.useAccelerometer` 为 true 时） |
| `maximumRelativeStd` | 0.013 | 结果门限：每个被辨识刚度的相对 1σ 的上限 |

`validationError()` 检查：`direct` 与 `prior` 各自的 `validationError()`；四个直行判据、`minimumSpeed`、两个段长、`batchPeriod` 与 `minimumSemitrailerMass` 为有限正数，
`yawRateReference` 有限；两个段长都大于 `direct.leadIn`；0 < `minimumSegments` ≤ `maximumSegments`；`loadChangeThreshold`、`payloadResetThreshold` 有限且非负；
`maximumSemitrailerMass` 有限且不小于 `minimumSemitrailerMass`；两个门限 > 0（+∞ 可以，NaN 不可以）。配置在构造时复制，之后不能修改。

**PSO 批处理的方法**（`PeriodicPsoIdentifier`）。

| 方法 | 内容 |
|---|---|
| `PeriodicPsoIdentifier(vehicle, configuration, config)` | `vehicle`：牵引车与名义半挂车，收到质量估计之前使用。配置可用、带挂的 `vehicleError` 为空、(S6) 轴荷为正、两种先验可算（两种构型都必须可算），否则 `validationError()` 非空。可用时下一次 `publish` 发布起点值（先验）。`config` 缺省为默认配置 |
| `validationError()` | 空串表示可用；非空时其余调用都不起作用 |
| `setConfiguration(configuration)` | 构型改变时按 E.1 重新起步（车辆回到名义半挂车，清空段与缓存，`generation` 加 1，下一次 `publish` 发布起点值）；构型不变时不起作用 |
| `setTotalMass(totalMass)` | 总质量估计 [kg]，规则见 E.1。非有限或 ≤ 0（两种构型下都计数）、新轴荷不是有限正数、或迁移后的刚度不是有限正数时拒收；不带挂时有效的估计被忽略（不计数）。只送本次挂接之后的估计 |
| `addSample(sample)` | 非有限或时刻不晚于上一个被接收的采样（构型切换后也比较）时拒收；分段见 E.1 |
| `addLidar(packet)` | 非有限时拒收；不带挂时忽略 |
| `poll(time)` | 一次调用完成 `takeJob()`、`runJob`、`handBack`、`publish(time)`，即库的 `poll`：批处理在调用内同步运行 |
| `takeJob()`、`runJob(job)`（静态）、`handBack(outcome)`、`publish(time)` | 异步批处理，见下文 |
| `status()` | 状态，见下文 |
| `vehicle()` | 当前车辆：名义牵引车与已应用的 \(m_2\)、\(I_2\)（不带挂时为 0），与发布的刚度一起交给 MPC。对应库的 `parameters()`（`csi::Vehicle` 没有刚度字段） |

**状态 `PeriodicPsoStatus`。** `configuration`；`semitrailerMass`（已应用的 \(m_2\)，不带挂为 0）[kg]；已发布的 `stiffness` 与 `fromBatch`；`storedSegments`（保留段数）、
`pendingSeconds`（上次取任务、构型切换或装卸以来新攒的段时长）[s]；`collectedSegments`、`collectedSeconds`（构造或上一次构型切换以来保留下来的段数与时长 [s]）；计数 `batches`（发布的批处理结果）、
`failedBatches`（没有结果）、`gatedBatches`（未通过门限）、`discardedBatches`（交回时被丢弃）；`batchComputeSeconds`（交回的全部结果的耗时之和，含被丢弃的）[s] 与
`lastBatchComputeSeconds` [s]；`lastResult`（最近一个有结果的批，发布或被挡下的，含 `normalizedResidual` 与 `relativeStd`，供诊断门限）；`lastFailure`（最近一个失败批的说明）；
`generation`（代次）；拒收计数 `rejectedSamples`、`rejectedPackets`、`rejectedMasses`。

**异步批处理。** 一次批处理要几秒（本机 2–19 s，随保留段数增加），不能在控制周期内完成。`poll(time)` 在调用内完成它；异步使用时分四步：

1. `takeJob()`：待处理时长 ≥ `batchPeriod` 且保留段 ≥ `minimumSegments` 时返回一个自包含的任务（全部保留段的副本、当前车辆与轴荷、`direct`、代次与序号），待处理时长清零；
   否则返回空。
2. `runJob(job)`：静态函数，只读参数：以任务的车辆、构型与 `direct` 构造附录 D 的 `CorneringStiffnessIdentifier`，调用 `identify(job.segments)`，返回 `PeriodicPsoOutcome`。
3. `handBack(outcome)`：结果的代次与当前不同，或序号不大于已交回的最新序号（比已交回的结果更早取走）时丢弃，`discardedBatches` 加 1；否则按 E.1 处理失败、未通过门限
   或通过的结果。门限在迁移之前检查；通过的结果若带挂、且当前轴荷相对任务的轴荷变化 ≥ `loadChangeThreshold`（批处理期间应用了质量估计），先按 (S40) 迁移到当前轴荷，
   再发布并记忆。每个交回的结果（含被丢弃的）都计入耗时。
4. `publish(time)`：有新值时返回 `PeriodicPsoUpdate`：构造或构型切换后的起点值、每个发布的批处理结果、每个被应用的质量估计各一次；否则返回空。

代次 `generation` 在构型切换与装卸（清空段）时加 1，进行中的任务的结果随之作废。几个任务可以同时进行（例如上一个还没算完下一个就到期）：按取走的顺序交回时都被采用，
反序交回时较早取走的被丢弃。取走后不交回的任务不发布；它的段仍在保留段中，下一个任务要再攒 `batchPeriod` 才到期。

**PSO 批处理在一个控制周期内的调用顺序：**

```text
setConfiguration(c); setTotalMass(m); addSample(sample); addLidar(packet) ...   先送入本周期的输入，构型在最前
if (auto job = takeJob())          把 *job 交给后台线程，在那里 outcome = runJob(*job)
if (后台已算完一个 outcome)          handBack(outcome)
if (auto update = publish(now))    使用 update->stiffness 与 vehicle()
```

`setConfiguration` 必须在本周期的 `addSample`、`addLidar` 之前：构型改变时清空段、最近采样与雷达缓存，放在后面会丢掉本周期的采样（挂接时本周期的雷达帧也已按不带挂被忽略）。
`publish` 只发布已有的新值，与 `takeJob` 的先后不影响结果。结果在所属周期的 `publish(now)` 之前交回时，发布与 `poll(now)` 逐位相同；晚交回的结果在代次不变时照样采用，
由交回后的下一次 `publish` 发布。

**与库的有意差别（PSO 批处理）。**

1. 不抛异常：库在构造时配置非法、惯量非正或 (S6) 轴荷不可算，`setTotalMass` 收到非有限或非正值，`addSample` 时间倒退时抛 `std::invalid_argument`；这里由 `validationError()`
   报告，或拒收并计数。构造时另检查带挂的 `vehicleError` 与两种先验（库不检查）。
2. 输入检查更严：非有限的采样被拒收（库照收）；时刻不晚于上一个被接收采样的采样被拒收并计数，构型切换后也一样（库只对早于最近缓存采样的采样抛异常：时刻重复的采样照收，
   会结束正在收集的段，还可能进入下一段的引导段，使含该段的批失败；切换时缓存清空，切换后更早的采样也照收）；非有限的雷达帧计入 `rejectedPackets`（库静默忽略）；
   新轴荷或迁移后的刚度不是有限正数的质量估计被拒收（库不检查）。
3. 批处理用附录 D 的 `identify()`，失败由 `Result::ok`、`message` 给出并存入 `lastFailure`；库调用 `calibrateCorneringStiffnessDirect`、`calibrateTractorStiffnessDirect`，
   失败为异常，并且带挂时因检查 `Parameters::validationError()` 要求名义车辆带正的 `c1f`、`c1r`、`c2r`、`vx` 占位值（第 9.10 节）；`csi::Vehicle` 没有这些字段，不需要。
4. 异步接口、代次与 `discardedBatches`；通过门限的结果迁移到批处理期间已变的轴荷（同步使用时轴荷不会在批处理期间变化，不迁移）。
5. 新增的状态字段 `discardedBatches`、`lastFailure`、`generation` 与三个拒收计数；`vehicle()` 代替 `parameters()`；`Sample` 的字段顺序与库的 `LateralSample` 不同，轴荷用 `Vec3`（附录 D.2）。

**混合方案**（`online_hybrid_identifier.hpp`）。

| 类型或方法 | 内容 |
|---|---|
| `HybridSource` | `identifier`、`pso`：更新的来源 |
| `HybridConfig` | `pso`（`PeriodicPsoConfig`，默认见上文）、`identifier`（`OnlineIdentifierConfig`，默认见表 9-1 与附录 F.2）；`validationError()`：两个成员配置的错误（分别以 "pso: "、"identifier: " 开头），以及两者的 (S40b) 规则是否相同：`minimumSemitrailerMass`、`maximumSemitrailerMass`、`loadChangeThreshold` 必须相等，使两者应用同样的 \(m_2\) |
| `HybridUpdate` | `time` [s]、`configuration`、`stiffness`（不带挂 \(C_{2r}=0\)）、`source`、`handover`（本阶段 PSO 批处理的第一次发布，即交接） |
| `HybridStatus` | `configuration`；`source`（本阶段的掌管者，阶段开始时为 `identifier`）；`stiffness`（最近一次发布）；`handoverTime`（本阶段交接的时刻 [s]，交接前为 NaN）；计数 `publications`、`psoPublications`、`identifierPublications`、`configurationChanges` |
| `HybridOnlineIdentifier(vehicle, configuration, config, memory)` | 以同一 `vehicle` 与 `configuration` 构造两个成员，`memory` 交给在线辨识器；`config`、`memory` 缺省为默认配置与空记忆。`validationError()` 为两个成员的错误（带前缀）加上 (S40b) 规则的一致性检查 |
| `setConfiguration`、`setTotalMass`、`addSample`、`addLidar` | 转发给两个成员；构型改变时开始新阶段：掌管者回到在线辨识器，`handoverTime` 为 NaN，`configurationChanges` 加 1 |
| `poll(time)` | 依次 `takeBatchJob`、`runBatchJob`、`handBackBatch`，`takeWindowJob(time)`、`runWindowJob`、`handBackWindow`，再 `publish(time)` |
| `takeBatchJob()`、`runBatchJob(job)`（静态）、`handBackBatch(outcome)` | PSO 成员的 `takeJob`、`runJob`、`handBack` |
| `takeWindowJob(time)`、`runWindowJob(job)`（静态）、`handBackWindow(outcome)` | 在线辨识器的 `takeJob(time)`、`runJob`、`handBack`（附录 F.2）；`takeWindowJob(time)` 必须在同一周期的 `publish(time)` 之前调用 |
| `publish(time)` | 两个成员都 `publish(time)`；掌管者是在线辨识器、而 PSO 成员这次发布的是批处理结果（`fromBatch` 为 true）时交接：掌管者改为 PSO，记下 `handoverTime`。然后传出掌管者这次的发布（交接那次带 `handover`），另一个成员的发布被丢弃；有发布时返回 `HybridUpdate` |
| `status()`、`vehicle()` | 状态；掌管者的当前车辆（已应用的 \(m_2\)、\(I_2\)，不带挂为 0），与发布的刚度一起交给 MPC |
| `memory()`、`importMemory(memory)` | 在线辨识器的记忆与导入（附录 F.2）：下电前保存，上电时传给构造函数或 `importMemory()`；PSO 成员没有可保存的记忆 |
| `pso()`、`identifier()` | 两个成员的只读引用：门限诊断（`pso().status()` 的 `lastResult`、`gatedBatches`）、窗口统计、拒收计数 |

交接只看 PSO 成员是否发布了批处理结果，而它只发布通过门限的结果；一个阶段内掌管者只会从在线辨识器换成 PSO，不会换回：交接后的批即使被挡下，发布的仍是 PSO 成员上一次的结果
（及其按 (S40) 随质量估计的迁移）。PSO 成员在交接前发布的起点值、在线辨识器在交接后的更新都不传出。

**线程约定**（两个类相同，同附录 F.2）。一个辨识器只属于一个线程（控制任务），它的成员函数不得并发调用。`runJob`、`runBatchJob`、`runWindowJob` 是静态函数，只读它们的参数，
可以在任何线程上运行，也可以几个同时运行，其间控制任务照常调用辨识器；任务与结果在线程之间的传递由调用方自己同步（例如互斥量保护的队列）。

**混合方案在一个控制周期内的调用顺序：**

```text
setConfiguration(c); setTotalMass(m); addSample(sample); addLidar(packet) ...   先送入本周期的输入，构型在最前
if (auto job = takeBatchJob())          交给批处理线程：outcome = runBatchJob(*job)（数秒）
if (auto job = takeWindowJob(now))      交给窗口线程：outcome = runWindowJob(*job)（数十毫秒）
后台已算完的结果                          handBackBatch(outcome)、handBackWindow(outcome)
if (auto update = publish(now))         使用 update->stiffness 与 vehicle()；update->source 为来源
```

`setConfiguration` 同样必须在本周期的 `addSample`、`addLidar` 之前：构型改变时两个成员都清空各自收集的数据（PSO 批处理见上文，在线辨识器清空回归与窗口缓存）。
两个任务都在所属周期的 `publish(now)` 之前交回时，发布与 `poll(now)` 逐位相同。批处理的耗时是窗口求解的数百倍，两者各用一个后台线程，窗口任务不要排在批处理后面
（窗口结果最好在 `publishPeriod` 内交回，附录 F.4 第 8 步）。

### E.3 验证

**PSO 批处理自测**（`periodic_pso_identifier_test.cpp`，只用标准库，含 `<thread>`）。真值是线性模型：不带挂用 (S37b)（测试中按第 9.2 节的式子独立写出）、带挂用 (K27)，
加上横坡场 \(g_{\rm b}\) 后以 2 ms 步长 RK4 积分，转角取在横坡上保持目标曲率的稳态值；真值刚度取第 9.2 节表中不带挂与名义 18 t 的值（224.9 / 194.7 kN/rad 与
224.9 / 585.5 / 724.1 kN/rad）。车辆为第 3.2 节的算例（\(m_1=8\) t，名义 \(m_2=18\) t，\(\lambda_{2r}=1.0696\) m）。传感器同附录 F.3：20 Hz；转角零偏 0.12°、噪声 0.02°；
陀螺零偏 0.15°/s、噪声 0.1°/s；加速度计读比力（横坡是重力，不被感受），比例 1.0589、零偏 0.04 m/s²、噪声 0.05 m/s²；车速噪声 0.02 m/s；雷达 10 Hz，零偏 0.3°、噪声 0.5°，
时延在 100–400 ms 均匀分布，只记到达时刻。路线由若干块组成：6 s 直行（车速换成该块的 14–22 m/s）加 30 s 机动（伪随机、正弦、准稳态台阶轮换）。平路三个阶段依次为
不带挂（8 块）、挂 18 t（12 块；总质量估计在挂接 30 s 后每秒一次，初值偏高 10%，以 40 s 时间常数收敛到真值）、不带挂（5 块），阶段之间隔 60 s；另有一段有横坡的不带挂行驶
（6 块：直道 ±2% 的路拱每块换边，弯道另加与侧向加速度成比例的超高，1.4 m/s² 时 2.5%）。为缩短运行时间，配置为默认值改 `segmentLength` 40 s、`batchPeriod` 100 s、
`maximumSegments` 10，PSO 12 粒子 × 40 代（停滞 10 代）、精修 6 步，`yawRateReference` 取真值陀螺零偏。

46 项检查分五组：

1. **公共基础**（3 项）：头文件的 (S37b) 与独立写出的式子在 4 个车速下逐元素一致（相对差 < \(10^{-12}\)，\(\lambda_{1r}=0.66\) m）；(S37a) 轴荷之和为 \(m_1g\)；
   不带挂先验 \(K_{\rm us}+\ell=D_{1f}\)、没有 \(K_{\rm ar}\)。
2. **非法输入**（11 项）：非有限或更早的采样（3 个）、非有限的雷达帧、非有限或非正的质量（3 个）被拒收并计数，此后不发布；不带挂阶段第一段直行中 4 s 处的采样送入两次，
   两次构型切换（挂接再摘挂）后又送入一个比最后一个被接收采样早 1 s 的采样，两者都被拒收并计数（2 个），切换前发布 2 批、切换后 1 批，没有失败的批（`failedBatches` 为 0；
   重复的采样若被接收，会进入下一段的引导段，使含该段的批都失败）；非法配置（`minimumSegments` 为 0）、\(m_2\) 为 NaN、
   胎数为 0 由 `validationError()` 报告，此时不发布、不给任务、不计数；不带挂时离线类不用半挂车字段与雷达帧（\(m_2\) 为 NaN、\(d_1<0\)、雷达帧为 NaN 仍可辨识），没有段时报告；
   没有异常抛出（这一组包在 try/catch 中检验）。
3. **场景**（21 项，同步 `poll()`）：首个起点值为不带挂先验；不带挂检测到 6 个直行起始段、发布 2 批，各段引导段均值与共同零偏之差不到容差（0.05°、0.1°/s）的 0.32 倍，
   \(C_{1f},C_{1r}\) 误差 +0.5%、+0.6%（判据 3%），加速度计比例 1.0579（真值 1.0589），没有 \(C_{2r}\)、时延、雷达与 \(K_{\rm ar}\)；挂接从带挂先验起步；带挂的前 2 批因 1σ
   被挡下、第 3 批发布（\(C_{2r}\) 的 1σ 为 1.24% ≤ 1.3%，三刚度误差 +0.4%、+2.6%、+4.0%，判据 8%），雷达残差约为 1，应用的 \(m_2\) 为 18552 kg（真值 18000 kg，判据 5%）；
   摘挂按不带挂的批处理结果重启（相对差 \(10^{-12}\) 以内），不带挂时质量估计被忽略，再次不带挂的批误差 < 3%；重新挂接时牵引车两轴按 (S40a) 从带挂结果迁移、\(C_{2r}\) 取先验；
   批处理在工作线程上运行、在所属周期内交回时，全部 11 次发布与 `poll()` 逐位相同。
4. **门限**（5 项）：有横坡时每批都被挡下（最近一批 \(\rho_a=2.87\)，两个 1σ 在门限内），发布值停在先验；被挡下的结果不被记忆（切换回来仍从先验起步）；关闭 \(\rho_a\) 门限时同样的批
   全部发布，刚度偏 4.4%（判据：> 3%）；门限 ≤ 0 或为 NaN 时 `validationError()` 报告，+∞ 可用。
5. **异步交回**（6 项）：结果交回之前构型切换、装卸（总质量 +50%，清空段）时各丢弃 1 个结果；带挂第一批（3 段）在默认门限下被挡下（\(C_{2r}\) 的 1σ 为 2.3%），什么都不发布，
   门限关闭时同一结果按 (S40) 迁移到批处理期间应用的质量估计（+10%，不清空段）的轴荷（相对差 \(10^{-12}\) 以内）；两个任务反序交回时较早取走的被丢弃；没有雷达帧的带挂数据上
   每批都失败（说明含 "lidar"），保留已发布的值。

全部通过时输出 "All periodic PSO identifier checks passed." 并返回 0，本机（GCC 13.2，`-O3`）约 10 s。本仓库把它注册为 CTest 目标 `truck_standalone_pso_tests`：
只编译自测程序（及它包含的两个头文件），除线程库外不链接任何库。

**混合方案自测**（`online_hybrid_identifier_test.cpp`）。真值（不带挂的 (S37b) 取自头文件的 `tractorModel`）、传感器、路线与平路三个阶段同上（噪声种子不同），
有横坡的不带挂行驶为 8 块；PSO 成员的配置同上，
在线辨识器为默认值加静止陀螺零偏（`gradient.yawRateBias`、`prediction.initialOffsets[1]` 取真值，`prediction.yawRateBiasStd` 为 0.02°/s）。17 项检查分三组：

1. **非法输入**（5 项）：两个成员各自拒收并计数（采样 2 个、雷达帧 1 个、质量 1 个），之后不发布；两个成员的 (S40b) 规则不同（`loadChangeThreshold` 0.1 对 0.05）时
   `validationError()` 报告，此时不接收、不发布、不给任务；成员的错误带 "pso: "、"identifier: " 前缀；\(m_1=0\) 由 `validationError()` 报告；没有异常抛出。
2. **平路**（10 项）：从在线辨识器的先验起步；每个阶段先发布在线辨识器的更新，第一个通过门限的批之后只发布 PSO 的（恰好一次交接，交接的发布等于该批结果，`handoverTime` 等于其时刻），
   交接分别在阶段开始后 116、404、116 s；PSO 掌管时在线辨识器继续求解窗口（第一阶段 8 次）；挂接时回到在线辨识器（\(C_{2r}\) 为带挂先验）；带挂的前 2 批被挡下，第 3 批通过并交接
   （\(C_{2r}\) 误差 +4.2%，判据 8%）；再次不带挂时先回到在线辨识器、再交接（批的 \(C_{1r}\) 误差 < 3%）；在线辨识器记住两种构型；两个任务都在工作线程上计算、在所属周期内交回时，
   全部 33 次发布与 `poll()` 逐位相同；以 `memory()` 构造或 `importMemory()` 后的混合方案与以同一记忆构造的在线辨识器首次发布相同，与没有记忆的不同。
3. **有横坡**（2 项）：全部 8 次发布来自在线辨识器、没有交接；PSO 的批全部被挡下、没有发布的批（最近一批的 \(\rho_a\) 为 2.89）。

全部通过时输出 "All hybrid identifier checks passed." 并返回 0，本机约 10 s。CTest 目标 `truck_standalone_hybrid_tests`：只编译自测程序（及它包含的四个头文件），除线程库外不链接任何库。

**与库的等价**（本仓库 `truck_stiffness_tests` 中的 `testStandalonePeriodicMatchesLibrary`，需要库与第 10 章的真值车）。完整真值车、量产传感器，三个阶段依次为不带挂、挂 18 t、
不带挂，每阶段 5 个试验场工况（准稳态台阶、伪随机、正弦）；带挂阶段从 30 s 起每秒一次总质量估计，100 s 起改为 1.3 倍（装卸，清空段）；最后再挂接一次。为缩短时间取
`segmentLength` 30 s、`minimumSegmentLength` 8 s、`batchPeriod` 50 s、`minimumSegments` 2、`maximumSegments` 5，PSO 8 粒子 × 15 代、精修 3 步。同一输入同时送入库与经 `poll()` 的
独立实现，比较每个周期的发布（有无、时刻、构型、`fromBatch`；三刚度相对差 ≤ \(10^{-9}\)）与每个阶段末的状态（各计数、段数与时长、待处理时长、\(m_2\)、`fromBatch` 相同；
最近结果的 \(C_{1r}\) 与 \(\rho_a\) ≤ \(10^{-9}\)，\(C_{1r}\) 的 1σ ≤ \(10^{-6}\)）。默认门限下这些大幅机动的批全部被挡下（完整真值上 \(\rho_a\) 为 1.20–1.40；两段时 \(C_{2r}\) 的 1σ
超过 3%），所以以放宽的门限（\(\rho_a\le1.27\)、1σ ≤ 3.4%）再比较一遍。测试要求覆盖：两遍都有 4 次换代（3 次构型切换、1 次装卸）；默认门限下没有发布的批、每个阶段都有被挡下的批；
放宽时每个阶段都有发布的批、至少一批被挡下，起点值与质量迁移的发布多于 4 次；没有失败的批。默认配置相同由 `testStandaloneFoundationMatchesLibrary` 检查。
在线辨识器的等价见附录 F.3；混合方案没有库类可比，它的规则与研究工具的 `PeriodicAndHybrid` 相同。

**编译警告。** CMake 以 `-Wall -Wextra -Wpedantic`（MSVC 为 `/W4 /permissive-`）编译两个自测目标。本机 GCC 13.2 另加 -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast
-Wuseless-cast -Wdouble-promotion -Wnull-dereference -Wduplicated-cond -Wlogical-op -Wcast-qual -Wformat=2 -Wmissing-declarations 等选项（`-O2`）编译两个自测程序，没有警告；
两个头文件也能以 -fno-exceptions -fno-rtti 编译（自测程序用 try/catch，需要异常）。本机只用 GCC 验证过。

**单出口。** 逐个检查了两个头文件与两个自测程序中的 `return`：每个都是其函数或 lambda 体的最后一条语句（单行 lambda 的 `{ return ...; }` 也是）；头文件中没有 `throw`、`try`、`catch`。

### E.4 迁移到其他工程

1. **拷贝与自测。** 把 `cornering_stiffness_identifier.hpp`（附录 D.5）、`periodic_pso_identifier.hpp`（E.5）、`online_stiffness_identifier.hpp`（附录 F.5）与
   `online_hybrid_identifier.hpp`（E.7）放在同一目录（它们以 `#include "…"` 互相引用），连同 E.6、E.8 的自测程序拷入目标工程，以 C++17 编译并运行，例如
   g++ -std=c++17 -O2 -pthread periodic_pso_identifier_test.cpp 与 g++ -std=c++17 -O2 -pthread online_hybrid_identifier_test.cpp（MSVC 的命令行为
   cl /std:c++17 /O2 /EHsc periodic_pso_identifier_test.cpp），应分别输出 "All periodic PSO identifier checks passed." 与 "All hybrid identifier checks passed." 并返回 0；
   附录 D、F 的自测按附录 D.4、F.4 第 1 步。结果只在同一工具链内逐位可复现（第 6.6 节），判据留有余量。只用 PSO 批处理时不需要附录 F 的头文件。
2. **车辆与配置。** `Vehicle` 同附录 F.4 第 2 步（两种构型都必须可算）。`direct` 按传感器规格填噪声标准差、IMU 杆臂、雷达平均时延与抖动（附录 D.4 第 4 步）；`prior` 填轮胎数据
   （附录 B.1.4、B.6）。混合方案的 `identifier` 按附录 F.4 第 3 步填写；两个成员的 `minimumSemitrailerMass`、`maximumSemitrailerMass`、`loadChangeThreshold` 保持相同，
   否则 `validationError()` 非空。PSO 批处理每批自己估计零偏与加速度计比例、零偏，离线标定（附录 D）的 \(\hat c_a,\hat b_a\) 只交给在线辨识器（附录 F.4 第 3 步）。
   构造后检查 `validationError()` 为空。
3. **静止陀螺零偏。** `yawRateReference` 填静止陀螺零偏（每次上电在第一次持续 ≥ 30 s 的停车中取横摆角速度均值，附录 B.2.6；做不到时用上次保存的值）：直行判据要求平均横摆角速度
   与它相差不超过 0.2°/s，零偏超过 0.2°/s 而它取 0 时永远开不了段。它在构造时固定；混合方案中同一零偏还填入在线辨识器的 `gradient.yawRateBias`、`prediction.initialOffsets[1]`
   （附录 F.4 第 4 步）。批处理本身的陀螺零偏仍取引导段均值（`direct.estimateYawRateBias` 默认 true）。
4. **批处理放到控制任务之外。** 控制任务每个周期按 E.2 的顺序调用；`runBatchJob`（只用 PSO 批处理时为 `runJob`）与 `runWindowJob` 在低优先级的后台线程上运行，各用一个线程。
   批处理在本机（PC，20 Hz 数据）每次 2–19 s，耗时大致与保留段的采样总数成正比（每次评估 \(\mathcal J\) 都要开环仿真全部保留段）；目标机上的耗时由 `lastBatchComputeSeconds`
   给出（混合方案经 `pso().status()` 读取）；每攒够 `batchPeriod`（120 s）的新段至多到期一个。耗时接近 `batchPeriod` 时任务会排队、发布滞后：丢弃队列中尚未开始的任务
   （每个任务都含全部保留段，留下最新的一个即可；取走后不交回的任务不发布，状态不变，E.2），或减小 `maximumSegments`（每批数据变少、1σ 变大），
   或把输入抽稀到 20 Hz（采样率与 1σ 门限见第 5 步）。`takeBatchJob` 在控制任务中复制全部保留段（20 段 × 60 s、20 Hz 采样与 10 Hz 雷达时约 1.2 MB），
   `addSample`、`addLidar`、`takeBatchJob` 与后台的 `runBatchJob` 都在堆上分配（`std::deque`、`std::vector`），
   实时性要求高时应预留内存或换成固定容量的容器；目标平台须提供 `std::chrono::steady_clock`。`discardedBatches` 正常只在构型切换与装卸附近增加。
5. **门限整定（目标车上）。** 默认门限是在第 9.10 节的仿真场景上（20 Hz 数据）按逐批结果选的，换车、换传感器或换路线时要重新整定：PSO 批处理不建模横坡，
   门限不合适时 PSO 可能永远不交接，混合方案退化为在线辨识器。回放时被挡下的批的 \(\rho\) 与 1σ 在 `lastResult` 中，次数在 `gatedBatches` 中（混合方案经 `pso().status()` 读取）。
   - \(\rho_a\) 门限：在平路（横坡可以忽略的场地或路段）上采集若干批，取这些平路批 \(\rho_a\) 的最大值（不论是否通过 1σ 门限）再加约 10% 的余量。仿真中平路批为 1.04–1.09，
     有横坡的批为 2.1–3.5，分得很开；但模型误差大的工况 \(\rho_a\) 本身就高（第 8.1 节试验场数据上为 1.34–1.40，表 8-2），所以门限要按目标车实际的平路分布定，不能照搬 1.2。
   - 1σ 门限：(S34) 的 1σ 与噪声标准差成正比、约与数据量的平方根成反比。仿真中平路带挂批的 \(C_{2r}\) 的 1σ 从 3 段的 2.3%–2.5% 降到 15 段的 0.8%–0.9%，
     被 1σ 门限挡下的为 1.37%–2.50%，通过的为 0.77%–1.24%（20 Hz）。噪声规格不同时按比例缩放门限；采样率 \(f\) 不是 20 Hz 时（每个采样的噪声标准差不变），
     Gauss–Newton 1σ 约按 \(\sqrt{20\ \mathrm{Hz}/f}\) 缩放（雷达帧率不变，\(C_{2r}\) 的 1σ 缩小得少些），门限相应缩放，或把输入抽稀到 20 Hz。再用平路回放确认：
     通过的批与更长数据上的结果相差不超过所需精度。
   - 一个阶段内交接之后，被挡下的批不会把发布换回在线辨识器（E.2）：横坡与平路交替的路线上，交接后的发布值停在最近一次通过门限的结果。
   - 仿真只比较了全程有横坡与全程平路两种路线。实车上一批的保留段（最多 20 段，约 20 min）可能平路与横坡混杂；\(\rho_a\) 是全部保留段上的均方根，
     少数横坡段可以使一批结果有偏而仍通过门限。回放时检查通过门限的批的逐段残差 `lastResult.segments[s].normalizedResidual[2]`（附录 D.2 的 `SegmentDiagnostics`），
     并在已知有横坡的路段上确认这一偏差。
6. **总质量估计。** 同附录 F.4 第 6 步：只送已收敛的、本次挂接之后的估计，混合方案把它同时交给两个成员。PSO 批处理在同一次挂接内第一次应用质量估计时不清空段，此后 \(m_2\)
   一次变化 ≥ 20%（`payloadResetThreshold`）才视为装卸并清空段；每次都不足 20% 的逐步变化永远不清空段，批处理会混用装卸前后的数据，所以装卸后的估计应一步给到新值。
   用 `semitrailerMass`、`generation` 与 `rejectedMasses` 监视。
7. **跨上电。** PSO 批处理的结果只保存在内存中，下电即失：上电后两种构型都从先验起步，直到攒够数据。在线辨识器的记忆可跨上电：下电前保存 `memory()`，上电时传给构造函数
   或 `importMemory()`（格式与校验见附录 F.2、F.4 第 7 步）。所以混合方案上电后的头几分钟由带记忆的在线辨识器给出估计。
8. **使用发布值。** `publish`（或 `poll`）返回值非空时，用 `update->stiffness` 与 `vehicle()` 按构型重建 (K27) 或 (S37b) 及其下游模型（不带挂时 \(C_{2r}\)、\(m_2\)、\(I_2\) 为 0）：
   MPC 必须使用同一组参数（第 9.7 节）。PSO 批处理的结果原样发布、没有步长限幅，交接时（`handover` 为 true）发布值从在线辨识器的估计跳到批处理结果；需要平滑时由下游限幅。
9. **接入示例**（示例中的 batchWorker、windowWorker 代表调用方的后台线程及其互斥量保护的任务与结果队列）：

```cpp
#include "online_hybrid_identifier.hpp"

#include <cmath>

constexpr double kDeg = 0.017453292519943295;
csi::HybridConfig config;
config.pso.yawRateReference = standstillGyroBias;               // 静止标定（附录 E.4 第 3 步），构造后不能再改
config.pso.direct.yawRateNoiseStd = 0.1 * kDeg;                 // 量测噪声：按实际传感器填写
config.pso.direct.accelerationNoiseStd = 0.05;
config.pso.direct.lidarNoiseStd = 0.5 * kDeg;
config.pso.direct.lidarDelay = 0.25;                            // 雷达规格的平均时延
config.pso.direct.lidarDelayJitterStd = (0.4 - 0.1) / std::sqrt(12.0);  // (S28)
config.identifier.gradient.yawRateBias = standstillGyroBias;    // 在线辨识器的其余字段同第 9.8 节的示例
config.identifier.prediction.initialOffsets[1] = standstillGyroBias;
config.identifier.prediction.yawRateBiasStd = 0.02 * kDeg;
config.identifier.lidarDelay = 0.25;

csi::HybridOnlineIdentifier hybrid(
    vehicle,                                    // 牵引车参数 + 名义半挂车（附录 F.4 第 2 步）
    trailerConnected ? csi::VehicleConfiguration::semitrailer
                     : csi::VehicleConfiguration::tractorOnly,
    config, storedMemory);                      // 上次下电保存的 memory()；没有时省略
// hybrid.validationError() 非空时不可用

// 每个控制周期（控制任务）
hybrid.setConfiguration(trailerConnected ? csi::VehicleConfiguration::semitrailer
                                         : csi::VehicleConfiguration::tractorOnly);
if (massEstimateValid) {
    hybrid.setTotalMass(massEstimate);          // 只送本次挂接之后的估计
}
hybrid.addSample(sample);
for (const auto& packet : newLidarPackets) {
    hybrid.addLidar(packet);
}
if (auto job = hybrid.takeBatchJob()) {
    batchWorker.post(std::move(*job));          // 后台：csi::HybridOnlineIdentifier::runBatchJob(job)
}
if (auto job = hybrid.takeWindowJob(now)) {
    windowWorker.post(std::move(*job));         // 后台：csi::HybridOnlineIdentifier::runWindowJob(job)
}
while (const auto outcome = batchWorker.finished()) {
    hybrid.handBackBatch(*outcome);
}
while (const auto outcome = windowWorker.finished()) {
    hybrid.handBackWindow(*outcome);
}
if (const auto update = hybrid.publish(now)) {
    const csi::Vehicle current = hybrid.vehicle();   // 已应用的 m2、I2；不带挂时为 0
    // 用 update->stiffness 与 current 按 update->configuration 重建 (K27) 或 (S37b) 及 MPC
}

// 下电前
storedMemory = hybrid.memory();
```

10. **验收。** 两个自测在目标工具链上通过；回放实车数据：输入干净时拒收计数为 0（时刻重复或倒退的采样被拒收并计入 `rejectedSamples`，混合方案的两个成员都计数，
    所以不必预先丢弃，但计数增加时应查明时间戳的来源）；平路路段的批通过门限，通过门限的相邻批的刚度相差至多约 2 个百分点（第 9.10 节的仿真中为 \(C_{2r}\)
    的至多 2.1 个百分点），交接后的 2 s 预测（第 7.5 节第 4 条；没有 RTK-GNSS/INS 基准时按第 12.1 节第 7 步比较 \(\mathcal J\)）不劣于在线辨识器；有横坡的路段批被挡下：
    交接之前的发布来自在线辨识器（`source` 为 `identifier`），交接之后不换回，发布值停在最近一次通过门限的结果；同一段数据经 `poll()` 与经异步接口（结果在所属周期内交回）
    的发布逐位相同；其余按第 12.2 节第 8、8a 步的回放判据。能使用本库时，运行 `testStandalonePeriodicMatchesLibrary`。

### E.5 头文件 `periodic_pso_identifier.hpp`

```cpp
// periodic_pso_identifier.hpp
//
// The identification of cornering_stiffness_identifier.hpp run online as a
// periodic batch (docs/5, section 9.10). The incoming record is cut into
// segments that start with steady straight running, detected from the
// measured signals; once batchPeriod seconds of new segments have been
// collected in the current configuration, the identification (with the
// semitrailer on (K27), alone on (S37b)) runs on the newest ones and its
// result is published as is if it passes the result gates (accelerometer
// normalized residual, Gauss-Newton 1 sigma). Before the first published
// batch of a configuration the start value is the last published batch in
// that configuration carried to the current loads (S40a), or the tyre-data
// prior; a coupled semitrailer always starts from the prior. The semitrailer
// mass comes from a total-mass estimate (S40b), and the published value
// follows a load change by (S40) until the next batch.
//
// One batch takes seconds, too long for a control cycle on a vehicle:
// takeJob() snapshots a due batch, runJob() computes it, handBack() applies
// the outcome. poll() does the three in one call, as the reference
// implementation does.
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runJob() is static and reads only
// its argument, so jobs may run on any thread while the control task goes on;
// pass jobs and outcomes between the threads with your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// invalid samples, packets and masses are rejected and counted in the status;
// an invalid configuration or vehicle is reported by validationError(), and
// then nothing is accepted or published.
#pragma once

#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

// Defaults of docs/5 section 9.10.
struct PeriodicPsoConfig {
    Config direct{};
    // Straight running over the last direct.leadIn seconds: standard
    // deviations of the steering, yaw rate and accelerometer (about 2.5 times
    // the sensor noise, so that noise alone passes), and the mean yaw rate
    // within straightYawRateLevel of yawRateReference (a standstill gyro bias).
    double straightSteeringStd{0.1 * 0.017453292519943295};   // [rad]
    double straightYawRateStd{0.25 * 0.017453292519943295};   // [rad/s]
    double straightAccelerationStd{0.12};                     // [m/s^2]
    double straightYawRateLevel{0.2 * 0.017453292519943295};  // [rad/s]
    double yawRateReference{0.0};                             // [rad/s]
    double minimumSpeed{5.0};           // segment samples [m/s]
    double segmentLength{60.0};         // including the lead-in [s]
    double minimumSegmentLength{10.0};  // shorter segments are dropped [s]
    double batchPeriod{120.0};          // new segment time between batches [s]
    std::size_t minimumSegments{3};
    std::size_t maximumSegments{20};    // newest used per batch
    StiffnessPriorConfig prior{};       // start values and load transfer
    // The semitrailer mass follows the total-mass estimate (S40b) when an
    // axle load moves by loadChangeThreshold; a change of m2 by
    // payloadResetThreshold after the first estimate of a coupling is a
    // loading event and discards the segments.
    double loadChangeThreshold{0.05};
    double payloadResetThreshold{0.2};
    double minimumSemitrailerMass{2000.0};   // [kg]
    double maximumSemitrailerMass{50000.0};  // [kg]
    // Result gates: a batch is published only if its accelerometer normalized
    // residual is at most maximumAccelerometerResidual (when the accelerometer
    // is used; a road bank or another unmodelled lateral force raises it well
    // above 1) and the Gauss-Newton relative 1 sigma of every identified
    // stiffness (C1f, C1r, and C2r with the semitrailer) is at most
    // maximumRelativeStd (NaN fails). +infinity disables a gate.
    double maximumAccelerometerResidual{1.2};
    double maximumRelativeStd{0.013};

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

struct PeriodicPsoUpdate {
    double time{};  // as passed to poll() or publish() [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    bool fromBatch{};       // false: start value
};

struct PeriodicPsoStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};  // applied m2, zero alone [kg]
    Stiffness stiffness{};     // published
    bool fromBatch{};
    std::size_t storedSegments{};
    double pendingSeconds{};   // new segment time since the last batch [s]
    // Since the last coupling change: segments kept and their time [s].
    std::size_t collectedSegments{};
    double collectedSeconds{};
    std::size_t batches{};           // results published
    std::size_t failedBatches{};     // no result: the published value was kept
    std::size_t gatedBatches{};      // result failed a gate: not published
    std::size_t discardedBatches{};  // handed back too late, see handBack()
    double batchComputeSeconds{};    // wall time of every batch handed back [s]
    double lastBatchComputeSeconds{};
    Result lastResult{};             // of the last batch with a result, published or gated
    std::string lastFailure;         // message of the last failed batch
    // Increments on every configuration change and every payload reset.
    std::uint64_t generation{};
    std::size_t rejectedSamples{};  // non-finite, or not later than the previous one
    std::size_t rejectedPackets{};  // non-finite
    std::size_t rejectedMasses{};   // non-finite, <= 0, or loads / prior not computable
};

// A due batch, self-contained: everything runJob() needs and handBack() checks.
struct PeriodicPsoJob {
    std::uint64_t generation{};
    std::uint64_t sequence{};  // 1, 2, ... in the order the jobs were taken
    VehicleConfiguration configuration{};
    Vehicle vehicle{};         // with the applied semitrailer mass
    Vec3 loads{};              // axle loads of `vehicle` in `configuration` [N]
    Config direct{};
    std::vector<Segment> segments;
};

struct PeriodicPsoOutcome {
    std::uint64_t generation{};
    std::uint64_t sequence{};
    VehicleConfiguration configuration{};
    Vec3 loads{};  // of the job [N]
    Result result;
    double computeSeconds{};  // wall time of runJob() [s]
};

class PeriodicPsoIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer, used until a mass
    // estimate arrives; both configurations must be representable.
    PeriodicPsoIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                          const PeriodicPsoConfig& config = PeriodicPsoConfig{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // A change discards the segments, restarts from the start value and
    // starts a new generation.
    void setConfiguration(VehicleConfiguration configuration);
    // Total-mass estimate [kg]; ignored alone. Feed only estimates made after
    // the last coupling change.
    void setTotalMass(double totalMass);
    // Sample times must strictly increase, also across configuration changes.
    void addSample(const Sample& sample);
    // Ignored while the tractor runs alone.
    void addLidar(const LidarPacket& packet);

    // A due batch runs inside this call (takeJob, runJob, handBack), then
    // publish(time).
    [[nodiscard]] std::optional<PeriodicPsoUpdate> poll(double time);

    // The snapshot of a due batch; the pending segment time restarts.
    [[nodiscard]] std::optional<PeriodicPsoJob> takeJob();
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static PeriodicPsoOutcome runJob(const PeriodicPsoJob& job);
    // Discards an outcome of an older generation, or one taken before an
    // outcome already handed back. A result that fails a gate is counted and
    // kept in lastResult only. A passing result is carried to the current
    // loads by (S40) when they moved by loadChangeThreshold since its
    // snapshot, then published and remembered for its configuration. A failed
    // batch keeps the published value.
    void handBack(const PeriodicPsoOutcome& outcome);
    // The start value after the construction and after each configuration
    // change, then each published batch result and each applied mass estimate.
    [[nodiscard]] std::optional<PeriodicPsoUpdate> publish(double time);

    [[nodiscard]] const PeriodicPsoStatus& status() const { return status_; }
    // Current vehicle with the applied semitrailer mass; m2 and i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;

private:
    struct Remembered {
        bool valid{};
        Vec3 loads{};
        Stiffness stiffness{};
    };

    [[nodiscard]] bool coupled() const {
        return configuration_ == VehicleConfiguration::semitrailer;
    }
    [[nodiscard]] bool straightRecently() const;
    [[nodiscard]] bool passesGates(const Result& result) const;
    // (S40): a coupled stiffness triple from the loads `from` to `to`.
    [[nodiscard]] Stiffness carried(const Stiffness& stiffness, const Vec3& from,
                                    const Vec3& to) const;
    void closeSegment();
    void dropSegments();
    void restart();

    PeriodicPsoConfig config_{};
    std::string validationError_;
    Vehicle nominal_{};
    Vehicle vehicle_{};
    Vec3 loads_{};
    VehicleConfiguration configuration_{};
    // Last batch result per configuration: [tractorOnly, semitrailer].
    std::array<Remembered, 2> remembered_{};
    std::deque<Sample> recent_;
    double lastSampleTime_{-std::numeric_limits<double>::infinity()};
    std::deque<LidarPacket> lidar_;
    bool collecting_{};
    Segment current_;
    std::deque<Segment> segments_;
    PeriodicPsoStatus status_{};
    // A mass estimate has been applied since the last coupling change.
    bool massApplied_{};
    bool announce_{};
    std::uint64_t jobsTaken_{};
    std::uint64_t newestHandedBack_{};
};

// ---- Implementation ---------------------------------------------------------

inline std::string PeriodicPsoConfig::validationError() const {
    std::ostringstream errors;
    errors << direct.validationError() << prior.validationError();
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(straightSteeringStd, "straightSteeringStd");
    positive(straightYawRateStd, "straightYawRateStd");
    positive(straightAccelerationStd, "straightAccelerationStd");
    positive(straightYawRateLevel, "straightYawRateLevel");
    if (!std::isfinite(yawRateReference)) {
        errors << "yawRateReference must be finite; ";
    }
    positive(minimumSpeed, "minimumSpeed");
    positive(segmentLength, "segmentLength");
    positive(minimumSegmentLength, "minimumSegmentLength");
    if (!(segmentLength > direct.leadIn) || !(minimumSegmentLength > direct.leadIn)) {
        errors << "segments must be longer than the lead-in; ";
    }
    positive(batchPeriod, "batchPeriod");
    if (minimumSegments == 0 || maximumSegments < minimumSegments) {
        errors << "need 0 < minimumSegments <= maximumSegments; ";
    }
    nonNegative(loadChangeThreshold, "loadChangeThreshold");
    nonNegative(payloadResetThreshold, "payloadResetThreshold");
    positive(minimumSemitrailerMass, "minimumSemitrailerMass");
    if (!(maximumSemitrailerMass >= minimumSemitrailerMass) ||
        !std::isfinite(maximumSemitrailerMass)) {
        errors << "maximumSemitrailerMass must be finite and >= minimumSemitrailerMass; ";
    }
    if (!(maximumAccelerometerResidual > 0.0)) {
        errors << "maximumAccelerometerResidual must be > 0 (+infinity disables the gate); ";
    }
    if (!(maximumRelativeStd > 0.0)) {
        errors << "maximumRelativeStd must be > 0 (+infinity disables the gate); ";
    }
    return errors.str();
}

inline PeriodicPsoIdentifier::PeriodicPsoIdentifier(const Vehicle& vehicle,
                                                    VehicleConfiguration configuration,
                                                    const PeriodicPsoConfig& config)
    : config_(config), nominal_(vehicle), vehicle_(vehicle), configuration_(configuration) {
    std::ostringstream errors;
    errors << config_.validationError()
           << CorneringStiffnessIdentifier::vehicleError(nominal_,
                                                         VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        const auto loads = CorneringStiffnessIdentifier::axleLoads(nominal_);
        if (!(loads[0] > 0.0) || !(loads[1] > 0.0) || !(loads[2] > 0.0)) {
            errors << "the static axle loads (S6) of the nominal vehicle must be positive; ";
        } else {
            errors << buildStiffnessPrior(nominal_, config_.prior).message
                   << buildTractorOnlyPrior(nominal_, config_.prior).message;
        }
    }
    validationError_ = errors.str();
    status_.configuration = configuration_;
    if (validationError_.empty()) {
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        restart();
    }
}

inline Vehicle PeriodicPsoIdentifier::vehicle() const {
    Vehicle current = vehicle_;
    if (!coupled()) {
        current.m2 = 0.0;
        current.i2 = 0.0;
    }
    return current;
}

inline void PeriodicPsoIdentifier::dropSegments() {
    segments_.clear();
    current_ = Segment{};
    collecting_ = false;
    status_.storedSegments = 0;
    status_.pendingSeconds = 0.0;
}

// Start value: the last batch result in this configuration carried to the
// current loads (S40a), else the tyre-data prior; a coupled semitrailer always
// from the prior.
inline void PeriodicPsoIdentifier::restart() {
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    Stiffness start = prior.stiffness;
    const auto& remembered = remembered_[coupled() ? 1 : 0];
    if (remembered.valid) {
        const auto before = priorSlipPerLateralAcceleration(remembered.loads, config_.prior);
        const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
        const double g = kStiffnessGravity;
        const double front = remembered.loads[0] / (g * remembered.stiffness.tractorFront) *
                             after[0] / before[0];
        const double rear = remembered.loads[1] / (g * remembered.stiffness.tractorRear) *
                            after[1] / before[1];
        start.tractorFront = loads_[0] / (g * front);
        start.tractorRear = loads_[1] / (g * rear);
    }
    status_.configuration = configuration_;
    status_.semitrailerMass = coupled() ? vehicle_.m2 : 0.0;
    status_.stiffness = start;
    status_.fromBatch = false;
    dropSegments();
    status_.collectedSegments = 0;
    status_.collectedSeconds = 0.0;
    massApplied_ = false;
    announce_ = true;
}

inline Stiffness PeriodicPsoIdentifier::carried(const Stiffness& c, const Vec3& from,
                                                const Vec3& to) const {
    const auto before = priorSlipPerLateralAcceleration(from, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(to, config_.prior);
    const double g = kStiffnessGravity;
    Stiffness out;
    out.tractorFront = to[0] / (g * from[0] / (g * c.tractorFront) * after[0] / before[0]);
    out.tractorRear = to[1] / (g * from[1] / (g * c.tractorRear) * after[1] / before[1]);
    out.semitrailer = to[2] / (g * from[2] / (g * c.semitrailer) * after[2] / before[2]);
    return out;
}

inline void PeriodicPsoIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (validationError_.empty() && configuration != configuration_) {
        configuration_ = configuration;
        // The mass estimate before coupling describes the tractor alone.
        vehicle_ = nominal_;
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        recent_.clear();
        lidar_.clear();
        ++status_.generation;
        restart();
    }
}

inline void PeriodicPsoIdentifier::setTotalMass(double totalMass) {
    const bool valid = totalMass > 0.0 && std::isfinite(totalMass);
    if (validationError_.empty() && !valid) {
        ++status_.rejectedMasses;
    } else if (validationError_.empty() && coupled()) {
        Vehicle vehicle = nominal_;
        vehicle.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                                config_.maximumSemitrailerMass);
        vehicle.i2 = nominal_.i2 * vehicle.m2 / nominal_.m2;
        const auto newLoads = CorneringStiffnessIdentifier::axleLoads(vehicle);
        const auto usable = [](const Vec3& value) {
            return value[0] > 0.0 && value[1] > 0.0 && value[2] > 0.0 && std::isfinite(value[0]) &&
                   std::isfinite(value[1]) && std::isfinite(value[2]);
        };
        const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
        if (!usable(newLoads)) {
            ++status_.rejectedMasses;
        } else if (!(std::max({relative(newLoads[0], loads_[0]), relative(newLoads[1], loads_[1]),
                               relative(newLoads[2], loads_[2])}) <
                     config_.loadChangeThreshold)) {
            // The published value follows the loads (S40) until the next batch.
            const Stiffness next = carried(status_.stiffness, loads_, newLoads);
            if (!usable({next.tractorFront, next.tractorRear, next.semitrailer})) {
                ++status_.rejectedMasses;
            } else {
                status_.stiffness = next;
                // A large change after the first estimate of this coupling is a
                // real loading event: the collected segments belong to the old
                // payload.
                if (massApplied_ &&
                    relative(vehicle.m2, vehicle_.m2) >= config_.payloadResetThreshold) {
                    dropSegments();
                    ++status_.generation;
                }
                vehicle_ = vehicle;
                loads_ = newLoads;
                status_.semitrailerMass = vehicle_.m2;
                massApplied_ = true;
                announce_ = true;
            }
        }
    }
}

// Straight running over the last leadIn seconds, see PeriodicPsoConfig.
inline bool PeriodicPsoIdentifier::straightRecently() const {
    bool straight = !recent_.empty();
    double start = 0.0;
    if (straight) {
        start = recent_.back().time - config_.direct.leadIn;
        straight = !(recent_.front().time > start + 1.0e-9);
    }
    std::array<double, 3> sum{};
    std::array<double, 3> squares{};
    std::size_t count = 0;
    for (std::size_t k = 0; k < recent_.size() && straight; ++k) {
        const auto& s = recent_[k];
        if (!(s.time < start - 1.0e-9)) {
            if (s.speed >= config_.minimumSpeed) {
                const std::array<double, 3> v{s.steering, s.yawRate, s.lateralAcceleration};
                for (std::size_t i = 0; i < 3; ++i) {
                    sum[i] += v[i];
                    squares[i] += v[i] * v[i];
                }
                ++count;
            } else {
                straight = false;
            }
        }
    }
    straight = straight && count >= 2;
    if (straight) {
        const double n = static_cast<double>(count);
        const auto stdOf = [&](std::size_t i) {
            return std::sqrt(std::max(squares[i] / n - (sum[i] / n) * (sum[i] / n), 0.0));
        };
        straight = stdOf(0) <= config_.straightSteeringStd &&
                   stdOf(1) <= config_.straightYawRateStd &&
                   stdOf(2) <= config_.straightAccelerationStd &&
                   std::abs(sum[1] / n - config_.yawRateReference) <= config_.straightYawRateLevel;
    }
    return straight;
}

inline bool PeriodicPsoIdentifier::passesGates(const Result& result) const {
    // The limits are > 0; +infinity passes everything, NaN fails a finite limit.
    const auto within = [](double value, double limit) {
        return std::isinf(limit) || value <= limit;
    };
    bool passed = !config_.direct.useAccelerometer ||
                  within(result.normalizedResidual[2], config_.maximumAccelerometerResidual);
    for (std::size_t i = 0; i < (coupled() ? 3u : 2u); ++i) {
        passed = passed && within(result.relativeStd[i], config_.maximumRelativeStd);
    }
    return passed;
}

inline void PeriodicPsoIdentifier::closeSegment() {
    collecting_ = false;
    const double t0 = current_.samples.front().time;
    const double t1 = current_.samples.back().time;
    if (t1 - t0 >= config_.minimumSegmentLength) {
        for (const auto& packet : lidar_) {
            if (packet.arrivalTime >= t0 && packet.arrivalTime <= t1) {
                current_.lidar.push_back(packet);
            }
        }
        segments_.push_back(std::move(current_));
        while (segments_.size() > config_.maximumSegments) {
            segments_.pop_front();
        }
        status_.pendingSeconds += t1 - t0;
        ++status_.collectedSegments;
        status_.collectedSeconds += t1 - t0;
    }
    current_ = Segment{};
    status_.storedSegments = segments_.size();
}

inline void PeriodicPsoIdentifier::addSample(const Sample& sample) {
    const bool finite = std::isfinite(sample.time) && std::isfinite(sample.steering) &&
                        std::isfinite(sample.yawRate) &&
                        std::isfinite(sample.lateralAcceleration) && std::isfinite(sample.speed);
    if (validationError_.empty() && (!finite || !(sample.time > lastSampleTime_))) {
        ++status_.rejectedSamples;
    } else if (validationError_.empty()) {
        lastSampleTime_ = sample.time;
        const double leadIn = config_.direct.leadIn;
        recent_.push_back(sample);
        while (recent_.front().time < sample.time - leadIn - 1.0) {
            recent_.pop_front();
        }
        const double keep = sample.time - config_.segmentLength - leadIn - 1.0;
        while (!lidar_.empty() && lidar_.front().arrivalTime < keep) {
            lidar_.pop_front();
        }
        if (collecting_) {
            const double last = current_.samples.back().time;
            const bool continuous = sample.speed >= config_.minimumSpeed && sample.time > last &&
                                    sample.time - last < 0.5;
            if (continuous) {
                current_.samples.push_back(sample);
            }
            if (!continuous || current_.samples.back().time - current_.samples.front().time >=
                                   config_.segmentLength) {
                closeSegment();
            }
        }
        if (!collecting_ && straightRecently()) {
            // A segment starts with the lead-in already held in recent_.
            current_ = Segment{};
            const double start = sample.time - leadIn;
            for (const auto& s : recent_) {
                if (s.time >= start - 1.0e-9) {
                    current_.samples.push_back(s);
                }
            }
            collecting_ = true;
        }
    }
}

inline void PeriodicPsoIdentifier::addLidar(const LidarPacket& packet) {
    const bool finite = std::isfinite(packet.arrivalTime) && std::isfinite(packet.articulation);
    if (validationError_.empty() && !finite) {
        ++status_.rejectedPackets;
    } else if (validationError_.empty() && coupled()) {
        lidar_.push_back(packet);
    }
}

inline std::optional<PeriodicPsoJob> PeriodicPsoIdentifier::takeJob() {
    std::optional<PeriodicPsoJob> job;
    if (validationError_.empty() && status_.pendingSeconds >= config_.batchPeriod &&
        segments_.size() >= config_.minimumSegments) {
        job.emplace();
        job->generation = status_.generation;
        job->sequence = ++jobsTaken_;
        job->configuration = configuration_;
        job->vehicle = vehicle_;
        job->loads = loads_;
        job->direct = config_.direct;
        job->segments.assign(segments_.begin(), segments_.end());
        status_.pendingSeconds = 0.0;
    }
    return job;
}

inline PeriodicPsoOutcome PeriodicPsoIdentifier::runJob(const PeriodicPsoJob& job) {
    const auto clock = std::chrono::steady_clock::now();
    PeriodicPsoOutcome outcome;
    outcome.generation = job.generation;
    outcome.sequence = job.sequence;
    outcome.configuration = job.configuration;
    outcome.loads = job.loads;
    const CorneringStiffnessIdentifier identifier(job.vehicle, job.configuration, job.direct);
    outcome.result = identifier.identify(job.segments);
    outcome.computeSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    return outcome;
}

inline void PeriodicPsoIdentifier::handBack(const PeriodicPsoOutcome& outcome) {
    if (validationError_.empty()) {
        status_.lastBatchComputeSeconds = outcome.computeSeconds;
        status_.batchComputeSeconds += outcome.computeSeconds;
        if (outcome.generation != status_.generation || outcome.sequence <= newestHandedBack_) {
            ++status_.discardedBatches;
        } else if (!outcome.result.ok) {
            // No admissible stiffness or unusable data: keep the published value.
            newestHandedBack_ = outcome.sequence;
            status_.lastFailure = outcome.result.message;
            ++status_.failedBatches;
        } else if (!passesGates(outcome.result)) {
            // Biased (road bank) or poorly determined: keep the published value.
            newestHandedBack_ = outcome.sequence;
            status_.lastResult = outcome.result;
            ++status_.gatedBatches;
        } else {
            newestHandedBack_ = outcome.sequence;
            status_.lastResult = outcome.result;
            Stiffness stiffness = outcome.result.stiffness;
            if (!coupled()) {
                stiffness.semitrailer = 0.0;
            }
            const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
            const bool moved =
                coupled() && outcome.loads != loads_ &&
                !(std::max({relative(loads_[0], outcome.loads[0]),
                            relative(loads_[1], outcome.loads[1]),
                            relative(loads_[2], outcome.loads[2])}) < config_.loadChangeThreshold);
            status_.stiffness = moved ? carried(stiffness, outcome.loads, loads_) : stiffness;
            status_.fromBatch = true;
            ++status_.batches;
            remembered_[coupled() ? 1 : 0] = {true, loads_, status_.stiffness};
            announce_ = true;
        }
    }
}

inline std::optional<PeriodicPsoUpdate> PeriodicPsoIdentifier::publish(double time) {
    std::optional<PeriodicPsoUpdate> update;
    if (validationError_.empty() && announce_) {
        announce_ = false;
        update = PeriodicPsoUpdate{time, configuration_, status_.stiffness, status_.fromBatch};
    }
    return update;
}

inline std::optional<PeriodicPsoUpdate> PeriodicPsoIdentifier::poll(double time) {
    const auto job = takeJob();
    if (job) {
        handBack(runJob(*job));
    }
    return publish(time);
}

}  // namespace csi
```

### E.6 自测程序 `periodic_pso_identifier_test.cpp`

```cpp
// Self-contained test of periodic_pso_identifier.hpp (C++17 standard library
// only, docs/5 section 9.10). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, and alone again; (S37b) and (K27)
// are integrated by RK4 and sampled like the real sensors (offsets, noise, an
// accelerometer scale, lidar delays of 100-400 ms known by arrival only):
//  1. (S37b) and the tractor-alone loads and prior of the header;
//  2. straight-start segments are detected and the batches land near the truth;
//  3. the result gates: batches on a banked road (the bank in the specific
//     force) and poorly determined ones are not published, good ones are;
//  4. start values after a switch come from the memory (S40a) or the prior;
//  5. the total-mass estimate is applied (S40b), a loading event resets;
//  6. the asynchronous path reproduces the synchronous one bit for bit,
//     discards stale outcomes, gates before it carries results across a load
//     change;
//  7. invalid input is rejected and counted, nothing is thrown.
// Exit code 0 when every check passes.
#include "periodic_pso_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-52s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
}

// Gaussian noise from a fully specified engine and Box-Muller.
class Noise {
public:
    explicit Noise(std::uint64_t seed) : engine_(seed) {}
    double uniform() { return static_cast<double>(engine_() >> 11) * 0x1.0p-53; }
    double uniform(double lower, double upper) { return lower + (upper - lower) * uniform(); }
    double normal() {
        const double u1 = std::max(uniform(), 1.0e-300);
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::mt19937_64 engine_;
};

// ---- Truth: (S37b) alone, (K27) coupled -------------------------------------

struct Truth {
    csi::Vehicle vehicle{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    csi::Stiffness alone{224.9e3, 194.7e3, 0.0};
    csi::Stiffness coupled{224.9e3, 585.5e3, 724.1e3};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// (S37b) as written in docs/5 section 9.2, independently of the header.
csi::TractorLinearModel docsTractorModel(const csi::Vehicle& v, const csi::Stiffness& c,
                                         double u) {
    const double c1f = c.tractorFront;
    const double c1r = c.tractorRear;
    const double group = c1r * v.tractorRearGroupRadius * v.tractorRearGroupRadius;
    csi::TractorLinearModel m;
    m.a[0][0] = -(c1f + c1r) / (v.m1 * u);
    m.a[0][1] = (v.b1 * c1r - v.a1 * c1f) / (v.m1 * u) - u;
    m.a[1][0] = (v.b1 * c1r - v.a1 * c1f) / (v.i1 * u);
    m.a[1][1] = -(v.a1 * v.a1 * c1f + v.b1 * v.b1 * c1r + group) / (v.i1 * u);
    m.b[0] = c1f / v.m1;
    m.b[1] = v.a1 * c1f / v.i1;
    return m;
}

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const Truth& truth, bool coupled, double speed) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(truth.vehicle, truth.coupled, speed);
    } else {
        const auto t = docsTractorModel(truth.vehicle, truth.alone, speed);
        for (std::size_t i = 0; i < 2; ++i) {
            m.a[i][0] = t.a[i][0];
            m.a[i][1] = t.a[i][1];
            m.b[i] = t.b[i];
        }
    }
    return m;
}

// Road-wheel angle of the steady state with U r1 = U r2 = lateral on the bank
// field gb: rows 0..n-1 of A x + B delta + e1 gb = 0 for [vy1, (phi,) delta].
double steadySteering(const csi::LinearModel& m, bool coupled, double u, double lateral,
                      double gb) {
    const std::size_t n = coupled ? 3 : 2;
    const double r = lateral / u;
    std::array<std::array<double, 4>, 3> a{};
    for (std::size_t i = 0; i < n; ++i) {
        a[i][0] = m.a[i][0];
        if (coupled) {
            a[i][1] = m.a[i][3];
        }
        a[i][n - 1] = m.b[i];
        a[i][n] = -(m.a[i][1] + m.a[i][2]) * r - (i == 0 ? gb : 0.0);
    }
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t row = c + 1; row < n; ++row) {
            pivot = std::abs(a[row][c]) > std::abs(a[pivot][c]) ? row : pivot;
        }
        std::swap(a[c], a[pivot]);
        for (std::size_t row = 0; row < n; ++row) {
            const double f = row == c ? 0.0 : a[row][c] / a[c][c];
            for (std::size_t j = 0; j <= n; ++j) {
                a[row][j] -= f * a[c][j];
            }
        }
    }
    return a[n - 1][n] / a[n - 1][n - 1];
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Target lateral acceleration of one 30 s manoeuvre that starts and ends at
// zero: pseudo-random steer, sine steer or staircase. [m/s^2]
std::vector<double> manoeuvre(std::size_t kind, double step, Noise& noise) {
    const double duration = 30.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> out(count);
    if (kind == 0) {
        std::array<double, 30> frequency{};
        std::array<double, 30> phase{};
        for (std::size_t k = 0; k < frequency.size(); ++k) {
            frequency[k] = 0.05 * std::pow(1.2 / 0.05, static_cast<double>(k) / 29.0);
            phase[k] = 2.0 * kPi * noise.uniform();
        }
        double squares = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            double value = 0.0;
            for (std::size_t k = 0; k < frequency.size(); ++k) {
                value += std::cos(2.0 * kPi * frequency[k] * t + phase[k]);
            }
            out[i] = value;
            squares += value * value;
        }
        const double scale = 1.0 / std::sqrt(squares / static_cast<double>(count));
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] *= scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0));
        }
    } else if (kind == 1) {
        const double frequency = 0.3;
        const double fade = 0.5 / frequency;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = 1.5 * std::min(blend(t / fade), blend((duration - t) / fade)) *
                     std::sin(2.0 * kPi * frequency * t);
        }
    } else {
        const std::array<double, 6> levels{0.7, 1.4, 0.0, -0.7, -1.4, 0.0};
        double level = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) * blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
        }
    }
    return out;
}

struct Profile {
    double step{0.002};
    std::vector<double> lateral;  // intended U r [m/s^2]
    std::vector<double> speed;    // [m/s]
    std::vector<double> bank;     // in-plane gravity g_b [m/s^2]
};

// Blocks of 6 s straight running, during which the speed moves to the block's,
// and a 30 s manoeuvre; 6 s straight at the end. Banked: the crossfall changes
// side (2 %) on every straight and the curves carry up to 2.5 % more.
Profile phaseProfile(std::size_t blocks, bool banked, Noise& noise) {
    const std::array<double, 5> speeds{14.0, 18.0, 22.0, 16.0, 20.0};
    const double g = csi::kStiffnessGravity;
    Profile p;
    const auto straight = static_cast<std::size_t>(std::lround(6.0 / p.step));
    double speed = speeds[0];
    double crossfall = banked ? 0.02 : 0.0;
    for (std::size_t b = 0; b <= blocks; ++b) {
        const double target = b < blocks ? speeds[b % speeds.size()] : speed;
        for (std::size_t i = 0; i < straight; ++i) {
            const double t = static_cast<double>(i) * p.step;
            p.speed.push_back(speed + (target - speed) * blend(t / 4.0));
            p.lateral.push_back(0.0);
            p.bank.push_back(g * crossfall * (1.0 - 2.0 * blend(t / 4.0)));
        }
        speed = target;
        crossfall = -crossfall;
        if (b < blocks) {
            for (const double acceleration : manoeuvre(b % 3, p.step, noise)) {
                p.speed.push_back(speed);
                p.lateral.push_back(acceleration);
                p.bank.push_back(g * (crossfall + (banked ? 0.025 * acceleration / 1.4 : 0.0)));
            }
        }
    }
    return p;
}

struct Drive {
    std::vector<csi::Sample> samples;  // 20 Hz
    std::vector<csi::LidarPacket> lidar;  // 10 Hz, in arrival order
};

// RK4 at the profile step with the model at the mid-step speed, steering and
// bank linear inside the step; the steering holds the intended curvature on
// the bank.
Drive simulate(const Truth& truth, bool coupled, const Profile& profile, Noise& noise) {
    const double h = profile.step;
    const std::size_t perSample = 25;
    const std::size_t perScan = 50;
    const auto phase = static_cast<std::size_t>(noise.uniform() * static_cast<double>(perScan));
    std::vector<double> steering(profile.speed.size());
    for (std::size_t i = 0; i < steering.size(); ++i) {
        const double u = profile.speed[i];
        steering[i] = steadySteering(truthModel(truth, coupled, u), coupled, u, profile.lateral[i],
                                     profile.bank[i]);
    }
    const auto derivative = [](const csi::LinearModel& m, const csi::Vec4& x, double delta,
                               double gb) {
        csi::Vec4 dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        dx[0] += gb;
        return dx;
    };
    Drive drive;
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    csi::Vec4 x{};
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * h;
        if (i % perSample == 0) {
            const double u = profile.speed[i];
            const double gb = profile.bank[i];
            const auto dx = derivative(truthModel(truth, coupled, u), x, steering[i], gb);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            // The accelerometer reads the specific force: the bank is gravity.
            s.lateralAcceleration = truth.accelerometerScale * (dx[0] - gb + u * x[1]) +
                                    truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = u + 0.02 * noise.normal();
            drive.samples.push_back(s);
        }
        if (coupled && i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        const auto m = truthModel(truth, coupled, 0.5 * (profile.speed[i] + profile.speed[i + 1]));
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const double g0 = profile.bank[i];
        const double g1 = profile.bank[i + 1];
        const double gm = 0.5 * (g0 + g1);
        const auto k1 = derivative(m, x, d0, g0);
        csi::Vec4 y{};
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * h * k1[j];
        const auto k2 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + 0.5 * h * k2[j];
        const auto k3 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) y[j] = x[j] + h * k3[j];
        const auto k4 = derivative(m, y, d1, g1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = drive.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            drive.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(drive.lidar.begin(), drive.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return drive;
}

// ---- Scenario ----------------------------------------------------------------

struct Phase {
    csi::VehicleConfiguration configuration{};
    Drive drive;
    double totalMass{};  // > 0: estimates once per second from 30 s on [kg]
};

// 10 % high when it arrives, settling on the true mass.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.10 * std::exp(-(t - 30.0) / 40.0));
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample. stopAfter(): leave early.
template <class Cycle, class Stop>
void feed(csi::PeriodicPsoIdentifier& identifier, const Phase& phase, double offset,
          const Cycle& cycle, const Stop& stopAfter) {
    std::size_t next = 0;
    double nextMass = 30.0;
    bool stopped = false;
    for (std::size_t k = 0; k < phase.drive.samples.size() && !stopped; ++k) {
        const auto& raw = phase.drive.samples[k];
        auto sample = raw;
        sample.time += offset;
        identifier.addSample(sample);
        while (next < phase.drive.lidar.size() && phase.drive.lidar[next].arrivalTime <= raw.time) {
            auto packet = phase.drive.lidar[next++];
            packet.arrivalTime += offset;
            identifier.addLidar(packet);
        }
        if (phase.totalMass > 0.0 && raw.time >= nextMass) {
            identifier.setTotalMass(totalMassEstimate(phase.totalMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
        stopped = stopAfter();
    }
}

template <class Cycle>
void feed(csi::PeriodicPsoIdentifier& identifier, const Phase& phase, double offset,
          const Cycle& cycle) {
    feed(identifier, phase, offset, cycle, [] { return false; });
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

struct Memory {
    bool valid{};
    csi::Vec3 loads{};
    csi::Stiffness stiffness{};
};

struct Trace {
    std::vector<csi::PeriodicPsoUpdate> publications;
    std::vector<csi::PeriodicPsoUpdate> starts;  // first publication of each phase
    std::vector<csi::PeriodicPsoStatus> ends;    // status at the end of each phase
    std::array<Memory, 2> memory{};              // last batch per configuration
    std::vector<std::array<Memory, 2>> memoryAtStart;  // of each phase
    bool massIgnoredAlone{};
    csi::PeriodicPsoUpdate finalStart{};         // the final coupling
    bool finalPublished{};
};

// Alone, coupled with the mass estimate, alone, then coupled once more; a
// 60 s standstill between the phases. cycle(identifier, time) returns the
// publication of one control cycle.
template <class Cycle>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::PeriodicPsoConfig& config, const Cycle& cycle) {
    csi::PeriodicPsoIdentifier identifier(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    const auto step = [&](double now) {
        const auto batches = identifier.status().batches;
        const auto update = cycle(identifier, now);
        if (update) {
            trace.publications.push_back(*update);
        }
        if (identifier.status().batches > batches) {
            const auto c = identifier.status().configuration;
            auto& entry = trace.memory[c == csi::VehicleConfiguration::semitrailer ? 1 : 0];
            entry.valid = true;
            entry.loads = csi::CorneringStiffnessIdentifier::axleLoads(identifier.vehicle(), c);
            entry.stiffness = identifier.status().stiffness;
        }
        return update;
    };
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        trace.memoryAtStart.push_back(trace.memory);
        identifier.setConfiguration(phases[p].configuration);
        const auto start = step(offset);
        trace.starts.push_back(start ? *start : csi::PeriodicPsoUpdate{});
        if (p == 2) {
            const auto rejected = identifier.status().rejectedMasses;
            identifier.setTotalMass(40000.0);
            trace.massIgnoredAlone = !step(offset) && identifier.status().semitrailerMass == 0.0 &&
                                     identifier.status().rejectedMasses == rejected;
        }
        feed(identifier, phases[p], offset, [&](double now) { (void)step(now); });
        trace.ends.push_back(identifier.status());
    }
    identifier.setConfiguration(csi::VehicleConfiguration::semitrailer);
    const auto last = step(phaseStart(phases, phases.size()));
    trace.finalPublished = last.has_value();
    trace.finalStart = last ? *last : csi::PeriodicPsoUpdate{};
    return trace;
}

csi::PeriodicPsoConfig testConfig(const Truth& truth) {
    csi::PeriodicPsoConfig config;
    config.yawRateReference = truth.yawRateBias;  // a standstill calibration
    config.segmentLength = 40.0;
    config.batchPeriod = 100.0;
    config.maximumSegments = 10;
    config.direct.particles = 12;
    config.direct.swarmIterations = 40;
    config.direct.stallIterations = 10;
    config.direct.refinementIterations = 6;
    return config;
}

// ---- Checks ------------------------------------------------------------------

void testFoundation(const Truth& truth) {
    std::printf("(S37b), (S37a) and the tractor-alone prior of the header\n");
    csi::Vehicle v = truth.vehicle;
    v.tractorRearGroupRadius = 0.66;
    double worst = 0.0;
    for (const double u : {5.0, 12.0, 20.0, 27.0}) {
        const auto mine = csi::CorneringStiffnessIdentifier::tractorModel(v, truth.alone, u);
        const auto reference = docsTractorModel(v, truth.alone, u);
        for (std::size_t i = 0; i < 2; ++i) {
            for (std::size_t j = 0; j < 2; ++j) {
                worst = std::max(worst, relative(mine.a[i][j], reference.a[i][j]));
            }
            worst = std::max(worst, relative(mine.b[i], reference.b[i]));
        }
    }
    check(worst < 1.0e-12, "largest relative difference of (S37b)", worst, 1.0e-12);
    const auto loads = csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(v);
    const double weight = v.m1 * csi::kStiffnessGravity;
    check(relative(loads[0] + loads[1], weight) < 1.0e-12 && loads[2] == 0.0,
          "tractor-alone loads (S37a) add up to m1 g", loads[0] + loads[1], weight);
    const auto prior = csi::buildTractorOnlyPrior(v);
    const double front = loads[0] / (csi::kStiffnessGravity * prior.stiffness.tractorFront);
    check(prior.ok && prior.stiffness.semitrailer == 0.0 &&
              relative(prior.coordinates[0] + prior.coordinates[2], front) < 1.0e-12 &&
              prior.coordinates[1] == 0.0,
          "tractor-alone prior: K_us + l = D1f, no K_ar", prior.coordinates[0] + prior.coordinates[2],
          front);
}

void testScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::PeriodicPsoConfig& config) {
    std::printf("alone, coupled with a total-mass estimate, alone: synchronous poll\n");
    const auto sync = runScenario(truth, phases, config,
                                  [](csi::PeriodicPsoIdentifier& identifier, double now) {
                                      return identifier.poll(now);
                                  });
    const auto tractorPrior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior);
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior);
    check(!sync.starts[0].fromBatch && same(sync.starts[0].stiffness, tractorPrior.stiffness),
          "first start value is the tractor-alone prior", sync.starts[0].stiffness.tractorRear,
          tractorPrior.stiffness.tractorRear);

    const auto& alone = sync.ends[0];
    const auto& r1 = alone.lastResult;
    check(alone.collectedSegments >= 4, "straight-start segments detected alone",
          static_cast<double>(alone.collectedSegments), 4.0);
    check(alone.batches >= 2 && alone.failedBatches == 0 && alone.fromBatch,
          "batches run alone and publish", static_cast<double>(alone.batches), 2.0);
    double leadIn = 0.0;
    for (const auto& segment : r1.segments) {
        leadIn = std::max({leadIn, std::abs(segment.leadInSteering) / (0.05 * kDeg),
                           std::abs(segment.leadInYawRate) / (0.1 * kDeg)});
    }
    check(r1.segments.size() >= config.minimumSegments && leadIn < 1.0,
          "segments start straight (lead-in / tolerance)", leadIn, 1.0);
    check(relative(r1.stiffness.tractorFront, truth.alone.tractorFront) < 0.03,
          "alone C1f within 3 %", r1.stiffness.tractorFront, truth.alone.tractorFront);
    check(relative(r1.stiffness.tractorRear, truth.alone.tractorRear) < 0.03,
          "alone C1r within 3 %", r1.stiffness.tractorRear, truth.alone.tractorRear);
    check(r1.stiffness.semitrailer == 0.0 && r1.lidarDelay == 0.0 && r1.lidarOffset == 0.0 &&
              r1.coordinates[1] == 0.0 && r1.normalizedResidual[1] == 0.0 &&
              std::isnan(r1.relativeStd[2]) && std::isnan(r1.coordinateCovariance[1][1]) &&
              r1.relativeStd[1] > 0.0 && r1.coordinateCovariance[2][2] > 0.0,
          "alone: no C2r, delay, lidar or K_ar", r1.relativeStd[1], 0.0);
    check(relative(r1.accelerometerScale, truth.accelerometerScale) < 0.01,
          "alone accelerometer scale in closed form", r1.accelerometerScale,
          truth.accelerometerScale);

    check(!sync.starts[1].fromBatch && same(sync.starts[1].stiffness, coupledPrior.stiffness),
          "coupling starts from the coupled prior", sync.starts[1].stiffness.semitrailer,
          coupledPrior.stiffness.semitrailer);
    const auto& coupled = sync.ends[1];
    const auto& r2 = coupled.lastResult;
    check(alone.gatedBatches == 0 && coupled.gatedBatches >= 1 && coupled.batches > alone.batches &&
              coupled.failedBatches == 0 && coupled.generation == 1,
          "coupled: thin batches gated (1 sigma), later published",
          static_cast<double>(coupled.gatedBatches), 1.0);
    check(coupled.fromBatch && r2.relativeStd[2] <= config.maximumRelativeStd &&
              r2.normalizedResidual[2] <= config.maximumAccelerometerResidual,
          "coupled: the published batch is within the gates", r2.relativeStd[2],
          config.maximumRelativeStd);
    const double nominalTotal = truth.vehicle.m1 + truth.vehicle.m2;
    check(coupled.semitrailerMass > truth.vehicle.m2 &&
              coupled.semitrailerMass < 1.05 * truth.vehicle.m2,
          "applied m2 follows the estimate (S40b)", coupled.semitrailerMass,
          totalMassEstimate(nominalTotal, 1.0e9) - truth.vehicle.m1);
    check(relative(r2.stiffness.tractorFront, truth.coupled.tractorFront) < 0.08,
          "coupled C1f within 8 %", r2.stiffness.tractorFront, truth.coupled.tractorFront);
    check(relative(r2.stiffness.tractorRear, truth.coupled.tractorRear) < 0.08,
          "coupled C1r within 8 %", r2.stiffness.tractorRear, truth.coupled.tractorRear);
    check(relative(r2.stiffness.semitrailer, truth.coupled.semitrailer) < 0.08,
          "coupled C2r within 8 %", r2.stiffness.semitrailer, truth.coupled.semitrailer);
    check(r2.lidarDelay == config.direct.lidarDelay && r2.normalizedResidual[1] > 0.5,
          "coupled batches use the lidar", r2.normalizedResidual[1], 1.0);

    const auto& memory = sync.memoryAtStart[2][0];
    check(memory.valid && !sync.starts[2].fromBatch &&
              relative(sync.starts[2].stiffness.tractorRear, memory.stiffness.tractorRear) < 1.0e-12 &&
              relative(sync.starts[2].stiffness.tractorFront, memory.stiffness.tractorFront) < 1.0e-12,
          "uncoupling restarts from the tractor-alone memory", sync.starts[2].stiffness.tractorRear,
          memory.stiffness.tractorRear);
    check(sync.massIgnoredAlone, "a mass estimate alone is ignored", 0.0, 0.0);
    const auto& again = sync.ends[2];
    check(again.batches > coupled.batches &&
              relative(again.lastResult.stiffness.tractorRear, truth.alone.tractorRear) < 0.03 &&
              relative(again.lastResult.stiffness.tractorFront, truth.alone.tractorFront) < 0.03,
          "alone again: batch within 3 %", again.lastResult.stiffness.tractorRear,
          truth.alone.tractorRear);

    // (S40a): the coupled memory carried from its loads to the nominal ones.
    const auto& remembered = sync.memory[1];
    const auto nominalLoads = csi::CorneringStiffnessIdentifier::axleLoads(truth.vehicle);
    const auto before = csi::priorSlipPerLateralAcceleration(remembered.loads, config.prior);
    const auto after = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double g = csi::kStiffnessGravity;
    const double expectedRear =
        nominalLoads[1] /
        (g * (remembered.loads[1] / (g * remembered.stiffness.tractorRear) * after[1] / before[1]));
    const auto& recoupled = sync.finalStart;
    check(sync.finalPublished && remembered.valid && !recoupled.fromBatch &&
              relative(recoupled.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
              recoupled.stiffness.semitrailer == coupledPrior.stiffness.semitrailer,
          "recoupling: memory carried (S40a), C2r from the prior", recoupled.stiffness.tractorRear,
          expectedRear);
    std::printf("  %zu publications; batches published %zu / %zu / %zu, gated %zu / %zu / %zu;"
                " last C = %.1f / %.1f / %.1f kN/rad\n",
                sync.publications.size(), alone.batches, coupled.batches - alone.batches,
                again.batches - coupled.batches, alone.gatedBatches,
                coupled.gatedBatches - alone.gatedBatches, again.gatedBatches - coupled.gatedBatches,
                r2.stiffness.tractorFront / 1e3, r2.stiffness.tractorRear / 1e3,
                r2.stiffness.semitrailer / 1e3);

    std::printf("the same with the batches on a worker thread\n");
    const auto async = runScenario(
        truth, phases, config, [](csi::PeriodicPsoIdentifier& identifier, double now) {
            if (auto job = identifier.takeJob()) {
                csi::PeriodicPsoOutcome outcome;
                std::thread worker(
                    [&outcome, &job] { outcome = csi::PeriodicPsoIdentifier::runJob(*job); });
                worker.join();
                identifier.handBack(outcome);
            }
            return identifier.publish(now);
        });
    bool identical = async.publications.size() == sync.publications.size();
    for (std::size_t i = 0; i < sync.publications.size() && identical; ++i) {
        const auto& a = async.publications[i];
        const auto& s = sync.publications[i];
        identical = a.time == s.time && a.configuration == s.configuration &&
                    a.fromBatch == s.fromBatch && same(a.stiffness, s.stiffness);
    }
    check(identical && async.ends[2].batches == again.batches &&
              async.ends[2].discardedBatches == 0,
          "asynchronous publications bitwise identical", static_cast<double>(async.publications.size()),
          static_cast<double>(sync.publications.size()));
}

// Takes the first due job of `phase` without running it.
std::optional<csi::PeriodicPsoJob> firstJob(csi::PeriodicPsoIdentifier& identifier,
                                            const Phase& phase) {
    std::optional<csi::PeriodicPsoJob> job;
    feed(
        identifier, phase, 0.0,
        [&](double now) {
            job = identifier.takeJob();
            (void)identifier.publish(now);
        },
        [&] { return job.has_value(); });
    return job;
}

csi::PeriodicPsoOutcome runOnThread(const csi::PeriodicPsoJob& job) {
    csi::PeriodicPsoOutcome outcome;
    std::thread worker([&outcome, &job] { outcome = csi::PeriodicPsoIdentifier::runJob(job); });
    worker.join();
    return outcome;
}

void testAsynchronous(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::PeriodicPsoConfig& config) {
    std::printf("asynchronous hand-back: stale outcomes, load change, failure\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior);
    {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        const auto job = firstJob(identifier, phases[0]);
        identifier.setConfiguration(coupled);
        identifier.handBack(runOnThread(*job));
        const auto update = identifier.publish(1000.0);
        check(job && identifier.status().discardedBatches == 1 && identifier.status().batches == 0 &&
                  update && !update->fromBatch && same(update->stiffness, coupledPrior.stiffness),
              "outcome from before a coupling change discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1]);
        const auto generation = identifier.status().generation;
        identifier.setTotalMass(1.5 * phases[1].totalMass);  // a loading event
        const auto reset = identifier.status().storedSegments == 0 &&
                           identifier.status().generation == generation + 1;
        identifier.handBack(runOnThread(*job));
        check(job && reset && identifier.status().discardedBatches == 1 &&
                  identifier.status().batches == 0 && !identifier.status().fromBatch,
              "payload reset: segments dropped, outcome discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    for (const bool open : {false, true}) {
        // The first coupled batch (3 segments) fails the 1 sigma gate; with
        // the gate open the same outcome is carried to the loads of a mass
        // estimate applied while it ran (S40).
        auto settings = config;
        if (open) {
            settings.maximumRelativeStd = std::numeric_limits<double>::infinity();
        }
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, settings);
        const auto job = firstJob(identifier, phases[1]);
        const auto applied = identifier.vehicle().m2;
        identifier.setTotalMass(truth.vehicle.m1 + 1.1 * applied);  // +10 %: no reset
        const auto loads = csi::CorneringStiffnessIdentifier::axleLoads(identifier.vehicle());
        const auto startValue = identifier.status().stiffness;
        const auto outcome = runOnThread(*job);
        identifier.handBack(outcome);
        const auto& s = identifier.status();
        if (open) {
            const auto before = csi::priorSlipPerLateralAcceleration(job->loads, config.prior);
            const auto after = csi::priorSlipPerLateralAcceleration(loads, config.prior);
            const double g = csi::kStiffnessGravity;
            const auto& c = outcome.result.stiffness;
            const double expectedRear =
                loads[1] / (g * job->loads[1] / (g * c.tractorRear) * after[1] / before[1]);
            const double expectedSemitrailer =
                loads[2] / (g * job->loads[2] / (g * c.semitrailer) * after[2] / before[2]);
            check(job && outcome.result.ok && s.batches == 1 && s.fromBatch && s.generation == 0 &&
                      relative(s.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
                      relative(s.stiffness.semitrailer, expectedSemitrailer) < 1.0e-12 &&
                      relative(s.stiffness.semitrailer, c.semitrailer) > 0.01,
                  "result carried to the new loads (S40)", s.stiffness.semitrailer,
                  expectedSemitrailer);
        } else {
            check(job && outcome.result.ok && s.gatedBatches == 1 && s.batches == 0 &&
                      !s.fromBatch && same(s.stiffness, startValue) &&
                      s.lastResult.relativeStd[2] > settings.maximumRelativeStd,
                  "gated before the carry: nothing published", s.lastResult.relativeStd[2],
                  settings.maximumRelativeStd);
        }
    }
    {
        // Two jobs taken in turn, handed back in reverse order.
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        std::vector<csi::PeriodicPsoJob> jobs;
        feed(
            identifier, phases[0], 0.0,
            [&](double now) {
                if (auto job = identifier.takeJob()) {
                    jobs.push_back(std::move(*job));
                }
                (void)identifier.publish(now);
            },
            [&] { return jobs.size() == 2; });
        bool reversed = jobs.size() == 2;
        if (reversed) {
            const auto newer = runOnThread(jobs[1]);
            identifier.handBack(newer);
            identifier.handBack(runOnThread(jobs[0]));
            reversed = newer.result.ok && identifier.status().batches == 1 &&
                       identifier.status().discardedBatches == 1 &&
                       identifier.status().stiffness.tractorRear == newer.result.stiffness.tractorRear;
        }
        check(reversed, "outcome older than one handed back discarded",
              static_cast<double>(identifier.status().discardedBatches), 1.0);
    }
    {
        // Coupled data without lidar: every batch fails in the data check.
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, coupled, config);
        Phase blind = phases[1];
        blind.drive.lidar.clear();
        std::vector<csi::PeriodicPsoUpdate> updates;
        feed(identifier, blind, 0.0, [&](double now) {
            if (const auto update = identifier.poll(now)) {
                updates.push_back(*update);
            }
        });
        bool startValues = !updates.empty();
        for (const auto& update : updates) {
            startValues = startValues && !update.fromBatch;
        }
        const auto& s = identifier.status();
        check(s.failedBatches >= 1 && s.batches == 0 && startValues &&
                  same(s.stiffness, updates.back().stiffness) &&
                  s.lastFailure.find("lidar") != std::string::npos,
              "failed batch keeps the published value", static_cast<double>(s.failedBatches), 1.0);
    }
}

void testGates(const Truth& truth, const Phase& banked, const csi::PeriodicPsoConfig& config) {
    std::printf("result gates: batches on a banked road are biased and kept out\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior).stiffness;
    csi::PeriodicPsoIdentifier gated(truth.vehicle, alone, config);
    feed(gated, banked, 0.0, [&](double now) { (void)gated.poll(now); });
    const auto& s = gated.status();
    const auto& r = s.lastResult;
    check(s.gatedBatches >= 1 && s.batches == 0 && s.failedBatches == 0 && !s.fromBatch &&
              same(s.stiffness, prior),
          "banked: every batch gated, the prior stays", static_cast<double>(s.gatedBatches), 1.0);
    check(r.ok && r.normalizedResidual[2] > config.maximumAccelerometerResidual &&
              r.relativeStd[0] <= config.maximumRelativeStd &&
              r.relativeStd[1] <= config.maximumRelativeStd,
          "banked: accelerometer residual above its gate", r.normalizedResidual[2],
          config.maximumAccelerometerResidual);
    gated.setConfiguration(csi::VehicleConfiguration::semitrailer);
    gated.setConfiguration(alone);
    const auto restart = gated.poll(1.0e4);
    check(restart && !restart->fromBatch && same(restart->stiffness, prior),
          "a gated result is not remembered", restart ? restart->stiffness.tractorRear : 0.0,
          prior.tractorRear);

    auto open = config;
    open.maximumAccelerometerResidual = std::numeric_limits<double>::infinity();
    csi::PeriodicPsoIdentifier ungated(truth.vehicle, alone, open);
    feed(ungated, banked, 0.0, [&](double now) { (void)ungated.poll(now); });
    const auto& biased = ungated.status().stiffness;
    const double bias = std::max(relative(biased.tractorFront, truth.alone.tractorFront),
                                 relative(biased.tractorRear, truth.alone.tractorRear));
    check(ungated.status().batches == s.gatedBatches && ungated.status().gatedBatches == 0 &&
              bias > 0.03,
          "gate open: the same batches published, biased", bias, 0.03);

    auto bad = config;
    bad.maximumRelativeStd = 0.0;
    bad.maximumAccelerometerResidual = std::numeric_limits<double>::quiet_NaN();
    const csi::PeriodicPsoIdentifier invalid(truth.vehicle, alone, bad);
    const auto& error = invalid.validationError();
    check(error.find("maximumRelativeStd") != std::string::npos &&
              error.find("maximumAccelerometerResidual") != std::string::npos &&
              csi::PeriodicPsoIdentifier(truth.vehicle, alone, open).validationError().empty(),
          "gate limits must be > 0, infinity disables", 0.0, 0.0);
}

void testInvalidInput(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::PeriodicPsoConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    bool threw = false;
    try {
        csi::PeriodicPsoIdentifier identifier(truth.vehicle, alone, config);
        (void)identifier.poll(0.0);
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, nan, 0.0, 0.0, 15.0});
        identifier.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, 0.0, 0.0, 0.0, 15.0});
        identifier.addLidar({nan, 0.0});
        identifier.addLidar({1.0, 0.0});
        identifier.setTotalMass(nan);
        identifier.setTotalMass(0.0);
        identifier.setTotalMass(-5.0);
        const auto& s = identifier.status();
        check(s.rejectedSamples == 3, "non-finite or earlier samples rejected",
              static_cast<double>(s.rejectedSamples), 3.0);
        check(s.rejectedPackets == 1, "non-finite lidar packet rejected",
              static_cast<double>(s.rejectedPackets), 1.0);
        check(s.rejectedMasses == 3, "non-finite or non-positive masses rejected",
              static_cast<double>(s.rejectedMasses), 3.0);
        check(!identifier.poll(1.1), "rejected input publishes nothing", 0.0, 0.0);

        // The sample 4 s into the first straight run arrives twice; after a
        // configuration change one earlier than the last arrives.
        Phase doubled = phases[0];
        const auto repeat = doubled.drive.samples[80];
        doubled.drive.samples.insert(doubled.drive.samples.begin() + 81, repeat);
        csi::PeriodicPsoIdentifier strict(truth.vehicle, alone, config);
        feed(strict, doubled, 0.0, [&](double now) { (void)strict.poll(now); });
        const auto batchesBefore = strict.status().batches;
        const double lastTime = doubled.drive.samples.back().time;
        strict.setConfiguration(csi::VehicleConfiguration::semitrailer);
        strict.setConfiguration(alone);
        strict.addSample({lastTime - 1.0, 0.0, 0.0, 0.0, 15.0});
        feed(strict, phases[2], lastTime + 60.0, [&](double now) { (void)strict.poll(now); });
        const auto& t = strict.status();
        check(t.rejectedSamples == 2 && t.failedBatches == 0 && batchesBefore >= 1 &&
                  t.batches > batchesBefore,
              "repeated or earlier times rejected, no batch fails",
              static_cast<double>(t.rejectedSamples), 2.0);

        auto badConfig = config;
        badConfig.minimumSegments = 0;
        csi::PeriodicPsoIdentifier invalid(truth.vehicle, alone, badConfig);
        invalid.addSample({1.0, nan, 0.0, 0.0, 15.0});
        invalid.setTotalMass(nan);
        check(invalid.validationError().find("minimumSegments") != std::string::npos &&
                  !invalid.poll(0.0) && !invalid.takeJob() &&
                  invalid.status().rejectedSamples == 0,
              "invalid configuration reported, nothing published", 0.0, 0.0);
        csi::Vehicle noSemitrailer = truth.vehicle;
        noSemitrailer.m2 = nan;
        const csi::PeriodicPsoIdentifier unusable(noSemitrailer, alone, config);
        check(unusable.validationError().find("m2") != std::string::npos,
              "both configurations must be representable", 0.0, 0.0);
        auto badPrior = config;
        badPrior.prior.tractorRear.tyres = 0;
        const csi::PeriodicPsoIdentifier noPrior(truth.vehicle, alone, badPrior);
        check(noPrior.validationError().find("tyres") != std::string::npos,
              "invalid tyre data reported", 0.0, 0.0);

        // Alone the offline class ignores the semitrailer fields and the lidar.
        csi::Vehicle tractor = truth.vehicle;
        tractor.m2 = nan;
        tractor.d1 = -1.0;
        const csi::CorneringStiffnessIdentifier offline(tractor, alone, config.direct);
        csi::Segment segment;
        for (const auto& sample : phases[0].drive.samples) {
            if (sample.time < 36.0) {
                segment.samples.push_back(sample);
            }
        }
        segment.lidar.push_back({nan, nan});
        const auto r = offline.identify({segment});
        check(offline.validationError().empty() && r.ok && r.stiffness.semitrailer == 0.0,
              "alone: semitrailer fields and lidar not used", r.ok ? 1.0 : 0.0, 1.0);
        const auto none = csi::CorneringStiffnessIdentifier(truth.vehicle, alone).identify({});
        check(!none.ok && none.message.find("no segments") != std::string::npos,
              "alone: no segments reported", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main() {
    const Truth truth;
    Noise noise(2027);
    std::vector<Phase> phases(3);
    const std::array<std::size_t, 3> blocks{8, 12, 5};
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = p == 1;
        phases[p].configuration =
            coupled ? csi::VehicleConfiguration::semitrailer : csi::VehicleConfiguration::tractorOnly;
        phases[p].drive = simulate(truth, coupled, phaseProfile(blocks[p], false, noise), noise);
        phases[p].totalMass = coupled ? truth.vehicle.m1 + truth.vehicle.m2 : 0.0;
    }
    Phase banked;
    banked.configuration = csi::VehicleConfiguration::tractorOnly;
    banked.drive = simulate(truth, false, phaseProfile(6, true, noise), noise);
    const auto config = testConfig(truth);
    testFoundation(truth);
    testInvalidInput(truth, phases, config);
    testScenario(truth, phases, config);
    testGates(truth, banked, config);
    testAsynchronous(truth, phases, config);
    if (failures == 0) {
        std::printf("All periodic PSO identifier checks passed.\n");
    } else {
        std::printf("%d periodic PSO identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
```

### E.7 头文件 `online_hybrid_identifier.hpp`

```cpp
// online_hybrid_identifier.hpp
//
// "PSO first" online identification of the axle cornering stiffnesses
// (docs/5, section 9.11): the periodic PSO batch of periodic_pso_identifier.hpp
// wherever its results can be trusted, the online identifier of
// online_stiffness_identifier.hpp everywhere else. Both run on the same inputs
// all the time. Within each configuration phase (since the last configuration
// change or the construction) the identifier's updates are published until
// the PSO identifier publishes a batch result, which it does only for batches
// that pass its result gates (accelerometer normalized residual, Gauss-Newton
// 1 sigma); from then on the PSO identifier's updates are published. The
// identifier keeps running meanwhile, so that its memory stays current for
// the next phase and the next power-up.
//
// Asynchronously the members' jobs are taken, run and handed back separately;
// one control cycle:
//   hybrid.setConfiguration(state);  // then setTotalMass, addSample, addLidar
//   if (auto job = hybrid.takeBatchJob()) { post *job to a worker; }
//   if (auto job = hybrid.takeWindowJob(now)) { post *job to a worker; }
//   hand back the outcomes that are ready (handBackBatch, handBackWindow);
//   if (const auto update = hybrid.publish(now)) { use update->stiffness; }
// setConfiguration() must come before addSample() and addLidar() of the same
// cycle (a change clears what the members have collected), takeWindowJob(now)
// before publish(now). poll() does all of it in one call.
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runBatchJob() and runWindowJob() are
// static and read only their argument, so jobs may run on any thread, also
// several at once, while the control task goes on; pass jobs and outcomes
// between the threads with your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// the members reject and count invalid input; an invalid configuration or
// vehicle is reported by validationError(), and then nothing is accepted or
// published.
#pragma once

#include "online_stiffness_identifier.hpp"
#include "periodic_pso_identifier.hpp"

#include <cstddef>
#include <limits>
#include <optional>
#include <sstream>
#include <string>

namespace csi {

enum class HybridSource { identifier, pso };

struct HybridConfig {
    PeriodicPsoConfig pso{};
    OnlineIdentifierConfig identifier{};

    // Empty when both members' configurations are usable and they apply the
    // same semitrailer mass (S40b): equal clamps and load-change threshold.
    [[nodiscard]] std::string validationError() const;
};

struct HybridUpdate {
    double time{};  // as passed to poll() or publish() [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    HybridSource source{};
    bool handover{};  // the first PSO publication of this phase
};

struct HybridStatus {
    VehicleConfiguration configuration{};
    HybridSource source{HybridSource::identifier};  // in charge in this phase
    Stiffness stiffness{};                          // last published
    // When the PSO identifier took over in this phase; NaN before. [s]
    double handoverTime{std::numeric_limits<double>::quiet_NaN()};
    std::size_t publications{};
    std::size_t psoPublications{};
    std::size_t identifierPublications{};
    std::size_t configurationChanges{};
};

class HybridOnlineIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer, as for the members;
    // `memory` goes to the online identifier.
    HybridOnlineIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                           const HybridConfig& config = HybridConfig{},
                           const OnlineIdentifierMemory& memory = OnlineIdentifierMemory{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // Forwarded to both members. A configuration change starts a new phase
    // with the identifier in charge.
    void setConfiguration(VehicleConfiguration configuration);
    void setTotalMass(double totalMass);
    void addSample(const Sample& sample);
    void addLidar(const LidarPacket& packet);

    // The due batch and window solve inside the call, then publish(time).
    [[nodiscard]] std::optional<HybridUpdate> poll(double time);

    [[nodiscard]] std::optional<PeriodicPsoJob> takeBatchJob();
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static PeriodicPsoOutcome runBatchJob(const PeriodicPsoJob& job);
    void handBackBatch(const PeriodicPsoOutcome& outcome);
    // Before publish(time) of the same cycle.
    [[nodiscard]] std::optional<OnlineWindowJob> takeWindowJob(double time);
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static OnlineWindowOutcome runWindowJob(const OnlineWindowJob& job);
    void handBackWindow(const OnlineWindowOutcome& outcome);
    // Both members publish; the update of the member in charge is passed on.
    [[nodiscard]] std::optional<HybridUpdate> publish(double time);

    [[nodiscard]] const HybridStatus& status() const { return status_; }
    // Vehicle of the member in charge: the applied semitrailer mass; m2 and
    // i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;
    // The online identifier's memory, to be stored at power-down and passed
    // to the constructor or importMemory() at the next start.
    [[nodiscard]] OnlineIdentifierMemory memory() const { return identifier_.memory(); }
    void importMemory(const OnlineIdentifierMemory& memory);

    [[nodiscard]] const PeriodicPsoIdentifier& pso() const { return pso_; }
    [[nodiscard]] const OnlineStiffnessIdentifier& identifier() const { return identifier_; }

private:
    [[nodiscard]] bool usable() const { return validationError_.empty(); }

    std::string validationError_;
    PeriodicPsoIdentifier pso_;
    OnlineStiffnessIdentifier identifier_;
    HybridStatus status_{};
};

// ---- Implementation ---------------------------------------------------------

namespace detail {

inline std::string sameMassRules(const HybridConfig& config) {
    const bool same =
        config.pso.minimumSemitrailerMass == config.identifier.minimumSemitrailerMass &&
        config.pso.maximumSemitrailerMass == config.identifier.maximumSemitrailerMass &&
        config.pso.loadChangeThreshold == config.identifier.loadChangeThreshold;
    return same ? std::string()
                : std::string("the members must apply the same semitrailer mass: equal "
                              "minimumSemitrailerMass, maximumSemitrailerMass and "
                              "loadChangeThreshold; ");
}

inline std::string prefixed(const char* member, const std::string& errors) {
    return errors.empty() ? errors : member + errors;
}

}  // namespace detail

inline std::string HybridConfig::validationError() const {
    return detail::prefixed("pso: ", pso.validationError()) +
           detail::prefixed("identifier: ", identifier.validationError()) +
           detail::sameMassRules(*this);
}

inline HybridOnlineIdentifier::HybridOnlineIdentifier(const Vehicle& vehicle,
                                                      VehicleConfiguration configuration,
                                                      const HybridConfig& config,
                                                      const OnlineIdentifierMemory& memory)
    : pso_(vehicle, configuration, config.pso),
      identifier_(vehicle, configuration, config.identifier, memory) {
    std::ostringstream errors;
    errors << detail::prefixed("pso: ", pso_.validationError())
           << detail::prefixed("identifier: ", identifier_.validationError())
           << detail::sameMassRules(config);
    validationError_ = errors.str();
    status_.configuration = configuration;
}

inline void HybridOnlineIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (usable() && configuration != status_.configuration) {
        pso_.setConfiguration(configuration);
        identifier_.setConfiguration(configuration);
        status_.configuration = configuration;
        status_.source = HybridSource::identifier;
        status_.handoverTime = std::numeric_limits<double>::quiet_NaN();
        ++status_.configurationChanges;
    }
}

inline void HybridOnlineIdentifier::setTotalMass(double totalMass) {
    if (usable()) {
        pso_.setTotalMass(totalMass);
        identifier_.setTotalMass(totalMass);
    }
}

inline void HybridOnlineIdentifier::addSample(const Sample& sample) {
    if (usable()) {
        pso_.addSample(sample);
        identifier_.addSample(sample);
    }
}

inline void HybridOnlineIdentifier::addLidar(const LidarPacket& packet) {
    if (usable()) {
        pso_.addLidar(packet);
        identifier_.addLidar(packet);
    }
}

inline std::optional<PeriodicPsoJob> HybridOnlineIdentifier::takeBatchJob() {
    return usable() ? pso_.takeJob() : std::nullopt;
}

inline PeriodicPsoOutcome HybridOnlineIdentifier::runBatchJob(const PeriodicPsoJob& job) {
    return PeriodicPsoIdentifier::runJob(job);
}

inline void HybridOnlineIdentifier::handBackBatch(const PeriodicPsoOutcome& outcome) {
    if (usable()) {
        pso_.handBack(outcome);
    }
}

inline std::optional<OnlineWindowJob> HybridOnlineIdentifier::takeWindowJob(double time) {
    return usable() ? identifier_.takeJob(time) : std::nullopt;
}

inline OnlineWindowOutcome HybridOnlineIdentifier::runWindowJob(const OnlineWindowJob& job) {
    return OnlineStiffnessIdentifier::runJob(job);
}

inline void HybridOnlineIdentifier::handBackWindow(const OnlineWindowOutcome& outcome) {
    if (usable()) {
        identifier_.handBack(outcome);
    }
}

inline std::optional<HybridUpdate> HybridOnlineIdentifier::publish(double time) {
    std::optional<HybridUpdate> update;
    if (usable()) {
        const auto fromPso = pso_.publish(time);
        const auto fromIdentifier = identifier_.publish(time);
        // The PSO identifier publishes batch results only when they pass its
        // gates, and fromBatch stays false until the first one of a phase.
        const bool handover =
            status_.source == HybridSource::identifier && fromPso && fromPso->fromBatch;
        if (handover) {
            status_.source = HybridSource::pso;
            status_.handoverTime = time;
        }
        if (status_.source == HybridSource::pso && fromPso) {
            update = HybridUpdate{time, fromPso->configuration, fromPso->stiffness,
                                  HybridSource::pso, handover};
            ++status_.psoPublications;
        } else if (status_.source == HybridSource::identifier && fromIdentifier) {
            update = HybridUpdate{time, fromIdentifier->configuration, fromIdentifier->stiffness,
                                  HybridSource::identifier, false};
            ++status_.identifierPublications;
        }
        if (update) {
            status_.stiffness = update->stiffness;
            ++status_.publications;
        }
    }
    return update;
}

inline std::optional<HybridUpdate> HybridOnlineIdentifier::poll(double time) {
    const auto batch = takeBatchJob();
    if (batch) {
        handBackBatch(runBatchJob(*batch));
    }
    const auto window = takeWindowJob(time);
    if (window) {
        handBackWindow(runWindowJob(*window));
    }
    return publish(time);
}

inline Vehicle HybridOnlineIdentifier::vehicle() const {
    return status_.source == HybridSource::pso ? pso_.vehicle() : identifier_.vehicle();
}

inline void HybridOnlineIdentifier::importMemory(const OnlineIdentifierMemory& memory) {
    if (usable()) {
        identifier_.importMemory(memory);
    }
}

}  // namespace csi
```

### E.8 自测程序 `online_hybrid_identifier_test.cpp`

```cpp
// Self-contained test of online_hybrid_identifier.hpp (C++17 standard library
// only, docs/5 section 9.11). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, and alone again on a flat road,
// then alone on a banked road; (S37b) and (K27) are integrated by RK4 and
// sampled like the real sensors (offsets, noise, an accelerometer scale, the
// bank in the specific force, lidar delays of 100-400 ms known by arrival
// only), as in the self-tests of the members:
//  1. on the flat road the identifier publishes until the first batch that
//     passes the gates, then the PSO identifier; thin coupled batches are
//     gated and leave the identifier in charge;
//  2. a configuration change restarts on the identifier, which kept running
//     and remembers;
//  3. on the banked road every batch is gated and the identifier stays;
//  4. the asynchronous path reproduces poll() bit for bit;
//  5. memory export and import; invalid input is rejected, nothing is thrown.
// Exit code 0 when every check passes.
#include "online_hybrid_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-56s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
}

bool sameUpdate(const csi::HybridUpdate& a, const csi::HybridUpdate& b) {
    return a.time == b.time && a.configuration == b.configuration && same(a.stiffness, b.stiffness) &&
           a.source == b.source && a.handover == b.handover;
}

// Gaussian noise from a fully specified engine and Box-Muller.
class Noise {
public:
    explicit Noise(std::uint64_t seed) : engine_(seed) {}
    double uniform() { return static_cast<double>(engine_() >> 11) * 0x1.0p-53; }
    double uniform(double lower, double upper) { return lower + (upper - lower) * uniform(); }
    double normal() {
        const double u1 = std::max(uniform(), 1.0e-300);
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::mt19937_64 engine_;
};

// ---- Truth: (S37b) alone, (K27) coupled, with a road bank --------------------

struct Truth {
    csi::Vehicle vehicle{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    csi::Stiffness alone{224.9e3, 194.7e3, 0.0};
    csi::Stiffness coupled{224.9e3, 585.5e3, 724.1e3};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const Truth& truth, bool coupled, double speed) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(truth.vehicle, truth.coupled, speed);
    } else {
        const auto t = csi::CorneringStiffnessIdentifier::tractorModel(truth.vehicle, truth.alone,
                                                                       speed);
        for (std::size_t i = 0; i < 2; ++i) {
            m.a[i][0] = t.a[i][0];
            m.a[i][1] = t.a[i][1];
            m.b[i] = t.b[i];
        }
    }
    return m;
}

// Road-wheel angle of the steady state with U r1 = U r2 = lateral on the bank
// field gb: rows 0..n-1 of A x + B delta + e1 gb = 0 for [vy1, (phi,) delta].
double steadySteering(const csi::LinearModel& m, bool coupled, double u, double lateral,
                      double gb) {
    const std::size_t n = coupled ? 3 : 2;
    const double r = lateral / u;
    std::array<std::array<double, 4>, 3> a{};
    for (std::size_t i = 0; i < n; ++i) {
        a[i][0] = m.a[i][0];
        if (coupled) {
            a[i][1] = m.a[i][3];
        }
        a[i][n - 1] = m.b[i];
        a[i][n] = -(m.a[i][1] + m.a[i][2]) * r - (i == 0 ? gb : 0.0);
    }
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t row = c + 1; row < n; ++row) {
            pivot = std::abs(a[row][c]) > std::abs(a[pivot][c]) ? row : pivot;
        }
        std::swap(a[c], a[pivot]);
        for (std::size_t row = 0; row < n; ++row) {
            const double f = row == c ? 0.0 : a[row][c] / a[c][c];
            for (std::size_t j = 0; j <= n; ++j) {
                a[row][j] -= f * a[c][j];
            }
        }
    }
    return a[n - 1][n] / a[n - 1][n - 1];
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Target lateral acceleration of one 30 s manoeuvre that starts and ends at
// zero: pseudo-random steer, sine steer or staircase. [m/s^2]
std::vector<double> manoeuvre(std::size_t kind, double step, Noise& noise) {
    const double duration = 30.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> out(count);
    if (kind == 0) {
        std::array<double, 30> frequency{};
        std::array<double, 30> phase{};
        for (std::size_t k = 0; k < frequency.size(); ++k) {
            frequency[k] = 0.05 * std::pow(1.2 / 0.05, static_cast<double>(k) / 29.0);
            phase[k] = 2.0 * kPi * noise.uniform();
        }
        double squares = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            double value = 0.0;
            for (std::size_t k = 0; k < frequency.size(); ++k) {
                value += std::cos(2.0 * kPi * frequency[k] * t + phase[k]);
            }
            out[i] = value;
            squares += value * value;
        }
        const double scale = 1.0 / std::sqrt(squares / static_cast<double>(count));
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] *= scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0));
        }
    } else if (kind == 1) {
        const double frequency = 0.3;
        const double fade = 0.5 / frequency;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = 1.5 * std::min(blend(t / fade), blend((duration - t) / fade)) *
                     std::sin(2.0 * kPi * frequency * t);
        }
    } else {
        const std::array<double, 6> levels{0.7, 1.4, 0.0, -0.7, -1.4, 0.0};
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            const double level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) *
                                 blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
        }
    }
    return out;
}

struct Profile {
    double step{0.002};
    std::vector<double> lateral;  // intended U r [m/s^2]
    std::vector<double> speed;    // [m/s]
    std::vector<double> bank;     // in-plane gravity g_b [m/s^2]
};

// Blocks of 6 s straight running, during which the speed moves to the block's,
// and a 30 s manoeuvre; 6 s straight at the end. Banked: the crossfall changes
// side (2 %) on every straight and the curves carry up to 2.5 % more.
Profile phaseProfile(std::size_t blocks, bool banked, Noise& noise) {
    const std::array<double, 5> speeds{14.0, 18.0, 22.0, 16.0, 20.0};
    const double g = csi::kStiffnessGravity;
    Profile p;
    const auto straight = static_cast<std::size_t>(std::lround(6.0 / p.step));
    double speed = speeds[0];
    double crossfall = banked ? 0.02 : 0.0;
    for (std::size_t b = 0; b <= blocks; ++b) {
        const double target = b < blocks ? speeds[b % speeds.size()] : speed;
        for (std::size_t i = 0; i < straight; ++i) {
            const double t = static_cast<double>(i) * p.step;
            p.speed.push_back(speed + (target - speed) * blend(t / 4.0));
            p.lateral.push_back(0.0);
            p.bank.push_back(g * crossfall * (1.0 - 2.0 * blend(t / 4.0)));
        }
        speed = target;
        crossfall = -crossfall;
        if (b < blocks) {
            for (const double acceleration : manoeuvre(b % 3, p.step, noise)) {
                p.speed.push_back(speed);
                p.lateral.push_back(acceleration);
                p.bank.push_back(g * (crossfall + (banked ? 0.025 * acceleration / 1.4 : 0.0)));
            }
        }
    }
    return p;
}

struct Drive {
    std::vector<csi::Sample> samples;     // 20 Hz
    std::vector<csi::LidarPacket> lidar;  // 10 Hz, in arrival order
};

// RK4 at the profile step with the model at the mid-step speed, steering and
// bank linear inside the step; the steering holds the intended curvature on
// the bank.
Drive simulate(const Truth& truth, bool coupled, const Profile& profile, Noise& noise) {
    const double h = profile.step;
    const std::size_t perSample = 25;
    const std::size_t perScan = 50;
    const auto phase = static_cast<std::size_t>(noise.uniform() * static_cast<double>(perScan));
    std::vector<double> steering(profile.speed.size());
    for (std::size_t i = 0; i < steering.size(); ++i) {
        const double u = profile.speed[i];
        steering[i] = steadySteering(truthModel(truth, coupled, u), coupled, u, profile.lateral[i],
                                     profile.bank[i]);
    }
    const auto derivative = [](const csi::LinearModel& m, const csi::Vec4& x, double delta,
                               double gb) {
        csi::Vec4 dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        dx[0] += gb;
        return dx;
    };
    Drive drive;
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    csi::Vec4 x{};
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * h;
        if (i % perSample == 0) {
            const double u = profile.speed[i];
            const double gb = profile.bank[i];
            const auto dx = derivative(truthModel(truth, coupled, u), x, steering[i], gb);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            // The accelerometer reads the specific force: the bank is gravity.
            s.lateralAcceleration = truth.accelerometerScale * (dx[0] - gb + u * x[1]) +
                                    truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = u + 0.02 * noise.normal();
            drive.samples.push_back(s);
        }
        if (coupled && i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        const auto m = truthModel(truth, coupled, 0.5 * (profile.speed[i] + profile.speed[i + 1]));
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const double g0 = profile.bank[i];
        const double g1 = profile.bank[i + 1];
        const double gm = 0.5 * (g0 + g1);
        const auto k1 = derivative(m, x, d0, g0);
        csi::Vec4 y{};
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k1[j];
        }
        const auto k2 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k2[j];
        }
        const auto k3 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + h * k3[j];
        }
        const auto k4 = derivative(m, y, d1, g1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = drive.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            drive.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(drive.lidar.begin(), drive.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return drive;
}

// ---- Scenario ----------------------------------------------------------------

struct Phase {
    csi::VehicleConfiguration configuration{};
    Drive drive;
    double totalMass{};  // > 0: estimates once per second from 30 s on [kg]
};

// 10 % high when it arrives, settling on the true mass.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.10 * std::exp(-(t - 30.0) / 40.0));
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample.
template <class Cycle>
void feed(csi::HybridOnlineIdentifier& hybrid, const Phase& phase, double offset,
          const Cycle& cycle) {
    std::size_t next = 0;
    double nextMass = 30.0;
    for (const auto& raw : phase.drive.samples) {
        auto sample = raw;
        sample.time += offset;
        hybrid.addSample(sample);
        while (next < phase.drive.lidar.size() && phase.drive.lidar[next].arrivalTime <= raw.time) {
            auto packet = phase.drive.lidar[next++];
            packet.arrivalTime += offset;
            hybrid.addLidar(packet);
        }
        if (phase.totalMass > 0.0 && raw.time >= nextMass) {
            hybrid.setTotalMass(totalMassEstimate(phase.totalMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
    }
}

struct PhaseTrace {
    std::size_t first{};        // index of the phase's first publication
    std::size_t count{};        // publications in the phase
    double firstBatch{std::numeric_limits<double>::quiet_NaN()};  // first published batch [s]
    std::size_t gatedBefore{};  // batches of the phase gated before it
    csi::Stiffness batchResult{};  // of the first published batch
    std::size_t identifierWindows{};  // window solves while the PSO was in charge
    csi::HybridStatus end{};
};

struct Trace {
    std::vector<csi::HybridUpdate> publications;
    std::vector<PhaseTrace> phases;
    csi::OnlineIdentifierMemory memory;  // at the end
    csi::PeriodicPsoStatus pso;          // at the end
};

// cycle(hybrid, time) returns the publication of one control cycle.
template <class Cycle>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::HybridConfig& config, const Cycle& cycle) {
    csi::HybridOnlineIdentifier hybrid(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        hybrid.setConfiguration(phases[p].configuration);
        PhaseTrace phase;
        phase.first = trace.publications.size();
        const std::size_t batches = hybrid.pso().status().batches;
        const std::size_t gated = hybrid.pso().status().gatedBatches;
        feed(hybrid, phases[p], offset, [&](double now) {
            const auto before = hybrid.identifier().status().windowSolves;
            const auto update = cycle(hybrid, now);
            if (update) {
                trace.publications.push_back(*update);
            }
            const auto& pso = hybrid.pso().status();
            if (std::isnan(phase.firstBatch) && pso.batches > batches) {
                phase.firstBatch = now;
                phase.gatedBefore = pso.gatedBatches - gated;
                phase.batchResult = pso.stiffness;
            }
            if (hybrid.status().source == csi::HybridSource::pso) {
                phase.identifierWindows += hybrid.identifier().status().windowSolves - before;
            }
        });
        phase.count = trace.publications.size() - phase.first;
        phase.end = hybrid.status();
        trace.phases.push_back(phase);
    }
    trace.memory = hybrid.memory();
    trace.pso = hybrid.pso().status();
    return trace;
}

csi::HybridConfig testConfig(const Truth& truth) {
    csi::HybridConfig config;
    config.pso.yawRateReference = truth.yawRateBias;  // a standstill calibration
    config.pso.segmentLength = 40.0;
    config.pso.batchPeriod = 100.0;
    config.pso.maximumSegments = 10;
    config.pso.direct.particles = 12;
    config.pso.direct.swarmIterations = 40;
    config.pso.direct.stallIterations = 10;
    config.pso.direct.refinementIterations = 6;
    config.identifier.gradient.yawRateBias = truth.yawRateBias;
    config.identifier.prediction.initialOffsets[1] = truth.yawRateBias;
    config.identifier.prediction.yawRateBiasStd = 0.02 * kDeg;
    return config;
}

std::optional<csi::HybridUpdate> pollCycle(csi::HybridOnlineIdentifier& hybrid, double now) {
    return hybrid.poll(now);
}

// Each job on a worker thread, handed back within the cycle.
std::optional<csi::HybridUpdate> asynchronousCycle(csi::HybridOnlineIdentifier& hybrid,
                                                   double now) {
    if (const auto batch = hybrid.takeBatchJob()) {
        csi::PeriodicPsoOutcome outcome;
        std::thread worker(
            [&outcome, &batch] { outcome = csi::HybridOnlineIdentifier::runBatchJob(*batch); });
        worker.join();
        hybrid.handBackBatch(outcome);
    }
    if (const auto window = hybrid.takeWindowJob(now)) {
        csi::OnlineWindowOutcome outcome;
        std::thread worker(
            [&outcome, &window] { outcome = csi::HybridOnlineIdentifier::runWindowJob(*window); });
        worker.join();
        hybrid.handBackWindow(outcome);
    }
    return hybrid.publish(now);
}

// ---- Checks ------------------------------------------------------------------

// Every publication of the phase from the identifier until the first published
// batch, the PSO identifier from then on.
bool handsOverOnce(const Trace& trace, std::size_t p) {
    const auto& phase = trace.phases[p];
    bool ordered = phase.count > 0;
    bool pso = false;
    std::size_t handovers = 0;
    for (std::size_t i = phase.first; i < phase.first + phase.count && ordered; ++i) {
        const auto& u = trace.publications[i];
        handovers += u.handover ? 1 : 0;
        pso = pso || u.handover;
        ordered = (u.source == csi::HybridSource::pso) == pso &&
                  (!u.handover || (u.time == phase.firstBatch && same(u.stiffness, phase.batchResult)));
    }
    return ordered && handovers == 1 && phase.end.handoverTime == phase.firstBatch;
}

void testFlatScenario(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::HybridConfig& config) {
    std::printf("flat road: alone, coupled with a total-mass estimate, alone\n");
    const auto sync = runScenario(truth, phases, config, pollCycle);
    const auto& first = sync.publications.front();
    const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.identifier.prior).stiffness;
    check(first.source == csi::HybridSource::identifier && !first.handover &&
              relative(first.stiffness.tractorRear, prior.tractorRear) < 1.0e-12,
          "starts with the identifier at the prior", first.stiffness.tractorRear, prior.tractorRear);
    const auto& alone = sync.phases[0];
    check(handsOverOnce(sync, 0) && alone.end.source == csi::HybridSource::pso,
          "alone: identifier, then PSO from the first batch", alone.firstBatch,
          alone.end.handoverTime);
    check(alone.firstBatch > 0.0 && alone.identifierWindows >= 1,
          "the identifier keeps running under the PSO", static_cast<double>(alone.identifierWindows),
          1.0);
    const auto& coupled = sync.phases[1];
    const auto& start = sync.publications[coupled.first];
    const auto coupledPrior =
        csi::buildStiffnessPrior(truth.vehicle, config.identifier.prior).stiffness;
    check(start.source == csi::HybridSource::identifier && !start.handover &&
              start.configuration == csi::VehicleConfiguration::semitrailer &&
              relative(start.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "coupling restarts on the identifier", start.stiffness.semitrailer,
          coupledPrior.semitrailer);
    check(handsOverOnce(sync, 1) && coupled.gatedBefore >= 1,
          "coupled: thin batches gated, PSO from the first passing",
          static_cast<double>(coupled.gatedBefore), 1.0);
    check(relative(coupled.batchResult.semitrailer, truth.coupled.semitrailer) < 0.08 &&
              relative(coupled.batchResult.tractorRear, truth.coupled.tractorRear) < 0.08,
          "coupled: the PSO result within 8 %", coupled.batchResult.semitrailer,
          truth.coupled.semitrailer);
    const auto& again = sync.phases[2];
    const auto& restart = sync.publications[again.first];
    check(restart.source == csi::HybridSource::identifier && handsOverOnce(sync, 2) &&
              relative(again.batchResult.tractorRear, truth.alone.tractorRear) < 0.03,
          "alone again: identifier restart, then PSO", again.firstBatch, again.end.handoverTime);
    check(sync.memory.tractorOnly.valid && sync.memory.semitrailer.valid,
          "the identifier remembers both configurations", 1.0, 1.0);
    std::printf("  %zu publications; PSO from %.0f / %.0f / %.0f s after %zu / %zu / %zu gated "
                "batches\n",
                sync.publications.size(), alone.firstBatch - phaseStart(phases, 0),
                coupled.firstBatch - phaseStart(phases, 1), again.firstBatch - phaseStart(phases, 2),
                alone.gatedBefore, coupled.gatedBefore, again.gatedBefore);

    std::printf("the same with both jobs on worker threads\n");
    const auto async = runScenario(truth, phases, config, asynchronousCycle);
    bool identical = async.publications.size() == sync.publications.size();
    for (std::size_t i = 0; i < sync.publications.size() && identical; ++i) {
        identical = sameUpdate(async.publications[i], sync.publications[i]);
    }
    check(identical, "asynchronous publications bitwise identical",
          static_cast<double>(async.publications.size()), static_cast<double>(sync.publications.size()));

    std::printf("memory export and import\n");
    const auto alonePhase = csi::VehicleConfiguration::tractorOnly;
    csi::HybridOnlineIdentifier fresh(truth.vehicle, alonePhase, config);
    csi::HybridOnlineIdentifier restarted(truth.vehicle, alonePhase, config, sync.memory);
    csi::HybridOnlineIdentifier imported(truth.vehicle, alonePhase, config);
    imported.importMemory(sync.memory);
    csi::OnlineStiffnessIdentifier reference(truth.vehicle, alonePhase, config.identifier,
                                             sync.memory);
    const auto a = restarted.poll(0.0);
    const auto b = imported.poll(0.0);
    const auto c = reference.poll(0.0);
    const auto d = fresh.poll(0.0);
    check(a && b && c && d && same(a->stiffness, c->stiffness) && same(b->stiffness, c->stiffness) &&
              a->source == csi::HybridSource::identifier && !same(a->stiffness, d->stiffness) &&
              restarted.memory().semitrailer.valid,
          "a stored memory restarts the identifier", a ? a->stiffness.tractorRear : 0.0,
          c ? c->stiffness.tractorRear : 0.0);
}

void testBankedRoad(const Truth& truth, const Phase& banked, const csi::HybridConfig& config) {
    std::printf("banked road alone: the PSO batches are gated, the identifier stays\n");
    const auto trace = runScenario(truth, {banked}, config, pollCycle);
    bool identifier = !trace.publications.empty();
    for (const auto& u : trace.publications) {
        identifier = identifier && u.source == csi::HybridSource::identifier && !u.handover;
    }
    const auto& phase = trace.phases[0];
    check(identifier && phase.end.source == csi::HybridSource::identifier &&
              std::isnan(phase.end.handoverTime) && std::isnan(phase.firstBatch),
          "every publication from the identifier", static_cast<double>(trace.publications.size()),
          0.0);
    const auto& pso = trace.pso;
    check(pso.gatedBatches >= 1 && pso.batches == 0 &&
              pso.lastResult.normalizedResidual[2] > config.pso.maximumAccelerometerResidual,
          "PSO batches gated by the accelerometer residual", pso.lastResult.normalizedResidual[2],
          config.pso.maximumAccelerometerResidual);
}

void testInvalidInput(const Truth& truth, const csi::HybridConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    bool threw = false;
    try {
        csi::HybridOnlineIdentifier hybrid(truth.vehicle, alone, config);
        (void)hybrid.poll(0.0);
        hybrid.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        hybrid.addSample({1.05, nan, 0.0, 0.0, 15.0});
        hybrid.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        hybrid.addLidar({nan, 0.0});
        hybrid.setTotalMass(-1.0);
        check(hybrid.pso().status().rejectedSamples == 2 &&
                  hybrid.identifier().status().rejectedSamples == 2 &&
                  hybrid.pso().status().rejectedPackets == 1 &&
                  hybrid.identifier().status().rejectedPackets == 1 &&
                  hybrid.pso().status().rejectedMasses == 1 &&
                  hybrid.identifier().status().rejectedMasses == 1 && !hybrid.poll(1.1),
              "both members reject and count", static_cast<double>(hybrid.pso().status().rejectedSamples),
              2.0);
        auto mismatch = config;
        mismatch.identifier.loadChangeThreshold = 0.1;
        csi::HybridOnlineIdentifier inconsistent(truth.vehicle, alone, mismatch);
        inconsistent.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        check(inconsistent.validationError().find("same semitrailer mass") != std::string::npos &&
                  !mismatch.validationError().empty() && !inconsistent.poll(0.0) &&
                  !inconsistent.takeBatchJob() && !inconsistent.takeWindowJob(0.0) &&
                  inconsistent.pso().status().rejectedSamples == 0,
              "members with different mass rules: invalid", 0.0, 0.0);
        auto badMember = config;
        badMember.pso.minimumSegments = 0;
        badMember.identifier.publishPeriod = -1.0;
        const csi::HybridOnlineIdentifier invalid(truth.vehicle, alone, badMember);
        check(invalid.validationError().find("pso: ") != std::string::npos &&
                  invalid.validationError().find("identifier: ") != std::string::npos,
              "member errors reported with their source", 0.0, 0.0);
        csi::Vehicle noTractor = truth.vehicle;
        noTractor.m1 = 0.0;
        const csi::HybridOnlineIdentifier unusable(noTractor, alone, config);
        check(unusable.validationError().find("m1") != std::string::npos &&
                  config.validationError().empty(),
              "invalid vehicle reported", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main() {
    const Truth truth;
    Noise noise(2029);
    std::vector<Phase> phases(3);
    const std::array<std::size_t, 3> blocks{8, 12, 5};
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = p == 1;
        phases[p].configuration =
            coupled ? csi::VehicleConfiguration::semitrailer : csi::VehicleConfiguration::tractorOnly;
        phases[p].drive = simulate(truth, coupled, phaseProfile(blocks[p], false, noise), noise);
        phases[p].totalMass = coupled ? truth.vehicle.m1 + truth.vehicle.m2 : 0.0;
    }
    Phase banked;
    banked.configuration = csi::VehicleConfiguration::tractorOnly;
    banked.drive = simulate(truth, false, phaseProfile(8, true, noise), noise);
    const auto config = testConfig(truth);
    testInvalidInput(truth, config);
    testFlatScenario(truth, phases, config);
    testBankedRoad(truth, banked, config);
    if (failures == 0) {
        std::printf("All hybrid identifier checks passed.\n");
    } else {
        std::printf("%d hybrid identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
```

---

## 附录 F 独立实现：在线辨识器

本附录给出第 9 章在线辨识器（库中的 `truck_model::OnlineStiffnessIdentifier`，第 9.1–9.9 节）的完整独立实现：头文件 `standalone/online_stiffness_identifier.hpp`
（命名空间 `csi`，类 `OnlineStiffnessIdentifier`）与自测程序 `standalone/online_stiffness_identifier_test.cpp`。头文件只依赖 C++17 标准库与附录 D 的
`standalone/cornering_stiffness_identifier.hpp`，三个文件可以一起原样拷到另一个工程或另一台机器上编译、自测、使用。同步使用（`poll()`）时发布序列与库逐位相同；
另有把窗口求解放到其他线程上的异步接口。

### F.1 范围与约定

- **包含**（括号内为对应的章节与公式）：
  - 构型与载荷：带挂用 (K27) 与 (S6)，不带挂用 (S37b) 与 (S37a)；总质量估计给出 \(m_2\)、\(I_2\)（(S40b)），换载迁移 (S40)，挂接与摘挂的迁移 (S40a)，
    各构型的记忆与跨上电记忆（第 9.6 节）。
  - 稳态梯度回归（第 9.3 节、附录 B.2）：准稳态门控（附录 B.2.1）、记录 (B6)、加速度计校正 (B11)、遗忘最小二乘 (S38) 的信息形式 (B9) 与解 (B7)(B8)、
    有效条件（附录 B.2.3）；等效轴距取当前发布的刚度（带挂 (S14)，不带挂 (S37c)）；与起点值按 (S39) 融合。
  - 窗口求解（第 9.4 节）：带挂为附录 B.3 的 9 维增广 Kalman 滤波（一阶保持 (B18)–(B20a)、过程噪声 (B21)、在名义扫描时刻更新的雷达行 (B22)(B23)、
    横摆角速度与加速度计行 (B24)–(B26)），不带挂为第 9.4 节的 6 维滤波；准则 (B27) 加对角先验，以阻尼 Fisher scoring（附录 B.4.1，(B31)–(B36b)）求解，
    时延固定为 `lidarDelay`；雷达帧按附录 B.3.8 的时延区间取舍。
  - 发布与限幅（第 9.5 节）。
- **不包含**：在线适配器 `OnlineCorneringStiffnessAdapter`；附录 B 离线流水线中多段、估计时延的预测误差问题与 E 级；第 9.10 节的周期批处理（独立实现见附录 E）。
- **依赖**：C++17 标准库（头文件不创建线程，`<chrono>` 的 `std::chrono::steady_clock` 只用于给窗口求解计时）与 `cornering_stiffness_identifier.hpp`：
  类型 `Vehicle`、`VehicleConfiguration`、`Sample`、`LidarPacket`、`Stiffness`、`StiffnessPriorConfig` 与 `Vec2`–`Mat4`；函数 `CorneringStiffnessIdentifier::model`、
  `tractorModel`、`axleLoads`、`tractorOnlyAxleLoads`、`vehicleError`，`buildStiffnessPrior`、`buildTractorOnlyPrior`、`priorSlipPerLateralAcceleration`、
  `coordinatesFromStiffness`、`coordinatesAdmissible`、`stiffnessFromCoordinates`、`equivalentWheelbases`、`tractorOnlyEquivalentWheelbase`，
  `detail::matrixExponential` 与三个 Cholesky 函数，以及常数 `kStiffnessGravity`（附录 D.2）。不调用离线标定 `identify`。
- **单位与符号**：同附录 D.2：SI 单位，角度用弧度，左转为正，\(\phi=\theta_1-\theta_2\)，转角为按转角传感器折算的车轮转角，侧向加速度为加速度计沿 \(y_1\) 的原始读数
  （比例与零偏由配置校正）；梯度与 \(D_i\) 的单位为 rad·s²/m，方差为 (rad·s²/m)²，刚度 N/rad，轴荷 N，质量 kg。
- **时间基准**：采样时刻、雷达到达时刻与 `poll`、`takeJob`、`publish` 的参数 `time` 用同一时钟 [s]。采样时刻严格递增，雷达帧可以乱序；`time` 通常取刚送入的采样时刻。
  距上次评估不足 `publishPeriod` 时不评估，重启后首次发布之前每次调用都评估（第 9.5 节）；窗口取 `time` 之前 `windowLength` 内的采样；
  缓存只保留最新采样时刻之前 `windowLength` + 1 s 以内的采样与雷达帧。
- **不抛异常**：头文件中没有 `throw`、`try`、`catch`。构造时配置或车辆不可用时 `validationError()` 非空，此后所有调用都不起作用（不接收、不计数、不发布，
  `takeJob` 不给任务，`memory()` 为空）。可用时，非法输入被拒收并计入 `OnlineIdentifierStatus` 的 `rejectedSamples`、`rejectedPackets`、`rejectedMasses`、
  `rejectedMemoryEntries`、`rejectedEvaluations`（F.2）；窗口数据或滤波器不可用，或 Fisher scoring 失败（`scoring` 的向量长度不符、起点不可行、某个差分点两侧都不可行、
  最终信息矩阵不正定）时 `runJob` 给出 `solved == false`（库在这些地方抛异常并在内部捕获），仍计一次求解、不被接受。
  每个函数（包括 lambda）只在末尾返回一次。
- **与库一致**：同步使用时每一步运算与库相同（回归对应 `SteadyStateGradientEstimator`，窗口对应 `PredictionErrorProblem`、`TractorPredictionErrorProblem` 与 `fisherScoring`），
  核对见 F.3；有意的差别列在 F.2 末。

### F.2 接口

**类型。**

| 类型 | 内容 | 对应 |
|---|---|---|
| `GradientRegressionConfig`、`defaultOnlineGradient()` | 稳态回归的门控、抽稀、遗忘、加速度计校正（`accelerometerScale`、`accelerometerBias`）、陀螺零偏（`yawRateBias`）与有效条件；默认 `forgettingTime` 为 ∞，`defaultOnlineGradient()` 只把它改为 600 s | 附录 B.2、(S38) |
| `PredictionErrorConfig`、`defaultOnlinePrediction()` | 窗口滤波的量测噪声、时延抖动、加速度计行、过程噪声密度、初始标准差、偏置初值与先验标准差、最低车速与时延区间；`defaultOnlinePrediction()` 只把 `disturbanceDensity` 由 \(10^{-4}\) 改为 \(2\times10^{-3}\) | 附录 B.3、第 9.4 节 |
| `ScoringOptions` | Fisher scoring：`maximumIterations`、`initialDamping`、`costTolerance`（相对）、`stepTolerance`（以 `scale` 为单位）、`scale`、`lower`、`upper`、`finiteDifferenceStep`；三个向量为空，或每个窗口参数一项（带挂 \((K_{\rm us},K_{\rm ar},\ell)\)，不带挂 \((K_{\rm us},\ell)\)），长度不符时该构型的每次窗口求解都失败（同库）；`scale` 为空时取起点的标准差 | 附录 B.4.1 |
| `OnlineIdentifierConfig` | 表 9-1 的全部字段（含 `gradient`、`prediction`、`scoring`、`prior`）；`validationError()` | 表 9-1 |
| `LinearFit`、`GradientEstimate` | 加权直线拟合 (B7)(B8)：`offset`、`gradient`、`covariance`（\([o,K]\) 的 2×2 协方差）、`residualStd`、`weight`、`leftWeight`、`rightWeight`、`valid`；`steering`（\(\delta_0\) [rad]、\(K_{\rm us}\) [rad·s²/m]）、`articulation`（\(\phi_0\)、\(K_{\rm ar}\)）、`accelerometer`（(B11) 的标定式，只在平路上有意义） | (B6)–(B11) |
| `StiffnessMemoryEntry`、`OnlineIdentifierMemory` | 记忆，见下文 | 第 9.6 节 |
| `OnlineIdentifierUpdate` | 一次发布：`time` [s]、`configuration`、`stiffness`（不带挂 \(C_{2r}=0\)）、`coordinates`（\(K_{\rm us},K_{\rm ar},\ell\)，不带挂 \(K_{\rm ar}=0\)）、`steadyStateUsed`、`windowUsed`、`restarted`（构造、构型切换、应用质量估计或导入当前构型的记忆之后的首次发布） | 第 9.5 节 |
| `OnlineIdentifierStatus` | 状态，见下文 | — |
| `OnlineWindowJob`、`OnlineWindowOutcome` | 窗口任务与结果，见下文 | 第 9.4 节 |
| `detail::GradientRegression`、`detail::CoupledWindowProblem`、`detail::TractorWindowProblem`、`detail::fisherScoring` | 内部构件：回归；带挂、不带挂的窗口滤波（准则 (B27) 及每个量测槽的新息与方差）；阻尼 Fisher scoring。另有 `fuse`（(S39)）、`discretize`（(B18)–(B21)）、`Filter`、`windowDataUsable` | 第 9.3、9.4 节 |

**配置。** 默认值与表 9-1 及其下 `gradient`、`prediction` 的列表相同；`prior` 的字段与默认值见附录 B.6 的配置表，数值见附录 B.1.4。测试 `testStandaloneOnlineMatchesLibrary`
逐字段核对了 `OnlineIdentifierConfig{}`、`GradientRegressionConfig{}`、`PredictionErrorConfig{}`、`ScoringOptions{}`、`defaultOnlineGradient()` 与 `defaultOnlinePrediction()`。
与表 9-1 的差别：`gradient` 没有 `lidarDelay` 字段（回归直接用 `lidarDelay`；库中由它覆盖 `gradient.lidarDelay`）；`prediction` 没有 `shareOffsetsAcrossSegments`（窗口只有一段）；
`validationError()` 还检查 `scoring`（`ScoringOptions::validationError()`：迭代次数 ≥ 1，初始阻尼与差分步长为有限正数，两个容差有限且非负，`scale` 各项为有限正数，
`lower`、`upper` 不是 NaN 且逐项 lower ≤ upper）。配置在构造时复制，之后不能修改；要改（例如换用新的静止陀螺零偏）时，以旧辨识器的 `memory()` 与新配置构造新的辨识器。

**方法。**

| 方法 | 内容 |
|---|---|
| `OnlineStiffnessIdentifier(vehicle, configuration, config, memory)` | `vehicle`：牵引车与名义半挂车（质量、惯量、几何、轴组），收到质量估计之前使用。两种构型都必须可算（带挂的 `vehicleError` 为空，(S6)(S37a) 轴荷为正，两种先验可算），否则 `validationError()` 非空。`memory` 中可用的条目被采用（标为有效但不可用的计入 `rejectedMemoryEntries`，`valid` 为 false 的不计）；当前构型有可用条目时按 (S40a) 迁移到名义轴荷起步（轴荷相同也加 \((s_cD_i)^2\)），否则从先验起步；再施加第 9.3 节的下限。`config`、`memory` 缺省为默认配置与空记忆 |
| `validationError()` | 空串表示可用；非空时其余调用都不起作用 |
| `setConfiguration(configuration)` | 构型改变时：记下离开构型的最新融合值；车辆回到名义半挂车；牵引车两轴从新构型的记忆（没有时从刚离开的构型）按 (S40a) 迁移，半挂车从先验（`rememberSemitrailer` 且记忆有半挂车时从记忆）；清空回归与窗口缓存，`configurationChanges` 加 1，开始新一代。构型不变时不起作用 |
| `setTotalMass(totalMass)` | 总质量估计 [kg]。非有限或 ≤ 0 时拒收；不带挂时忽略；带挂时按 (S40b) 求 \(m_2\)、\(I_2\)，某根轴的静载荷相对已应用的轴荷变化 ≥ `loadChangeThreshold` 才应用：按 (S40) 迁移起点值、已发布坐标与融合值并增加方差，清空回归（窗口缓存保留），重启，`payloadChanges` 加 1，开始新一代。新轴荷不为正、先验 \(D_{i,\rm A}\) 不可算或迁移后的已发布坐标不可行时拒收 |
| `addSample(sample)` | 非有限或时刻不晚于上一个被接收的采样时拒收；车速 ≤ 0 的采样照收（含它的窗口不可解，同库） |
| `addLidar(packet)` | 非有限时拒收；不带挂时忽略；可以乱序 |
| `poll(time)` | 一次调用完成 `takeJob(time)`、`runJob`、`handBack`、`publish(time)`，即库的 `poll`；有发布时返回 `OnlineIdentifierUpdate` |
| `takeJob(time)`、`runJob(job)`（静态）、`handBack(outcome)`、`publish(time)` | 异步窗口求解，见下文 |
| `status()` | 状态，见下文 |
| `vehicle()` | 当前车辆：名义牵引车与已应用的 \(m_2\)、\(I_2\)（不带挂时为 0）；与发布的刚度一起交给 MPC（第 9.7 节）。对应库的 `parameters()`（`csi::Vehicle` 没有刚度字段） |
| `memory()` | 两种构型的记忆，当前构型的条目为最新融合值（第 9.5 节第 3 步）；不可用时为空 |
| `importMemory(memory)` | 其中可用的条目覆盖该构型已有的条目（标为有效但不可用的计入 `rejectedMemoryEntries`，不覆盖）；含当前构型的可用条目时像构造函数一样按 (S40a) 迁移到当前轴荷重新起步；每次调用都开始新一代 |

**状态 `OnlineIdentifierStatus`。** `configuration`；`semitrailerMass`（已应用的 \(m_2\)，不带挂为 0）[kg]；已发布的 `coordinates` 与 `stiffness`；`gradients`（最近一次评估的回归）；
`slipLevelVariance`（当前 \(\operatorname{Var}\ell\)）；计数 `publications`、`windowSolves`（取走的窗口任务数）、`windowAccepted`（被评估采用的窗口解）、`configurationChanges`、
`payloadChanges`；`lastEvaluationTime` [s]；异步相关的 `discardedWindows`（丢弃的窗口结果）、`generation`（代次）、`windowComputeSeconds`（交回的全部结果的求解耗时之和）[s]
与 `lastWindowComputeSeconds` [s]；拒收计数 `rejectedSamples`（非有限或时刻不递增）、`rejectedPackets`（非有限）、`rejectedMasses`（非有限、≤ 0，或新轴荷、先验 \(D_{i,\rm A}\) 不可算、迁移后不可行）、
`rejectedMemoryEntries`（标为有效但不可用的记忆条目）、`rejectedEvaluations`（`publish` 或 `poll` 的时刻非有限）。

**记忆与持久化。** `StiffnessMemoryEntry` 为 `valid`、`loads`（\(W_{1f},W_{1r},W_{2r}\) [N]）、`slip`（\(D_{1f},D_{1r},D_{2r}\) [rad·s²/m]）与 `variance`（各 \(D_i\) 的方差
[(rad·s²/m)²]），不带挂条目的第三项为 0；`OnlineIdentifierMemory` 由 `tractorOnly` 与 `semitrailer` 两个条目组成。含义与第 9.6 节相同：当前构型的条目由最新融合值的坐标方差按对角映射；
另一构型的条目取最近一次离开它时记下的值与 `importMemory()` 传入的可用条目中较晚的一个，两者都没有时为构造时传入的可用条目（没有则无效）。
下电前保存 `memory()`：每个条目 1 个布尔量与 9 个 `double`，按 IEEE 754 二进制保存可使回读值逐位不变（文本格式须至少 17 位有效数字）。
上电时传给构造函数，或对运行中的辨识器调用 `importMemory()`。`valid` 为 true 的条目在使用前检查：各项有限、方差非负；带挂条目的三个轴荷与 \(D_i\) 都为正
（与 `rememberSemitrailer` 无关），不带挂条目的前两项为正、第三项非负；先验轮胎模型在这些轴荷下给出有限的 \(D_{i,\rm A}\)，带挂三项、不带挂前两项为正（(S40a) 要除以它）。
不合格的条目计入 `rejectedMemoryEntries`，当作没有条目：构造时若是起步构型的条目，从先验起步；若是另一构型的，切换进入该构型时按 (S40a) 从刚离开的构型迁移；
`importMemory()` 中不合格的条目不覆盖已有的条目，也不使当前构型重新起步。离线标定换算成记忆条目的方法见第 9.6 节、第 12.2 节第 7 步（带挂）与附录 D.4 第 7 步（不带挂）。

**异步窗口求解。** 一次评估里的窗口求解占绝大部分计算（本机平均每次约 28 ms，F.3）。`poll(time)` 在调用内完成它；异步使用时分四步：

1. `takeJob(time)`：在 `time` 应当评估（条件同 `publish`）、距上次取任务至少 `windowPeriod`、并满足第 9.4 节的窗口门限（窗口内至少 40 个采样、首尾跨度 ≥ 0.8 `windowLength`、
   原始加速度计读数的标准差 ≥ `windowMinimumAccelerationStd`）时，返回一个自包含的任务并计一次 `windowSolves`，否则返回空。任务 `OnlineWindowJob` 含 `generation`、
   `sequence`（按取走的顺序为 1、2、…）、`configuration`、`time`、`vehicle`（含已应用的 \(m_2\)）、`prediction`、`scoring`、`lidarDelay`、`informationGain`、
   起点 `start`（当前回归按 (S39) 融合后的候选坐标，\(\ell\) 为上次发布值）及其方差 `variance`（窗口求解的先验，相关被忽略），以及窗口内的 `samples` 与缓存中的全部 `lidar`
   （按收到的顺序；不带挂时为空）。
2. `runJob(job)`：静态函数，只读参数，返回 `OnlineWindowOutcome`：`accepted`（收敛、后验 \(\sigma_\ell\) 小于 `informationGain` 乘起点的 \(\sigma_\ell\)、且解可行）；
   `coordinates` 与 `variance`（接受时为解及其 (B36b) 后验方差，否则为起点值；不带挂时 `variance[1]` 总是起点值）；`solved`（数据与滤波器可用且 Fisher scoring 没有失败，F.1）、`converged`、`iterations`、
   `evaluations`（准则 (B27) 的评估次数）与 `computeSeconds`（`std::chrono::steady_clock` 测得的耗时 [s]）。
3. `handBack(outcome)`：结果的代次或构型与当前不同、序号不大于已交回的最新序号或大于已取任务数时被丢弃（`discardedWindows` 加 1）；否则成为下一次评估的窗口候选，
   此前仍在等待的结果被丢弃并计数。每个交回的结果（含被丢弃的）都计入 `windowComputeSeconds` 与 `lastWindowComputeSeconds`。
4. `publish(time)`：评估（第 9.5 节）：先按 (S39) 融合；有等待的结果时取用并清除它，被接受的解整体换掉候选（第 9.5 节第 2 步）；再检查可行性、限幅并决定是否发布。

代次 `generation` 在构型切换、应用一次质量估计和导入记忆时加 1，等待中的结果随之作废。

**线程约定。** 一个辨识器只属于一个线程（控制任务），它的成员函数不得并发调用。`runJob` 是静态函数，只读它的参数，可以在任何线程上运行，也可以几个同时运行，
其间控制任务照常调用辨识器；任务与结果在线程之间的传递由调用方自己同步（例如互斥量保护的单槽队列）。

**一个控制周期内的调用顺序：**

```text
setConfiguration(c); setTotalMass(m); addSample(sample); addLidar(packet) ...   先送入本周期的输入，构型在最前
if (auto job = takeJob(now))       把 *job 交给后台线程，在那里 outcome = runJob(*job)
if (后台已算完一个 outcome)          handBack(outcome)
if (auto update = publish(now))    使用 update->stiffness 与 vehicle()
```

`setConfiguration` 必须在本周期的 `addSample`、`addLidar` 之前：构型改变时清空回归与窗口缓存，放在后面会丢掉本周期的采样（挂接时本周期的雷达帧也已按不带挂被忽略）。
`takeJob(now)` 必须在同一周期的 `publish(now)` 之前调用：`publish` 评估后更新评估时刻，同一 `now` 已没有到期的评估，`takeJob` 不再给任务。
结果在其所属周期的 `publish(now)` 之前交回时，发布与 `poll(now)` 逐位相同；晚交回的结果在代次不变时由交回后的下一次评估采用，其起点是取任务时的融合值。

**与库的有意差别。**

1. 不抛异常（F.1）。库在构造时配置非法、惯量非正或轴荷不可算，`setTotalMass` 收到非有限或非正值，`addSample` 时间倒退时抛 `std::invalid_argument`（第 9.8.1 节第 4 条）；
   这里由 `validationError()` 报告，或拒收并计数。
2. 输入检查更严：采样须有限且时刻严格递增（库接受非有限值与重复时刻，第 9.8.1 节第 3 条）；非有限的雷达帧被拒收（库的回归忽略它，但它进入窗口缓存）；
   质量估计在新轴荷不为正、先验 \(D_{i,\rm A}\) 不可算或迁移后的已发布坐标不可行时被拒收；`publish`、`poll` 的时刻非有限时不评估。
3. 记忆条目在使用前检查（库不检查，第 9.8.1 节第 5 条）；新增 `importMemory()`。
4. 退化情形：构造、构型切换或导入记忆时迁移得到的坐标不可行或刚度非有限，改从先验起步；不带挂的等效轴距 (S37c) 不可算时回归保留上一次的值（库的 `setWheelbases` 抛异常），
   带挂时 (S14) 的结果非有限则用几何臂长。
5. 异步接口、代次与新增的状态计数（上文）；`windowSolves` 为取走的任务数，`windowAccepted` 为被评估采用的窗口解，同步使用时都与库相同。
6. `vehicle()` 代替 `parameters()`；`Sample` 的字段顺序与库的 `LateralSample` 不同，坐标与轴荷用 `Vec3`（附录 D.2）。
7. 配置：没有 `gradient.lidarDelay` 与 `prediction.shareOffsetsAcrossSegments`；`scoring` 参与 `validationError()`（上文）。
8. 实现：窗口问题是单段、时延固定的专用类 `detail::CoupledWindowProblem`、`detail::TractorWindowProblem`（对应库的 `PredictionErrorProblem`、`TractorPredictionErrorProblem`），
   Fisher scoring 为 `detail::fisherScoring`；数值逐步相同。

### F.3 验证

**自测程序**（`online_stiffness_identifier_test.cpp`，只用标准库，含 `<thread>`）。真值是线性模型：不带挂用 (S37b)、带挂用 (K27)，加上横坡场 \(g_{\rm b}\) 后以 2 ms 步长 RK4 积分，
转角取在横坡上保持目标曲率的稳态值；真实轮胎按 (B1)–(B3) 取与通用先验不同的侧偏系数（6.1、6.2、5.3 rad⁻¹，先验 5.7）与载荷敏感性（−0.15、−0.25、−0.25，先验 −0.2）。
车辆为第 3.2 节的算例（\(m_1=8\) t，名义 \(m_2=18\) t，\(\lambda_{2r}=1.0696\) m）。传感器 20 Hz：转角零偏 0.12°、噪声 0.02°；陀螺零偏 0.15°/s、噪声 0.1°/s；
加速度计读比力（横坡是重力，不被感受），比例 1.0589、零偏 0.04 m/s²、噪声 0.05 m/s²；车速噪声 0.02 m/s；雷达 10 Hz，零偏 0.3°、噪声 0.5°，时延在 100–400 ms 均匀分布，
只记到达时刻。路线由若干块组成：6 s 直行（车速换成该块的 14–22 m/s，±2% 的路拱换边）加 30 s 机动（准稳态台阶、伪随机、正弦、稳态弯道轮换）；
每种机动都另加与目标侧向加速度成比例的超高（1.4 m/s² 时 2.5%），最大值台阶为 2.5%，正弦与弯道约 2.7%，伪随机更大（默认种子下约 7.3%）。
四个阶段依次为不带挂（12 块）、挂 18 t（12 块）、不带挂（8 块）、挂 26 t（12 块），阶段之间隔 60 s。总质量估计在挂接 30 s 后每秒一次，初值偏高 12%，以 40 s 时间常数收敛到真值。
配置为默认值加静止陀螺零偏（`gradient.yawRateBias`、`prediction.initialOffsets[1]` 取真值，`prediction.yawRateBiasStd` 为 0.02°/s），加速度计不标定（比例 1、零偏 0）。

31 项检查分三组：

1. **非法输入**（11 项）：非有限、更早或重复的采样（4 个）、非有限的雷达帧（2 个）、非有限或非正的质量（3 个）、非有限的评估时刻（1 个）被拒收并计数；不带挂时质量估计被忽略；
   非法配置（`scoring.initialDamping` 为 0）由 `validationError()` 报告，此时不发布、不给任务、NaN 采样不计入 `rejectedSamples`、`memory()` 没有有效条目；
   \(m_2\) 为 NaN、胎数为 0 只检查 `validationError()` 的说明；损坏的记忆条目（构造与导入各 2 个）被忽略并计数，构造后从先验起步，导入后带挂条目仍无效；
   不可用的窗口数据（含一个车速为 0 的采样、`scale` 长度不符、只有一个采样）不求解、不接受；没有异常抛出（这一组包在 try/catch 中检验）。
2. **场景**（16 项）：首次发布等于不带挂先验，挂接时 \(C_{2r}\) 从带挂先验起步（相对差 \(10^{-12}\) 以内）；每个阶段结束时最差单轴误差 < 6% 且 < 先验误差的 0.6 倍（4 项）；
   每个阶段回归有效，窗口有接受也有拒绝；两个带挂阶段都应用了质量估计，阶段末 \(m_2\) 与真值相差 < 6%；非重启发布之间的单轴步长 ≤ 5%；摘挂按记忆重启，重新挂接按 (S40a) 迁移、
   \(C_{2r}\) 从先验（相对差 \(10^{-12}\) 以内）；窗口任务在工作线程上计算、立即交回时，全部发布与 `poll()` 逐位相同；结果晚 1 s（20 个周期）交回时求解次数不变、至少 4 个解被采用、
   丢弃的不到四分之一，阶段末最差误差 < 6%；以 `memory()` 构造（上电）时按 (S40a) 迁移到名义轴荷，另一构型的条目逐位保留；`importMemory()` 之后的发布与以同一记忆构造的辨识器
   逐位相同（150 s，代次多 1）。
3. **过时结果**（4 项）：结果交回之前构型切换或应用了质量估计、结果交回之后（被评估采用之前）导入记忆、两个任务按相反顺序交回，各恰好丢弃 1 个结果。

默认种子（2031）下的结果（误差为绝对值；本机 GCC 13.2，`-O3`）：

| 阶段 | 先验误差 \(C_{1f}/C_{1r}/C_{2r}\) [%] | 阶段末误差 [%] | 窗口接受 / 求解 |
|---|---|---|---|
| 不带挂 | 4.5 / 11.1 / — | 1.6 / 4.6 / — | 3 / 21 |
| 挂 18 t | 4.5 / 9.0 / 4.7 | 1.7 / 2.3 / 2.5 | 7 / 20 |
| 不带挂 | 4.5 / 11.1 / — | 2.3 / 4.0 / — | 3 / 13 |
| 挂 26 t | 4.5 / 7.8 / 5.4 | 1.9 / 0.6 / 0.8 | 5 / 20 |

共 60 次发布，窗口 18 / 74；晚交回时 17 / 74，丢弃 2 个；窗口求解平均 27.8 ms。全部通过时输出 "All online identifier checks passed." 并返回 0，本机约 7 s。
可选的命令行参数替换噪声种子：种子 1、7、12345 也全部通过。本仓库把它注册为 CTest 目标 `truck_standalone_online_tests`：只编译自测程序（及它包含的两个头文件），
除线程库外不链接任何库。

**与库的等价**（本仓库 `truck_stiffness_tests` 中的 `testStandaloneOnlineMatchesLibrary`，需要库与第 10 章的真值车）。默认配置逐字段相同（F.2）。第 9.9 节的挂接切换场景缩短为 1/4
（不带挂 150 s、挂 18 t 300 s、不带挂 150 s、挂 30 t 300 s；完整真值车、量产传感器、高速公路行驶与第 9.9 节的总质量估计），并在最后一次挂接开头插入 10 s 停车
（车速为 0 的采样，使含停车的窗口不可解：库抛异常后视为不接受，独立实现给出 `solved == false`）。同一输入同时送入库的辨识器、经 `poll()` 的独立实现与经
`takeJob`/`runJob`/`handBack`/`publish` 的独立实现，比较每个周期的发布（有无、时刻、构型、三个标志、刚度与坐标）、每个阶段末的状态（计数、评估时刻、\(m_2\)、\(\operatorname{Var}\ell\)、
已发布值与三个回归拟合）与记忆；然后把记忆分别传给新构造的辨识器与 `importMemory()`，再比较 150 s。另以 `rememberSemitrailer`、标定过的加速度计与 0.4 m 的 IMU 杆臂重复一遍（不插停车，不做上电）。
断言的容差为相对 \(10^{-9}\)；本机（GCC 13.2，`-O3`）实测所有比较量的最大相对差为 0，即逐位相同。场景覆盖 45 次发布、31 次窗口求解（13 次接受、1 次不可解）、7 次换载、
3 次构型切换，异步路径没有丢弃结果（变体：48 次发布、31 次求解、13 次接受）。

**编译警告。** CMake 以 `-Wall -Wextra -Wpedantic`（MSVC 为 `/W4 /permissive-`）编译独立实现的自测目标。本机 GCC 13.2 另加 -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast
-Wuseless-cast -Wdouble-promotion -Wnull-dereference -Wduplicated-cond -Wlogical-op 等选项编译两个头文件与两个自测程序，没有警告；头文件也能以 -fno-exceptions -fno-rtti 编译
（自测程序用 try/catch，需要异常）。本机只用 GCC 验证过。

**单出口。** 逐个检查了两个头文件与两个自测程序中的 `return`：每个都是其函数或 lambda 体的最后一条语句（单行 lambda 的 `{ return ...; }` 也是）；头文件中没有 `throw`、`try`、`catch`。

### F.4 迁移到其他工程

1. **拷贝与自测。** 把 `cornering_stiffness_identifier.hpp` 与 `online_stiffness_identifier.hpp` 放在同一目录（后者以 `#include "cornering_stiffness_identifier.hpp"` 引用前者），
   连同两个自测程序拷入目标工程，以 C++17 编译并运行，例如 g++ -std=c++17 -O2 -pthread online_stiffness_identifier_test.cpp（MSVC 的命令行为
   cl /std:c++17 /O2 /EHsc online_stiffness_identifier_test.cpp），应输出 "All online identifier checks passed." 并返回 0；附录 D 的自测按附录 D.4 第 1 步。
   结果只在同一工具链内逐位可复现（第 6.6 节）：换工具链时 F.3 表中的数值可能略有不同，判据留有余量，可再用几个种子复核。
2. **车辆。** `Vehicle` 填牵引车的 \(m_1,I_1,a_1,b_1,d_1,\lambda_{1r}\) 与名义半挂车的 \(m_2,I_2,a_2,b_2,\lambda_{2r}\)；半挂车几何用名义值，\(I_2\) 随 \(m_2\) 等比缩放
   （第 9.1、9.7 节；有轴荷信号或挂车资料时据此给出名义半挂车）。不带挂起步时半挂车字段也必须有效。目标工程已有自己的 (K27)、(S37b) 实现时，按附录 D.4 第 2 步与
   `model()`、`tractorModel()` 比较。
3. **配置。** 按传感器规格填量测噪声（`prediction.yawRateNoiseStd`、`accelerationNoiseStd`、`lidarNoiseStd`）、`lidarDelay`（规格的平均时延）、`gradient.lidarDelayJitter`
   （时延分布的半宽）、`prediction.lidarDelayJitterStd`（(B23)）与 `prediction.imuLeverArm`，做法同第 9.8 节的示例（命名空间换成 `csi`，`parameters()` 换成 `vehicle()` 与发布的刚度）；
   `prediction.delayLower`、`prediction.delayUpper`（默认 0、0.6 s）是时延的允许区间：到达时刻减去区间内任一时延都落在窗口内的雷达帧才进入窗口（附录 B.3.8），
   `lidarDelay` 须在区间内，否则 `validationError()` 非空。轮胎数据填 `prior`（附录 B.1.4、B.6）。
   有离线标定（附录 D）时把 \(\hat c_a,\hat b_a\) 填入 `gradient.accelerometerScale`、`gradient.accelerometerBias`、`prediction.accelerometerScale`、`prediction.initialOffsets[2]`，
   时延填入 `lidarDelay`。构造后检查 `validationError()` 为空。
4. **静止陀螺零偏。** `gradient.yawRateBias` 与 `prediction.initialOffsets[1]` 在构造时固定：每次上电在第一次持续 ≥ 30 s 的停车中取横摆角速度均值（附录 B.2.6）后再构造辨识器，
   `prediction.yawRateBiasStd` 取其精度（例如 0.02°/s）；做不到时用上次保存的值。运行中要换用新的零偏时，以旧辨识器的 `memory()` 与新配置构造新的辨识器（相当于一次上电）。
5. **挂接信号去抖。** 每次构型切换都清空回归与窗口缓存并开始新一代（等待中的窗口结果作废），所以挂接信号先去抖，新状态持续数秒后再调用 `setConfiguration`（第 9.8.1 节第 2 条）。
6. **总质量估计。** 只送已收敛的、本次挂接之后的估计：每次被应用的变化都清空回归并开始新一代（第 9.6 节）。不带挂时被忽略；相对已应用轴荷的变化不足 `loadChangeThreshold`（5%）的估计不应用；
   \(m_2\) 截断在 [`minimumSemitrailerMass`, `maximumSemitrailerMass`] 内。用 `status()` 的 `payloadChanges`、`semitrailerMass` 与 `rejectedMasses` 监视。
7. **记忆持久化。** 下电前保存 `memory()`（格式见 F.2），存储时加校验（例如 CRC），读失败时传空的 `OnlineIdentifierMemory`；上电时传给构造函数。被拒收的条目计入
   `rejectedMemoryEntries` 并当作没有条目（F.2）：起步构型从先验起步，另一构型在切换进入时按 (S40a) 从刚离开的构型迁移。有附录 D 的离线标定时，带挂条目取 `valid` 为 true、
   `loads` 为标定时的 `axleLoads(vehicle)`、`slip` 为 \((K_{\rm us}+\ell,\ \ell,\ \ell-K_{\rm ar})\)、`variance` 为 \(D_i^2\) 乘 `relativeStd` 对应分量的平方（第 12.2 节第 7 步）；
   半挂车仍从先验起步，除非 `rememberSemitrailer` 为 true。不带挂的离线标定（附录 D.4 第 7 步）换算成不带挂条目：`valid` 为 true、`loads` 为 `tractorOnlyAxleLoads(vehicle)`、
   `slip` 为 \((K_{\rm us}+\ell,\ \ell,\ 0)\)、`variance` 为 \(D_{1f}^2\)、\(D_{1r}^2\) 分别乘 `relativeStd[0]`、`relativeStd[1]` 的平方与 0（`relativeStd[2]` 为 NaN，
   第三项按带挂的写法乘出的是 NaN，条目会被拒收）。
8. **ECU 上的异步运行。** 控制任务每个周期按 F.2 的顺序调用（先送构型，再送质量估计、采样与雷达帧，然后 `takeJob`、`handBack`、`publish`），低优先级的后台任务执行 `runJob`。每 `windowPeriod`（20 s）至多取一个任务；
   本机每次约 28 ms，目标机上的耗时由 `status().lastWindowComputeSeconds` 给出；结果最好在 `publishPeriod`（5 s）内交回，晚交回的结果由之后的评估采用。`discardedWindows`
   正常只在构型切换、换载或导入记忆附近增加。窗口缓存约为 `windowLength` + 1 s 的数据（20 Hz 采样、10 Hz 雷达时约 820 个采样与 410 帧），每个任务复制一个窗口（约 40 KB）。
   控制任务中的 `addSample`、`addLidar`、`takeJob` 与后台的 `runJob` 都在堆上分配（`std::deque`、`std::vector`；`runJob` 的车速档缓存 `std::map` 随窗口内 0.01 m/s 车速档的个数增长），
   实时性要求高时应预留内存或换成固定容量的容器；目标平台须提供 `std::chrono::steady_clock`。
9. **使用发布值。** `publish`（或 `poll`）返回值非空时，用 `update->stiffness` 与 `vehicle()` 按构型重建 (K27) 或 (S37b) 及其下游模型（不带挂时 \(C_{2r}\)、\(m_2\)、\(I_2\) 为 0）：
   MPC 必须使用辨识器的同一组参数（第 9.7 节）。`restarted` 为 true 的发布以起点值（而不是上次发布值）为步长限幅的参照（第 9.5 节第 4 步），相对上次发布值可能有较大的跳变。
10. **验收。** 两个自测在目标工具链上通过；回放实车数据：输入干净时 `rejectedSamples` 等拒收计数为 0；相邻两次非重启发布的单轴相对步长 ≤ `maximumRelativeStep`；
    公共道路上窗口接受率约 4%–13%（第 9.9 节）；同一段数据经 `poll()` 与经异步接口（结果在所属周期内交回）的发布逐位相同；其余按第 12.2 节第 8 步的回放判据。
    能使用本库时，运行 `testStandaloneOnlineMatchesLibrary`。

### F.5 头文件 `online_stiffness_identifier.hpp`

```cpp
// online_stiffness_identifier.hpp
//
// Online identification of the axle cornering stiffnesses of a tractor that
// runs with a semitrailer or alone (docs/5, chapter 9), built on
// cornering_stiffness_identifier.hpp. It needs no offline calibration: it
// starts from the tyre-data prior (appendix B.1) and reads production signals
// only, plus the coupling state and a total-mass estimate.
//  1. Per configuration, forgetting least squares of the steady-state
//     gradients (S38) on quasi-steady records (K_us; K_ar only with the
//     semitrailer), fused with the start values of the configuration (S39).
//  2. Window prediction-error solves on excited stretches move the slip level
//     l (section 9.4): an augmented Kalman filter on (K27) with the lidar
//     (appendix B.3), alone on (S37b), refined by Fisher scoring (B.4.1).
//  3. Rate-limited, bounded publication of C1f, C1r (and C2r) for the current
//     loads (section 9.5).
// A coupling change starts the tractor's D1f, D1r from their memory in the
// new configuration, or from the configuration just left, carried to the new
// loads (S40a); a coupled semitrailer starts from the prior. The semitrailer
// mass is the total-mass estimate minus the tractor's (S40b), and a payload
// change carries the estimate (S40). memory() and importMemory() keep what
// was learned across power cycles.
//
// A window solve takes tens of milliseconds on a desktop and much longer on
// an ECU. poll() runs it inside the call, as the reference implementation
// does. Asynchronously, takeJob(time) snapshots the solve that the evaluation
// at `time` is due to run, runJob() computes it, handBack() makes the outcome
// the window candidate of the next evaluation, and publish(time) runs the
// evaluation; poll(time) is the four in one call. An outcome handed back
// before publish(time) of its own cycle gives exactly what poll(time) gives;
// one that comes back later is used by the next evaluation, unless the
// generation changed since its job was taken (a configuration change, an
// applied mass estimate or a memory import). One control cycle:
//   identifier.setConfiguration(state);  // then setTotalMass, addSample, addLidar
//   if (auto job = identifier.takeJob(now)) { post *job to a worker; }
//   if (an outcome of runJob() is ready) { identifier.handBack(outcome); }
//   if (const auto update = identifier.publish(now)) { use update->stiffness; }
// setConfiguration() must come before addSample() and addLidar() of the same
// cycle (a change clears the regression and the window buffers), takeJob(now)
// before publish(now).
//
// Threading: an identifier belongs to one thread, the control task; none of
// its members may be called concurrently. runJob() is static and reads only
// its argument, so jobs may run on any thread, also several at once, while
// the control task goes on; pass jobs and outcomes between the threads with
// your own synchronization.
//
// C++17 standard library only, header only, no early return, no exceptions:
// invalid samples, packets, masses and memory entries are rejected and counted
// in the status; an invalid configuration or vehicle is reported by
// validationError(), and then nothing is accepted or published. The numerics
// follow the reference implementation step by step.
#pragma once

#include "cornering_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace csi {

// ---- Configuration ----------------------------------------------------------

// Steady-state gradient regression of appendix B.2 on quasi-steady records:
//   z1 = delta_m - L1,eq (r1_m - b_r) / U = delta0 + K_us a   (B6)
//   z2 = phi_m   - Lar,eq (r1_m - b_r) / U = phi0  + K_ar a
// with a = (a_m - bias) / scale (B11). The nominal lidar delay of the
// articulation records is OnlineIdentifierConfig::lidarDelay.
struct GradientRegressionConfig {
    // Quasi-steady gate on the trailing window [t - steadinessWindow, t].
    double steadinessWindow{1.5};                             // [s]
    double maximumYawRateSpread{0.6 * 0.017453292519943295};  // [rad/s]
    double maximumAccelerationSpread{0.3};                    // [m/s^2]
    double maximumSpeedSpread{0.5};                           // [m/s]
    double minimumSpeed{8.0};                                 // [m/s]
    double maximumLateralAcceleration{2.2};                   // linear-tyre range [m/s^2]
    // An articulation record also needs the gate to hold from
    // articulationSettling before its window to lidarDelayJitter after its
    // nominal scan instant.
    double articulationSettling{1.0};  // [s]
    double lidarDelayJitter{0.15};     // half range [s]
    double decimation{0.25};           // at most one steering record per interval [s]
    double forgettingTime{std::numeric_limits<double>::infinity()};  // T_f; infinity: batch [s]
    double accelerometerScale{1.0};
    double accelerometerBias{0.0};  // [m/s^2]
    double yawRateBias{0.0};        // known gyro bias, e.g. from a standstill [rad/s]
    // A fit is valid with this much total weight and this much on each side
    // (|a| above sideThreshold).
    double minimumWeight{20.0};
    double minimumSideWeight{5.0};
    double sideThreshold{0.3};  // [m/s^2]

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// The online regression forgets with T_f = 600 s (S38).
[[nodiscard]] inline GradientRegressionConfig defaultOnlineGradient() {
    GradientRegressionConfig config;
    config.forgettingTime = 600.0;
    return config;
}

// Augmented Kalman filter of the window solves (appendix B.3; alone section
// 9.4): (K27) or (S37b), the bank field g_b and the offsets
// [delta0, b_r, b_a, phi0] (alone without phi0).
struct PredictionErrorConfig {
    double yawRateNoiseStd{0.1 * 0.017453292519943295};  // [rad/s]
    double accelerationNoiseStd{0.05};                   // [m/s^2]
    double lidarNoiseStd{0.5 * 0.017453292519943295};    // [rad]
    // Spread of the true lidar delay around lidarDelay; inflates the lidar
    // variance by phiDot^2 jitter^2 (B23). [s]
    double lidarDelayJitterStd{0.0866};
    bool useAccelerometer{true};
    double accelerometerScale{1.0};  // c_a of (B26)
    double imuLeverArm{0.0};         // IMU ahead of the tractor CG [m]
    // Continuous process-noise densities (B21). They must stay at the level
    // of genuine model error (appendix B.7.4); public roads need the larger
    // bank density of defaultOnlinePrediction().
    double disturbanceDensity{1.0e-4};         // [(m/s^2)^2/s]
    double lateralVelocityDensity{1.0e-4};     // [m^2/s^3]
    double yawRateDensity{1.0e-6};             // [rad^2/s^3]
    double semitrailerYawRateDensity{1.0e-6};  // [rad^2/s^3]
    // Initial standard deviations of a window (B.3.5).
    double initialLateralVelocityStd{0.3};  // [m/s]
    double initialYawRateStd{0.02};         // [rad/s]
    double initialArticulationStd{0.05};    // [rad]
    double initialDisturbanceStd{0.3};      // [m/s^2]
    // Offsets delta0 [rad], b_r [rad/s], b_a [m/s^2], phi0 [rad].
    Vec4 initialOffsets{};
    double steeringOffsetStd{0.5 * 0.017453292519943295};
    double yawRateBiasStd{0.5 * 0.017453292519943295};
    double accelerationBiasStd{0.2};
    double lidarOffsetStd{3.0 * 0.017453292519943295};
    double minimumSpeed{3.0};  // slower records enter neither update nor cost [m/s]
    // A lidar packet is used when arrival - tau lies inside the window for
    // every tau in [delayLower, delayUpper].
    double delayLower{0.0};  // [s]
    double delayUpper{0.6};  // [s]

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// Public roads, where the bank changes along the route (section 9.4).
[[nodiscard]] inline PredictionErrorConfig defaultOnlinePrediction() {
    PredictionErrorConfig config;
    config.disturbanceDensity = 2.0e-3;
    return config;
}

// Damped Fisher scoring (B31)-(B36b).
struct ScoringOptions {
    int maximumIterations{25};
    double initialDamping{1.0e-3};
    double costTolerance{1.0e-8};  // relative
    double stepTolerance{1.0e-4};  // in units of `scale`
    // Empty, or one entry per window parameter: (K_us, K_ar, l) with the
    // semitrailer, (K_us, l) alone; a vector of another size makes every
    // window solve of that configuration fail, as in the reference. An empty
    // scale is the start standard deviations; it sets the difference steps.
    std::vector<double> scale;
    std::vector<double> lower;
    std::vector<double> upper;
    double finiteDifferenceStep{1.0e-3};  // relative to scale (B31)

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// Defaults of docs/5 sections 9.3-9.6.
struct OnlineIdentifierConfig {
    GradientRegressionConfig gradient{defaultOnlineGradient()};
    // Floors of the start standard deviations of K_us and K_ar, so that the
    // regression can always move them (S39). [rad s^2/m]
    double understeerGradientStdFloor{0.05 * 0.017453292519943295};
    double articulationGradientStdFloor{0.05 * 0.017453292519943295};
    // Floor on the regression standard deviation, against over-confident
    // fits of correlated records. [rad s^2/m]
    double regressionStdFloor{0.01 * 0.017453292519943295};

    double publishPeriod{5.0};             // evaluation cadence [s]
    double minimumRelativeChange{0.01};    // publish threshold per axle
    double maximumRelativeStep{0.05};      // per publication per axle
    double maximumRelativeDeviation{0.5};  // from the start value at the current loads

    bool windowEnabled{true};
    double windowLength{40.0};                 // [s]
    double windowPeriod{20.0};                 // [s]
    double windowMinimumAccelerationStd{0.3};  // excitation gate [m/s^2]
    // A window solve is accepted when it shrinks std(l) below this fraction
    // of its start value.
    double windowInformationGain{0.7};
    PredictionErrorConfig prediction{defaultOnlinePrediction()};
    ScoringOptions scoring{};
    double lidarDelay{0.25};  // nominal (mean) lidar delay [s]

    // Tyre data: start values and load sensitivity (B1)-(B5), (S40).
    StiffnessPriorConfig prior{};
    // Total-mass estimates whose axle loads differ from the applied ones by
    // less than this are not applied. [-]
    double loadChangeThreshold{0.05};
    // Relative standard deviation added to each D_i by a payload change (S40)
    // and to the tractor's D1f, D1r by a coupling change (S40a). [-]
    double loadChangeRelativeStd{0.05};
    double configurationChangeRelativeStd{0.10};
    // Start a coupled semitrailer from the estimate of the previous coupling
    // instead of the prior; only when it is known to be the same one.
    bool rememberSemitrailer{false};
    // Clamp of (total mass - m1) (S40b). [kg]
    double minimumSemitrailerMass{2000.0};
    double maximumSemitrailerMass{50000.0};

    // Empty when usable.
    [[nodiscard]] std::string validationError() const;
};

// ---- Output, memory and window jobs -------------------------------------------

// z = offset + gradient x by weighted least squares (B7), (B8).
struct LinearFit {
    double offset{};
    double gradient{};
    Mat2 covariance{};  // of [offset, gradient] from the residual variance
    double residualStd{};
    double weight{};  // sum of the forgetting weights
    double leftWeight{};
    double rightWeight{};
    bool valid{};
};

struct GradientEstimate {
    LinearFit steering;      // offset delta0 [rad], gradient K_us [rad s^2/m]
    LinearFit articulation;  // offset phi0 [rad], gradient K_ar [rad s^2/m]
    // a_m = bias + scale U r1 on the steering records (B11); meaningful on a
    // flat road only.
    LinearFit accelerometer;
};

// D_i = W_i / (g C_i) with its variance at the axle loads it was estimated
// for (section 9.6). Alone the semitrailer entries are zero.
struct StiffnessMemoryEntry {
    bool valid{};
    Vec3 loads{};     // W1f, W1r, W2r [N]
    Vec3 slip{};      // D1f, D1r, D2r [rad s^2/m]
    Vec3 variance{};  // [(rad s^2/m)^2]
};

// What was learned in each configuration: store memory() at power-down and
// pass it to the constructor or to importMemory() at the next start.
struct OnlineIdentifierMemory {
    StiffnessMemoryEntry tractorOnly{};
    StiffnessMemoryEntry semitrailer{};
};

struct OnlineIdentifierUpdate {
    double time{};  // of the evaluation [s]
    VehicleConfiguration configuration{};
    Stiffness stiffness{};  // semitrailer zero alone
    Vec3 coordinates{};     // K_us, K_ar, l (S12); K_ar zero alone
    bool steadyStateUsed{};
    bool windowUsed{};
    // First publication after the start, a coupling change, an applied mass
    // estimate or a memory import.
    bool restarted{};
};

struct OnlineIdentifierStatus {
    VehicleConfiguration configuration{};
    double semitrailerMass{};      // applied m2, zero alone [kg]
    Vec3 coordinates{};            // published
    Stiffness stiffness{};         // published
    GradientEstimate gradients{};  // of the last evaluation
    double slipLevelVariance{};
    std::size_t publications{};
    std::size_t windowSolves{};    // window jobs taken
    std::size_t windowAccepted{};  // window solutions used by an evaluation
    std::size_t configurationChanges{};
    std::size_t payloadChanges{};
    double lastEvaluationTime{};  // [s]
    // Outcomes of an older generation, or superseded before an evaluation used them.
    std::size_t discardedWindows{};
    // Increments on every configuration change, applied mass estimate and
    // memory import.
    std::uint64_t generation{};
    double windowComputeSeconds{};  // wall time of every outcome handed back [s]
    double lastWindowComputeSeconds{};
    std::size_t rejectedSamples{};        // non-finite, or not later than the previous one
    std::size_t rejectedPackets{};        // non-finite
    std::size_t rejectedMasses{};         // non-finite, <= 0, or loads / prior not computable
    std::size_t rejectedMemoryEntries{};  // marked valid but not usable
    std::size_t rejectedEvaluations{};    // publish() or poll() at a non-finite time
};

// A due window solve, self-contained: everything runJob() needs.
struct OnlineWindowJob {
    std::uint64_t generation{};
    std::uint64_t sequence{};  // 1, 2, ... in the order the jobs were taken
    VehicleConfiguration configuration{};
    double time{};      // of the evaluation that took it [s]
    Vehicle vehicle{};  // with the applied semitrailer mass
    PredictionErrorConfig prediction{};
    ScoringOptions scoring{};
    double lidarDelay{};       // [s]
    double informationGain{};  // windowInformationGain
    Vec3 start{};              // candidate (K_us, K_ar, l) after the fusion (S39)
    Vec3 variance{};           // its variances, the prior of the solve
    std::vector<Sample> samples;     // [time - windowLength, time]
    std::vector<LidarPacket> lidar;  // as received; empty alone
};

struct OnlineWindowOutcome {
    std::uint64_t generation{};
    std::uint64_t sequence{};
    VehicleConfiguration configuration{};
    // Converged, std(l) shrunk by informationGain and admissible: then the
    // window candidate of the next evaluation.
    bool accepted{};
    Vec3 coordinates{};  // solution, else the start; K_ar zero alone
    Vec3 variance{};     // posterior variances (B36b), else the start ones; alone [1] is the start
    // False when the data or the filter could not be used (the reference
    // implementation throws there).
    bool solved{};
    bool converged{};
    int iterations{};
    std::size_t evaluations{};  // of the criterion (B27)
    double computeSeconds{};    // wall time of runJob() [s]
};

// ---- Building blocks ------------------------------------------------------------

namespace detail {

// Precision-weighted fusion of two independent Gaussian estimates (S39).
inline void fuse(double& mean, double& variance, double other, double otherVariance) {
    const double weight = variance / (variance + otherVariance);
    mean += weight * (other - mean);
    variance = variance * otherVariance / (variance + otherVariance);
}

// Scheme B of appendix B.2 with forgetting (S38): quasi-steady gate, records
// (B6), weighted least squares (B7), (B8) in information form (B9).
class GradientRegression {
public:
    void configure(const GradientRegressionConfig& config, double lidarDelay) {
        config_ = config;
        lidarDelay_ = lidarDelay;
        reset();
    }
    // Kinematic arms L1,eq and Lar,eq of (S10), (S11) [m].
    void setWheelbases(double tractor, double articulationArm) {
        tractorWheelbase_ = tractor;
        articulationArm_ = articulationArm;
    }
    // Clears the fits, the window and the waiting lidar packets.
    void reset() {
        steering_ = Accumulator{};
        articulation_ = Accumulator{};
        accelerometer_ = Accumulator{};
        window_.clear();
        pending_.clear();
        lastSteeringRecord_ = -std::numeric_limits<double>::infinity();
    }
    // Times must not decrease.
    void addSample(const Sample& sample) {
        window_.push_back(sample);
        const double keep = config_.steadinessWindow + config_.articulationSettling + lidarDelay_ +
                            config_.lidarDelayJitter + 2.0;
        while (window_.front().time < sample.time - keep) {
            window_.pop_front();
        }
        if (sample.time - lastSteeringRecord_ >= config_.decimation - kTimeEpsilon &&
            steadyOver(sample.time - config_.steadinessWindow, sample.time)) {
            const double rate = sample.yawRate - config_.yawRateBias;
            const double acceleration = corrected(sample.lateralAcceleration);
            const double steeringSide = sample.steering - tractorWheelbase_ * rate / sample.speed;
            steering_.add(sample.time, acceleration, steeringSide, config_.forgettingTime,
                          config_.sideThreshold);
            accelerometer_.add(sample.time, sample.speed * rate, sample.lateralAcceleration,
                               config_.forgettingTime, config_.sideThreshold);
            lastSteeringRecord_ = sample.time;
        }
        processPendingLidar();
    }
    // Used once the samples cover its window; any order.
    void addLidar(const LidarPacket& packet) {
        pending_.push_back(packet);
        processPendingLidar();
    }
    [[nodiscard]] GradientEstimate estimate() const {
        GradientEstimate out;
        out.steering = steering_.solve(config_.minimumWeight, config_.minimumSideWeight);
        out.articulation = articulation_.solve(config_.minimumWeight, config_.minimumSideWeight);
        out.accelerometer = accelerometer_.solve(config_.minimumWeight, config_.minimumSideWeight);
        return out;
    }

private:
    static constexpr double kTimeEpsilon = 1.0e-9;  // [s]

    struct Accumulator {
        double s00{};
        double s01{};
        double s11{};
        double b0{};
        double b1{};
        double zz{};
        double weight{};
        double left{};
        double right{};
        double lastTime{-std::numeric_limits<double>::infinity()};

        // (B9): the sums decay by exp(-dt / T_f), then the record is added.
        void add(double time, double x, double z, double forgettingTime, double sideThreshold) {
            if (std::isfinite(forgettingTime) && std::isfinite(lastTime) && time > lastTime) {
                const double decay = std::exp(-(time - lastTime) / forgettingTime);
                s00 *= decay;
                s01 *= decay;
                s11 *= decay;
                b0 *= decay;
                b1 *= decay;
                zz *= decay;
                weight *= decay;
                left *= decay;
                right *= decay;
            }
            lastTime = std::max(lastTime, time);
            s00 += 1.0;
            s01 += x;
            s11 += x * x;
            b0 += z;
            b1 += x * z;
            zz += z * z;
            weight += 1.0;
            if (x > sideThreshold) {
                left += 1.0;
            } else if (x < -sideThreshold) {
                right += 1.0;
            }
        }
        [[nodiscard]] LinearFit solve(double minimumWeight, double minimumSideWeight) const {
            LinearFit fit;
            fit.weight = weight;
            fit.leftWeight = left;
            fit.rightWeight = right;
            const double determinant = s00 * s11 - s01 * s01;
            if (s00 > 2.0 && determinant > 1.0e-12 * s00 * std::max(s11, 1.0e-300)) {
                fit.offset = (s11 * b0 - s01 * b1) / determinant;
                fit.gradient = (s00 * b1 - s01 * b0) / determinant;
                const double residual = std::max(zz - fit.offset * b0 - fit.gradient * b1, 0.0);
                const double variance = residual / (s00 - 2.0);
                fit.residualStd = std::sqrt(variance);
                fit.covariance[0][0] = variance * s11 / determinant;
                fit.covariance[0][1] = -variance * s01 / determinant;
                fit.covariance[1][0] = fit.covariance[0][1];
                fit.covariance[1][1] = variance * s00 / determinant;
                fit.valid = weight >= minimumWeight && left >= minimumSideWeight &&
                            right >= minimumSideWeight;
            }
            return fit;
        }
    };

    [[nodiscard]] double corrected(double measured) const {
        return (measured - config_.accelerometerBias) / config_.accelerometerScale;
    }

    // Every sample of [from, to] inside the gate, and their spreads small.
    [[nodiscard]] bool steadyOver(double from, double to) const {
        bool steady = !window_.empty() && !(window_.front().time > from + kTimeEpsilon) &&
                      !(window_.back().time < to - kTimeEpsilon);
        double minRate = std::numeric_limits<double>::infinity();
        double maxRate = -minRate;
        double minAcceleration = minRate;
        double maxAcceleration = -minRate;
        double minSpeed = minRate;
        double maxSpeed = -minRate;
        std::size_t count = 0;
        for (std::size_t k = 0; k < window_.size() && steady; ++k) {
            const auto& s = window_[k];
            if (!(s.time < from - kTimeEpsilon) && !(s.time > to + kTimeEpsilon)) {
                const double a = corrected(s.lateralAcceleration);
                if (s.speed < config_.minimumSpeed ||
                    std::abs(a) > config_.maximumLateralAcceleration) {
                    steady = false;
                } else {
                    minRate = std::min(minRate, s.yawRate);
                    maxRate = std::max(maxRate, s.yawRate);
                    minAcceleration = std::min(minAcceleration, a);
                    maxAcceleration = std::max(maxAcceleration, a);
                    minSpeed = std::min(minSpeed, s.speed);
                    maxSpeed = std::max(maxSpeed, s.speed);
                    ++count;
                }
            }
        }
        return steady && count >= 2 && maxRate - minRate <= config_.maximumYawRateSpread &&
               maxAcceleration - minAcceleration <= config_.maximumAccelerationSpread &&
               maxSpeed - minSpeed <= config_.maximumSpeedSpread;
    }

    // Articulation records (B6) at the nominal scan instant arrival - delay,
    // the vehicle channels interpolated there; packets whose window the
    // samples do not cover yet wait.
    void processPendingLidar() {
        if (!window_.empty()) {
            std::vector<LidarPacket> keep;
            for (const auto& packet : pending_) {
                const double scan = packet.arrivalTime - lidarDelay_;
                const double from = scan - config_.steadinessWindow - config_.articulationSettling;
                const double to = scan + config_.lidarDelayJitter;
                if (window_.back().time < to - kTimeEpsilon) {
                    keep.push_back(packet);
                } else if (!(window_.front().time > from + kTimeEpsilon) && steadyOver(from, to)) {
                    std::size_t upper = 1;
                    while (upper < window_.size() && window_[upper].time < scan) {
                        ++upper;
                    }
                    upper = std::min(upper, window_.size() - 1);
                    const auto& lo = window_[upper - 1];
                    const auto& hi = window_[upper];
                    const double span = hi.time - lo.time;
                    const double w =
                        span > 0.0 ? std::clamp((scan - lo.time) / span, 0.0, 1.0) : 0.0;
                    const double rate =
                        lo.yawRate + w * (hi.yawRate - lo.yawRate) - config_.yawRateBias;
                    const double speed = lo.speed + w * (hi.speed - lo.speed);
                    const double acceleration =
                        corrected(lo.lateralAcceleration +
                                  w * (hi.lateralAcceleration - lo.lateralAcceleration));
                    const double articulationSide =
                        packet.articulation - articulationArm_ * rate / speed;
                    articulation_.add(scan, acceleration, articulationSide, config_.forgettingTime,
                                      config_.sideThreshold);
                }
            }
            pending_ = std::move(keep);
        }
    }

    GradientRegressionConfig config_{};
    double lidarDelay_{};
    double tractorWheelbase_{};
    double articulationArm_{};
    std::deque<Sample> window_;
    std::vector<LidarPacket> pending_;
    double lastSteeringRecord_{-std::numeric_limits<double>::infinity()};
    Accumulator steering_{};
    Accumulator articulation_{};
    Accumulator accelerometer_{};
};

// (B27) of one window and, per possible measurement slot (yaw rate and
// accelerometer of every sample, then the lidar packets), the innovation and
// its variance; NaN where a slot is not used.
struct WindowEvaluation {
    bool valid{};
    // The model could not be built (non-finite stiffness, zero speed bin);
    // the reference implementation throws there.
    bool aborted{};
    double cost{std::numeric_limits<double>::infinity()};
    double sumSquares{};
    double logDeterminant{};
    std::size_t measurements{};
    std::vector<double> innovations;
    std::vector<double> variances;
};

// Exact first-order-hold step (B18)-(B20a) of P physical states in the N-state
// filter [x_p, g_b, delta0, b_r, b_a(, phi0)], process noise (B21).
template <std::size_t P, std::size_t N>
struct Discrete {
    std::array<std::array<double, N>, N> transition{};
    std::array<double, P> inputGain{};  // multiplies the input at the start of the step
    std::array<double, P> slopeGain{};  // multiplies its slope over the step
    std::array<std::array<double, N>, N> noise{};
};

// One exponential of [A e_1 B 0; 0 0 0 0; 0 0 0 1; 0 0 0 0] dt over
// [x_p, g_b, u, s]; the noise is the trapezoidal rule on [x_p, g_b].
template <std::size_t P, std::size_t N>
[[nodiscard]] Discrete<P, N> discretize(const std::array<std::array<double, P>, P>& a,
                                        const std::array<double, P>& b, double dt,
                                        const std::array<double, P + 1>& density) {
    std::array<std::array<double, P + 3>, P + 3> generator{};
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P; ++j) {
            generator[i][j] = a[i][j] * dt;
        }
        generator[i][P + 1] = b[i] * dt;
    }
    generator[0][P] = dt;          // g_b enters vy1dot
    generator[P + 1][P + 2] = dt;  // du/dt = s
    const auto e = matrixExponential(generator);
    Discrete<P, N> out;
    for (std::size_t i = 0; i < N; ++i) {
        out.transition[i][i] = 1.0;
    }
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P; ++j) {
            out.transition[i][j] = e[i][j];
        }
        out.transition[i][P] = e[i][P];
        out.transition[i][P + 1] = -e[i][P + 1];  // B (u - delta0)
        out.inputGain[i] = e[i][P + 1];
        out.slopeGain[i] = e[i][P + 2];
    }
    std::array<std::array<double, P + 1>, P + 1> f{};
    for (std::size_t i = 0; i < P + 1; ++i) {
        f[i][i] = 1.0;
    }
    for (std::size_t i = 0; i < P; ++i) {
        for (std::size_t j = 0; j < P + 1; ++j) {
            f[i][j] = e[i][j];
        }
    }
    for (std::size_t i = 0; i < P + 1; ++i) {
        for (std::size_t j = 0; j < P + 1; ++j) {
            double propagated = 0.0;
            for (std::size_t k = 0; k < P + 1; ++k) {
                propagated += f[i][k] * density[k] * f[j][k];
            }
            out.noise[i][j] = 0.5 * dt * (propagated + (i == j ? density[i] : 0.0));
        }
    }
    return out;
}

template <std::size_t N>
struct Filter {
    std::array<double, N> x{};
    std::array<std::array<double, N>, N> p{};

    template <std::size_t P>
    void predict(const Discrete<P, N>& d, double steering, double slope) {
        std::array<double, N> next{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t column = 0; column < N; ++column) {
                next[row] += d.transition[row][column] * x[column];
            }
        }
        for (std::size_t i = 0; i < P; ++i) {
            next[i] += d.inputGain[i] * steering + d.slopeGain[i] * slope;
        }
        x = next;
        std::array<std::array<double, N>, N> fp{};
        for (std::size_t row = 0; row < N; ++row) {
            for (std::size_t k = 0; k < N; ++k) {
                for (std::size_t column = 0; column < N; ++column) {
                    fp[row][column] += d.transition[row][k] * p[k][column];
                }
            }
        }
        std::array<std::array<double, N>, N> result{};
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                double sum = d.noise[i][j];
                for (std::size_t k = 0; k < N; ++k) {
                    sum += fp[i][k] * d.transition[j][k];
                }
                result[i][j] = sum;
            }
        }
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = i + 1; j < N; ++j) {
                const double mean = 0.5 * (result[i][j] + result[j][i]);
                result[i][j] = mean;
                result[j][i] = mean;
            }
        }
        p = result;
    }

    // Scalar update y = h x + offset + v, v ~ N(0, r); false when the
    // innovation variance is not positive.
    [[nodiscard]] bool update(const std::array<double, N>& h, double offset, double y, double r,
                              double& innovation, double& variance) {
        std::array<double, N> ph{};
        for (std::size_t i = 0; i < N; ++i) {
            for (std::size_t j = 0; j < N; ++j) {
                ph[i] += p[i][j] * h[j];
            }
        }
        double s = r;
        double predicted = offset;
        for (std::size_t i = 0; i < N; ++i) {
            s += h[i] * ph[i];
            predicted += h[i] * x[i];
        }
        const bool positive = s > 0.0 && std::isfinite(s);
        if (positive) {
            innovation = y - predicted;
            variance = s;
            for (std::size_t i = 0; i < N; ++i) {
                x[i] += ph[i] * innovation / s;
            }
            for (std::size_t i = 0; i < N; ++i) {
                for (std::size_t j = 0; j < N; ++j) {
                    p[i][j] -= ph[i] * ph[j] / s;
                }
            }
        }
        return positive;
    }
};

// What the reference rejects by throwing: fewer than two samples, a
// non-finite value, speed <= 0, times not strictly increasing.
[[nodiscard]] inline bool windowDataUsable(const std::vector<Sample>& samples,
                                           const std::vector<LidarPacket>& lidar) {
    bool usable = samples.size() >= 2;
    for (std::size_t i = 0; i < samples.size() && usable; ++i) {
        const auto& s = samples[i];
        usable = std::isfinite(s.time) && std::isfinite(s.steering) && std::isfinite(s.yawRate) &&
                 std::isfinite(s.speed) && std::isfinite(s.lateralAcceleration) && s.speed > 0.0 &&
                 (i == 0 || s.time > samples[i - 1].time);
    }
    for (std::size_t i = 0; i < lidar.size() && usable; ++i) {
        usable = std::isfinite(lidar[i].arrivalTime) && std::isfinite(lidar[i].articulation);
    }
    return usable;
}

// Window of the coupled vehicle (appendix B.3): (K27) with g_b and the offsets
// as a 9-state Kalman filter, (B27) over the yaw-rate, accelerometer and
// lidar innovations, the lidar updated at its nominal scan instant.
class CoupledWindowProblem {
public:
    CoupledWindowProblem(const Vehicle& vehicle, const std::vector<Sample>& samples,
                         const std::vector<LidarPacket>& lidar, const PredictionErrorConfig& config)
        : vehicle_(vehicle), config_(config), samples_(&samples) {
        const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
        bool usable = config_.validationError().empty() && vehicle_.i1 > 0.0 && vehicle_.i2 > 0.0 &&
                      positive(vehicle_.m1) && positive(vehicle_.m2) && positive(vehicle_.a1) &&
                      positive(vehicle_.b1) && positive(vehicle_.a2) && positive(vehicle_.b2) &&
                      vehicle_.d1 >= 0.0 && std::isfinite(vehicle_.d1) &&
                      windowDataUsable(samples, lidar);
        if (usable) {
            loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_);
            usable = positive(loads_[0]) && positive(loads_[1]) && positive(loads_[2]);
        }
        if (usable) {
            const double first = samples.front().time;
            const double last = samples.back().time;
            for (const auto& packet : lidar) {
                if (packet.arrivalTime - config_.delayUpper >= first &&
                    packet.arrivalTime - config_.delayLower <= last) {
                    lidar_.push_back(packet);
                }
            }
            std::stable_sort(lidar_.begin(), lidar_.end(),
                             [](const LidarPacket& a, const LidarPacket& b) {
                                 return a.arrivalTime < b.arrivalTime;
                             });
            slots_ = 2 * samples.size() + lidar_.size();
        }
        usable_ = usable;
    }

    [[nodiscard]] bool usable() const { return usable_; }

    [[nodiscard]] WindowEvaluation evaluate(const Vec3& coordinates, double lidarDelay) const {
        using StateVector = std::array<double, 9>;
        struct SpeedModel {
            Mat4 a{};
            Vec4 b{};
            double step{-1.0};
            Discrete<4, 9> full{};
        };
        WindowEvaluation result;
        if (usable_ && coordinatesAdmissible(coordinates) && lidarDelay >= config_.delayLower &&
            lidarDelay <= config_.delayUpper) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
            const auto nonNegative = [](double value) {
                return value >= 0.0 && std::isfinite(value);
            };
            const Stiffness stiffness = stiffnessFromCoordinates(loads_, coordinates);
            const auto& v = vehicle_;
            // The checks of the reference's (K27) builder, except the speed.
            const bool buildable =
                positive(v.m1) && positive(v.i1) && positive(v.a1) && positive(v.b1) &&
                positive(v.m2) && positive(v.i2) && positive(v.a2) && positive(v.b2) &&
                nonNegative(v.d1) && nonNegative(v.tractorRearGroupRadius) &&
                nonNegative(v.semitrailerGroupRadius) && positive(stiffness.tractorFront) &&
                positive(stiffness.tractorRear) && positive(stiffness.semitrailer);
            result.innovations.assign(slots_, nan);
            result.variances.assign(slots_, nan);
            const std::array<double, 5> density{config_.lateralVelocityDensity,
                                                config_.yawRateDensity,
                                                config_.semitrailerYawRateDensity, 0.0,
                                                config_.disturbanceDensity};
            std::map<long long, SpeedModel> cache;
            SpeedModel unbuildable{};
            bool aborted = false;
            // (K27) in 0.01 m/s bins, its step matrices cached per bin.
            const auto modelFor = [&](double speed, double step) -> SpeedModel& {
                const double scheduled = std::max(speed, config_.minimumSpeed);
                const long long key = std::llround(scheduled * 100.0);
                auto it = cache.find(key);
                SpeedModel* entry = &unbuildable;
                if (it != cache.end()) {
                    entry = &it->second;
                } else {
                    const double vx = static_cast<double>(key) / 100.0;
                    if (buildable && positive(vx)) {
                        SpeedModel built;
                        const auto model = CorneringStiffnessIdentifier::model(v, stiffness, vx);
                        built.a = model.a;
                        built.b = model.b;
                        entry = &cache.emplace(key, built).first->second;
                    } else {
                        aborted = true;
                    }
                }
                if (!aborted && step > 0.0 && std::abs(entry->step - step) > 1.0e-12) {
                    entry->full = discretize<4, 9>(entry->a, entry->b, step, density);
                    entry->step = step;
                }
                return *entry;
            };

            const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
            const double accelerationVariance =
                config_.accelerationNoiseStd * config_.accelerationNoiseStd;
            const double lidarVariance = config_.lidarNoiseStd * config_.lidarNoiseStd;
            const double jitterVariance = config_.lidarDelayJitterStd * config_.lidarDelayJitterStd;
            const Vec4 offsets = config_.initialOffsets;
            Mat4 offsetCovariance{};
            offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
            offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
            offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
            offsetCovariance[3][3] = config_.lidarOffsetStd * config_.lidarOffsetStd;
            const auto record = [&result](std::size_t slot, double innovation, double variance) {
                result.sumSquares += innovation * innovation / variance;
                result.logDeterminant += std::log(variance);
                ++result.measurements;
                result.innovations[slot] = innovation;
                result.variances[slot] = variance;
            };

            const auto& samples = *samples_;
            const std::size_t count = samples.size();
            Filter<9> filter;
            for (std::size_t i = 0; i < 4; ++i) {
                filter.x[5 + i] = offsets[i];
                for (std::size_t j = 0; j < 4; ++j) {
                    filter.p[5 + i][5 + j] = offsetCovariance[i][j];
                }
            }
            filter.x[1] = samples.front().yawRate - offsets[1];
            filter.x[2] = filter.x[1];
            if (!lidar_.empty()) {
                filter.x[3] = lidar_.front().articulation - offsets[3];
            }
            filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
            filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[2][2] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[3][3] = config_.initialArticulationStd * config_.initialArticulationStd;
            filter.p[4][4] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

            // (B24)-(B26): yaw-rate and accelerometer rows of one sample.
            const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
                const auto& s = samples[k];
                if (s.speed >= config_.minimumSpeed) {
                    double innovation = 0.0;
                    double variance = 0.0;
                    StateVector h{};
                    h[1] = 1.0;
                    h[6] = 1.0;
                    if (filter.update(h, 0.0, s.yawRate, yawVariance, innovation, variance)) {
                        record(2 * k, innovation, variance);
                    }
                    if (config_.useAccelerometer) {
                        const double scale = config_.accelerometerScale;
                        const double arm = config_.imuLeverArm;
                        StateVector row{};
                        for (std::size_t i = 0; i < 4; ++i) {
                            row[i] = scale * (speedModel.a[0][i] + arm * speedModel.a[1][i]);
                        }
                        row[1] += scale * s.speed;
                        const double feedthrough = speedModel.b[0] + arm * speedModel.b[1];
                        row[5] = -scale * feedthrough;
                        row[7] = 1.0;
                        if (filter.update(row, scale * feedthrough * s.steering,
                                          s.lateralAcceleration, accelerationVariance, innovation,
                                          variance)) {
                            record(2 * k + 1, innovation, variance);
                        }
                    }
                }
            };

            measureSample(0, modelFor(samples.front().speed, -1.0));
            const std::size_t lidarSlot = 2 * count;
            std::size_t next = 0;
            for (std::size_t k = 0; k + 1 < count && !aborted; ++k) {
                const auto& s0 = samples[k];
                const auto& s1 = samples[k + 1];
                const double dt = s1.time - s0.time;
                const double speed = 0.5 * (s0.speed + s1.speed);
                // First-order hold of the measured steering between samples.
                const double slope = (s1.steering - s0.steering) / dt;
                const auto steeringAt = [&s0, slope](double t) {
                    return s0.steering + slope * (t - s0.time);
                };
                const SpeedModel& speedModel = modelFor(speed, dt);
                double current = s0.time;
                while (!aborted && next < lidar_.size() &&
                       !(lidar_[next].arrivalTime - lidarDelay > s1.time)) {
                    const double scan = lidar_[next].arrivalTime - lidarDelay;
                    const double gap = scan - current;
                    if (gap > 1.0e-12) {
                        filter.predict(discretize<4, 9>(speedModel.a, speedModel.b, gap, density),
                                       steeringAt(current), slope);
                        current = scan;
                    }
                    // (B22)-(B23): lidar row with the delay-jitter inflation.
                    StateVector h{};
                    h[3] = 1.0;
                    h[8] = 1.0;
                    const double rate = filter.x[1] - filter.x[2];
                    double innovation = 0.0;
                    double variance = 0.0;
                    if (speed >= config_.minimumSpeed &&
                        filter.update(h, 0.0, lidar_[next].articulation,
                                      lidarVariance + rate * rate * jitterVariance, innovation,
                                      variance)) {
                        record(lidarSlot + next, innovation, variance);
                    }
                    ++next;
                }
                const double rest = s1.time - current;
                if (std::abs(rest - dt) < 1.0e-12) {
                    filter.predict(speedModel.full, s0.steering, slope);
                } else if (rest > 1.0e-12) {
                    filter.predict(discretize<4, 9>(speedModel.a, speedModel.b, rest, density),
                                   steeringAt(current), slope);
                }
                measureSample(k + 1, speedModel);
            }
            result.aborted = aborted;
            result.cost = result.sumSquares + result.logDeterminant;
            result.valid = !aborted && result.measurements > 0 && std::isfinite(result.cost);
        }
        return result;
    }

private:
    Vehicle vehicle_{};
    Vec3 loads_{};
    PredictionErrorConfig config_{};
    const std::vector<Sample>* samples_{};
    std::vector<LidarPacket> lidar_;  // usable packets, ascending arrival
    std::size_t slots_{};
    bool usable_{};
};

// Window of the tractor alone (section 9.4): (S37b) with g_b and the steering,
// gyro and accelerometer offsets as a 6-state Kalman filter, (B27) over the
// yaw-rate and accelerometer innovations.
class TractorWindowProblem {
public:
    TractorWindowProblem(const Vehicle& vehicle, const std::vector<Sample>& samples,
                         const std::vector<LidarPacket>& lidar, const PredictionErrorConfig& config)
        : vehicle_(vehicle), config_(config), samples_(&samples) {
        const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
        usable_ = config_.validationError().empty() && positive(vehicle_.i1) &&
                  positive(vehicle_.m1) && positive(vehicle_.a1) && positive(vehicle_.b1) &&
                  windowDataUsable(samples, lidar);
        if (usable_) {
            loads_ = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(vehicle_);
            slots_ = 2 * samples.size();
        }
    }

    [[nodiscard]] bool usable() const { return usable_; }

    // Uses K_us and l, i.e. D1f and D1r at the loads (S37a).
    [[nodiscard]] WindowEvaluation evaluate(const Vec3& coordinates) const {
        using StateVector = std::array<double, 6>;
        struct SpeedModel {
            Mat2 a{};
            Vec2 b{};
            double step{-1.0};
            Discrete<2, 6> full{};
        };
        WindowEvaluation result;
        const double front = coordinates[0] + coordinates[2];
        const double rear = coordinates[2];
        if (usable_ && front > 0.0 && rear > 0.0 && std::isfinite(front) && std::isfinite(rear)) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
            Stiffness stiffness;
            stiffness.tractorFront = loads_[0] / (kStiffnessGravity * front);
            stiffness.tractorRear = loads_[1] / (kStiffnessGravity * rear);
            const auto& v = vehicle_;
            // The checks of the reference's (S37b) builder, except the speed.
            const bool buildable = positive(v.m1) && positive(v.i1) && positive(v.a1) &&
                                   positive(v.b1) && positive(stiffness.tractorFront) &&
                                   positive(stiffness.tractorRear) &&
                                   v.tractorRearGroupRadius >= 0.0 &&
                                   std::isfinite(v.tractorRearGroupRadius);
            result.innovations.assign(slots_, nan);
            result.variances.assign(slots_, nan);
            const std::array<double, 3> density{config_.lateralVelocityDensity,
                                                config_.yawRateDensity, config_.disturbanceDensity};
            std::map<long long, SpeedModel> cache;
            SpeedModel unbuildable{};
            bool aborted = false;
            const auto modelFor = [&](double speed, double step) -> SpeedModel& {
                const double scheduled = std::max(speed, config_.minimumSpeed);
                const long long key = std::llround(scheduled * 100.0);
                auto it = cache.find(key);
                SpeedModel* entry = &unbuildable;
                if (it != cache.end()) {
                    entry = &it->second;
                } else {
                    const double vx = static_cast<double>(key) / 100.0;
                    if (buildable && positive(vx)) {
                        SpeedModel built;
                        const auto model =
                            CorneringStiffnessIdentifier::tractorModel(v, stiffness, vx);
                        built.a = model.a;
                        built.b = model.b;
                        entry = &cache.emplace(key, built).first->second;
                    } else {
                        aborted = true;
                    }
                }
                if (!aborted && step > 0.0 && std::abs(entry->step - step) > 1.0e-12) {
                    entry->full = discretize<2, 6>(entry->a, entry->b, step, density);
                    entry->step = step;
                }
                return *entry;
            };

            const double yawVariance = config_.yawRateNoiseStd * config_.yawRateNoiseStd;
            const double accelerationVariance =
                config_.accelerationNoiseStd * config_.accelerationNoiseStd;
            const Vec3 offsets{config_.initialOffsets[0], config_.initialOffsets[1],
                               config_.initialOffsets[2]};
            Mat3 offsetCovariance{};
            offsetCovariance[0][0] = config_.steeringOffsetStd * config_.steeringOffsetStd;
            offsetCovariance[1][1] = config_.yawRateBiasStd * config_.yawRateBiasStd;
            offsetCovariance[2][2] = config_.accelerationBiasStd * config_.accelerationBiasStd;
            const auto record = [&result](std::size_t slot, double innovation, double variance) {
                result.sumSquares += innovation * innovation / variance;
                result.logDeterminant += std::log(variance);
                ++result.measurements;
                result.innovations[slot] = innovation;
                result.variances[slot] = variance;
            };

            const auto& samples = *samples_;
            const std::size_t count = samples.size();
            Filter<6> filter;
            for (std::size_t i = 0; i < 3; ++i) {
                filter.x[3 + i] = offsets[i];
                for (std::size_t j = 0; j < 3; ++j) {
                    filter.p[3 + i][3 + j] = offsetCovariance[i][j];
                }
            }
            filter.x[1] = samples.front().yawRate - offsets[1];
            filter.p[0][0] = config_.initialLateralVelocityStd * config_.initialLateralVelocityStd;
            filter.p[1][1] = config_.initialYawRateStd * config_.initialYawRateStd;
            filter.p[2][2] = config_.initialDisturbanceStd * config_.initialDisturbanceStd;

            const auto measureSample = [&](std::size_t k, const SpeedModel& speedModel) {
                const auto& s = samples[k];
                if (s.speed >= config_.minimumSpeed) {
                    double innovation = 0.0;
                    double variance = 0.0;
                    StateVector h{};
                    h[1] = 1.0;
                    h[4] = 1.0;
                    if (filter.update(h, 0.0, s.yawRate, yawVariance, innovation, variance)) {
                        record(2 * k, innovation, variance);
                    }
                    if (config_.useAccelerometer) {
                        const double scale = config_.accelerometerScale;
                        const double arm = config_.imuLeverArm;
                        StateVector row{};
                        for (std::size_t i = 0; i < 2; ++i) {
                            row[i] = scale * (speedModel.a[0][i] + arm * speedModel.a[1][i]);
                        }
                        row[1] += scale * s.speed;
                        const double feedthrough = speedModel.b[0] + arm * speedModel.b[1];
                        row[3] = -scale * feedthrough;
                        row[5] = 1.0;
                        if (filter.update(row, scale * feedthrough * s.steering,
                                          s.lateralAcceleration, accelerationVariance, innovation,
                                          variance)) {
                            record(2 * k + 1, innovation, variance);
                        }
                    }
                }
            };

            measureSample(0, modelFor(samples.front().speed, -1.0));
            for (std::size_t k = 0; k + 1 < count && !aborted; ++k) {
                const auto& s0 = samples[k];
                const auto& s1 = samples[k + 1];
                const double dt = s1.time - s0.time;
                const double speed = 0.5 * (s0.speed + s1.speed);
                const double slope = (s1.steering - s0.steering) / dt;
                const SpeedModel& speedModel = modelFor(speed, dt);
                filter.predict(speedModel.full, s0.steering, slope);
                measureSample(k + 1, speedModel);
            }
            result.aborted = aborted;
            result.cost = result.sumSquares + result.logDeterminant;
            result.valid = !aborted && result.measurements > 0 && std::isfinite(result.cost);
        }
        return result;
    }

private:
    Vehicle vehicle_{};
    Vec3 loads_{};
    PredictionErrorConfig config_{};
    const std::vector<Sample>* samples_{};
    std::size_t slots_{};
    bool usable_{};
};

struct ScoringResult {
    // Dimensions or options inconsistent, a start or difference point not
    // admissible, a model not buildable, the information not positive
    // definite: where the reference implementation throws.
    bool failed{};
    std::vector<double> parameters;
    std::vector<double> covariance;  // (H/2)^-1 (B36b), row-major
    double cost{};
    int iterations{};
    bool converged{};
    std::size_t evaluations{};
};

// Damped Fisher scoring on J = (B27) + (theta - m)^T W (theta - m) with
// forward-difference sensitivities of every innovation and its variance:
// gradient (B34), expected Hessian (B35), damped step (B36a), covariance
// (B36b). `function(theta)` returns a WindowEvaluation.
template <class Residuals>
[[nodiscard]] ScoringResult fisherScoring(const Residuals& function, std::vector<double> theta,
                                          const std::vector<double>& priorMean,
                                          const std::vector<double>& priorInformation,
                                          const ScoringOptions& options) {
    const std::size_t n = theta.size();
    ScoringResult result;
    const auto pick = [n](const std::vector<double>& values, double fallback) {
        return values.empty() ? std::vector<double>(n, fallback) : values;
    };
    const auto scale = pick(options.scale, 1.0);
    const auto lower = pick(options.lower, -std::numeric_limits<double>::infinity());
    const auto upper = pick(options.upper, std::numeric_limits<double>::infinity());
    bool failed = n == 0 || priorMean.size() != n || priorInformation.size() != n * n ||
                  scale.size() != n || lower.size() != n || upper.size() != n;
    for (std::size_t i = 0; i < n && !failed; ++i) {
        failed = upper[i] < lower[i];
    }
    const auto clampBox = [&](std::vector<double> value) {
        for (std::size_t i = 0; i < n; ++i) {
            value[i] = std::clamp(value[i], lower[i], upper[i]);
        }
        return value;
    };
    const auto priorTerm = [&](const std::vector<double>& t) {
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                sum += (t[i] - priorMean[i]) * priorInformation[i * n + j] * (t[j] - priorMean[j]);
            }
        }
        return sum;
    };
    const auto evaluateAt = [&](const std::vector<double>& t) {
        ++result.evaluations;
        WindowEvaluation e = function(t);
        failed = failed || e.aborted;
        return e;
    };

    WindowEvaluation current;
    double cost = 0.0;
    if (!failed) {
        theta = clampBox(theta);
        current = evaluateAt(theta);
        failed = failed || !current.valid;
        cost = current.cost + priorTerm(theta);
    }
    double damping = options.initialDamping;
    std::vector<double> hessian(n * n, 0.0);
    std::vector<double> dataHessian(n * n, 0.0);
    std::vector<double> gradient(n, 0.0);

    // (B34)-(B35) from forward-difference sensitivities (inward at the upper
    // bound, the other way when a side is not admissible).
    const auto linearize = [&](const WindowEvaluation& base, const std::vector<double>& t) {
        const std::size_t slots = base.innovations.size();
        std::vector<std::vector<double>> dInnovation(n, std::vector<double>(slots, 0.0));
        std::vector<std::vector<double>> dVariance(n, std::vector<double>(slots, 0.0));
        for (std::size_t j = 0; j < n && !failed; ++j) {
            double step = options.finiteDifferenceStep * scale[j];
            auto shifted = t;
            if (shifted[j] + step > upper[j]) {
                step = -step;
            }
            shifted[j] += step;
            WindowEvaluation e = evaluateAt(shifted);
            if (!failed && !e.valid) {
                step = -step;
                shifted[j] = t[j] + step;
                e = evaluateAt(shifted);
                failed = failed || !e.valid;
            }
            for (std::size_t m = 0; m < slots && !failed; ++m) {
                dInnovation[j][m] = (e.innovations[m] - base.innovations[m]) / step;
                dVariance[j][m] = (e.variances[m] - base.variances[m]) / step;
            }
        }
        if (!failed) {
            std::fill(gradient.begin(), gradient.end(), 0.0);
            std::fill(dataHessian.begin(), dataHessian.end(), 0.0);
            for (std::size_t m = 0; m < slots; ++m) {
                const double nu = base.innovations[m];
                const double s = base.variances[m];
                bool usable = std::isfinite(nu) && std::isfinite(s);
                for (std::size_t j = 0; j < n; ++j) {
                    usable = usable && std::isfinite(dInnovation[j][m]) &&
                             std::isfinite(dVariance[j][m]);
                }
                if (usable) {
                    for (std::size_t i = 0; i < n; ++i) {
                        gradient[i] += 2.0 * nu / s * dInnovation[i][m] -
                                       nu * nu / (s * s) * dVariance[i][m] + dVariance[i][m] / s;
                        for (std::size_t j = 0; j < n; ++j) {
                            dataHessian[i * n + j] +=
                                2.0 * dInnovation[i][m] * dInnovation[j][m] / s +
                                dVariance[i][m] * dVariance[j][m] / (s * s);
                        }
                    }
                }
            }
            hessian = dataHessian;
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    gradient[i] += 2.0 * priorInformation[i * n + j] * (t[j] - priorMean[j]);
                    hessian[i * n + j] += 2.0 * priorInformation[i * n + j];
                }
            }
        }
    };

    bool stop = failed;
    for (int iteration = 0; iteration < options.maximumIterations && !stop; ++iteration) {
        linearize(current, theta);
        bool accepted = false;
        while (!failed && !accepted && damping < 1.0e10) {
            std::vector<double> damped = hessian;
            for (std::size_t i = 0; i < n; ++i) {
                damped[i * n + i] += damping * std::max(hessian[i * n + i], 1.0e-300);
            }
            std::vector<double> factor;
            if (!choleskyFactor(damped, n, factor)) {
                damping *= 10.0;
            } else {
                std::vector<double> negative(n);
                for (std::size_t i = 0; i < n; ++i) {
                    negative[i] = -gradient[i];
                }
                const auto step = choleskySolve(factor, n, negative);
                std::vector<double> candidate(n);
                for (std::size_t i = 0; i < n; ++i) {
                    candidate[i] = theta[i] + step[i];
                }
                candidate = clampBox(candidate);
                WindowEvaluation trial = evaluateAt(candidate);
                const double trialCost = trial.valid ? trial.cost + priorTerm(candidate)
                                                     : std::numeric_limits<double>::infinity();
                if (!failed && trialCost < cost) {
                    double largest = 0.0;
                    for (std::size_t i = 0; i < n; ++i) {
                        largest = std::max(largest, std::abs(candidate[i] - theta[i]) / scale[i]);
                    }
                    const double decrease = cost - trialCost;
                    theta = candidate;
                    current = std::move(trial);
                    cost = trialCost;
                    damping = std::max(damping / 3.0, 1.0e-9);
                    accepted = true;
                    result.iterations = iteration + 1;
                    if (decrease <= options.costTolerance * (1.0 + std::abs(cost)) ||
                        largest <= options.stepTolerance) {
                        result.converged = true;
                    }
                } else {
                    damping *= 10.0;
                }
            }
        }
        // No damped step lowers J any further: a stationary point to the
        // resolution of the finite differences.
        if (!accepted) {
            result.converged = true;
        }
        stop = !accepted || result.converged || failed;
    }

    if (!failed) {
        linearize(current, theta);
    }
    if (!failed) {
        result.parameters = theta;
        result.cost = cost;
        std::vector<double> half(n * n);
        for (std::size_t i = 0; i < n * n; ++i) {
            half[i] = 0.5 * hessian[i];
        }
        std::vector<double> factor;
        if (choleskyFactor(half, n, factor)) {
            result.covariance = choleskyInverse(factor, n);
        } else {
            failed = true;
        }
    }
    result.failed = failed;
    return result;
}

}  // namespace detail

// ---- Identifier -----------------------------------------------------------------

class OnlineStiffnessIdentifier {
public:
    // `vehicle`: the tractor and the nominal semitrailer (mass, inertia,
    // geometry, group radius), used until a mass estimate arrives; both
    // configurations must be representable. Without a usable `memory` entry
    // for `configuration` it starts from the tyre-data prior.
    OnlineStiffnessIdentifier(const Vehicle& vehicle, VehicleConfiguration configuration,
                              const OnlineIdentifierConfig& config = OnlineIdentifierConfig{},
                              const OnlineIdentifierMemory& memory = OnlineIdentifierMemory{});

    // Empty when the configuration and the vehicle are usable.
    [[nodiscard]] const std::string& validationError() const { return validationError_; }

    // Coupling state from the vehicle. A change carries D1f, D1r to the new
    // loads (S40a), starts a coupled semitrailer from the prior with the
    // nominal mass, restarts the regression and the windows and starts a new
    // generation.
    void setConfiguration(VehicleConfiguration configuration);
    // Total-mass estimate [kg]; ignored alone. With the semitrailer it sets
    // m2 = totalMass - m1, clamped (S40b), when an axle load moves by at
    // least loadChangeThreshold; the estimate is carried by (S40), the
    // regression restarts and a new generation starts. Feed only estimates
    // made after the last coupling change.
    void setTotalMass(double totalMass);
    // Sample times must strictly increase.
    void addSample(const Sample& sample);
    // Packets may come in any order; ignored alone.
    void addLidar(const LidarPacket& packet);

    // The evaluation at `time` (every publishPeriod, and right after a
    // restart) with its window solve inside: takeJob(time), runJob(),
    // handBack(), publish(time). An update when the published stiffness
    // changed by minimumRelativeChange, or restarted.
    [[nodiscard]] std::optional<OnlineIdentifierUpdate> poll(double time);

    // The window solve of the evaluation at `time` when one is due and the
    // window gates pass (section 9.4). Call it before publish(time) of the
    // same cycle: once publish(time) has evaluated, takeJob(time) finds no
    // evaluation due and returns nothing.
    [[nodiscard]] std::optional<OnlineWindowJob> takeJob(double time);
    // Thread-safe: any thread, also several at once; reads only `job`.
    [[nodiscard]] static OnlineWindowOutcome runJob(const OnlineWindowJob& job);
    // Makes the outcome the window candidate of the next evaluation. An
    // outcome of an older generation, or taken before one already handed
    // back, is discarded and counted; so is a waiting outcome when a newer
    // one or a new generation comes.
    void handBack(const OnlineWindowOutcome& outcome);
    // The evaluation at `time` when one is due: fusion (S39), the waiting
    // window candidate, bounds and rate limits (section 9.5).
    [[nodiscard]] std::optional<OnlineIdentifierUpdate> publish(double time);

    [[nodiscard]] const OnlineIdentifierStatus& status() const { return status_; }
    // Current vehicle with the applied semitrailer mass; m2 and i2 zero alone.
    [[nodiscard]] Vehicle vehicle() const;
    // What was learned, the current configuration's entry being the latest
    // fused estimate. Empty when the identifier is not usable.
    [[nodiscard]] OnlineIdentifierMemory memory() const;
    // Takes the usable entries of `memory` (the others are counted in
    // rejectedMemoryEntries); with one for the current configuration it
    // restarts from it as the constructor would (S40a). A new generation.
    void importMemory(const OnlineIdentifierMemory& memory);

private:
    struct Fusion {
        Vec3 candidate{};
        Vec3 variance{};
        bool steadyStateUsed{};
    };

    [[nodiscard]] bool coupled() const {
        return configuration_ == VehicleConfiguration::semitrailer;
    }
    [[nodiscard]] bool evaluationDue(double time) const;
    [[nodiscard]] Vehicle withSemitrailerMass(double totalMass) const;
    [[nodiscard]] bool admissible(const Vec3& coordinates) const;
    [[nodiscard]] Stiffness stiffnessAt(const Vec3& coordinates) const;
    [[nodiscard]] Vec3 coordinatesOf(const Stiffness& stiffness) const;
    void updateWheelbases(const Stiffness& stiffness);
    void start(const Vec3& coordinates, const Vec3& variance);
    void startFromPrior();
    // Start values of the current configuration from `source` carried to the
    // current loads (S40a); the semitrailer from the prior unless it may be
    // remembered and `source` has it. A degenerate carry (a D_i that the
    // differences of (S12) lose) starts from the prior instead.
    void startFrom(const StiffnessMemoryEntry& source, bool sourceHasSemitrailer);
    [[nodiscard]] bool usableEntry(const StiffnessMemoryEntry& entry,
                                   VehicleConfiguration configuration) const;
    [[nodiscard]] OnlineIdentifierMemory acceptMemory(const OnlineIdentifierMemory& memory);
    [[nodiscard]] StiffnessMemoryEntry current() const;
    [[nodiscard]] StiffnessMemoryEntry& entry(VehicleConfiguration configuration);
    // (S39): start values as prior, forgetting regression as the measurement;
    // l keeps its published value and variance.
    [[nodiscard]] Fusion fusion(const GradientEstimate& gradients) const;
    void newGeneration();

    OnlineIdentifierConfig config_{};
    std::string validationError_;
    OnlineIdentifierMemory memory_{};
    Vehicle nominal_{};
    Vehicle vehicle_{};
    Vec3 loads_{};
    VehicleConfiguration configuration_{};
    Vec3 anchor_{};  // start values at the current loads
    Vec3 anchorVariance_{};
    // Latest fused estimate before the publication limits; carried over a
    // coupling change.
    Vec3 fused_{};
    Vec3 fusedVariance_{};
    detail::GradientRegression regression_{};
    std::deque<Sample> samples_;
    std::deque<LidarPacket> lidar_;
    OnlineIdentifierStatus status_{};
    double lastWindowTime_{-1.0e300};
    double lastSampleTime_{-std::numeric_limits<double>::infinity()};
    bool restart_{true};
    std::optional<OnlineWindowOutcome> waiting_;
    std::uint64_t jobsTaken_{};
    std::uint64_t newestHandedBack_{};
};

// ---- Implementation ---------------------------------------------------------

inline std::string GradientRegressionConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << "gradient." << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << "gradient." << name << " must be finite and >= 0; ";
        }
    };
    positive(steadinessWindow, "steadinessWindow");
    positive(maximumYawRateSpread, "maximumYawRateSpread");
    positive(maximumAccelerationSpread, "maximumAccelerationSpread");
    positive(maximumSpeedSpread, "maximumSpeedSpread");
    positive(minimumSpeed, "minimumSpeed");
    positive(maximumLateralAcceleration, "maximumLateralAcceleration");
    nonNegative(articulationSettling, "articulationSettling");
    nonNegative(lidarDelayJitter, "lidarDelayJitter");
    nonNegative(decimation, "decimation");
    if (!(forgettingTime > 0.0)) {
        errors << "gradient.forgettingTime must be > 0 (infinity for batch); ";
    }
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(accelerometerBias) || !std::isfinite(yawRateBias)) {
        errors << "gradient biases must be finite; ";
    }
    positive(minimumWeight, "minimumWeight");
    nonNegative(minimumSideWeight, "minimumSideWeight");
    nonNegative(sideThreshold, "sideThreshold");
    return errors.str();
}

inline std::string PredictionErrorConfig::validationError() const {
    std::ostringstream errors;
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << "prediction." << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << "prediction." << name << " must be finite and >= 0; ";
        }
    };
    positive(yawRateNoiseStd, "yawRateNoiseStd");
    positive(accelerationNoiseStd, "accelerationNoiseStd");
    positive(lidarNoiseStd, "lidarNoiseStd");
    nonNegative(lidarDelayJitterStd, "lidarDelayJitterStd");
    positive(accelerometerScale, "accelerometerScale");
    if (!std::isfinite(imuLeverArm)) {
        errors << "prediction.imuLeverArm must be finite; ";
    }
    nonNegative(disturbanceDensity, "disturbanceDensity");
    nonNegative(lateralVelocityDensity, "lateralVelocityDensity");
    nonNegative(yawRateDensity, "yawRateDensity");
    nonNegative(semitrailerYawRateDensity, "semitrailerYawRateDensity");
    positive(initialLateralVelocityStd, "initialLateralVelocityStd");
    positive(initialYawRateStd, "initialYawRateStd");
    positive(initialArticulationStd, "initialArticulationStd");
    positive(initialDisturbanceStd, "initialDisturbanceStd");
    positive(steeringOffsetStd, "steeringOffsetStd");
    positive(yawRateBiasStd, "yawRateBiasStd");
    positive(accelerationBiasStd, "accelerationBiasStd");
    positive(lidarOffsetStd, "lidarOffsetStd");
    bool finiteOffsets = true;
    for (const double offset : initialOffsets) {
        finiteOffsets = finiteOffsets && std::isfinite(offset);
    }
    if (!finiteOffsets) {
        errors << "prediction.initialOffsets must be finite; ";
    }
    positive(minimumSpeed, "minimumSpeed");
    nonNegative(delayLower, "delayLower");
    if (!(delayUpper >= delayLower) || !std::isfinite(delayUpper)) {
        errors << "prediction.delayUpper must be finite and >= delayLower; ";
    }
    return errors.str();
}

inline std::string ScoringOptions::validationError() const {
    std::ostringstream errors;
    if (maximumIterations < 1) {
        errors << "scoring.maximumIterations must be > 0; ";
    }
    if (!(initialDamping > 0.0) || !std::isfinite(initialDamping)) {
        errors << "scoring.initialDamping must be finite and > 0; ";
    }
    if (!(costTolerance >= 0.0) || !std::isfinite(costTolerance) || !(stepTolerance >= 0.0) ||
        !std::isfinite(stepTolerance)) {
        errors << "scoring tolerances must be finite and >= 0; ";
    }
    if (!(finiteDifferenceStep > 0.0) || !std::isfinite(finiteDifferenceStep)) {
        errors << "scoring.finiteDifferenceStep must be finite and > 0; ";
    }
    bool usable = true;
    for (const double value : scale) {
        usable = usable && value > 0.0 && std::isfinite(value);
    }
    for (const double value : lower) {
        usable = usable && !std::isnan(value);
    }
    for (const double value : upper) {
        usable = usable && !std::isnan(value);
    }
    for (std::size_t i = 0; i < std::min(lower.size(), upper.size()); ++i) {
        usable = usable && !(upper[i] < lower[i]);
    }
    if (!usable) {
        errors << "scoring.scale must be finite and > 0, lower and upper not NaN with lower <= "
                  "upper; ";
    }
    return errors.str();
}

inline std::string OnlineIdentifierConfig::validationError() const {
    std::ostringstream errors;
    errors << gradient.validationError() << prediction.validationError()
           << scoring.validationError() << prior.validationError();
    const auto positive = [&errors](double value, const char* name) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and > 0; ";
        }
    };
    const auto nonNegative = [&errors](double value, const char* name) {
        if (!(value >= 0.0) || !std::isfinite(value)) {
            errors << name << " must be finite and >= 0; ";
        }
    };
    positive(understeerGradientStdFloor, "understeerGradientStdFloor");
    positive(articulationGradientStdFloor, "articulationGradientStdFloor");
    positive(regressionStdFloor, "regressionStdFloor");
    positive(publishPeriod, "publishPeriod");
    nonNegative(minimumRelativeChange, "minimumRelativeChange");
    positive(maximumRelativeStep, "maximumRelativeStep");
    positive(maximumRelativeDeviation, "maximumRelativeDeviation");
    if (!(maximumRelativeDeviation < 1.0)) {
        errors << "maximumRelativeDeviation must be < 1; ";
    }
    positive(windowLength, "windowLength");
    positive(windowPeriod, "windowPeriod");
    positive(windowMinimumAccelerationStd, "windowMinimumAccelerationStd");
    if (!(windowInformationGain > 0.0) || !(windowInformationGain <= 1.0)) {
        errors << "windowInformationGain must lie in (0, 1]; ";
    }
    if (!(lidarDelay >= prediction.delayLower) || !(lidarDelay <= prediction.delayUpper)) {
        errors << "lidarDelay must lie in [prediction.delayLower, prediction.delayUpper]; ";
    }
    nonNegative(loadChangeThreshold, "loadChangeThreshold");
    nonNegative(loadChangeRelativeStd, "loadChangeRelativeStd");
    nonNegative(configurationChangeRelativeStd, "configurationChangeRelativeStd");
    positive(minimumSemitrailerMass, "minimumSemitrailerMass");
    if (!(maximumSemitrailerMass >= minimumSemitrailerMass) ||
        !std::isfinite(maximumSemitrailerMass)) {
        errors << "maximumSemitrailerMass must be finite and >= minimumSemitrailerMass; ";
    }
    return errors.str();
}

inline OnlineStiffnessIdentifier::OnlineStiffnessIdentifier(const Vehicle& vehicle,
                                                            VehicleConfiguration configuration,
                                                            const OnlineIdentifierConfig& config,
                                                            const OnlineIdentifierMemory& memory)
    : config_(config), nominal_(vehicle), vehicle_(vehicle), configuration_(configuration) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    std::ostringstream errors;
    errors << config_.validationError()
           << CorneringStiffnessIdentifier::vehicleError(nominal_,
                                                         VehicleConfiguration::semitrailer);
    if (errors.str().empty()) {
        const auto coupledLoads = CorneringStiffnessIdentifier::axleLoads(nominal_);
        const auto aloneLoads = CorneringStiffnessIdentifier::tractorOnlyAxleLoads(nominal_);
        if (!positive(coupledLoads[0]) || !positive(coupledLoads[1]) ||
            !positive(coupledLoads[2]) || !positive(aloneLoads[0]) || !positive(aloneLoads[1])) {
            errors << "the static axle loads (S6), (S37a) of the nominal vehicle must be "
                      "positive; ";
        } else {
            errors << buildStiffnessPrior(nominal_, config_.prior).message
                   << buildTractorOnlyPrior(nominal_, config_.prior).message;
        }
    }
    validationError_ = errors.str();
    status_.configuration = configuration_;
    if (validationError_.empty()) {
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        regression_.configure(config_.gradient, config_.lidarDelay);
        memory_ = acceptMemory(memory);
        const auto& remembered = entry(configuration_);
        if (remembered.valid) {
            startFrom(remembered, coupled());
        } else {
            startFromPrior();
        }
        status_.lastEvaluationTime = -1.0e300;
    }
}

inline StiffnessMemoryEntry& OnlineStiffnessIdentifier::entry(VehicleConfiguration configuration) {
    return configuration == VehicleConfiguration::tractorOnly ? memory_.tractorOnly
                                                              : memory_.semitrailer;
}

inline StiffnessMemoryEntry OnlineStiffnessIdentifier::current() const {
    StiffnessMemoryEntry out;
    out.valid = true;
    out.loads = loads_;
    out.slip = {fused_[0] + fused_[2], fused_[2], fused_[2] - fused_[1]};
    out.variance = {fusedVariance_[0] + fusedVariance_[2], fusedVariance_[2],
                    fusedVariance_[1] + fusedVariance_[2]};
    if (!coupled()) {
        out.slip[2] = 0.0;
        out.variance[2] = 0.0;
    }
    return out;
}

inline OnlineIdentifierMemory OnlineStiffnessIdentifier::memory() const {
    OnlineIdentifierMemory out = memory_;
    if (validationError_.empty()) {
        (coupled() ? out.semitrailer : out.tractorOnly) = current();
    }
    return out;
}

// Finite, loads > 0 where used, D_i > 0, variances >= 0, and the tyre model
// gives D_i at those loads (the carry (S40a) divides by it).
inline bool OnlineStiffnessIdentifier::usableEntry(const StiffnessMemoryEntry& candidate,
                                                   VehicleConfiguration configuration) const {
    const bool alone = configuration == VehicleConfiguration::tractorOnly;
    bool usable = true;
    for (std::size_t i = 0; i < 3; ++i) {
        const bool used = i < 2 || !alone;
        usable = usable && std::isfinite(candidate.loads[i]) && std::isfinite(candidate.slip[i]) &&
                 std::isfinite(candidate.variance[i]) && candidate.variance[i] >= 0.0 &&
                 (used ? candidate.loads[i] > 0.0 && candidate.slip[i] > 0.0
                       : candidate.loads[i] >= 0.0 && candidate.slip[i] >= 0.0);
    }
    if (usable) {
        const auto prior = priorSlipPerLateralAcceleration(candidate.loads, config_.prior);
        usable = prior[0] > 0.0 && std::isfinite(prior[0]) && prior[1] > 0.0 &&
                 std::isfinite(prior[1]) && std::isfinite(prior[2]) && (alone || prior[2] > 0.0);
    }
    return usable;
}

inline OnlineIdentifierMemory OnlineStiffnessIdentifier::acceptMemory(
    const OnlineIdentifierMemory& memory) {
    OnlineIdentifierMemory out;
    if (memory.tractorOnly.valid) {
        if (usableEntry(memory.tractorOnly, VehicleConfiguration::tractorOnly)) {
            out.tractorOnly = memory.tractorOnly;
        } else {
            ++status_.rejectedMemoryEntries;
        }
    }
    if (memory.semitrailer.valid) {
        if (usableEntry(memory.semitrailer, VehicleConfiguration::semitrailer)) {
            out.semitrailer = memory.semitrailer;
        } else {
            ++status_.rejectedMemoryEntries;
        }
    }
    return out;
}

inline void OnlineStiffnessIdentifier::importMemory(const OnlineIdentifierMemory& memory) {
    if (validationError_.empty()) {
        const auto imported = acceptMemory(memory);
        if (imported.tractorOnly.valid) {
            memory_.tractorOnly = imported.tractorOnly;
        }
        if (imported.semitrailer.valid) {
            memory_.semitrailer = imported.semitrailer;
        }
        const auto& own = coupled() ? imported.semitrailer : imported.tractorOnly;
        if (own.valid) {
            startFrom(own, coupled());
        }
        newGeneration();
    }
}

inline void OnlineStiffnessIdentifier::newGeneration() {
    ++status_.generation;
    if (waiting_) {
        ++status_.discardedWindows;
        waiting_.reset();
    }
}

inline Vehicle OnlineStiffnessIdentifier::vehicle() const {
    Vehicle out = vehicle_;
    if (!coupled()) {
        out.m2 = 0.0;
        out.i2 = 0.0;
    }
    return out;
}

inline Vehicle OnlineStiffnessIdentifier::withSemitrailerMass(double totalMass) const {
    Vehicle out = nominal_;
    out.m2 = std::clamp(totalMass - nominal_.m1, config_.minimumSemitrailerMass,
                        config_.maximumSemitrailerMass);
    out.i2 = nominal_.i2 * out.m2 / nominal_.m2;
    return out;
}

inline bool OnlineStiffnessIdentifier::admissible(const Vec3& coordinates) const {
    return coordinatesAdmissible(coordinates, configuration_);
}

inline Stiffness OnlineStiffnessIdentifier::stiffnessAt(const Vec3& coordinates) const {
    Stiffness stiffness;
    if (coupled()) {
        stiffness = stiffnessFromCoordinates(loads_, coordinates);
    } else {
        stiffness.tractorFront =
            loads_[0] / (kStiffnessGravity * (coordinates[0] + coordinates[2]));
        stiffness.tractorRear = loads_[1] / (kStiffnessGravity * coordinates[2]);
    }
    return stiffness;
}

inline Vec3 OnlineStiffnessIdentifier::coordinatesOf(const Stiffness& stiffness) const {
    Vec3 coordinates{};
    if (coupled()) {
        coordinates = coordinatesFromStiffness(loads_, stiffness);
    } else {
        const double front = loads_[0] / (kStiffnessGravity * stiffness.tractorFront);
        const double rear = loads_[1] / (kStiffnessGravity * stiffness.tractorRear);
        coordinates = {front - rear, 0.0, rear};
    }
    return coordinates;
}

// Equivalent wheelbases of the regression from the published stiffness:
// (S14) with the semitrailer, (S37c) alone. Without positive finite stiffness
// the coupled arms stay geometric and the tractor alone keeps its last arm.
inline void OnlineStiffnessIdentifier::updateWheelbases(const Stiffness& stiffness) {
    if (coupled()) {
        double tractor = vehicle_.a1 + vehicle_.b1;
        double articulation = vehicle_.a2 + vehicle_.b2 - (vehicle_.b1 - vehicle_.d1);
        if (stiffness.tractorFront > 0.0 && stiffness.tractorRear > 0.0 &&
            stiffness.semitrailer > 0.0) {
            const auto equivalent = equivalentWheelbases(vehicle_, stiffness);
            if (std::isfinite(equivalent.tractor) && std::isfinite(equivalent.articulation)) {
                tractor = equivalent.tractor;
                articulation = equivalent.articulation;
            }
        }
        regression_.setWheelbases(tractor, articulation);
    } else {
        const double tractor = tractorOnlyEquivalentWheelbase(vehicle_, stiffness);
        if (tractor > 0.0 && std::isfinite(tractor)) {
            regression_.setWheelbases(tractor, 0.0);
        }
    }
}

inline void OnlineStiffnessIdentifier::start(const Vec3& coordinates, const Vec3& variance) {
    anchor_ = coordinates;
    anchorVariance_ = {
        std::max(variance[0],
                 config_.understeerGradientStdFloor * config_.understeerGradientStdFloor),
        std::max(variance[1],
                 config_.articulationGradientStdFloor * config_.articulationGradientStdFloor),
        variance[2]};
    fused_ = anchor_;
    fusedVariance_ = anchorVariance_;
    status_.configuration = configuration_;
    status_.semitrailerMass = coupled() ? vehicle_.m2 : 0.0;
    status_.coordinates = anchor_;
    status_.stiffness = stiffnessAt(anchor_);
    status_.slipLevelVariance = anchorVariance_[2];
    regression_.reset();
    updateWheelbases(status_.stiffness);
    samples_.clear();
    lidar_.clear();
    restart_ = true;
}

inline void OnlineStiffnessIdentifier::startFromPrior() {
    const auto prior = coupled() ? buildStiffnessPrior(vehicle_, config_.prior)
                                 : buildTractorOnlyPrior(vehicle_, config_.prior);
    start(prior.coordinates, {prior.coordinateCovariance[0][0], prior.coordinateCovariance[1][1],
                              prior.coordinateCovariance[2][2]});
}

inline void OnlineStiffnessIdentifier::startFrom(const StiffnessMemoryEntry& source,
                                                 bool sourceHasSemitrailer) {
    const auto before = priorSlipPerLateralAcceleration(source.loads, config_.prior);
    const auto after = priorSlipPerLateralAcceleration(loads_, config_.prior);
    const double s = config_.configurationChangeRelativeStd;
    const auto carry = [&](std::size_t axle, double& slipOut, double& varianceOut) {
        const double ratio = after[axle] / before[axle];
        slipOut = source.slip[axle] * ratio;
        varianceOut = source.variance[axle] * ratio * ratio + s * s * slipOut * slipOut;
    };
    double front = 0.0;
    double frontVariance = 0.0;
    double rear = 0.0;
    double rearVariance = 0.0;
    carry(0, front, frontVariance);
    carry(1, rear, rearVariance);
    Vec3 coordinates{front - rear, 0.0, rear};
    Vec3 variance{frontVariance + rearVariance, 0.0, rearVariance};
    if (coupled()) {
        double semitrailer = 0.0;
        double semitrailerVariance = 0.0;
        if (config_.rememberSemitrailer && sourceHasSemitrailer) {
            carry(2, semitrailer, semitrailerVariance);
        } else {
            // A coupled semitrailer may be another one: it starts from the prior.
            const auto prior = buildStiffnessPrior(vehicle_, config_.prior);
            semitrailer = loads_[2] / (kStiffnessGravity * prior.stiffness.semitrailer);
            semitrailerVariance = std::pow(config_.prior.relativeStd * semitrailer, 2);
        }
        coordinates[1] = rear - semitrailer;
        variance[1] = rearVariance + semitrailerVariance;
    }
    const Stiffness stiffness = stiffnessAt(coordinates);
    const bool usable = admissible(coordinates) && std::isfinite(stiffness.tractorFront) &&
                        std::isfinite(stiffness.tractorRear) &&
                        std::isfinite(stiffness.semitrailer);
    if (usable) {
        start(coordinates, variance);
    } else {
        startFromPrior();
    }
}

inline void OnlineStiffnessIdentifier::setConfiguration(VehicleConfiguration configuration) {
    if (validationError_.empty() && configuration != configuration_) {
        // Remember the latest fused estimate of the configuration being left.
        const auto leaving = current();
        entry(configuration_) = leaving;
        configuration_ = configuration;
        // The mass estimate before coupling describes the tractor alone; the
        // nominal semitrailer stands until the next estimate.
        vehicle_ = nominal_;
        loads_ = CorneringStiffnessIdentifier::axleLoads(vehicle_, configuration_);
        const auto& remembered = entry(configuration_);
        if (remembered.valid) {
            startFrom(remembered, coupled());
        } else {
            startFrom(leaving, false);
        }
        ++status_.configurationChanges;
        newGeneration();
    }
}

inline void OnlineStiffnessIdentifier::setTotalMass(double totalMass) {
    const auto positive = [](double value) { return value > 0.0 && std::isfinite(value); };
    if (validationError_.empty() && !positive(totalMass)) {
        ++status_.rejectedMasses;
    } else if (validationError_.empty() && coupled()) {
        const Vehicle loaded = withSemitrailerMass(totalMass);
        const auto newLoads = CorneringStiffnessIdentifier::axleLoads(loaded);
        const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
        if (!positive(newLoads[0]) || !positive(newLoads[1]) || !positive(newLoads[2])) {
            ++status_.rejectedMasses;
        } else if (!(std::max({relative(newLoads[0], loads_[0]), relative(newLoads[1], loads_[1]),
                               relative(newLoads[2], loads_[2])}) < config_.loadChangeThreshold)) {
            // (S40): each D_i scaled by the prior's prediction of its load change.
            const auto slipBefore = priorSlipPerLateralAcceleration(loads_, config_.prior);
            const auto slipAfter = priorSlipPerLateralAcceleration(newLoads, config_.prior);
            const auto transfer = [&slipBefore, &slipAfter](const Vec3& c) {
                const double front = (c[0] + c[2]) * slipAfter[0] / slipBefore[0];
                const double rear = c[2] * slipAfter[1] / slipBefore[1];
                const double semitrailer = (c[2] - c[1]) * slipAfter[2] / slipBefore[2];
                return Vec3{front - rear, rear - semitrailer, rear};
            };
            bool computable = true;
            for (std::size_t i = 0; i < 3; ++i) {
                computable = computable && positive(slipBefore[i]) && positive(slipAfter[i]);
            }
            const Vec3 published = transfer(status_.coordinates);
            const Stiffness publishedStiffness = stiffnessFromCoordinates(newLoads, published);
            computable = computable && coordinatesAdmissible(published) &&
                         positive(publishedStiffness.tractorFront) &&
                         positive(publishedStiffness.tractorRear) &&
                         positive(publishedStiffness.semitrailer);
            if (!computable) {
                ++status_.rejectedMasses;
            } else {
                status_.coordinates = published;
                anchor_ = transfer(anchor_);
                fused_ = transfer(fused_);
                // The transfer itself is uncertain: s_L on each D_i, mapped
                // to (K_us, K_ar, l) with the diagonal of Pi (S12).
                const double s = config_.loadChangeRelativeStd;
                const double vFront = std::pow(s * (anchor_[0] + anchor_[2]), 2);
                const double vRear = std::pow(s * anchor_[2], 2);
                const double vSemitrailer = std::pow(s * (anchor_[2] - anchor_[1]), 2);
                anchorVariance_[0] += vFront + vRear;
                anchorVariance_[1] += vRear + vSemitrailer;
                anchorVariance_[2] += vRear;
                status_.slipLevelVariance += vRear;
                fusedVariance_[0] += vFront + vRear;
                fusedVariance_[1] += vRear + vSemitrailer;
                fusedVariance_[2] += vRear;
                regression_.reset();
                vehicle_ = loaded;
                loads_ = newLoads;
                status_.semitrailerMass = vehicle_.m2;
                updateWheelbases(stiffnessFromCoordinates(loads_, status_.coordinates));
                restart_ = true;
                ++status_.payloadChanges;
                newGeneration();
            }
        }
    }
}

inline void OnlineStiffnessIdentifier::addSample(const Sample& sample) {
    const bool finite = std::isfinite(sample.time) && std::isfinite(sample.steering) &&
                        std::isfinite(sample.yawRate) &&
                        std::isfinite(sample.lateralAcceleration) && std::isfinite(sample.speed);
    if (validationError_.empty() && (!finite || !(sample.time > lastSampleTime_))) {
        ++status_.rejectedSamples;
    } else if (validationError_.empty()) {
        lastSampleTime_ = sample.time;
        regression_.addSample(sample);
        if (config_.windowEnabled) {
            samples_.push_back(sample);
            const double oldest = sample.time - config_.windowLength - 1.0;
            while (!samples_.empty() && samples_.front().time < oldest) {
                samples_.pop_front();
            }
            while (!lidar_.empty() && lidar_.front().arrivalTime < oldest) {
                lidar_.pop_front();
            }
        }
    }
}

inline void OnlineStiffnessIdentifier::addLidar(const LidarPacket& packet) {
    const bool finite = std::isfinite(packet.arrivalTime) && std::isfinite(packet.articulation);
    if (validationError_.empty() && !finite) {
        ++status_.rejectedPackets;
    } else if (validationError_.empty() && coupled()) {
        regression_.addLidar(packet);
        if (config_.windowEnabled) {
            lidar_.push_back(packet);
        }
    }
}

inline bool OnlineStiffnessIdentifier::evaluationDue(double time) const {
    return restart_ || !(time - status_.lastEvaluationTime < config_.publishPeriod);
}

inline OnlineStiffnessIdentifier::Fusion OnlineStiffnessIdentifier::fusion(
    const GradientEstimate& gradients) const {
    Fusion out;
    out.candidate = anchor_;
    out.candidate[2] = status_.coordinates[2];
    out.variance = {anchorVariance_[0], anchorVariance_[1], status_.slipLevelVariance};
    const double regressionFloor = config_.regressionStdFloor * config_.regressionStdFloor;
    if (gradients.steering.valid) {
        detail::fuse(out.candidate[0], out.variance[0], gradients.steering.gradient,
                     std::max(gradients.steering.covariance[1][1], regressionFloor));
        out.steadyStateUsed = true;
    }
    if (coupled() && gradients.articulation.valid) {
        detail::fuse(out.candidate[1], out.variance[1], gradients.articulation.gradient,
                     std::max(gradients.articulation.covariance[1][1], regressionFloor));
        out.steadyStateUsed = true;
    }
    return out;
}

inline std::optional<OnlineWindowJob> OnlineStiffnessIdentifier::takeJob(double time) {
    std::optional<OnlineWindowJob> job;
    if (validationError_.empty() && config_.windowEnabled && std::isfinite(time) &&
        evaluationDue(time) && !(time - lastWindowTime_ < config_.windowPeriod)) {
        std::vector<Sample> window;
        for (const auto& s : samples_) {
            if (s.time >= time - config_.windowLength && s.time <= time) {
                window.push_back(s);
            }
        }
        bool excited = window.size() >= 40 &&
                       !(window.back().time - window.front().time < 0.8 * config_.windowLength);
        if (excited) {
            double mean = 0.0;
            for (const auto& s : window) {
                mean += s.lateralAcceleration;
            }
            mean /= static_cast<double>(window.size());
            double spread = 0.0;
            for (const auto& s : window) {
                spread += (s.lateralAcceleration - mean) * (s.lateralAcceleration - mean);
            }
            spread = std::sqrt(spread / static_cast<double>(window.size()));
            excited = !(spread < config_.windowMinimumAccelerationStd);
        }
        if (excited) {
            lastWindowTime_ = time;
            ++status_.windowSolves;
            const Fusion startPoint = fusion(regression_.estimate());
            job.emplace();
            job->generation = status_.generation;
            job->sequence = ++jobsTaken_;
            job->configuration = configuration_;
            job->time = time;
            job->vehicle = vehicle_;
            job->prediction = config_.prediction;
            job->scoring = config_.scoring;
            job->lidarDelay = config_.lidarDelay;
            job->informationGain = config_.windowInformationGain;
            job->start = startPoint.candidate;
            job->variance = startPoint.variance;
            job->samples = std::move(window);
            job->lidar.assign(lidar_.begin(), lidar_.end());
        }
    }
    return job;
}

// The prior of the solve is the start with the diagonal of its variances
// (correlations ignored), the lidar delay fixed at its nominal value; the
// solve is accepted when it converges, shrinks std(l) by informationGain and
// stays admissible (section 9.4).
inline OnlineWindowOutcome OnlineStiffnessIdentifier::runJob(const OnlineWindowJob& job) {
    const auto clock = std::chrono::steady_clock::now();
    OnlineWindowOutcome outcome;
    outcome.generation = job.generation;
    outcome.sequence = job.sequence;
    outcome.configuration = job.configuration;
    outcome.coordinates = job.start;
    outcome.variance = job.variance;
    const bool alone = job.configuration == VehicleConfiguration::tractorOnly;
    // Window parameters: (K_us, K_ar, l) coupled, (K_us, l) alone.
    const std::vector<std::size_t> index =
        alone ? std::vector<std::size_t>{0, 2} : std::vector<std::size_t>{0, 1, 2};
    const std::size_t n = index.size();
    std::vector<double> mean(n);
    std::vector<double> information(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        mean[i] = job.start[index[i]];
        information[i * n + i] = 1.0 / job.variance[index[i]];
    }
    ScoringOptions scoring = job.scoring;
    if (scoring.scale.empty()) {
        scoring.scale.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            scoring.scale[i] = std::sqrt(job.variance[index[i]]);
        }
    }
    detail::ScoringResult solved;
    if (alone) {
        const detail::TractorWindowProblem problem(job.vehicle, job.samples, job.lidar,
                                                   job.prediction);
        solved.failed = !problem.usable();
        if (problem.usable()) {
            solved = detail::fisherScoring(
                [&problem](const std::vector<double>& t) {
                    return problem.evaluate({t[0], 0.0, t[1]});
                },
                mean, mean, information, scoring);
        }
    } else {
        const detail::CoupledWindowProblem problem(job.vehicle, job.samples, job.lidar,
                                                   job.prediction);
        const double delay = job.lidarDelay;
        solved.failed = !problem.usable();
        if (problem.usable()) {
            solved = detail::fisherScoring(
                [&problem, delay](const std::vector<double>& t) {
                    return problem.evaluate({t[0], t[1], t[2]}, delay);
                },
                mean, mean, information, scoring);
        }
    }
    outcome.solved = !solved.failed;
    outcome.converged = outcome.solved && solved.converged;
    outcome.iterations = solved.iterations;
    outcome.evaluations = solved.evaluations;
    if (outcome.converged) {
        const double posterior = solved.covariance[n * n - 1];
        const Vec3 solution{solved.parameters[0], alone ? 0.0 : solved.parameters[1],
                            solved.parameters[n - 1]};
        if (std::sqrt(posterior) < job.informationGain * std::sqrt(job.variance[2]) &&
            coordinatesAdmissible(solution, job.configuration)) {
            outcome.accepted = true;
            outcome.coordinates = solution;
            for (std::size_t i = 0; i < n; ++i) {
                outcome.variance[index[i]] = solved.covariance[i * n + i];
            }
        }
    }
    outcome.computeSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count();
    return outcome;
}

inline void OnlineStiffnessIdentifier::handBack(const OnlineWindowOutcome& outcome) {
    if (validationError_.empty()) {
        status_.lastWindowComputeSeconds = outcome.computeSeconds;
        status_.windowComputeSeconds += outcome.computeSeconds;
        if (outcome.generation != status_.generation || outcome.configuration != configuration_ ||
            outcome.sequence <= newestHandedBack_ || outcome.sequence > jobsTaken_) {
            ++status_.discardedWindows;
        } else {
            if (waiting_) {
                ++status_.discardedWindows;
            }
            newestHandedBack_ = outcome.sequence;
            waiting_ = outcome;
        }
    }
}

inline std::optional<OnlineIdentifierUpdate> OnlineStiffnessIdentifier::publish(double time) {
    std::optional<OnlineIdentifierUpdate> update;
    if (validationError_.empty() && !std::isfinite(time)) {
        ++status_.rejectedEvaluations;
    } else if (validationError_.empty() && evaluationDue(time)) {
        status_.lastEvaluationTime = time;
        status_.gradients = regression_.estimate();
        Fusion result = fusion(status_.gradients);
        bool windowUsed = false;
        if (waiting_ && waiting_->accepted) {
            result.candidate = waiting_->coordinates;
            result.variance[0] = waiting_->variance[0];
            result.variance[2] = waiting_->variance[2];
            if (coupled()) {
                result.variance[1] = waiting_->variance[1];
            }
            windowUsed = true;
            ++status_.windowAccepted;
            status_.slipLevelVariance = result.variance[2];
        }
        waiting_.reset();
        if (admissible(result.candidate)) {
            fused_ = result.candidate;
            fusedVariance_ = result.variance;
            // Rate limit against the published value and bound against the
            // start values at the current loads, axle by axle.
            const Stiffness target = stiffnessAt(result.candidate);
            const Stiffness reference = stiffnessAt(anchor_);
            const Stiffness published = restart_ ? reference : status_.stiffness;
            const auto limit = [this](double wanted, double last, double anchor) {
                const double stepped =
                    std::clamp(wanted, last * (1.0 - config_.maximumRelativeStep),
                               last * (1.0 + config_.maximumRelativeStep));
                return std::clamp(stepped, anchor * (1.0 - config_.maximumRelativeDeviation),
                                  anchor * (1.0 + config_.maximumRelativeDeviation));
            };
            Stiffness next;
            next.tractorFront =
                limit(target.tractorFront, published.tractorFront, reference.tractorFront);
            next.tractorRear =
                limit(target.tractorRear, published.tractorRear, reference.tractorRear);
            if (coupled()) {
                next.semitrailer =
                    limit(target.semitrailer, published.semitrailer, reference.semitrailer);
            }
            const auto relative = [](double a, double b) { return std::abs(a - b) / b; };
            double change = std::max(relative(next.tractorFront, status_.stiffness.tractorFront),
                                     relative(next.tractorRear, status_.stiffness.tractorRear));
            if (coupled()) {
                change =
                    std::max(change, relative(next.semitrailer, status_.stiffness.semitrailer));
            }
            if (restart_ || !(change < config_.minimumRelativeChange)) {
                update = OnlineIdentifierUpdate{time,
                                                configuration_,
                                                next,
                                                coordinatesOf(next),
                                                result.steadyStateUsed,
                                                windowUsed,
                                                restart_};
                status_.stiffness = next;
                status_.coordinates = update->coordinates;
                updateWheelbases(next);
                ++status_.publications;
                restart_ = false;
            }
        }
    }
    return update;
}

inline std::optional<OnlineIdentifierUpdate> OnlineStiffnessIdentifier::poll(double time) {
    const auto job = takeJob(time);
    if (job) {
        handBack(runJob(*job));
    }
    return publish(time);
}

}  // namespace csi
```

### F.6 自测程序 `online_stiffness_identifier_test.cpp`

```cpp
// Self-contained test of online_stiffness_identifier.hpp (C++17 standard
// library only, docs/5 chapter 9). One tractor drives alone, coupled with a
// semitrailer under a total-mass estimate, alone again and coupled with a
// heavier payload. (S37b) and (K27) are integrated by RK4 with a road-bank
// field, the steering holding the intended curvature on the bank, and sampled
// like the real sensors (offsets, noise, an accelerometer scale and bias, the
// bank in the specific force, lidar delays of 100-400 ms known by arrival
// only); the true tyres differ from the generic prior.
//  1. the first publications are the tyre-data prior;
//  2. regression and window solves move the estimate toward the truth;
//  3. every publication but a restart moves each axle by at most 5 %;
//  4. uncoupling restarts from the memory (S40a); memory export and import;
//  5. the asynchronous path reproduces poll() bit for bit when outcomes come
//     back before the next evaluation, stale outcomes are discarded;
//  6. invalid input is rejected and counted, nothing is thrown.
// Exit code 0 when every check passes. An optional argument replaces the
// noise seed (the tolerances hold with margin for other seeds too).
#include "online_stiffness_identifier.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = csi::kStiffnessGravity;

int failures = 0;

void check(bool passed, const char* what, double value, double reference) {
    std::printf("  %-56s %s  (%.6g, reference %.6g)\n", what, passed ? "ok  " : "FAIL", value,
                reference);
    failures += passed ? 0 : 1;
}

double relative(double value, double reference) { return std::abs(value / reference - 1.0); }

bool same(const csi::Stiffness& a, const csi::Stiffness& b) {
    return a.tractorFront == b.tractorFront && a.tractorRear == b.tractorRear &&
           a.semitrailer == b.semitrailer;
}

bool sameUpdate(const csi::OnlineIdentifierUpdate& a, const csi::OnlineIdentifierUpdate& b) {
    return a.time == b.time && a.configuration == b.configuration &&
           same(a.stiffness, b.stiffness) && a.coordinates == b.coordinates &&
           a.steadyStateUsed == b.steadyStateUsed && a.windowUsed == b.windowUsed &&
           a.restarted == b.restarted;
}

// Gaussian noise from a fully specified engine and Box-Muller.
class Noise {
public:
    explicit Noise(std::uint64_t seed) : engine_(seed) {}
    double uniform() { return static_cast<double>(engine_() >> 11) * 0x1.0p-53; }
    double uniform(double lower, double upper) { return lower + (upper - lower) * uniform(); }
    double normal() {
        const double u1 = std::max(uniform(), 1.0e-300);
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::mt19937_64 engine_;
};

// ---- Truth: (S37b) alone, (K27) coupled, true tyres ------------------------------

struct Truth {
    csi::Vehicle vehicle{8000.0, 25000.0, 1.5, 2.5, 2.5, 18000.0, 140000.0, 4.0, 3.0, 0.0, 1.0696};
    // (B1) with coefficients and load sensitivities unlike the generic prior.
    csi::StiffnessPriorConfig tyres{{2, 36000.0, 6.1, -0.15},
                                    {4, 33000.0, 6.2, -0.25},
                                    {6, 44000.0, 5.3, -0.25},
                                    {},
                                    0.25};
    double steeringOffset{0.12 * kDeg};
    double yawRateBias{0.15 * kDeg};
    double lidarOffset{0.3 * kDeg};
    double accelerometerScale{1.0589};
    double accelerometerBias{0.04};
};

// The vehicle with the semitrailer mass m2, the inertia scaled with it (S40b).
csi::Vehicle withPayload(const csi::Vehicle& nominal, double m2) {
    csi::Vehicle v = nominal;
    v.m2 = m2;
    v.i2 = nominal.i2 * m2 / nominal.m2;
    return v;
}

// m2 = 0: the tractor alone.
csi::Stiffness trueStiffness(const Truth& truth, double m2) {
    return m2 > 0.0
               ? csi::buildStiffnessPrior(withPayload(truth.vehicle, m2), truth.tyres).stiffness
               : csi::buildTractorOnlyPrior(truth.vehicle, truth.tyres).stiffness;
}

// Four states either way; alone r2 and phi stay zero.
csi::LinearModel truthModel(const csi::Vehicle& v, const csi::Stiffness& c, bool coupled,
                            double u) {
    csi::LinearModel m;
    if (coupled) {
        m = csi::CorneringStiffnessIdentifier::model(v, c, u);
    } else {
        const auto t = csi::CorneringStiffnessIdentifier::tractorModel(v, c, u);
        for (std::size_t i = 0; i < 2; ++i) {
            m.a[i][0] = t.a[i][0];
            m.a[i][1] = t.a[i][1];
            m.b[i] = t.b[i];
        }
    }
    return m;
}

// Road-wheel angle of the steady state with U r1 = U r2 = lateral on the bank
// field gb: rows 0..n-1 of A x + B delta + e1 gb = 0 for [vy1, (phi,) delta].
double steadySteering(const csi::LinearModel& m, bool coupled, double u, double lateral,
                      double gb) {
    const std::size_t n = coupled ? 3 : 2;
    const double r = lateral / u;
    std::array<std::array<double, 4>, 3> a{};
    for (std::size_t i = 0; i < n; ++i) {
        a[i][0] = m.a[i][0];
        if (coupled) {
            a[i][1] = m.a[i][3];
        }
        a[i][n - 1] = m.b[i];
        a[i][n] = -(m.a[i][1] + m.a[i][2]) * r - (i == 0 ? gb : 0.0);
    }
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t row = c + 1; row < n; ++row) {
            pivot = std::abs(a[row][c]) > std::abs(a[pivot][c]) ? row : pivot;
        }
        std::swap(a[c], a[pivot]);
        for (std::size_t row = 0; row < n; ++row) {
            const double f = row == c ? 0.0 : a[row][c] / a[c][c];
            for (std::size_t j = 0; j <= n; ++j) {
                a[row][j] -= f * a[c][j];
            }
        }
    }
    return a[n - 1][n] / a[n - 1][n - 1];
}

double blend(double s) {
    const double clamped = std::min(std::max(s, 0.0), 1.0);
    return 0.5 - 0.5 * std::cos(kPi * clamped);
}

// Target lateral acceleration of one 30 s manoeuvre that starts and ends at
// zero: staircase, pseudo-random steer, sine steer, or a steady curve to the
// side `sign`. [m/s^2]
std::vector<double> manoeuvre(std::size_t kind, double sign, double step, Noise& noise) {
    const double duration = 30.0;
    const auto count = static_cast<std::size_t>(std::lround(duration / step));
    std::vector<double> out(count);
    if (kind == 3) {
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = sign * 1.5 * std::min(blend(t / 3.0), blend((duration - t) / 3.0));
        }
    } else if (kind == 0) {
        const std::array<double, 6> levels{0.7, 1.4, 0.0, -0.7, -1.4, 0.0};
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            const auto stage = std::min(static_cast<std::size_t>(t / 5.0), levels.size() - 1);
            const double level = stage == 0 ? 0.0 : levels[stage - 1];
            out[i] = level + (levels[stage] - level) *
                                 blend((t - 5.0 * static_cast<double>(stage)) / 2.0);
        }
    } else if (kind == 1) {
        std::array<double, 30> frequency{};
        std::array<double, 30> phase{};
        for (std::size_t k = 0; k < frequency.size(); ++k) {
            frequency[k] = 0.05 * std::pow(1.2 / 0.05, static_cast<double>(k) / 29.0);
            phase[k] = 2.0 * kPi * noise.uniform();
        }
        double squares = 0.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            double value = 0.0;
            for (std::size_t k = 0; k < frequency.size(); ++k) {
                value += std::cos(2.0 * kPi * frequency[k] * t + phase[k]);
            }
            out[i] = value;
            squares += value * value;
        }
        const double scale = 1.0 / std::sqrt(squares / static_cast<double>(count));
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] *= scale * std::min(blend(t / 2.0), blend((duration - t) / 2.0));
        }
    } else {
        const double frequency = 0.3;
        const double fade = 0.5 / frequency;
        for (std::size_t i = 0; i < count; ++i) {
            const double t = static_cast<double>(i) * step;
            out[i] = 1.5 * std::min(blend(t / fade), blend((duration - t) / fade)) *
                     std::sin(2.0 * kPi * frequency * t);
        }
    }
    return out;
}

struct Profile {
    double step{0.002};
    std::vector<double> lateral;  // intended U r [m/s^2]
    std::vector<double> speed;    // [m/s]
    std::vector<double> bank;     // in-plane gravity g_b [m/s^2]
};

// Blocks of 6 s straight running, during which the speed moves to the block's
// and the crossfall changes side (2 %), and a 30 s manoeuvre with a
// superelevation of 2.5 % per 1.4 m/s^2 of its target lateral acceleration on
// top; 6 s straight at the end.
Profile phaseProfile(std::size_t blocks, Noise& noise) {
    const std::array<double, 5> speeds{14.0, 18.0, 22.0, 16.0, 20.0};
    Profile p;
    const auto straight = static_cast<std::size_t>(std::lround(6.0 / p.step));
    double speed = speeds[0];
    double crossfall = 0.02;
    for (std::size_t b = 0; b <= blocks; ++b) {
        const double target = b < blocks ? speeds[b % speeds.size()] : speed;
        const double nextCrossfall = -crossfall;
        for (std::size_t i = 0; i < straight; ++i) {
            const double t = static_cast<double>(i) * p.step;
            p.speed.push_back(speed + (target - speed) * blend(t / 4.0));
            p.lateral.push_back(0.0);
            p.bank.push_back(kGravity * (crossfall + (nextCrossfall - crossfall) * blend(t / 4.0)));
        }
        speed = target;
        crossfall = nextCrossfall;
        if (b < blocks) {
            const double sign = (b / 4) % 2 == 0 ? 1.0 : -1.0;
            for (const double lateral : manoeuvre(b % 4, sign, p.step, noise)) {
                p.speed.push_back(speed);
                p.lateral.push_back(lateral);
                p.bank.push_back(kGravity * (crossfall + 0.025 * lateral / 1.4));
            }
        }
    }
    return p;
}

struct Drive {
    std::vector<csi::Sample> samples;     // 20 Hz
    std::vector<csi::LidarPacket> lidar;  // 10 Hz, in arrival order
};

// RK4 at the profile step with the model at the mid-step speed, steering and
// bank linear inside the step.
Drive simulate(const Truth& truth, const csi::Vehicle& vehicle, const csi::Stiffness& stiffness,
               bool coupled, const Profile& profile, Noise& noise) {
    const double h = profile.step;
    const std::size_t perSample = 25;
    const std::size_t perScan = 50;
    const auto phase = static_cast<std::size_t>(noise.uniform() * static_cast<double>(perScan));
    std::vector<double> steering(profile.speed.size());
    for (std::size_t i = 0; i < steering.size(); ++i) {
        const double u = profile.speed[i];
        steering[i] = steadySteering(truthModel(vehicle, stiffness, coupled, u), coupled, u,
                                     profile.lateral[i], profile.bank[i]);
    }
    const auto derivative = [](const csi::LinearModel& m, const csi::Vec4& x, double delta,
                               double gb) {
        csi::Vec4 dx{};
        for (std::size_t i = 0; i < 4; ++i) {
            for (std::size_t j = 0; j < 4; ++j) {
                dx[i] += m.a[i][j] * x[j];
            }
            dx[i] += m.b[i] * delta;
        }
        dx[0] += gb;
        return dx;
    };
    Drive drive;
    std::vector<std::pair<double, double>> scans;  // (scan time, articulation)
    csi::Vec4 x{};
    for (std::size_t i = 0; i + 1 < steering.size(); ++i) {
        const double t = static_cast<double>(i) * h;
        if (i % perSample == 0) {
            const double u = profile.speed[i];
            const auto dx = derivative(truthModel(vehicle, stiffness, coupled, u), x, steering[i],
                                       profile.bank[i]);
            csi::Sample s;
            s.time = t;
            s.steering = steering[i] + truth.steeringOffset + 0.02 * kDeg * noise.normal();
            s.yawRate = x[1] + truth.yawRateBias + 0.1 * kDeg * noise.normal();
            // The accelerometer reads the specific force: the bank is gravity.
            s.lateralAcceleration =
                truth.accelerometerScale * (dx[0] - profile.bank[i] + u * x[1]) +
                truth.accelerometerBias + 0.05 * noise.normal();
            s.speed = u + 0.02 * noise.normal();
            drive.samples.push_back(s);
        }
        if (coupled && i >= phase && (i - phase) % perScan == 0) {
            scans.emplace_back(t, x[3]);
        }
        const auto m = truthModel(vehicle, stiffness, coupled,
                                  0.5 * (profile.speed[i] + profile.speed[i + 1]));
        const double d0 = steering[i];
        const double d1 = steering[i + 1];
        const double dm = 0.5 * (d0 + d1);
        const double g0 = profile.bank[i];
        const double g1 = profile.bank[i + 1];
        const double gm = 0.5 * (g0 + g1);
        const auto k1 = derivative(m, x, d0, g0);
        csi::Vec4 y{};
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k1[j];
        }
        const auto k2 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + 0.5 * h * k2[j];
        }
        const auto k3 = derivative(m, y, dm, gm);
        for (std::size_t j = 0; j < 4; ++j) {
            y[j] = x[j] + h * k3[j];
        }
        const auto k4 = derivative(m, y, d1, g1);
        for (std::size_t j = 0; j < 4; ++j) {
            x[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
    }
    const double last = drive.samples.back().time;
    for (const auto& scan : scans) {
        const double arrival = scan.first + noise.uniform(0.1, 0.4);
        if (arrival <= last) {
            drive.lidar.push_back(
                {arrival, scan.second + truth.lidarOffset + 0.5 * kDeg * noise.normal()});
        }
    }
    std::sort(drive.lidar.begin(), drive.lidar.end(),
              [](const csi::LidarPacket& a, const csi::LidarPacket& b) {
                  return a.arrivalTime < b.arrivalTime;
              });
    return drive;
}

// ---- Scenario ----------------------------------------------------------------

struct Phase {
    csi::VehicleConfiguration configuration{};
    double semitrailerMass{};  // true m2; 0 alone [kg]
    csi::Stiffness truth{};
    Drive drive;
};

// 12 % high when it arrives 30 s after the coupling, settling on the truth.
double totalMassEstimate(double totalMass, double t) {
    return totalMass * (1.0 + 0.12 * std::exp(-(t - 30.0) / 40.0));
}

double phaseStart(const std::vector<Phase>& phases, std::size_t index) {
    double offset = 0.0;
    for (std::size_t p = 0; p < index; ++p) {
        offset += phases[p].drive.samples.back().time + 60.0;
    }
    return offset;
}

// Feeds one phase on the identifier clock shifted by `offset`; cycle(time)
// after every sample, until stopAfter() returns true.
template <class Cycle, class Stop>
void feed(csi::OnlineStiffnessIdentifier& identifier, const Phase& phase, double offset,
          double tractorMass, const Cycle& cycle, const Stop& stopAfter) {
    std::size_t next = 0;
    double nextMass = 30.0;
    bool stopped = false;
    for (std::size_t k = 0; k < phase.drive.samples.size() && !stopped; ++k) {
        const auto& raw = phase.drive.samples[k];
        auto sample = raw;
        sample.time += offset;
        identifier.addSample(sample);
        while (next < phase.drive.lidar.size() && phase.drive.lidar[next].arrivalTime <= raw.time) {
            auto packet = phase.drive.lidar[next++];
            packet.arrivalTime += offset;
            identifier.addLidar(packet);
        }
        if (phase.semitrailerMass > 0.0 && raw.time >= nextMass) {
            identifier.setTotalMass(
                totalMassEstimate(tractorMass + phase.semitrailerMass, raw.time));
            nextMass += 1.0;
        }
        cycle(sample.time);
        stopped = stopAfter();
    }
}

template <class Cycle>
void feed(csi::OnlineStiffnessIdentifier& identifier, const Phase& phase, double offset,
          double tractorMass, const Cycle& cycle) {
    feed(identifier, phase, offset, tractorMass, cycle, [] { return false; });
}

struct Trace {
    std::vector<csi::OnlineIdentifierUpdate> publications;
    std::vector<std::size_t> phaseFirst;              // index of each phase's first publication
    std::vector<csi::OnlineIdentifierStatus> ends;    // status at the end of each phase
    std::vector<csi::OnlineIdentifierMemory> before;  // memory() before each phase's switch
    csi::OnlineIdentifierMemory atEnd;
};

// cycle(identifier, time) returns the publication of one control cycle;
// finish(identifier) runs at the end of each phase.
template <class Cycle, class Finish>
Trace runScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::OnlineIdentifierConfig& config, const Cycle& cycle,
                  const Finish& finish) {
    csi::OnlineStiffnessIdentifier identifier(truth.vehicle, phases.front().configuration, config);
    Trace trace;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const double offset = phaseStart(phases, p);
        trace.before.push_back(identifier.memory());
        identifier.setConfiguration(phases[p].configuration);
        trace.phaseFirst.push_back(trace.publications.size());
        feed(identifier, phases[p], offset, truth.vehicle.m1, [&](double now) {
            const auto update = cycle(identifier, now);
            if (update) {
                trace.publications.push_back(*update);
            }
        });
        finish(identifier);
        trace.ends.push_back(identifier.status());
    }
    trace.atEnd = identifier.memory();
    return trace;
}

csi::OnlineIdentifierConfig testConfig(const Truth& truth) {
    csi::OnlineIdentifierConfig config;
    // Standstill gyro calibration at every start (section 9.8).
    config.gradient.yawRateBias = truth.yawRateBias;
    config.prediction.initialOffsets[1] = truth.yawRateBias;
    config.prediction.yawRateBiasStd = 0.02 * kDeg;
    return config;
}

std::optional<csi::OnlineIdentifierUpdate> pollCycle(csi::OnlineStiffnessIdentifier& identifier,
                                                     double now) {
    return identifier.poll(now);
}

csi::OnlineWindowOutcome runOnThread(const csi::OnlineWindowJob& job) {
    csi::OnlineWindowOutcome outcome;
    std::thread worker([&outcome, &job] { outcome = csi::OnlineStiffnessIdentifier::runJob(job); });
    worker.join();
    return outcome;
}

// ---- Checks ------------------------------------------------------------------

// Relative error per axle; the semitrailer's zero alone.
std::array<double, 3> axleErrors(const csi::Stiffness& value, const Phase& phase) {
    const bool coupled = phase.configuration == csi::VehicleConfiguration::semitrailer;
    return {relative(value.tractorFront, phase.truth.tractorFront),
            relative(value.tractorRear, phase.truth.tractorRear),
            coupled ? relative(value.semitrailer, phase.truth.semitrailer) : 0.0};
}

double worstOf(const std::array<double, 3>& errors) {
    return std::max({errors[0], errors[1], errors[2]});
}

void testScenario(const Truth& truth, const std::vector<Phase>& phases,
                  const csi::OnlineIdentifierConfig& config) {
    std::printf("alone, coupled with a total-mass estimate, alone, coupled heavier: poll()\n");
    const auto sync = runScenario(truth, phases, config, pollCycle, [](auto&) {});
    const auto tractorPrior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior).stiffness;
    const auto coupledPrior = csi::buildStiffnessPrior(truth.vehicle, config.prior).stiffness;
    // Window solves and accepted ones within phase p.
    const auto solves = [&sync](std::size_t p) {
        return sync.ends[p].windowSolves - (p > 0 ? sync.ends[p - 1].windowSolves : 0);
    };
    const auto accepted = [&sync](std::size_t p) {
        return sync.ends[p].windowAccepted - (p > 0 ? sync.ends[p - 1].windowAccepted : 0);
    };

    const auto& first = sync.publications.front();
    check(first.restarted && !first.steadyStateUsed && !first.windowUsed && first.time == 0.0 &&
              relative(first.stiffness.tractorFront, tractorPrior.tractorFront) < 1.0e-12 &&
              relative(first.stiffness.tractorRear, tractorPrior.tractorRear) < 1.0e-12 &&
              first.stiffness.semitrailer == 0.0,
          "first publication is the tractor-alone prior", first.stiffness.tractorRear,
          tractorPrior.tractorRear);
    const auto& coupling = sync.publications[sync.phaseFirst[1]];
    check(coupling.restarted && coupling.configuration == csi::VehicleConfiguration::semitrailer &&
              relative(coupling.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "coupling: C2r starts from the coupled prior", coupling.stiffness.semitrailer,
          coupledPrior.semitrailer);

    // Toward the truth: the prior's error and the published one per axle.
    const char* names[4] = {"alone", "coupled 18 t", "alone again", "coupled 26 t"};
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = phases[p].configuration == csi::VehicleConfiguration::semitrailer;
        const auto loaded = withPayload(truth.vehicle, phases[p].semitrailerMass);
        const auto prior =
            coupled ? csi::buildStiffnessPrior(loaded, config.prior).stiffness : tractorPrior;
        const auto priorError = axleErrors(prior, phases[p]);
        const auto error = axleErrors(sync.ends[p].stiffness, phases[p]);
        std::printf("  %s: prior error %.1f / %.1f / %.1f %%, published %.1f / %.1f / %.1f %%, "
                    "windows %zu / %zu\n",
                    names[p], 100.0 * priorError[0], 100.0 * priorError[1], 100.0 * priorError[2],
                    100.0 * error[0], 100.0 * error[1], 100.0 * error[2], accepted(p), solves(p));
        const std::string what =
            std::string(names[p]) + ": worst axle error below 6 % and 0.6 prior";
        check(worstOf(error) < 0.06 && worstOf(error) < 0.6 * worstOf(priorError), what.c_str(),
              worstOf(error), worstOf(priorError));
    }
    // A converged estimate need not publish again (minimumRelativeChange),
    // so regression and windows are read from the status.
    bool regression = true;
    bool windows = true;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const auto& gradients = sync.ends[p].gradients;
        regression = regression && gradients.steering.valid &&
                     (phases[p].configuration == csi::VehicleConfiguration::tractorOnly ||
                      gradients.articulation.valid);
        windows = windows && accepted(p) > 0 && solves(p) > accepted(p);
    }
    check(regression && windows, "every phase: regression fit, windows kept and rejected",
          static_cast<double>(sync.ends.back().windowAccepted),
          static_cast<double>(sync.ends.back().windowSolves));
    const auto& coupledEnd = sync.ends[1];
    check(coupledEnd.payloadChanges >= 2 &&
              relative(coupledEnd.semitrailerMass, phases[1].semitrailerMass) < 0.06 &&
              sync.ends[3].payloadChanges > coupledEnd.payloadChanges &&
              relative(sync.ends[3].semitrailerMass, phases[3].semitrailerMass) < 0.06,
          "applied m2 follows the total-mass estimate (S40b)", sync.ends[3].semitrailerMass,
          phases[3].semitrailerMass);

    // Rate limit: at most maximumRelativeStep per axle except at restarts.
    double largestStep = 0.0;
    for (std::size_t k = 1; k < sync.publications.size(); ++k) {
        const auto& a = sync.publications[k - 1];
        const auto& b = sync.publications[k];
        if (!b.restarted) {
            largestStep = std::max({largestStep,
                                    relative(b.stiffness.tractorFront, a.stiffness.tractorFront),
                                    relative(b.stiffness.tractorRear, a.stiffness.tractorRear)});
            if (b.configuration == csi::VehicleConfiguration::semitrailer) {
                largestStep = std::max(largestStep,
                                       relative(b.stiffness.semitrailer, a.stiffness.semitrailer));
            }
        }
    }
    check(largestStep <= config.maximumRelativeStep * (1.0 + 1.0e-12),
          "largest step between publications (not restarts)", largestStep,
          config.maximumRelativeStep);

    // Uncoupling: same tractor-alone loads, so the start is exactly the
    // remembered D1f, D1r (S40a with a unit ratio).
    const auto& remembered = sync.before[2].tractorOnly;
    const auto aloneLoads = csi::CorneringStiffnessIdentifier::tractorOnlyAxleLoads(truth.vehicle);
    const auto& uncoupled = sync.publications[sync.phaseFirst[2]];
    check(remembered.valid && uncoupled.restarted &&
              relative(uncoupled.stiffness.tractorFront,
                       aloneLoads[0] / (kGravity * remembered.slip[0])) < 1.0e-12 &&
              relative(uncoupled.stiffness.tractorRear,
                       aloneLoads[1] / (kGravity * remembered.slip[1])) < 1.0e-12,
          "uncoupling restarts from the tractor-alone memory", uncoupled.stiffness.tractorRear,
          aloneLoads[1] / (kGravity * remembered.slip[1]));
    // Coupling again: the coupled memory carried to the nominal loads, C2r
    // from the prior.
    const auto& coupledMemory = sync.before[3].semitrailer;
    const auto nominalLoads = csi::CorneringStiffnessIdentifier::axleLoads(truth.vehicle);
    const auto before = csi::priorSlipPerLateralAcceleration(coupledMemory.loads, config.prior);
    const auto after = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double expectedRear =
        nominalLoads[1] / (kGravity * coupledMemory.slip[1] * (after[1] / before[1]));
    const auto& recoupled = sync.publications[sync.phaseFirst[3]];
    check(coupledMemory.valid && recoupled.restarted &&
              relative(recoupled.stiffness.tractorRear, expectedRear) < 1.0e-12 &&
              relative(recoupled.stiffness.semitrailer, coupledPrior.semitrailer) < 1.0e-12,
          "recoupling: memory carried (S40a), C2r from the prior", recoupled.stiffness.tractorRear,
          expectedRear);

    std::printf("the same with every window solve on a worker thread, handed back at once\n");
    const auto immediate = runScenario(
        truth, phases, config,
        [](csi::OnlineStiffnessIdentifier& identifier, double now) {
            if (const auto job = identifier.takeJob(now)) {
                identifier.handBack(runOnThread(*job));
            }
            return identifier.publish(now);
        },
        [](auto&) {});
    bool identical = immediate.publications.size() == sync.publications.size();
    for (std::size_t k = 0; k < sync.publications.size() && identical; ++k) {
        identical = sameUpdate(immediate.publications[k], sync.publications[k]);
    }
    const auto& a = immediate.ends.back();
    const auto& s = sync.ends.back();
    check(identical && a.windowSolves == s.windowSolves && a.windowAccepted == s.windowAccepted &&
              a.discardedWindows == 0 && a.slipLevelVariance == s.slipLevelVariance,
          "asynchronous publications bitwise identical",
          static_cast<double>(immediate.publications.size()),
          static_cast<double>(sync.publications.size()));

    std::printf("window solves handed back 1 s late, while the control cycle goes on\n");
    struct Flight {
        csi::OnlineWindowJob job;
        csi::OnlineWindowOutcome outcome;
        std::thread worker;
        std::size_t due{};
    };
    std::deque<std::unique_ptr<Flight>> flights;
    std::size_t cycles = 0;
    const auto handBackDue = [&](csi::OnlineStiffnessIdentifier& identifier, std::size_t now) {
        while (!flights.empty() && flights.front()->due <= now) {
            flights.front()->worker.join();
            identifier.handBack(flights.front()->outcome);
            flights.pop_front();
        }
    };
    const auto late = runScenario(
        truth, phases, config,
        [&](csi::OnlineStiffnessIdentifier& identifier, double now) {
            ++cycles;
            handBackDue(identifier, cycles);
            if (auto job = identifier.takeJob(now)) {
                auto flight = std::make_unique<Flight>();
                flight->job = std::move(*job);
                flight->due = cycles + 20;
                Flight* raw = flight.get();
                flight->worker = std::thread(
                    [raw] { raw->outcome = csi::OnlineStiffnessIdentifier::runJob(raw->job); });
                flights.push_back(std::move(flight));
            }
            return identifier.publish(now);
        },
        [&](csi::OnlineStiffnessIdentifier& identifier) {
            handBackDue(identifier, std::numeric_limits<std::size_t>::max());
        });
    std::size_t lateWindows = 0;
    for (const auto& update : late.publications) {
        lateWindows += update.windowUsed ? 1 : 0;
    }
    const auto& l = late.ends.back();
    double lateWorst = 0.0;
    for (std::size_t p = 0; p < phases.size(); ++p) {
        lateWorst = std::max(lateWorst, worstOf(axleErrors(late.ends[p].stiffness, phases[p])));
    }
    check(l.windowSolves == s.windowSolves && l.windowAccepted >= 4 && lateWindows >= 4 &&
              l.discardedWindows < l.windowSolves / 4,
          "late outcomes are used by the next evaluation", static_cast<double>(l.windowAccepted),
          static_cast<double>(s.windowAccepted));
    check(lateWorst < 0.06, "late outcomes: worst axle error at the phase ends", lateWorst, 0.06);
    const double meanSolve =
        a.windowComputeSeconds / static_cast<double>(std::max<std::size_t>(a.windowSolves, 1));
    std::printf("  %zu publications; windows %zu / %zu (late %zu / %zu, %zu discarded); "
                "mean solve %.1f ms\n",
                sync.publications.size(), s.windowAccepted, s.windowSolves, l.windowAccepted,
                l.windowSolves, l.discardedWindows, 1.0e3 * meanSolve);

    std::printf("memory export and import\n");
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const auto stored = sync.atEnd;
    csi::OnlineStiffnessIdentifier restarted(truth.vehicle, coupled, config, stored);
    csi::OnlineStiffnessIdentifier imported(truth.vehicle, coupled, config);
    const auto priorStart = imported.poll(0.0);
    imported.importMemory(stored);
    const auto& entry = stored.semitrailer;
    const auto storedBefore = csi::priorSlipPerLateralAcceleration(entry.loads, config.prior);
    const auto storedAfter = csi::priorSlipPerLateralAcceleration(nominalLoads, config.prior);
    const double carriedRear =
        nominalLoads[1] / (kGravity * entry.slip[1] * (storedAfter[1] / storedBefore[1]));
    const auto r0 = restarted.poll(0.0);
    const auto i0 = imported.poll(0.0);
    check(stored.tractorOnly.valid && entry.valid && r0 && i0 && r0->restarted &&
              relative(r0->stiffness.tractorRear, carriedRear) < 1.0e-12 &&
              restarted.memory().tractorOnly.slip == stored.tractorOnly.slip &&
              restarted.memory().tractorOnly.variance == stored.tractorOnly.variance,
          "power cycle: restart carried to the nominal loads (S40a)",
          r0 ? r0->stiffness.tractorRear : 0.0, carriedRear);
    // The same drive into both: importMemory() equals the constructor.
    std::vector<csi::OnlineIdentifierUpdate> fromConstructor;
    std::vector<csi::OnlineIdentifierUpdate> fromImport;
    feed(restarted, phases[3], 0.0, truth.vehicle.m1, [&](double now) {
        if (const auto update = restarted.poll(now)) {
            fromConstructor.push_back(*update);
        }
    }, [&] { return restarted.status().lastEvaluationTime > 150.0; });
    feed(imported, phases[3], 0.0, truth.vehicle.m1, [&](double now) {
        if (const auto update = imported.poll(now)) {
            fromImport.push_back(*update);
        }
    }, [&] { return imported.status().lastEvaluationTime > 150.0; });
    bool equal = priorStart && priorStart->restarted && r0 && i0 && sameUpdate(*r0, *i0) &&
                 fromConstructor.size() == fromImport.size() && fromConstructor.size() >= 3;
    for (std::size_t k = 0; k < fromConstructor.size() && equal; ++k) {
        equal = sameUpdate(fromConstructor[k], fromImport[k]);
    }
    check(equal && imported.status().generation == restarted.status().generation + 1,
          "importMemory() continues exactly like the constructor",
          static_cast<double>(fromImport.size()), static_cast<double>(fromConstructor.size()));
}

// Feeds `phase`, evaluating every cycle but handing nothing back, until a
// window job is taken.
std::optional<csi::OnlineWindowJob> firstJob(csi::OnlineStiffnessIdentifier& identifier,
                                             const Phase& phase, double tractorMass) {
    std::optional<csi::OnlineWindowJob> job;
    feed(
        identifier, phase, 0.0, tractorMass,
        [&](double now) {
            job = identifier.takeJob(now);
            (void)identifier.publish(now);
        },
        [&] { return job.has_value(); });
    return job;
}

void testStaleOutcomes(const Truth& truth, const std::vector<Phase>& phases,
                       const csi::OnlineIdentifierConfig& config) {
    std::printf("stale window outcomes are discarded\n");
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const double m1 = truth.vehicle.m1;
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            identifier.setConfiguration(csi::VehicleConfiguration::tractorOnly);
            identifier.handBack(runOnThread(*job));
            const auto update = identifier.publish(job->time + 1.0);
            passed = identifier.status().discardedWindows == 1 && update && update->restarted &&
                     !update->windowUsed && identifier.status().windowAccepted == 0;
        }
        check(passed, "outcome from before a coupling change",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            const auto generation = identifier.status().generation;
            identifier.setTotalMass(m1 + 1.5 * truth.vehicle.m2);
            const bool applied = identifier.status().generation == generation + 1;
            identifier.handBack(runOnThread(*job));
            passed = applied && identifier.status().discardedWindows == 1;
        }
        check(passed, "outcome from before an applied mass estimate",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        const auto job = firstJob(identifier, phases[1], m1);
        bool passed = job.has_value();
        if (passed) {
            identifier.handBack(runOnThread(*job));
            identifier.importMemory(identifier.memory());
            const auto update = identifier.publish(job->time + 1.0);
            passed = identifier.status().discardedWindows == 1 && update && update->restarted &&
                     !update->windowUsed;
        }
        check(passed, "waiting outcome dropped by a memory import",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
    {
        // Two jobs taken in turn without an evaluation, handed back newest first.
        const auto alone = csi::VehicleConfiguration::tractorOnly;
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, alone, config);
        std::vector<csi::OnlineWindowJob> jobs;
        feed(
            identifier, phases[0], 0.0, m1,
            [&](double now) {
                if (auto job = identifier.takeJob(now)) {
                    jobs.push_back(std::move(*job));
                }
            },
            [&] { return jobs.size() == 2; });
        bool reversed = jobs.size() == 2;
        if (reversed) {
            identifier.handBack(runOnThread(jobs[1]));
            identifier.handBack(runOnThread(jobs[0]));
            reversed = identifier.status().discardedWindows == 1;
        }
        check(reversed, "outcome older than one handed back",
              static_cast<double>(identifier.status().discardedWindows), 1.0);
    }
}

void testInvalidInput(const Truth& truth, const std::vector<Phase>& phases,
                      const csi::OnlineIdentifierConfig& config) {
    std::printf("invalid input is rejected and counted, not thrown\n");
    const auto alone = csi::VehicleConfiguration::tractorOnly;
    const auto coupled = csi::VehicleConfiguration::semitrailer;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    bool threw = false;
    try {
        csi::OnlineStiffnessIdentifier identifier(truth.vehicle, coupled, config);
        (void)identifier.poll(0.0);
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, nan, 0.0, 0.0, 15.0});
        identifier.addSample({0.5, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.0, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({inf, 0.0, 0.0, 0.0, 15.0});
        identifier.addSample({1.05, 0.0, 0.0, 0.0, 0.0});  // standstill: accepted
        identifier.addLidar({nan, 0.0});
        identifier.addLidar({1.0, inf});
        identifier.addLidar({1.0, 0.0});
        identifier.setTotalMass(nan);
        identifier.setTotalMass(0.0);
        identifier.setTotalMass(-5.0);
        const auto rejectedTime = identifier.poll(nan);
        const auto& s = identifier.status();
        check(s.rejectedSamples == 4, "non-finite, earlier or repeated samples rejected",
              static_cast<double>(s.rejectedSamples), 4.0);
        check(s.rejectedPackets == 2, "non-finite lidar packets rejected",
              static_cast<double>(s.rejectedPackets), 2.0);
        check(s.rejectedMasses == 3 && s.payloadChanges == 0,
              "non-finite or non-positive masses rejected", static_cast<double>(s.rejectedMasses),
              3.0);
        check(!rejectedTime && s.rejectedEvaluations == 1, "non-finite evaluation time rejected",
              static_cast<double>(s.rejectedEvaluations), 1.0);
        csi::OnlineStiffnessIdentifier tractor(truth.vehicle, alone, config);
        tractor.setTotalMass(40000.0);
        check(tractor.status().rejectedMasses == 0 && tractor.status().payloadChanges == 0 &&
                  tractor.vehicle().m2 == 0.0,
              "a mass estimate alone is ignored", 0.0, 0.0);

        auto badConfig = config;
        badConfig.scoring.initialDamping = 0.0;
        csi::OnlineStiffnessIdentifier invalid(truth.vehicle, alone, badConfig);
        invalid.addSample({1.0, nan, 0.0, 0.0, 15.0});
        invalid.setTotalMass(nan);
        check(invalid.validationError().find("initialDamping") != std::string::npos &&
                  !invalid.poll(0.0) && !invalid.takeJob(0.0) &&
                  invalid.status().rejectedSamples == 0 && !invalid.memory().tractorOnly.valid,
              "invalid configuration reported, nothing published", 0.0, 0.0);
        auto noSemitrailer = truth.vehicle;
        noSemitrailer.m2 = nan;
        const csi::OnlineStiffnessIdentifier unusable(noSemitrailer, alone, config);
        check(unusable.validationError().find("m2") != std::string::npos,
              "both configurations must be representable", 0.0, 0.0);
        auto badPrior = config;
        badPrior.prior.semitrailer.tyres = 0;
        const csi::OnlineStiffnessIdentifier noPrior(truth.vehicle, alone, badPrior);
        check(noPrior.validationError().find("tyres") != std::string::npos,
              "invalid tyre data reported", 0.0, 0.0);

        // Memory entries: one corrupt, one with a negative variance.
        csi::OnlineIdentifierMemory corrupt;
        corrupt.tractorOnly = {
            true, {49050.0, 29430.0, 0.0}, {0.02, nan, 0.0}, {1.0e-6, 1.0e-6, 0.0}};
        corrupt.semitrailer = {true, {50000.0, 100000.0, 100000.0}, {0.02, 0.02, 0.02},
                               {1.0e-6, -1.0e-6, 1.0e-6}};
        csi::OnlineStiffnessIdentifier fresh(truth.vehicle, alone, config, corrupt);
        const auto start = fresh.poll(0.0);
        const auto prior = csi::buildTractorOnlyPrior(truth.vehicle, config.prior);
        fresh.importMemory(corrupt);
        check(fresh.status().rejectedMemoryEntries == 4 && start &&
                  relative(start->stiffness.tractorRear, prior.stiffness.tractorRear) < 1.0e-12 &&
                  !fresh.memory().semitrailer.valid,
              "unusable memory entries ignored and counted",
              static_cast<double>(fresh.status().rejectedMemoryEntries), 4.0);

        // Window data the filter cannot use: a standstill sample, a scoring
        // scale of the wrong size.
        csi::OnlineStiffnessIdentifier source(truth.vehicle, coupled, config);
        auto job = firstJob(source, phases[1], truth.vehicle.m1);
        bool rejected = job.has_value();
        if (rejected) {
            auto standstill = *job;
            standstill.samples[standstill.samples.size() / 2].speed = 0.0;
            auto wrongScale = *job;
            wrongScale.scoring.scale = {1.0, 1.0};
            auto empty = *job;
            empty.samples.resize(1);
            const auto a = csi::OnlineStiffnessIdentifier::runJob(standstill);
            const auto b = csi::OnlineStiffnessIdentifier::runJob(wrongScale);
            const auto c = csi::OnlineStiffnessIdentifier::runJob(empty);
            rejected = !a.solved && !a.accepted && !b.solved && !b.accepted && !c.solved &&
                       !c.accepted && a.coordinates == job->start;
        }
        check(rejected, "unusable window data: not solved, not accepted", 0.0, 0.0);
    } catch (...) {
        threw = true;
    }
    check(!threw, "no exception escaped", threw ? 1.0 : 0.0, 0.0);
}

}  // namespace

int main(int argc, char** argv) {
    const Truth truth;
    Noise noise(argc > 1 ? std::stoull(argv[1]) : 2031);
    const std::array<double, 4> masses{0.0, 18000.0, 0.0, 26000.0};
    const std::array<std::size_t, 4> blocks{12, 12, 8, 12};
    std::vector<Phase> phases(masses.size());
    for (std::size_t p = 0; p < phases.size(); ++p) {
        const bool coupled = masses[p] > 0.0;
        phases[p].configuration = coupled ? csi::VehicleConfiguration::semitrailer
                                          : csi::VehicleConfiguration::tractorOnly;
        phases[p].semitrailerMass = masses[p];
        phases[p].truth = trueStiffness(truth, masses[p]);
        const auto vehicle = coupled ? withPayload(truth.vehicle, masses[p]) : truth.vehicle;
        phases[p].drive = simulate(truth, vehicle, phases[p].truth, coupled,
                                   phaseProfile(blocks[p], noise), noise);
    }
    const auto config = testConfig(truth);
    testInvalidInput(truth, phases, config);
    testScenario(truth, phases, config);
    testStaleOutcomes(truth, phases, config);
    if (failures == 0) {
        std::printf("All online identifier checks passed.\n");
    } else {
        std::printf("%d online identifier checks FAILED.\n", failures);
    }
    return failures == 0 ? 0 : 1;
}
```
