# 牵引车—半挂车侧偏刚度的 PSO 在线辨识（迁移版）

本文是 [`5_cornering_stiffness_estimation.md`](5_cornering_stiffness_estimation.md)（下称 docs/5）中 **PSO 周期批处理**的自含迁移版：车上周期性地对最近的直行起始段重跑
PSO 输出误差拟合，在线辨识牵引车—半挂车三个整轴侧偏刚度 \(C_{1f},C_{1r},C_{2r}\)（带挂），或牵引车单独行驶时的 \(C_{1f},C_{1r}\)（不带挂），按挂接状态自动切换。
本文**不建模路面横坡**。迁移只需本文：原理与公式（第 1–5 章）、配置（第 6 章）、验证与结果（第 7 章）、迁移步骤（第 8 章），以及附录 B–E 中与仓库 `standalone/`
目录逐字相同的四个 C++17 文件（只依赖标准库）。目标工程可以已有 docs/1、docs/2 的车辆模型实现（第 2.4 节说明怎样与之对照），不需要 docs/5。

**记号与编号。** 车辆参数、坐标系与 (K…) 公式编号沿用 [`1_truck_model_key_formula.md`](1_truck_model_key_formula.md)（下称 docs/1），用到的 docs/1 公式在第 2.1 节照录。
其余公式保留 docs/5 的编号 (S…)、(B…)，与代码注释中的编号一致，所以编号不连续是正常的。代码注释里的 "docs/5 section …"、"appendix …" 指 docs/5 的章节，
与本文章节的对应见附录 A。本文内部引用写"第 x.y 节"，引用 docs/5 写"docs/5 §x.y"。全文 SI 单位；代码中角度一律为弧度，表中换算为度只为便于阅读。

---

## 0. 摘要

### 0.1 做什么

- **辨识什么。** 带挂时待估量 \(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r},\ln C_{2r}]^T\)，不带挂时 \([\ln C_{1f},\ln C_{1r}]^T\)。挂接状态由整车给出。构型切换时丢弃已收集的段，
  所以每一批只含当前构型的数据；每种构型各自记住本次上电中上次发布的批处理结果（刚度与当时的轴荷，不含数据），切换回来时作起点值（第 5.6 节）。
- **一批怎么算（第 4 章）。** 在保留的若干段数据上，用 docs/1 (K27) 模型（含多轴组的偏航阻尼项 (S13b)；不带挂为 (S37b)）从直行零状态开环仿真每一段，
  比较横摆角速度、铰接角（只在带挂时；雷达按已知平均时延对齐）与侧向加速度；PSO 在按物理范围给定的盒子里搜索 \(\boldsymbol\theta\)，Levenberg–Marquardt 精修收尾。
  转角、陀螺零偏（带挂时还有雷达零偏）取各段直行引导段的均值，加速度计比例与零偏在准则内闭式求出，不需要离线标定。
- **怎么在线（第 5 章）。** 每个采样检查最近 2 s 是否稳定直行，是就开一段（这 2 s 作引导段），段长到 60 s、车速低于 5 m/s 或采样中断时结束；
  当前构型新攒够 120 s 的段、且保留段不少于 3 段时，在最新的至多 20 段上跑一批。一批在 PC 上要数秒到十几秒，用异步接口放在控制任务之外。
- **每个控制周期的输入。** 一个采样 `csi::Sample`（时刻、转角、横摆角速度、侧向加速度计读数、车速）；带挂时新到的雷达帧 `csi::LidarPacket`（到达时刻、铰接角）；
  去抖后的挂接状态；本次挂接之后、已收敛的总质量估计（第 3 章、第 5.7 节）。
- **输出与发布时刻。** `PeriodicPsoUpdate`（时刻、构型、刚度、`fromBatch`）与 `vehicle()`（已应用的半挂车质量与惯量），供 MPC 按构型重建模型。发布三种值：
  构造与每次构型切换后的起点值（该构型上次发布的批处理结果按 (S40a) 迁移，没有则用轮胎数据先验，半挂车总用先验）；同时通过两道门限
  （加速度计归一化残差 \(\rho_a\le1.2\)，每个被辨识刚度的统计 1σ ≤ 1.3%）的批处理结果，原样发布、不限步长；每个被应用的总质量估计（已发布值按 (S40) 迁移到新轴荷）。

### 0.2 平路仿真结果

非线性真值车依次不带挂 600 s、挂 18 t 1200 s、不带挂 600 s、挂 30 t 1200 s，量产传感器 20 Hz，无离线标定，总质量估计在挂接 30 s 后才有、初值偏高 15%、
收敛到偏高 3%，路面横坡置零（第 7.3、7.4 节）：

- 每个阶段结束时的 2 s 开环预测与真值刚度相当：不带挂 0.026 m（真值刚度 0.026 m），挂 18 t 0.025 m / 0.047°（0.025 m / 0.046°），挂 30 t 0.025 m / 0.046°（0.025 m / 0.047°）。
  刚度误差：不带挂 \(C_{1f}\) −0.2%、−0.6%，\(C_{1r}\) −0.2%、−0.7%；挂 18 t、30 t 时 \(C_{1f}\) +0.3%、+1.4%，\(C_{1r}\) +2.8%、+6.2%，\(C_{2r}\) +4.1%、+7.6%。
- 第一个通过门限的批在切换后 249、464、263、571 s；此前发布的是起点值，例如第一次挂接后 60 s 时为 0.117 m / 0.064°。
- 19 批的 \(\rho_a\) 为 1.040–1.091，都通过 \(\rho_a\) 门限；4 批被 1σ 门限挡下，都是带挂阶段的头两批（3、5 段，\(C_{2r}\) 的 1σ 为 1.37%–2.50%，其中三批 \(C_{2r}\) 偏 +16.3% 到 +20.6%）。
- 单批耗时至多 17.8 s（PC），一个 1200 s 带挂阶段合计 59.6–74.2 s，600 s 不带挂阶段 8.2–10.9 s。

### 0.3 局限

1. **不建模横坡。** 横坡等模型里没有的侧向力会使结果有偏；没有横坡模型时，\(\rho_a\) 门限只是一般的拟合质量检查（第 5.4 节、第 9 章）。
2. **切换后先用起点值。** 每次构型切换后到第一个通过门限的批之前（仿真中 4–10 min）发布的是起点值；批处理结果只在内存中，不跨上电。
3. **门限是在仿真中选的。** 模型误差更大时平路的批的 \(\rho_a\) 也会超过 1.2（docs/5 的试验场数据上离线拟合已达 1.34–1.40），门限必须在目标车的平路数据上重新整定，
   否则可能一批也不发布（第 5.4 节、第 8 章第 11 步）。
4. 只有仿真验证。

### 0.4 怎么读、代码在哪

- 先读第 0、5、8 章（在线行为、迁移步骤），配置查第 6 章；第 2–4 章是模型与每一批的完整计算，第 7 章是证据，第 9 章是局限，附录 A 是代码注释中章节号的对照。
- 代码在附录 B–E，与仓库 `standalone/` 中的同名文件逐字相同；C++17，只依赖标准库，单头文件，函数单出口，不抛异常：

| 文件 | 内容 | 位置 |
|---|---|---|
| `cornering_stiffness_identifier.hpp` | `csi::CorneringStiffnessIdentifier`：一批的辨识（带挂三参数、不带挂两参数）；轴荷、模型、轮胎数据先验；`csi::detail` 中的矩阵指数、Cholesky、PSO 等数值工具 | 附录 B |
| `cornering_stiffness_identifier_test.cpp` | 自测，21 项检查 | 附录 C |
| `periodic_pso_identifier.hpp` | `csi::PeriodicPsoIdentifier`：分段、批处理、门限、起点值、构型切换、总质量估计、异步接口；只包含上一个头文件 | 附录 D |
| `periodic_pso_identifier_test.cpp` | 自测，46 项检查 | 附录 E |

- docs/5 另有离线标定的高精度流水线、21 种候选方案比选、在线辨识器与混合方案，本文都不需要。

---

## 1. 记号与约定

### 1.1 车辆参数

docs/1 §1.2 的参数，即 `csi::Vehicle` 的字段（牵引车为车体 1，半挂车为车体 2）：

| 符号 | 字段 | 含义 | 单位 |
|---|---|---|---|
| \(m_1\)；\(I_1\) | `m1`；`i1` | 牵引车质量；绕其质心的偏航转动惯量 | kg；kg·m² |
| \(a_1,b_1\) | `a1`、`b1` | 牵引车质心到前轴、到后轴（组）形心的距离 | m |
| \(d_1\) | `d1` | 牵引车质心到铰接点（牵引销）的向后距离 | m |
| \(m_2\)；\(I_2\) | `m2`；`i2` | 半挂车质量；偏航转动惯量（构造时为名义值，在线时随总质量估计更新，第 5.7 节） | kg；kg·m² |
| \(a_2,b_2\) | `a2`、`b2` | 半挂车质心到铰接点、到轴组形心的距离 | m |
| \(\lambda_{1r},\lambda_{2r}\) | `tractorRearGroupRadius`、`semitrailerGroupRadius` | 牵引车后轴组、半挂车轴组的刚度回转半径（单轴为 0，第 1.4 节） | m |

\(L_1=a_1+b_1\)、\(L_2=a_2+b_2\) 为两车轴距；\(g=9.81\ \mathrm{m/s^2}\)（`kStiffnessGravity`，轴荷与 \(D_i\) 都用它，与外部交换 \(D_i\) 时两边必须相同）；
\(U\) 为纵向车速，估计器中取每个采样的实测车速。不带挂时只用 \(m_1,I_1,a_1,b_1,\lambda_{1r}\)。构造周期批处理时 `Vehicle` 给牵引车与名义半挂车，两种构型都必须可算（第 5.10 节）。

**测定**（docs/5 §7.2）。牵引车单独称重得前、后轴（组）载荷 \(W_{1f}^0,W_{1r}^0\)：\(m_1g=W_{1f}^0+W_{1r}^0\)，\(a_1=L_1W_{1r}^0/(m_1g)\)，\(b_1=L_1-a_1\)（\(L_1\) 量到后轴组形心）；
牵引销在后轴组形心前方 \(e_{\rm h}\) 处时 \(d_1=b_1-e_{\rm h}\)。带挂称重得牵引销载荷 \(W_h=W_{1f}+W_{1r}-m_1g\) 与半挂车轴组载荷 \(W_{2r}\)：\(m_2g=W_h+W_{2r}\)，
\(a_2=L_2W_{2r}/(m_2g)\)，\(b_2=L_2-a_2\)（\(L_2\) 为牵引销到半挂车轴组形心的距离）。\(I_2\) 取空挂车惯量加货物惯量（质量 \(m_{\rm c}\)、长 \(l_{\rm c}\)、宽 \(w_{\rm c}\) 的货物按均质长方体取
\(m_{\rm c}(l_{\rm c}^2+w_{\rm c}^2)/12\)），各自用平行轴定理移到合成质心后相加。

### 1.2 坐标、符号与侧偏角

docs/1 §1.1：车体 \(x\) 轴向前、\(y\) 轴向左；航向角 \(\theta_1,\theta_2\) 逆时针为正；铰接角 \(\phi=\theta_1-\theta_2\)（稳态左转时为正）；偏航角速度 \(r_1=\dot\theta_1\)、\(r_2=\dot\theta_2\)；
\(v_{y1}\) 为牵引车质心沿 \(y_1\) 的横向速度。\(\delta\) 是转角传感器读数按名义传动比折算的前轮转角（方向盘转角除以名义传动比），左转为正，**不是**实测车轮转角；
所以 \(C_{1f}\) 是相对 \(\delta\) 的等效刚度，转向系统柔度并入其中（(B3)）。docs/1 §3.1 的线性轮胎（侧偏角 = 车轮指向角 − 接地点速度方向角），
半挂车侧偏角已用铰接点约束 (K11) 写成牵引车状态：

\[
F_{1f}=C_{1f}\alpha_{1f},\quad F_{1r}=C_{1r}\alpha_{1r},\quad F_{2r}=C_{2r}\alpha_{2r},\qquad
\alpha_{1f}=\delta-\frac{v_{y1}+a_1r_1}{U},\quad
\alpha_{1r}=-\frac{v_{y1}-b_1r_1}{U},\quad
\alpha_{2r}=-\frac{v_{y1}-d_1r_1-L_2r_2+U\phi}{U},
\tag{S1}
\]

\(F_{1f},F_{1r},F_{2r}\) 为三根轴的侧偏力，\(C_{1f},C_{1r},C_{2r}>0\) 为整轴侧偏刚度（N/rad）。本文估计的是使 (K27) 模型（含 (S13b)）最好地描述这台车的**等效**刚度，
自动包含转向柔度、工作载荷下的轮胎值和双胎效应。

### 1.3 静轴荷

带挂时对半挂车轴与牵引销取矩、再对牵引车两轴取矩；不带挂时只有牵引车本身：

\[
W_{1f}=\frac{m_1gb_1}{L_1}+W_h\frac{b_1-d_1}{L_1},\qquad
W_{1r}=\frac{m_1ga_1}{L_1}+W_h\frac{a_1+d_1}{L_1},\qquad
W_{2r}=\frac{m_2ga_2}{L_2},\qquad
W_h=\frac{m_2gb_2}{L_2},
\tag{S6}
\]
\[
W_{1f}=\frac{m_1gb_1}{L_1},\qquad W_{1r}=\frac{m_1ga_1}{L_1}.
\tag{S37a}
\]

\(W_h\) 为牵引销载荷。校核：带挂 \(W_{1f}+W_{1r}+W_{2r}=(m_1+m_2)g\)，不带挂 \(W_{1f}+W_{1r}=m_1g\)。代码：`CorneringStiffnessIdentifier::axleLoads(vehicle)` 为 (S6)，
`tractorOnlyAxleLoads(vehicle)` 为 (S37a)（\(W_{2r}=0\)），`axleLoads(vehicle, configuration)` 按构型取其一。

本文的算例车是 docs/5 §3.2 的仓库几何，也是两个自测与第 7 章仿真用的车：\(m_1=8000\) kg、\(I_1=25000\) kg·m²、\(a_1=1.5\) m、\(b_1=d_1=2.5\) m（牵引销在驱动轴正上方）、
\(a_2=4.0\) m、\(b_2=3.0\) m、\(\lambda_{1r}=0\)、\(\lambda_{2r}=1.0696\) m，名义半挂车 \(m_2=18\) t、\(I_2=1.4\times10^5\) kg·m²（30 t 时 \(I_2\) 按质量同比放大）。
挂接状态与载荷对轴荷和刚度的影响很大（真值车，docs/5 §9.2）：

| 状态 | \(W_{1f}/W_{1r}/W_{2r}\) [kN] | 真值 \(C_{1f}/C_{1r}/C_{2r}\) [kN/rad] |
|---|---|---|
| 不带挂 | 49.0 / 29.4 / — | 224.9 / 194.7 / — |
| 挂 18 t | 49.0 / 105.1 / 100.9 | 224.9 / 585.5 / 724.1 |
| 挂 30 t | 49.0 / 155.6 / 168.2 | 224.9 / 758.4 / 1118.3 |

摘挂后驱动轴载荷降到带 18 t 挂时的 28%，\(C_{1r}\) 降 67%，所以两种构型分别辨识。本车 \(C_{1f}\) 不变只因牵引销恰在驱动轴正上方。

### 1.4 轴组回转半径

一个轴组由第 \(j\) 根轴（刚度 \(C_j\)、相对轴组形心的纵向偏移 \(\Delta x_j\)，向前为正）组成，刚度形心与载荷形心重合（\(\sum_jC_j\Delta x_j=0\)）。它的合力与单轴相同，
但对本车质心多一个偏航阻尼力矩 \(-J\,r/U\)（\(r\) 为本车偏航角速度）：

\[
J\equiv\sum_jC_j\Delta x_j^2=C\lambda^2,\qquad \lambda^2=\frac{\sum_jC_j\Delta x_j^2}{\sum_jC_j},
\tag{S13a}
\]

\(C=\sum_jC_j\) 为轴组总刚度（\(C_{1r}\) 或 \(C_{2r}\)），\(J\) 为轴组偏航刚度（N·m²/rad），\(\lambda\) 为轴组刚度关于形心的回转半径。单轴 \(\lambda=0\)；轴距 \(s\) 的等刚度双轴
\(\lambda=s/2\)；三轴 \(\lambda=s\sqrt{2/3}\)（\(s=1.31\) m 时 \(\lambda_{2r}=1.0696\) m）。\(b_1\)、\(b_2\) 量到轴组形心；提升轴抬起时按剩余各轴重新计算 \(\lambda\) 与形心位置。
**多轴组必须填 \(\lambda\)：** 漏填 \(\lambda_{2r}\) 时离线标定的 \(C_{2r}\) 偏 +67%（docs/5 §8.6），而拟合残差只有铰接角通道从 1.01 升到 1.15，残差发现不了这一缺项。

### 1.5 刚度坐标

单轴时，稳态转弯中每根轴的侧向力等于其静轴荷乘 \(a/g\)（\(a\) 为稳态侧向加速度，docs/5 §3.2），侧偏角为

\[
\alpha_i=D_ia,\qquad D_i\equiv\frac{W_i}{gC_i}\quad[\mathrm{rad\,s^2/m}],\qquad i\in\{1f,1r,2r\}.
\tag{S8}
\]

刚度与载荷成正比时 \(D_i\) 与载荷无关；真实轮胎的侧偏系数随载荷略降，\(D_i\) 只近似不变。所以载荷或构型改变时，刚度按 \(D_i\) 的比例迁移（第 5.6、5.7 节）。
由 \(D_i\) 定义刚度坐标（不足转向梯度 \(K_{\rm us}\)、铰接角梯度 \(K_{\rm ar}\)、公共水平 \(\ell\)；不带挂为 \((K_{\rm us},0,\ell)\)）：

\[
\boldsymbol k=\begin{bmatrix}K_{\rm us}\\K_{\rm ar}\\\ell\end{bmatrix}=\Pi\begin{bmatrix}D_{1f}\\D_{1r}\\D_{2r}\end{bmatrix},\qquad
\Pi=\begin{bmatrix}1&-1&0\\0&1&-1\\0&1&0\end{bmatrix}.
\tag{S12}
\]

周期批处理只发布刚度；坐标及其协方差（(S35)）在每批的结果 `Result` 中，供诊断。

---

## 2. 车辆模型

### 2.1 带挂：(K27) 加轴组项

状态 \(\boldsymbol x_p=[v_{y1},r_1,r_2,\phi]^T\)，\(\boldsymbol\eta=[v_{y1},r_1,r_2]^T\)。下列 docs/1 §4–6 的公式原文照录（保留 docs/1 的编号）：铰接点速度约束的线性化、
消去铰接力后的三行、有效质量矩阵、速度系数矩阵、铰接角列与输入列、标准四状态模型。

\[
v_{y2}=v_{y1}-d_1r_1-a_2r_2+U\phi,
\tag{K11}
\]
\[
M_e\dot{\boldsymbol\eta}=K_e\boldsymbol\eta+\boldsymbol k_\phi\phi+\boldsymbol G_e\delta,
\tag{K16}
\]
\[
M_e=\begin{bmatrix}
m_1+m_2&-m_2d_1&-m_2a_2\\
-m_2d_1&I_1+m_2d_1^2&m_2d_1a_2\\
-m_2a_2&m_2d_1a_2&I_2+m_2a_2^2
\end{bmatrix},
\tag{K17}
\]
\[
K_e=\begin{bmatrix}
-\dfrac{C_{1f}+C_{1r}+C_{2r}}U&\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U-(m_1+m_2)U&\dfrac{L_2C_{2r}}U\\[2mm]
\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U&-\dfrac{a_1^2C_{1f}+b_1^2C_{1r}+d_1^2C_{2r}}U+m_2d_1U&-\dfrac{d_1L_2C_{2r}}U\\[2mm]
\dfrac{L_2C_{2r}}U&-\dfrac{d_1L_2C_{2r}}U+m_2a_2U&-\dfrac{L_2^2C_{2r}}U
\end{bmatrix},
\tag{K18}
\]
\[
\boldsymbol k_\phi=C_{2r}\begin{bmatrix}-1\\d_1\\L_2\end{bmatrix},\qquad
\boldsymbol G_e=\begin{bmatrix}C_{1f}\\a_1C_{1f}\\0\end{bmatrix},
\tag{K19}
\]
\[
A_v=M_e^{-1}K_e=[a_{ij}]_{3\times3},
\tag{K24}
\]
\[
[a_{14},a_{24},a_{34}]^T=M_e^{-1}\boldsymbol k_\phi,\qquad [\beta_1,\beta_2,\beta_3]^T=M_e^{-1}\boldsymbol G_e,
\tag{K25}
\]
\[
\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+B_p\delta,
\tag{K26}
\]
\[
A_p=\begin{bmatrix}
a_{11}&a_{12}&a_{13}&a_{14}\\
a_{21}&a_{22}&a_{23}&a_{24}\\
a_{31}&a_{32}&a_{33}&a_{34}\\
0&1&-1&0
\end{bmatrix},\qquad
B_p=\begin{bmatrix}\beta_1\\\beta_2\\\beta_3\\0\end{bmatrix}.
\tag{K27}
\]

**轴组项。** 第 1.4 节的力矩 \(-J\,r/U\) 中，牵引车后轴组的一项属于牵引车偏航方程，半挂车轴组的一项属于半挂车偏航方程；消去铰接力后它们只分别进入 (K16)
的第二、三行，系数为 1，又分别正比于 \(r_1\)、\(r_2\)，所以只改变 \(K_e\) 的两个对角元：

\[
(K_e)_{22}\ \text{加上}\ -\frac{C_{1r}\lambda_{1r}^2}{U},\qquad
(K_e)_{33}\ \text{加上}\ -\frac{C_{2r}\lambda_{2r}^2}{U}.
\tag{S13b}
\]

**(S13b) 加在 \(K_e\) 上、再按 (K24)(K25) 左乘 \(M_e^{-1}\)，不是加在 \(A_p\) 的对角元上。** 回转半径为零时即原来的 (K27)。本文的"(K27) 模型"一律含 (S13b)。

代码 `CorneringStiffnessIdentifier::model(vehicle, stiffness, speed)` 返回 `LinearModel`（`a` 为 \(A_p\)，`b` 为 \(B_p\)）。它用约束投影形式构造：先写出两车的冗余速度
\(\boldsymbol q=[v_{y1},r_1,v_{y2},r_2]^T\) 与铰接点约束 (K11)，再投影到 \(\boldsymbol x_p\)，与上面的 \(M_e^{-1}K_e\) 形式代数等价。自测 `cornering_stiffness_identifier_test.cpp`（第 7.1 节）在 5、12、20、27 m/s 下逐元素比较两者
（\(d_1\ne b_1\)，两车都有轴组），\(\lvert\Delta\rvert/\max(1,\lvert a_{\rm ref}\rvert)\) 的最大值为 \(3.5\times10^{-15}\)（判据 \(10^{-10}\)）。

### 2.2 不带挂

不带挂时没有铰接力，(K27) 退化为牵引车的两自由度模型。状态 \(\boldsymbol z=[v_{y1},r_1]^T\)，侧偏角取 (S1) 前两式，后轴组偏航阻尼取 (S13b)：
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

也就是 (K27) 取 \(m_2=0\)、去掉铰接约束后牵引车的两行。代码 `tractorModel(vehicle, stiffness, speed)` 返回 `TractorLinearModel`，不用 \(C_{2r}\) 与半挂车字段；
自测 `periodic_pso_identifier_test.cpp` 按上式独立写出，在 5、12、20、27 m/s 下逐元素比较（\(\lambda_{1r}=0.66\) m，相对差 < \(10^{-12}\)）。

### 2.3 离散化

相邻两采样之间把车速与输入当作常数：车速取两端均值 \(\bar U_k=(U_k+U_{k+1})/2\)，输入取两端均值 \(\bar u_k=(u_k+u_{k+1})/2\)（转角在区间内线性变化时即区间均值），
\(\Delta_k=t_{k+1}-t_k\)。由线性常微分方程的常数变易公式：

\[
\boldsymbol x_{k+1}=\Phi_k\boldsymbol x_k+\boldsymbol\Gamma_k\bar u_k,\qquad
\Phi_k=e^{A_p(\bar U_k)\Delta_k},\qquad
\boldsymbol\Gamma_k=\int_0^{\Delta_k}e^{A_p(\bar U_k)t''}dt''\,\boldsymbol B_p(\bar U_k),
\tag{S25}
\]

\(\boldsymbol x_k\) 为第 \(k\) 个采样处的状态。\(\Phi_k,\boldsymbol\Gamma_k\) 用一次 5×5 矩阵指数同时求出（把常值输入当作状态，Van Loan 法）：

\[
\exp\!\Big(\begin{bmatrix}A_p&\boldsymbol B_p\\0&0\end{bmatrix}\Delta_k\Big)=\begin{bmatrix}\Phi_k&\boldsymbol\Gamma_k\\0&1\end{bmatrix}.
\tag{S26}
\]

- **车速分档。** \(A_p,\boldsymbol B_p\) 与 \(\Phi_k,\boldsymbol\Gamma_k\) 在 0.01 m/s 车速档的档中心计算（\(\bar U_k\)、\(U_k\) 取最近的档中心），在一次准则评估内按（车速档，步长取整到 1 μs）缓存；
  车速先按 `minimumSpeed`（3 m/s）钳位。时间戳有抖动时几乎每一步都是新的缓存键，每次评估要重算大量矩阵指数，所以采样时间戳应规整到名义周期（第 3.4 节）。
- **矩阵指数**（`detail::matrixExponential`）：先除以 \(2^s\) 使行和范数 ≤ 0.5，Taylor 展开到新增项的最大元素 < \(10^{-15}\)（至多 40 阶），再平方 \(s\) 次。
- **误差。** 转角在区间内线性变化时，区间均值输入每步的误差为 \(-\tfrac{\Delta_k^2}{12}A_p\boldsymbol B_p\,\Delta u_k\)（\(\Delta u_k=u_{k+1}-u_k\)），累积到整段为 \(O(\Delta_k^2\dot u)\)，可以忽略。
- **不带挂**时 (S37b) 嵌在同样的四状态结构里（前两行前两列），\(r_2,\phi\) 保持为零。

### 2.4 与目标工程自己的模型对照

目标工程已有 docs/1 (K27) 实现时，迁移前先对照（同 docs/5 §12.2 第 2 步、docs/5 附录 D.4 第 2 步）：

1. 以同一组车辆参数与刚度，在几个车速（例如 5、12、20、27 m/s）下比较对方的 \(A_p,\boldsymbol B_p\) 与 `model()`，取 \(\lvert\Delta\rvert/\max(1,\lvert a\rvert)\)：应一致到 \(10^{-12}\) 量级。
2. 不一致时先把两个回转半径都设为 0 再比：此时一致，说明差别只来自 (S13b)。对方缺 (S13b) 时，对方减 `model()` 等于 \(M_e^{-1}\operatorname{diag}(0,C_{1r}\lambda_{1r}^2/U,C_{2r}\lambda_{2r}^2/U)\)，
   出现在 \(A_p\) 前三行的 \(r_1\)、\(r_2\) 两列（\(\lambda_{1r}=0\) 时只有 \(r_2\) 列），并不集中在对角元。补法见第 2.1 节：加在 \(K_e\) 上，再左乘 \(M_e^{-1}\)。
3. 对方有不带挂模型时，同样比较其 (S37b) 与 `tractorModel()`。
4. 下游 MPC 必须用同一结构的模型（含 (S13b)）、发布的刚度与 `vehicle()` 给出的参数（第 5.8 节）。

---

## 3. 传感器与数据

### 3.1 数据结构

`csi::Sample` 每个控制周期一条。字段顺序为 `time`、`steering`、`yawRate`、`lateralAcceleration`、`speed`，与参考库的同类结构不同，必须按字段名赋值，不能按位置聚合初始化：

| 字段 | 单位 | 含义与符号 |
|---|---|---|
| `time` | s | 采样（量测）时刻，与雷达到达时刻、`publish` 与 `poll` 的参数同一时钟 |
| `steering` | rad | 方向盘转角除以名义传动比（第 1.2 节的 \(\delta\)），左转为正 |
| `yawRate` | rad/s | 牵引车 IMU 横摆角速度，逆时针（左转）为正 |
| `lateralAcceleration` | m/s² | 牵引车 IMU 加速度计沿 \(y_1\) 的原始比力读数，向左为正，不扣除重力分量 |
| `speed` | m/s | 轮速换算的纵向车速 |

`csi::LidarPacket` 带挂时每帧雷达一条（不带挂时被忽略），按到达顺序送入：

| 字段 | 单位 | 含义与符号 |
|---|---|---|
| `arrivalTime` | s | 雷达帧的接收时刻（同一时钟）；数据包带可信的扫描时刻时填扫描时刻 |
| `articulation` | rad | \(\phi=\theta_1-\theta_2\)，稳态左转时为正 |

`csi::Segment` 是一段连续记录（`samples` 时刻严格递增，`lidar` 顺序任意），开头至少 `leadIn` 秒直行。周期批处理自己从输入中切段；只有直接调用 `identify()`（例如离线回放、
确定雷达时延，第 3.2 节）时才需要自己组织 `Segment`。

### 3.2 传感器模型与雷达时序

\[
\delta_{\rm m}=\delta+\delta_0+n_\delta,\qquad
r_{1,\rm m}=r_1+b_r+n_r,\qquad
a_{{\rm m},y1}=c_af_{{\rm imu},y1}+b_a+n_a,\qquad
\phi_{{\rm m},p}=\phi\big(t_{{\rm arr},p}-\bar\tau-\tilde\tau_p\big)+\phi_0+n_\phi ,
\tag{S21}
\]

\(\delta_{\rm m},r_{1,\rm m},a_{{\rm m},y1}\) 为每个采样的转角、横摆角速度、侧向比力量测，\(\phi_{{\rm m},p}\) 为第 \(p\) 帧雷达的铰接角读数，\(t_{{\rm arr},p}\) 为其到达时刻；
\(\delta_0,b_r,b_a,\phi_0\) 为转角、陀螺、加速度计、雷达零偏；\(c_a\) 为加速度计比例（车身侧倾造成，安装正确时约 1.0–1.1）；\(f_{{\rm imu},y1}\) 为加速度计安装点比力的 \(y_1\) 分量；
\(\bar\tau\) 为雷达平均时延，\(\tilde\tau_p\) 为第 \(p\) 帧时延相对均值的随机偏差（标准差 \(\sigma_\tau\)）；\(n_\delta,n_r,n_a,n_\phi\) 为相互独立的零均值白噪声，标准差 \(\sigma_\delta,\sigma_r,\sigma_a,\sigma_\phi\)。

雷达没有可信的扫描时间戳，只有到达时刻，时延 100–400 ms。配置（第 6.1 节）：

- `lidarDelay`：已知的平均时延 \(\bar\tau\)（雷达规格值）；数据包带扫描时刻时把扫描时刻填入 `arrivalTime`、`lidarDelay` 取 0。
- `lidarDelayJitterStd`：\(\sigma_\tau\)，时延在 \([\tau_{\rm lo},\tau_{\rm hi}]\) 上均匀分布时为 \((\tau_{\rm hi}-\tau_{\rm lo})/\sqrt{12}\)（0.1–0.4 s 时 0.0866 s）；带扫描时刻时取约 0。
- `maximumLidarDelay`：真实时延的上界 \(\tau_{\max}\)，不小于真实时延的最大值，且必须小于 `leadIn`。
- 时延设错基本只影响 \(C_{2r}\)：离线标定中每错 0.1 s，\(C_{2r}\) 移动约 0.8（非线性真值）到 1.8（线性真值）个百分点，时延设小则 \(C_{2r}\) 偏大（docs/5 §8.5）。
  规格不明时，先在记录的带挂数据（以直行开始的段，激励越强越好）上以 `estimateLidarDelay = true` 调用一次 `identify()`（时延在 \([0,\tau_{\max}]\) 内作第 4 维搜索），
  再把估出的值固定为 `lidarDelay`（docs/5 §8.5 的做法；那里的试验场数据上估出 0.256 ± 0.004 s，真实时延在 100–400 ms 均匀分布、均值 0.25 s）。

### 3.3 极性自检

左转准稳态弯道上，\(\delta_{\rm m}-\hat\delta_0\)、\(r_{1,\rm m}-\hat b_r\)、\(a_{{\rm m},y1}\)、\(\phi_{\rm m}-\hat\phi_0\) 都应为正且彼此强相关；
粗算 \(K_{\rm us}\approx\big(\delta_{\rm m}-\hat\delta_0-L_1(r_{1,\rm m}-\hat b_r)/U\big)/a_{{\rm m},y1}\) 应为 0.1–0.5 °/(m/s²) 量级（docs/5 研究用车的真值 0.08–0.39），
得到几十 °/(m/s²) 说明送入的是未除传动比的方向盘转角。批处理后再看加速度计比例 \(\hat c_a\)（`lastResult.accelerometerScale`）：安装正确时约 1.0–1.1；\(\hat c_a<0\) 说明加速度计
\(y\) 轴装反，(S30) 把符号吸收进 \(\hat c_a,\hat b_a\)（准则与刚度都不变），但应改正安装或符号。

### 3.4 在线使用的数据要求

- **采样率。** 每个控制周期一条。第 7 章的仿真是 20 Hz，1σ 门限是按 20 Hz 选的（第 5.4 节）。
- **时间戳。** 采样、雷达到达时刻与 `publish`、`poll` 的参数用同一时钟。采样时刻必须严格递增：时刻不晚于上一个被接收采样的采样（重复或倒退）被拒收并计入 `rejectedSamples`，
  不结束当前段，也不进入任何段；上一个被接收采样的时刻在构型切换时保留，所以切换后不晚于切换前最后一个采样的采样同样被拒收（回放拼接的日志时，时钟不能在切换处回退）。
  送入前不必再丢弃时刻重复的采样，但应监视 `rejectedSamples`：输入干净时为 0，增加说明时间戳重复或倒退（第 8 章第 5 步）。
  采样时间戳规整到名义周期，有抖动时重采样到名义周期（雷达到达时刻不动；离散矩阵按步长缓存，第 2.3 节）。
- **通道对齐。** 时间戳必须是量测时刻，扣除总线与滤波器的群时延；通道间残余偏斜小于半个采样周期（半个采样的输入延迟会被误读成动态特性）。
- **车速。** 低于 5 m/s 的采样只结束当前段，停车时照常送入。车速的系统误差直接传给刚度（离线：全部车速加 0.05 m/s，\(C_{1r}\) 移动 +0.20%），轮胎滚动半径应按实车标定。
- **非有限值**被拒收并计数（`rejectedSamples`、`rejectedPackets`），但最好在送入前就丢弃。
- **雷达野值。** 准则是二次的，对野值敏感：送入前剔除变化率超过物理极限的帧；批的 \(\rho_\phi\)（`lastResult.normalizedResidual[1]`）明显大于 1 时先检查雷达。
- **安装。** 加速度计在牵引车中心线上、质心前方 \(x_{\rm imu}\) 处（`imuLeverArm`）；转向传动比已标定。
- **工况。** 分段不检查侧向加速度和加减速，而模型是线性的（docs/5 §1.4：侧向加速度 ≤ 2.2 m/s² 的线性轮胎区、准恒速），强机动与急加减速会进入拟合（第 9 章）。

---

## 4. 每一批的计算（PSO 直接搜索）

本章是 docs/5 第 6 章（带挂）与 docs/5 §9.10.1（不带挂）的完整浓缩，即 `CorneringStiffnessIdentifier::identify(segments)`；周期批处理的每一批就是以当前车辆、构型与配置
`direct` 调用它（第 5.3 节）。

### 4.1 待估量与思路

已知初始状态的线性系统，给定输入就能算出全部输出。每段数据从直行开始，(K27) 模型的初始状态为零；用实测转角驱动模型开环仿真整段，把预测的横摆角速度、铰接角、
侧向加速度与实测比较，误差最小的刚度就是估计值。待估量为带挂 \(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r},\ln C_{2r}]^T\)、不带挂 \([\ln C_{1f},\ln C_{1r}]^T\)，刚度
\(C_i=e^{\theta_i}\)。在 \(\ln C\) 上搜索：刚度自动为正；量级不同的各轴在对数坐标里同样的步长意味着同样的相对变化。雷达平均时延取已知值，不参与搜索
（可选的第 4 维搜索见第 3.2 节，在线默认关闭）。

开环仿真不会漂移：车速低于候选刚度的临界车速时 \(A_p\) 的特征值实部全为负，初值误差按最慢模态衰减（docs/5 的真值车 18 t、10–20 m/s 时衰减率 1.33–2.19 s\(^{-1}\)），
模型误差与小的零偏误差只造成有界的输出误差，不随段长累积。

### 4.2 引导段零偏

每段开头的 \(T_L\)（`leadIn`，2 s）为直行引导段，车辆处于直线平衡 \(\delta=r_1=r_2=\phi=v_{y1}=0\)。记第 \(s\) 段的起始时刻为 \(t_{0,s}\)，所有段引导段内
（\(t_k-t_{0,s}\le T_L\)）的采样序号组成集合 \(\mathcal L\)（共 \(N_L\) 个），到达时刻满足 \(t_{{\rm arr},p}-t_{0,s}\in[\tau_{\max},T_L]\) 的雷达帧组成集合 \(\mathcal L_\phi\)（共 \(P_L\) 帧）：

\[
\hat\delta_0=\frac1{N_L}\sum_{k\in\mathcal L}\delta_{{\rm m},k},\qquad
\hat b_r=\frac1{N_L}\sum_{k\in\mathcal L}r_{1,{\rm m},k},\qquad
\hat\phi_0=\frac1{P_L}\sum_{p\in\mathcal L_\phi}\phi_{{\rm m},p}.
\tag{S22}
\]

引导段内 \(\delta=r_1=0\)，由 (S21) 均值的期望即零偏；真实时延不超过 \(\tau_{\max}\)，所以 \([\tau_{\max},T_L]\) 内到达的帧扫描于引导段内，那里 \(\phi=0\)（这要求 \(T_L>\tau_{\max}\)）。
一批的所有段共用这组零偏（各段引导段的合并均值）。`estimateYawRateBias = false` 时 \(\hat b_r\) 取 `yawRateBias`（例如静止标定值）。加速度计零偏不从引导段取（第 4.5 节）。
每段的诊断 `segments[s].leadInSteering`、`leadInYawRate` 为该段引导段均值减共同零偏，该段确实从稳定直行开始时接近零。周期批处理中引导段就是检测到的直行 2 s（第 5.2 节），
每一批都在全部保留段上重新求零偏。

### 4.3 开环仿真与不可行候选

输入与初值：

\[
u_k=\delta_{{\rm m},k}-\hat\delta_0,\qquad \boldsymbol x_p(t_{0,s})=\boldsymbol 0 ,
\tag{S24}
\]

然后按 (S25) 递推，\(U_k\) 为实测车速（按 3 m/s 钳位）。候选不可行时准则取 \(+\infty\)：

- 刚度不是正数（带挂时时延也须有限，不带挂时刚度须有限）；
- 递推或 (S29) 用到的任一车速档上 \(\det A_p\le0\)：\(\det A_p\) 是四个特征值之积，稳定时为正，在该组刚度的临界车速处变号；
- 响应发散：\(\lvert\hat r_1\rvert\ge5\) rad/s 或 \(\lvert\hat\phi\rvert\ge1.5\) rad（数值溢出保护）。

### 4.4 输出与误差

**横摆角速度**（每个采样，\(\boldsymbol e_i\) 为第 \(i\) 个单位列向量，\(\boldsymbol e_2\) 取 \(r_1\)）：

\[
e_{r,k}=\big(r_{1,{\rm m},k}-\hat b_r\big)-\boldsymbol e_2^T\boldsymbol x_k,\qquad \text{方差}\ \sigma_r^2 .
\tag{S27}
\]

**铰接角**（每帧雷达）。名义扫描时刻 \(t_{s,p}=t_{{\rm arr},p}-\bar\tau\)，取 \(k_p\) 使 \(t_{k_p}\le t_{s,p}<t_{k_p+1}\)，插值权 \(w_p=(t_{s,p}-t_{k_p})/(t_{k_p+1}-t_{k_p})\)：

\[
\hat\phi_p=(1-w_p)\boldsymbol e_4^T\boldsymbol x_{k_p}+w_p\boldsymbol e_4^T\boldsymbol x_{k_p+1},\qquad
e_{\phi,p}=\big(\phi_{{\rm m},p}-\hat\phi_0\big)-\hat\phi_p,\qquad
S_{\phi,p}=\sigma_\phi^2+\sigma_\tau^2\,\hat{\dot\phi}_p^2 ,
\tag{S28}
\]

\(\hat{\dot\phi}_p\) 为 \(\hat{\dot\phi}=r_1-r_2\) 的同样插值。数据包是真实扫描时刻 \(t_{s,p}-\tilde\tau_p\) 的铰接角，一阶 Taylor 展开得等效噪声 \(n_\phi-\tilde\tau_p\dot\phi\)，
方差即 \(S_{\phi,p}\)。只比较到达时刻在 \([t_{0,s}+\tau_{\max},\,t_{{\rm end},s}]\) 内的帧（\(t_{{\rm end},s}\) 为该段最后一个采样时刻），它们的扫描时刻都落在段内；
代码把 \(k_p\) 限制在段内、\(w_p\) 限制在 \([0,1]\)。

**侧向加速度**（每个采样）。加速度计在牵引车中心线上、质心前方 \(x_{\rm imu}\) 处，平路上其比力的 \(y_1\) 分量为 \(f_{{\rm imu},y1}=\dot v_{y1}+Ur_1+x_{\rm imu}\dot r_1\)
（向心项沿 \(x_1\)），用 (K27) 的前两行（\(A_{p,i}\) 为 \(A_p\) 的第 \(i\) 行、\(B_{p,i}\) 为 \(\boldsymbol B_p\) 的第 \(i\) 元，取该采样自身的车速档）：

\[
\hat f_k=\big(A_{p,1}+x_{\rm imu}A_{p,2}\big)\boldsymbol x_k+\big(B_{p,1}+x_{\rm imu}B_{p,2}\big)u_k+U_k\,\boldsymbol e_2^T\boldsymbol x_k ,
\tag{S29}
\]

运动学项中的 \(U_k\) 用（钳位后的）实测车速本身，不取档中心。

### 4.5 加速度计比例与零偏

由 (S21)，\(a_{{\rm m},y1,k}=c_a\hat f_k+b_a+n_a\)，比例与零偏线性出现。对给定的 \(\boldsymbol\theta\) 最小化 \(\sum_k(a_{{\rm m},y1,k}-\tilde c\hat f_k-\tilde b)^2\)，
由法方程与 Cramer 法则（\(N_a\) 为采样数）：

\[
\hat c_a=\frac{N_a\sum a_{{\rm m},y1,k}\hat f_k-\sum\hat f_k\sum a_{{\rm m},y1,k}}{\Delta_f},\quad
\hat b_a=\frac{\sum\hat f_k^2\sum a_{{\rm m},y1,k}-\sum\hat f_k\sum a_{{\rm m},y1,k}\hat f_k}{\Delta_f},\quad
\Delta_f=N_a\sum\hat f_k^2-\Big(\sum\hat f_k\Big)^2,
\tag{S30}
\]

误差 \(e_{a,k}=a_{{\rm m},y1,k}-\hat c_a\hat f_k-\hat b_a\)，方差 \(\sigma_a^2\)。这相当于先对比例与零偏求最小、再把结果作为 \(\boldsymbol\theta\) 的函数交给 PSO（变量投影），
与把它们也放进搜索得到同一个极小点，但搜索维数不增加；加速度计不需要事先标定。\(\Delta_f\le10^{-12}N_a^2\)（例如 \(\hat f_k\) 全为零）时取 \(\hat c_a=1\)、
\(\hat b_a\) 为 \(a_{{\rm m},y1,k}-\hat f_k\) 的均值。`useAccelerometer = false` 时去掉这一通道。

### 4.6 准则

\[
\mathcal J(\boldsymbol\theta)=\sum_k\frac{e_{r,k}^2}{\sigma_r^2}+\sum_p\Big(\frac{e_{\phi,p}^2}{S_{\phi,p}}+\ln S_{\phi,p}\Big)+\sum_k\frac{e_{a,k}^2}{\sigma_a^2},
\tag{S31}
\]

求和遍及一批的全部段。各误差独立、零均值正态时，\(\mathcal J\) 就是输出误差模型下的 \(-2\) 倍对数似然（去掉常数），最小化它即最大似然估计。
\(S_{\phi,p}\) 经 \(\hat{\dot\phi}_p\) 依赖 \(\boldsymbol\theta\)，\(\ln S_{\phi,p}\) 必须保留，否则准则偏向预测铰接角速率偏大的候选。代码另加与 \(\boldsymbol\theta\) 无关的常数
\(N_r\ln\sigma_r^2+N_a\ln\sigma_a^2\)（\(N_r,N_a\) 为两个通道的误差个数），所以 \(\mathcal J\) 通常为负；`criterion(segments, stiffness, lidarDelay)` 返回这个值。

### 4.7 搜索盒与 PSO

\[
\boldsymbol\theta\in\Theta=\prod_i\big[\ln(c_{\min}W_i),\ \ln(c_{\max}W_i)\big],\qquad c_{\min}=2,\ c_{\max}=12\ \mathrm{rad^{-1}},
\tag{S32}
\]

\(i\) 取被辨识的各轴，\(W_i\) 为该批车辆（含已应用的 \(m_2\)）的静轴荷（(S6) 或 (S37a)），\(c_{\min},c_{\max}\) 为 `minimumCoefficient`、`maximumCoefficient`。
盒子来自整轴侧偏系数 \(C/W\) 的物理范围：重型车轮胎约 3–10 rad\(^{-1}\)（0.05–0.17/°），转向柔度再使前轴降低约 13%；每维宽度 \(\ln6=1.79\)。可选的时延搜索再加一维 \([0,\tau_{\max}]\)。

PSO 采用收缩因子形式与环形拓扑。第 \(i\) 个粒子的位置 \(\boldsymbol z_i\)、速度 \(\Delta\boldsymbol z_i\)、个体最优 \(\boldsymbol z_i^{\rm p}\)、邻域（自身与环上左右两个粒子）最优 \(\boldsymbol z_i^{\rm n}\)，逐维 \(d\)：

\[
\Delta z_i^d\leftarrow\chi\Delta z_i^d+c_{\rm p}\xi_1\big(z_i^{{\rm p},d}-z_i^d\big)+c_{\rm n}\xi_2\big(z_i^{{\rm n},d}-z_i^d\big),\quad z_i^d\leftarrow z_i^d+\Delta z_i^d,\qquad
\chi=\frac{2}{\big\lvert2-c_\Sigma-\sqrt{c_\Sigma^2-4c_\Sigma}\big\rvert},
\tag{S33}
\]

\(c_\Sigma=4.1\) 时 \(\chi=0.7298\)，\(c_{\rm p}=c_{\rm n}=2.05\chi=1.49618\)（`inertia`、`cognitive`、`social`），\(\xi_1,\xi_2\sim U(0,1)\) 逐维独立；速度限幅为盒宽的 20%（`velocityLimit`）。
默认 32 个粒子、最多 150 代；连续 25 代最优值的下降都不超过 1 即停止。判据用绝对量：\(\mathcal J\) 是 \(-2\) 倍对数似然，其量级由与 \(\boldsymbol\theta\) 无关的常数决定，
相对判据的实际门限会随噪声规格和数据量变化；PSO 只需进入极小点所在的谷，余下由第 4.8 节的精修完成。

**复现细节**（`detail::particleSwarm`）：xoshiro256\*\* 的 4 个状态字由 splitmix64 从种子 `seed`（默认 7）依次生成，\(U[0,1)\) 取输出的高 53 位乘 \(2^{-53}\)。
初始化时逐粒子、逐维先抽位置（盒内均匀）、再抽速度（\(\pm0.1\) 倍盒宽内均匀），然后依次评估各粒子。每一代开始时由当前个体最优固定各粒子的邻域最优
（自身、左邻、右邻中严格更小者，平局时自身优先、其次左邻）；随后逐粒子、逐维先抽 \(\xi_1\) 再抽 \(\xi_2\)，按 (S33) 更新速度、限幅、更新位置，越界时以越过的边界为镜面反射
（反射后仍不超出另一边界）并使速度反号；一个粒子的各维更新完立即评估，严格更小时立即更新其个体最优与全局最优。每代末全局最优比上一代的下降不超过 `stallTolerance`
时停滞计数加 1，否则清零，计数达到 `stallIterations` 或代数达到 `swarmIterations` 时停止。非有限的代价按 \(+\infty\) 处理。同一工具链上结果逐位可复现；随机序列跨平台相同，
但 \(\exp\)、\(\ln\) 在不同数学库上可能差末位，PSO 轨迹可能因此分叉。

### 4.8 Levenberg–Marquardt 精修

PSO 在狭长谷底收敛很慢，所以从 PSO 的最优点出发做至多 `refinementIterations`（10）步 Levenberg–Marquardt。记 \(\boldsymbol g_m=\partial e_m/\partial\boldsymbol\theta\)
（\(m\) 遍及 (S31) 的全部误差，\(S_m\) 为其方差），\(\mathcal I_\theta=\sum_m\boldsymbol g_m\boldsymbol g_m^T/S_m\)，每步解

\[
\big(\mathcal I_\theta+\mu\operatorname{diag}\mathcal I_\theta\big)\Delta\boldsymbol\theta=-\sum_m\frac{\boldsymbol g_me_m}{S_m},\qquad
\boldsymbol\theta\leftarrow\operatorname{clip}_\Theta(\boldsymbol\theta+\Delta\boldsymbol\theta),
\tag{S33a}
\]

\(\mu\) 为 Marquardt 阻尼（\(\mu=0\) 即 Gauss–Newton），\(\operatorname{clip}_\Theta\) 把越界分量截到 (S32) 的边界上。步长只在 \(\mathcal J\) 下降时接受，接受后
\(\mu\leftarrow\max(\mu/10,10^{-9})\)，否则 \(\mu\leftarrow10\mu\) 重试（每步至多 8 次，初值 \(\mu=10^{-3}\)，\(\mu\) 在各步之间保留）；阻尼矩阵的 Cholesky 分解失败按未下降处理。
\(\mathcal J\) 的下降小于 \(10^{-6}\) 或无法下降时停止。每一步都在当前点重新计算全部 \(\boldsymbol g_m\)：前向差分，步长 \(h=10^{-3}\)（加 \(h\) 后越过上界的分量改用 \(-h\)），
每个扰动点重新按 (S30) 求 \(\hat c_a,\hat b_a\)，权重 \(S_m\) 取未扰动点的值；法方程忽略 \(S_{\phi,p}\) 对 \(\boldsymbol\theta\) 的导数，步长是否接受按含 \(\ln S_{\phi,p}\) 的完整 \(\mathcal J\) 判断。

### 4.9 不确定度与拟合质量

在最优点 \(\hat{\boldsymbol\theta}\) 用同样的前向差分（\(h=10^{-3}\)，即 \(\ln C\) 上 0.1%；可选的时延维上 1 ms；越过上界时取 \(-h\)；每个扰动点重新求 (S30)，方差 \(S_m\) 保持在最优点的值）：

\[
\mathcal I_\theta=\sum_m\frac{1}{S_m}\frac{\partial e_m}{\partial\boldsymbol\theta}\frac{\partial e_m}{\partial\boldsymbol\theta}^T,\qquad
\frac{\partial e_m}{\partial\theta_j}\approx\frac{e_m(\hat{\boldsymbol\theta}+h\boldsymbol e_j)-e_m(\hat{\boldsymbol\theta})}{h},\qquad
\operatorname{Cov}(\hat{\boldsymbol\theta})\approx\mathcal I_\theta^{-1}.
\tag{S34}
\]

由 \(\delta C_i/C_i=\delta\ln C_i\)，\(\sqrt{(\operatorname{Cov})_{ii}}\) 就是刚度的相对标准差（`relativeStd`）。由 \(\delta D_i=-D_i\,\delta\ln C_i\) 与 (S12)，刚度坐标的协方差（`coordinateCovariance`）为

\[
\operatorname{Cov}(\boldsymbol D)_{ij}=D_iD_j\operatorname{Cov}(\hat{\boldsymbol\theta})_{ij},\qquad
\operatorname{Cov}(\boldsymbol k)=\Pi\operatorname{Cov}(\boldsymbol D)\Pi^T .
\tag{S35}
\]

拟合质量用各通道的归一化残差衡量（\(c\in\{r,\phi,a\}\)，\(N_c\) 为该通道误差个数；`normalizedResidual` 依次为横摆角速度、雷达、加速度计）：

\[
\rho_c=\sqrt{\frac1{N_c}\sum_{m\in c}\frac{e_m^2}{S_m}} .
\tag{S36}
\]

模型正确、噪声规格准确时 \(\rho_c\approx1\)。周期批处理的门限用 \(\rho_a\)（`normalizedResidual[2]`）与 `relativeStd`（第 5.4 节）。两点注意：

1. (S34) 是模型正确、噪声为白噪声时的渐近统计协方差，**不含模型结构误差造成的偏差**：docs/5 的离线试验场标定中 1σ 为 0.05%、0.06%、0.44%，实际误差 −1.5%、−2.6%、−7.4%；
   第 7.4 节平路仿真中通过门限的批 \(C_{2r}\) 的 1σ 为 0.77%–1.24%，误差 +3.8% 到 +9.6%。所以 1σ 门限衡量的是一批数据的信息量，不是刚度误差。
2. \(\rho\) 对模型缺项不敏感（漏掉 \(\lambda_{2r}\) 时 \(\rho_\phi\) 只从 1.01 升到 1.15，第 1.4 节），不能代替正确的模型与参数。

### 4.10 不带挂的两参数方案

以 `VehicleConfiguration::tractorOnly` 构造时（docs/5 §9.10.1）：

- **待估量与搜索盒。** \(\boldsymbol\theta=[\ln C_{1f},\ln C_{1r}]\)，盒子按 (S32) 取 (S37a) 的轴荷；PSO 与精修 (S33a) 的设置不变。
- **零偏。** 只有 \(\hat\delta_0\)、\(\hat b_r\)（(S22) 前两式；`estimateYawRateBias` 为 false 时取 `yawRateBias`）；没有雷达，也没有 \(\hat\phi_0\)。雷达帧不用也不校验，
  \(d_1\) 与半挂车字段不用、不必有效。
- **模型。** (S37b)（含轴组项），每段从零状态开始，按 (S25) 用区间均值车速与输入、0.01 m/s 车速档递推，车速低于 3 m/s 时取 3 m/s。
- **不可行。** 刚度不是有限正数；或递推或 (S29) 用到的任一车速档上 (S37b) 的 2×2 状态矩阵行列式 ≤ 0（迹恒为负，所以这就是失稳，在牵引车的临界车速处变号）；或 \(\lvert\hat r_1\rvert\ge5\) rad/s。
- **误差与准则。** \(e_{r,k}\) 同 (S27)（以 \(\boldsymbol z_k\) 代替 \(\boldsymbol x_k\)）；加速度计按 (S29)，\(A_{p,i},B_{p,i}\) 换成 (S37b) 在该采样自身车速档上的第 \(i\) 行，比例与零偏按 (S30)；
  准则为 (S31) 去掉雷达项（代码同样保留两个常数项）。
- **输出。** `stiffness` 为 \((C_{1f},C_{1r},0)\)；`lidarDelay`、`lidarDelayStd`、`lidarOffset` 为 0；`coordinates` 为 \((K_{\rm us},0,\ell)\)，\(D_i\) 用 (S37a) 的轴荷；
  `relativeStd[2]` 与 `coordinateCovariance` 中 \(K_{\rm ar}\) 的行、列为 NaN（信息矩阵不正定时其余分量也为 NaN）；`normalizedResidual[1]` 为 0。
- `Config` 的雷达字段不用，但仍须通过 `validationError()`（保持默认即可）。

### 4.11 结果与失败处理

`identify()` 返回 `Result`：

| 字段 | 内容 |
|---|---|
| `ok`、`message` | 是否成功；失败原因 |
| `stiffness` | \(C_{1f},C_{1r},C_{2r}\) [N/rad]（`tractorFront`、`tractorRear`、`semitrailer`） |
| `relativeStd` | \(\ln C_i\) 的统计 1σ（(S34)，即相对误差的下界） |
| `lidarDelay`、`lidarDelayStd` | 所用的雷达平均时延与其 1σ [s]（时延已知时 1σ 为 0） |
| `steeringOffset`、`yawRateBias`、`lidarOffset` | \(\hat\delta_0\) [rad]、\(\hat b_r\) [rad/s]、\(\hat\phi_0\) [rad] |
| `accelerometerScale`、`accelerometerBias` | \(\hat c_a\)、\(\hat b_a\) [m/s²] |
| `normalizedResidual` | (S36)：横摆角速度、雷达、加速度计 |
| `coordinates`、`coordinateCovariance` | (S12) 的 \(K_{\rm us},K_{\rm ar},\ell\) [rad·s²/m] 与 (S35) |
| `segments` | 每段的 `SegmentDiagnostics`：该段的 `normalizedResidual`、`leadInSteering` [rad]、`leadInYawRate` [rad/s]（第 4.2 节） |
| `cost`、`swarmCost` | 估计处与 PSO 最优点（精修前）的 \(\mathcal J\) |
| `evaluations`、`iterations`、`refinementSteps`、`swarmHistory` | 评估次数、PSO 代数、接受的精修步数、每代的最优 \(\mathcal J\) |

`identify()` 不抛异常，下列情况返回 `ok == false` 与说明：配置无效（`Config::validationError()` 非空）；车辆无效（`vehicleError()` 对该构型非空）或静轴荷不为正；没有数据段；
某段不足 2 个采样、采样含非有限值、车速 ≤ 0、采样时刻不严格递增，或（带挂时）雷达帧含非有限值；带挂时所有段的引导段窗口 \([t_{0,s}+\tau_{\max},t_{0,s}+T_L]\) 内都没有雷达帧；
搜索盒内没有可行候选（PSO 最优值为 \(+\infty\)，`message` 为 "no admissible stiffness in the search box"）。精修中某个扰动点不可行、8 次阻尼尝试仍不下降或下降小于
\(10^{-6}\) 时停止精修，保留当前最优点。最优点的灵敏度算不出或信息矩阵不正定时，`relativeStd` 与 `coordinateCovariance` 为 NaN（`lidarDelayStd` 只在搜索时延时为 NaN）。
周期批处理中 `ok == false` 的批计入 `failedBatches`，说明存入 `lastFailure`，已发布的值保留；NaN 的 1σ 不通过门限。

---

## 5. 在线周期批处理

本章描述 `csi::PeriodicPsoIdentifier`（docs/5 §9.10）。

### 5.1 结构

```text
控制任务（每个控制周期）                                        后台线程（低优先级）
  setConfiguration（去抖后的挂接状态）──> 构型改变：回到名义车辆，清空段，发布起点值
  setTotalMass（已收敛的总质量估计）──> 带挂时按 (S40b) 求 m2，轴荷变化 ≥ 5% 才应用，已发布值按 (S40) 迁移
  addSample ──> 直行检测与分段 ──> 保留段（最新的至多 20 段）
  addLidar（带挂）──> 雷达缓存 ──> 段结束时附到段上
  takeJob()：新段 ≥ 120 s 且保留段 ≥ 3 ───────────────────────> runJob：一批 identify()（数秒）
  handBack(outcome) <──────────────────────────────────────── 结果
      门限 ρa ≤ 1.2、每个刚度 1σ ≤ 1.3%：通过则发布并记为该构型的结果，否则只计数
  publish(now) ──> PeriodicPsoUpdate 与 vehicle() ──> 按构型重建 (K27) 或 (S37b) 与 MPC 的模型
```

### 5.2 分段

`addSample` 对每个被接收的采样做两件事（代码 `straightRecently`、`addSample`、`closeSegment`）：

1. **直行检测**（不在收集段时）。窗口为最近的 `direct.leadIn`（2 s）\([t-T_L,t]\)：窗口须被已缓存的采样覆盖（最早的缓存采样不晚于窗口起点），窗口内至少 2 个采样且每个采样车速
   ≥ `minimumSpeed`（5 m/s）；转角、横摆角速度、加速度计读数的标准差（除以样本数）分别不超过 `straightSteeringStd`（0.1°）、`straightYawRateStd`（0.25°/s）、
   `straightAccelerationStd`（0.12 m/s²）；平均横摆角速度与 `yawRateReference` 之差不超过 `straightYawRateLevel`（0.2°/s）。满足即开一段，窗口内的采样作为引导段。
   三个标准差上限约为仿真传感器噪声（0.02°、0.1°/s、0.05 m/s²）的 5、2.5、2.5 倍，只有噪声时能通过；目标车传感器噪声不同时按同样的倍数设置。
   `yawRateReference`（默认 0）必须填静止陀螺零偏，否则零偏超过 0.2°/s 时永远开不了段。
2. **收集与结束**（在收集段时）。新采样车速 ≥ 5 m/s、时刻大于上一采样且间隔 < 0.5 s 时并入该段；否则在上一采样处结束该段（该采样不计入）。段长（首尾采样时刻之差，含引导段）
   达到 `segmentLength`（60 s）时也结束（该采样计入）。段结束后立即对同一采样重新做直行检测，可以紧接着开下一段（新段的引导段可能与上一段的末尾重叠）。

结束的段短于 `minimumSegmentLength`（10 s）时丢弃；否则附上到达时刻在段首、段末采样时刻之间的雷达帧（取自保留最近 `segmentLength` + `leadIn` + 1 s 的雷达缓存；
段在 `addSample` 中结束时，同一周期在该采样之后才送入的帧附不上），加入保留段（只保留最新的 `maximumSegments` 即 20 段），其时长计入 `pendingSeconds`、
`collectedSegments`、`collectedSeconds`。

### 5.3 批处理的触发

`takeJob()` 在 `pendingSeconds` ≥ `batchPeriod`（120 s；上次取任务、构型切换或装卸以来新攒的段时长，段时长含引导段）且保留段 ≥ `minimumSegments`（3）时返回一个自包含的任务
`PeriodicPsoJob`：`generation`、`sequence`（按取走的顺序为 1、2、…）、`configuration`、`vehicle`（含已应用的 \(m_2\)）、`loads`（该车辆在该构型下的轴荷）、`direct`
与全部保留段的副本（含以前批处理用过的段），并把 `pendingSeconds` 清零，无论这批结果如何。`runJob(job)`（静态函数）以任务的车辆、构型与 `direct` 构造
`CorneringStiffnessIdentifier`，调用 `identify(job.segments)`，返回 `PeriodicPsoOutcome`（`generation`、`sequence`、`configuration`、`loads`、`result`、`computeSeconds`）。
带挂为三参数方案，不带挂为两参数方案（第 4.10 节）。

每批只用保留段独立求解：没有先验约束，不建模横坡；零偏、加速度计比例与零偏每批重估；搜索盒按已应用质量的轴荷。第 7.3 节的仿真中，每个构型阶段的第一批在切换后
208–263 s，此后每 116–218 s 一批。

### 5.4 结果门限

`handBack` 中，有结果的批同时满足两条才发布（代码 `passesGates`）：

- (a) \(\rho_a\)（`normalizedResidual[2]`）≤ `maximumAccelerometerResidual`（1.2），只在 `direct.useAccelerometer` 为 true 时检查；
- (b) 每个被辨识刚度（不带挂 \(C_{1f},C_{1r}\)，带挂另有 \(C_{2r}\)）的 `relativeStd` ≤ `maximumRelativeStd`（0.013），NaN 不通过。

门限设为 \(+\infty\) 即关闭（配置要求两者 > 0，NaN 非法）。未通过的批不发布、不记忆（不作为下次切换回来的起点），计入 `gatedBatches`；最近一个有结果的批（发布或被挡下）
存于 `status().lastResult`，供诊断。门限在任何 (S40) 迁移之前检查。

**含义。** \(\rho_a\approx1\) 说明模型在噪声水平内解释了侧向加速度。模型里没有的侧向力（例如路面横坡的重力分量）与更大的模型误差都会使 \(\rho_a\) 明显大于 1：模型只能用偏了的刚度
与加速度计比例、零偏去凑。本文不建模横坡，\(\rho_a\) 门限就是一般的拟合质量检查。1σ 大说明这批数据的信息不够（段少、激励弱），刚度、尤其 \(C_{2r}\) 定不准。

**默认值怎样选的**（第 7.4 节的平路逐批结果）：

- 平路 19 批的 \(\rho_a\) 为 1.040–1.091；门限 1.2 比其最大值高约 10%。
- 带挂阶段的头两批（3、5 段）\(C_{2r}\) 的 1σ 为 1.37%–2.50%，其中三批 \(C_{2r}\) 偏 +16.3% 到 +20.6%（另一批 +3.8%）；之后各批（7–15 段）为 0.77%–1.24%，
  \(C_{2r}\) 误差 +3.8% 到 +9.6%。门限 1.3% 挡住前者、放过后者。不带挂的批 1σ 为 0.27%–0.69%，都在门限内。

**在目标车上重新整定**（同 docs/5 附录 E.4 第 5 步）。默认值来自一条仿真路线（20 Hz）。模型误差更大的工况 \(\rho_a\) 本身就高：docs/5 的离线试验场标定（强机动，非线性真值）
\(\rho_a\) 为 1.34–1.40，照搬 1.2 时这类数据一批也不发布。

- \(\rho_a\) 门限：在平路（横坡可以忽略的场地或路段）上采集若干批，取这些批 \(\rho_a\) 的最大值（不论是否通过 1σ 门限）再加约 10% 的余量。
- 1σ 门限：(S34) 的 1σ 与噪声标准差成正比、约与数据量的平方根成反比（仿真中带挂批 \(C_{2r}\) 的 1σ 从 3 段的 2.27%–2.50% 降到 15 段的 0.77%–0.86%）。噪声规格不同时按比例缩放门限；
  采样率 \(f\) 不是 20 Hz 时（每个采样的噪声标准差不变），1σ 约按 \(\sqrt{20\ \mathrm{Hz}/f}\) 缩放（雷达帧率不变，\(C_{2r}\) 的 1σ 缩小得少些），门限相应缩放，或把输入抽稀到 20 Hz。
- 再用平路回放确认：通过的批与更长数据上的结果相差不超过所需精度。被挡下的批的 \(\rho\) 与 1σ 在 `lastResult` 中，次数在 `gatedBatches` 中。

### 5.5 起点值：轮胎数据先验

没有该构型的记忆时，起点值取轮胎数据先验（docs/5 附录 B.1）。单胎侧偏刚度写成"侧偏系数 × 垂直载荷"，侧偏系数随载荷线性变化：

\[
C_\alpha(F_z)=c_\alpha(F_z)\,F_z,\qquad
c_\alpha(F_z)=c_{\alpha,\rm nom}\Big[1+s_\alpha\Big(\frac{F_z}{F_{z,\rm nom}}-1\Big)\Big],
\tag{B1}
\]

\(F_z\) 为单胎垂直载荷，\(c_{\alpha,\rm nom}\) 为名义单胎载荷 \(F_{z,\rm nom}\) 处的侧偏系数，\(s_\alpha\) 为载荷敏感性（\(<0\) 为递减）。一根轴（或轴组）有 \(n\) 条胎、静载荷 \(W\)（(S6) 或 (S37a)），载荷均分：

\[
C_{\rm axle}=n\,C_\alpha(W/n).
\tag{B2}
\]

前轴侧向力 \(F_{1f}\) 在总拖距 \(n_{\rm t}\) 上产生回正力矩，使转向系统（扭转刚度 \(K_{\rm st}\)）扭转 \(n_{\rm t}F_{1f}/K_{\rm st}\)；相对转角传感器的等效前轴刚度
（\(C_{1f}^{\rm t}\) 为前轴轮胎按 (B2) 的刚度）：

\[
C_{1f}=\frac{C_{1f}^{\rm t}}{1+C_{1f}^{\rm t}n_{\rm t}/K_{\rm st}}.
\tag{B3}
\]

先验另给坐标协方差（各轴 \(\ln C_i\) 独立、标准差 \(\sigma_{\ln C}\)），周期批处理不用：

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

默认值（`StiffnessPriorConfig{}`，通用值，应以轮胎供应商在工作载荷下的数据、ISO 23373 参数、台架实测或同型车的历史结果替换）：

| 轴 | 胎数 \(n\) | \(F_{z,\rm nom}\) [kN] | \(c_{\alpha,\rm nom}\) [1/rad] | \(s_\alpha\) |
|---|---|---|---|---|
| 牵引车前轴（`tractorFront`） | 2 | 36 | 5.7（约 0.1/°） | −0.2 |
| 牵引车后轴，双胎（`tractorRear`） | 4 | 33 | 5.7 | −0.2 |
| 半挂车三轴组，宽基单胎（`semitrailer`） | 6 | 44 | 5.7 | −0.2 |

转向柔度 \(n_{\rm t}=0.05\) m、\(K_{\rm st}=10^5\) N·m/rad（`steering`；\(K_{\rm st}\le0\) 时不计），\(\sigma_{\ln C}=0.25\)（`relativeStd`）。算例车上先验为：带挂 18 t
\(258.9/623.5/646.2\) kN/rad（相对真值 +15.1%、+6.5%、−10.8%），不带挂 \(258.9/193.8\) kN/rad（+15.1%、−0.4%）。

代码：`buildStiffnessPrior(vehicle, prior)`（(S6) 轴荷）、`buildTractorOnlyPrior(vehicle, prior)`（(S37a) 轴荷，\(C_{2r}=0\)）返回 `StiffnessPrior`（`ok`、`message`、`loads`、
`stiffness`、`coordinates`、`coordinateCovariance`）；`tyreCorneringStiffness`、`axleCorneringStiffness`、`compliantFrontStiffness` 为 (B1)、(B2)、(B3)。载荷迁移所用的
\(D_{i,\rm A}(W)=W_i/(gC_{i,\rm A}(W_i))\)（\(C_{i,\rm A}\) 为 (B1)–(B3) 在轴荷 \(W_i\) 下的值）由 `priorSlipPerLateralAcceleration(loads, prior)` 给出：\(W_{2r}\) 不为正时 \(D_{2r}=0\)，不可算时为 NaN。

### 5.6 构型切换与按构型的记忆

`setConfiguration(c)` 收到与当前不同的构型时：车辆回到名义车辆（已应用的半挂车质量作废：挂接后先用名义 \(m_2\)，直到本次挂接后有质量估计被应用，第 5.7 节），轴荷按 (S6) 或 (S37a) 重算；清空最近采样（上一个被接收采样的时刻保留，第 3.4 节）、雷达缓存、保留段与正在收集的段，
`pendingSeconds`、`collectedSegments`、`collectedSeconds` 清零；`generation` 加 1（进行中任务的结果随之作废）；下一次 `publish` 发布起点值。构型不变时不起作用。

**起点值。** 先取该构型在当前（名义）轴荷下的先验（第 5.5 节）；若该构型有记忆（本次上电中该构型上次发布的批处理结果及其发布时的轴荷），牵引车两轴改为从记忆按先验的载荷敏感性迁移：

\[
D_i^{\rm start}=D_i^{\rm src}\,\frac{D_{i,\rm A}(W^{\rm new})}{D_{i,\rm A}(W^{\rm src})},\qquad
C_i^{\rm start}=\frac{W_i^{\rm new}}{gD_i^{\rm start}},\qquad i\in\{1f,1r\},
\tag{S40a}
\]

\(D_i^{\rm src}=W_i^{\rm src}/(gC_i^{\rm src})\)，\(C_i^{\rm src}\)、\(W^{\rm src}\) 为记忆的刚度与轴荷，\(W^{\rm new}\) 为当前轴荷。半挂车 \(C_{2r}\) 总取先验（挂上的可能是另一辆半挂车）。
只迁移数值，没有方差（docs/5 的 (S40a) 另有方差项，这里不用）。被门限挡下的批不记忆。记忆只在内存中，不跨上电（第 5.10 节）。

仿真中（第 7.3 节），第二次不带挂从第一次的记忆出发，60 s 时误差 −0.2%、−0.2%、2 s 预测 0.026 m（第一次从先验出发时 +15.1%、−0.4%、0.161 m）；
挂 30 t 时牵引车两轴从 18 t 的记忆迁移、\(C_{2r}\) 取先验，60 s 时为 +0.3% / +14.8% / +2.4%、0.041 m / 0.160°（此时总质量估计仍偏高约 10%）。

### 5.7 总质量估计与载荷迁移

带挂时半挂车质量取总质量估计 \(\hat m\) 减牵引车名义质量 \(m_1\)，截断后惯量按质量同比缩放（\(m_{2,\rm nom},I_{2,\rm nom}\) 为构造时的名义半挂车；半挂车几何 \(a_2,b_2,\lambda_{2r}\) 用名义值）：

\[
m_2=\min\big(\max(\hat m-m_1,\ 2\ \mathrm t),\ 50\ \mathrm t\big),\qquad I_2=I_{2,\rm nom}\,\frac{m_2}{m_{2,\rm nom}}.
\tag{S40b}
\]

`setTotalMass(totalMass)` 的规则：

1. 非有限或 ≤ 0 的值被拒收并计入 `rejectedMasses`（两种构型下都计）；不带挂时有效的估计被忽略（不计数）。
2. 带挂时按新的 \(m_2,I_2\) 求 (S6) 轴荷；不是有限正数时拒收。某根轴的静载荷相对当前已应用的轴荷变化 ≥ `loadChangeThreshold`（5%）才应用，更小的波动不起作用。
3. 应用时把已发布的值（起点值或批处理结果）三根轴都按下面的 (S40) 迁移到新轴荷；迁移后的刚度不是有限正数时拒收，否则发布（`fromBatch` 不变）并应用新的 \(m_2,I_2\)。
4. **装卸。** 同一次挂接内第一次应用质量估计不清空段；此后新的 \(m_2\) 与当前已应用的 \(m_2\) 相差 ≥ `payloadResetThreshold`（20%）才视为装卸：清空保留段、正在收集的段与 `pendingSeconds`，
   `generation` 加 1。每步都不足 20% 的逐步变化永远不清空段，批处理会混用装卸前后的数据，所以装卸后的估计应一步给到新值。
5. 批处理期间应用了质量估计时：通过门限的结果若带挂、且当前轴荷相对任务的轴荷 `loads` 变化 ≥ 5%，先按 (S40) 迁移到当前轴荷，再发布并记忆。

载荷迁移按先验的载荷敏感性（第 5.5 节的 \(D_{i,\rm A}\)），与 (S40a) 同形，但三根轴都迁移：

\[
D_i^{\rm new}=D_i^{\rm old}\,\frac{D_{i,\rm A}(W^{\rm new})}{D_{i,\rm A}(W^{\rm old})},\qquad
C_i^{\rm new}=\frac{W_i^{\rm new}}{gD_i^{\rm new}},\qquad i\in\{1f,1r,2r\},
\tag{S40}
\]

\(D_i^{\rm old}=W_i^{\rm old}/(gC_i^{\rm old})\)，\(W^{\rm old},W^{\rm new}\) 为迁移前后的轴荷。只迁移数值，没有方差（docs/5 的 (S40) 另有方差项，这里不用）。

只送已收敛的、本次挂接之后的估计：挂接前的估计描述的是牵引车本身；挂接后、第一个新估计到来之前用名义 \(m_2\)。

### 5.8 发布与使用

`publish(time)` 有新值时返回 `PeriodicPsoUpdate`（`time` 即参数 [s]、`configuration`、`stiffness`（不带挂 \(C_{2r}=0\)）、`fromBatch`），否则返回空。新值有三种：
构造与每次构型切换后的起点值（`fromBatch` 为 false）、每个发布的批处理结果（true）、每个被应用的质量估计（迁移后的值，`fromBatch` 不变）。没有评估周期，有新值就发布；
`fromBatch` 为 false 表示本阶段还没有发布过批处理结果（起点值或其按 (S40) 的迁移）。

收到更新时，用 `update->stiffness` 与 `vehicle()`（名义牵引车与已应用的 \(m_2,I_2\)，不带挂时 \(m_2=I_2=0\)）按构型重建带挂 (K27)（含 (S13b)）或不带挂 (S37b) 及其下游模型。
MPC 必须使用同一组参数：横向数据分不开质量与刚度，质量误差会被刚度吸收（docs/5 §9.7：所填 \(m_2\) 偏 −10%、\(I_2\) 同比时重新辨识的刚度偏 −0.6% / −10.2% / −15.4%，
用同一组参数的 2 s 预测仍为 0.023 m / 0.041°，保留真值刚度反而为 0.066 m / 0.143°）。批处理结果原样发布、没有步长限幅，从起点值换到第一个批处理结果时发布值会跳变，
需要平滑时由下游限幅。

### 5.9 异步接口、线程约定与调用顺序

一批要数秒（第 7.3 节平路仿真中至多 17.8 s，随保留段的采样总数增加），不能在控制周期内完成。`poll(time)` 在一次调用内依次完成 `takeJob()`、`runJob`、`handBack`、`publish(time)`，
只适合离线回放；车上分四步：

1. `takeJob()`：到期时返回自包含的任务（第 5.3 节），否则返回空。
2. `runJob(job)`：静态函数，只读参数，在后台线程上运行。
3. `handBack(outcome)`：结果的代次与当前不同，或序号不大于已交回的最新序号（比已交回的结果更早取走）时丢弃，`discardedBatches` 加 1；否则按第 4.11 节（失败）、第 5.4 节
   （门限）处理，通过的结果按第 5.7 节第 5 条迁移后发布并记为该构型的结果。每个交回的结果（含被丢弃的）都计入 `batchComputeSeconds` 与 `lastBatchComputeSeconds`。
4. `publish(time)`：第 5.8 节。

**线程约定。** 一个辨识器只属于一个线程（控制任务），它的成员函数不得并发调用；`runJob` 只读它的参数，可以在任何线程上运行，也可以几个同时运行，其间控制任务照常调用辨识器。
任务与结果在线程之间的传递由调用方自己同步（例如互斥量保护的队列）。头文件不创建线程，`std::chrono::steady_clock` 只用于给批处理计时。

**每个控制周期的调用顺序：**

```text
setConfiguration(c); setTotalMass(m); addSample(sample); addLidar(packet) ...   先送入本周期的输入，构型在最前
if (auto job = takeJob())          把 *job 交给后台线程，在那里 outcome = runJob(*job)
if (后台已算完一个 outcome)          handBack(outcome)
if (auto update = publish(now))    使用 update->stiffness 与 vehicle()
```

- `setConfiguration` 必须在本周期的 `addSample`、`addLidar` 之前：构型改变时清空段、最近采样与雷达缓存，放在后面会丢掉本周期的采样（挂接时本周期的雷达帧也已按不带挂被忽略）。
- `publish` 只发布已有的新值，与 `takeJob` 的先后不影响结果。结果在所属周期的 `publish(now)` 之前交回时，发布与 `poll(now)` 逐位相同；晚交回的结果在代次不变时照样采用，由交回后的下一次
  `publish` 发布。
- 几个任务可以同时进行（上一个还没算完下一个就到期）：按取走的顺序交回时都被采用，反序交回时较早取走的被丢弃。取走后不交回的任务不发布；它的段仍在保留段中，
  下一个任务要再攒 `batchPeriod` 才到期。`discardedBatches` 正常只在构型切换与装卸附近增加。
- **计算量。** 每次评估 \(\mathcal J\) 都要开环仿真全部保留段，耗时大致与保留段的采样总数成正比；目标机上的耗时由 `lastBatchComputeSeconds` 给出。耗时接近 `batchPeriod` 时任务会排队、
  发布滞后：丢弃队列中尚未开始的任务（每个任务都含全部保留段，留下最新的一个即可），或减小 `maximumSegments`（每批数据变少、1σ 变大），或把输入抽稀到 20 Hz（第 5.4 节）。
- **内存。** `takeJob` 在控制任务中复制全部保留段（20 段 × 60 s、20 Hz 采样与 10 Hz 雷达时约 1.2 MB）；`addSample`、`addLidar`、`takeJob` 与后台的 `runJob` 都在堆上分配
  （`std::deque`、`std::vector`），实时性要求高时应预留内存或换成固定容量的容器；目标平台须提供 `std::chrono::steady_clock`。

### 5.10 状态、诊断与上电

**构造。** `PeriodicPsoIdentifier(vehicle, configuration, config)`：`vehicle` 为牵引车与名义半挂车，收到质量估计之前使用。配置可用、带挂的 `vehicleError()` 为空、(S6) 轴荷为正、
两种构型的先验都可算时可用，下一次 `publish` 发布起点值；否则 `validationError()` 非空，此后所有调用都不起作用（不接收、不计数、不发布、不给任务）。配置在构造时复制，之后不能修改
（`yawRateReference` 也一样）。头文件中没有 throw、try、catch。

**状态** `status()` 返回 `PeriodicPsoStatus`：

| 字段 | 内容 |
|---|---|
| `configuration`；`semitrailerMass` | 当前构型；已应用的 \(m_2\) [kg]（不带挂为 0） |
| `stiffness`；`fromBatch` | 已发布的刚度；是否来自批处理结果 |
| `storedSegments`；`pendingSeconds` | 保留段数；上次取任务、构型切换或装卸以来新攒的段时长 [s] |
| `collectedSegments`；`collectedSeconds` | 构造或上一次构型切换以来保留下来的段数与时长 [s] |
| `batches`；`failedBatches`；`gatedBatches`；`discardedBatches` | 发布的批处理结果；没有结果的批；未通过门限的批；交回时被丢弃的结果 |
| `batchComputeSeconds`；`lastBatchComputeSeconds` | 交回的全部结果的耗时之和（含被丢弃的）；最近一个结果的耗时 [s] |
| `lastResult`；`lastFailure` | 最近一个有结果的批（发布或被挡下）的完整 `Result`；最近一个失败批的说明 |
| `generation` | 代次：每次构型切换与装卸加 1 |
| `rejectedSamples`；`rejectedPackets`；`rejectedMasses` | 拒收计数：非有限或时刻不晚于上一个被接收采样（重复、倒退，构型切换后也比较）的采样；非有限的雷达帧；非有限、≤ 0、新轴荷或迁移后的刚度不可用的质量估计 |

`vehicle()` 返回当前车辆（名义牵引车与已应用的 \(m_2,I_2\)，不带挂时为 0），与发布的刚度一起交给 MPC。

**上电。** 批处理结果与各构型的记忆只保存在内存中，下电即失：上电后两种构型都从先验起步，直到第一个通过门限的批。

---

## 6. 配置

代码字段一律为 SI 单位；表中角度类默认值换算成度只为便于阅读。

### 6.1 `Config`（每批的辨识）

`PeriodicPsoConfig::direct` 的类型，默认值即 docs/5 §7.4：

| 字段 | 默认 | 含义 |
|---|---|---|
| `leadIn` | 2 s | 直行引导段时长 \(T_L\)；须大于 `maximumLidarDelay`；也是直行检测的窗口（第 5.2 节） |
| `yawRateNoiseStd`、`accelerationNoiseStd`、`lidarNoiseStd` | 0.1°/s、0.05 m/s²、0.5° | \(\sigma_r,\sigma_a,\sigma_\phi\)：(S31) 的权重，按传感器规格填写 |
| `lidarDelayJitterStd` | 0.0866 s | \(\sigma_\tau\)（(S28)），按时延分布填写（第 3.2 节） |
| `useAccelerometer` | true | 加速度计通道；关闭时 \(\rho_a\) 门限不检查 |
| `imuLeverArm` | 0 m | \(x_{\rm imu}\)：IMU 在牵引车质心前方的距离（(S29)） |
| `lidarDelay` | 0.25 s | 已知的雷达平均时延 \(\bar\tau\)（规格值；数据包带扫描时刻时为 0） |
| `maximumLidarDelay` | 0.6 s | 真实时延的上界 \(\tau_{\max}\)：决定参与比较的雷达帧与引导段内取 \(\hat\phi_0\) 的帧，也是时延搜索的上限 |
| `estimateLidarDelay` | false | 可选：时延在 \([0,\tau_{\max}]\) 内作第 4 维搜索（不带挂时不起作用） |
| `estimateYawRateBias`、`yawRateBias` | true、0 rad/s | 陀螺零偏取引导段均值，或取填入的值（例如静止标定） |
| `minimumCoefficient`、`maximumCoefficient` | 2、12 rad\(^{-1}\) | 搜索盒 (S32)：整轴 \(C/W\) 的范围 |
| `minimumSpeed` | 3 m/s | 低于它的实测车速在模型与 (S29) 中按它计算（钳位，采样不剔除） |
| `particles`、`swarmIterations` | 32、150 | PSO 粒子数、最大代数 |
| `stallIterations`、`stallTolerance` | 25、1.0 | 连续这么多代最优 \(\mathcal J\) 的下降都不超过该值即停止（绝对判据） |
| `inertia`、`cognitive`、`social` | 0.7298、1.49618、1.49618 | (S33) 的 \(\chi\)、\(c_{\rm p}\)、\(c_{\rm n}\) |
| `velocityLimit` | 0.2 | 速度限幅（盒宽的比例） |
| `seed` | 7 | 随机数种子 |
| `refinementIterations` | 10 | (S33a) 的步数上限；0 为不精修 |

`validationError()` 为空串时可用，检查：`leadIn`、三个噪声标准差、`maximumLidarDelay`、`minimumCoefficient`、`minimumSpeed`、`stallTolerance`、`velocityLimit` 为有限正数；
`lidarDelayJitterStd` 有限且非负；`leadIn` > `maximumLidarDelay`；不搜时延时 0 ≤ `lidarDelay` ≤ `maximumLidarDelay`；`yawRateBias`、`imuLeverArm` 有限；`maximumCoefficient` 有限且大于
`minimumCoefficient`；至少 3 个粒子、1 代。雷达字段在两种构型下都检查。周期批处理中陀螺零偏仍按 `direct.estimateYawRateBias`（默认 true）每批取引导段均值，`yawRateReference`
只用于直行检测。

### 6.2 `PeriodicPsoConfig`（周期批处理）

默认值即 docs/5 §9.10：

| 字段 | 默认 | 含义 |
|---|---|---|
| `direct` | `Config{}` | 每批的辨识配置（第 6.1 节） |
| `straightSteeringStd`、`straightYawRateStd`、`straightAccelerationStd` | 0.1°、0.25°/s、0.12 m/s² | 直行判据：最近 `direct.leadIn` 内三个通道标准差的上限（第 5.2 节） |
| `straightYawRateLevel`、`yawRateReference` | 0.2°/s、0 rad/s | 平均横摆角速度与 `yawRateReference`（填静止陀螺零偏）之差的上限 |
| `minimumSpeed` | 5 m/s | 段内采样的最低车速 |
| `segmentLength`、`minimumSegmentLength` | 60 s、10 s | 段长上限（含引导段）；更短的段丢弃；两者都须大于 `direct.leadIn` |
| `batchPeriod` | 120 s | 两次批处理之间新攒的段时长 |
| `minimumSegments`、`maximumSegments` | 3、20 | 批处理所需的最少保留段数；最多保留的（最新）段数 |
| `prior` | `StiffnessPriorConfig{}` | 轮胎数据先验（第 6.3 节） |
| `loadChangeThreshold` | 0.05 | 应用质量估计所需的轴荷相对变化 |
| `payloadResetThreshold` | 0.2 | 同一次挂接内视为装卸（清空段）的 \(m_2\) 相对变化 |
| `minimumSemitrailerMass`、`maximumSemitrailerMass` | 2000 kg、50000 kg | (S40b) 的截断 |
| `maximumAccelerometerResidual` | 1.2 | 门限：\(\rho_a\) 的上限（`direct.useAccelerometer` 时检查） |
| `maximumRelativeStd` | 0.013 | 门限：每个被辨识刚度的相对 1σ 的上限 |

`validationError()` 检查：`direct` 与 `prior` 各自的 `validationError()`；四个直行判据、`minimumSpeed`、两个段长、`batchPeriod` 与 `minimumSemitrailerMass` 为有限正数，`yawRateReference` 有限；
两个段长都大于 `direct.leadIn`；0 < `minimumSegments` ≤ `maximumSegments`；`loadChangeThreshold`、`payloadResetThreshold` 有限且非负；`maximumSemitrailerMass` 有限且不小于
`minimumSemitrailerMass`；两个门限 > 0（\(+\infty\) 可以，NaN 不可以）。

### 6.3 `StiffnessPriorConfig`（轮胎数据先验）

`tractorFront`、`tractorRear`、`semitrailer` 为 `TyreAxleSpec`（`tyres` 胎数、`nominalTyreLoad` [N]、`corneringCoefficient` [1/rad]、`loadSensitivity`），默认见第 5.5 节的表；
`steering` 为 `SteeringComplianceSpec`（`totalTrail` 0.05 m、`steeringStiffness` \(10^5\) N·m/rad，≤ 0 时不计转向柔度）；`relativeStd` 0.25（只用于 (B4)(B5)）。
`validationError()` 检查：胎数 > 0；`nominalTyreLoad`、`corneringCoefficient` 为有限正数；`loadSensitivity` 有限；`totalTrail` 有限且非负；`steeringStiffness` 有限；`relativeStd` 为有限正数。

### 6.4 按传感器规格设置的项与接入示例

按目标车填写：`direct` 的三个噪声标准差；`direct.lidarDelay`、`direct.lidarDelayJitterStd`、`direct.maximumLidarDelay`（第 3.2 节）；`direct.imuLeverArm`；`yawRateReference`
（静止陀螺零偏，第 8 章第 7 步）；噪声与仿真不同时的三个直行标准差上限（第 5.2 节）；`prior` 的轮胎数据（第 5.5 节）；整定后的两个门限（第 5.4 节）。其余保持默认。

```cpp
#include "periodic_pso_identifier.hpp"

#include <cmath>

constexpr double kDeg = 0.017453292519943295;
csi::PeriodicPsoConfig config;
config.yawRateReference = standstillGyroBias;               // 静止陀螺零偏 [rad/s]，构造后不能再改
config.direct.yawRateNoiseStd = 0.1 * kDeg;                 // 量测噪声：按实际传感器填写
config.direct.accelerationNoiseStd = 0.05;
config.direct.lidarNoiseStd = 0.5 * kDeg;
config.direct.lidarDelay = 0.25;                            // 雷达规格的平均时延
config.direct.lidarDelayJitterStd = (0.4 - 0.1) / std::sqrt(12.0);  // (S28)，时延 100-400 ms 均匀分布
config.direct.imuLeverArm = 0.0;                            // IMU 在牵引车质心前方的距离 [m]

csi::PeriodicPsoIdentifier identifier(
    vehicle,                                    // 牵引车 + 名义半挂车（第 1.1 节）
    trailerConnected ? csi::VehicleConfiguration::semitrailer
                     : csi::VehicleConfiguration::tractorOnly,
    config);
// identifier.validationError() 非空时不可用

// 每个控制周期（控制任务）
identifier.setConfiguration(trailerConnected ? csi::VehicleConfiguration::semitrailer
                                             : csi::VehicleConfiguration::tractorOnly);
if (massEstimateValid) {
    identifier.setTotalMass(massEstimate);      // 只送本次挂接之后、已收敛的估计
}
identifier.addSample(sample);
for (const auto& packet : newLidarPackets) {
    identifier.addLidar(packet);                // 不带挂时被忽略
}
if (auto job = identifier.takeJob()) {
    batchWorker.post(std::move(*job));          // 后台：csi::PeriodicPsoIdentifier::runJob(job)
}
while (const auto outcome = batchWorker.finished()) {
    identifier.handBack(*outcome);
}
if (const auto update = identifier.publish(now)) {
    const csi::Vehicle current = identifier.vehicle();  // 已应用的 m2、I2；不带挂时为 0
    // 用 update->stiffness 与 current 按 update->configuration 重建 (K27) 或 (S37b) 及 MPC
}
```

示例中 `vehicle`（第 1.1 节）、`sample`（本周期的 `csi::Sample`）、`now`（本周期时刻）、`trailerConnected`（去抖后的挂接状态）、`standstillGyroBias`、`massEstimateValid`、`massEstimate`、`newLidarPackets` 由调用方提供；`batchWorker` 代表调用方的后台线程及其
互斥量保护的任务与结果队列（`post` 交出任务，`finished` 取回已算完的结果）。

---

## 7. 验证与结果

### 7.1 自测程序

两个自测程序只用标准库，不需要真值车。编译（PSO 自测用 `std::thread`，GCC 需 -pthread；第一行与第二行为 GCC，后两行为 MSVC）后运行生成的程序：

```text
g++ -std=c++17 -O2 cornering_stiffness_identifier_test.cpp -o identifier_test
g++ -std=c++17 -O2 -pthread periodic_pso_identifier_test.cpp -o pso_test
cl /std:c++17 /O2 /EHsc cornering_stiffness_identifier_test.cpp
cl /std:c++17 /O2 /EHsc periodic_pso_identifier_test.cpp
```

全部通过时分别输出 "All standalone identifier checks passed." 与 "All periodic PSO identifier checks passed." 并返回 0。本仓库的 CTest 目标把它们构建为
`build-stiffness/truck_standalone_identifier_tests.exe` 与 `build-stiffness/truck_standalone_pso_tests.exe`（GCC 13.2），本机实测约 12 s、10 s。结果只在同一工具链内逐位可复现，
判据留有余量；MSVC 构建未验证。

**`cornering_stiffness_identifier_test.cpp`**（21 项检查，带挂）：

1. **模型**（2 项）：按 (K17)–(K27) 与 (S13b) 独立构造 \(A_p,\boldsymbol B_p\)，在 5、12、20、27 m/s 下与 `model()` 逐元素比较（\(d_1=2.2\) m ≠ \(b_1\)，\(\lambda_{1r}=0.68\) m，\(\lambda_{2r}=1.0696\) m），
   最大相对差 \(3.5\times10^{-15}\)（判据 \(10^{-10}\)）；(S6) 轴荷之和等于总重（相对 \(10^{-6}\)）。
2. **非法输入**（3 项）：没有数据、质量为零、引导段窗口内没有雷达帧，都返回 `ok == false` 与说明，不抛异常。
3. **辨识**（16 项）：用 RK4（步长 2 ms）积分 (K27)（算例车），50 Hz 采样；转角、陀螺、雷达零偏 0.12°、0.15°/s、0.3°，噪声 0.02°、0.1°/s、0.5°；加速度计比例 1.0589、零偏 0.04 m/s²、
   噪声 0.05 m/s²；车速噪声 0.02 m/s；雷达 10 Hz，时延在 100–400 ms 均匀分布，只记到达时刻。10、15、20 m/s 各三段（准稳态台阶、正弦、伪随机，各以直行开始）。检查：`ok`；
   \(C_{1f},C_{1r},C_{2r}\) 误差 +0.14%、+0.24%、+1.07%（判据 1%、1%、2%）；所用时延为配置的 0.25 s、`lidarDelayStd` 为 0；三个零偏与真值之差在 0.01°、0.02°/s、0.15° 以内；
   加速度计比例相对误差 < 1%；三个通道的归一化残差在 (0.8, 1.25) 内；三个 1σ 有限且在 (0, 2%) 内；每段一项分段诊断。

**`periodic_pso_identifier_test.cpp`**（46 项检查）。真值为线性模型：不带挂 (S37b)（按第 2.2 节的式子独立写出）、带挂 (K27)，加上横坡场后以 2 ms 步长 RK4 积分，转角取保持目标曲率的稳态值；
真值刚度取第 1.3 节表中不带挂与 18 t 的值，车辆为算例车。传感器：20 Hz；转角零偏 0.12°、噪声 0.02°；陀螺零偏 0.15°/s、噪声 0.1°/s；加速度计读比力，比例 1.0589、零偏 0.04 m/s²、
噪声 0.05 m/s²；车速噪声 0.02 m/s；雷达 10 Hz，零偏 0.3°、噪声 0.5°，时延在 100–400 ms 均匀分布，只记到达时刻。路线由若干块组成：6 s 直行（车速换成该块的 14–22 m/s）加 30 s 机动
（伪随机、正弦、准稳态台阶轮换）。平路三个阶段依次为不带挂（8 块）、挂 18 t（12 块；总质量估计在挂接 30 s 后每秒一次，初值偏高 10%，以 40 s 时间常数收敛到真值）、不带挂（5 块），
阶段之间隔 60 s；另有一段有横坡的不带挂行驶（6 块，只用于检验 \(\rho_a\) 门限）。为缩短运行时间，配置为默认值改 `segmentLength` 40 s、`batchPeriod` 100 s、`maximumSegments` 10，
PSO 12 粒子 × 40 代（停滞 10 代）、精修 6 步，`yawRateReference` 取真值陀螺零偏。五组检查：

1. **公共基础**（3 项）：头文件的 (S37b) 与独立写出的式子在 4 个车速下一致（相对差 < \(10^{-12}\)）；(S37a) 轴荷之和为 \(m_1g\)；不带挂先验 \(K_{\rm us}+\ell=D_{1f}\)、没有 \(K_{\rm ar}\)。
2. **非法输入**（11 项）：非有限或更早的采样（3 个）、非有限的雷达帧、非有限或非正的质量（3 个）被拒收并计数，此后不发布；不带挂阶段第一段直行中 4 s 处的采样送入两次，
   两次构型切换（挂接再摘挂）后又送入一个比最后一个被接收采样早 1 s 的采样，两者都被拒收并计数（2 个），切换前发布 2 批、切换后 1 批，没有失败的批（`failedBatches` 为 0；
   重复的采样若被接收，会进入下一段的引导段，使含该段的批都失败）；非法配置（`minimumSegments` 为 0）、\(m_2\) 为 NaN、
   胎数为 0 由 `validationError()` 报告，此时不发布、不给任务、不计数；不带挂时一批的辨识不用半挂车字段与雷达帧（\(m_2\) 为 NaN、\(d_1<0\)、雷达帧为 NaN 仍可辨识），没有段时报告；
   没有异常抛出。
3. **场景**（21 项，同步 `poll()`）：首个起点值为不带挂先验；不带挂检测到 6 个直行起始段、发布 2 批，各段引导段均值与共同零偏之差不到容差（0.05°、0.1°/s）的 0.32 倍，
   \(C_{1f},C_{1r}\) 误差 +0.5%、+0.6%（判据 3%），加速度计比例 1.0579（真值 1.0589），没有 \(C_{2r}\)、时延、雷达与 \(K_{\rm ar}\)；挂接从带挂先验起步；带挂的前 2 批因 1σ 被挡下、
   第 3 批发布（\(C_{2r}\) 的 1σ 为 1.24% ≤ 1.3%，三刚度误差 +0.4%、+2.6%、+4.0%，判据 8%），雷达残差约为 1，应用的 \(m_2\) 为 18552 kg（真值 18000 kg，判据 5%）；摘挂按不带挂的批处理结果重启
   （相对差 \(10^{-12}\) 以内），不带挂时质量估计被忽略，再次不带挂的批误差 < 3%；重新挂接时牵引车两轴按 (S40a) 从带挂结果迁移、\(C_{2r}\) 取先验；批处理在工作线程上运行、在所属周期内交回时，
   全部 11 次发布与 `poll()` 逐位相同。
4. **门限**（5 项）：有横坡时每批都被挡下（最近一批 \(\rho_a=2.87\)，两个 1σ 在门限内），发布值停在先验；被挡下的结果不被记忆（切换回来仍从先验起步）；关闭 \(\rho_a\) 门限时同样的批全部发布，
   刚度偏 4.4%（判据 > 3%）；门限 ≤ 0 或为 NaN 时 `validationError()` 报告，\(+\infty\) 可用。
5. **异步交回**（6 项）：结果交回之前构型切换、装卸（总质量 +50%，清空段）时各丢弃 1 个结果；带挂第一批（3 段）在默认门限下被挡下（\(C_{2r}\) 的 1σ 为 2.3%），什么都不发布；
   门限关闭时同一结果按 (S40) 迁移到批处理期间应用的质量估计（使 \(m_2\) 增大 10%，不清空段）的轴荷（相对差 \(10^{-12}\) 以内）；两个任务反序交回时较早取走的被丢弃；没有雷达帧的带挂数据上每批都失败
   （说明含 "lidar"），保留已发布的值。

### 7.2 与参考库的等价（证据）

这四个文件是本仓库参考库（docs/5 的实现）的独立版本。仓库中的库测试（需要参考库与 docs/5 的真值车，不随本文迁移）核对过：

- 带挂的一批（testStandaloneIdentifierMatchesLibrary）：非线性真值车（含三轴组）的数据上准则值相对差 ≤ \(10^{-12}\)，三刚度与加速度计比例相对差 ≤ \(10^{-9}\)，时延绝对差
  ≤ \(10^{-9}\) s，\(C_{2r}\) 的 1σ 相对差 ≤ \(10^{-6}\)，PSO 的代数与评估次数相同。
- 不带挂的一批（testStandaloneTractorModeMatchesLibrary）：库的估计处准则值相对差 ≤ \(10^{-12}\)；\(C_{1f},C_{1r}\)、\(\mathcal J\)、加速度计比例与 \(K_{\rm us},\ell\) 相对差 ≤ \(10^{-9}\)；
  评估次数、PSO 代数与精修步数相同；`relativeStd` 与坐标协方差 ≤ \(10^{-6}\)，NaN 的位置相同。
- 公共基础（testStandaloneFoundationMatchesLibrary）：轴荷、先验、\(D_{i,\rm A}\)、坐标、4 个车速下的 (S37b) 与 (K27) 相对差 ≤ \(10^{-12}\)；`Config{}` 与 `PeriodicPsoConfig{}` 的默认值与库相同。
  这三项比较在本机（GCC 13.2，-O3）上的实测最大相对差都是 0。
- 周期批处理（testStandalonePeriodicMatchesLibrary）：经 `poll()` 与库在同一输入（不带挂—带挂（总质量估计、装卸）—不带挂—再挂接）下每个周期的发布（有无、时刻、构型、`fromBatch`，
  刚度相对差 ≤ \(10^{-9}\)）与各阶段末的状态一致，默认门限与放宽的门限各一遍。

独立实现与库的差别只在接口：不抛异常；输入检查更严，其中时刻不晚于上一个被接收采样的采样一律被拒收并计数（构型切换后也一样），而库只对早于最近缓存采样的采样抛异常，
时刻重复的采样与构型切换（清空缓存）后更早的采样照收；异步接口与新增的状态字段。采样时刻严格递增时，同步使用的计算与发布相同。

### 7.3 平路仿真：各阶段的结果

场景（docs/5 §9.9、9.10 的挂接切换场景，路面横坡置零）：docs/5 第 10 章的非线性真值车（精确平面两刚体模型、载荷敏感的非线性轮胎、松弛、载荷转移、转向柔度、三轴组半挂车）；
算例车（第 1.3 节）依次不带挂 600 s、挂 18 t 1200 s、不带挂 600 s、挂 30 t 1200 s，阶段之间停车 60 s；高速公路路线（弯道、换道、车道保持修正）；量产传感器 20 Hz
（docs/5 §10.4：转角、陀螺、加速度计、车速、雷达的噪声 0.02°、0.1°/s、0.05 m/s²、0.02 m/s、0.5°，零偏 0.12°、0.15°/s、0.04 m/s²、—、0.3°，加速度计比例 1.0589；
雷达 10 Hz，时延在 100–400 ms 均匀分布，只有到达时刻）；无离线标定；总质量估计在挂接 30 s 后才有，初值偏高 15%，以 60 s 时间常数收敛到偏高 3%，叠加 1% 波动。周期批处理用默认配置
（噪声按传感器填写），`yawRateReference` 为静止陀螺零偏。"真值刚度"为静态载荷、直线行驶处的线性化（docs/5 §10.5）。2 s 预测：在该阶段车辆的留出数据（12、18 m/s 的双移线、
角阶跃、伪随机）上，每隔 0.5 s 以真值状态为初值、按给定转角用发布的参数做 2 s 开环预测，取第 2 s 时的 RMS 误差（横向为牵引车质心在预测起点航向坐标系中的横向位置，
\(\phi\) 为铰接角；docs/5 §8.3）。数据来自 `runs/scheme_online/online_comparison.md` 中周期批处理的平路行。

| 阶段 | 60 s：误差 [%] | 60 s：2 s 预测 [m / °] | 首个发布的批 [s] | 发布 / 挡下 | 保留段 [段 / s] | 结束：误差 [%] | 结束：2 s 预测 [m / °] | 真值刚度的预测 [m / °] | 批处理耗时 合计 / 最长 [s] |
|---|---|---|---|---|---|---|---|---|---|
| 不带挂 600 s | +15.1 / −0.4 / — | 0.161 / — | 249 | 2 / 0 | 6 / 360 | −0.2 / −0.2 / — | 0.026 / — | 0.026 / — | 8.2 / 5.2 |
| 挂 18 t 1200 s | +15.1 / +16.3 / +1.9 | 0.117 / 0.064 | 464 | 5 / 2 | 16 / 960 | +0.3 / +2.8 / +4.1 | 0.025 / 0.047 | 0.025 / 0.046 | 59.6 / 12.7 |
| 不带挂 600 s | −0.2 / −0.2 / — | 0.026 / — | 263 | 3 / 0 | 7 / 420 | −0.6 / −0.7 / — | 0.026 / — | 0.026 / — | 10.9 / 5.1 |
| 挂 30 t 1200 s | +0.3 / +14.8 / +2.4 | 0.041 / 0.160 | 571 | 5 / 2 | 16 / 960 | +1.4 / +6.2 / +7.6 | 0.025 / 0.046 | 0.025 / 0.047 | 74.2 / 17.8 |

误差依次为 \(C_{1f}/C_{1r}/C_{2r}\)。60 s 时发布的都是起点值：第一阶段为不带挂先验；第二阶段为带挂先验按 (S40) 迁移到已应用的质量；第三阶段为第一阶段的记忆（(S40a)）；
第四阶段为第二阶段的记忆（牵引车两轴，(S40a)）与先验的 \(C_{2r}\)，再按 (S40) 随质量估计迁移。每个阶段结束时的 2 s 预测都与真值刚度相当（横向相同，铰接角相差 0.001°）。
耗时为本机（PC）上 `runJob` 的墙钟时间（`computeSeconds`）。

### 7.4 平路仿真：逐批结果与门限

第 7.3 节场景中每一个有结果的批（`runs/scheme_online/online_comparison.md` 逐批表的平路行；时刻为切换后的时间，误差相对该阶段的真值刚度，2 s 预测用该批的结果）：

| 阶段 | 批 | 时刻 [s] | 段 | \(\rho_r/\rho_\phi/\rho_a\) | 误差 \(C_{1f}/C_{1r}/C_{2r}\) [%] | 1σ \(C_{1f}/C_{1r}/C_{2r}\) [%] | \(\hat c_a\) | 2 s 预测 [m / °] | 门限 |
|---|---|---|---|---|---|---|---|---|---|
| 不带挂 | 1 | 249 | 3 | 1.048 / — / 1.075 | −0.1 / −0.0 / — | 0.48 / 0.69 / — | 1.059 | 0.026 / — | 通过 |
| 不带挂 | 2 | 467 | 5 | 1.054 / — / 1.077 | −0.2 / −0.2 / — | 0.34 / 0.48 / — | 1.058 | 0.026 / — | 通过 |
| 挂 18 t | 1 | 208 | 3 | 1.256 / 1.036 / 1.091 | −1.8 / +5.9 / +20.6 | 0.36 / 0.43 / 2.50 | 1.076 | 0.029 / 0.080 | 挡下：1σ \(C_{2r}\) |
| 挂 18 t | 2 | 331 | 5 | 1.116 / 1.021 / 1.073 | +0.3 / +2.8 / +3.8 | 0.31 / 0.37 / 1.54 | 1.058 | 0.025 / 0.046 | 挡下：1σ \(C_{2r}\) |
| 挂 18 t | 3 | 464 | 7 | 1.091 / 1.022 / 1.074 | +0.1 / +2.6 / +3.8 | 0.27 / 0.33 / 1.24 | 1.059 | 0.025 / 0.047 | 通过 |
| 挂 18 t | 4 | 597 | 9 | 1.102 / 1.017 / 1.080 | +0.0 / +2.6 / +4.1 | 0.25 / 0.30 / 1.10 | 1.059 | 0.025 / 0.047 | 通过 |
| 挂 18 t | 5 | 726 | 11 | 1.093 / 1.011 / 1.079 | −0.1 / +2.6 / +5.5 | 0.23 / 0.28 / 1.04 | 1.060 | 0.025 / 0.050 | 通过 |
| 挂 18 t | 6 | 855 | 13 | 1.098 / 1.011 / 1.073 | +0.0 / +2.8 / +5.8 | 0.20 / 0.24 / 0.97 | 1.060 | 0.025 / 0.050 | 通过 |
| 挂 18 t | 7 | 1055 | 15 | 1.098 / 1.013 / 1.071 | +0.3 / +2.8 / +4.1 | 0.19 / 0.23 / 0.86 | 1.059 | 0.025 / 0.047 | 通过 |
| 不带挂 | 1 | 263 | 3 | 1.116 / — / 1.047 | −0.8 / −0.9 / — | 0.45 / 0.63 / — | 1.061 | 0.026 / — | 通过 |
| 不带挂 | 2 | 401 | 5 | 1.077 / — / 1.040 | −0.9 / −0.9 / — | 0.34 / 0.48 / — | 1.061 | 0.027 / — | 通过 |
| 不带挂 | 3 | 522 | 7 | 1.042 / — / 1.052 | −0.6 / −0.7 / — | 0.27 / 0.39 / — | 1.060 | 0.026 / — | 通过 |
| 挂 30 t | 1 | 224 | 3 | 1.105 / 1.026 / 1.059 | +0.6 / +6.4 / +16.3 | 0.40 / 0.43 / 2.27 | 1.067 | 0.024 / 0.068 | 挡下：1σ \(C_{2r}\) |
| 挂 30 t | 2 | 367 | 5 | 1.147 / 1.013 / 1.060 | +0.1 / +5.6 / +18.8 | 0.29 / 0.31 / 1.37 | 1.069 | 0.024 / 0.085 | 挡下：1σ \(C_{2r}\) |
| 挂 30 t | 3 | 571 | 7 | 1.236 / 0.999 / 1.072 | +0.3 / +5.1 / +9.6 | 0.24 / 0.26 / 1.08 | 1.066 | 0.024 / 0.056 | 通过 |
| 挂 30 t | 4 | 690 | 9 | 1.223 / 1.000 / 1.074 | +0.2 / +5.0 / +7.5 | 0.23 / 0.24 / 0.99 | 1.064 | 0.024 / 0.050 | 通过 |
| 挂 30 t | 5 | 842 | 11 | 1.187 / 0.998 / 1.076 | +0.7 / +5.6 / +6.0 | 0.20 / 0.21 / 0.89 | 1.064 | 0.024 / 0.046 | 通过 |
| 挂 30 t | 6 | 958 | 13 | 1.128 / 1.002 / 1.079 | +1.1 / +5.9 / +7.2 | 0.19 / 0.20 / 0.84 | 1.061 | 0.024 / 0.046 | 通过 |
| 挂 30 t | 7 | 1117 | 15 | 1.122 / 1.001 / 1.091 | +1.4 / +6.2 / +7.6 | 0.18 / 0.19 / 0.77 | 1.059 | 0.025 / 0.046 | 通过 |

门限的作用：19 批的 \(\rho_a\) 都 ≤ 1.091，\(\rho_a\) 门限一批也没挡；被挡下的 4 批都只因 \(C_{2r}\) 的 1σ，它们的铰接角预测（0.068°–0.085°，挂 18 t 第 2 批除外）明显差于通过的批
（0.046°–0.056°）。其他平路特征：加速度计比例 1.058–1.076（真值 1.0589）；各批的 \(C/W\) 为 4.50–7.92 rad\(^{-1}\)，没有一个离搜索盒边界在 5% 以内；通过门限的相邻两批刚度相差至多
2.1 个百分点（挂 30 t 第 3、4 批的 \(C_{2r}\)）。

### 7.5 离线方案的相关事实

docs/5 第 8 章的离线试验场标定（同一方法，非线性真值车，12 段、644 s、50 Hz，强机动）：名义 18 t 误差 −1.46% / −2.57% / −7.36%，1σ 0.05% / 0.06% / 0.44%，
\(\rho_r/\rho_\phi/\rho_a=2.15/1.01/1.40\)；重载 30 t 误差 −0.33% / −1.91% / −6.51%，\(\rho\) 为 2.07 / 1.01 / 1.34；试验场留出数据上的 2 s 预测 0.025 m / 0.046°，与真值刚度相同。
同一批数据不计半挂车三轴组（\(\lambda_{2r}=0\)）时误差 −3.07% / −8.14% / +67.23%，\(\rho\) 为 2.18 / 1.15 / 1.41。三点含义：刚度误差主要来自模型结构，远大于 1σ；强机动数据的 \(\rho_a\)
超过默认门限 1.2；轴组参数错了残差几乎看不出来。

---

## 8. 迁移步骤

每步带验收条件。

1. **取出代码。** 从附录 B–E（或仓库 `standalone/`）取出四个文件，放在同一目录，保持文件名（`periodic_pso_identifier.hpp` 以 `#include "cornering_stiffness_identifier.hpp"` 引用前者）。
   验收：四个文件与附录逐字相同。
2. **编译并运行自测**（第 7.1 节的命令）。验收：分别输出 "All standalone identifier checks passed." 与 "All periodic PSO identifier checks passed." 并返回 0；换编译器时以各项判据为准。
3. **模型对照**（目标工程已有 (K27) 或不带挂模型时，第 2.4 节）。验收：\(A_p,\boldsymbol B_p\) 与 `model()`、`tractorModel()` 一致到 \(10^{-12}\) 量级；不一致时按第 2.4 节定位 (S13b)。
4. **车辆参数**（第 1.1、1.4 节）。称重求 \(m_1,a_1,b_1,d_1\) 与名义半挂车的 \(m_2,a_2,b_2\)，按货物求 \(I_2\)，按轴的布置求 \(\lambda_{1r},\lambda_{2r}\)（漏填 \(\lambda_{2r}\) 使 \(C_{2r}\) 偏约 +67%）。
   验收：构造后 `validationError()` 为空；(S6)、(S37a) 的轴荷与称重一致（称重精度内）。
5. **数据适配**（第 3 章）。量产信号按字段名转成 `csi::Sample`、`csi::LidarPacket`：SI 单位，左为正，\(\phi=\theta_1-\theta_2\)，转角为方向盘转角除以名义传动比，雷达用接收时刻；
   时间戳规整（第 3.4 节；时刻重复或倒退的采样由辨识器拒收并计数，不必预先丢弃）、通道对齐、雷达野值预剔除。验收：极性自检通过（第 3.3 节）；回放干净的日志时 `rejectedSamples`、
   `rejectedPackets` 为 0（`rejectedSamples` 增加说明时间戳重复或倒退，应查明来源）；直行路段上 `collectedSegments` 增加。
6. **配置**（第 6.4 节）。按传感器规格填噪声、雷达时序与 IMU 杆臂；雷达时延规格不明时按第 3.2 节先估一次。验收：`validationError()` 为空；估出的时延在规格范围内。
7. **静止陀螺零偏。** 每次上电在第一次持续 ≥ 30 s 的停车中取横摆角速度均值（20 Hz 下 600 个样本，陀螺噪声 0.1°/s 时均值的标准差 0.004°/s），做不到时用上次保存的值；
   然后以它为 `yawRateReference` 构造辨识器（构造后不能再改）。验收：直行路段能开段；批的引导段陀螺零偏（`lastResult.yawRateBias`）与静止标定相差不超过
   \(4\sigma_r\sqrt{1/N_L+1/N_0}\)（\(N_L\) 为该批引导段的采样总数，20 Hz 时约 40 × 段数；\(N_0\) 为静止标定的采样数；0.1°/s、3 段、\(N_0=600\) 时约 0.04°/s）。
8. **批处理放到控制任务之外**（第 5.9 节）。每个控制周期按调用顺序调用，`runJob` 在低优先级的后台线程上运行，任务与结果经互斥量保护的队列传递。验收：回放同一段数据，
   经异步接口（结果在所属周期内交回）与经 `poll()` 的发布逐位相同；`discardedBatches` 只在构型切换与装卸附近增加；目标机上 `lastBatchComputeSeconds` 远小于 `batchPeriod`。
9. **挂接状态与总质量估计**（第 5.6、5.7 节）。挂接信号先去抖（例如新状态持续数秒才调用 `setConfiguration`），并在同一周期的 `addSample`、`addLidar` 之前调用；只送已收敛的、
   本次挂接之后的总质量估计，装卸后的估计一步给到新值。验收：每次挂接状态改变后的第一次 `publish` 返回新构型、`fromBatch` 为 false 的起点值；`generation` 只在构型切换与装卸时增加；
   不带挂时 `semitrailerMass` 为 0，带挂时为名义 \(m_2\) 或最近一次被应用的估计按 (S40b) 求出的值；`rejectedMasses` 为 0。
10. **发布后重建模型**（第 5.8 节）。每次 `publish` 返回更新时，用 `update->stiffness` 与 `vehicle()` 重建带挂 (K27)（含 (S13b)）或不带挂 (S37b) 及 MPC 的模型。
    验收：MPC 与辨识器使用同一组质量、惯量、几何与回转半径。
11. **门限整定**（第 5.4 节）。在目标车的平路数据上回放，按 \(\rho_a\) 的平路最大值加约 10%、按噪声与采样率缩放 1σ 门限。验收：平路的批通过门限；通过的批与更长数据上的结果相差不超过所需精度。
12. **实车日志验收。**
    - 两个自测在目标工具链上通过；输入干净时三个拒收计数与 `failedBatches` 都为 0。
    - 平路路段的批通过门限，通过门限的相邻批的刚度相差至多约 2 个百分点（仿真中至多 2.1）；各刚度离搜索盒边界至少 5%（\(C/W\) 在 2.1–11.4 rad\(^{-1}\) 之间）。
    - 批的分段诊断 `lastResult.segments`：各段 `leadInSteering`、`leadInYawRate` 不超过 \(4\sigma_\delta/\sqrt{N_s}\)、\(4\sigma_r/\sqrt{N_s}\)（\(N_s\) 为该段引导段的采样数，20 Hz、2 s 时约 40）；
      超出说明该段开头不是稳定直行或零偏在漂移。
    - 留出的平路数据（以 ≥ 2 s 直行开始的段）上，以发布的刚度与已知时延按 (S24)–(S30) 从零状态开环仿真（零偏取留出段自己的引导段均值，\(\hat c_a,\hat b_a\) 闭式重解，车速与输入取区间均值，
      0.01 m/s 车速档），横摆角速度与铰接角（不带挂只有横摆角速度）通道的 \(\rho_c\)（(S36)）不高于该批的约 1.2 倍。独立类没有按通道的评估接口（`criterion()` 只返回总的 \(\mathcal J\)），这一步由集成方用
      `model()`、`tractorModel()` 与 `detail::matrixExponential` 实现。
    - 有 RTK-GNSS/INS 基准时，从直行时刻（状态为零）起做 2 s 开环预测：平路上横向误差 ≤ 0.05 m、铰接角误差 ≤ 0.1°（docs/5 §7.5 的门限）。

---

## 9. 局限

1. **不建模横坡。** 横坡的重力分量是模型里没有的侧向力，模型只能用偏了的刚度与加速度计比例、零偏去凑。这样的批 \(\rho_a\) 明显大于 1、通常被门限挡下；全程有横坡时一批也不发布，
   发布值停在起点值。一批的保留段（最多 20 段，约 20 min）可能平路与横坡混杂，\(\rho_a\) 是全部保留段上的均方根，少数横坡段可以使结果有偏而仍通过门限：回放时检查通过门限的批的逐段残差
   `lastResult.segments[s].normalizedResidual[2]`。
2. **起点值时段。** 每次构型切换后到第一个通过门限的批之前（仿真中 249–571 s）发布的是起点值：先验（算例车 18 t 时误差 +15.1% / +6.5% / −10.8%）或按 (S40a) 迁移的记忆，
   再叠加总质量估计的误差；上电后两种构型都从先验起步。
3. **门限是在一条仿真路线上选的**（20 Hz），必须在目标车上重新整定（第 5.4 节）；不整定时可能一批也不发布。
4. **1σ 不是误差。** (S34) 不含模型结构造成的偏差：平路仿真两个带挂阶段结束时 \(C_{2r}\) 偏 +4.1%、+7.6%，离线试验场上偏 −7.4%、−6.5%。
5. **线性模型。** 分段不检查侧向加速度与加减速；模型适用于侧向加速度 ≤ 2.2 m/s² 的线性轮胎区与准恒速（docs/5 §1.4）。
6. **参数。** 半挂车几何 \(a_2,b_2,\lambda_{2r}\) 用名义值，\(I_2\) 随 \(m_2\) 同比缩放，载荷只能由外部的总质量估计给出；质心错 0.5 m 或惯量错 20% 时，重新辨识后铰接角预测仍是
   真值的 1.6–2.6 倍（docs/5 §9.7）。
7. **适用范围。** 只覆盖牵引车带一辆半挂车或不带挂；挂接状态由整车给出，不从数据推断。
8. **计算。** 每批数秒到十几秒，必须放在控制任务之外；任务复制约 1.2 MB 数据并在堆上分配。
9. **只有仿真验证**；挂接状态与总质量估计按理想信号接入，实车信号的时延与误判未考虑；MSVC 构建未验证。

---

## 附录 A 代码注释中的章节号与公式编号

四个代码文件的注释引用 docs/5 的章节与公式编号。章节号与本文的对应（"appendix" 均指 docs/5 的附录，与本文附录字母无关）：

| 注释原文（文件） | docs/5 中的位置 | 本文 |
|---|---|---|
| `docs/5, chapter 6 and section 9.10; appendix D`（`cornering_stiffness_identifier.hpp` 文件头） | docs/5 第 6 章；docs/5 §9.10；docs/5 附录 D | 第 4 章；第 4.10 节、第 5 章；附录 B、C 与第 7.1 节、第 8 章 |
| `docs/5 chapter 6 (alone section 9.10)`（`identify`） | docs/5 第 6 章；docs/5 §9.10.1 | 第 4.1–4.9 节；第 4.10 节 |
| `docs/5 chapter 9`（文件头与 `Result::coordinates` 的"online layer"） | docs/5 第 9 章 | 本文只用到其中的周期批处理（第 5 章）；坐标与协方差见第 1.5、4.9 节，其余不需要 |
| `appendix B.1`、`docs/5 ch. 3-4, B.1`（轮胎数据先验与刚度坐标） | docs/5 第 3、4 章；docs/5 附录 B.1 | 第 1.3、1.5、5.5 节 |
| `docs/1 section 1.2`（`Vehicle`） | docs/1 §1.2 | 第 1.1 节 |
| `docs/5 (S13a)`（`Vehicle` 的回转半径） | docs/5 §3.4 | 第 1.4 节 |
| `docs/5 section 9.1`（`VehicleConfiguration`） | docs/5 §9.1 | 第 0.1、5.6 节 |
| `docs/5 section 1.2`（`Sample`） | docs/5 §1.2 | 第 3.1 节 |
| `docs/5 section 7.4`（`Config` 的默认值） | docs/5 §7.4 | 第 6.1 节 |
| `docs/5 appendix D`（`cornering_stiffness_identifier_test.cpp` 文件头） | docs/5 附录 D（自测的描述在 docs/5 附录 D.3） | 第 7.1 节 |
| `docs/5 section 7.1`（该自测的工况） | docs/5 §7.1 | 第 7.1 节（工况的描述），不需要更多 |
| `docs/5, section 9.10`、`docs/5 section 9.10`（`periodic_pso_identifier.hpp` 文件头与 `PeriodicPsoConfig`） | docs/5 §9.10 | 第 5 章；第 6.2 节 |
| `docs/5 section 9.10`（`periodic_pso_identifier_test.cpp` 文件头） | docs/5 §9.10（自测的描述在 docs/5 附录 E.3） | 第 7.1 节 |
| `docs/5 section 9.2`（该自测中独立写出的 (S37b)） | docs/5 §9.2 | 第 2.2 节 |

公式编号（注释中出现的全部编号）：

| 编号 | 本文 | 编号 | 本文 |
|---|---|---|---|
| (S1) | 第 1.2 节 | (S6)、(S37a) | 第 1.3 节 |
| (S12) | 第 1.5 节 | (S13a) | 第 1.4 节 |
| (S13b) | 第 2.1 节 | (S37b) | 第 2.2 节 |
| (S25)、(S26) | 第 2.3 节 | (S22) | 第 4.2 节 |
| (S24) | 第 4.3 节 | (S27)、(S28)、(S29) | 第 4.4 节 |
| (S30) | 第 4.5 节 | (S31) | 第 4.6 节 |
| (S32)、(S33) | 第 4.7 节 | (S33a) | 第 4.8 节 |
| (S34)、(S35)、(S36) | 第 4.9 节 | (S40a) | 第 5.6 节 |
| (S40)、(S40b) | 第 5.7 节 | (B1)–(B5) | 第 5.5 节 |
| (K11)、(K17)、(K18)、(K19)、(K24)–(K27) | 第 2.1 节（docs/1 原文） | `(S13c)`、`(S14)`、`(S37c)` | 不需要：等效轴距（`equivalentWheelbases`、`tractorOnlyEquivalentWheelbase`），供 docs/5 第 9 章的其余部分使用 |
| `(S15)` | 不需要：临界车速公式；第 4.3 节只用到 \(\det A_p\) 的符号（`detail::determinant`） | `(S17)` | 不需要：刚度对坐标的雅可比（`stiffnessJacobian`） |

注释中的范围 `(K17)-(K25)`、`(K17)-(K27)` 还跨过 docs/1 §5.4 的 K20–K23（四状态描述矩阵形式），本文不需要。本文另用了 (S8)（第 1.5 节）、(S21)（第 3.2 节）与 docs/1 的
(K16)（第 2.1 节），代码注释中没有这三个编号。

---

## 附录 B `cornering_stiffness_identifier.hpp`

一批的辨识（第 4 章）、轴荷与模型（第 1.3 节、第 2 章）、轮胎数据先验（第 5.5 节）与 `csi::detail` 的数值工具；与仓库 `standalone/cornering_stiffness_identifier.hpp` 逐字相同。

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

---

## 附录 C `cornering_stiffness_identifier_test.cpp`

自测程序，21 项检查（第 7.1 节）；与仓库 `standalone/cornering_stiffness_identifier_test.cpp` 逐字相同。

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

## 附录 D `periodic_pso_identifier.hpp`

周期批处理（第 5 章），只包含附录 B 的头文件；与仓库 `standalone/periodic_pso_identifier.hpp` 逐字相同。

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

---

## 附录 E `periodic_pso_identifier_test.cpp`

自测程序，46 项检查（第 7.1 节），需要线程库；与仓库 `standalone/periodic_pso_identifier_test.cpp` 逐字相同。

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
