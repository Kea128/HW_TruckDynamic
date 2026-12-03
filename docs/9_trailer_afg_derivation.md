# 半挂车人工流场引导（AFG）代价项：从流场几何到 MPC 二次型的逐步推导

本文给仓库现有的横向 MPC 增加一项**半挂车人工流场引导（Artificial Flow Guidance, AFG）代价**：
在 MPC 的每个预测步，用挂车轴的预测位置查询同一条参考路径生成的流场，惩罚挂车轴速度方向与
流场方向的夹角，以及这个夹角的变化率。后者正是"限制挂车横摆角速度"的数学形式。

两条边界贯穿全文：

1. **AFG 与 MPC 预测模型分离。** MPC 仍用
   [`1_truck_model_key_formula.md`](1_truck_model_key_formula.md) 的六状态误差模型 (K38)，
   矩阵一个都不改；AFG 只向求解器提供"线性化输出 + 权重"。
2. **AFG 只用运动学。** AFG 的输出映射只含几何尺寸、刚体速度传递和铰接点速度约束 (K11)，
   不含质量、惯量和侧偏刚度。

符号沿用 [`1_truck_model_key_formula.md`](1_truck_model_key_formula.md) 与
[`2_truck_model_derivation.md`](2_truck_model_derivation.md)，不改号；新符号在第 2 章一次列全。
全部公式都用独立的数值原型核对过（逐行复刻 `buildDynamicModel`、`buildErrorModel`、
`LateralMpc`），结果见第 12、13 章。最终采用的公式、参数和每周期流程汇总在
[`8_trailer_afg_key_formula.md`](8_trailer_afg_key_formula.md)；本文负责推导、对比与取舍理由。

**阅读路线**

| 想知道 | 看 |
|---|---|
| 最终方案与结论 | 第 0 章；实施细节看 docs/8 |
| 两份资料说了什么、哪里有问题 | 第 1 章 |
| 为什么只用运动学、跟踪点放哪 | 第 3 章 |
| 流场怎么构造、有什么性质、零线怎么取 | 第 4、5 章 |
| 残差、代价与线性化的推导 | 第 6–8 章 |
| 怎么嵌入现有 MPC、饱和守护 | 第 9、10 章 |
| 怎么调参、效果与稳健性 | 第 11、12 章 |

---

## 0. 结论

1. **最终方案。** 跟踪点取挂车轴；每个预测步用 (K11) 从 MPC 预测状态算挂车轴速度方向，与流场方向
   相减得方向残差 \(e_{w,k}\)。代价按物理单位写成
   \[
   J_{\mathrm{AFG}}=\sum_{k=1}^{N}W_v\bigl(Ue_{w,k}\bigr)^2
   +\sum_{k=0}^{N-1}W_a\left(U\frac{e_{w,k+1}-e_{w,k}}{\Delta t}\right)^2 .
   \]
   第一项是挂车轴横向速度误差（m/s）。第二项是横向加速度误差（m/s²），除以 \(U\) 就是"挂车轴速度方向的
   转动角速度（挂车横摆角速度 \(r_2\) 加侧偏角变化率）减去流场转动率"，即限制挂车横摆角速度的那一项
   （7.2 节）。
2. **两个权重分工明确。** \(W_a\)（变化率项）限制挂车横摆角速度，稳态圆周上恒为零，不与牵引车路径项
   冲突；\(W_v\)（方向项）把挂车往路径上拉，在稳态弯道里与牵引车折中。优化后以 \(W_a\) 为主、\(W_v\)
   为辅（11.4 节）。
3. **运动学还是动力学：AFG 用运动学，但速度方向必须带侧偏。** 纯滚动（零侧偏）把挂车轴速度方向
   当成挂车航向 \(\theta_2\)，在 15 m/s 的弯道里差一个挂车轴侧偏角（演示车每 1 m/s² 侧向加速度差
   0.0206 rad），闭环里会把牵引车和挂车一起推向弯道外侧。正确做法是用铰接约束 (K11) 从 MPC
   预测状态取挂车轴横向速度；这仍是运动学关系，不引入任何动力学参数（3.2 节）。
4. **跟踪点取挂车轴，不取尾端。** 论文倒车时取尾端，是因为倒车时尾端是领先点。前进时尾端在
   运动学上就有右半平面零点 \(U/x_T\)；在动力学上连挂车轴本身也是非最小相位，零点为
   \(\pm\sqrt{C_{2r}L_2/(m_2a_2b_2-I_2)}\)，演示车 \(\pm6.79\,\mathrm{rad/s}\)，与车速无关（3.3 节）。
   所以 AFG 只能是带宽受限的软代价，牵引车路径项必须保留。
5. **权重用物理单位。** 以角度为单位的固定权重在 22 m/s 的恢复工况发散；固定 \(W_v,W_a\)、让求解器里的
   角度权重按 \(U^2\) 换算后，10–22 m/s 全部稳定（11.2 节）。
6. **配套修改：转角速率饱和守护。** 现有 `LateralMpc` 先解无约束问题再钳位转角，计划中的转角速率大面积
   饱和时闭环会发散：原基线 MPC 在 20、22 m/s（高于 17.55 m/s 临界车速）以及两种模型失配下的 1 m 初始
   偏差恢复中都会折叠。饱和时把转角速率权重加倍重解，这些工况全部恢复稳定，方向权重加到 \(3\times10^4\)
   也不再发散；反过来"饱和时降低 AFG 权重"会在高速下让闭环折叠（11.3 节）。
7. **效果**（平衡预设 \(W_v=0.444\)、\(W_a=4.44\)，对比"基线 + 守护"）。恢复工况挂车横摆角速度峰值在
   10、15、20、22 m/s 分别降低 13%、18%、27%、29%，挂车质量 ×1.5、牵引车后轴刚度 ×0.8 两种失配下
   （18 m/s）降低 27%、25%；变道时整车最大横向偏差在 15 m/s 由 0.167 m 降到 0.087 m，20 m/s 由 0.482 m
   降到 0.233 m；弯道牵引车偏差 +0.016→+0.012 m。代价是牵引车回正变慢，恢复工况横向误差 RMS 增加
   6%–25%（第 12 章）。
8. **流场。** 论文外部流在直线上恰好给出期望横向速度 \(-\operatorname{sgn}(S)\sqrt{2a_w|S|}\)，
   即以恒定横向减速度 \(a_w\) 收敛；在弯道上与该律只差因子 \(\vartheta\cos^3\vartheta/\sin\vartheta\)。
   边界层内是时间常数 \(\tau_b=\sqrt{S_{y0}/(2a_w)}\) 的一阶收敛，与车速无关；沿流线运动时，
   流场额外要求的转动角速度不超过 \(2a_w/U\)（第 4 章）。
9. **稳态冲突。** 挂车轴稳态偏移为 \(S_{ss}=\kappa(c_{\mathrm{off}}-K_{ot}U^2)\)，演示车
   \(c_{\mathrm{off}}=27.6\,\mathrm{m^2}\)、\(K_{ot}=0.233\,\mathrm{s^2}\)：低于 10.9 m/s 内切，
   高于则外甩。变化率项在稳态圆周上恒为零，没有冲突；方向项的零线默认取路径本身，另两种取法的
    代价见第 5 章。优化后方向项权重小，弯道里牵引车偏差约 1 cm，与不加 AFG 时相当。
10. **求解器落地。** 方向项是时变秩一状态代价，变化率项是带状态–输入交叉项的输出变化率代价；
    两者都能在现有动态规划递推里精确加入（第 9 章），与稠密最小二乘解对比误差
    \(3.5\times10^{-16}\)。线性化点取上一周期预测平移一步，每周期一次即可。
11. **网页方案的问题。** 稳态铰接角公式多减了一个牵引车 Ackermann 转角（\(R=50\,\mathrm m\) 时差
    0.080 rad，即 57%）；挂车偏差由铰接角误差映射，并不是在预测位置查流场；尾部速度用铰接角速度
    代替挂车横摆角速度，又把车体系角度和全局流场角直接相减；流场角符号使流场背离路径。
    单一路径、预测步查询、软代价、与模型分离这几条思路是对的，本文保留（1.2 节）。
12. **论文式 (4) 的系数**按其文字定义推导应为 \(L_2/x_T\)，原文写作 \(x_T/L_2\)，疑似笔误（1.1.4 节）。
    本方案不依赖该式。

---

## 1. 两份资料的分析

### 1.1 论文：Model-Free Automated Reversing of Articulated Heavy Goods Vehicles

Rahman、Gordon、Henderson、Gao、Coleman、Kerr，AVEC 2024 论文集第 116–122 页 [1]。本地
[`books/Model-Free Automated Reversing of Articulated Heavy Goods Vehicles.pdf`](books/Model-Free%20Automated%20Reversing%20of%20Articulated%20Heavy%20Goods%20Vehicles.pdf)
实际是整本 AVEC 2024 论文集（1016 页），该文在 PDF 第 138–144 页。

#### 1.1.1 问题与结果

- 牵引车—半挂车**倒车**路径跟踪，TruckMaker 仿真，6×4 牵引车加三轴半挂车，纵速恒为 −1 m/s。
- 450° 环岛（半径 20 m）：尾端最大偏移 10 cm，出环岛曲率突变处出现；余弦变道 20 m（等效半径 250 m）：
  最大偏移 1 cm；铰接角最大分别为 21.2° 和 1.7°。
- 只有两个整定参数：流场加速度 \(a=0.2\,\mathrm{m/s^2}\)，边界层半宽 \(S_{y0}=0.05\,\mathrm m\)。

#### 1.1.2 流场：论文式 (1)–(3)

\(R\) 为车上跟踪点，\(Q\) 为路径上离 \(R\) 最近的点，\(P\) 为 \(Q\) 沿路径前方距离 \(L\) 的预瞄点；
\(\hat t_1,\hat t_2\) 为 \(Q,P\) 处切向，\(\hat t_3\) 是由 \(R\) 指向 \(P\) 的单位向量，\(2\theta\) 为
\(\hat t_1\) 与 \(\hat t_2\) 的夹角，\(S_y\) 为 \(R\) 到 \(Q\) 的横向距离：

\[
w=\begin{cases}
\hat t_3+\dfrac{\hat t_1-\hat t_2}{2\cos\theta}, & |S_y|\ge S_{y0},\\[2mm]
[\cos\Gamma\ \ \sin\Gamma]^T, & \text{否则},
\end{cases}
\qquad
\Gamma=\Gamma_0+\frac{|S_y|}{S_{y0}}\Gamma_b,
\qquad
L=\bar v\sqrt{\frac{|S_y|}{2a}} .
\]

要点：

- 流场是空间向量场：每个位置都有期望速度方向，不需要时间参数化的目标轨迹，也不需要挂车目标位姿。
- \(\hat t_3\) 指向预瞄点（与纯跟踪相似）；\((\hat t_1-\hat t_2)/(2\cos\theta)\) 抵消弦线在弯道上的切入
  偏差，4.3 节证明：圆弧路径上跟踪点落在路径上时，\(w\) 恰与切向平行。
- 边界层内流场角在路径切向角 \(\Gamma_0\) 与边界处外流角之间线性插值，消除路径附近的抖振；
  论文称 \(\Gamma_b\) 取恒定幅值时，在局部跟踪误差有界的前提下全局收敛。
- 预瞄距离随偏差开方增长、随车速线性增长，4.4 节证明这等价于"以恒定横向减速度 \(a\) 收敛"。

#### 1.1.3 控制结构：论文式 (4)–(6)

- 跟踪点取半挂车尾端；倒车时尾端是领先点。
- 低速假设：半挂车第 2 轴（三轴组的等效轴）零侧偏；车体中心线上各点速度的纵向分量相等，
  归一化为 1。
- 由尾端期望方向 \(\hat w_T\) 和挂车轴速度方向 \(\hat v_z=[\cos\psi_2\ \sin\psi_2]^T\) 插值得铰接点期望速度
  \(V_H^d\)（论文式 4）。其方向角论文记作 \(\phi\)，与本文铰接角无关，下文改记 \(\psi_H^d\)。
- 牵引车横摆角速度参考 \(r_1^{ref}=-K(\psi_1-\psi_H^d)+r_2^{ref}\)，\(K=10\)，
  \(r_2^{ref}=V_T/x_T\)（论文式 5）；再由 Ackermann 关系 \(r_1^{ref}=U_1\tan\delta/L_1\) 求转角
  （论文式 6），转角限幅 \(\pm\pi/4\)。
- 论文自述变速也适用，但前提是"轮胎侧偏角保持很小"。

#### 1.1.4 论文式 (4) 的系数核对

论文定义：\(x_T\) 是挂车第 2 轴到跟踪点的距离，\(L_2\) 是挂车轴距。按这两个定义推导铰接点速度。

在挂车坐标系中取中心线坐标 \(\xi\)，原点在挂车轴，向前为正。刚体速度场为

\[
\boldsymbol v(\xi)=\boldsymbol v(0)+r_2\,\xi\,\boldsymbol e_{y2}.
\]

挂车轴零侧偏，\(\boldsymbol v(0)=u\,\boldsymbol e_{x2}\)。按论文把纵向分量归一化为 1：

\[
\hat{\boldsymbol v}(\xi)=\boldsymbol e_{x2}+\frac{r_2\xi}{u}\boldsymbol e_{y2},
\]

它是 \(\xi\) 的仿射函数。跟踪点在 \(\xi_T=-x_T\)，铰接点在 \(\xi_H=L_2\)，于是

\[
\hat{\boldsymbol v}(\xi_H)
=\hat{\boldsymbol v}(0)+\frac{\xi_H}{\xi_T}\bigl(\hat{\boldsymbol v}(\xi_T)-\hat{\boldsymbol v}(0)\bigr)
=-\frac{L_2}{x_T}\hat w_T+\Bigl(1+\frac{L_2}{x_T}\Bigr)\hat v_z .
\tag{A1}
\]

论文式 (4) 为 \(-\frac{x_T}{L_2}\hat w_T+\bigl(1+\frac{x_T}{L_2}\bigr)\hat v_z\)，比值颠倒。论文自己的
\(r_2^{ref}=V_T/x_T\) 以 \(x_T\) 为力臂，与 (A1) 一致：尾端横向速度为 \(-r_2x_T\)，铰接点横向速度为
\(r_2L_2=-(L_2/x_T)\cdot(-r_2x_T)\)。因此原式疑似笔误。本方案用 MPC 代替该下层控制器，不依赖此式。

#### 1.1.5 对本需求的启示

可以直接继承的：流场构造、边界层、"查询当前位置的流场方向"三件事。

不能照搬的：

1. 论文是 1 m/s 倒车、零侧偏；本仓库是 15 m/s 前进，挂车轴侧偏角是度级（3.2 节）。
2. 论文的下层控制器（式 4–6）是运动学逆解；本方案由 MPC 的预测模型承担这部分，AFG 只提供代价。
3. 尾端跟踪点在前进时非最小相位（3.3 节）。

#### 1.1.6 同书中相关的三篇

- Kim 与 Yim [2]（第 171–177 页）：带铰接点偏置的牵引车—挂车运动学模型，NMPC 规划加 LQR 跟踪，
  误差状态取横向偏差、挂车航向误差和铰接角误差。说明低速时运动学模型足够。
- Mihályi 与 Takács [3]（第 686–692 页）：单轨运动学加转向系统动力学，0.5 s 时延下的倒车路径跟踪，
  跟踪点为挂车轴中心；前馈转角与参考铰接角 \(\phi^\star(\kappa)\) 取运动学稳态解，并指出
  "稳态解也可以直接由几何关系得到"。本文 5.2 节给出这个几何稳态解的精确形式。
- Ge 等 [4]（第 707–713 页）：用铰接角对行驶距离的梯度讨论长编组倒车的可控铰接角范围。

### 1.2 网页方案：AFG 流场控制 + MPC 铰接车挂车稳定性方案

来源 [5]，为多轮对话整理稿。

#### 1.2.1 要点

- 用流场代替显式目标轨迹；同一流场可选不同跟踪点，建议取挂车尾部以抑制横向放大（RWA）。
- 迁移到 MPC：不求挂车目标位姿，只在每个预测步用挂车后轴（或尾部）预测位置查询流场，构造夹角惩罚。
- 五步伪代码：稳态铰接角 \(\gamma_{ss}\) → 挂车后轴偏差 → 流场方向 → 尾部速度方向 → 夹角惩罚。
- 安全兜底：横摆角速度、铰接角速率、侧向加速度作为硬约束。

#### 1.2.2 逐条核对

**(a) 流场角符号。** 网页取 \(\theta=\theta_{\max}\operatorname{sat}(|S_y|/b)\operatorname{sgn}(S_y)\)、
\(w=\cos\theta\,\hat t+\sin\theta\,\hat n\)。若 \(S_y\) 是跟踪点相对路径的左向偏差、\(\hat n\) 是左法向，
则 \(S_y>0\) 时 \(\theta>0\)，流场指向左，即背离路径；应为 \(\theta=-\theta_{\max}\operatorname{sat}(S_y/b)\)。
此外这是"恒定接近角"律：横向接近速度 \(U\sin\theta_{\max}\) 随车速增大，而论文律的横向接近速度
\(\sqrt{2a|S_y|}\) 与车速无关（4.4 节）。

**(b) 稳态铰接角公式。** 网页取
\(\gamma_{ss}=\operatorname{atan2}(L_{\mathrm{trailer}},\sqrt{R^2-L_{\mathrm{trailer}}^2})-\operatorname{atan2}(L_{\mathrm{tractor}},R)\)。
第二项 \(\arctan(L_1/R)\) 是牵引车的 Ackermann 转角，不属于铰接角。精确的运动学稳态值见 (A47)：
\(\phi_{ss}=\arctan(L_2/R_2)-\arctan((b_1-d_1)/R_1)\)，铰接点在牵引车后轴（\(d_1=b_1\)，本仓库默认）
时第二项为零。演示车 \(R=50\,\mathrm m\)：精确值 0.1406 rad，网页 0.0606 rad，差 −0.080 rad（−57%）。
伪代码还把 `curvature_at()` 的返回值当半径使用（量纲错），直线上 \(R\to\infty\) 也要特判；
改用曲率形式就没有这两个问题。

**(c) 挂车偏差不是查询结果。** `y_trailer_rear = L_trailer * sin(γ - γ_ss)` 只由铰接角误差构造，
完全不含牵引车横向误差 \(e_y\) 和航向误差 \(e_\psi\)：整车平移偏出 1 m 时它仍为零。所以它不是
"在挂车后轴预测位置查询流场"。AFG 的 \(S_y\) 必须是跟踪点到路径的真实带符号距离（第 6 章）。

**(d) 尾部速度。** `v_tail_y = v*sin(γ) - L*γ̇` 用铰接角速度 \(\dot\gamma\) 代替了挂车横摆角速度
\(r_2=r_1-\dot\phi\)。按零侧偏运动学，挂车轴的横向速度恒为零，轴后 \(x_T\) 处的横向速度是
\(-x_Tr_2\)（式 (A65)）。另外 `psi_v_tail` 是挂车系角度，`psi_flow` 是全局角，二者直接相减缺了 \(\theta_2\)。

**(e) 跟踪点。** 前进时尾部是非最小相位点：运动学零点为 \(U/x_T\)；动力学零点见 3.3 节，
\(x_T=3\,\mathrm m\)、15 m/s 时为 \(+2.47\,\mathrm{rad/s}\)。把它当主要跟踪目标会激发不稳定零动态。

**(f) "硬约束兜底"并不存在。** 现有 `LateralMpc` 没有状态约束，转角幅值和速率是解完无约束问题后
钳位的。11.3 节表明 AFG 权重过大时，这种钳位恰恰是发散来源。

**(g) 内切与路径冲突。** 网页称挂车内切由稳态铰接角显式编码，不与牵引车争抢路径。思路对，但稳态
偏移本身随车速变号（5.3 节：演示车 10.9 m/s 以上外甩），只按运动学编码时，15 m/s 的目标方向是错的
（5.5 节闭环数据）。

**保留的正确思路：** 单一参考路径；在预测步查询流场；夹角作为软代价；AFG 与 MPC 模型分离。

---

## 2. 坐标、符号与假设

### 2.1 沿用的符号

全局坐标 \(X,Y\)，航向逆时针为正；车体单位向量 \(\boldsymbol e_{x1},\boldsymbol e_{y1},\boldsymbol e_{x2},\boldsymbol e_{y2}\)
见 (D1)–(D4)，求导规则见 (D6)；\(\phi=\theta_1-\theta_2\)，\(r_1=\dot\theta_1\)，\(r_2=\dot\theta_2\)；
几何 \(a_1,b_1,d_1,a_2,b_2\)，\(L_1=a_1+b_1\)，\(L_2=a_2+b_2\)；名义纵速 \(U\)；
半挂车作用于牵引车的铰接力横向分量 \(F_{h,y1}\)（牵引车系，向左为正）；
MPC 状态 \(\boldsymbol x_c=[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi,\ \phi,\ \dot\phi]^T\)，见 (K35)。

由 (D117)、(D120)、(D122)，三个物理速度用 MPC 状态表示为

\[
\boxed{
v_{y1}=\dot e_y-Ue_\psi,\qquad
r_1=\dot e_\psi+U\rho,\qquad
r_2=\dot e_\psi+U\rho-\dot\phi .
}
\tag{A2}
\]

### 2.2 参考路径

弧长 \(s\)；路径点 \(\boldsymbol p(s)\)，切向角 \(\theta_p(s)\)，曲率 \(\kappa(s)=d\theta_p/ds\)，
曲率导数 \(\kappa'(s)=d\kappa/ds\)（即 `ReferencePathPoint::curvatureDerivative`）。单位切向与左法向

\[
\boldsymbol t(s)=\begin{bmatrix}\cos\theta_p\\ \sin\theta_p\end{bmatrix},\qquad
\boldsymbol n(s)=\begin{bmatrix}-\sin\theta_p\\ \cos\theta_p\end{bmatrix}.
\]

Frenet–Serret 关系：

\[
\frac{d\boldsymbol p}{ds}=\boldsymbol t,\qquad
\frac{d\boldsymbol t}{ds}=\kappa\boldsymbol n,\qquad
\frac{d\boldsymbol n}{ds}=-\kappa\boldsymbol t .
\tag{A3}
\]

### 2.3 MPC 预测步

第 \(k\) 步的参考点弧长 \(s_k=s_0+kU\Delta t\)（\(k=0,\dots,N\)），与 `DemoSession::step` 的曲率预瞄一致；
记 \(\rho_k=\kappa(s_k)\)，\(\theta_{\mathrm{ref},k}=\theta_p(s_k)\)，\(\boldsymbol p_{\mathrm{ref},k}=\boldsymbol p(s_k)\)，
\(\boldsymbol t_{\mathrm{ref},k},\boldsymbol n_{\mathrm{ref},k}\) 同理。\(\boldsymbol x_{c,k}\) 是相对该参考点的误差状态，
下文在不引起混淆时简记为 \(\boldsymbol x\)。

### 2.4 新符号

| 符号 | 含义 | 单位 |
|---|---|---|
| \(T\) | 挂车上的 AFG 跟踪点，位于挂车轴 \(R_2\) 后方 \(x_T\)；默认 \(x_T=0\)，即 \(T=R_2\) | — |
| \(\ell_T=L_2+x_T\) | 铰接点到跟踪点的距离 | m |
| \(Q,\ s_Q\) | 路径上离 \(T\) 最近的点及其弧长 | —, m |
| \(\theta_Q,\ \kappa_Q,\ \kappa'_Q\) | \(Q\) 处切向角、曲率、曲率导数 | rad, m⁻¹, m⁻² |
| \(\boldsymbol t_Q,\ \boldsymbol n_Q\) | \(Q\) 处单位切向、左法向 | — |
| \(S_y\) | \(T\) 相对路径的带符号横向距离，左正 | m |
| \(D_Q=1-\kappa_QS_y\) | 投影的度量因子 | — |
| \(\Delta_r,\Delta_1,\Delta_2\) | \(\theta_{\mathrm{ref},k}-\theta_Q\)，\(\theta_1-\theta_Q\)，\(\theta_2-\theta_Q\) | rad |
| \(S_{\mathrm{ref}}(s),\ \theta_g(s)\) | 流场零线（引导线）相对路径的偏移及其切向角，第 5 章 | m, rad |
| \(\tilde S_y=S_y-S_{\mathrm{ref}}(s_Q)\) | 相对引导线的横向距离 | m |
| \(a_w\) | 流场加速度（论文的 \(a\)） | m/s² |
| \(S_{y0}\) | 边界层半宽 | m |
| \(\bar v\) | 流场使用的车速，取 \(\bar v=U\) | m/s |
| \(\Gamma(\tilde S)\) | 相对引导线切向的流场角 | rad |
| \(\Gamma_b,\ \tau_b\) | 边界处流场角，边界层时间常数 | rad, s |
| \(\psi_w\) | 流场方向（全局角） | rad |
| \(v_{T,y2}\) | \(T\) 的速度在挂车左向的分量 | m/s |
| \(\beta_T,\ \chi_T\) | \(T\) 的速度相对挂车纵轴的夹角，及速度方向全局角 | rad |
| \(\omega_w\) | 流场转动率 | rad/s |
| \(e_w,\ e_\omega\) | 方向残差、方向变化率残差 | rad, rad/s |
| \(e_r\) | 纯运动学横摆角速度残差（备选） | rad/s |
| \(w_e,\ w_d\) | 方向项、变化率项权重（求解器内部的角度单位） | rad⁻², s²·rad⁻² |
| \(\varepsilon_v,\ \varepsilon_a\) | 物理单位残差 \(Ue_w\)、\(Ue_\omega\)，(A81a) | m/s, m/s² |
| \(W_v,\ W_a\) | 物理单位权重，\(w_e=W_vU^2\)、\(w_d=W_aU^2\) | s²/m², s⁴/m² |
| \(\mu,\ \sigma\) | 饱和守护的转角速率权重倍数、计划饱和比例，9.6 节 | — |
| \(c_{\mathrm{off}},\ K_{ot}\) | 稳态偏移的运动学系数与高速系数 | m², s² |

与论文符号的对应：论文 \(R\)→本文 \(T\)；\(L\)→\(\ell_P\)（预瞄距离）；\(a\)→\(a_w\)；
\(\theta\)（半夹角）→\(\vartheta\)；\(\psi_1,\psi_2\)→\(\theta_1,\theta_2\)；论文的 \(\phi\)→\(\psi_H^d\)。

角度残差一律取 \(\operatorname{wrap}(\cdot)\in(-\pi,\pi]\)。

### 2.5 假设

1. 前进行驶，\(U>0\)，与线性轮胎模型的适用范围一致。
2. 一阶纵向匹配 \(e_x=0\)，即 \(\boldsymbol p_{O_1}=\boldsymbol p_{\mathrm{ref}}+e_y\boldsymbol n_{\mathrm{ref}}\)，与 MPC 模型
   本身一致（(K0) 与 docs/1 第 1.4.1 节）。
3. 跟踪点在路径曲率半径以内且投影唯一：\(D_Q=1-\kappa_QS_y>0\)。
4. 路径 \(C^2\)（\(\kappa'\) 存在）。
5. 第 6–8 章的"精确"指几何与三角函数不做近似；速度只到 MPC 模型的一阶：\(T\) 的纵向速度分量取
   \(U\)，横向分量用 (K11)。

---

## 3. 运动学还是动力学

### 3.1 AFG 需要哪些量

| 量 | 由什么决定 | 模型 |
|---|---|---|
| 跟踪点位置 \(\boldsymbol p_T\) | \(e_y,e_\psi,\phi\) 与几何尺寸 | 纯几何，精确 |
| 挂车航向 \(\theta_2\) | \(e_\psi,\phi\) | 纯几何，精确 |
| 流场方向 \(\psi_w\) | \(\boldsymbol p_T\) 与路径 | 纯几何 |
| 挂车横摆角速度 \(r_2\) | \(\dot e_\psi,\dot\phi\) | 运动学恒等式 (A2) |
| 跟踪点速度方向 \(\chi_T\) | 速度 | 刚体运动学加零侧偏，**或**加铰接约束 |

唯一需要选择的是最后一行：速度方向。

### 3.2 挂车轴速度方向：零侧偏不够

挂车轴中心 \(R_2\) 的速度在挂车系中写成

\[
\boldsymbol v_{R_2}=U_2\boldsymbol e_{x2}+v_{y,R2}\boldsymbol e_{y2},
\tag{A4}
\]

它相对挂车纵轴的夹角为

\[
\beta_{R2}=\operatorname{atan2}(v_{y,R2},\,U_2).
\tag{A5}
\]

**零侧偏（纯滚动运动学）**：\(v_{y,R2}=0\)，速度方向就是 \(\theta_2\)。

**带侧偏**：由 (K11) \(v_{y2}=v_{y1}-d_1r_1-a_2r_2+U\phi\)，挂车轴在挂车质心后方 \(b_2\)，故

\[
\boxed{
v_{y,R2}=v_{y2}-b_2r_2=v_{y1}-d_1r_1-L_2r_2+U\phi=-U\alpha_{2r}.
}
\tag{A6}
\]

最后一个等号来自 (K7) 的 \(\alpha_{2r}=-(v_{y2}-b_2r_2)/U\)。(A6) 只用了铰接点速度相容（几何），
不含质量、惯量和刚度。

**偏差有多大。** 在 (K8) 的半挂车两式中令 \(\dot v_{y2}=\dot r_2=0\)，记稳态侧向加速度 \(a_y=Ur\)：

\[
m_2a_y=F_{2r}-F_{h,y1},\qquad 0=-b_2F_{2r}-a_2F_{h,y1}.
\]

第二式给 \(F_{h,y1}=-(b_2/a_2)F_{2r}\)，代入第一式得 \(m_2a_y=F_{2r}(1+b_2/a_2)=F_{2r}L_2/a_2\)，所以

\[
\boxed{
\alpha_{2r}=\frac{F_{2r}}{C_{2r}}=\frac{m_2a_2}{L_2C_{2r}}\,a_y .
}
\tag{A7}
\]

演示车 \(m_2a_2/(L_2C_{2r})=18000\times4/(7\times5\times10^5)=0.0206\,\mathrm{rad/(m/s^2)}\)。
\(a_y=2.25\,\mathrm{m/s^2}\)（15 m/s 过半径 100 m 弯道）时 \(\alpha_{2r}=0.046\,\mathrm{rad}\)（2.65°）。
作为对照，15 m/s 时挂车偏离路径 1 m 对应的流场角只有 \(\arctan(\sqrt{0.4}/15)=0.042\,\mathrm{rad}\)
（式 (A30)）。也就是说，零侧偏模式在弯道里"看到"一个与 1 m 偏差同量级的假误差。

**闭环证据**（12 章的弯道工况，\(w_e=1000\)，弧段平均值）：

| 速度方向模式 | 牵引车 \(e_y\) | 挂车轴偏移 |
|---|---|---|
| 无 AFG | +0.016 m | −0.231 m |
| 零侧偏 | **−0.070 m** | **−0.316 m** |
| 带侧偏 (A6) | +0.100 m | −0.147 m |

零侧偏把两车都推向外侧，比不加 AFG 更差；带侧偏才把挂车往路径方向拉。

**结论：** 速度方向用 (A6) 从 MPC 预测状态计算。AFG 本身仍只用运动学关系；动力学只通过
现有 MPC 给出的预测状态进入。零侧偏模式只用于低速，或 \(v_{y1}\) 不可信的场合。

### 3.3 跟踪点位置：零动态分析

本节回答"跟踪点放在哪里"。方法是求"跟踪点横向位置恒为零"时剩下的内部动态（零动态），
它的不稳定特征值就是从转角到该输出的右半平面零点。

#### 3.3.1 运动学零动态

直线路径、小角度。挂车轴的横向位置 \(Y_{R2}\) 满足零侧偏条件 \(\dot Y_{R2}=U\theta_2\)。
挂车轴后方 \(x_T\) 处的点：

\[
Y_T=Y_{R2}-x_T\theta_2,
\tag{A8}
\]

\[
\dot Y_T=U\theta_2-x_Tr_2 .
\tag{A9}
\]

令 \(Y_T\equiv0\)，则 \(\dot Y_T\equiv0\)，由 (A9) 得 \(x_T\dot\theta_2=U\theta_2\)：

\[
\theta_2(t)=\theta_2(0)\,e^{(U/x_T)t}.
\tag{A10}
\]

- 前进（\(U>0\)）且 \(x_T>0\)：零动态不稳定，右半平面零点 \(U/x_T\)。
- 倒车（\(U<0\)）：同一点变成稳定。论文在倒车时选尾端正是这个原因。
- \(x_T=0\)：\(Y_{R2}\equiv0\Rightarrow\theta_2\equiv0\Rightarrow r_2=0\)，由 (D27) 得
  \(U_1\sin\phi+(b_1-d_1)r_1\cos\phi=0\)。\(d_1=b_1\) 时 \(\phi=0\)，没有零动态；
  \(d_1<b_1\) 时 \(\dot\phi=r_1-r_2=-U_1\tan\phi/(b_1-d_1)\)，稳定；\(d_1>b_1\) 时不稳定。

所以在运动学层面，前进时挂车轴是合适的跟踪点（\(d_1\le b_1\)）。

#### 3.3.2 动力学零动态

用 (K8)，直线路径。设跟踪点在挂车质心后方 \(b_2+x_T\) 处。记挂车质心惯性侧向加速度
\(a_2^\star=\dot v_{y2}+Ur_2\)，跟踪点的惯性侧向加速度为

\[
a_T=a_2^\star-(b_2+x_T)\dot r_2 .
\tag{A11}
\]

**挂车块。** 令 \(Y_T\equiv0\)，则 \(a_T=0\)，即 \(a_2^\star=(b_2+x_T)\dot r_2\)。由 (K8) 的挂车偏航方程
\(I_2\dot r_2=-b_2F_{2r}-a_2F_{h,y1}\) 解出

\[
F_{h,y1}=-\frac{I_2\dot r_2+b_2F_{2r}}{a_2}.
\tag{A12}
\]

代入挂车横向方程 \(m_2a_2^\star=F_{2r}-F_{h,y1}\) 并乘以 \(a_2\)：

\[
m_2a_2(b_2+x_T)\dot r_2=a_2F_{2r}+I_2\dot r_2+b_2F_{2r}
\;\Longrightarrow\;
\bigl(m_2a_2(b_2+x_T)-I_2\bigr)\dot r_2=L_2F_{2r}.
\tag{A13}
\]

侧偏角：\(\dot Y_T=U\theta_2+v_{T,y2}=0\) 给 \(v_{T,y2}=-U\theta_2\)；挂车轴在 \(T\) 前方 \(x_T\)，
\(v_{y,R2}=v_{T,y2}+x_Tr_2\)，于是

\[
\alpha_{2r}=-\frac{v_{y,R2}}U=\theta_2-\frac{x_T}{U}\dot\theta_2 .
\tag{A14}
\]

把 \(F_{2r}=C_{2r}\alpha_{2r}\) 与 \(r_2=\dot\theta_2\) 代入 (A13)：

\[
\boxed{
\bigl(m_2a_2(b_2+x_T)-I_2\bigr)\ddot\theta_2
+\frac{x_TL_2C_{2r}}{U}\dot\theta_2
-L_2C_{2r}\theta_2=0 .
}
\tag{A15}
\]

(A15) 的特征根就是挂车块的两个零点。三个特例：

- \(x_T=0\)（挂车轴）：
  \[
  \boxed{
  s=\pm\sqrt{\frac{C_{2r}L_2}{m_2a_2b_2-I_2}}
  =\pm\sqrt{\frac{C_{2r}L_2}{m_2(a_2b_2-k_2^2)}},\qquad k_2^2=\frac{I_2}{m_2}.
  }
  \tag{A16}
  \]
  与车速无关。\(a_2b_2>k_2^2\) 时是一对实根，必有一个在右半平面；\(a_2b_2<k_2^2\) 时是一对
  纯虚根（无阻尼零动态），同样不利于强跟踪。演示车 \(k_2^2=7.78<a_2b_2=12\)，
  \(s=\pm6.79\,\mathrm{rad/s}\)。
- \(C_{2r}\to\infty\)（运动学极限）：(A15) 除以 \(L_2C_{2r}\) 后只剩 \((x_T/U)s-1=0\)，\(s=U/x_T\)，
  回到 (A10)。
- 最小相位的条件是 \(m_2a_2(b_2+x_T)<I_2\)，即 \(b_2+x_T<k_2^2/a_2\)：跟踪点必须在挂车相对铰接点的
  **撞击中心**（center of percussion）之前。演示车撞击中心在质心后 1.94 m，即挂车轴前 1.06 m。
  例如挂车质心（\(x_T=-b_2\)）在 15 m/s 时 (A15) 化为 \(s^2+5s+25=0\)，零点 \(-2.5\pm4.33j\)。

物理含义：铰接力作用在挂车前端，撞击中心之后的点受力初期向反方向运动，这就是非最小相位。

**牵引车块**（\(d_1=b_1\)，本仓库默认）。挂车块的解确定了铰接点（即牵引车后轴）的横向运动 \(Y_h\)
与铰接力 \(F_{h,y1}\)。(K8) 的牵引车两式为 \(m_1a_1^\star=F_{1f}+F_{1r}+F_{h,y1}\)、
\(I_1\dot r_1=a_1F_{1f}-b_1(F_{1r}+F_{h,y1})\)，其中 \(a_1^\star=\dot v_{y1}+Ur_1\)。前轴力 \(F_{1f}\) 是输入，
从偏航方程解出 \(a_1F_{1f}=I_1\dot r_1+b_1(F_{1r}+F_{h,y1})\)，横向方程乘 \(a_1\) 后代入：

\[
m_1a_1a_1^\star=I_1\dot r_1+L_1(F_{1r}+F_{h,y1}).
\]

后轴惯性侧向加速度 \(\ddot Y_h=a_1^\star-b_1\dot r_1\)；后轴全局横向速度 \(\dot Y_h=U\theta_1+(v_{y1}-b_1r_1)\)，
故后轴侧偏角 \(\alpha_{1r}=-(v_{y1}-b_1r_1)/U=\theta_1-\dot Y_h/U\)。代入得

\[
(m_1a_1b_1-I_1)\ddot\theta_1-C_{1r}L_1\theta_1
=L_1F_{h,y1}-\frac{C_{1r}L_1}{U}\dot Y_h-m_1a_1\ddot Y_h .
\tag{A17}
\]

右端只依赖挂车块（\(Y_h=\ell_T\theta_2\)，\(F_{h,y1}\) 由 (A12) 给出），所以零动态是块三角的，特征值是
两块的并集。牵引车块贡献

\[
\boxed{
s=\pm\sqrt{\frac{C_{1r}L_1}{m_1a_1b_1-I_1}}.
}
\tag{A18}
\]

演示车 \(k_1^2=3.125<a_1b_1=3.75\)，\(s=\pm15.49\,\mathrm{rad/s}\)。这对零点对挂车上任何点都存在
（铰接点在牵引车相对前轴的撞击中心之后），牵引车质心输出则没有。\(d_1\ne b_1\) 时挂车块不变，
牵引车块需数值求解。

六状态模型、相对阶 2，共 4 个零点：(A16) 与 (A18) 各两个，正好凑齐。

**数值核对**（Rosenbrock 系统矩阵广义特征值，15 m/s）：

| 输出 | 零点 [rad/s] |
|---|---|
| 牵引车质心 \(e_y\) | \(-1.59\pm2.18j\)，\(-1.57\pm3.69j\)，全在左半平面 |
| 铰接点 | \(\pm15.49\)，\(-1.91\pm2.13j\) |
| 挂车质心 | \(\pm15.49\)，\(-2.50\pm4.33j\) |
| 挂车轴 \(x_T=0\) | \(\pm6.79\)，\(\pm15.49\)（3–17 m/s 完全不变） |
| 尾端 \(x_T=1\,\mathrm m\) | \(+4.14\)，\(-5.71\)，\(\pm15.49\) |
| 尾端 \(x_T=3\,\mathrm m\) | \(+2.47\)，\(-4.86\)，\(\pm15.49\)（3 m/s 时右零点 \(+0.93\)） |

把 \(C_{2r}\) 加倍，挂车轴零点变为 \(\pm9.60=6.79\sqrt2\)；\(I_2\) 加倍（\(k_2^2>a_2b_2\)）变为
\(\pm7.40j\)；\(I_1\) 加倍变为 \(\pm7.75j\)。全部与 (A16)、(A18) 一致；\(x_T=1,3\) 的数值也与 (A15)
的根一致。

#### 3.3.3 结论

1. 前进行驶取挂车轴（\(x_T=0\)）：它最慢的右半平面零点是 6.79 rad/s，而尾端 \(x_T=3\,\mathrm m\)
   是 2.47 rad/s。
2. 但挂车轴本身也是非最小相位。AFG 只能是软代价，流场带宽 \(1/\tau_b\) 要远低于该零点；
   推荐参数下 \(1/\tau_b=1.15\,\mathrm{rad/s}\)（4.7 节）。
3. 牵引车路径项（最小相位输出）必须保留在代价里。
4. 零点限制了"强推挂车"能达到的效果，强推只会要求更大、更快的转角，这正是 11.3 节限幅发散的根源。

### 3.4 小结

| 部分 | 采用 | 理由 |
|---|---|---|
| 位置、航向、流场 | 精确几何 | 与模型无关 |
| 速度方向 | 刚体运动学加铰接约束 (A6) | 零侧偏在 15 m/s 弯道有度级偏差 |
| 预测 | 现有 MPC 模型 (K38) | 不改；AFG 只读它的预测状态 |
| 权重上限与跟踪点 | 由动力学零点 (A15)–(A18) 决定 | 运动学模型看不到惯性零点 |

---

## 4. 流场的精确定义与局部角度律

### 4.1 投影与 Frenet 量

最近点 \(Q\) 由正交条件定义：

\[
\boldsymbol t(s_Q)^T\bigl(\boldsymbol p_T-\boldsymbol p(s_Q)\bigr)=0 .
\tag{A19}
\]

带符号横向距离：

\[
S_y=\boldsymbol n(s_Q)^T\bigl(\boldsymbol p_T-\boldsymbol p(s_Q)\bigr).
\tag{A20}
\]

由 (A19)、(A20)，\(\boldsymbol p_T-\boldsymbol p(s_Q)\) 只有法向分量：

\[
\boldsymbol p_T=\boldsymbol p(s_Q)+S_y\,\boldsymbol n(s_Q).
\tag{A21}
\]

对 (A21) 取全微分，用 (A3)：

\[
d\boldsymbol p_T=\boldsymbol t_Q\,ds_Q+dS_y\,\boldsymbol n_Q+S_y(-\kappa_Q\boldsymbol t_Q)\,ds_Q
=D_Q\,\boldsymbol t_Q\,ds_Q+\boldsymbol n_Q\,dS_y .
\tag{A22}
\]

分别左乘 \(\boldsymbol n_Q^T\) 与 \(\boldsymbol t_Q^T\)（\(\boldsymbol t_Q^T\boldsymbol n_Q=0\)）：

\[
\boxed{
dS_y=\boldsymbol n_Q^Td\boldsymbol p_T,\qquad
ds_Q=\frac{\boldsymbol t_Q^Td\boldsymbol p_T}{D_Q},\qquad
d\theta_Q=\kappa_Q\,ds_Q .
}
\tag{A23}
\]

对时间：

\[
\boxed{
\dot S_y=\boldsymbol n_Q^T\boldsymbol v_T,\qquad
\dot s_Q=\frac{\boldsymbol t_Q^T\boldsymbol v_T}{D_Q}.
}
\tag{A24}
\]

### 4.2 论文外部流的带符号写法

预瞄距离与预瞄点：

\[
\ell_P=\bar v\sqrt{\frac{|S_y|}{2a_w}},\qquad s_P=s_Q+\ell_P .
\tag{A25}
\]

记半夹角 \(\vartheta=(\theta_p(s_P)-\theta_Q)/2\)（带符号，只用到 \(\cos\vartheta\)），
\(\boldsymbol t_{TP}=(\boldsymbol p_P-\boldsymbol p_T)/|\boldsymbol p_P-\boldsymbol p_T|\)。论文外部流：

\[
\boldsymbol w=\boldsymbol t_{TP}+\frac{\boldsymbol t_Q-\boldsymbol t_P}{2\cos\vartheta}.
\tag{A26}
\]

相对 \(Q\) 处切向的流场角：

\[
\Gamma_{\mathrm{out}}=\operatorname{atan2}\bigl(\boldsymbol n_Q^T\boldsymbol w,\ \boldsymbol t_Q^T\boldsymbol w\bigr).
\tag{A27}
\]

\(\boldsymbol t_{TP}\) 自动指向路径，外部流不需要显式符号。

### 4.3 圆弧上修正项正好消除弦线偏差

取 \(Q\) 为原点，\(\boldsymbol t_Q=[1,0]^T\)，\(\boldsymbol n_Q=[0,1]^T\)，路径为曲率 \(\kappa\) 的圆弧。
弧长 \(\ell\) 处 \(\boldsymbol p_P=[\sin(\kappa\ell)/\kappa,\ (1-\cos\kappa\ell)/\kappa]^T\)，\(2\vartheta=\kappa\ell\)。
用二倍角公式：

\[
\boldsymbol p_P=c\begin{bmatrix}\cos\vartheta\\ \sin\vartheta\end{bmatrix},\qquad
c=\frac{2\sin\vartheta}{\kappa}=\ell\,\frac{\sin\vartheta}{\vartheta}.
\]

若 \(T=Q\)，则 \(\boldsymbol t_{TP}=[\cos\vartheta,\sin\vartheta]^T\)。又

\[
\boldsymbol t_Q-\boldsymbol t_P=\begin{bmatrix}1-\cos2\vartheta\\-\sin2\vartheta\end{bmatrix}
=2\sin\vartheta\begin{bmatrix}\sin\vartheta\\-\cos\vartheta\end{bmatrix},
\qquad
\frac{\boldsymbol t_Q-\boldsymbol t_P}{2\cos\vartheta}=\tan\vartheta\begin{bmatrix}\sin\vartheta\\-\cos\vartheta\end{bmatrix}.
\]

相加：

\[
\boldsymbol w=\begin{bmatrix}\cos\vartheta+\sin^2\vartheta/\cos\vartheta\\ \sin\vartheta-\sin\vartheta\end{bmatrix}
=\begin{bmatrix}1/\cos\vartheta\\0\end{bmatrix}\parallel\boldsymbol t_Q .
\tag{A28}
\]

即无论预瞄多远，修正项都恰好把弦线方向拉回切向。

### 4.4 直线上的外部流角就是恒减速度律

直线上 \(\boldsymbol t_P=\boldsymbol t_Q\)，修正项为零，\(\boldsymbol w=\boldsymbol t_{TP}\)。由 (A21)，
\(\boldsymbol p_P-\boldsymbol p_T=\ell_P\boldsymbol t_Q-S_y\boldsymbol n_Q\)，代入 (A27)：

\[
\Gamma_{\mathrm{out}}=\operatorname{atan2}(-S_y,\ \ell_P)=-\operatorname{sgn}(S_y)\arctan\frac{|S_y|}{\ell_P}.
\tag{A29}
\]

代入 (A25)：\(|S_y|/\ell_P=|S_y|/(\bar v\sqrt{|S_y|/(2a_w)})=\sqrt{2a_w|S_y|}/\bar v\)，故

\[
\boxed{
\Gamma_{\mathrm{out}}(S)=-\operatorname{sgn}(S)\arctan\frac{\sqrt{2a_w|S|}}{\bar v}.
}
\tag{A30}
\]

**含义。** 跟踪点以切向速度 \(\bar v\) 沿流场运动时，横向速度为
\(\dot S=\bar v\tan\Gamma_{\mathrm{out}}\)：

\[
\dot S=-\operatorname{sgn}(S)\sqrt{2a_w|S|}.
\tag{A31}
\]

再对时间求导（\(S\ne0\) 时 \(d|S|/dt=\operatorname{sgn}(S)\dot S\)）：

\[
\ddot S=-\operatorname{sgn}(S)\frac{\sqrt{2a_w}}{2\sqrt{|S|}}\operatorname{sgn}(S)\dot S
=-\frac{\sqrt{2a_w}}{2\sqrt{|S|}}\Bigl(-\operatorname{sgn}(S)\sqrt{2a_w|S|}\Bigr)
=a_w\operatorname{sgn}(S).
\tag{A32}
\]

即以恒定横向减速度 \(a_w\) 靠近路径，横向接近速度与车速无关。"流场加速度"由此得名。

### 4.5 弯道上的修正因子

沿用 4.3 节的局部坐标，\(T=[0,S]^T\)，记 \(\varepsilon=S/c\) 并展开到 \(\varepsilon\) 的一阶。

\[
|\boldsymbol p_P-\boldsymbol p_T|=c\sqrt{1-2\varepsilon\sin\vartheta+\varepsilon^2}
=c\,(1-\varepsilon\sin\vartheta)+O(\varepsilon^2).
\]

\(\boldsymbol t_{TP}\) 的两个分量：

\[
\frac{\sin\vartheta-\varepsilon}{1-\varepsilon\sin\vartheta}=\sin\vartheta-\varepsilon\cos^2\vartheta+O(\varepsilon^2),
\qquad
\frac{\cos\vartheta}{1-\varepsilon\sin\vartheta}=\cos\vartheta+\varepsilon\sin\vartheta\cos\vartheta+O(\varepsilon^2).
\]

加上修正项 \(\tan\vartheta[\sin\vartheta,-\cos\vartheta]^T\)：

\[
w_x=\frac1{\cos\vartheta}+\varepsilon\sin\vartheta\cos\vartheta,\qquad
w_y=-\varepsilon\cos^2\vartheta .
\]

于是 \(\Gamma_{\mathrm{out}}=w_y/w_x+O(\varepsilon^2)=-\varepsilon\cos^3\vartheta\)。用 \(c=\ell_P\sin\vartheta/\vartheta\)：

\[
\boxed{
\Gamma_{\mathrm{out}}\approx-\frac{S}{\ell_P}\,f(\vartheta),\qquad
f(\vartheta)=\frac{\vartheta\cos^3\vartheta}{\sin\vartheta}=1-\frac43\vartheta^2+O(\vartheta^4).
}
\tag{A33}
\]

直线上 \(f=1\)，回到 (A29)。数值对比（\(\bar v=15\)，\(a_w=0.2\)；"论文"按 (A26)–(A27) 精确计算，
"局部律"按 (A30)）：

| \(\kappa\) [1/m] | \(S\) [m] | \(\vartheta\) | 论文 / 局部律 | \(f(\vartheta)\) |
|---|---|---|---|---|
| 0 | 任意 | 0 | 1.0000 | 1.0000 |
| 0.01 | +0.3 | 0.065 | 0.9951 | 0.9944 |
| 0.01 | ±1.0 | 0.119 | 0.984 / 0.979 | 0.9814 |
| 0.01 | +3.0 | 0.205 | 0.9527 | 0.9449 |
| 0.02 | ±1.0 | 0.237 | 0.932 / 0.922 | 0.9270 |
| 0.02 | +3.0 | 0.411 | 0.8090 | 0.7927 |

（\(\pm\) 两列分别为弯内、弯外；差别是 \(\varepsilon\) 的二阶项。）

**取舍。** MPC 中采用局部律 (A30)，以引导线切向为基准。常用工况误差约 2%，大偏差、大曲率时
约 20%，而它有闭式导数。论文的精确构造需要在 \(s_Q+\ell_P\) 处取样，雅可比要对 \(\ell_P\)、
\(\boldsymbol t_P\) 再链式求导，不推荐用于线性化。

### 4.6 边界层与连续性

带符号写出论文式 (2)：

\[
\boxed{
\Gamma(S)=\begin{cases}
-\dfrac{S}{S_{y0}}\,\Gamma_b, & |S|<S_{y0},\\[3mm]
-\operatorname{sgn}(S)\arctan\dfrac{\sqrt{2a_w|S|}}{\bar v}, & |S|\ge S_{y0}.
\end{cases}}
\tag{A34}
\]

在 \(|S|=S_{y0}\) 处连续要求

\[
\boxed{
\Gamma_b=\arctan\frac{\sqrt{2a_wS_{y0}}}{\bar v}.
}
\tag{A35}
\]

**一阶导数。** 内部直接得 \(\Gamma'=-\Gamma_b/S_{y0}\)。外部记 \(q=\sqrt{2a_w|S|}\)，则
\(dq/dS=\operatorname{sgn}(S)\,a_w/q\)，\(\dfrac{d}{du}\arctan u=\dfrac1{1+u^2}\)，所以

\[
\frac{d}{dS}\arctan\frac q{\bar v}=\frac{\bar v^2}{\bar v^2+q^2}\cdot\frac{a_w\operatorname{sgn}(S)}{\bar vq}
=\frac{a_w\bar v\operatorname{sgn}(S)}{q(\bar v^2+q^2)}.
\]

乘以 \(-\operatorname{sgn}(S)\)（\(S\ne0\) 时 \(\operatorname{sgn}\) 的导数为零）：

\[
\boxed{
\Gamma'(S)=\begin{cases}
-\dfrac{\Gamma_b}{S_{y0}}, & |S|<S_{y0},\\[3mm]
-\dfrac{a_w\bar v}{q(\bar v^2+q^2)}, & |S|\ge S_{y0}.
\end{cases}}
\tag{A36}
\]

**二阶导数**（备选残差 \(e_r\) 才用到）。外部对 \(q(\bar v^2+q^2)\) 求导得
\((\bar v^2+3q^2)\,dq/dS\)，于是

\[
\Gamma''(S)=\begin{cases}
0, & |S|<S_{y0},\\[2mm]
\dfrac{a_w^2\bar v(\bar v^2+3q^2)\operatorname{sgn}(S)}{q^3(\bar v^2+q^2)^2}, & |S|\ge S_{y0}.
\end{cases}
\tag{A37}
\]

\(\Gamma'\) 是偶函数，\(\Gamma''\) 是奇函数；两者都为负反馈形状。边界处外侧斜率约为内侧的一半
（\(\Gamma_b\) 很小时 \(\approx-\Gamma_b/(2S_{y0})\)），导数在边界跳变，但值连续。

### 4.7 物理含义与界

**边界层时间常数。** 内部沿流场运动时 \(\dot S=\bar v\tan\Gamma\approx-(\bar v\Gamma_b/S_{y0})S\)。
由 (A35)，\(\bar v\tan\Gamma_b=\sqrt{2a_wS_{y0}}\)，\(\Gamma_b\) 很小时 \(\bar v\Gamma_b\approx\sqrt{2a_wS_{y0}}\)，故

\[
\boxed{
\tau_b=\frac{S_{y0}}{\sqrt{2a_wS_{y0}}}=\sqrt{\frac{S_{y0}}{2a_w}},
}
\tag{A38}
\]

与车速无关。

**横向加速度界。** 内部 \(\ddot S=-\dot S/\tau_b=S/\tau_b^2\)，在边界处最大 \(S_{y0}/\tau_b^2=2a_w\)；
外部由 (A32) 为 \(a_w\)：

\[
|\ddot S|\le2a_w .
\tag{A39}
\]

**流场额外要求的转动角速度。** 流场相对切向的转角 \(\Gamma\approx\dot S/\bar v\)，其变化率
\(\dot\Gamma\approx\ddot S/\bar v\)。沿流线运动时，由 (A39)：

\[
\boxed{
|\omega_w-\theta_g'\dot s_Q|\le\frac{2a_w}{\bar v}.
}
\tag{A40}
\]

\(\omega_w\) 的定义见 (A77)。这就是 AFG 限制挂车横摆角速度的量化含义：沿流线运动时，挂车的转动
不会超过"所在位置路径的转动"加 \(2a_w/U\)。

**数值。**

| 场景 | \(\bar v\) | \(a_w\) | \(S_{y0}\) | \(\Gamma_b\) | \(\tau_b\) | \(2a_w/\bar v\) |
|---|---|---|---|---|---|---|
| 论文倒车 | 1 m/s | 0.2 | 0.05 m | 8.05° | 0.354 s | 0.40 rad/s |
| 本文推荐 | 15 m/s | 0.2 | 0.3 m | 1.32° | 0.866 s | 0.027 rad/s |

论文的 0.05 m 边界层在 15 m/s 时给 \(\tau_b=0.354\,\mathrm s\)，即 2.8 rad/s 的带宽，已接近挂车轴
6.79 rad/s 零点的一半；11.1 节的闭环数据也显示它使牵引车误差明显增大，因此高速改用 0.3 m。

---

## 5. 流场零线：挂车稳态偏移

牵引车质心跟踪路径时，挂车轴在稳态弯道里不在路径上。若流场零线就是路径本身，方向项会与牵引车
路径项"抢"；本章推导这个偏移，给出零线的取法。

### 5.1 运动学稳态偏移（精确）

牵引车质心在半径 \(R=1/|\kappa|\) 的圆上。纯滚动时瞬心在牵引车后轴的延长线上，后轴速度垂直于
瞬心到后轴的连线，质心在后轴前方 \(b_1\)：

\[
R_1^2=R^2-b_1^2 .
\tag{A41}
\]

铰接点在后轴前方 \(b_1-d_1\)，沿牵引车纵轴，与瞬心到后轴的连线垂直：

\[
R_h^2=R_1^2+(b_1-d_1)^2 .
\tag{A42}
\]

挂车轴速度垂直于瞬心到挂车轴的连线，铰接点在其前方 \(L_2\)：

\[
R_2^2=R_h^2-L_2^2 .
\tag{A43}
\]

跟踪点在挂车轴后方 \(x_T\)：

\[
R_T^2=R_2^2+x_T^2 .
\tag{A44}
\]

依次代入：

\[
R_T^2=R^2-c_2,\qquad
c_2=b_1^2-(b_1-d_1)^2+L_2^2-x_T^2 .
\tag{A45}
\]

左转（\(\kappa>0\)）时弯心在左，内切为左偏，\(S_{ss}=R-R_T\)；右转时反号。统一写成
\(S_{ss}=\operatorname{sgn}(\kappa)(R-R_T)=\frac1\kappa\bigl(1-\sqrt{1-c_2\kappa^2}\bigr)\)，分子有理化得到在
\(\kappa\to0\) 处无奇点的形式：

\[
\boxed{
S_{ss,\mathrm{kin}}=\frac{c_2\kappa}{1+\sqrt{1-c_2\kappa^2}}
=c_{\mathrm{off}}\kappa+O(\kappa^3),\qquad
c_{\mathrm{off}}=\frac{c_2}{2}=\frac{L_2^2}{2}+b_1d_1-\frac{d_1^2}{2}-\frac{x_T^2}{2}.
}
\tag{A46}
\]

演示车 \(c_2=55.25\,\mathrm{m^2}\)，\(c_{\mathrm{off}}=27.625\,\mathrm{m^2}\)；\(R=50\,\mathrm m\) 时精确值 0.5556 m，
线性值 0.5525 m。

### 5.2 稳态铰接角（精确）

两车航向分别垂直于瞬心到各自轴的连线，故 \(\phi=\theta_1-\theta_2\) 等于两条连线的夹角。以瞬心
为顶点：铰接点相对牵引车后轴沿前进方向超前 \(\arctan\bigl((b_1-d_1)/R_1\bigr)\)，相对挂车轴超前
\(\arctan(L_2/R_2)\)。因此

\[
\boxed{
\phi_{ss}=\operatorname{sgn}(\kappa)\left[\arctan\frac{L_2}{R_2}-\arctan\frac{b_1-d_1}{R_1}\right],
}
\tag{A47}
\]

\(d_1=b_1\) 时化为 \(\phi_{ss}=\operatorname{sgn}(\kappa)\arcsin(L_2/R_h)\)。实现时用曲率形式
\(1/R_i=|\kappa|/\sqrt{1-(\cdot)\kappa^2}\)，直线处自然为零。演示车 \(R=50\,\mathrm m\)：0.1406 rad；
网页公式 0.0606 rad（1.2.2 节 (b)）。

为与网页对照，把 (A47) 写成网页的形式（左转）：

\[
\phi_{ss}=\operatorname{atan2}\!\bigl(L_2,\sqrt{R_h^2-L_2^2}\bigr)-\operatorname{atan2}\!\bigl(b_1-d_1,\ R_1\bigr).
\tag{A48}
\]

第二项的长度是铰接点相对后轴的偏置 \(b_1-d_1\)，不是牵引车轴距 \(L_1\)。

### 5.3 高速稳态偏移（线性动力学）

**一阶位置公式。** 以参考点为原点、\(\boldsymbol t_{\mathrm{ref}}\) 为第一轴建立局部坐标 \((\xi,\eta)\)，
参考路径为 \(\eta_p(\xi)=\frac\rho2\xi^2+O(\rho'\xi^3)\)。由 (A62)，跟踪点的局部坐标为
\(\xi_T\approx-(d_1+\ell_T)\)、\(\eta_T\approx e_y-d_1e_\psi-\ell_T(e_\psi-\phi)\)。路径近似平行，横向距离取
\(\eta_T-\eta_p(\xi_T)\)：

\[
S_y\approx e_y-(d_1+\ell_T)e_\psi+\ell_T\phi-\frac\rho2(d_1+\ell_T)^2 .
\tag{A49}
\]

**稳态。** 牵引车质心在路径上：\(e_y=0\)、\(\dot e_y=0\)、\(\dot e_\psi=0\)、\(\dot\phi=0\)，
\(r_1=r_2=U\kappa\)。由 (K7) 的后轴侧偏 \(v_{y1}-b_1r_1=-U\alpha_{1r}\) 与 (K34) 的
\(\dot e_y=v_{y1}+Ue_\psi=0\)：

\[
e_\psi=-\frac{v_{y1}}U=-b_1\kappa+\alpha_{1r}.
\tag{A50}
\]

由 (A6) \(v_{y1}-d_1r_1-L_2r_2+U\phi=-U\alpha_{2r}\)：

\[
\phi=(d_1+L_2-b_1)\kappa+\alpha_{1r}-\alpha_{2r}.
\tag{A51}
\]

代入 (A49)，按 \(\kappa\) 与侧偏角分别合并：

\[
\begin{aligned}
S_{ss}
&=(d_1+\ell_T)(b_1\kappa-\alpha_{1r})+\ell_T\bigl[(d_1+L_2-b_1)\kappa+\alpha_{1r}-\alpha_{2r}\bigr]
-\frac\kappa2(d_1+\ell_T)^2\\
&=\kappa\Bigl[d_1b_1-\frac{d_1^2}2+\ell_TL_2-\frac{\ell_T^2}2\Bigr]-d_1\alpha_{1r}-\ell_T\alpha_{2r}\\
&=c_{\mathrm{off}}\kappa-d_1\alpha_{1r}-\ell_T\alpha_{2r}.
\end{aligned}
\tag{A52}
\]

第二行用了 \(\ell_TL_2-\ell_T^2/2=L_2^2/2-x_T^2/2\)。侧偏为零时回到 (A46) 的线性项。

**侧偏角。** \(\alpha_{2r}\) 见 (A7)。牵引车：稳态下 (K8) 给
\(F_{1f}+F_{1r}=m_1a_y-F_{h,y1}=(m_1+m_2b_2/L_2)a_y\)、\(a_1F_{1f}-b_1F_{1r}=d_1F_{h,y1}=-d_1m_2b_2a_y/L_2\)
（用了 3.2 节的 \(F_{h,y1}=-(b_2/a_2)F_{2r}=-m_2b_2a_y/L_2\)），消去 \(F_{1f}\)：

\[
F_{1r}=\frac{a_1(m_1+m_2b_2/L_2)+d_1m_2b_2/L_2}{L_1}\,a_y .
\tag{A53}
\]

\(\alpha_{1r}=F_{1r}/C_{1r}\)，\(a_y=U^2\kappa\)。代入 (A52)：

\[
\boxed{
S_{ss}=\kappa\bigl(c_{\mathrm{off}}-K_{ot}U^2\bigr),\qquad
K_{ot}=\frac{d_1\bigl[a_1(m_1+m_2b_2/L_2)+d_1m_2b_2/L_2\bigr]}{L_1C_{1r}}+\frac{\ell_Tm_2a_2}{L_2C_{2r}}.
}
\tag{A54}
\]

\(x_T=0\) 时第二项为 \(m_2a_2/C_{2r}\)。演示车 \(K_{ot}=0.0893+0.1440=0.2333\,\mathrm{s^2}\)。偏移变号的车速：

\[
U^\star=\sqrt{c_{\mathrm{off}}/K_{ot}}=10.88\,\mathrm{m/s}.
\tag{A55}
\]

与线性模型稳态解（由 \(A_p,B_p\) 直接解出）对比，四位小数完全一致：

| \(U\) [m/s] | \(\kappa\) [1/m] | \(a_y\) [m/s²] | \(S_{ss}\) [m] |
|---|---|---|---|
| 5 | 0.02 | 0.50 | +0.4359 |
| 10 | 0.02 | 2.00 | +0.0859 |
| 15 | 0.0156 | 3.51 | −0.3879 |
| 15 | 0.002 | 0.45 | −0.0497 |
| 25 | 0.002 | 1.25 | −0.2364 |

### 5.4 零线的三种取法与引导线切向

| 取法 | \(S_{\mathrm{ref}}(s)\) | 适用 |
|---|---|---|
| (i) 路径本身（默认） | 0 | 全速；高速下真实偏移小 |
| (ii) 运动学偏移 | \(S_{ss,\mathrm{kin}}(\kappa(s))\)，(A46) | 只适用于 \(U\ll U^\star\) |
| (iii) 全速偏移 | \(\kappa(s)(c_{\mathrm{off}}-K_{ot}U^2)\)，(A54) | 需要一个标定标量 \(K_{ot}\) |

(iii) 的 \(K_{ot}\) 可由 (A54) 算出，也可由稳态圆周试验标定；它是 AFG 中唯一来自动力学的量，
所以列为可选项。

引导线 \(\boldsymbol g(s)=\boldsymbol p(s)+S_{\mathrm{ref}}(s)\boldsymbol n(s)\)。用 (A3) 求导：

\[
\boldsymbol g'(s)=(1-\kappa S_{\mathrm{ref}})\boldsymbol t+S_{\mathrm{ref}}'\boldsymbol n,
\tag{A56}
\]

故引导线切向角为

\[
\boxed{
\theta_g(s)=\theta_p(s)+\operatorname{atan2}\bigl(S_{\mathrm{ref}}'(s),\ 1-\kappa(s)S_{\mathrm{ref}}(s)\bigr).
}
\tag{A57}
\]

\(\theta_g,\theta_g',\theta_g'',S_{\mathrm{ref}},S_{\mathrm{ref}}',S_{\mathrm{ref}}''\) 都只依赖路径，可以在路径确定时
预先算好，或按弧长差分。偏移曲线与原路径共享法线，所以到引导线的横向距离一阶等于

\[
\tilde S_y=S_y-S_{\mathrm{ref}}(s_Q).
\tag{A58}
\]

取法 (i) 时 \(\theta_g=\theta_p\)，\(\theta_g'=\kappa\)，\(\tilde S_y=S_y\)。

### 5.5 闭环比较

弯道工况（第 12 章），只开方向项 \(w_e=1000\)，弧段平均值：

| 零线 | 牵引车 \(e_y\) | 挂车轴偏移 |
|---|---|---|
| 无 AFG | +0.016 m | −0.231 m |
| (i) 路径 | +0.100 m | −0.147 m |
| (ii) 运动学 | +0.145 m | −0.103 m |
| (iii) 全速，\(K_{ot}=0.2333\) | +0.010 m | −0.237 m |

(ii) 在 15 m/s 时把挂车往错误方向（内切目标 +0.28 m）拉，牵引车偏得最多。(iii) 在稳态弯道没有冲突，
但在变道里（\(w_e=300,w_d=1000\)）转角速率 RMS 从 0.027 增到 0.045 rad/s，挂车横摆角速度峰值从
0.106 增到 0.128 rad/s：准静态偏移在快速瞬态中并不成立。因此默认取 (i)，以稳态弯道为主的工况
再考虑 (iii)。

---

## 6. 用 MPC 状态表示跟踪点

### 6.1 位置

由 \(e_\psi=\theta_1-\theta_{\mathrm{ref}}\) 与 \(\phi=\theta_1-\theta_2\)：

\[
\theta_1=\theta_{\mathrm{ref},k}+e_\psi,\qquad
\theta_2=\theta_{\mathrm{ref},k}+e_\psi-\phi .
\tag{A59}
\]

一阶纵向匹配下的牵引车质心：

\[
\boldsymbol p_{O_1}=\boldsymbol p_{\mathrm{ref},k}+e_y\,\boldsymbol n_{\mathrm{ref},k}.
\tag{A60}
\]

铰接点在质心后方 \(d_1\)，挂车轴在铰接点后方 \(L_2\)，跟踪点在挂车轴后方 \(x_T\)：

\[
\boldsymbol p_h=\boldsymbol p_{O_1}-d_1\boldsymbol e_{x1},\qquad
\boldsymbol p_{R_2}=\boldsymbol p_h-L_2\boldsymbol e_{x2},
\tag{A61}
\]

\[
\boxed{
\boldsymbol p_T=\boldsymbol p_{\mathrm{ref},k}+e_y\boldsymbol n_{\mathrm{ref},k}-d_1\boldsymbol e_{x1}(\theta_1)-\ell_T\boldsymbol e_{x2}(\theta_2).
}
\tag{A62}
\]

对 \(\boldsymbol p_T\) 按 (A19) 投影得 \(s_Q\)，再由 (A20) 得 \(S_y\)，并取
\(\theta_Q,\kappa_Q,\kappa'_Q,\boldsymbol t_Q,\boldsymbol n_Q\) 与三个角差

\[
\Delta_r=\theta_{\mathrm{ref},k}-\theta_Q,\qquad
\Delta_1=\theta_1-\theta_Q,\qquad
\Delta_2=\theta_2-\theta_Q .
\tag{A63}
\]

直线、小角度时 (A62) 的横向分量给出核对式：

\[
S_y\approx e_y-(d_1+\ell_T)e_\psi+\ell_T\phi .
\tag{A64}
\]

曲率修正见 (A49)。常曲率时 \(\Delta_r\approx\rho(d_1+\ell_T)\)：挂车所在处的路径切向落后参考点。

### 6.2 速度

刚体速度传递（\(\hat{\boldsymbol z}\times\boldsymbol e_{x2}=\boldsymbol e_{y2}\)）：

\[
\boldsymbol v_T=\boldsymbol v_{R_2}+r_2\hat{\boldsymbol z}\times(\boldsymbol p_T-\boldsymbol p_{R_2})
=\boldsymbol v_{R_2}+r_2\hat{\boldsymbol z}\times(-x_T\boldsymbol e_{x2})
=\boldsymbol v_{R_2}-x_Tr_2\boldsymbol e_{y2}.
\tag{A65}
\]

\(T\) 的挂车系纵向分量取 \(U\)（一阶），横向分量有两种：

**预测侧偏（默认）**，由 (A6) 加 \(-x_Tr_2\)：

\[
\boxed{
v_{T,y2}=v_{y1}-d_1r_1-\ell_Tr_2+U\phi .
}
\tag{A66}
\]

用 (A2) 换成 MPC 状态：

\[
v_{T,y2}=\dot e_y-Ue_\psi-(d_1+\ell_T)\dot e_\psi+\ell_T\dot\phi+U\phi-U(d_1+\ell_T)\rho_k .
\tag{A67}
\]

**零侧偏**：

\[
v_{T,y2}=-x_Tr_2 .
\tag{A68}
\]

速度相对挂车纵轴的夹角与全局速度方向：

\[
\beta_T=\arctan\frac{v_{T,y2}}U,\qquad \chi_T=\theta_2+\beta_T .
\tag{A69}
\]

**换到 Frenet 坐标。** 四个点积直接由定义算出：

\[
\boldsymbol n_Q^T\boldsymbol e_{x2}=\sin\Delta_2,\quad
\boldsymbol n_Q^T\boldsymbol e_{y2}=\cos\Delta_2,\quad
\boldsymbol t_Q^T\boldsymbol e_{x2}=\cos\Delta_2,\quad
\boldsymbol t_Q^T\boldsymbol e_{y2}=-\sin\Delta_2 .
\tag{A70}
\]

以第一个为例：\([-\sin\theta_Q,\cos\theta_Q][\cos\theta_2,\sin\theta_2]^T=\sin(\theta_2-\theta_Q)\)。
代入 (A24)，\(\boldsymbol v_T=U\boldsymbol e_{x2}+v_{T,y2}\boldsymbol e_{y2}\)：

\[
\boxed{
\dot S_y=U\sin\Delta_2+v_{T,y2}\cos\Delta_2,\qquad
\dot s_Q=\frac{U\cos\Delta_2-v_{T,y2}\sin\Delta_2}{D_Q}.
}
\tag{A71}
\]

**核对。** 小角度、常曲率时，\(\Delta_2=e_\psi-\phi+\Delta_r\approx e_\psi-\phi+\rho(d_1+\ell_T)\)，代入 (A71) 与 (A67)：

\[
\dot S_y\approx U(e_\psi-\phi)+U\rho(d_1+\ell_T)+v_{T,y2}
=\dot e_y-(d_1+\ell_T)\dot e_\psi+\ell_T\dot\phi ,
\tag{A72}
\]

正是 (A64) 的时间导数：角度项与 (A67) 中的 \(-Ue_\psi+U\phi-U(d_1+\ell_T)\rho\) 恰好抵消。

---

## 7. AFG 残差与代价

### 7.1 方向残差

流场方向（全局角）：

\[
\psi_w=\theta_g(s_Q)+\Gamma(\tilde S_y).
\tag{A73}
\]

方向残差：

\[
\boxed{
e_w=\operatorname{wrap}\bigl(\chi_T-\psi_w\bigr)
=\operatorname{wrap}\bigl(\theta_2+\beta_T-\theta_g(s_Q)-\Gamma(\tilde S_y)\bigr).
}
\tag{A74}
\]

**小角度含义。** \(\chi_T-\theta_Q\approx\dot S_y/U\)，引导线相对路径的切向角
\(\theta_g-\theta_Q\approx S_{\mathrm{ref}}'\approx\dot S_{\mathrm{ref}}/U\)，\(U\tan\Gamma\) 是流场要求的横向速度
\(v_w(\tilde S)\)，所以

\[
e_w\approx\frac{\dot{\tilde S}_y-v_w(\tilde S_y)}{U}.
\tag{A75}
\]

即跟踪点实际横向速度与流场要求横向速度之差，再除以车速。边界层内 \(v_w\approx-\tilde S/\tau_b\)，
\(e_w\approx(\dot{\tilde S}+\tilde S/\tau_b)/U\)，与滑模控制的滑模面同形：论文的"边界层"与滑模
控制中的边界层作用相同。

### 7.2 方向变化率残差：限制挂车横摆角速度

对 (A74) 求时间导数，用 (A23)、(A24)、(A58)：

\[
\dot e_w=\dot\theta_2+\dot\beta_T-\theta_g'(s_Q)\dot s_Q-\Gamma'(\tilde S_y)\bigl(\dot S_y-S_{\mathrm{ref}}'(s_Q)\dot s_Q\bigr).
\tag{A76}
\]

定义流场转动率（沿实际运动看，流场方向的转动角速度）：

\[
\boxed{
\omega_w=\theta_g'(s_Q)\,\dot s_Q+\Gamma'(\tilde S_y)\bigl(\dot S_y-S_{\mathrm{ref}}'(s_Q)\dot s_Q\bigr).
}
\tag{A77}
\]

则

\[
\boxed{
e_\omega:=\dot e_w=\underbrace{(r_2+\dot\beta_T)}_{\dot\chi_T}-\omega_w .
}
\tag{A78}
\]

\(\dot\chi_T\) 是挂车轴速度方向的转动角速度，稳态时等于挂车横摆角速度 \(r_2\)；\(\omega_w\) 是
"沿流场运动的挂车应有的横摆角速度"，由 (A40) 不超过路径转动加 \(2a_w/U\)。惩罚 \(e_\omega\) 就是
把挂车（速度方向的）横摆角速度限制在流场允许的范围内。

MPC 里用预测步之间的差分：

\[
\boxed{
e_{\omega,k}=\frac{e_{w,k+1}-e_{w,k}}{\Delta t},\qquad k=0,\dots,N-1,
}
\tag{A79}
\]

与 (A78) 相差 \(O(\Delta t)\)。(A79) 通过 MPC 自己的模型把 \(\boldsymbol x_{k+1}\) 写成
\((\boldsymbol x_k,u_k)\) 的函数（9.3 节），侧偏角变化率 \(\dot\beta_T\) 自动由模型给出，AFG 模块
不需要知道动力学。

**为什么不直接惩罚 \(r_2-\omega_w\)。** 定义纯运动学残差

\[
e_r=r_2-\omega_w=e_\omega-\dot\beta_T .
\tag{A80}
\]

它只用 (A2)、(A71)，是状态的代数函数，不需要改 DP 的交叉项，但它忽略了 \(\dot\beta_T\)。15 m/s 变道时
挂车轴侧偏角在约 2 s 内在 \(\pm0.028\,\mathrm{rad}\) 之间变化，\(\dot\beta_T\) 与 \(r_2-\omega_w\) 同量级。
原型数据（单独开该项，\(w_r=1000\)）：

| 工况 | 指标 | 无 AFG | \(e_r\) | \(e_r\) 加冻结的 \(\dot{\bar\beta}\) |
|---|---|---|---|---|
| 变道 | 挂车轴最大偏移 | 0.167 m | 0.213 m（变差） | 0.082 m |
| 变道 | \(r_2\) 峰值 | 0.109 rad/s | 0.122 rad/s（变差） | 0.106 rad/s |
| 恢复 | \(r_2\) 峰值 | 0.258 rad/s | 0.192 rad/s | **6.3 s 时铰接角超过 1 rad，折叠** |

把名义轨迹上的 \(\dot{\bar\beta}\) 冻结后加进 \(e_r\)，变道变好了，但恢复工况发散：冻结量随上一周期的解
移动，形成正反馈。(A79) 在 DP 内由模型给出 \(\dot\beta\)，没有冻结量，两个工况都稳定（第 12 章）。
所以 \(e_r\) 只作为"不改 DP 交叉项"时的备选。

### 7.3 稳态性质

设车辆在曲率 \(\kappa\) 的圆周上稳态行驶，整车以角速度 \(r\) 绕弯心刚性转动。\(T\) 在同心圆上，
\(S_y\) 为常数；圆周上 \(S_{\mathrm{ref}}\) 为常数，故 \(S_{\mathrm{ref}}'=0\)、\(\theta_g=\theta_p\)、\(\theta_g'=\kappa\)。

**命题 1（变化率项无稳态冲突）：** \(e_\omega=0\)，与零线取法无关。

证明：\(T\) 在半径 \(1/\kappa-S_y\)（带符号）的同心圆上，速度沿切向，\(\boldsymbol t_Q^T\boldsymbol v_T=r(1/\kappa-S_y)\)；
由 (A24)，\(\dot s_Q=r(1/\kappa-S_y)/(1-\kappa S_y)=r/\kappa\)。\(\dot S_y=0\)，由 (A77)
\(\omega_w=\kappa\cdot r/\kappa=r\)。稳态 \(\dot\beta_T=0\)、\(r_2=r\)，代入 (A78) 得零。证毕。

**命题 2（方向项）：** 预测侧偏模式下 \(e_w=-\Gamma(S_{ss}-S_{\mathrm{ref}})\)，当且仅当
\(S_{\mathrm{ref}}=S_{ss}\) 时为零。

证明：\(T\) 的速度沿同心圆切向，\(\chi_T=\theta_Q\)；\(\theta_g=\theta_Q\)。代入 (A74) 即得。证毕。

**命题 3（零侧偏模式的偏差）：** \(x_T=0\) 时 \(e_w=\alpha_{2r}-\Gamma(S_{ss}-S_{\mathrm{ref}})\)。

证明：零侧偏模式取 \(\chi_T=\theta_2\)，而真实速度方向为 \(\theta_2+\beta_{R2}\)，由 (A5)、(A6)
\(\beta_{R2}\approx v_{y,R2}/U=-\alpha_{2r}\)，真实速度方向等于 \(\theta_Q\)，故 \(\theta_2-\theta_Q=\alpha_{2r}\)。证毕。
这就是 3.2 节闭环里两车被推向外侧的原因。

### 7.4 代价

\[
\boxed{
J_{\mathrm{AFG}}=\sum_{k=1}^{N}w_e\,e_{w,k}^2+\sum_{k=0}^{N-1}w_d\,e_{\omega,k}^2 .
}
\tag{A81}
\]

MPC 总代价为原代价加 \(J_{\mathrm{AFG}}\)。\(k=0\) 的方向项只含当前测量状态，是常数，不必加；
\(k=0\) 的变化率项含 \(u_0\)，必须加。

**物理单位。** 由 (A75)，\(Ue_w\approx\dot{\tilde S}_y-v_w\) 是挂车轴横向速度相对流场要求的误差；对时间再求导，
\(Ue_\omega\) 是横向加速度误差。定义

\[
\boxed{
\varepsilon_{v,k}=Ue_{w,k},\qquad \varepsilon_{a,k}=Ue_{\omega,k},\qquad
J_{\mathrm{AFG}}=\sum_{k=1}^{N}W_v\varepsilon_{v,k}^2+\sum_{k=0}^{N-1}W_a\varepsilon_{a,k}^2,\qquad
w_e=W_vU^2,\quad w_d=W_aU^2 .
}
\tag{A81a}
\]

边界层内 \(\varepsilon_v\approx\dot{\tilde S}+\tilde S/\tau_b\)，其中 \(\tau_b\) 由 (A38) 与车速无关，所以固定
\(W_v,W_a\) 时 AFG 代价对同一横向运动给出同样的惩罚，不随车速变；固定 \(w_e,w_d\) 则相当于让 AFG
随车速升高按 \(1/U^2\) 变弱。11.2 节的车速扫描说明应固定 \(W_v,W_a\)。权重按 Bryson 规则取
\(W=1/\varepsilon_{\max}^2\)。

---

## 8. 线性化：逐项雅可比

在名义状态 \(\bar{\boldsymbol x}_k\) 处做 Gauss–Newton 线性化：

\[
\boxed{
e_{w,k}(\boldsymbol x)\approx\boldsymbol c_k^T\boldsymbol x+d_k,\qquad
\boldsymbol c_k=\left.\frac{\partial e_w}{\partial\boldsymbol x}\right|_{\bar{\boldsymbol x}_k},\qquad
d_k=e_{w,k}(\bar{\boldsymbol x}_k)-\boldsymbol c_k^T\bar{\boldsymbol x}_k .
}
\tag{A82}
\]

变化率项 (A79) 用同一组 \(\boldsymbol c_k,d_k\)。下文行向量的分量顺序都是
\([e_y,\dot e_y,e_\psi,\dot e_\psi,\phi,\dot\phi]\)。

### 8.1 位置雅可比

由 (A62)，\(e_y\) 只出现在第二项；\(\theta_1\) 只依赖 \(e_\psi\)，\(\theta_2\) 依赖 \(e_\psi\) 与 \(\phi\)。用
\(\partial\boldsymbol e_x/\partial\theta=\boldsymbol e_y\)：

\[
\frac{\partial\boldsymbol p_T}{\partial e_y}=\boldsymbol n_{\mathrm{ref}},\qquad
\frac{\partial\boldsymbol p_T}{\partial e_\psi}=-d_1\boldsymbol e_{y1}-\ell_T\boldsymbol e_{y2},\qquad
\frac{\partial\boldsymbol p_T}{\partial\phi}=\ell_T\boldsymbol e_{y2},
\tag{A83}
\]

对 \(\dot e_y,\dot e_\psi,\dot\phi\) 的偏导为零。

### 8.2 投影雅可比

需要的点积（与 (A70) 同法计算）：

\[
\boldsymbol n_Q^T\boldsymbol n_{\mathrm{ref}}=\cos\Delta_r,\quad
\boldsymbol t_Q^T\boldsymbol n_{\mathrm{ref}}=-\sin\Delta_r,\quad
\boldsymbol n_Q^T\boldsymbol e_{y1}=\cos\Delta_1,\quad
\boldsymbol t_Q^T\boldsymbol e_{y1}=-\sin\Delta_1,
\]
\[
\boldsymbol n_Q^T\boldsymbol e_{y2}=\cos\Delta_2,\quad
\boldsymbol t_Q^T\boldsymbol e_{y2}=-\sin\Delta_2 .
\tag{A84}
\]

把 (A83) 代入 (A23) 的第一式：

\[
\boxed{
\boldsymbol J_S:=\frac{\partial S_y}{\partial\boldsymbol x}
=\bigl[\cos\Delta_r,\ 0,\ -d_1\cos\Delta_1-\ell_T\cos\Delta_2,\ 0,\ \ell_T\cos\Delta_2,\ 0\bigr].
}
\tag{A85}
\]

代入 (A23) 的第二式：

\[
\boxed{
\boldsymbol g_s:=\frac{\partial s_Q}{\partial\boldsymbol x}
=\frac1{D_Q}\bigl[-\sin\Delta_r,\ 0,\ d_1\sin\Delta_1+\ell_T\sin\Delta_2,\ 0,\ -\ell_T\sin\Delta_2,\ 0\bigr].
}
\tag{A86}
\]

于是路径量的链式导数为

\[
\frac{\partial\theta_Q}{\partial\boldsymbol x}=\kappa_Q\boldsymbol g_s,\qquad
\frac{\partial\theta_g(s_Q)}{\partial\boldsymbol x}=\theta_g'\boldsymbol g_s,\qquad
\frac{\partial S_{\mathrm{ref}}(s_Q)}{\partial\boldsymbol x}=S_{\mathrm{ref}}'\boldsymbol g_s,
\tag{A87}
\]

\[
\boldsymbol J_{\tilde S}:=\frac{\partial\tilde S_y}{\partial\boldsymbol x}=\boldsymbol J_S-S_{\mathrm{ref}}'\boldsymbol g_s .
\tag{A88}
\]

### 8.3 角度与速度雅可比

由 (A59)：

\[
\frac{\partial\theta_2}{\partial\boldsymbol x}=[0,0,1,0,-1,0],\qquad
\frac{\partial\Delta_2}{\partial\boldsymbol x}=\frac{\partial\theta_2}{\partial\boldsymbol x}-\kappa_Q\boldsymbol g_s .
\tag{A89}
\]

由 (A67) 与 (A68)：

\[
\frac{\partial v_{T,y2}}{\partial\boldsymbol x}=
\begin{cases}
[0,\ 1,\ -U,\ -(d_1+\ell_T),\ U,\ \ell_T], & \text{预测侧偏},\\
-x_T[0,\ 0,\ 0,\ 1,\ 0,\ -1], & \text{零侧偏}.
\end{cases}
\tag{A90}
\]

由 (A69)：

\[
\frac{\partial\beta_T}{\partial\boldsymbol x}=\frac{c_\beta}U\frac{\partial v_{T,y2}}{\partial\boldsymbol x},\qquad
c_\beta=\frac1{1+(v_{T,y2}/U)^2}.
\tag{A91}
\]

### 8.4 方向残差雅可比

对 (A74) 逐项求导，用 (A87)–(A91)：

\[
\boxed{
\boldsymbol c_k=\frac{\partial\theta_2}{\partial\boldsymbol x}
+\frac{c_\beta}U\frac{\partial v_{T,y2}}{\partial\boldsymbol x}
-\theta_g'(s_Q)\,\boldsymbol g_s
-\Gamma'(\tilde S_y)\,\boldsymbol J_{\tilde S}.
}
\tag{A92}
\]

所有量都在 \(\bar{\boldsymbol x}_k\) 处取值。

### 8.5 小角度直线极限（核对用）

令 \(\kappa=0\)、\(S_{\mathrm{ref}}=0\)、角差趋于零、\(c_\beta\to1\)，则 \(\boldsymbol g_s\to\boldsymbol 0\)，
\(\boldsymbol J_S\to[1,0,-(d_1+\ell_T),0,\ell_T,0]\)。预测侧偏模式：

\[
\boldsymbol c\approx\frac1U\bigl[0,\ 1,\ 0,\ -(d_1+\ell_T),\ 0,\ \ell_T\bigr]
-\Gamma'(\tilde S)\bigl[1,\ 0,\ -(d_1+\ell_T),\ 0,\ \ell_T,\ 0\bigr].
\tag{A93}
\]

\(\partial\theta_2/\partial\boldsymbol x\) 的 \(e_\psi,\phi\) 分量与 (A90) 的 \(-U,U\) 分量（除以 \(U\)）抵消，只剩
(A72) 的速率组合和 (A64) 的位置组合，与 (A75) 一致。零侧偏、\(x_T=0\) 时：

\[
\boldsymbol c\approx[0,\ 0,\ 1,\ 0,\ -1,\ 0]-\Gamma'(\tilde S)\bigl[1,\ 0,\ -(d_1+L_2),\ 0,\ L_2,\ 0\bigr],
\tag{A94}
\]

只含角度，即"挂车航向对流场"。

演示车、\(U=15\)、\(S_{y0}=0.3\)、\(a_w=0.2\)、边界层内（\(\Gamma'=-0.0770\)）：
\(\boldsymbol c=[0.0770,\ 0.0667,\ -0.7312,\ -0.6333,\ 0.5388,\ 0.4667]\)，与原型逐元素一致。

### 8.6 备选残差 \(e_r\) 的雅可比

只在不实现 9.3 节交叉项时使用。\(e_r=r_2-\theta_g'\dot s_Q-\Gamma'(\tilde S)(\dot S_y-S_{\mathrm{ref}}'\dot s_Q)\)。
先求 (A71) 两个速度量的导数。记 \(N_Q=U\cos\Delta_2-v_{T,y2}\sin\Delta_2\)：

\[
\frac{\partial\dot S_y}{\partial\boldsymbol x}=N_Q\frac{\partial\Delta_2}{\partial\boldsymbol x}+\cos\Delta_2\frac{\partial v_{T,y2}}{\partial\boldsymbol x},
\tag{A95}
\]

\[
\frac{\partial\dot s_Q}{\partial\boldsymbol x}
=\frac1{D_Q}\left[(-U\sin\Delta_2-v_{T,y2}\cos\Delta_2)\frac{\partial\Delta_2}{\partial\boldsymbol x}
-\sin\Delta_2\frac{\partial v_{T,y2}}{\partial\boldsymbol x}\right]
+\frac{\dot s_Q}{D_Q}\bigl(\kappa_Q'S_y\boldsymbol g_s+\kappa_Q\boldsymbol J_S\bigr).
\tag{A96}
\]

(A96) 最后一项来自 \(\partial(1/D_Q)=-D_Q^{-2}\partial D_Q\) 与
\(\partial D_Q=-\kappa'_QS_y\boldsymbol g_s-\kappa_Q\boldsymbol J_S\)。于是

\[
\begin{aligned}
\frac{\partial e_r}{\partial\boldsymbol x}={}&[0,0,0,1,0,-1]
-\theta_g''\dot s_Q\boldsymbol g_s-\theta_g'\frac{\partial\dot s_Q}{\partial\boldsymbol x}
-\Gamma''(\tilde S)\bigl(\dot S_y-S_{\mathrm{ref}}'\dot s_Q\bigr)\boldsymbol J_{\tilde S}\\
&-\Gamma'(\tilde S)\left(\frac{\partial\dot S_y}{\partial\boldsymbol x}-S_{\mathrm{ref}}''\dot s_Q\boldsymbol g_s-S_{\mathrm{ref}}'\frac{\partial\dot s_Q}{\partial\boldsymbol x}\right).
\end{aligned}
\tag{A97}
\]

含路径二阶导 \(\theta_g'',S_{\mathrm{ref}}''\) 的两项不能省：原型在回旋线上省掉它们时，与有限差分相差
\(4.3\times10^{-3}\)（雅可比本身约 0.76）。

### 8.7 有限差分核对

圆弧（\(\kappa=0.02\)）与回旋线（0→0.02，40 m）两种路径，名义状态
\(\bar{\boldsymbol x}=[0.4,0.3,0.05,-0.02,0.15,0.04]\)，两种速度模式、两种零线、两种边界层宽度，
中心差分步长 \(10^{-6}\)：

| 量 | 解析与差分的最大差 | 雅可比量级 |
|---|---|---|
| \(\boldsymbol c_k\)，(A92) | \(\le1.9\times10^{-9}\) | 0.4–0.8 |
| \(\partial e_r/\partial\boldsymbol x\)，(A97) | \(\le9.3\times10^{-8}\) | 0.5–8.6 |

---

## 9. 嵌入 DP-MPC（逐式）

### 9.1 现有递推

`LateralMpc::update` 用增广状态 \(\boldsymbol z_k=[\boldsymbol e_k;\ \delta_{k-1}]\in\mathbb R^7\)，
\(\boldsymbol e_k=\boldsymbol x_k-\boldsymbol r_k\)（\(\boldsymbol r_k\) 为状态参考，路径跟踪时为零）：

\[
\boldsymbol z_{k+1}=\tilde A\boldsymbol z_k+\tilde B u_k+\tilde{\boldsymbol d}_k,\qquad
\tilde A=\begin{bmatrix}A_d&0\\0&0\end{bmatrix},\quad
\tilde B=\begin{bmatrix}B_d\\1\end{bmatrix},\quad
\tilde{\boldsymbol d}_k=\begin{bmatrix}\boldsymbol f_k\\0\end{bmatrix},
\tag{A98}
\]

\(\boldsymbol f_k=E_{\rho,d}\rho_k+E_{\dot\rho,d}\dot\rho_k+A_d\boldsymbol r_k-\boldsymbol r_{k+1}\)（代码中的
`disturbance`）。阶段代价
\(\boldsymbol e_k^TQ\boldsymbol e_k+Ru_k^2+R_\Delta(u_k-z_{k,7})^2\)，终端 \(\boldsymbol e_N^TQ_f\boldsymbol e_N\)。
值函数 \(V_k(\boldsymbol z)=\boldsymbol z^TP_k\boldsymbol z+2\boldsymbol p_k^T\boldsymbol z+\text{常数}\)。

由 \(V_{k+1}\) 推 \(V_k\)：对 \(u\) 求导置零，

\[
\begin{aligned}
\mathrm{den}&=R+R_\Delta+\tilde B^TP\tilde B,\qquad
\boldsymbol\lambda^T=\tilde B^TP\tilde A-R_\Delta\boldsymbol\epsilon_7^T,\qquad
\mathrm{aff}=\tilde B^T(P\tilde{\boldsymbol d}+\boldsymbol p),\\
u^\star&=-\frac{\boldsymbol\lambda^T\boldsymbol z+\mathrm{aff}}{\mathrm{den}},\\
P_k&=\tilde A^TP\tilde A+\operatorname{diag}(Q,R_\Delta)-\frac{\boldsymbol\lambda\boldsymbol\lambda^T}{\mathrm{den}},\qquad
\boldsymbol p_k=\tilde A^T(P\tilde{\boldsymbol d}+\boldsymbol p)-\frac{\boldsymbol\lambda\,\mathrm{aff}}{\mathrm{den}},
\end{aligned}
\tag{A99}
\]

\(P,\boldsymbol p\) 指 \(P_{k+1},\boldsymbol p_{k+1}\)，\(\boldsymbol\epsilon_7\) 为第 7 个单位向量。与代码的对应：
`valueMatrix`=\(P\)，`valueLinear`=\(\boldsymbol p\)，`denominator`=den，`rowGain`=\(\boldsymbol\lambda\)，
`affine`=aff，`nextMatrix`/`nextLinear`=\(P_k/\boldsymbol p_k\)。

### 9.2 加入方向项（时变秩一状态代价）

\(\boldsymbol x_k=\boldsymbol e_k+\boldsymbol r_k\)，故

\[
\boldsymbol c_k^T\boldsymbol x_k+d_k=\boldsymbol c_k^T\boldsymbol e_k+\hat d_k,\qquad
\hat d_k=d_k+\boldsymbol c_k^T\boldsymbol r_k .
\tag{A100}
\]

展开平方：

\[
w_e(\boldsymbol c_k^T\boldsymbol e_k+\hat d_k)^2
=\boldsymbol e_k^T(w_e\boldsymbol c_k\boldsymbol c_k^T)\boldsymbol e_k+2(w_e\hat d_k\boldsymbol c_k)^T\boldsymbol e_k+w_e\hat d_k^2 .
\tag{A101}
\]

与 \(V_k=\boldsymbol z^TP_k\boldsymbol z+2\boldsymbol p_k^T\boldsymbol z\) 的形式对齐，只需

\[
\boxed{
P_k[1{:}6,1{:}6]\mathrel{+}=w_e\boldsymbol c_k\boldsymbol c_k^T,\qquad
\boldsymbol p_k[1{:}6]\mathrel{+}=w_e\hat d_k\boldsymbol c_k,
}
\tag{A102}
\]

\(k=1,\dots,N-1\) 在循环里加，\(k=N\) 加进终端初值。它不含 \(u\)，不影响 den、\(\boldsymbol\lambda\)、aff。

### 9.3 加入方向变化率项（状态–输入交叉代价）

记 \(y_k=\boldsymbol c_k^T\boldsymbol e_k+\hat d_k\)，误差动态 \(\boldsymbol e_{k+1}=A_d\boldsymbol e_k+B_du_k+\boldsymbol f_k\)。
代入 (A79)：

\[
e_{\omega,k}=\frac{y_{k+1}-y_k}{\Delta t}
=\frac{\boldsymbol c_{k+1}^T(A_d\boldsymbol e_k+B_du_k+\boldsymbol f_k)+\hat d_{k+1}-\boldsymbol c_k^T\boldsymbol e_k-\hat d_k}{\Delta t}.
\]

按 \(\boldsymbol e_k\)、\(u_k\)、常数整理：

\[
\boxed{
e_{\omega,k}=\boldsymbol g_k^T\boldsymbol e_k+h_ku_k+m_k,\qquad
\boldsymbol g_k=\frac{A_d^T\boldsymbol c_{k+1}-\boldsymbol c_k}{\Delta t},\quad
h_k=\frac{\boldsymbol c_{k+1}^TB_d}{\Delta t},\quad
m_k=\frac{\boldsymbol c_{k+1}^T\boldsymbol f_k+\hat d_{k+1}-\hat d_k}{\Delta t}.
}
\tag{A103}
\]

记 \(\tilde{\boldsymbol g}_k=[\boldsymbol g_k;0]\)。阶段 \(k\) 的总代价对 \((\boldsymbol z,u)\) 写成

\[
\begin{aligned}
J(\boldsymbol z,u)={}&\boldsymbol z^T\bigl[\tilde A^TP\tilde A+\operatorname{diag}(Q,R_\Delta)+w_d\tilde{\boldsymbol g}\tilde{\boldsymbol g}^T\bigr]\boldsymbol z
+2\boldsymbol z^T\bigl[\tilde A^T(P\tilde{\boldsymbol d}+\boldsymbol p)+w_dm\tilde{\boldsymbol g}\bigr]\\
&+u^2\bigl[\mathrm{den}+w_dh^2\bigr]
+2u\bigl[(\boldsymbol\lambda+w_dh\tilde{\boldsymbol g})^T\boldsymbol z+\mathrm{aff}+w_dhm\bigr]+\text{常数}.
\end{aligned}
\tag{A104}
\]

其中 \(u\) 的二次项、交叉项、一次项分别来自
\(w_d(\tilde{\boldsymbol g}^T\boldsymbol z+hu+m)^2\) 展开的 \(w_dh^2u^2\)、\(2w_dhu\,\tilde{\boldsymbol g}^T\boldsymbol z\)、\(2w_dhmu\)。
记

\[
\mathrm{den}'=\mathrm{den}+w_dh_k^2,\qquad
\boldsymbol\lambda'=\boldsymbol\lambda+w_dh_k\tilde{\boldsymbol g}_k,\qquad
\mathrm{aff}'=\mathrm{aff}+w_dh_km_k .
\tag{A105}
\]

对 \(u\) 配方：

\[
u^\star=-\frac{\boldsymbol\lambda'^T\boldsymbol z+\mathrm{aff}'}{\mathrm{den}'},
\tag{A106}
\]

代回 (A104) 即得新的值函数：

\[
\boxed{
\begin{aligned}
P_k&=\tilde A^TP\tilde A+\operatorname{diag}(Q,R_\Delta)+w_d\tilde{\boldsymbol g}_k\tilde{\boldsymbol g}_k^T-\frac{\boldsymbol\lambda'\boldsymbol\lambda'^T}{\mathrm{den}'},\\
\boldsymbol p_k&=\tilde A^T(P\tilde{\boldsymbol d}+\boldsymbol p)+w_dm_k\tilde{\boldsymbol g}_k-\frac{\boldsymbol\lambda'\,\mathrm{aff}'}{\mathrm{den}'}.
\end{aligned}}
\tag{A107}
\]

\(k=0,\dots,N-1\) 都要加（\(k=0\) 时 \(h_0u_0\) 直接影响当前指令）。前向仿真不变，仍用
\(u=-(\text{gain}\cdot\boldsymbol z+\text{ff})\) 再钳位。

**核对。** 随机 \(\boldsymbol c_k,d_k\)、随机方向项与变化率项、非零曲率序列、状态参考取零，去掉限幅后，
把 DP 的 40 步指令与稠密最小二乘（把所有状态写成 \(u_0,\dots,u_{N-1}\) 的仿射函数后直接求解）对比，
最大差 \(3.5\times10^{-16}\)。

### 9.4 代码改动位置

在 `LateralMpc::update` 的反向循环里，`rowGain[6] -= config_.steeringRateWeight;` 之后、
`gain[reverse] = rowGain;` 之前插入变化率项 (A103)、(A105)：

```cpp
Vector<kAugmentedStates> rateRow{};
double rateOffset = 0.0;
if (cost != nullptr && cost->rateWeight > 0.0) {
    const auto& c0 = cost->rows[reverse];
    const auto& c1 = cost->rows[reverse + 1];
    double h = 0.0;
    double m = cost->offsets[reverse + 1] - cost->offsets[reverse];
    for (std::size_t i = 0; i < kPlantStates; ++i) {
        m += c1[i] * nextReference[i] - c0[i] * reference[i];
        rateRow[i] = -c0[i];
        for (std::size_t j = 0; j < kPlantStates; ++j) {
            rateRow[i] += ad_[j][i] * c1[j];
        }
        rateRow[i] /= config_.sampleTime;
        h += c1[i] * bd_[i];
        m += c1[i] * disturbance[i];
    }
    h /= config_.sampleTime;
    rateOffset = m / config_.sampleTime;
    denominator += cost->rateWeight * h * h;
    affine += cost->rateWeight * h * rateOffset;
    for (std::size_t i = 0; i < kAugmentedStates; ++i) {
        rowGain[i] += cost->rateWeight * h * rateRow[i];
    }
}
```

`nextMatrix` 加完 `stateWeight` 后补 \(w_d\tilde{\boldsymbol g}\tilde{\boldsymbol g}^T\)（`rateRow` 的外积），`nextLinear`
补 \(w_dm\tilde{\boldsymbol g}\)（`rateOffset * rateRow`）；两者再减去 `rowGain` 项时用的已是 (A105) 修改后
的量，与 (A107) 一致。方向项 (A102) 在 `valueMatrix = nextMatrix;` 之前对 `reverse >= 1` 加入；
终端 \(k=N\) 在循环前加进 `valueMatrix`/`valueLinear` 的初值。

### 9.5 线性化点（实时迭代）

1. \(\bar{\boldsymbol x}_0\) 取当前测量的 \(\boldsymbol x_c\)。
2. \(k=1,\dots,N-1\) 取上一周期预测状态平移一步 \(\bar{\boldsymbol x}_k=\hat{\boldsymbol x}^{\,\mathrm{prev}}_{k+1}\)，
   \(\bar{\boldsymbol x}_N=\hat{\boldsymbol x}^{\,\mathrm{prev}}_N\)。上一周期的第 \(k+1\) 步参考点与本周期第 \(k\) 步
   参考点一阶重合（\(s_0\) 每周期约前进 \(U\Delta t\)）。
3. 首个周期、重置或换路径后没有上一周期预测：先不带 AFG 解一次（不提交指令），用它的预测作名义轨迹。
4. 每周期线性化一次就够：\(w_e=300\)、\(w_d=1000\) 时改成每周期线性化 3 次，变道工况各指标完全相同，
   恢复工况只在第 4 位有效数字上不同（\(r_2\) 峰值 0.1972→0.1971 rad/s）。11.3 节的发散工况迭代 3 次
   也照样发散，说明问题不在线性化。

### 9.6 转角速率饱和守护

9.1 节的递推不知道转角限幅，前向仿真才钳位。计划中的转角速率大面积顶到限幅时，钳位后的轨迹与递推
假设的轨迹不再一致，闭环可能发散（11.3 节）。守护规则只改转角速率权重 \(R_\Delta\)，不碰 AFG 权重。

本次计划的转角序列为 \(u_0,\dots,u_{N-1}\)，\(u_{-1}\) 为上一周期实际输出。前 \(W\) 步中速率饱和的比例：

\[
\boxed{
\sigma=\frac1W\sum_{j=0}^{W-1}\mathbf 1\bigl[|u_j-u_{j-1}|\ge0.999\,\dot\delta_{\max}\Delta t\bigr].
}
\tag{A107a}
\]

记求解器实际使用 \(R_{\Delta,\mathrm{eff}}=\mu R_\Delta\)。每周期：

\[
\boxed{
\sigma>\sigma_{\mathrm{th}}\ \Rightarrow\ \mu\leftarrow2\mu\ \text{并重解（每周期至多 3 次）};\qquad
\text{周期结束}\ \mu\leftarrow\max(1,\ 0.9\mu).
}
\tag{A107b}
\]

取 \(W=10\)（0.5 s）、\(\sigma_{\mathrm{th}}=0.3\)。不饱和时 \(\mu=1\)，递推与原来逐位相同；饱和时 \(R_\Delta\)
变大，计划自己就避开限幅，钳位前后的轨迹重新一致。它是对现有 MPC 的修正，与 AFG 无关：不加 AFG 时它
同样消除了基线的高速发散。

---

## 10. 接口与实现（AFG 与 MPC 分离）

### 10.1 模块边界

```
DemoSession::step
  ├─ 测量 x_c,0、弧长 s_0、车速 U
  ├─ 名义轨迹 x̄_k（上一周期预测平移；首周期为无 AFG 预测）
  ├─ TrailerFlowGuidance::linearize(path, U, s_k, x̄_k)   ← 只用几何与 (K11)
  │      → MpcOutputCost{ c_k, d_k, w_e = W_v U², w_d = W_a U² }
  └─ LateralMpc::update(x_c,0, 曲率预瞄, 状态参考, &cost) ← 模型 (K38) 不变
         ├─ 计划转角速率饱和 σ > 0.3 时 R_Δ 加倍重解（9.6 节）
         → δ_0, 预测轨迹（存给下一周期）
```

AFG 模块不持有、不读取 \(A_d,B_d\)；变化率项需要的模型量由 MPC 在 DP 内部自己代入。

### 10.2 头文件草案

```cpp
namespace truck_model {

// y_k = rows[k] . x_k + offsets[k], k = 0..horizon, x_k in plant coordinates.
// Adds sum_{k=1..N} levelWeight*y_k^2 + sum_{k=0..N-1} rateWeight*((y_{k+1}-y_k)/dt)^2.
struct MpcOutputCost {
    std::vector<Vector<6>> rows;
    std::vector<double> offsets;
    double levelWeight{};
    double rateWeight{};
};

enum class TrailerFlowVelocity { predictedSlip, zeroSlip };
enum class TrailerFlowGuide { path, kinematicOfftracking, calibratedOfftracking };

struct TrailerFlowGuidanceConfig {
    double flowAcceleration{0.2};
    double boundaryLayerHalfWidth{0.3};
    double trackingPointBehindAxle{0.0};
    TrailerFlowVelocity velocity{TrailerFlowVelocity::predictedSlip};
    TrailerFlowGuide guide{TrailerFlowGuide::path};
    double highSpeedOfftracking{0.0};
    // (A81a): W_v [s^2/m^2] on U*e_w, W_a [s^4/m^2] on U*e_omega.
    double lateralVelocityWeight{0.444};
    double lateralAccelerationWeight{4.44};

    [[nodiscard]] std::string validationError() const;
};

// (A107a)-(A107b), lives in MpcConfig; disabled reproduces today's solver.
struct SteeringSaturationGuard {
    bool enabled{false};
    std::size_t window{10};
    double threshold{0.3};
    std::size_t maxDoublings{3};
    double decay{0.9};
};

struct TrailerFlowSample {
    double arcLength{};
    double lateralOffset{};
    double guideOffset{};
    double flowAngle{};
    double slipAngle{};
    double directionError{};
};

class TrailerFlowGuidance {
public:
    TrailerFlowGuidance(const Parameters& vehicle, TrailerFlowGuidanceConfig config);

    // referenceArcLength[k] = s_0 + k*U*dt and nominal[k] = x̄_k for k = 0..N.
    [[nodiscard]] MpcOutputCost linearize(
        const ReferencePath& path,
        double speed,
        const std::vector<double>& referenceArcLength,
        const std::vector<Vector<6>>& nominal,
        std::vector<TrailerFlowSample>* samples = nullptr) const;
};

}  // namespace truck_model
```

`LateralMpc::update` 增加可选参数 `const MpcOutputCost* cost = nullptr`，并拆出一个不改
`previousSteering_` 的 `solve(...) const` 供 9.5 节第 3 步使用。`cost == nullptr` 时行为与现在逐位相同。

### 10.3 每周期算法

对 \(k=0,\dots,N\)：

1. 取参考点 \(s_k\)、\(\rho_k\)、\(\theta_{\mathrm{ref},k}\)、\(\boldsymbol p_{\mathrm{ref},k}\)、\(\boldsymbol n_{\mathrm{ref},k}\)。
2. 由 \(\bar{\boldsymbol x}_k\) 按 (A59)、(A62) 求 \(\theta_1,\theta_2,\boldsymbol p_T\)。
3. 在 \([s_k-d_1-\ell_T-w,\ s_k-d_1-\ell_T+w]\) 内投影得 \(s_Q\)（\(w\) 取 \(\max(5\,\mathrm m,\ 2|e_y|)\) 量级，
   并以上一个 \(k\) 的 \(s_Q\) 为初值），由 (A20) 得 \(S_y\)，取路径量与 (A63) 的角差。
4. 取引导线量 \(S_{\mathrm{ref}},S_{\mathrm{ref}}',\theta_g,\theta_g'\)，由 (A58) 得 \(\tilde S_y\)。
5. 由 (A2)、(A66) 或 (A68)、(A69) 求 \(v_{T,y2},\beta_T\)。
6. 由 (A34)–(A36) 求 \(\Gamma,\Gamma'\)。
7. 由 (A74) 求 \(e_{w,k}\)，由 (A85)–(A92) 求 \(\boldsymbol c_k\)，由 (A82) 求 \(d_k\)。

输出 \(\{\boldsymbol c_k,d_k\}\) 与 \(w_e=W_vU^2\)、\(w_d=W_aU^2\)。计算量为每周期 \(N+1\) 次有界投影加闭式
雅可比，DP 每步多 \(O(7^2)\) 次乘加；守护触发时每周期最多再解 3 次。

### 10.4 边界情况

- **路径端点。** `ReferencePath::sample`/`project` 在 \([0,\text{length}]\) 外钳位。车辆刚出发时挂车轴在
  路径起点之后约 \(d_1+L_2\)，钳位后 (A19) 不成立。AFG 模块应在起点前、终点后按端点切线直线外延
  （外延段 \(\kappa=0\)）。
- **投影落在窗口边界**或 \(D_Q\le0.1\)：该步 \(\boldsymbol c_k=\boldsymbol 0\)、\(d_k=0\)（相当于该步不加 AFG）。
- **变速重建。** `rebuildModelsForSpeed` 后 MPC 矩阵变了，AFG 不需要重建；\(U\) 与 \(\bar v\) 取构造 \(\boldsymbol x_c\)
  时用的同一车速（`currentSpeed_`），保证 (A2) 一致；\(w_e,w_d\) 每周期按 (A81a) 用这个车速换算。
- **铰接角跟踪实验。** 该实验把路径权重置零，应同时关闭 AFG。

### 10.5 日志

每周期至少记录 \(k=0\) 与 \(k=N\) 的 \(S_y,\tilde S_y,\Gamma,\beta_T,e_w\)，第 0 步的 \(\varepsilon_a\)，守护系数
\(\mu\) 与饱和比例 \(\sigma\)。还应记录无约束转角与钳位后转角之差，用于监视 11.3 节的饱和问题。

---

## 11. 参数与整定

以下数值来自第 12 章的原型闭环（演示车与演示 MPC 权重）。11.1 节是初版扫描（\(w_e=300\)、\(w_d=1000\)，
无饱和守护）；11.2–11.6 节是优化过程与结论。

### 11.1 流场参数

单次变道，15 m/s，\(w_e=300\)、\(w_d=1000\)：

| \(S_{y0}\) [m] | \(a_w\) [m/s²] | 牵引车 \(e_y\) 峰值 [m] | 挂车轴偏移峰值 [m] | \(r_2\) 峰值比 |
|---|---|---|---|---|
| 无 AFG | — | 0.049 | 0.167 | 0.809 |
| 0.05（论文） | 0.2 | 0.107 | 0.057 | 0.783 |
| 0.3 | 0.2 | 0.078 | 0.081 | 0.798 |
| 1.0 | 0.2 | 0.069 | 0.089 | 0.804 |
| 0.3 | 0.1 | 0.072 | 0.087 | 0.802 |
| 0.3 | 0.5 | 0.091 | 0.069 | 0.789 |

边界层越薄、流场加速度越大，挂车拉得越紧，牵引车让得越多。恢复工况由变化率项主导，对这两个参数
不敏感（\(r_2\) 峰值 0.196–0.199 rad/s）。

### 11.2 权重的物理单位：车速扫描

同一组权重在不同车速下的 1 m 初始偏差恢复（\(r_2\) 为挂车横摆角速度峰值，无饱和守护）。"角度权重"固定
\(w_e=300,w_d=1000\)；"物理权重"固定 \(W_v=300/15^2=1.33\)、\(W_a=1000/15^2=4.44\)，由 (A81a) 换算：

| 车速 | 无 AFG | 角度权重 | 物理权重 |
|---|---|---|---|
| 10 m/s | \(r_2\)=0.184 | 0.144 | 0.160 |
| 15 m/s | 0.258 | 0.197 | 0.197（两者相同） |
| 20 m/s | **9.4 s 折叠** | 0.279 | 0.248 |
| 22 m/s | **4.2 s 折叠** | **5.2 s 折叠** | 0.273 |

变道时挂车轴最大偏移：20 m/s 依次为 0.482、0.188、0.157 m，22 m/s 为 0.619、0.226、0.178 m。

角度权重固定时，按 (A81a) 折算到物理单位的权重随车速按 \(1/U^2\) 下降，恰好在最需要稳住挂车的高速
变弱；物理权重让 AFG 对同一横向运动的惩罚与车速无关。10 m/s 时角度权重折算后是物理权重的 2.25 倍，
所以低速时它更强。结论：固定 \(W_v,W_a\)。

### 11.3 转角钳位导致发散，以及饱和守护

**现象。** 恢复工况，15 m/s：

| 配置 | 结果 | 转角速率达到 0.45 rad/s 的时间占比 |
|---|---|---|
| \(w_e=10^4\)，现有钳位 | 5.9 s 铰接角超过 1 rad，折叠 | 73.5% |
| \(w_e=10^4\)，每周期线性化 3 次 | 同上，5.9 s 折叠 | 72.6% |
| \(w_e=10^4\)，边界层 3 m（流场近似线性） | 9.0 s 折叠 | 69.8% |
| \(w_e=10^4\)，**去掉转角限幅** | 稳定，最大转角 0.234 rad | 3.9% |
| \(w_e=3000\) | 稳定 | 7.7% |
| \(w_e=3000,w_d=1000\) | 稳定 | 6.2% |

线性分析给出同样的判断：直线、边界层内、无约束时，DP 第一步反馈的闭环谱半径在
\(w_e\in[0,10^6]\)、\(w_d\in[0,10^4]\) 内都小于 1（\(x_T=0\) 时 0.929–0.982，\(x_T=3\,\mathrm m\) 时
0.919–0.985）。所以发散不是线性化或流场非线性造成的，而是"先解无约束、再钳位"遇到 3.3 节的
非最小相位零点：要强推挂车，最优无约束解需要又大又快的转角，钳位后的轨迹与 DP 假设的轨迹不再一致。

**基线自己也会这样。** 不加 AFG 的原 MPC 在高于 17.55 m/s 临界车速时同样折叠：20、22 m/s 恢复工况分别在
9.4 s、4.2 s 折叠，转角速率饱和占比 81%、75%；被控对象的挂车质量与惯量 ×1.5（实际临界车速 12.4 m/s）
或牵引车后轴刚度 ×0.8（13.5 m/s）时，18 m/s 恢复工况也折叠（饱和 70%、65%）。所以这是钳位求解器的
问题，不是 AFG 的问题。

**两种守护的对比。** "降 AFG 权重"：计划饱和比例 \(\sigma>0.3\) 时把 AFG 权重减半重解，之后每周期恢复 0.05；
"加倍 \(R_\Delta\)"：按 (A107a)、(A107b)。表中为恢复工况的 \(r_2\) 峰值 [rad/s]：

| 工况 | 无守护 | 降 AFG 权重 | 加倍 \(R_\Delta\)（采用） |
|---|---|---|---|
| 15 m/s，\(w_e=10^4\) | 5.9 s 折叠 | 0.257（AFG 实际被关掉） | 0.190 |
| 15 m/s，\(w_e=3\times10^4\) | 4.9 s 折叠 | 0.255 | 0.181 |
| 20 m/s，无 AFG | 9.4 s 折叠 | — | 0.276 |
| 22 m/s，无 AFG | 4.2 s 折叠 | — | 0.297 |
| 20 m/s，物理权重 \(W_v=1.33,W_a=4.44\) | 0.248 | **6.9 s 折叠** | 0.200 |
| 22 m/s，同上 | 0.273 | **4.2 s 折叠** | 0.209 |
| 22 m/s，角度权重 \(w_e=300,w_d=1000\) | 5.2 s 折叠 | 4.2 s 折叠 | 0.239 |
| 15 m/s，\(w_e=300,w_d=1000\) | 0.197 | 0.258 | 0.183 |

15 m/s 变道时计划不饱和，三种做法逐位相同。

"降 AFG 权重"在高于临界车速时把 AFG 关掉了，而此时正是 AFG 在稳住挂车，于是折叠；15 m/s 时它也把
AFG 的收益吃掉。"加倍 \(R_\Delta\)"让计划自己避开限幅，所有工况稳定，还顺带降低了 \(r_2\) 峰值。

**整定规则。** 打开守护后，AFG 权重不再受钳位限制（\(w_e=3\times10^4\) 仍稳定）；用日志里的 \(\mu\) 与 \(\sigma\)
监视饱和。不打开守护时，设计工况中钳位前后转角不同的周期占比应低于 10%。

### 11.4 两个旋钮：\(W_a\) 管稳定，\(W_v\) 管偏移

15 m/s，打开守护，权重网格（"基线 + 守护"为 \(W_v=W_a=0\)）。固定 \(W_a=4.44\) 扫 \(W_v\)：

| \(W_v\) [s²/m²] | 变道牵引车 \(e_y\) 峰值 | 变道挂车轴偏移 | 恢复 \(r_2\) 峰值 | 恢复牵引车 RMS | 弯道牵引车偏差 | 弯道 \(r_2\) 峰值比 |
|---|---|---|---|---|---|---|
| 0 | 0.073 | 0.090 | 0.184 | 0.431 | +0.002 | 0.932 |
| 0.444 | 0.075 | 0.087 | 0.183 | 0.432 | +0.012 | 0.931 |
| 1.33 | 0.078 | 0.081 | 0.183 | 0.433 | +0.029 | 0.931 |
| 4.44 | 0.088 | 0.066 | 0.183 | 0.436 | +0.074 | 0.931 |

固定 \(W_v=0.444\) 扫 \(W_a\)：

| \(W_a\) [s⁴/m²] | 变道牵引车 \(e_y\) 峰值 | 变道挂车轴偏移 | 恢复 \(r_2\) 峰值 | 恢复牵引车 RMS | 弯道牵引车偏差 | 弯道 \(r_2\) 峰值比 |
|---|---|---|---|---|---|---|
| 基线 + 守护 | 0.049 | 0.167 | 0.223 | 0.394 | +0.016 | 0.962 |
| 0 | 0.052 | 0.155 | 0.221 | 0.395 | +0.028 | 0.961 |
| 1.48 | 0.059 | 0.106 | 0.213 | 0.397 | +0.019 | 0.944 |
| 4.44 | 0.075 | 0.087 | 0.183 | 0.432 | +0.012 | 0.931 |
| 13.3 | 0.098 | 0.074 | 0.146 | 0.503 | +0.006 | 0.916 |
| 44.4 | 0.119 | 0.052 | 0.097 | 0.679 | +0.024 | 0.893 |

（长度单位 m，角速度 rad/s。）

- \(W_v\) 几乎不改变 \(r_2\) 峰值，只换来挂车偏移的减小，代价是弯道里牵引车偏向弯内（4.44 时 7.4 cm）。
  这与命题 2 一致：方向项在稳态弯道与牵引车冲突。
- \(W_a\) 单调地压低 \(r_2\) 峰值与挂车偏移，弯道偏差始终在 3 cm 以内（命题 1：变化率项没有稳态冲突），
  代价是牵引车回正变慢。
- 所以优化后以 \(W_a\) 为主：它决定"挂车横摆角速度限制得多紧"；\(W_v\) 取小值，只在需要减小挂车偏移时加大。

### 11.5 与现有铰接角权重的关系

现有 `stateWeight` 对 \(\phi\) 的权重为 20，它把铰接角往零拉，本身在弯道里引入牵引车偏差。15 m/s、打开守护：

| 配置 | \(Q_\phi\) | 恢复 \(r_2\) 峰值 | 变道挂车轴偏移 | 弯道牵引车偏差 |
|---|---|---|---|---|
| 基线 + 守护 | 20 / 5 / 0 | 0.223 / 0.225 / 0.225 | 0.167 / 0.169 / 0.170 | +0.016 / +0.009 / +0.006 |
| 平衡预设 | 20 / 5 / 0 | 0.183 / 0.184 / 0.184 | 0.087 / 0.088 / 0.088 | +0.012 / +0.009 / +0.008 |

\(Q_\phi\) 几乎不影响挂车指标：现有铰接角权重并不能稳住挂车，挂车稳定性要靠 AFG。降低 \(Q_\phi\) 只把弯道偏差
减小 0.4–1 cm，可选，不是必需。

### 11.6 推荐预设

| 参数 | 取值 | 说明 |
|---|---|---|
| \(a_w\) | 0.2 m/s² | 同论文 |
| \(S_{y0}\) | 0.3 m | 论文 0.05 m 是 1 m/s 倒车用的，见 4.7 节 |
| \(\bar v\) | 当前车速 | |
| \(x_T\) | 0 | 挂车轴，见 3.3 节 |
| 速度方向 | 预测侧偏 (A66) | 零侧偏只用于低速 |
| 零线 | 路径本身 | 见 5.4、5.5 节 |
| 饱和守护 | 打开，\(W=10\)、\(\sigma_{\mathrm{th}}=0.3\)、至多 3 次、衰减 0.9 | 9.6 节 |
| 线性化 | 每周期 1 次 | 9.5 节 |

| 预设 | \(W_v\) [s²/m²] | \(W_a\) [s⁴/m²] | 允许误差（\(W=1/\varepsilon_{\max}^2\)） | 15 m/s 时 \(w_e\)、\(w_d\) |
|---|---|---|---|---|
| 平衡 | 0.444 | 4.44 | 1.5 m/s、0.47 m/s² | 100、1000 |
| 强 | 0.444 | 13.3 | 1.5 m/s、0.27 m/s² | 100、3000 |

与初版（\(w_e=300,w_d=1000\)，无守护）相比：方向项权重降到三分之一（弯道偏差 +0.029→+0.012 m），
权重改为物理单位（22 m/s 不再发散），并加了饱和守护。

---

## 12. 闭环原型结果

**原型。** Python 逐行复刻 `buildDynamicModel`、`buildErrorModel`、ZOH 离散化与 `LateralMpc`
（包括转角幅值与速率钳位），复刻模型的临界车速为 17.55 m/s，与 README 一致。被控对象是线性
(K27)（Studio 的"真值"也是它），按 `DemoSession::step` 积分位姿并每周期做最近点投影。
每次仿真车速恒定（10、15、18、20、22 m/s；演示车临界车速 17.55 m/s），\(\Delta t=0.05\,\mathrm s\)，\(N=40\)，
演示 MPC 权重（`stateWeight` {18, 0.8, 35, 1.5, 20, 1}，终端 ×2.5，\(R=30\)，\(R_\Delta=10^4\)，
\(|\delta|\le0.35\)，\(|\dot\delta|\le0.45\)）。

**模型失配。** 只改被控对象的参数，MPC 与 AFG 仍用标称参数：挂车质量与惯量 ×1.5（实际临界车速
12.4 m/s），牵引车后轴侧偏刚度 ×0.8（13.5 m/s）。

**工况。**

- 变道：直线 60 m 后，曲率 \(\kappa(s)=A\sin(2\pi(s-60)/60)\)，\(A=2\pi\cdot3.5/60^2=6.11\times10^{-3}\,\mathrm{m^{-1}}\)，
  横移 3.5 m，峰值侧向加速度 1.37 m/s²。双变道在 \(s=150\,\mathrm m\) 处反向再变一次。
- 弯道：直线 60 m → 回旋线 40 m → 半径 100 m 圆弧 120 m → 回旋线 40 m → 直线；侧向加速度 2.25 m/s²。
- 恢复：直线，初值 \(e_y=1\,\mathrm m\)、\(e_\psi=0.08\,\mathrm{rad}\)（Studio 默认初值）。

挂车轴偏移由被控对象的真实位姿投影得到；"\(r_2\) 峰值比"为挂车与牵引车横摆角速度峰值之比；
"整车最大横向偏差"取牵引车质心与挂车轴两者偏离路径的较大值。四种配置：原基线；基线 + 饱和守护；
平衡预设（\(W_v=0.444,W_a=4.44\)）与强预设（\(W_v=0.444,W_a=13.3\)），后两者都打开守护（11.6 节）。

### 12.1 恢复工况：车速与模型失配

1 m 初始偏差恢复，单元格为"挂车横摆角速度峰值 [rad/s]（铰接角峰值 [rad]）"：

| 工况 | 原基线 | 基线 + 守护 | 平衡 | 强 |
|---|---|---|---|---|
| 10 m/s | 0.184（0.167） | 0.178（0.160） | 0.154（0.139） | 0.130（0.118） |
| 15 m/s | 0.258（0.188） | 0.223（0.161） | 0.183（0.135） | 0.146（0.108） |
| 20 m/s | **9.4 s 折叠** | 0.276（0.177） | 0.201（0.130） | 0.156（0.102） |
| 22 m/s | **4.2 s 折叠** | 0.296（0.184） | 0.209（0.131） | 0.161（0.102） |
| 18 m/s，挂车 ×1.5 | **9.8 s 折叠** | 0.289（0.201） | 0.210（0.153） | 0.162（0.120） |
| 18 m/s，\(C_{1r}\)×0.8 | **5.9 s 折叠** | 0.252（0.198） | 0.189（0.150） | 0.147（0.118） |

牵引车横向误差 RMS [m]：

| 工况 | 原基线 | 基线 + 守护 | 平衡 | 强 |
|---|---|---|---|---|
| 10 m/s | 0.263 | 0.270 | 0.287 | 0.315 |
| 15 m/s | 0.361 | 0.394 | 0.432 | 0.503 |
| 20 m/s | — | 0.517 | 0.623 | 0.745 |
| 22 m/s | — | 0.569 | 0.711 | 0.861 |
| 18 m/s，挂车 ×1.5 | — | 0.473 | 0.560 | 0.676 |
| 18 m/s，\(C_{1r}\)×0.8 | — | 0.472 | 0.554 | 0.667 |

### 12.2 变道：车速与模型失配

3.5 m 变道。变道时转角不饱和，"基线 + 守护"与原基线逐位相同，不再单列。单元格为
"牵引车 \(e_y\) 峰值 / 挂车轴偏移峰值 [m]（\(r_2\) 峰值比）"：

| 工况 | 原基线 | 平衡 | 强 |
|---|---|---|---|
| 10 m/s | 0.017 / 0.041（0.825） | 0.006 / 0.023（0.812） | 0.019 / 0.013（0.809） |
| 15 m/s | 0.049 / 0.167（0.809） | 0.075 / 0.087（0.799） | 0.098 / 0.074（0.764） |
| 20 m/s | 0.130 / 0.482（0.822） | 0.233 / 0.169（0.770） | 0.281 / 0.135（0.707） |
| 22 m/s | 0.171 / 0.619（0.833） | 0.307 / 0.193（0.801） | 0.364 / 0.154（0.731） |
| 18 m/s，挂车 ×1.5 | 0.116 / 0.689（0.866） | 0.238 / 0.396（0.865） | 0.323 / 0.383（0.792） |
| 18 m/s，\(C_{1r}\)×0.8 | 0.104 / 0.461（0.719） | 0.208 / 0.224（0.699） | 0.286 / 0.210（0.660） |

整车最大横向偏差（两数取大）在 15–22 m/s 约减半：15 m/s 0.167→0.087 m，20 m/s 0.482→0.233 m，
22 m/s 0.619→0.307 m。

### 12.3 弯道

15 m/s，半径 100 m，弧段平均值：

| 配置 | 牵引车 \(e_y\) [m] | 挂车轴偏移 [m] | \(r_2\) 峰值比 |
|---|---|---|---|
| 基线 + 守护 | +0.016 | −0.231 | 0.962 |
| 平衡 | +0.012 | −0.235 | 0.931 |
| 强 | +0.006 | −0.240 | 0.916 |

### 12.4 初版与优化版

初版指 \(w_e=300\)、\(w_d=1000\) 的角度权重、无守护：

| 指标 | 原基线 | 初版 | 平衡 | 强 |
|---|---|---|---|---|
| 15 m/s 恢复 \(r_2\) 峰值 [rad/s] | 0.258 | 0.197 | 0.183 | 0.146 |
| 15 m/s 恢复牵引车 RMS [m] | 0.361 | 0.416 | 0.432 | 0.503 |
| 15 m/s 变道 牵引车 / 挂车轴 [m] | 0.049 / 0.167 | 0.078 / 0.081 | 0.075 / 0.087 | 0.098 / 0.074 |
| 15 m/s 弯道牵引车偏差 [m] | +0.016 | +0.029 | +0.012 | +0.006 |
| 20 m/s 恢复 \(r_2\) 峰值 [rad/s] | 折叠 | 0.279 | 0.201 | 0.156 |
| 22 m/s 恢复 \(r_2\) 峰值 [rad/s] | 折叠 | 折叠 | 0.209 | 0.161 |

### 12.5 结论

1. **限制挂车横摆角速度的效果随车速增大。** 相对"基线 + 守护"，平衡预设在 10、15、20、22 m/s 把恢复工况
   \(r_2\) 峰值降低 13%、18%、27%、29%，强预设降低 27%、35%、43%、46%；铰接角峰值同步下降，转角动作
   更平缓。
2. **对模型失配稳健。** AFG 只用标称模型的预测，被控对象挂车 ×1.5 或 \(C_{1r}\)×0.8 时，18 m/s 恢复工况
   \(r_2\) 峰值仍降低 25%–44%；这两种失配下原基线折叠。
3. **整车包络变窄。** 变道时挂车轴偏移大幅减小，牵引车让出一部分精度，整车最大横向偏差约减半。
4. **弯道没有额外偏差。** 平衡预设的弯道牵引车偏差 +0.012 m，比基线的 +0.016 m 还小。
5. **代价。** 牵引车回正变慢：恢复工况横向误差 RMS 比"基线 + 守护"增加 6%–25%（平衡）或 17%–51%（强）。
6. **饱和守护是前提。** 原基线在 4 个恢复工况中折叠，所有打开守护的配置都稳定（11.3 节）。

### 12.6 消融

前六行为 15 m/s、初版权重、无守护；后三行为优化过程中的对比。

| 改动 | 结果 |
|---|---|
| 速度方向改零侧偏（弯道，\(w_e=1000\)） | 两车被推向外侧：牵引车 −0.070 m，挂车 −0.316 m |
| 变化率项换成纯运动学 \(e_r\)（变道，\(w_r=1000\)） | 挂车轴偏移 0.167→0.213 m，变差 |
| \(e_r\) 加冻结的 \(\dot{\bar\beta}\)（恢复） | 6.3 s 折叠 |
| 跟踪点改尾端 \(x_T=1\,\mathrm m\)（初版权重） | 仍稳定，\(r_2\) 峰值再降 6%；零点更慢（3.3 节），不作默认 |
| 方向权重 \(10^4\)（恢复） | 钳位下折叠，去掉限幅则稳定（11.3 节） |
| 每周期线性化 3 次（初版权重） | 与 1 次相同（9.5 节） |
| 饱和时降 AFG 权重（20、22 m/s 恢复） | 折叠（11.3 节） |
| 权重固定为角度单位（22 m/s 恢复，无守护） | 折叠（11.2 节） |
| 铰接角权重 20→0（平衡预设，弯道） | 牵引车偏差 +0.012→+0.008 m，挂车指标不变（11.5 节） |

---

## 13. 数值核对汇总

| 项目 | 方法 | 结果 |
|---|---|---|
| 模型复刻 | 特征值随车速 | 临界车速 17.55 m/s，与 README 一致 |
| 稳态偏移 (A54) | 与 \(A_p,B_p\) 稳态解对比，5 组 \((U,\kappa)\) | 四位小数一致 |
| 侧偏角 (A7)、(A53) | 同上 | \(\alpha_{1r}=0.035714a_y\)、\(\alpha_{2r}=0.020571a_y\)，一致 |
| 运动学偏移 (A46) | 与 (A41)–(A44) 逐步计算对比 | 一致（0.555587 m） |
| 稳态铰接角 (A47) | 与 \(\arcsin(L_2/R_h)\) 对比 | 一致（0.140638 rad）；网页公式 0.060631 rad |
| 外部流修正因子 (A33) | 与 (A26)–(A27) 精确构造对比 | 见 4.5 节表 |
| 雅可比 (A92)、(A97) | 中心差分 | 最大差 \(1.9\times10^{-9}\)、\(9.3\times10^{-8}\) |
| DP 递推 (A102)、(A107) | 与稠密最小二乘对比 | 最大差 \(3.5\times10^{-16}\) |
| 零点 (A15)–(A18) | Rosenbrock 系统矩阵广义特征值，参数逐项加倍 | 与闭式一致 |
| 物理单位权重 (A81a) | 15 m/s 时与对应角度权重的闭环对比 | 各指标逐位相同 |
| 饱和守护 (A107a)、(A107b) | 不饱和工况（15 m/s 变道）与原求解器对比 | 逐位相同 |
| 每周期线性化次数 | 1 次与 3 次对比 | 第 4 位有效数字以内相同 |

---

## 14. 实施清单与验收

**实现顺序：**

1. `LateralMpc`：加 `MpcOutputCost` 参数与不提交的 `solve()`；按 9.2、9.3 节改反向递推；按 9.6 节加饱和守护
   （`MpcConfig` 里的开关，默认关）。验收：
   - `cost == nullptr` 且守护关闭时与改动前逐位一致；
   - 随机代价下与稠密最小二乘一致到 \(10^{-12}\)；
   - 守护打开、不加 AFG 时，20 m/s 的 1 m 初始偏差恢复不再折叠。
2. `TrailerFlowGuidance`：按 10.3 节实现，含端点外延与投影失败处理；权重按 (A81a) 用物理单位。验收：
   - 直线、小状态时 \(\boldsymbol c_k\) 与 (A93) 一致；
   - 中心差分核对 (A92)，误差 \(<10^{-6}\)；
   - 稳态圆周上 \(e_{\omega}=0\)，\(e_w=-\Gamma(S_{ss}-S_{\mathrm{ref}})\)（命题 1、2）；
   - 符号：挂车轴在路径左侧时流场角为负（指向右）。
3. `DemoSession`：名义轨迹管理（9.5 节）、日志字段（10.5 节）、Studio 开关与参数面板（预设选择、守护开关）。
4. 闭环验收（第 12 章工况，平衡预设对比"基线 + 守护"）：
   - 15 m/s 与 20 m/s 恢复工况 \(r_2\) 峰值下降，不发散；
   - 变道整车最大横向偏差下降；
   - 弯道牵引车偏差绝对值不超过 0.03 m；
   - 两种模型失配下 18 m/s 恢复不发散；
   - 钳位前后转角不同的周期占比低于 10%。

**不在本文范围：** 倒车（线性轮胎模型不适用）；多挂车；把转角约束改成 QP。

---

## 参考文献

1. Rahman S, Gordon T, Henderson L, Gao Y, Coleman S, Kerr D. Model-free automated reversing of
   articulated heavy goods vehicles. In: Mastinu G, et al. (eds) 16th International Symposium on
   Advanced Vehicle Control (AVEC 2024). Lecture Notes in Mechanical Engineering. Springer, 2024:
   116–122. DOI: [10.1007/978-3-031-70392-8_17](https://doi.org/10.1007/978-3-031-70392-8_17)；
   本地论文集 PDF 第 138–144 页。
2. Kim J, Yim S. Automated parking system for tractor-trailer vehicle. AVEC 2024: 171–177. DOI:
   [10.1007/978-3-031-70392-8_25](https://doi.org/10.1007/978-3-031-70392-8_25)；本地论文集 PDF 第 193–199 页。
3. Mihályi L, Takács D. Investigating reversing motion of truck-semitrailer along clothoid curve.
   AVEC 2024: 686–692. DOI: [10.1007/978-3-031-70392-8_97](https://doi.org/10.1007/978-3-031-70392-8_97)；
   本地论文集 PDF 第 708–714 页。
4. Ge Z, Bruzelius F, Jacobson B. Long combination vehicles reverse strategies based on articulation
   angle gradient. AVEC 2024: 707–713. DOI:
   [10.1007/978-3-031-70392-8_100](https://doi.org/10.1007/978-3-031-70392-8_100)；本地论文集 PDF 第 729–735 页。
5. AFG 流场控制 + MPC：铰接车挂车稳定性方案（网页，多轮对话整理稿）。
   [链接](https://p9-flow-sign.byteimg.com/tos-cn-i-ik7evvg4ik/0f423e8caa0f4ce59c867ac2ff6060ae.html?lk3s=8e244e95&rcl=20261128113350EA4CD8DCFD2A80D9E447&rrcfp=1860f75c&x-expires=1796441630&x-signature=Qosw8pjZkANDNXY8TZrys0OIBow%3D)
   为带签名的临时链接，可能失效；内容要点已记录在 1.2 节。
6. Rahman S, Gordon T, Liu Q, Gao Y, Henderson L, Laine L. Artificial flow guidance method for
   combined off-tracking and stability improvement for automated articulated vehicles. Journal of
   Dynamic Systems, Measurement, and Control, 2024, 146(3). 文献 [1] 的引文 [11]，本文未读原文。
