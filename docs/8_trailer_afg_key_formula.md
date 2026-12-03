# 半挂车流场引导（AFG）代价项：关键公式与实施规格

本文是 [`9_trailer_afg_derivation.md`](9_trailer_afg_derivation.md) 的实施版：只列最终采用的方案、公式、
参数和每周期流程。每个公式都注明推导文档中的式号，推导、对比和取舍理由都在那边。两份文档的关系与
[`1_truck_model_key_formula.md`](1_truck_model_key_formula.md) / [`2_truck_model_derivation.md`](2_truck_model_derivation.md)
相同。

两条边界：

1. **AFG 与 MPC 预测模型分离。** MPC 仍用 (K38) 六状态误差模型，矩阵不改；AFG 只向求解器提供每个
   预测步的线性化输出 \(\boldsymbol c_k^T\boldsymbol x+d_k\) 和两个权重。
2. **AFG 只用运动学。** 只含几何尺寸、刚体速度传递和铰接约束 (K11)，不含质量、惯量、侧偏刚度。

---

## 0. 总览

### 0.1 每个控制周期做什么

1. 取上一周期 MPC 的预测轨迹平移一步作名义轨迹 \(\bar{\boldsymbol x}_k\)，第 0 步换成当前测量。
2. 对每个预测步 \(k=0,\dots,N\)：由 \(\bar{\boldsymbol x}_k\) 求挂车轴位置，投影到参考路径，查询流场，
   得到方向残差 \(e_{w,k}\) 及其梯度 \(\boldsymbol c_k\)。
3. MPC 在动态规划里加两项：方向项（各步 \(e_w\) 的平方）与方向变化率项（相邻两步 \(e_w\) 差分的平方）。
4. 求解；若计划的转角速率饱和过多，加大转角速率权重重解（饱和守护）。
5. 输出 \(\delta_0\)，保存预测轨迹给下一周期。

### 0.2 六个设计决定

| 决定 | 采用 | 理由（推导文档章节） |
|---|---|---|
| 跟踪点 | 挂车轴中心 | 尾端在前进时有更慢的右半平面零点（3.3） |
| 速度方向 | 由 (K11) 从预测状态取挂车轴侧偏 | 零侧偏在 15 m/s 弯道把两车推向外侧（3.2） |
| 流场 | 局部恒减速度律加边界层，零线为路径本身 | 有闭式导数；零线取法见 5.4、5.5 |
| 代价 | 方向变化率项为主，方向项为辅 | 变化率项限制挂车横摆角速度且没有稳态冲突（7.2、7.3、11.4） |
| 权重 | 物理单位，按 \(U^2\) 自动换算 | 固定角度权重在 22 m/s 发散（11.2） |
| 配套 | 转角速率饱和守护 | 现有钳位求解器饱和时发散，基线 MPC 也一样（11.3） |

### 0.3 预期效果

原型复刻现有 MPC 后的闭环结果（推导文档第 12 章），与"基线 + 饱和守护"对比；"平衡"与"强"两组预设见第 8 节：

| 工况 | 指标 | 基线 + 守护 | 平衡 | 强 |
|---|---|---|---|---|
| 15 m/s，1 m 初始偏差恢复 | 挂车横摆角速度峰值 [rad/s] | 0.223 | 0.183 | 0.146 |
| | 牵引车横向误差 RMS [m] | 0.394 | 0.432 | 0.503 |
| 20 m/s，同上 | 挂车横摆角速度峰值 [rad/s] | 0.276 | 0.201 | 0.156 |
| 15 m/s，3.5 m 变道 | 整车最大横向偏差 [m] | 0.167 | 0.087 | 0.098 |
| 20 m/s，同上 | 整车最大横向偏差 [m] | 0.482 | 0.233 | 0.281 |
| 15 m/s，R=100 m 弯道 | 弧段牵引车偏差 [m] | +0.016 | +0.012 | +0.006 |

"整车最大横向偏差"取牵引车质心与挂车轴两者偏离路径的较大值。AFG 用牵引车精度换挂车精度，整车
包络变窄；代价是牵引车回正变慢。不加守护的原基线 MPC 在 20、22 m/s 及两种模型失配下的恢复工况中折叠。

---

## 1. 符号

沿用 docs/1、docs/2：\(\boldsymbol x=[e_y,\dot e_y,e_\psi,\dot e_\psi,\phi,\dot\phi]^T\)，名义纵速 \(U\)，几何
\(a_1,b_1,d_1,a_2,b_2\)，\(L_2=a_2+b_2\)。本文新增：

| 符号 | 含义 |
|---|---|
| \(s_k=s_0+kU\Delta t\) | 第 \(k\) 步参考点弧长；\(\rho_k=\kappa(s_k)\)，\(\theta_{\mathrm{ref},k}\)、\(\boldsymbol p_{\mathrm{ref},k}\)、\(\boldsymbol n_{\mathrm{ref},k}\) 为该点的切向角、位置、左法向 |
| \(\ell_T=L_2+x_T\) | 铰接点到跟踪点距离；默认 \(x_T=0\)（挂车轴） |
| \(s_Q,\ \theta_Q,\ \kappa_Q,\ \kappa'_Q\) | 跟踪点在路径上的投影弧长、切向角、曲率、曲率导数 |
| \(S_y,\ D_Q\) | 带符号横向距离（左正），\(D_Q=1-\kappa_QS_y\) |
| \(\Delta_r,\Delta_1,\Delta_2\) | \(\theta_{\mathrm{ref},k}-\theta_Q\)，\(\theta_1-\theta_Q\)，\(\theta_2-\theta_Q\) |
| \(a_w,\ S_{y0}\) | 流场加速度、边界层半宽 |
| \(e_w\) | 方向残差 [rad] |
| \(\varepsilon_v,\ \varepsilon_a\) | 物理单位残差：横向速度误差 [m/s]、横向加速度误差 [m/s²] |
| \(W_v,\ W_a\) | 物理单位权重 [s²/m²]、[s⁴/m²] |

角度残差一律取 \(\operatorname{wrap}(\cdot)\in(-\pi,\pi]\)。

---

## 2. 跟踪点位姿

由 MPC 状态恢复两车航向（推导 (A59)）：

\[
\boxed{
\theta_1=\theta_{\mathrm{ref},k}+e_\psi,\qquad \theta_2=\theta_1-\phi .
}
\tag{G1}
\]

跟踪点位置（一阶纵向匹配，(A62)）：

\[
\boxed{
\boldsymbol p_T=\boldsymbol p_{\mathrm{ref},k}+e_y\boldsymbol n_{\mathrm{ref},k}
-d_1\begin{bmatrix}\cos\theta_1\\ \sin\theta_1\end{bmatrix}
-\ell_T\begin{bmatrix}\cos\theta_2\\ \sin\theta_2\end{bmatrix}.
}
\tag{G2}
\]

投影：求 \(s_Q\) 使 \(\boldsymbol t(s_Q)^T(\boldsymbol p_T-\boldsymbol p(s_Q))=0\)，再取（(A19)、(A20)、(A63)）

\[
\boxed{
S_y=\boldsymbol n(s_Q)^T\bigl(\boldsymbol p_T-\boldsymbol p(s_Q)\bigr),\qquad
\Delta_r=\theta_{\mathrm{ref},k}-\theta_Q,\quad
\Delta_1=\theta_1-\theta_Q,\quad
\Delta_2=\theta_2-\theta_Q .
}
\tag{G3}
\]

搜索窗取 \([s_k-d_1-\ell_T-w,\ s_k-d_1-\ell_T+w]\)，\(w\approx\max(5\,\mathrm m,2|e_y|)\)；路径起点前、终点后
按端点切线直线外延。

---

## 3. 速度

由 (D117)、(D120)、(D122)（推导 (A2)）：

\[
\boxed{
v_{y1}=\dot e_y-Ue_\psi,\qquad r_1=\dot e_\psi+U\rho_k,\qquad r_2=r_1-\dot\phi .
}
\tag{G4}
\]

跟踪点速度在挂车左向的分量，由铰接约束 (K11) 加刚体速度传递（(A66)、(A67)）：

\[
\boxed{
v_{T,y2}=v_{y1}-d_1r_1-\ell_Tr_2+U\phi
=\dot e_y-Ue_\psi-(d_1+\ell_T)\dot e_\psi+\ell_T\dot\phi+U\phi-U(d_1+\ell_T)\rho_k .
}
\tag{G5}
\]

\(x_T=0\) 时 \(v_{T,y2}=-U\alpha_{2r}\)，即 MPC 模型预测的挂车轴侧偏。速度相对挂车纵轴的夹角（(A69)）：

\[
\boxed{
\beta_T=\arctan\frac{v_{T,y2}}U .
}
\tag{G6}
\]

---

## 4. 流场

相对路径切向的流场角，局部恒减速度律加边界层（(A34)、(A35)）：

\[
\boxed{
\Gamma(S)=\begin{cases}
-\dfrac{S}{S_{y0}}\,\Gamma_b, & |S|<S_{y0},\\[3mm]
-\operatorname{sgn}(S)\arctan\dfrac{\sqrt{2a_w|S|}}{U}, & |S|\ge S_{y0},
\end{cases}
\qquad
\Gamma_b=\arctan\frac{\sqrt{2a_wS_{y0}}}{U}.
}
\tag{G7}
\]

导数（(A36)），记 \(q=\sqrt{2a_w|S|}\)：

\[
\boxed{
\Gamma'(S)=\begin{cases}
-\Gamma_b/S_{y0}, & |S|<S_{y0},\\[2mm]
-\dfrac{a_wU}{q(U^2+q^2)}, & |S|\ge S_{y0}.
\end{cases}}
\tag{G8}
\]

含义（(A31)、(A38)–(A40)）：边界层外以恒定横向减速度 \(a_w\) 靠近路径，横向接近速度
\(\sqrt{2a_w|S|}\) 与车速无关；边界层内是时间常数 \(\tau_b=\sqrt{S_{y0}/(2a_w)}\) 的一阶收敛；沿流线运动时，
流场额外要求的转动角速度不超过 \(2a_w/U\)。

---

## 5. 残差

### 5.1 方向残差

零线取路径本身时（(A74)，\(\theta_g=\theta_Q\)，\(\tilde S_y=S_y\)）：

\[
\boxed{
e_w=\operatorname{wrap}\bigl(\theta_2+\beta_T-\theta_Q-\Gamma(S_y)\bigr).
}
\tag{G9}
\]

即挂车轴速度方向与流场方向之差。小角度时 \(e_w\approx(\dot S_y-U\tan\Gamma)/U\)：实际横向速度与流场
要求横向速度之差除以车速（(A75)）。

### 5.2 梯度与线性化

在 \(\bar{\boldsymbol x}_k\) 处（(A85)、(A86)、(A89)、(A90)、(A92)）：

\[
\begin{aligned}
\boldsymbol J_S&=\bigl[\cos\Delta_r,\ 0,\ -d_1\cos\Delta_1-\ell_T\cos\Delta_2,\ 0,\ \ell_T\cos\Delta_2,\ 0\bigr],\\
\boldsymbol g_s&=\frac1{D_Q}\bigl[-\sin\Delta_r,\ 0,\ d_1\sin\Delta_1+\ell_T\sin\Delta_2,\ 0,\ -\ell_T\sin\Delta_2,\ 0\bigr],\\
\frac{\partial v_{T,y2}}{\partial\boldsymbol x}&=\bigl[0,\ 1,\ -U,\ -(d_1+\ell_T),\ U,\ \ell_T\bigr],
\qquad c_\beta=\frac1{1+(v_{T,y2}/U)^2},
\end{aligned}
\]

\[
\boxed{
\boldsymbol c_k=[0,0,1,0,-1,0]+\frac{c_\beta}U\frac{\partial v_{T,y2}}{\partial\boldsymbol x}
-\kappa_Q\boldsymbol g_s-\Gamma'(S_y)\boldsymbol J_S,
\qquad
d_k=e_w(\bar{\boldsymbol x}_k)-\boldsymbol c_k^T\bar{\boldsymbol x}_k .
}
\tag{G10}
\]

直线、小状态时退化为
\(\boldsymbol c\approx\frac1U[0,1,0,-(d_1+\ell_T),0,\ell_T]-\Gamma'[1,0,-(d_1+\ell_T),0,\ell_T,0]\)（(A93)），可作单元测试。

### 5.3 物理单位残差

\[
\boxed{
\varepsilon_{v,k}=U\,e_{w,k}\ \ [\mathrm{m/s}],\qquad
\varepsilon_{a,k}=U\,\frac{e_{w,k+1}-e_{w,k}}{\Delta t}\ \ [\mathrm{m/s^2}],\quad k=0,\dots,N-1 .
}
\tag{G11}
\]

\(\varepsilon_v\) 是挂车轴横向速度相对流场要求的误差，\(\varepsilon_a\) 是横向加速度误差；
\(\varepsilon_a/U\) 就是"挂车轴速度方向的转动角速度减流场转动率"，即挂车横摆角速度误差
（(A78)：\(e_\omega=r_2+\dot\beta_T-\omega_w\)）。限制挂车横摆角速度的是 \(\varepsilon_a\) 这一项。

---

## 6. 代价

\[
\boxed{
J_{\mathrm{AFG}}=\sum_{k=1}^{N}W_v\,\varepsilon_{v,k}^2+\sum_{k=0}^{N-1}W_a\,\varepsilon_{a,k}^2
=\sum_{k=1}^{N}w_e\,e_{w,k}^2+\sum_{k=0}^{N-1}w_d\left(\frac{e_{w,k+1}-e_{w,k}}{\Delta t}\right)^2,
\qquad w_e=W_vU^2,\quad w_d=W_aU^2 .
}
\tag{G12}
\]

（(A81)、(A81a)。）\(W_v,W_a\) 不随车速变；车速变了，求解器里用的 \(w_e,w_d\) 自动按 \(U^2\) 换算。
\(k=0\) 的方向项只含测量状态，是常数，不加；\(k=0\) 的变化率项含 \(u_0\)，必须加。

两个权重分工明确（推导 11.4 节）：

- \(W_a\) 管**稳定**：限制挂车横摆角速度，稳态圆周上恒为零，不与牵引车路径项冲突（命题 1）。
- \(W_v\) 管**挂车偏移**：把挂车轴往路径上拉；稳态弯道里与牵引车路径项折中，牵引车会偏向弯内（命题 2）。

---

## 7. 动态规划递推的改动

现有 `LateralMpc` 的增广状态 \(\boldsymbol z_k=[\boldsymbol e_k;\delta_{k-1}]\)，\(\boldsymbol e_k=\boldsymbol x_k-\boldsymbol r_k\)，
值函数 \(V_k=\boldsymbol z^TP_k\boldsymbol z+2\boldsymbol p_k^T\boldsymbol z\)，原递推量 den、\(\boldsymbol\lambda\)（`rowGain`）、aff 见推导 (A99)。
\(\boldsymbol f_k\) 为代码中的 `disturbance`，\(\boldsymbol r_k\) 为状态参考（路径跟踪时为零）。

**方向项**，\(k=1,\dots,N-1\) 在反向循环里加，\(k=N\) 加进终端初值（(A100)–(A102)）：

\[
\boxed{
P_k[1{:}6,1{:}6]\mathrel{+}=w_e\boldsymbol c_k\boldsymbol c_k^T,\qquad
\boldsymbol p_k[1{:}6]\mathrel{+}=w_e\hat d_k\boldsymbol c_k,\qquad
\hat d_k=d_k+\boldsymbol c_k^T\boldsymbol r_k .
}
\tag{G13}
\]

**方向变化率项**，\(k=0,\dots,N-1\)。先算（(A103)）

\[
\boxed{
\boldsymbol g_k=\frac{A_d^T\boldsymbol c_{k+1}-\boldsymbol c_k}{\Delta t},\qquad
h_k=\frac{\boldsymbol c_{k+1}^TB_d}{\Delta t},\qquad
m_k=\frac{\boldsymbol c_{k+1}^T\boldsymbol f_k+\hat d_{k+1}-\hat d_k}{\Delta t},
}
\tag{G14}
\]

记 \(\tilde{\boldsymbol g}_k=[\boldsymbol g_k;0]\)，在求增益之前修改（(A105)）

\[
\boxed{
\mathrm{den}\mathrel{+}=w_dh_k^2,\qquad
\boldsymbol\lambda\mathrel{+}=w_dh_k\tilde{\boldsymbol g}_k,\qquad
\mathrm{aff}\mathrel{+}=w_dh_km_k ,
}
\tag{G15}
\]

值函数更新里再补两项（(A107)）：

\[
\boxed{
P_k\mathrel{+}=w_d\tilde{\boldsymbol g}_k\tilde{\boldsymbol g}_k^T,\qquad
\boldsymbol p_k\mathrel{+}=w_dm_k\tilde{\boldsymbol g}_k ,
}
\tag{G16}
\]

随后照常减去 \(\boldsymbol\lambda\boldsymbol\lambda^T/\mathrm{den}\) 与 \(\boldsymbol\lambda\,\mathrm{aff}/\mathrm{den}\)（用的已是 (G15) 修改后的量）。
前向仿真不变。代码插入位置与 C++ 片段见推导 9.4 节；改动后与稠密最小二乘解一致到 \(3.5\times10^{-16}\)。

---

## 8. 参数与预设

| 参数 | 取值 | 说明 |
|---|---|---|
| 跟踪点 \(x_T\) | 0（挂车轴） | |
| 速度方向 | (G5)，预测侧偏 | 零侧偏只用于低速 |
| 零线 | 路径本身 | 稳态弯道为主时可考虑标定偏移，见推导 5.4、5.5 |
| \(a_w\) | 0.2 m/s² | 同论文 |
| \(S_{y0}\) | 0.3 m | 论文的 0.05 m 用于 1 m/s 倒车；高速时边界层太薄会让牵引车让得过多 |
| 线性化 | 每周期 1 次 | 3 次与 1 次结果相同 |

权重预设（Bryson 含义 \(W=1/\varepsilon_{\max}^2\)）：

| 预设 | \(W_v\) [s²/m²] | \(W_a\) [s⁴/m²] | 允许误差 \(\varepsilon_{v,\max}\)、\(\varepsilon_{a,\max}\) | 15 m/s 时 \(w_e\)、\(w_d\) |
|---|---|---|---|---|
| 平衡 | 0.444 | 4.44 | 1.5 m/s、0.47 m/s² | 100、1000 |
| 强 | 0.444 | 13.3 | 1.5 m/s、0.27 m/s² | 100、3000 |

调整方向：要更强地限制挂车横摆角速度，加大 \(W_a\)（牵引车回正变慢）；要减小挂车偏移，加大 \(W_v\)
（弯道中牵引车偏内）。两组预设都在演示 MPC 权重下得到；若基础权重 `stateWeight` 改动较大，需按第 12 节
的工况重新确认。

---

## 9. 转角速率饱和守护

现有求解器先解无约束问题再钳位转角。计划中的转角速率大面积顶到限幅时，钳位后的轨迹与动态规划假设的
轨迹不一致，闭环可能发散；原基线 MPC 在高于临界车速时也会这样（推导 11.3 节）。守护规则（(A107a)、(A107b)）：

\[
\boxed{
\sigma=\frac1W\sum_{j=0}^{W-1}\mathbf 1\bigl[|u_j-u_{j-1}|\ge0.999\,\dot\delta_{\max}\Delta t\bigr],\qquad
\sigma>\sigma_{\mathrm{th}}\Rightarrow\mu\leftarrow2\mu\ \text{并重解},\qquad
R_{\Delta,\mathrm{eff}}=\mu R_\Delta .
}
\tag{G17}
\]

\(u_j\) 是本次计划的转角序列，\(u_{-1}\) 是上一周期实际输出。取 \(W=10\)（0.5 s）、\(\sigma_{\mathrm{th}}=0.3\)，
每周期最多加倍 3 次；进入下一周期前 \(\mu\leftarrow\max(1,\,0.9\mu)\)。不饱和时 \(\mu=1\)，求解器与原来完全相同。

**不要**用"饱和时降低 AFG 权重"代替它：高于临界车速时正是 AFG 在稳住挂车，降权重会让闭环折叠
（推导 11.3 节对比）。

---

## 10. 每周期流程

1. 测量 \(\boldsymbol x_{c,0}\)、路径弧长 \(s_0\)、车速 \(U\)；令 \(w_e=W_vU^2\)、\(w_d=W_aU^2\)。
2. 名义轨迹：\(\bar{\boldsymbol x}_0=\boldsymbol x_{c,0}\)；\(\bar{\boldsymbol x}_k=\hat{\boldsymbol x}^{\,\mathrm{prev}}_{k+1}\)（\(k=1,\dots,N-1\)），
   \(\bar{\boldsymbol x}_N=\hat{\boldsymbol x}^{\,\mathrm{prev}}_N\)。首周期、重置或换路径后，先不带 AFG 解一次（不提交）取其预测。
3. 对 \(k=0,\dots,N\)：(G1)–(G3) 求位姿与投影；(G4)–(G6) 求速度；(G7)、(G8) 求流场；(G9)、(G10) 求
   \(e_{w,k}\)、\(\boldsymbol c_k\)、\(d_k\)。投影失败或 \(D_Q\le0.1\) 时该步 \(\boldsymbol c_k=\boldsymbol 0\)、\(d_k=0\)。
4. 按 (G13)–(G16) 求解；按 (G17) 判断饱和，必要时加大 \(R_\Delta\) 重解。
5. 输出 \(\delta_0\)；保存预测轨迹；记录日志（\(S_y\)、\(\Gamma\)、\(\beta_T\)、\(e_w\)、\(\varepsilon_a\)、\(\mu\)、钳位前后转角差）。

计算量：每周期 \(N+1\) 次有界投影与闭式梯度；动态规划每步多 \(O(7^2)\) 次乘加；饱和时最多再解 3 次。

---

## 11. 接口

```cpp
struct MpcOutputCost {
    std::vector<Vector<6>> rows;     // c_k, k = 0..horizon, plant coordinates
    std::vector<double> offsets;     // d_k
    double levelWeight{};            // w_e = W_v * U^2
    double rateWeight{};             // w_d = W_a * U^2
};

struct TrailerFlowGuidanceConfig {
    double flowAcceleration{0.2};
    double boundaryLayerHalfWidth{0.3};
    double trackingPointBehindAxle{0.0};
    double lateralVelocityWeight{0.444};       // W_v [s^2/m^2]
    double lateralAccelerationWeight{4.44};    // W_a [s^4/m^2]
};

struct SteeringSaturationGuard {
    std::size_t window{10};
    double threshold{0.3};
    std::size_t maxDoublings{3};
    double decay{0.9};
};
```

- `TrailerFlowGuidance::linearize(path, speed, referenceArcLength, nominal)` 返回 `MpcOutputCost`，只依赖
  `ReferencePath` 与几何尺寸。
- `LateralMpc::update(..., const MpcOutputCost* cost = nullptr)`；守护参数放进 `MpcConfig`，默认关闭时行为
  与现在逐位相同；另提供不改 `previousSteering_` 的 `solve(...) const`。

---

## 12. 验收

**单元测试**

1. `cost == nullptr` 且守护关闭时，`LateralMpc` 输出与改动前逐位一致。
2. 随机 \(\boldsymbol c_k,d_k\) 与非零曲率下，(G13)–(G16) 的结果与稠密最小二乘一致到 \(10^{-12}\)。
3. (G10) 与中心差分一致到 \(10^{-6}\)；直线小状态时与 (A93) 一致。
4. 稳态圆周上 \(\varepsilon_a=0\)，\(e_w=-\Gamma(S_{ss})\)；挂车轴在路径左侧时 \(\Gamma<0\)。

**闭环（推导第 12 章四个工况）**

1. 15 m/s 与 20 m/s 的 1 m 初始偏差恢复：挂车横摆角速度峰值低于"基线 + 守护"，不发散。
2. 变道：整车最大横向偏差低于基线。
3. 弯道：弧段牵引车偏差绝对值不超过 0.03 m（平衡预设）。
4. 挂车质量、惯量 ×1.5 与牵引车后轴刚度 ×0.8 两种失配下 18 m/s 恢复不发散。
5. 钳位前后转角不同的周期占比低于 10%。
