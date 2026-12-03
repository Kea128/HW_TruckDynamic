# 牵引车—半挂车模型（计入铰接纵向力）：从二维几何到控制状态空间的完整推导

本文逐步推导
[`6_truck_model_longitudinal_key_formula.md`](6_truck_model_longitudinal_key_formula.md)（下称"第 6 篇"）
中的全部关键公式。推导路线与 [`2_truck_model_derivation.md`](2_truck_model_derivation.md)（下称"第 2 篇"）一致：
对牵引车与半挂车分别建立 Newton–Euler 方程，显式保留铰接点相互作用力，再消去内部铰接力。
与第 2 篇的唯一物理区别是：将铰接反作用力从牵引车坐标系**精确投影**到半挂车坐标系后再做一阶线性化，不做第 2 篇的近似 (D45)，
从而完整保留铰接纵向力在半挂车横向（\(y_2\) 轴）上的一阶投影项 \(-F_{h,x1,0}\phi\)。

适用范围是**恒速、平路、转向桥不传递纵向力**（三个条件的物理含义见第 6 篇 1.5 节）；变速、坡道和转向桥纵向力的影响不纳入本文控制模型，
但在 14.4 节逐式推导它们的一阶形式，并在 15.8 节给出数值对比，用来界定适用边界。
全文推导只使用二维位置、二维速度、二维加速度和标量偏航力矩，不跳步写出每一次求导、点积、代换与移项；
所有向量、矩阵和自定义符号都给出完整定义（个别先出现、后定义的符号注明定义位置），并明确标明所在车体坐标系与坐标轴。

当 \(F_{h,x1,0}=0\) 时，本文每一步均退化为第 2 篇的对应式，完整公式对照见附录 C。数值对比见第 15 章，全量独立校核见第 16 章。
不经铰接力的另一条推导路线见 [`4_hitch_force_free_derivation.md`](4_hitch_force_free_derivation.md)（下称"第 4 篇"），
本文模型即第 4 篇 9.10 节的"特例二"，两条路线结果严格一致（10.8 节）。
与已发表文献对应的推导步骤，在相应位置以 **文献对照** 注明原文的章节、式号和页码；文献编号与第 2 篇相同，列表见文末。本文公式编号用前缀 P。

---

## 1. 推导目标与模型边界

目标是得到四层结果：

1. 牵引车—半挂车的精确非线性纯滚动运动学；
2. 恒速直线平衡工作点附近、计入铰接纵向力的线性横向动力学；
3. 面向 LQR/MPC 的六状态路径误差状态空间模型；
4. 稳态增益与静态发散临界车速的闭式解。

动力学层采用以下假设：

- 牵引车与半挂车均为刚体单轨模型，各车轴中心与铰接点均位于各自车体中心线上；
- 精确非线性运动学以牵引车后轴前向速度 \(U_1>0\) 为输入；
- 线性横向动力学在直线匀速平衡点附近令两车共享恒定名义纵速 \(U>0\)，路面水平；
- 轮胎处于侧偏力线性区；牵引车纵向外力沿牵引车纵轴作用，转向桥不传递纵向力；半挂车纵向外力（滚阻、轴向气阻、制动拖滞或电驱半挂车推力）沿半挂车中心线作用；
- 前轮转角、铰接角、轮胎侧偏角、横向速度与纵速之比、路径误差均为小量；
- 不计轮胎联合滑移、载荷转移、车身侧倾、气动侧力、横坡、第五轮摩擦力矩和大铰接角。

用 \(\varepsilon\) 统一记录小量阶次。下式中 \(\alpha\) 为第 7 章定义的轮胎侧偏角，\(\rho\)、\(\dot\rho=d\rho/dt\) 与 \(e_\psi\)、\(e_x\)、\(e_y\) 为第 12 章定义的参考曲率、曲率变化率与路径误差：

\[
\boxed{
\begin{gathered}
\delta,\ \phi,\ \alpha,\ 
\frac{v_{y1}}U,\ \frac{v_{y2}}U,\ 
\frac{L_1r_1}U,\ \frac{L_2r_2}U,\ 
L_1\rho,\ L_2\rho,\ 
\frac{L_1^2\dot\rho}{U},\ \frac{L_2^2\dot\rho}{U},\ 
e_\psi,\ \frac{e_x}{L_1},\ \frac{e_y}{L_1}
=O(\varepsilon),\\
U,\ F_{h,x1,0}=O(1).
\end{gathered}}
\tag{P1}
\]

下标 `,0` 表示直线匀速平衡工作点的值。由横向运动引起的纵向扰动（如 \(\tilde F_{h,x1}=F_{h,x1}-F_{h,x1,0}\)）在 8.2 节证明为 \(O(\varepsilon^2)\)。一阶保留规则：

- \(\sin\phi=\phi+O(\varepsilon^3)\)，\(\cos\phi=1+O(\varepsilon^2)\)，\(\delta\)、\(e_\psi\) 同理；
- 两个 \(O(\varepsilon)\) 量的乘积为 \(O(\varepsilon^2)\)，在线性方程中舍去；
- **\(O(1)\) 量与 \(O(\varepsilon)\) 量的乘积仍为 \(O(\varepsilon)\)，必须保留。** 第 2 篇近似 (D45) 删去的 \(-F_{h,x1}\sin\phi\) 在 \(F_{h,x1,0}=O(1)\) 时正属此类。

由于线性轮胎公式含有 \(1/U\)，模型不适用于 \(U\to0\) 或倒车工况。

---

## 2. 二维坐标、方向、参数与力分量下标约定

### 2.1 全局坐标系与两个车体坐标系

全局固定惯性坐标系使用 \(\{O;\ X,Y\}\)，航向角逆时针为正。牵引车航向为 \(\theta_1\)，半挂车航向为 \(\theta_2\)。

建立两个固连于车体的正交右手平面坐标系：

- **牵引车坐标系** \(\{O_1;\ x_1,y_1\}\)（标号 `1`）：原点在牵引车质心 \(O_1\)，\(x_1\) 轴沿牵引车纵轴指向正前方，\(y_1\) 轴沿牵引车横轴指向正左方；
- **半挂车坐标系** \(\{O_2;\ x_2,y_2\}\)（标号 `2`）：原点在半挂车质心 \(O_2\)，\(x_2\) 轴沿半挂车纵轴指向正前方，\(y_2\) 轴沿半挂车横轴指向正左方。

牵引车坐标系 \(x_1\) 轴（前向）单位向量在全局系下完整定义为：

\[
\boxed{
\boldsymbol e_{x1}=
\begin{bmatrix}
\cos\theta_1\\
\sin\theta_1
\end{bmatrix}.
}
\tag{P2}
\]

牵引车坐标系 \(y_1\) 轴（左向）单位向量在全局系下完整定义为：

\[
\boxed{
\boldsymbol e_{y1}=
\begin{bmatrix}
-\sin\theta_1\\
\cos\theta_1
\end{bmatrix}.
}
\tag{P3}
\]

半挂车坐标系 \(x_2\) 轴（前向）单位向量在全局系下完整定义为：

\[
\boxed{
\boldsymbol e_{x2}=
\begin{bmatrix}
\cos\theta_2\\
\sin\theta_2
\end{bmatrix}.
}
\tag{P4}
\]

半挂车坐标系 \(y_2\) 轴（左向）单位向量在全局系下完整定义为：

\[
\boxed{
\boldsymbol e_{y2}=
\begin{bmatrix}
-\sin\theta_2\\
\cos\theta_2
\end{bmatrix}.
}
\tag{P5}
\]

铰接角与两车偏航角速度定义为：

\[
\boxed{
\phi=\theta_1-\theta_2,\qquad
r_1=\dot\theta_1,\qquad
r_2=\dot\theta_2.
}
\tag{P6}
\]

对式 (P2)–(P5) 逐分量求时间导数，利用 \(\frac{d}{dt}\cos\theta=-\dot\theta\sin\theta\) 和 \(\frac{d}{dt}\sin\theta=\dot\theta\cos\theta\)：

\[
\boxed{
\begin{aligned}
\dot{\boldsymbol e}_{x1}&=
\begin{bmatrix}-\dot\theta_1\sin\theta_1\\\dot\theta_1\cos\theta_1\end{bmatrix}
=r_1\boldsymbol e_{y1},&
\dot{\boldsymbol e}_{y1}&=
\begin{bmatrix}-\dot\theta_1\cos\theta_1\\-\dot\theta_1\sin\theta_1\end{bmatrix}
=-r_1\boldsymbol e_{x1},\\
\dot{\boldsymbol e}_{x2}&=
\begin{bmatrix}-\dot\theta_2\sin\theta_2\\\dot\theta_2\cos\theta_2\end{bmatrix}
=r_2\boldsymbol e_{y2},&
\dot{\boldsymbol e}_{y2}&=
\begin{bmatrix}-\dot\theta_2\cos\theta_2\\-\dot\theta_2\sin\theta_2\end{bmatrix}
=-r_2\boldsymbol e_{x2}.
\end{aligned}}
\tag{P7}
\]

### 2.2 两车基向量之间的精确正交投影关系

由式 (P2)–(P5) 及 \(\phi=\theta_1-\theta_2\)，逐一计算两个车体坐标系基向量之间的四个标量点积：

\[
\begin{aligned}
\boldsymbol e_{x2}^T\boldsymbol e_{x1}
&=\begin{bmatrix}\cos\theta_2&\sin\theta_2\end{bmatrix}
\begin{bmatrix}\cos\theta_1\\\sin\theta_1\end{bmatrix}
=\cos\theta_1\cos\theta_2+\sin\theta_1\sin\theta_2
=\cos(\theta_1-\theta_2)=\cos\phi,
\end{aligned}
\tag{P8}
\]

\[
\begin{aligned}
\boldsymbol e_{y2}^T\boldsymbol e_{x1}
&=\begin{bmatrix}-\sin\theta_2&\cos\theta_2\end{bmatrix}
\begin{bmatrix}\cos\theta_1\\\sin\theta_1\end{bmatrix}
=\sin\theta_1\cos\theta_2-\cos\theta_1\sin\theta_2
=\sin(\theta_1-\theta_2)=\sin\phi,
\end{aligned}
\tag{P9}
\]

\[
\begin{aligned}
\boldsymbol e_{x2}^T\boldsymbol e_{y1}
&=\begin{bmatrix}\cos\theta_2&\sin\theta_2\end{bmatrix}
\begin{bmatrix}-\sin\theta_1\\\cos\theta_1\end{bmatrix}
=-(\sin\theta_1\cos\theta_2-\cos\theta_1\sin\theta_2)
=-\sin(\theta_1-\theta_2)=-\sin\phi,
\end{aligned}
\tag{P10}
\]

\[
\begin{aligned}
\boldsymbol e_{y2}^T\boldsymbol e_{y1}
&=\begin{bmatrix}-\sin\theta_2&\cos\theta_2\end{bmatrix}
\begin{bmatrix}-\sin\theta_1\\\cos\theta_1\end{bmatrix}
=\sin\theta_1\sin\theta_2+\cos\theta_1\cos\theta_2
=\cos(\theta_1-\theta_2)=\cos\phi.
\end{aligned}
\tag{P11}
\]

由于 \(\{\boldsymbol e_{x1},\boldsymbol e_{y1}\}\) 是二维平面的一组标准正交基，任意向量 \(\boldsymbol v\) 都可展开为
\(\boldsymbol v=(\boldsymbol e_{x1}^T\boldsymbol v)\boldsymbol e_{x1}+(\boldsymbol e_{y1}^T\boldsymbol v)\boldsymbol e_{y1}\)。
将 \(\boldsymbol e_{x2}\) 与 \(\boldsymbol e_{y2}\) 代入并利用式 (P8)–(P11)，得到半挂车基向量在牵引车基下的展开式：

\[
\boxed{
\begin{aligned}
\boldsymbol e_{x2}
&=(\boldsymbol e_{x1}^T\boldsymbol e_{x2})\boldsymbol e_{x1}
+(\boldsymbol e_{y1}^T\boldsymbol e_{x2})\boldsymbol e_{y1}
=\cos\phi\,\boldsymbol e_{x1}-\sin\phi\,\boldsymbol e_{y1},\\
\boldsymbol e_{y2}
&=(\boldsymbol e_{x1}^T\boldsymbol e_{y2})\boldsymbol e_{x1}
+(\boldsymbol e_{y1}^T\boldsymbol e_{y2})\boldsymbol e_{y1}
=\sin\phi\,\boldsymbol e_{x1}+\cos\phi\,\boldsymbol e_{y1}.
\end{aligned}}
\tag{P12}
\]

### 2.3 几何参数

- 牵引车质心记为 \(O_1\)，半挂车质心记为 \(O_2\)，铰接点（牵引销/第五轮中心）记为 \(P_h\)；
- 牵引车前轴中心 \(F_1\) 在 \(O_1\) 前方 \(a_1\)，牵引车后轴中心 \(R_1\) 在 \(O_1\) 后方 \(b_1\)，铰接点 \(P_h\) 在 \(O_1\) 后方 \(d_1\)；
- 铰接点 \(P_h\) 在 \(O_2\) 前方 \(a_2\)，半挂车轴中心 \(R_2\) 在 \(O_2\) 后方 \(b_2\)。

定义两车轴距（半挂车为铰接点到半挂车轴的距离）：

\[
\boxed{
L_1=a_1+b_1,\qquad
L_2=a_2+b_2.
}
\tag{P13}
\]

\(b_1-d_1\) 是牵引车后轴中心 \(R_1\) 到铰接点 \(P_h\) 沿 \(\boldsymbol e_{x1}\) 的有符号前向距离；当 \(d_1=b_1\) 时该距离为零，\(P_h\) 与 \(R_1\) 重合。

![牵引车—半挂车单轨模型几何与坐标](images/articulated_geometry.svg)

### 2.4 质量、惯量、轮胎参数与力分量下标体系

- \(m_1,m_2>0\)：牵引车、半挂车质量，单位 \(\mathrm{kg}\)；
- \(I_1,I_2>0\)：牵引车、半挂车绕各自质心的平面偏航转动惯量，单位 \(\mathrm{kg\,m^2}\)；
- \(C_{1f},C_{1r},C_{2r}>0\)：牵引车前轴、牵引车后轴、半挂车轴整轴侧偏刚度，单位 \(\mathrm{N/rad}\)；
- \(U_1,U_2>0\)：牵引车、半挂车沿各自车体前向（\(x_1\) 轴、\(x_2\) 轴）的实际纵向速度分量；
- \(U>0\)：线性横向动力学中直线匀速平衡点的共同恒定名义纵速；
- \(v_{y1},v_{y2}\)：牵引车质心在牵引车系 \(y_1\) 轴上、半挂车质心在半挂车系 \(y_2\) 轴上的横向速度分量；
- \(\delta\)：牵引车前轮相对 \(x_1\) 轴的转角（逆时针为正），单位 \(\mathrm{rad}\)。

**力分量的统一坐标系下标约定：** 凡分解到车体坐标轴上的力分量，一律写成 **`F_{\text{来源},\,\text{轴}\text{车体系}}`**，使受力来源、投影坐标系与投影轴一目了然：

1. **车轴轮胎侧偏力标量**（沿用第 1、2 篇轴标号 `1f`、`1r`、`2r`）：
   - \(F_{1f}\)：牵引车前轴轮胎侧偏力，沿**前轮左向法线** \(\boldsymbol n_f\)（定义见式 (P18)；因前轮相对牵引车转过 \(\delta\)，需投影后才进入牵引车系 \(x_1,y_1\) 轴）；
   - \(F_{1r}\)：牵引车后轴轮胎侧偏力，后轮无转角，直接在**牵引车坐标系**下沿 **\(y_1\) 轴**（向左为正）；
   - \(F_{2r}\)：半挂车轴轮胎侧偏力，半挂车轮无转角，直接在**半挂车坐标系**下沿 **\(y_2\) 轴**（向左为正）。
2. **铰接点 \(P_h\) 处的作用力与反作用力**（下标 `h` 表示铰接点 hitch）：
   根据牛顿第三定律，记**半挂车作用于牵引车**的铰接力向量为 \(\boldsymbol F_{h1}\)，则**牵引车作用于半挂车**的铰接力向量为 \(\boldsymbol F_{h2}=-\boldsymbol F_{h1}\)。将两向量分别在各自受力车体的坐标系下正交分解：

\[
\boxed{
\boldsymbol F_{h1}=F_{h,x1}\boldsymbol e_{x1}+F_{h,y1}\boldsymbol e_{y1},
\qquad
\boldsymbol F_{h2}=-\boldsymbol F_{h1}=F_{h,x2}\boldsymbol e_{x2}+F_{h,y2}\boldsymbol e_{y2}.
}
\tag{P14}
\]

   - \(F_{h,x1}=\boldsymbol e_{x1}^T\boldsymbol F_{h1}\)：半挂车对牵引车的铰接力在**牵引车系 \(x_1\) 轴**上的分量（向前为正：半挂车推牵引车为正，拉牵引车为负；直线工作点常值记为 \(F_{h,x1,0}\)）；
   - \(F_{h,y1}=\boldsymbol e_{y1}^T\boldsymbol F_{h1}\)：半挂车对牵引车的铰接力在**牵引车系 \(y_1\) 轴**上的分量（向左为正）；
   - \(F_{h,x2}=\boldsymbol e_{x2}^T\boldsymbol F_{h2}\)：牵引车对半挂车的铰接力在**半挂车系 \(x_2\) 轴**上的分量（向前为正）；
   - \(F_{h,y2}=\boldsymbol e_{y2}^T\boldsymbol F_{h2}\)：牵引车对半挂车的铰接力在**半挂车系 \(y_2\) 轴**上的分量（向左为正）。

两车的纵向驱动/制动力与行驶阻力都沿各自车体 \(x\) 轴作用在中心线上，不进入横向与偏航方程（5.2、5.3 节），本文不为它们设记号；
它们对横向模型的唯一影响是决定铰接纵向力的工作点值 \(F_{h,x1,0}\)（第 8 章）。第 6、7 篇用到的全部符号见第 6 篇附录 A。

---

## 3. 精确非线性运动学

运动学模型假设所有车轮纯滚动，不允许轮胎横向侧滑。它不含力，因此纵向力不改变本章结果。

### 3.1 牵引车自行车模型

以牵引车后轴中心 \(R_1\) 为参考。后轮纯滚动无侧滑，其速度沿牵引车 \(x_1\) 轴前向，完整写为：

\[
\boxed{
\boldsymbol v_{R_1}=U_1\boldsymbol e_{x1}
=U_1
\begin{bmatrix}
\cos\theta_1\\
\sin\theta_1
\end{bmatrix}.
}
\tag{P15}
\]

牵引车前轴中心 \(F_1\) 位于 \(R_1\) 前方 \(L_1\)：

\[
\boxed{
\boldsymbol p_{F_1}
=\boldsymbol p_{R_1}+L_1\boldsymbol e_{x1}.
}
\tag{P16}
\]

对式 (P16) 求时间导数，并使用式 (P7) 的 \(\dot{\boldsymbol e}_{x1}=r_1\boldsymbol e_{y1}\)：

\[
\begin{aligned}
\boldsymbol v_{F_1}
&=\boldsymbol v_{R_1}+L_1\dot{\boldsymbol e}_{x1}\\
&=U_1\boldsymbol e_{x1}+L_1r_1\boldsymbol e_{y1}.
\end{aligned}
\tag{P17}
\]

牵引车前轮相对牵引车纵轴转过 \(\delta\)，前轮全局航向角为 \(\theta_1+\delta\)。前轮前向切线单位向量 \(\boldsymbol e_{t,f}\) 与左向法线单位向量 \(\boldsymbol n_f\) 在全局系下完整定义为：

\[
\boxed{
\boldsymbol e_{t,f}=
\begin{bmatrix}
\cos(\theta_1+\delta)\\
\sin(\theta_1+\delta)
\end{bmatrix},
\qquad
\boldsymbol n_f=
\begin{bmatrix}
-\sin(\theta_1+\delta)\\
\cos(\theta_1+\delta)
\end{bmatrix}.
}
\tag{P18}
\]

前轮纯滚动要求前轴中心速度在前轮法向 \(\boldsymbol n_f\) 上的分量为零：

\[
\boldsymbol n_f^T\boldsymbol v_{F_1}=0.
\tag{P19}
\]

由式 (P2)、(P3)、(P18) 逐项计算点积：

\[
\begin{aligned}
\boldsymbol n_f^T\boldsymbol e_{x1}
&=-\sin(\theta_1+\delta)\cos\theta_1+\cos(\theta_1+\delta)\sin\theta_1
=-\sin\big((\theta_1+\delta)-\theta_1\big)=-\sin\delta,\\
\boldsymbol n_f^T\boldsymbol e_{y1}
&=\sin(\theta_1+\delta)\sin\theta_1+\cos(\theta_1+\delta)\cos\theta_1
=\cos\big((\theta_1+\delta)-\theta_1\big)=\cos\delta.
\end{aligned}
\tag{P20}
\]

将式 (P17) 与式 (P20) 代入式 (P19)：

\[
-U_1\sin\delta+L_1r_1\cos\delta=0.
\tag{P21}
\]

两边除以 \(L_1\cos\delta\)（\(|\delta|<\pi/2\)），得到牵引车偏航角速度：

\[
\boxed{
r_1=\frac{U_1}{L_1}\tan\delta.
}
\tag{P22}
\]

### 3.2 铰接点速度

铰接点 \(P_h\) 相对牵引车后轴中心 \(R_1\) 的位置为：

\[
\boxed{
\boldsymbol p_{P_h}
=\boldsymbol p_{R_1}+(b_1-d_1)\boldsymbol e_{x1}.
}
\tag{P23}
\]

对式 (P23) 求导，代入式 (P15) 与式 (P7)：

\[
\begin{aligned}
\boldsymbol v_{P_h}
&=\boldsymbol v_{R_1}+(b_1-d_1)\dot{\boldsymbol e}_{x1}\\
&=U_1\boldsymbol e_{x1}+(b_1-d_1)r_1\boldsymbol e_{y1}.
\end{aligned}
\tag{P24}
\]

因此铰接点速度在牵引车坐标系下的分量为 \(v_{P_h,x1}=U_1\)、\(v_{P_h,y1}=(b_1-d_1)r_1\)，即第 6 篇式 (J7)。将式 (P2)、(P3) 代入式 (P24)，展开到全局坐标系：

\[
\boxed{
\boldsymbol v_{P_h}=
\begin{bmatrix}
U_1\cos\theta_1-(b_1-d_1)r_1\sin\theta_1\\
U_1\sin\theta_1+(b_1-d_1)r_1\cos\theta_1
\end{bmatrix}.
}
\tag{P25}
\]

记 \(P_h\) 的全局坐标为 \((X_h,Y_h)\)，则：

\[
\boxed{
\dot X_h=U_1\cos\theta_1-(b_1-d_1)r_1\sin\theta_1,
\qquad
\dot Y_h=U_1\sin\theta_1+(b_1-d_1)r_1\cos\theta_1.
}
\tag{P26}
\]

### 3.3 半挂车纯滚动

铰接点 \(P_h\) 位于半挂车轴中心 \(R_2\) 前方 \(L_2\)：

\[
\boxed{
\boldsymbol p_{P_h}
=\boldsymbol p_{R_2}+L_2\boldsymbol e_{x2}.
}
\tag{P27}
\]

对式 (P27) 求时间导数，使用式 (P7) 的 \(\dot{\boldsymbol e}_{x2}=r_2\boldsymbol e_{y2}\)：

\[
\boldsymbol v_{P_h}
=\boldsymbol v_{R_2}+L_2r_2\boldsymbol e_{y2}.
\tag{P28}
\]

半挂车轴纯滚动要求 \(R_2\) 在半挂车系 \(y_2\) 轴上的横向速度为零：

\[
\boldsymbol e_{y2}^T\boldsymbol v_{R_2}=0.
\tag{P29}
\]

将式 (P28) 左乘 \(\boldsymbol e_{y2}^T\)，利用 \(\boldsymbol e_{y2}^T\boldsymbol e_{y2}=1\) 和式 (P29)：

\[
\boldsymbol e_{y2}^T\boldsymbol v_{P_h}
=\boldsymbol e_{y2}^T\boldsymbol v_{R_2}+L_2r_2(\boldsymbol e_{y2}^T\boldsymbol e_{y2})
=L_2r_2.
\tag{P30}
\]

再将式 (P24) 代入式 (P30) 左端，并使用式 (P9)、(P11) 的点积结果：

\[
\begin{aligned}
L_2r_2
&=\boldsymbol e_{y2}^T\big(U_1\boldsymbol e_{x1}+(b_1-d_1)r_1\boldsymbol e_{y1}\big)\\
&=U_1(\boldsymbol e_{y2}^T\boldsymbol e_{x1})+(b_1-d_1)r_1(\boldsymbol e_{y2}^T\boldsymbol e_{y1})\\
&=U_1\sin\phi+(b_1-d_1)r_1\cos\phi.
\end{aligned}
\tag{P31}
\]

两边除以 \(L_2\) 得到半挂车偏航角速度：

\[
\boxed{
r_2=\frac{U_1\sin\phi+(b_1-d_1)r_1\cos\phi}{L_2}.
}
\tag{P32}
\]

半挂车轴中心沿半挂车 \(x_2\) 轴的速度记为 \(U_2=\boldsymbol e_{x2}^T\boldsymbol v_{R_2}\)。由式 (P28) 有 \(\boldsymbol v_{R_2}=\boldsymbol v_{P_h}-L_2r_2\boldsymbol e_{y2}\)，左乘 \(\boldsymbol e_{x2}^T\) 并利用 \(\boldsymbol e_{x2}^T\boldsymbol e_{y2}=0\) 及式 (P8)、(P10)：

\[
\begin{aligned}
U_2
&=\boldsymbol e_{x2}^T\boldsymbol v_{P_h}
=U_1(\boldsymbol e_{x2}^T\boldsymbol e_{x1})+(b_1-d_1)r_1(\boldsymbol e_{x2}^T\boldsymbol e_{y1})\\
&=U_1\cos\phi-(b_1-d_1)r_1\sin\phi.
\end{aligned}
\tag{P33}
\]

因此精确非线性运动学中一般 \(U_2\ne U_1\)；在小角度线性化下 \(\cos\phi=1+O(\varepsilon^2)\)、\(r_1\sin\phi=O(\varepsilon^2)U_1/L_1\)，故 \(U_2=U_1+O(\varepsilon^2)U_1\)。

最后由式 (P6) 的 \(\phi=\theta_1-\theta_2\) 求导：

\[
\boxed{
\dot\phi=\dot\theta_1-\dot\theta_2=r_1-r_2.
}
\tag{P34}
\]

合并式 (P22)、(P26)、(P32)、(P34) 即得第 6 篇式 (J8)；令 \(d_1=b_1\) 立即得到式 (J9)。

**文献对照：** 纯滚动假设下的同一运动学关系见 Ljungqvist 等 [1] 第 3 节式 (1e)（预印本第 9 页），对应关系见第 2 篇第 3 章末。

---

## 4. 车体坐标中的速度与加速度

从本章开始进入动力学层（允许轮胎侧偏，不再假定纯滚动）。本章的刚体运动学关系对任意时变纵速 \(U_1(t)\) 精确成立，因此先保留 \(\dot U_1\)，以便第 5 章写出完整的精确 Newton–Euler 方程，到第 6 章再代入恒速条件。

### 4.1 牵引车质心速度与加速度

将牵引车质心 \(O_1\) 的速度在牵引车坐标系 \(\{\boldsymbol e_{x1},\boldsymbol e_{y1}\}\) 下正交分解：

\[
\boxed{
\boldsymbol v_{O_1}=U_1\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}.
}
\tag{P35}
\]

对式 (P35) 按乘积法则逐项求时间导数，并代入式 (P7) 的 \(\dot{\boldsymbol e}_{x1}=r_1\boldsymbol e_{y1}\)、\(\dot{\boldsymbol e}_{y1}=-r_1\boldsymbol e_{x1}\)：

\[
\begin{aligned}
\boldsymbol a_{O_1}
&=\frac{d}{dt}\big(U_1\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}\big)\\
&=\dot U_1\boldsymbol e_{x1}+U_1\dot{\boldsymbol e}_{x1}+\dot v_{y1}\boldsymbol e_{y1}+v_{y1}\dot{\boldsymbol e}_{y1}\\
&=\dot U_1\boldsymbol e_{x1}+U_1r_1\boldsymbol e_{y1}+\dot v_{y1}\boldsymbol e_{y1}-v_{y1}r_1\boldsymbol e_{x1}.
\end{aligned}
\tag{P36}
\]

按 \(\boldsymbol e_{x1}\) 与 \(\boldsymbol e_{y1}\) 收集分量：

\[
\boxed{
\boldsymbol a_{O_1}
=(\dot U_1-v_{y1}r_1)\boldsymbol e_{x1}
+(\dot v_{y1}+U_1r_1)\boldsymbol e_{y1}.
}
\tag{P37}
\]

### 4.2 铰接点速度与加速度

铰接点 \(P_h\) 位于牵引车质心 \(O_1\) 后方 \(d_1\)：

\[
\boldsymbol p_{P_h}=\boldsymbol p_{O_1}-d_1\boldsymbol e_{x1}.
\tag{P38}
\]

对式 (P38) 求时间导数，代入式 (P35) 与 \(\dot{\boldsymbol e}_{x1}=r_1\boldsymbol e_{y1}\)，记铰接点在牵引车系 \(y_1\) 轴上的速度分量为 \(v_h=v_{y1}-d_1r_1\)：

\[
\boxed{
\boldsymbol v_{P_h}
=\boldsymbol v_{O_1}-d_1r_1\boldsymbol e_{y1}
=U_1\boldsymbol e_{x1}+(v_{y1}-d_1r_1)\boldsymbol e_{y1}
=U_1\boldsymbol e_{x1}+v_h\boldsymbol e_{y1}.
}
\tag{P39}
\]

注意牵引车中心线上任意一点沿 \(x_1\) 轴的速度分量都等于 \(U_1\)（所以 \(O_1\)、\(R_1\)、\(F_1\)、\(P_h\) 沿 \(x_1\) 轴的速度完全相同）。
再对式 (P39) 求时间导数，利用 \(\dot v_h=\dot v_{y1}-d_1\dot r_1\) 与式 (P7)：

\[
\begin{aligned}
\boldsymbol a_{P_h}
&=\dot U_1\boldsymbol e_{x1}+U_1r_1\boldsymbol e_{y1}+\dot v_h\boldsymbol e_{y1}-v_hr_1\boldsymbol e_{x1}\\
&=(\dot U_1-v_hr_1)\boldsymbol e_{x1}+(\dot v_{y1}-d_1\dot r_1+U_1r_1)\boldsymbol e_{y1}.
\end{aligned}
\tag{P40}
\]

记 \(P_h\) 的加速度在牵引车坐标系下的两个分量为 \(a_{hx}\)（沿 \(x_1\) 轴）和 \(a_{hy}\)（沿 \(y_1\) 轴）：

\[
\boxed{
\boldsymbol a_{P_h}=a_{hx}\boldsymbol e_{x1}+a_{hy}\boldsymbol e_{y1},\qquad
a_{hx}=\dot U_1-(v_{y1}-d_1r_1)r_1,\qquad
a_{hy}=\dot v_{y1}-d_1\dot r_1+U_1r_1.
}
\tag{P41}
\]

### 4.3 半挂车质心速度与加速度

半挂车质心 \(O_2\) 位于铰接点 \(P_h\) 后方（沿 \(-\boldsymbol e_{x2}\) 方向）距离 \(a_2\) 处：

\[
\boldsymbol p_{O_2}=\boldsymbol p_{P_h}-a_2\boldsymbol e_{x2}.
\tag{P42}
\]

对式 (P42) 求一次和二次时间导数，使用式 (P7) 的 \(\dot{\boldsymbol e}_{x2}=r_2\boldsymbol e_{y2}\) 和 \(\dot{\boldsymbol e}_{y2}=-r_2\boldsymbol e_{x2}\)：

\[
\boxed{
\begin{aligned}
\boldsymbol v_{O_2}
&=\boldsymbol v_{P_h}-a_2r_2\boldsymbol e_{y2},\\
\boldsymbol a_{O_2}
&=\boldsymbol a_{P_h}-a_2\dot r_2\boldsymbol e_{y2}-a_2r_2\dot{\boldsymbol e}_{y2}
=\boldsymbol a_{P_h}-a_2\dot r_2\boldsymbol e_{y2}+a_2r_2^2\boldsymbol e_{x2}.
\end{aligned}}
\tag{P43}
\]

将 \(\boldsymbol v_{O_2}\) 在半挂车坐标系 \(\{\boldsymbol e_{x2},\boldsymbol e_{y2}\}\) 下正交分解为 \(\boldsymbol v_{O_2}=U_2\boldsymbol e_{x2}+v_{y2}\boldsymbol e_{y2}\)。把式 (P39) 代入式 (P43) 第一式，并用式 (P8)–(P11) 分别向 \(\boldsymbol e_{x2}\) 和 \(\boldsymbol e_{y2}\) 投影：

\[
\boxed{
\begin{aligned}
U_2&=\boldsymbol e_{x2}^T\boldsymbol v_{O_2}
=\boldsymbol e_{x2}^T\big(U_1\boldsymbol e_{x1}+v_h\boldsymbol e_{y1}-a_2r_2\boldsymbol e_{y2}\big)
=U_1\cos\phi-v_h\sin\phi,\\
v_{y2}&=\boldsymbol e_{y2}^T\boldsymbol v_{O_2}
=\boldsymbol e_{y2}^T\big(U_1\boldsymbol e_{x1}+v_h\boldsymbol e_{y1}-a_2r_2\boldsymbol e_{y2}\big)
=U_1\sin\phi+v_h\cos\phi-a_2r_2.
\end{aligned}}
\tag{P44}
\]

（由于半挂车中心线上各点沿 \(x_2\) 轴速度相同，这里的 \(U_2\) 与第 3 章 \(R_2\) 处的纵速定义一致。）
再将式 (P43) 第二式中的 \(\boldsymbol a_{O_2}\) 分别向半挂车坐标轴 \(\boldsymbol e_{x2}\) 和 \(\boldsymbol e_{y2}\) 投影，代入式 (P41) 并使用式 (P8)–(P11)；同时，另一方面直接对 \(\boldsymbol v_{O_2}=U_2\boldsymbol e_{x2}+v_{y2}\boldsymbol e_{y2}\) 求导可得 \(\boldsymbol a_{O_2}=(\dot U_2-v_{y2}r_2)\boldsymbol e_{x2}+(\dot v_{y2}+U_2r_2)\boldsymbol e_{y2}\)。对照两种表达的分量：

\[
\boxed{
\begin{aligned}
\boldsymbol e_{x2}^T\boldsymbol a_{O_2}
&=\boldsymbol e_{x2}^T\big(a_{hx}\boldsymbol e_{x1}+a_{hy}\boldsymbol e_{y1}-a_2\dot r_2\boldsymbol e_{y2}+a_2r_2^2\boldsymbol e_{x2}\big)\\
&=a_{hx}\cos\phi-a_{hy}\sin\phi+a_2r_2^2
=\dot U_2-v_{y2}r_2,\\[2mm]
\boldsymbol e_{y2}^T\boldsymbol a_{O_2}
&=\boldsymbol e_{y2}^T\big(a_{hx}\boldsymbol e_{x1}+a_{hy}\boldsymbol e_{y1}-a_2\dot r_2\boldsymbol e_{y2}+a_2r_2^2\boldsymbol e_{x2}\big)\\
&=a_{hx}\sin\phi+a_{hy}\cos\phi-a_2\dot r_2
=\dot v_{y2}+U_2r_2.
\end{aligned}}
\tag{P45}
\]

式 (P35)–(P45) 未做任何小角度或恒速近似，全部精确成立。

---

## 5. 二维受力、坐标系投影与四条精确动力学方程

### 5.1 二维偏航力矩定义

在同一车体平面坐标系中，设力的作用点相对该车体质心的位置分量为 \(\boldsymbol p=[p_x,\ p_y]^T\)，该力在同一坐标系下的分量为 \(\boldsymbol F=[F_x,\ F_y]^T\)：

\[
\boldsymbol p=
\begin{bmatrix}
p_x\\p_y
\end{bmatrix},
\qquad
\boldsymbol F=
\begin{bmatrix}
F_x\\F_y
\end{bmatrix}.
\tag{P46}
\]

该力对质心的逆时针标量偏航力矩定义为二维叉积：

\[
\boxed{
M=p_xF_y-p_yF_x.
}
\tag{P47}
\]

由于单轨模型的所有车轴中心与铰接点均位于各自车体中心线上（\(p_y=0\)），式 (P47) 简化为 \(M=p_xF_y\)：即中心线上距质心有符号前向坐标为 \(p_x\) 的力，其偏航力矩等于 \(p_x\) 乘以该力在**本车体左向（\(y\) 轴）**上的分量；任何沿本车体中心线（\(x\) 轴）作用的力，对本车质心的偏航力矩恒为零。

### 5.2 牵引车受力（在牵引车坐标系 \(\{O_1;\ x_1,y_1\}\) 下表达）

以右上角标 `(1)` 表示向量在牵引车坐标系 \(\{\boldsymbol e_{x1},\boldsymbol e_{y1}\}\) 下的 \(2\times 1\) 坐标列向量。

1. **牵引车前轴 \(F_1\)**：前轮侧偏力 \(F_{1f}\) 沿前轮法向 \(\boldsymbol n_f\)（式 (P18)）。由式 (P20) 有 \(\boldsymbol e_{x1}^T\boldsymbol n_f=-\sin\delta\)、\(\boldsymbol e_{y1}^T\boldsymbol n_f=\cos\delta\)，故 \(\boldsymbol F_{1f}=F_{1f}\boldsymbol n_f\) 在牵引车坐标系下的分量为：

\[
\boxed{
\boldsymbol F_{1f}^{(1)}=
\begin{bmatrix}
\boldsymbol e_{x1}^T(F_{1f}\boldsymbol n_f)\\[1mm]
\boldsymbol e_{y1}^T(F_{1f}\boldsymbol n_f)
\end{bmatrix}
=
\begin{bmatrix}
-F_{1f}\sin\delta\\
F_{1f}\cos\delta
\end{bmatrix}.
}
\tag{P48}
\]

2. **牵引车后轴 \(R_1\)**：后轮侧偏力 \(F_{1r}\) 沿 \(y_1\) 轴。后轴的纵向驱动/制动力与牵引车行驶阻力沿 \(x_1\) 轴作用在中心线上，
   \(y_1\) 轴分量为零，由式 (P47) 力矩也为零（\(p_y=0\)、\(F_y=0\)），不进入下面的横向与偏航方程，不再列出；
3. **铰接点 \(P_h\)**：半挂车作用于牵引车的铰接力 \(\boldsymbol F_{h1}\)（式 (P14)）在牵引车坐标系下的分量为 \(F_{h,x1}\) 与 \(F_{h,y1}\)：

\[
\boxed{
\boldsymbol F_{1r}^{(1)}=
\begin{bmatrix}
0\\
F_{1r}
\end{bmatrix},
\qquad
\boldsymbol F_{h1}^{(1)}=
\begin{bmatrix}
F_{h,x1}\\
F_{h,y1}
\end{bmatrix}.
}
\tag{P49}
\]

各作用点在牵引车坐标系下相对质心 \(O_1\) 的位置列向量为：

\[
\boxed{
\boldsymbol p_{F_1}^{(1)}=\begin{bmatrix}a_1\\0\end{bmatrix},
\qquad
\boldsymbol p_{R_1}^{(1)}=\begin{bmatrix}-b_1\\0\end{bmatrix},
\qquad
\boldsymbol p_{P_h}^{(1)}=\begin{bmatrix}-d_1\\0\end{bmatrix}.
}
\tag{P50}
\]

将式 (P48)、(P49) 的 \(y_1\) 轴分量相加得到牵引车在 \(y_1\) 轴上的合力 \(\Sigma F_{y1}\)，并按式 (P47) 用式 (P50) 逐项计算对 \(O_1\) 的总偏航力矩 \(\Sigma M_1\)：

\[
\begin{aligned}
M_{F_1,1}&=a_1(F_{1f}\cos\delta)-0\cdot(-F_{1f}\sin\delta)=a_1F_{1f}\cos\delta,\\
M_{R_1,1}&=(-b_1)F_{1r}-0\cdot 0=-b_1F_{1r},\\
M_{P_h,1}&=(-d_1)F_{h,y1}-0\cdot F_{h,x1}=-d_1F_{h,y1}.
\end{aligned}
\tag{P51}
\]

因此牵引车在 \(y_1\) 轴上的精确合力与总偏航力矩为：

\[
\boxed{
\begin{aligned}
\Sigma F_{y1}&=F_{1f}\cos\delta+F_{1r}+F_{h,y1},\\
\Sigma M_1&=a_1F_{1f}\cos\delta-b_1F_{1r}-d_1F_{h,y1}.
\end{aligned}}
\tag{P52}
\]

### 5.3 半挂车受力与铰接力的精确坐标变换（在半挂车坐标系 \(\{O_2;\ x_2,y_2\}\) 下表达）

以右上角标 `(2)` 表示向量在半挂车坐标系 \(\{\boldsymbol e_{x2},\boldsymbol e_{y2}\}\) 下的 \(2\times 1\) 坐标列向量。

1. **铰接点 \(P_h\) 处的反作用力投影**：
   由式 (P14)，牵引车作用于半挂车的铰接力向量为 \(\boldsymbol F_{h2}=-\boldsymbol F_{h1}=-F_{h,x1}\boldsymbol e_{x1}-F_{h,y1}\boldsymbol e_{y1}\)。
   **注意 \(\boldsymbol F_{h1}^{(1)}=[F_{h,x1},\ F_{h,y1}]^T\) 是在牵引车坐标系下的分量，绝不能直接加负号当作半挂车坐标系下的分量**，必须向半挂车基向量 \(\boldsymbol e_{x2}\) 和 \(\boldsymbol e_{y2}\) 做正交投影。使用式 (P8)–(P11) 逐项展开：

\[
\begin{aligned}
F_{h,x2}
&=\boldsymbol e_{x2}^T\boldsymbol F_{h2}
=-\boldsymbol e_{x2}^T\big(F_{h,x1}\boldsymbol e_{x1}+F_{h,y1}\boldsymbol e_{y1}\big)\\
&=-F_{h,x1}(\boldsymbol e_{x2}^T\boldsymbol e_{x1})-F_{h,y1}(\boldsymbol e_{x2}^T\boldsymbol e_{y1})\\
&=-F_{h,x1}\cos\phi+F_{h,y1}\sin\phi,
\end{aligned}
\tag{P53}
\]

\[
\begin{aligned}
F_{h,y2}
&=\boldsymbol e_{y2}^T\boldsymbol F_{h2}
=-\boldsymbol e_{y2}^T\big(F_{h,x1}\boldsymbol e_{x1}+F_{h,y1}\boldsymbol e_{y1}\big)\\
&=-F_{h,x1}(\boldsymbol e_{y2}^T\boldsymbol e_{x1})-F_{h,y1}(\boldsymbol e_{y2}^T\boldsymbol e_{y1})\\
&=-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi.
\end{aligned}
\tag{P54}
\]

合并写成半挂车坐标系下的铰接力分量：

\[
\boxed{
\boldsymbol F_{h2}^{(2)}=
\begin{bmatrix}
F_{h,x2}\\
F_{h,y2}
\end{bmatrix}
=
\begin{bmatrix}
-F_{h,x1}\cos\phi+F_{h,y1}\sin\phi\\
-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi
\end{bmatrix}.
}
\tag{P55}
\]

式 (P54) 即第 2 篇式 (D44)。牛顿第三定律保证的是空间向量 \(\boldsymbol F_{h2}=-\boldsymbol F_{h1}\) 等大反向；而 \(F_{h,y1}\) 与 \(F_{h,y2}\) 是同一对力在两个相差铰接角 \(\phi\) 的不同坐标轴（\(y_1\) 轴与 \(y_2\) 轴）上的投影：只要 \(\phi\ne 0\)，\(F_{h,y2}\) 就含有纵向力的投影 \(-F_{h,x1}\sin\phi\)，因而不等于 \(-F_{h,y1}\)。

**文献对照：** 式 (P54)（即式 (P55) 第二行）这种"纵向分量乘 \(\sin\)、横向分量乘 \(\cos\)"的精确投影见郑雪莲等 [2] 式 (2)（第 57 页）、
赵晋海等 [3] 式 (10)（第 16 页）、Gäfvert 与 Lindgärde [4] 式 (6)（第 9 页），逐条说明见第 2 篇 5.3 节。

2. **半挂车轴 \(R_2\)**：
   半挂车轴侧偏力在半挂车系下为 \([0,\ F_{2r}]^T\)，作用在 \(\boldsymbol p_{R_2}^{(2)}=[-b_2,\ 0]^T\)；半挂车自身的纵向阻力或推力沿 \(x_2\) 轴作用在中心线上（\(p_{y}^{(2)}=0\)、\(F_y^{(2)}=0\)），既无 \(y_2\) 分量也无力矩，不再列出；铰接点位置为 \(\boldsymbol p_{P_h}^{(2)}=[a_2,\ 0]^T\)：

\[
\boxed{
\boldsymbol p_{R_2}^{(2)}=\begin{bmatrix}-b_2\\0\end{bmatrix},
\qquad
\boldsymbol p_{P_h}^{(2)}=\begin{bmatrix}a_2\\0\end{bmatrix}.
}
\tag{P56}
\]

按式 (P47) 计算各力对半挂车质心 \(O_2\) 的偏航力矩：半挂车轴侧偏力力矩为 \((-b_2)F_{2r}\)，铰接反作用力力矩为 \(a_2F_{h,y2}-0\cdot F_{h,x2}=a_2F_{h,y2}\)。因此半挂车在半挂车坐标系 \(y_2\) 轴上的精确合力与总偏航力矩为：

\[
\boxed{
\begin{aligned}
\Sigma F_{y2}&=F_{2r}+F_{h,y2}=F_{2r}-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi,\\
\Sigma M_2&=-b_2F_{2r}+a_2F_{h,y2}=-b_2F_{2r}-a_2(F_{h,x1}\sin\phi+F_{h,y1}\cos\phi).
\end{aligned}}
\tag{P57}
\]

### 5.4 横向与偏航方向的四条精确 Newton–Euler 方程

对牵引车列 \(m_1\boldsymbol a_{O_1}=\Sigma\boldsymbol F_1\) 向 \(\boldsymbol e_{y1}\) 的投影与 \(I_1\dot r_1=\Sigma M_1\)，对半挂车列 \(m_2\boldsymbol a_{O_2}=\Sigma\boldsymbol F_2\) 向 \(\boldsymbol e_{y2}\) 的投影与 \(I_2\dot r_2=\Sigma M_2\)。将式 (P37)、(P45)、(P52)、(P57) 代入，得到四条精确动力学方程：

\[
\boxed{
\begin{aligned}
m_1(\dot v_{y1}+U_1r_1)&=F_{1f}\cos\delta+F_{1r}+F_{h,y1},\\
I_1\dot r_1&=a_1F_{1f}\cos\delta-b_1F_{1r}-d_1F_{h,y1},\\
m_2\big(\dot v_{y2}+U_2r_2\big)&=F_{2r}-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi,\\
I_2\dot r_2&=-b_2F_{2r}-a_2(F_{h,x1}\sin\phi+F_{h,y1}\cos\phi).
\end{aligned}}
\tag{P58}
\]

式 (P58) 对任意大小的 \(\phi\)、\(\delta\) 和任意 \(U_1(t)\) 精确成立。其中 \(\dot v_{y2}+U_2r_2\) 由式 (P45) 用 \(a_{hx},a_{hy}\)（式 (P41)，含 \(\dot U_1\)）表示，\(U_2\)、\(v_{y2}\) 由式 (P44) 给出。
给定纵向量 \(U_1(t)\)、\(\dot U_1\) 与 \(F_{h,x1}\)，四条方程对 \(\dot v_{y1},\dot r_1,\dot r_2,F_{h,y1}\) 是线性的，系数行列式正比于 \(\det M_e\cos\phi\)（\(\det M_e>0\)，式 (P128)），所以只要 \(\phi\ne\pm90^\circ\) 就恰好确定这四个量。
纵向量由两车纵向方程（驱动/制动力与行驶阻力）决定，横向模型不需要写出它们：第 8 章证明，在直线恒速工作点附近 \(\dot U_1\) 与 \(F_{h,x1}-F_{h,x1,0}\) 都是二阶小量。

---

## 6. 铰接点速度与加速度约束

### 6.1 从牵引车侧与半挂车侧分别表示铰接点速度

从牵引车侧，由式 (P39) 已有：

\[
\boldsymbol v_{P_h}=U_1\boldsymbol e_{x1}+(v_{y1}-d_1r_1)\boldsymbol e_{y1}.
\tag{P59}
\]

从半挂车侧，由式 (P42) 有 \(\boldsymbol p_{P_h}=\boldsymbol p_{O_2}+a_2\boldsymbol e_{x2}\)，求时间导数并代入 \(\boldsymbol v_{O_2}=U_2\boldsymbol e_{x2}+v_{y2}\boldsymbol e_{y2}\) 及 \(\dot{\boldsymbol e}_{x2}=r_2\boldsymbol e_{y2}\)：

\[
\begin{aligned}
\boldsymbol v_{P_h}
&=\boldsymbol v_{O_2}+a_2r_2\boldsymbol e_{y2}\\
&=U_2\boldsymbol e_{x2}+(v_{y2}+a_2r_2)\boldsymbol e_{y2}.
\end{aligned}
\tag{P60}
\]

### 6.2 为什么两个横向速度标量不能直接相等

式 (P59) 的横向标量 \(v_{y1}-d_1r_1\) 沿 \(\boldsymbol e_{y1}\)，式 (P60) 的横向标量 \(v_{y2}+a_2r_2\) 沿 \(\boldsymbol e_{y2}\)，两单位向量方向相差 \(\phi\)，不能直接令二者相等，必须把同一速度向量 \(\boldsymbol v_{P_h}\) 投影到同一方向。将式 (P59) 和式 (P60) 同时左乘 \(\boldsymbol e_{y2}^T\)，利用式 (P9)、(P11) 与 \(\boldsymbol e_{y2}^T\boldsymbol e_{x2}=0\)、\(\boldsymbol e_{y2}^T\boldsymbol e_{y2}=1\)：

\[
\begin{aligned}
\boldsymbol e_{y2}^T\boldsymbol v_{P_h}
&=U_1(\boldsymbol e_{y2}^T\boldsymbol e_{x1})+(v_{y1}-d_1r_1)(\boldsymbol e_{y2}^T\boldsymbol e_{y1})\\
&=U_1\sin\phi+(v_{y1}-d_1r_1)\cos\phi,
\end{aligned}
\tag{P61}
\]

\[
\boldsymbol e_{y2}^T\boldsymbol v_{P_h}=v_{y2}+a_2r_2.
\tag{P62}
\]

令式 (P61) 与式 (P62) 相等，得到铰接点精确横向速度约束（与式 (P44) 第二式一致）：

\[
\boxed{
v_{y2}+a_2r_2=U_1\sin\phi+(v_{y1}-d_1r_1)\cos\phi.
}
\tag{P63}
\]

### 6.3 一阶线性化

展开三角函数：

\[
\sin\phi=\phi+O(\phi^3),
\qquad
\cos\phi=1+O(\phi^2).
\tag{P64}
\]

按第 1 章阶次表 (P1)，\(v_{y1}/U,v_{y2}/U,L_1r_1/U,L_2r_2/U,\phi=O(\varepsilon)\)，且直线匀速平衡点附近 \(U_1=U_2=U+O(\varepsilon^2)U\)。代入式 (P63) 并保留 \(O(\varepsilon)U\) 阶项：

\[
v_{y2}+a_2r_2=U\phi+v_{y1}-d_1r_1.
\tag{P65}
\]

移项写成隐式约束与显式解：

\[
\boxed{
v_{y1}-d_1r_1-v_{y2}-a_2r_2+U\phi=0,
}
\tag{P66}
\]

\[
\boxed{
v_{y2}=v_{y1}-d_1r_1-a_2r_2+U\phi.
}
\tag{P67}
\]

此处 \(U=O(1)\)、\(\phi=O(\varepsilon)\)，故 \(U\phi\) 是一阶项，不能因为"小角度"而删除。

### 6.4 恒速下的加速度约束与半挂车横向加速度

在本文恒速假设（\(\dot U=0\)）及几何长度 \(d_1,a_2\) 恒定下，对式 (P67) 两端求时间导数：

\[
\dot v_{y2}=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+U\dot\phi.
\tag{P68}
\]

代入式 (P34) 的 \(\dot\phi=r_1-r_2\)，得到隐式与显式加速度约束：

\[
\boxed{
\dot v_{y1}-d_1\dot r_1-\dot v_{y2}-a_2\dot r_2+U(r_1-r_2)=0,
}
\tag{P69}
\]

\[
\boxed{
\dot v_{y2}=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+U(r_1-r_2).
}
\tag{P70}
\]

（若车速随时间变化，式 (P68) 对 \(U\phi\) 求导还会多出 \(\dot U\phi\) 项，见第 2 篇式 (D152)–(D153) 及本文 14.4 节；本文恒速模型不计入该项。）

由式 (P70) 计算半挂车质心在半挂车系 \(y_2\) 轴上的一阶横向加速度 \(\dot v_{y2}+Ur_2\)：

\[
\begin{aligned}
\dot v_{y2}+Ur_2
&=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+U(r_1-r_2)+Ur_2\\
&=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1.
\end{aligned}
\tag{P71}
\]

即：

\[
\boxed{
\dot v_{y2}+Ur_2=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1.
}
\tag{P72}
\]

核对：若直接从第 4 章精确加速度投影式 (P45) 第二式 \(\boldsymbol e_{y2}^T\boldsymbol a_{O_2}=a_{hx}\sin\phi+a_{hy}\cos\phi-a_2\dot r_2\) 出发，恒速下 \(\dot U_1=O(\varepsilon^2)\)（见 8.2 节），故 \(a_{hx}=\dot U_1-v_hr_1=O(\varepsilon^2)\)，\(a_{hx}\sin\phi=O(\varepsilon^3)\) 脱落，而 \(a_{hy}\cos\phi=(\dot v_{y1}-d_1\dot r_1+Ur_1)\cdot 1+O(\varepsilon^3)\)，在一阶精度内同样给出式 (P72)（左端 \(U_2r_2=Ur_2+O(\varepsilon^3)U^2/L_2\)）。

**文献对照：** 精确约束 (P63) 及其求导见赵晋海等 [3] 式 (7)–(9)、(11)–(12)（第 16 页）；一阶约束中的 \(U\phi\)
见李道飞等 [9] 式 (5) 下的说明（第 1100 页）；恒速下的加速度约束见郑雪莲等 [2] 式 (9)（第 58 页）、
周猛等 [6] 式 (7)(8)（第 1371 页）和 Morrison 与 Cebon [8] 附录 1（第 1626 页），逐条说明见第 2 篇 6.5 节。

---

## 7. 线性轮胎力

### 7.1 车体中心线上任一点的速度方向角

对牵引车中心线上距 \(O_1\) 有符号前向坐标为 \(x\) 的点，其全局位置为：

\[
\boldsymbol p(x)=\boldsymbol p_{O_1}+x\boldsymbol e_{x1}.
\tag{P73}
\]

求时间导数并代入式 (P35)（在线性化平衡点附近取 \(U_1=U\)）及 \(\dot{\boldsymbol e}_{x1}=r_1\boldsymbol e_{y1}\)：

\[
\boldsymbol v(x)=U\boldsymbol e_{x1}+(v_{y1}+xr_1)\boldsymbol e_{y1}.
\tag{P74}
\]

因此该点速度向量相对牵引车 \(x_1\) 轴的小偏角为：

\[
\beta(x)=\arctan\frac{v_{y1}+xr_1}{U}=\frac{v_{y1}+xr_1}{U}+O(\varepsilon^3).
\tag{P75}
\]

本文定义轮胎侧偏角 \(\alpha\) 为"车轮平面指向角减去接地点速度方向角"，在线性区采用 \(F_y=C_\alpha\alpha\)。

### 7.2 牵引车前后轴侧偏角

牵引车前轴位于 \(x=a_1\)，车轮相对 \(x_1\) 轴指向角为 \(\delta\)：

\[
\boxed{
\alpha_{1f}=\delta-\frac{v_{y1}+a_1r_1}{U}.
}
\tag{P76}
\]

牵引车后轴位于 \(x=-b_1\)，车轮相对 \(x_1\) 轴指向角为 \(0\)：

\[
\boxed{
\alpha_{1r}=-\frac{v_{y1}-b_1r_1}{U}.
}
\tag{P77}
\]

### 7.3 半挂车轴侧偏角与三个侧偏力展开

同理，在半挂车坐标系下，半挂车轴位于 \(O_2\) 后方 \(x_2=-b_2\)，接地点沿 \(y_2\) 轴速度为 \(v_{y2}-b_2r_2\)，沿 \(x_2\) 轴速度为 \(U_2=U+O(\varepsilon^2)U\)，车轮相对 \(x_2\) 轴指向角为 \(0\)：

\[
\boxed{
\alpha_{2r}=-\frac{v_{y2}-b_2r_2}{U}.
}
\tag{P78}
\]

将一阶速度约束式 (P67) 代入 \(v_{y2}-b_2r_2\)，并使用式 (P13) 的 \(L_2=a_2+b_2\)：

\[
\begin{aligned}
v_{y2}-b_2r_2
&=(v_{y1}-d_1r_1-a_2r_2+U\phi)-b_2r_2\\
&=v_{y1}-d_1r_1-(a_2+b_2)r_2+U\phi\\
&=v_{y1}-d_1r_1-L_2r_2+U\phi.
\end{aligned}
\tag{P79}
\]

代回式 (P78)：

\[
\boxed{
\alpha_{2r}=-\frac{v_{y1}-d_1r_1-L_2r_2+U\phi}{U}.
}
\tag{P80}
\]

乘以各轴侧偏刚度 \(C_{1f},C_{1r},C_{2r}\)，三个轮胎侧偏力完整展开为：

\[
\boxed{
\begin{aligned}
F_{1f}&=C_{1f}\delta-\frac{C_{1f}}U v_{y1}-\frac{a_1C_{1f}}U r_1,\\
F_{1r}&=-\frac{C_{1r}}U v_{y1}+\frac{b_1C_{1r}}U r_1,\\
F_{2r}&=-\frac{C_{2r}}U v_{y1}+\frac{d_1C_{2r}}U r_1+\frac{L_2C_{2r}}U r_2-C_{2r}\phi.
\end{aligned}}
\tag{P81}
\]

若在速度约束中遗漏 \(U\phi\)，则会使半挂车轮胎侧偏力 \(F_{2r}\) 遗漏刚度项 \(-C_{2r}\phi\)。

**文献对照：** 同样的线性轮胎与侧偏角定义见 Sharma 与 He [7] 式 (12)–(17)（第 5 页）；周猛等 [6] 式 (9)（第 1371 页）
结构相同，但侧偏刚度取负值（该文表 1）。

---

## 8. 铰接纵向力的工作点值与纵横向解耦

式 (P58) 中的纵向量是纵速 \(U_1\)（\(U_2\) 由式 (P44) 用 \(U_1\) 表示）、经 \(a_{hx}\) 出现的 \(\dot U_1\) 和铰接纵向力 \(F_{h,x1}\)。纵速在线性模型中取调度参数 \(U\)；本章说明 \(\dot U_1\) 是二阶小量，\(F_{h,x1}\) 只需要它的工作点常值 \(F_{h,x1,0}\)：
两车的驱动/制动力与行驶阻力不进入式 (P58)，本文不为它们设记号，也不建立纵向模型。

### 8.1 工作点与铰接纵向力的工作点值

直线恒速工作点为 \(U_1=U\)、\(\dot U_1=0\)，全部横向量为零：\(v_{y1}=r_1=r_2=\phi=\delta=0\)，于是 \(F_{1f}=F_{1r}=F_{2r}=0\)，
由式 (P58) 第一式得 \(F_{h,y1}=0\)。定义工作点处的铰接纵向力：

\[
\boxed{
F_{h,x1,0}=F_{h,x1}\big|_{\dot U_1=0,\ \phi=\delta=v_{y1}=r_1=r_2=0},
\qquad
F_{h,x2,0}=-F_{h,x1,0}.
}
\tag{P82}
\]

第二式由式 (P53) 在 \(\phi=0\)、\(F_{h,y1}=0\) 处取值得到：\(F_{h,x2,0}=-F_{h,x1,0}\cos0+0\cdot\sin0=-F_{h,x1,0}\)。

\(F_{h,x1,0}\) 就是直线恒速行驶时牵引销中稳定的纵向拉力或推力。此时半挂车没有纵向加速度，牵引车经牵引销施加的
\(F_{h,x2,0}=-F_{h,x1,0}\) 恰好平衡半挂车自身受到的纵向外力（滚动阻力、轴向气动阻力、制动拖滞，或电驱半挂车的推进力）：

- 半挂车受向后的阻力时 \(F_{h,x1,0}<0\)：半挂车向后拉牵引车，牵引车靠驱动维持车速；
- 电驱半挂车的推进力大于自身阻力时 \(F_{h,x1,0}>0\)：半挂车向前推牵引车，牵引车所需的驱动力相应减小，推力超过牵引车自身行驶阻力时还要靠制动或缓速维持车速。

横向模型把 \(F_{h,x1,0}\) 与 \(U\) 一样视为从外部给定的调度参数（获取方式见第 6 篇 10.1 节），不求解纵向动力学。

### 8.2 横向运动只在二阶上改变铰接纵向力

把整个平面运动关于直线工作点的行驶方向（全局 \(X\) 轴）做镜像（左右互换），记为 \(\mathcal R\)。镜像把"向左"变为"向右"：航向角、偏航角速度、铰接角与前轮转角变号，各车体坐标系下的横向分量全部变号，纵向分量不变。
记横向量列向量为 \(\boldsymbol w\)：

\[
\boxed{
\mathcal R:\quad
\boldsymbol w\mapsto-\boldsymbol w,
\qquad
(U_1,\ \dot U_1,\ F_{h,x1})\mapsto(U_1,\ \dot U_1,\ F_{h,x1}),
\qquad
\boldsymbol w=[v_{y1},\ r_1,\ r_2,\ \phi,\ \delta,\ F_{1f},\ F_{1r},\ F_{2r},\ F_{h,y1}]^T .
}
\tag{P83}
\]

车辆左右对称，两车的驱动/制动力与行驶阻力不区分左转和右转。逐项检查运动方程在 \(\mathcal R\) 下的变化：

1. 式 (P58) 四条方程的每一项都是横向量的奇函数：\(\dot v_{y1}\)、\(U_1r_1\)、\(I_1\dot r_1\)、\(I_2\dot r_2\)、\(F_{1f}\cos\delta\)、\(F_{1r}\)、\(F_{2r}\)、\(F_{h,y1}\)、
   \(F_{h,x1}\sin\phi\)、\(F_{h,y1}\cos\phi\)；左端的 \(\dot v_{y2}+U_2r_2=a_{hx}\sin\phi+a_{hy}\cos\phi-a_2\dot r_2\)（式 (P45)）中
   \(a_{hx}\) 为偶函数、\(a_{hy}\) 为奇函数（式 (P41)），所以也是奇函数。镜像后每条方程两边同时变号，方程不变；
2. 侧偏角 \(\alpha_{1f}=\delta-\arctan\frac{v_{y1}+a_1r_1}{U_1}\)、\(\alpha_{1r}\)、\(\alpha_{2r}\)（附录 A）是横向量的奇函数，侧偏力随之为奇函数；
3. 两车纵向方程（本文不写出）中横向量只以偶函数出现，例如 \(v_{y1}r_1\)、\(v_hr_1\)（经 \(a_{hx}=\dot U_1-v_hr_1\)）、\(F_{1f}\sin\delta\)、\(F_{h,y1}\sin\phi\)、\(a_{hy}\sin\phi\)、
   \(a_2r_2^2\)、\(\cos\phi\)，镜像后不变。

所以若某条运动是方程的解，它的镜像也是解，并且二者的 \(U_1\)、\(\dot U_1\)、\(F_{h,x1}\) 完全相同。给定 \(U_1\) 与独立横向量 \(v_{y1},r_1,r_2,\phi,\delta\)（侧偏力由它们决定），两车六条方程（式 (P58) 加两条纵向方程）对 \(\dot U_1,\dot v_{y1},\dot r_1,\dot r_2,F_{h,x1},F_{h,y1}\) 是线性的，系数行列式的绝对值为 \(I_1I_2(m_1+m_2)^2+m_1m_2(m_1+m_2)(I_1a_2^2+I_2d_1^2)+m_1^2m_2^2a_2^2d_1^2\sin^2\phi>0\)，解唯一，所以 \(F_{h,x1}\) 是横向量的单值函数，且

\[
F_{h,x1}(-\boldsymbol w)=F_{h,x1}(\boldsymbol w)
\quad\Longrightarrow\quad
\left.\frac{\partial F_{h,x1}}{\partial\boldsymbol w}\right|_{\boldsymbol w=\boldsymbol 0}=\boldsymbol 0,
\]

即 \(F_{h,x1}\) 关于横向量的泰勒展开没有一阶项。记横向运动引起的扰动为 \(\tilde F_{h,x1}=F_{h,x1}-F_{h,x1,0}\)：

\[
\boxed{
F_{h,x1}=F_{h,x1,0}+\tilde F_{h,x1},
\qquad
\tilde F_{h,x1}=O(\varepsilon^2).
}
\tag{P84}
\]

同理 \(\dot U_1=O(\varepsilon^2)\)。\(\tilde F_{h,x1}\) 进入横向方程时还要乘 \(\sin\phi=O(\varepsilon)\)：

\[
\boxed{
F_{h,x1}\sin\phi=F_{h,x1,0}\,\phi+O(\varepsilon^3),
\qquad
F_{h,x1}\cos\phi=F_{h,x1,0}+O(\varepsilon^2).
}
\tag{P85}
\]

所以一阶横向模型只需要工作点常值 \(F_{h,x1,0}\)，不需要纵向自由度作为状态。

**直接核对。** 驱动/制动力与行驶阻力保持工作点值时，两车纵向方程扣除零阶平衡后，一阶部分只剩
\(m_1\dot U_1=\tilde F_{h,x1}\) 与 \(m_2\dot U_1=-\tilde F_{h,x1}\)（其余各项都是横向量的偶函数，至少二阶）。
两式相加得 \((m_1+m_2)\dot U_1=0\)，所以 \(\dot U_1\) 与 \(\tilde F_{h,x1}\) 的一阶部分都为零，二者都是 \(O(\varepsilon^2)\)，与式 (P84) 一致。

### 8.3 典型恒速工作点

| 工况 | \(F_{h,x1,0}\) (kN) | 半挂车纵向外力的来源 |
|---|---|---|
| 无纵向力 | 0 | 半挂车既无阻力也无推力（第 2 篇模型的适用条件） |
| 巡航，半挂车阻力 2 kN | −2 | 18 t 半挂车高速巡航时的滚动阻力加轴向气动阻力 |
| 恒速，半挂车阻力 10 kN | −10 | 半挂车制动拖滞、松软路面等 |
| 恒速，半挂车阻力 20 kN | −20 | 同上 |
| 恒速，半挂车推力 10 kN | +10 | 电驱半挂车驱动力大于自身阻力 |
| 恒速，半挂车推力 20 kN | +20 | 同上 |

---

## 9. 横向方程的一阶线性化

### 9.1 铰接力横向投影的线性化（修正第 2 篇近似 (D45)）

在直线平衡工作点处，\(\phi_0=0\)、\(F_{h,y1,0}=0\)，而纵向分量 \(F_{h,x1}=F_{h,x1,0}+\tilde F_{h,x1}\) 中 \(F_{h,x1,0}=O(1)\) 一般不为零。将半挂车坐标系 \(y_2\) 轴上的精确铰接力式 (P54) 按泰勒级数展开：

\[
\begin{aligned}
F_{h,y2}
&=-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi\\
&=-(F_{h,x1,0}+\tilde F_{h,x1})\left(\phi-\frac{\phi^3}{6}+\cdots\right)
-F_{h,y1}\left(1-\frac{\phi^2}{2}+\cdots\right)\\
&=-F_{h,y1}-F_{h,x1,0}\,\phi
-\tilde F_{h,x1}\,\phi+\frac{1}{2}F_{h,y1}\phi^2+\frac{1}{6}F_{h,x1,0}\phi^3+\cdots .
\end{aligned}
\tag{P86}
\]

保留全部 \(O(\varepsilon)\) 项，得到一阶线性化投影关系：

\[
\boxed{
F_{h,y2}=-F_{h,y1}-F_{h,x1,0}\,\phi+O(\varepsilon^2)
\qquad\big(\text{恒速下余项实为 }O(\varepsilon^3)\big).
}
\tag{P87}
\]

第 2 篇式 (D45) 取的是 \(F_{h,y2}\approx -F_{h,y1}\)。精确式 (P54) 与近似式 (D45) 之差严格分解为两项：

\[
\boxed{
F_{h,y2}-(-F_{h,y1})
=\underbrace{F_{h,y1}(1-\cos\phi)}_{\text{(a) 横向分量旋转缩短}}\ 
\underbrace{-\,F_{h,x1}\sin\phi}_{\text{(b) 纵向分量旋转投影}}.
}
\tag{P88}
\]

逐项判定阶次：

- **(a) 项**：\(1-\cos\phi=\phi^2/2+O(\phi^4)=O(\varepsilon^2)\)（\(\phi=5^\circ\) 时为 \(0.4\%\)，\(10^\circ\) 时为 \(1.5\%\)），而 \(F_{h,y1}=O(\varepsilon)\) 本身已是一阶小量，故 \(F_{h,y1}(1-\cos\phi)=O(\varepsilon^3)\) 为三阶小量，在线性化中删除完全合法；
- **(b) 项**：\(\sin\phi=\phi+O(\varepsilon^3)\)，而 \(F_{h,x1}=F_{h,x1,0}+\tilde F_{h,x1}\) 的零阶值 \(F_{h,x1,0}=O(1)\)，故 \(-F_{h,x1}\sin\phi=-F_{h,x1,0}\phi+O(\varepsilon^3)\) **只要 \(F_{h,x1,0}\ne 0\) 就是一阶项**！等价地说，在工作点处偏导数 \(\partial F_{h,y2}/\partial\phi\big|_0=-F_{h,x1,0}\)，近似 (D45) 把这一非零雅可比元素强行置零。

**为什么"\(\phi\) 很小"不能作为删除 (b) 项的理由：** 因为横向力 \(F_{h,y1}\) 与轮胎力本身也是一阶小量，当转弯变缓、\(\phi\to 0\) 时，\(F_{h,y1}\) 与 \(-F_{h,x1,0}\phi\) 按同一比例趋于零，二者比值并不趋于零！以恒速稳态转弯为例：半挂车在半挂车系下的横向与偏航平衡给出 \(F_{h,y2}=m_2(b_2/L_2)a_y\)（推导见 13.6 节），低速且 \(d_1=b_1\) 时 \(\phi\approx L_2\rho\)、\(a_y=U^2\rho\)，两式相除曲率 \(\rho\) 约去：

\[
\boxed{
\frac{|F_{h,x1,0}\phi|}{|F_{h,y2}|}
\approx\frac{|F_{h,x1,0}|\,L_2^2}{m_2b_2U^2}.
}
\tag{P89}
\]

该比值与转弯半径无关，且车速越低占比越大：第 15 章参数下 \(|F_{h,x1,0}|=15\,\mathrm{kN}\) 时，\(U=10\,\mathrm{m/s}\) 处约为 \(14\%\)，\(U=6\,\mathrm{m/s}\) 处高达 \(38\%\)。这是低速近似：车速较高时 \(K_\phi U^2\) 与 \(\Gamma\)（式 (P177)）使实际比值略大，15.9 节精确模型在这两个车速给出 16.6% 与 37.8%。

**一个直观的精确特例：** 设牵引车恰好顺着半挂车纵轴 \(\boldsymbol e_{x2}\) 拉半挂车，拉力大小为 \(F_{\mathrm{pull}}>0\)，即半挂车受到的铰接力为 \(\boldsymbol F_{h2}=+F_{\mathrm{pull}}\boldsymbol e_{x2}\)，牵引车受到的反力为 \(\boldsymbol F_{h1}=-F_{\mathrm{pull}}\boldsymbol e_{x2}\)。由式 (P12) 的 \(\boldsymbol e_{x2}=\cos\phi\,\boldsymbol e_{x1}-\sin\phi\,\boldsymbol e_{y1}\)，牵引车系下的两个分量为：

\[
F_{h,x1}=-F_{\mathrm{pull}}\cos\phi,\qquad
F_{h,y1}=+F_{\mathrm{pull}}\sin\phi.
\tag{P90}
\]

此时半挂车受到的力纯沿 \(x_2\) 轴，它在半挂车 \(y_2\) 轴上的真实横向力精确为零：代入式 (P54) 得 \(F_{h,y2}=-(-F_{\mathrm{pull}}\cos\phi)\sin\phi-(F_{\mathrm{pull}}\sin\phi)\cos\phi=0\)。
若使用第 2 篇的近似 (D45) \(F_{h,y2}\approx -F_{h,y1}\)，则会凭空给半挂车加上一个虚假横向力 \(-F_{\mathrm{pull}}\sin\phi\approx -F_{\mathrm{pull}}\phi\)；而用本文线性化式 (P87)（其中 \(F_{h,x1,0}=-F_{\mathrm{pull}}\)），得到 \(F_{h,y2}\approx -F_{\mathrm{pull}}\phi-(-F_{\mathrm{pull}})\phi=0\)，与精确物理结果完全一致！

**与速度约束的对称性对照：** 第 6.3 节对铰接点速度做的是完全相同的坐标旋转（从牵引车系旋转 \(\phi\) 到半挂车系）：那里 \(U_1\sin\phi\approx U\phi\) 必须保留，因为 \(U=O(1)\)。在铰接力投影中，\(F_{h,x1,0}\) 扮演的正是 \(U\) 的角色。从约束力学看，\(-F_{h,x1,0}\phi\) 是轴向预载荷产生的几何刚度（geometric stiffness）：受拉（\(F_{h,x1,0}<0\)）时产生把车组拉直的回复效应，受推（\(F_{h,x1,0}>0\)）时产生促成折叠的负刚度效应。

### 9.2 牵引车横向与偏航方程的线性化

取式 (P58) 第一、二式。在平衡点附近 \(U_1=U+O(\varepsilon^2)U\)，故 \(U_1r_1=Ur_1+O(\varepsilon^3)U^2/L_1\)；\(\cos\delta=1+O(\varepsilon^2)\) 且 \(F_{1f}=O(\varepsilon)\)，故 \(F_{1f}\cos\delta=F_{1f}+O(\varepsilon^3)\)。保留一阶项得到：

\[
\boxed{
\begin{aligned}
m_1(\dot v_{y1}+Ur_1)&=F_{1f}+F_{1r}+F_{h,y1},\\
I_1\dot r_1&=a_1F_{1f}-b_1F_{1r}-d_1F_{h,y1}.
\end{aligned}}
\tag{P91}
\]

即第 2 篇式 (D40)、(D43)。

### 9.3 半挂车横向与偏航方程的线性化

取式 (P58) 第三、四式。由式 (P44) 第一式有 \(U_2=U_1\cos\phi-v_h\sin\phi=U+O(\varepsilon^2)U\)，故 \(U_2r_2=Ur_2+O(\varepsilon^3)U^2/L_2\)；右端铰接力横向分量 \(F_{h,y2}=-F_{h,x1}\sin\phi-F_{h,y1}\cos\phi\) 代入一阶式 (P87)。保留一阶项得到：

\[
\boxed{
\begin{aligned}
m_2(\dot v_{y2}+Ur_2)&=F_{2r}-F_{h,y1}-F_{h,x1,0}\,\phi,\\
I_2\dot r_2&=-b_2F_{2r}-a_2F_{h,y1}-a_2F_{h,x1,0}\,\phi.
\end{aligned}}
\tag{P92}
\]

与第 2 篇式 (D46)、(D48) 相比，两式右端分别多出一阶项 \(-F_{h,x1,0}\phi\) 与 \(-a_2F_{h,x1,0}\phi\)。半挂车自身的纵向阻力或推力沿 \(x_2\) 轴作用在中心线上，不直接出现在式 (P92) 中，只通过 \(F_{h,x1,0}\)（式 (P82)）起作用。

![计入铰接纵向力的线性横向动力学自由体图](images/lateral_force_diagram_longitudinal.svg)

**文献对照：** 文献普遍采用近似 (D45)，理由各不相同：郑雪莲等 [2] 第 58 页取 \(\sin\theta\approx0\)；彭涛等 [5] 式 (3)（第 93 页）
直接令半挂车系铰接力分量等于牵引车系分量；周猛等 [6] 第 1371 页设铰接力垂直于牵引车纵向；Sharma 与 He [7] 式 (4)、(7) 相当于用匀速、
牵引车无纵向轮胎力条件下的纵向方程使该项成为二阶小量（原文未写出这一步）；Morrison 与 Cebon [8] 第 2.1 节假设纵速恒定、铰接角小。
逐条说明见第 2 篇 5.3 节。这些文献的线性模型均未计入半挂车显著纵向阻力或推力在铰接力投影中产生的一阶项；
Morrison 与 Cebon [8] 做过紧急制动试验，但其模型仍假设纵速恒定。

---

## 10. 直接消除铰接力

从式 (P91)、(P92) 的四条线性动力学方程出发，利用加速度约束式 (P72) 消去 \(\dot v_{y2}\) 和内部力 \(F_{h,y1}\)。

### 10.1 第一行：两车横向方程相加

写出牵引车与半挂车的一阶横向方程：

\[
m_1(\dot v_{y1}+Ur_1)=F_{1f}+F_{1r}+F_{h,y1},
\tag{P93}
\]

\[
m_2(\dot v_{y2}+Ur_2)=F_{2r}-F_{h,y1}-F_{h,x1,0}\,\phi.
\tag{P94}
\]

将式 (P93) 与式 (P94) 左右相加，内部横向分量 \(+F_{h,y1}\) 与 \(-F_{h,y1}\) 精确抵消：

\[
m_1(\dot v_{y1}+Ur_1)+m_2(\dot v_{y2}+Ur_2)
=F_{1f}+F_{1r}+F_{2r}-F_{h,x1,0}\,\phi.
\tag{P95}
\]

将式 (P72) 的 \(\dot v_{y2}+Ur_2=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\) 代入式 (P95) 左端：

\[
m_1\dot v_{y1}+m_1Ur_1
+m_2\big(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\big)
=F_{1f}+F_{1r}+F_{2r}-F_{h,x1,0}\,\phi.
\tag{P96}
\]

把含速度导数的惯性项留在左端，把 \((m_1+m_2)Ur_1\) 移到右端，得到第一行方程：

\[
\boxed{
(m_1+m_2)\dot v_{y1}-m_2d_1\dot r_1-m_2a_2\dot r_2
=F_{1f}+F_{1r}+F_{2r}-(m_1+m_2)Ur_1-F_{h,x1,0}\,\phi.
}
\tag{P97}
\]

### 10.2 解出牵引车系铰接横向力 \(F_{h,y1}\)

由半挂车横向方程式 (P94) 解出 \(F_{h,y1}\)：

\[
F_{h,y1}=F_{2r}-F_{h,x1,0}\,\phi-m_2(\dot v_{y2}+Ur_2).
\tag{P98}
\]

代入式 (P72) 消去 \(\dot v_{y2}\)：

\[
\boxed{
F_{h,y1}=F_{2r}-F_{h,x1,0}\,\phi
-m_2\big(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\big).
}
\tag{P99}
\]

### 10.3 第二行：代入牵引车偏航方程

写出式 (P91) 第二式的牵引车偏航方程：

\[
I_1\dot r_1=a_1F_{1f}-b_1F_{1r}-d_1F_{h,y1}.
\tag{P100}
\]

将式 (P99) 代入式 (P100)：

\[
\begin{aligned}
I_1\dot r_1
&=a_1F_{1f}-b_1F_{1r}
-d_1\Big[F_{2r}-F_{h,x1,0}\,\phi-m_2\big(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\big)\Big]\\
&=a_1F_{1f}-b_1F_{1r}-d_1F_{2r}+d_1F_{h,x1,0}\,\phi
+m_2d_1\dot v_{y1}-m_2d_1^2\dot r_1-m_2d_1a_2\dot r_2+m_2d_1Ur_1.
\end{aligned}
\tag{P101}
\]

将右端的三个加速度项移到左端，得到第二行方程：

\[
\boxed{
-m_2d_1\dot v_{y1}+(I_1+m_2d_1^2)\dot r_1+m_2d_1a_2\dot r_2
=a_1F_{1f}-b_1F_{1r}-d_1F_{2r}+m_2d_1Ur_1+d_1F_{h,x1,0}\,\phi.
}
\tag{P102}
\]

### 10.4 第三行：代入半挂车偏航方程

写出式 (P92) 第二式的半挂车偏航方程：

\[
I_2\dot r_2=-b_2F_{2r}-a_2F_{h,y1}-a_2F_{h,x1,0}\,\phi.
\tag{P103}
\]

将式 (P99) 代入式 (P103) 并逐项展开：

\[
\begin{aligned}
I_2\dot r_2
&=-b_2F_{2r}-a_2\Big[F_{2r}-F_{h,x1,0}\,\phi-m_2\big(\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1\big)\Big]-a_2F_{h,x1,0}\,\phi\\
&=-(a_2+b_2)F_{2r}+a_2F_{h,x1,0}\,\phi-a_2F_{h,x1,0}\,\phi
+m_2a_2\dot v_{y1}-m_2a_2d_1\dot r_1-m_2a_2^2\dot r_2+m_2a_2Ur_1.
\end{aligned}
\tag{P104}
\]

注意 \(+a_2F_{h,x1,0}\phi\) 与 \(-a_2F_{h,x1,0}\phi\) **精确抵消**！使用 \(L_2=a_2+b_2\) 并将三个加速度项移到左端，得到第三行方程：

\[
\boxed{
-m_2a_2\dot v_{y1}+m_2a_2d_1\dot r_1+(I_2+m_2a_2^2)\dot r_2
=-L_2F_{2r}+m_2a_2Ur_1.
}
\tag{P105}
\]

物理原因：式 (P105) 等价于半挂车对铰接点 \(P_h\) 的偏航力矩方程（式 (P103) 减去 \(a_2\) 倍式 (P94)）。由于整个铰接力向量 \(\boldsymbol F_{h2}\) 就作用在 \(P_h\) 点上，它对 \(P_h\) 的力臂为零，因此无论 \(F_{h,x1,0}\) 取何值都不会出现在第三行中，式 (P105) 与第 2 篇式 (D82) 完全相同。

**文献对照：** 本章消去铰接力的三行在文献中有直接对应，见 Sharma 与 He [7] 式 (5)–(7)（第 5 页）、周猛等 [6] 第 1371 页矩阵 \(K\)、
Morrison 与 Cebon [8] 附录 1 质量矩阵 \(M\)（第 1626 页），逐条说明见第 2 篇 8.3 节。这些线性模型都取恒速、忽略纵向铰接力。

### 10.5 收集第一行系数

式 (P97) 右端为：

\[
F_{1f}+F_{1r}+F_{2r}-(m_1+m_2)Ur_1-F_{h,x1,0}\,\phi.
\tag{P106}
\]

先将式 (P81) 的三个轮胎侧偏力相加，按 \(v_{y1},r_1,r_2,\phi,\delta\) 合并同类项：

\[
\begin{aligned}
F_{1f}+F_{1r}+F_{2r}
={}&-\frac{C_{1f}+C_{1r}+C_{2r}}U v_{y1}
+\frac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U r_1\\
&+\frac{L_2C_{2r}}U r_2
-C_{2r}\phi+C_{1f}\delta.
\end{aligned}
\tag{P107}
\]

代回式 (P106)，合并 \(r_1\) 项与 \(\phi\) 项，得到式 (P97) 的完整右端：

\[
\boxed{
\begin{aligned}
&-\frac{C_{1f}+C_{1r}+C_{2r}}U v_{y1}
+\left[\frac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U-(m_1+m_2)U\right]r_1\\
&+\frac{L_2C_{2r}}U r_2
-(C_{2r}+F_{h,x1,0})\phi+C_{1f}\delta.
\end{aligned}}
\tag{P108}
\]

### 10.6 收集第二行系数

式 (P102) 右端为：

\[
a_1F_{1f}-b_1F_{1r}-d_1F_{2r}+m_2d_1Ur_1+d_1F_{h,x1,0}\,\phi.
\tag{P109}
\]

将式 (P81) 分别乘以力臂系数展开：

\[
\begin{aligned}
a_1F_{1f}&=a_1C_{1f}\delta-\frac{a_1C_{1f}}U v_{y1}-\frac{a_1^2C_{1f}}U r_1,\\
-b_1F_{1r}&=\frac{b_1C_{1r}}U v_{y1}-\frac{b_1^2C_{1r}}U r_1,\\
-d_1F_{2r}&=\frac{d_1C_{2r}}U v_{y1}-\frac{d_1^2C_{2r}}U r_1-\frac{d_1L_2C_{2r}}U r_2+d_1C_{2r}\phi.
\end{aligned}
\tag{P110}
\]

将式 (P110) 三式相加并代回式 (P109)，合并同类项得到式 (P102) 的完整右端：

\[
\boxed{
\begin{aligned}
&\frac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U v_{y1}
+\left[-\frac{a_1^2C_{1f}+b_1^2C_{1r}+d_1^2C_{2r}}U+m_2d_1U\right]r_1\\
&-\frac{d_1L_2C_{2r}}U r_2
+d_1(C_{2r}+F_{h,x1,0})\phi+a_1C_{1f}\delta.
\end{aligned}}
\tag{P111}
\]

### 10.7 收集第三行系数与组装有效矩阵

式 (P105) 右端为 \(-L_2F_{2r}+m_2a_2Ur_1\)。由式 (P81) 第三式展开 \(-L_2F_{2r}\)：

\[
-L_2F_{2r}
=\frac{L_2C_{2r}}U v_{y1}-\frac{d_1L_2C_{2r}}U r_1-\frac{L_2^2C_{2r}}U r_2+L_2C_{2r}\phi.
\tag{P112}
\]

加上 \(m_2a_2Ur_1\) 得到式 (P105) 的完整右端：

\[
\boxed{
\frac{L_2C_{2r}}U v_{y1}
+\left[-\frac{d_1L_2C_{2r}}U+m_2a_2U\right]r_1
-\frac{L_2^2C_{2r}}U r_2
+L_2C_{2r}\phi.
}
\tag{P113}
\]

定义三维速度状态向量及其导数：

\[
\boxed{
\boldsymbol\eta=
\begin{bmatrix}
v_{y1}\\r_1\\r_2
\end{bmatrix},
\qquad
\dot{\boldsymbol\eta}=
\begin{bmatrix}
\dot v_{y1}\\\dot r_1\\\dot r_2
\end{bmatrix}.
}
\tag{P114}
\]

由式 (P97)、(P102)、(P105) 左端提取有效质量矩阵 \(M_e\)：

\[
\boxed{
M_e=
\begin{bmatrix}
m_1+m_2&-m_2d_1&-m_2a_2\\
-m_2d_1&I_1+m_2d_1^2&m_2d_1a_2\\
-m_2a_2&m_2d_1a_2&I_2+m_2a_2^2
\end{bmatrix}.
}
\tag{P115}
\]

由式 (P108)、(P111)、(P113) 提取速度系数矩阵 \(K_e\)、铰接角列 \(\boldsymbol k_\phi\) 与前轮转角输入列 \(\boldsymbol G_e\)：

\[
\boxed{
K_e=
\begin{bmatrix}
-\dfrac{C_{1f}+C_{1r}+C_{2r}}U
&
\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U-(m_1+m_2)U
&
\dfrac{L_2C_{2r}}U
\\[3mm]
\dfrac{-a_1C_{1f}+b_1C_{1r}+d_1C_{2r}}U
&
-\dfrac{a_1^2C_{1f}+b_1^2C_{1r}+d_1^2C_{2r}}U+m_2d_1U
&
-\dfrac{d_1L_2C_{2r}}U
\\[3mm]
\dfrac{L_2C_{2r}}U
&
-\dfrac{d_1L_2C_{2r}}U+m_2a_2U
&
-\dfrac{L_2^2C_{2r}}U
\end{bmatrix},
}
\tag{P116}
\]

\[
\boxed{
\boldsymbol k_\phi
=C_{2r}\begin{bmatrix}-1\\d_1\\L_2\end{bmatrix}
+F_{h,x1,0}\begin{bmatrix}-1\\d_1\\0\end{bmatrix}
=(C_{2r}+F_{h,x1,0})\begin{bmatrix}-1\\d_1\\0\end{bmatrix}
+L_2C_{2r}\begin{bmatrix}0\\0\\1\end{bmatrix},
\qquad
\boldsymbol G_e=
\begin{bmatrix}
C_{1f}\\a_1C_{1f}\\0
\end{bmatrix}.
}
\tag{P117}
\]

于是三行动力学方程合并写为：

\[
\boxed{
M_e\dot{\boldsymbol\eta}=K_e\boldsymbol\eta+\boldsymbol k_\phi\phi+\boldsymbol G_e\delta.
}
\tag{P118}
\]

**各项的物理含义：** 三行依次对应整车总横向力（沿 \(y_1\) 轴）、牵引车对质心 \(O_1\) 的偏航力矩、半挂车对铰接点 \(P_h\) 的偏航力矩。在这组行基下，列向量 \([-1,\ d_1,\ 0]^T\) 代表作用在铰接点 \(P_h\)、沿车体 \(-y\) 方向（向右）的单位横向力（总横向力为 \(-1\)，对 \(O_1\) 的力矩为 \((-d_1)(-1)=+d_1\)，对 \(P_h\) 的力矩为 \(0\)；把它记在牵引车还是半挂车上结果相同，物理上 \(-F_{h,x1,0}\phi\) 来自半挂车 \(y_2\) 方程 (P92)）：

- \(F_{h,x1,0}[-1,\ d_1,\ 0]^T\phi\) 就是近似 (D45) 漏算的作用在铰接点上的横向投影力 \(-F_{h,x1,0}\phi\)：当半挂车拉牵引车（\(F_{h,x1,0}<0\)）且左转（\(\phi>0\)）时，该力指向 \(+y_1\)（弯心内侧）；当半挂车推牵引车（\(F_{h,x1,0}>0\)）时指向弯外；
- 第二种写法表明，在铰接角列 \(\boldsymbol k_\phi\) 的前两行中，半挂车轴侧偏刚度等效变为 \(C_{2r}+F_{h,x1,0}\)（\(K_e\) 中的 \(C_{2r}\) 不变）；
- \(M_e\)、\(K_e\)、\(\boldsymbol G_e\) 均与第 2 篇式 (D93)–(D95) 完全一致。

**文献对照：** Chen 与 Tomizuka [10] 第 4.1 节式 (6)–(11)（第 11 页）用 Lagrange 方程得到同一质量矩阵（差一个坐标变换），
对应关系见第 2 篇 8.7 节。

### 10.8 对新旧模型均成立的恒等式与第 4 篇路线对照

将第二行式 (P102) 加上 \(d_1\) 倍第一行式 (P97)：
- 左端：\([-m_2d_1+d_1(m_1+m_2)]\dot v_{y1}+[I_1+m_2d_1^2-m_2d_1^2]\dot r_1+[m_2d_1a_2-m_2d_1a_2]\dot r_2=m_1d_1\dot v_{y1}+I_1\dot r_1\)；
- 右端：\(-d_1F_{2r}+d_1F_{2r}=0\)，且 \(+d_1F_{h,x1,0}\phi-d_1F_{h,x1,0}\phi=0\)。整理得：

\[
\boxed{
m_1d_1\dot v_{y1}+I_1\dot r_1
=(a_1+d_1)F_{1f}-(b_1-d_1)F_{1r}-m_1d_1Ur_1.
}
\tag{P119}
\]

式 (P119) 正是牵引车对铰接点 \(P_h\) 的偏航力矩方程（第 4 篇式 (E3L)），其中完全不含 \(\phi\) 和半挂车参数，因为所有与半挂车相关的力（轮胎力 \(F_{2r}\) 及铰接力）通过铰接点传给牵引车时力臂均为零。由于 \(\boldsymbol a_\phi=M_e^{-1}\boldsymbol k_\phi=[a_{14},\ a_{24},\ a_{34}]^T\) 满足 \(M_e\boldsymbol a_\phi=\boldsymbol k_\phi\)，将 \(M_e\boldsymbol a_\phi=\boldsymbol k_\phi\) 的第二行加上 \(d_1\) 倍第一行，由 \(k_2+d_1k_1=d_1(C_{2r}+F_{h,x1,0})-d_1(C_{2r}+F_{h,x1,0})=0\) 立即得到 \(m_1d_1a_{14}+I_1a_{24}=0\)，即：

\[
\boxed{
a_{24}=-\frac{m_1d_1}{I_1}\,a_{14}.
}
\tag{P120}
\]

**与第 4 篇无铰接力推导路线的对照：**
- 第 4 篇沿铰接力不做虚功的方向列方程，全程不引入铰接力分量，得到含纵向加速度 \(a_x\) 的一般铰接角列式 (W53)、(W56)；令 \(a_x=0\)（第 4 篇 9.10 节"特例二"，即恒速；此时第 4 篇中半挂车纵向外力的工作点值就等于本文的 \(F_{h,x1,0}\)），两式逐项退化为本文式 (P117)，两条完全独立的路线给出同一结果；
- 第 4 篇 9.10 节同时证明：变速（\(a_x\ne 0\)）时，\(-F_{h,x1,0}\phi\) 项与约束导数中的 \(\dot U\phi\) 项必须同时保留。本文限定恒速（\(a_x=0\)），与该结论完全自洽；变速时缺少的项见 14.4 节。

---

## 11. 从有效质量矩阵到标准四状态模型

### 11.1 第四状态与描述矩阵形式

式 (P118) 右端显式含铰接角 \(\phi\)，而由式 (P34) 有 \(\dot\phi=r_1-r_2\)，因此三维变量 \(\boldsymbol\eta\) 不能单独闭合。定义四维物理状态向量：

\[
\boxed{
\boldsymbol x_p=
\begin{bmatrix}
v_{y1}\\r_1\\r_2\\\phi
\end{bmatrix}.
}
\tag{P121}
\]

记 \(\boldsymbol k_\phi=[k_1,\ k_2,\ k_3]^T\)，即 \(k_1=-(C_{2r}+F_{h,x1,0})\)、\(k_2=d_1(C_{2r}+F_{h,x1,0})\)、\(k_3=L_2C_{2r}\)。将式 (P118) 与 \(\dot\phi=r_1-r_2\) 合并为四状态描述矩阵形式：

\[
\boxed{
\mathcal M\dot{\boldsymbol x}_p=\mathcal K\boldsymbol x_p+\mathcal G\delta,
}
\tag{P122}
\]

\[
\boxed{
\mathcal M=
\begin{bmatrix}
m_1+m_2&-m_2d_1&-m_2a_2&0\\
-m_2d_1&I_1+m_2d_1^2&m_2d_1a_2&0\\
-m_2a_2&m_2d_1a_2&I_2+m_2a_2^2&0\\
0&0&0&1
\end{bmatrix},
}
\tag{P123}
\]

\[
\boxed{
\mathcal K=
\begin{bmatrix}
(K_e)_{11}&(K_e)_{12}&(K_e)_{13}&-(C_{2r}+F_{h,x1,0})\\
(K_e)_{21}&(K_e)_{22}&(K_e)_{23}&d_1(C_{2r}+F_{h,x1,0})\\
(K_e)_{31}&(K_e)_{32}&(K_e)_{33}&L_2C_{2r}\\
0&1&-1&0
\end{bmatrix},
\qquad
\mathcal G=
\begin{bmatrix}
C_{1f}\\a_1C_{1f}\\0\\0
\end{bmatrix}.
}
\tag{P124}
\]

检查第四行展开：

\[
0\dot v_{y1}+0\dot r_1+0\dot r_2+1\cdot\dot\phi
=0v_{y1}+1\cdot r_1+(-1)\cdot r_2+0\phi
\quad\Longleftrightarrow\quad
\dot\phi=r_1-r_2.
\tag{P125}
\]

\(\mathcal M\) 是描述矩阵，只对左上 \(3\times3\) 惯性块 \(M_e\) 做量纲解释。

### 11.2 有效质量矩阵的逆与正定性

令对称矩阵 \(M_e\) 的六个独立元素记为：

\[
\begin{aligned}
\mu_{11}&=m_1+m_2,&
\mu_{12}&=-m_2d_1,&
\mu_{13}&=-m_2a_2,\\
\mu_{22}&=I_1+m_2d_1^2,&
\mu_{23}&=m_2d_1a_2,&
\mu_{33}&=I_2+m_2a_2^2,
\end{aligned}
\qquad
M_e=
\begin{bmatrix}
\mu_{11}&\mu_{12}&\mu_{13}\\
\mu_{12}&\mu_{22}&\mu_{23}\\
\mu_{13}&\mu_{23}&\mu_{33}
\end{bmatrix}.
\tag{P126}
\]

按第一行代数余子式展开行列式 \(\det M_e\)：

\[
\boxed{
\begin{aligned}
\det M_e={}&
\mu_{11}(\mu_{22}\mu_{33}-\mu_{23}^2)
-\mu_{12}(\mu_{12}\mu_{33}-\mu_{13}\mu_{23})
+\mu_{13}(\mu_{12}\mu_{23}-\mu_{13}\mu_{22}).
\end{aligned}}
\tag{P127}
\]

逐项代入式 (P126) 化简：
- \(\mu_{22}\mu_{33}-\mu_{23}^2=(I_1+m_2d_1^2)(I_2+m_2a_2^2)-m_2^2d_1^2a_2^2=I_1I_2+m_2(I_1a_2^2+I_2d_1^2)\)；
- \(\mu_{12}\mu_{33}-\mu_{13}\mu_{23}=-m_2d_1(I_2+m_2a_2^2)+m_2^2d_1a_2^2=-m_2d_1I_2\)；
- \(\mu_{12}\mu_{23}-\mu_{13}\mu_{22}=-m_2^2d_1^2a_2+m_2a_2(I_1+m_2d_1^2)=m_2a_2I_1\)。

代回式 (P127)，其中 \(m_2^2(I_1a_2^2+I_2d_1^2)\) 正负相消，得到全正项和形式：

\[
\boxed{
\det M_e=(m_1+m_2)I_1I_2+m_1m_2\left(I_1a_2^2+I_2d_1^2\right)>0.
}
\tag{P128}
\]

此外，对任意非零实向量 \(\boldsymbol\xi=[\xi_1,\ \xi_2,\ \xi_3]^T\ne\boldsymbol 0\) 直接展开二次型并配方：

\[
\boxed{
\begin{aligned}
\boldsymbol\xi^TM_e\boldsymbol\xi
&=(m_1+m_2)\xi_1^2+(I_1+m_2d_1^2)\xi_2^2+(I_2+m_2a_2^2)\xi_3^2-2m_2d_1\xi_1\xi_2-2m_2a_2\xi_1\xi_3+2m_2d_1a_2\xi_2\xi_3\\
&=m_1\xi_1^2+I_1\xi_2^2+I_2\xi_3^2+m_2(\xi_1-d_1\xi_2-a_2\xi_3)^2>0,
\qquad \boldsymbol\xi\neq\boldsymbol 0.
\end{aligned}}
\tag{P129}
\]

故 \(M_e\) 对任意几何参数 \(d_1,a_2\) 严格对称正定，\(M_e^{-1}\) 恒存在。由伴随矩阵给出 \(M_e^{-1}\) 的完整表达式：

\[
\boxed{
M_e^{-1}=
\begin{bmatrix}
q_{11}&q_{12}&q_{13}\\
q_{12}&q_{22}&q_{23}\\
q_{13}&q_{23}&q_{33}
\end{bmatrix},
}
\tag{P130}
\]

\[
\boxed{
\begin{aligned}
q_{11}&=\frac{\mu_{22}\mu_{33}-\mu_{23}^2}{\det M_e},&
q_{12}&=\frac{\mu_{13}\mu_{23}-\mu_{12}\mu_{33}}{\det M_e},\\
q_{13}&=\frac{\mu_{12}\mu_{23}-\mu_{13}\mu_{22}}{\det M_e},&
q_{22}&=\frac{\mu_{11}\mu_{33}-\mu_{13}^2}{\det M_e},\\
q_{23}&=\frac{\mu_{12}\mu_{13}-\mu_{11}\mu_{23}}{\det M_e},&
q_{33}&=\frac{\mu_{11}\mu_{22}-\mu_{12}^2}{\det M_e}.
\end{aligned}}
\tag{P131}
\]

### 11.3 标准四状态矩阵的每个元素

定义：

\[
A_v=M_e^{-1}K_e=
\begin{bmatrix}
a_{11}&a_{12}&a_{13}\\
a_{21}&a_{22}&a_{23}\\
a_{31}&a_{32}&a_{33}
\end{bmatrix},
\qquad
\boldsymbol a_\phi=M_e^{-1}\boldsymbol k_\phi=
\begin{bmatrix}
a_{14}\\a_{24}\\a_{34}
\end{bmatrix},
\qquad
\boldsymbol\beta=M_e^{-1}\boldsymbol G_e=
\begin{bmatrix}
\beta_1\\\beta_2\\\beta_3
\end{bmatrix}.
\tag{P132}
\]

速度子块 \(A_v\) 的九个元素完整展开为：

\[
\boxed{
\begin{aligned}
a_{11}&=q_{11}(K_e)_{11}+q_{12}(K_e)_{21}+q_{13}(K_e)_{31},\\
a_{12}&=q_{11}(K_e)_{12}+q_{12}(K_e)_{22}+q_{13}(K_e)_{32},\\
a_{13}&=q_{11}(K_e)_{13}+q_{12}(K_e)_{23}+q_{13}(K_e)_{33},\\
a_{21}&=q_{12}(K_e)_{11}+q_{22}(K_e)_{21}+q_{23}(K_e)_{31},\\
a_{22}&=q_{12}(K_e)_{12}+q_{22}(K_e)_{22}+q_{23}(K_e)_{32},\\
a_{23}&=q_{12}(K_e)_{13}+q_{22}(K_e)_{23}+q_{23}(K_e)_{33},\\
a_{31}&=q_{13}(K_e)_{11}+q_{23}(K_e)_{21}+q_{33}(K_e)_{31},\\
a_{32}&=q_{13}(K_e)_{12}+q_{23}(K_e)_{22}+q_{33}(K_e)_{32},\\
a_{33}&=q_{13}(K_e)_{13}+q_{23}(K_e)_{23}+q_{33}(K_e)_{33}.
\end{aligned}}
\tag{P133}
\]

铰接角列 \(\boldsymbol a_\phi=M_e^{-1}\boldsymbol k_\phi\) 的三个元素完整展开为：

\[
\boxed{
\begin{aligned}
a_{14}&=q_{11}k_1+q_{12}k_2+q_{13}k_3=(C_{2r}+F_{h,x1,0})(-q_{11}+d_1q_{12})+L_2C_{2r}\,q_{13},\\
a_{24}&=q_{12}k_1+q_{22}k_2+q_{23}k_3=(C_{2r}+F_{h,x1,0})(-q_{12}+d_1q_{22})+L_2C_{2r}\,q_{23},\\
a_{34}&=q_{13}k_1+q_{23}k_2+q_{33}k_3=(C_{2r}+F_{h,x1,0})(-q_{13}+d_1q_{23})+L_2C_{2r}\,q_{33}.
\end{aligned}}
\tag{P134}
\]

前轮转角输入列 \(\boldsymbol\beta=M_e^{-1}\boldsymbol G_e\) 的三个元素完整展开为：

\[
\boxed{
\begin{aligned}
\beta_1&=C_{1f}(q_{11}+a_1q_{12}),\\
\beta_2&=C_{1f}(q_{12}+a_1q_{22}),\\
\beta_3&=C_{1f}(q_{13}+a_1q_{23}).
\end{aligned}}
\tag{P135}
\]

最终得到标准四状态连续时间状态空间方程：

\[
\boxed{
\dot{\boldsymbol x}_p=A_p\boldsymbol x_p+B_p\delta,
\qquad
A_p=
\begin{bmatrix}
a_{11}&a_{12}&a_{13}&a_{14}\\
a_{21}&a_{22}&a_{23}&a_{24}\\
a_{31}&a_{32}&a_{33}&a_{34}\\
0&1&-1&0
\end{bmatrix},
\qquad
B_p=
\begin{bmatrix}
\beta_1\\\beta_2\\\beta_3\\0
\end{bmatrix}.
}
\tag{P136}
\]

令 \(F_{h,x1,0}=0\)，式 (P134)–(P136) 即逐项退化为第 2 篇式 (D110)–(D113)。

### 11.4 两个车体坐标系下的铰接横向力输出

由牵引车横向方程式 (P93) 直接解出牵引车系 \(y_1\) 轴分量 \(F_{h,y1}\)，再代入式 (P87) 得到半挂车系 \(y_2\) 轴分量 \(F_{h,y2}\)：

\[
\boxed{
F_{h,y1}=m_1(\dot v_{y1}+Ur_1)-F_{1f}-F_{1r},
\qquad
F_{h,y2}=-F_{h,y1}-F_{h,x1,0}\,\phi.
}
\tag{P137}
\]

注意式 (P137) 第一式与式 (P99) 完全等价：二者相减恰好就是第一行动力学方程式 (P97)。

---

## 12. 六状态路径误差模型

### 12.1 参考轨迹与误差定义

令时间参考点 \(\boldsymbol p_{\mathrm{ref}}(t)\) 以恒定车速 \(U\) 沿参考切向单位向量 \(\boldsymbol e_{x,\mathrm{ref}}=[\cos\theta_{\mathrm{ref}},\ \sin\theta_{\mathrm{ref}}]^T\) 运动：
\[
\dot{\boldsymbol p}_{\mathrm{ref}}=U\boldsymbol e_{x,\mathrm{ref}}.
\]
参考左向法线单位向量记为 \(\boldsymbol e_{y,\mathrm{ref}}=[-\sin\theta_{\mathrm{ref}},\ \cos\theta_{\mathrm{ref}}]^T\)。以牵引车质心 \(O_1\) 为误差参考点，定义：

- \(e_x=\boldsymbol e_{x,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})\)：纵向匹配误差；
- \(e_y=\boldsymbol e_{y,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})\)：牵引车质心相对时间参考点的左向横向误差；
- \(e_\psi=\theta_1-\theta_{\mathrm{ref}}\)：牵引车航向误差；
- \(\rho=\rho(t)\in C^1\)：左转为正的参考轨迹曲率；\(\dot\rho=d\rho(t)/dt\)：曲率对时间的变化率。

时间参数化参考航向满足：

\[
\boxed{
\dot\theta_{\mathrm{ref}}=U\rho.
}
\tag{P138}
\]

![六状态路径误差几何](images/path_error_geometry.svg)

本文六状态模型采用一阶纵向匹配，不是严格最近点 Frenet 模型；\(e_x\) 只在一阶意义下与横向解耦，并非恒为零（见 14.1 节）。

### 12.2 横向误差运动学

由 \(\dot\theta_{\mathrm{ref}}=U\rho\) 得 \(\dot{\boldsymbol e}_{y,\mathrm{ref}}=-U\rho\,\boldsymbol e_{x,\mathrm{ref}}\)。在线性化平衡点附近 \(\boldsymbol v_{O_1}=U\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}\)，且利用 \(e_\psi=\theta_1-\theta_{\mathrm{ref}}\) 计算点积 \(\boldsymbol e_{y,\mathrm{ref}}^T\boldsymbol e_{x1}=\sin e_\psi\)、\(\boldsymbol e_{y,\mathrm{ref}}^T\boldsymbol e_{y1}=\cos e_\psi\)。对 \(e_y\) 求导：

\[
\begin{aligned}
\dot e_y
&=\dot{\boldsymbol e}_{y,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})
+\boldsymbol e_{y,\mathrm{ref}}^T(\boldsymbol v_{O_1}-\dot{\boldsymbol p}_{\mathrm{ref}})\\
&=-U\rho\,\boldsymbol e_{x,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})
+\boldsymbol e_{y,\mathrm{ref}}^T\big(U\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1}-U\boldsymbol e_{x,\mathrm{ref}}\big)\\
&=-U\rho e_x+U\sin e_\psi+v_{y1}\cos e_\psi.
\end{aligned}
\tag{P139}
\]

按第 1 章阶次表 (P1)，\(U\rho e_x=U(L_1\rho)(e_x/L_1)=O(\varepsilon^2)U\)，\(\sin e_\psi=e_\psi+O(\varepsilon^3)\)，\(v_{y1}\cos e_\psi=v_{y1}+O(\varepsilon^3)U\)。保留一阶项得 \(\dot e_y=v_{y1}+Ue_\psi\)，解出 \(v_{y1}\)：

\[
\boxed{
v_{y1}=\dot e_y-Ue_\psi.
}
\tag{P140}
\]

在 \(U\) 恒定时对式 (P140) 求导：

\[
\boxed{
\dot v_{y1}=\ddot e_y-U\dot e_\psi
\qquad\Longleftrightarrow\qquad
\ddot e_y=\dot v_{y1}+U\dot e_\psi.
}
\tag{P141}
\]

（变速时还会多出 \(\dot Ue_\psi\)，见第 2 篇式 (D154) 及本文 14.4 节。）

### 12.3 航向误差运动学

对 \(e_\psi=\theta_1-\theta_{\mathrm{ref}}\) 求导并代入式 (P138)：

\[
\dot e_\psi=\dot\theta_1-\dot\theta_{\mathrm{ref}}=r_1-U\rho.
\tag{P142}
\]

解出 \(r_1\) 并在 \(U\) 恒定时继续求导：

\[
\boxed{
r_1=\dot e_\psi+U\rho,
\qquad
\dot r_1=\ddot e_\psi+U\dot\rho.
}
\tag{P143}
\]

（变速时第二式还会多出 \(\dot U\rho\)，见第 2 篇式 (D155) 及本文 14.4 节。）

### 12.4 半挂车偏航角速度转换

由 \(\dot\phi=r_1-r_2\) 及式 (P143) 得 \(r_2\) 及其导数：

\[
\boxed{
r_2=r_1-\dot\phi=\dot e_\psi+U\rho-\dot\phi,
\qquad
\dot r_2=\ddot e_\psi+U\dot\rho-\ddot\phi.
}
\tag{P144}
\]

### 12.5 完整状态转换矩阵

定义六维路径跟踪控制状态向量：

\[
\boxed{
\boldsymbol x_c=
\begin{bmatrix}
e_y\\\dot e_y\\e_\psi\\\dot e_\psi\\\phi\\\dot\phi
\end{bmatrix}.
}
\tag{P145}
\]

合并式 (P140)、(P143)、(P144) 与恒等式 \(\phi=\phi\)，写成矩阵形式：

\[
\boxed{
\boldsymbol x_p=T\boldsymbol x_c+\boldsymbol t_\rho\rho,
}
\tag{P146}
\]

\[
\boxed{
T=
\begin{bmatrix}
0&1&-U&0&0&0\\
0&0&0&1&0&0\\
0&0&0&1&0&-1\\
0&0&0&0&1&0
\end{bmatrix},
\qquad
\boldsymbol t_\rho=
\begin{bmatrix}
0\\U\\U\\0
\end{bmatrix}.
}
\tag{P147}
\]

逐行核对：

\[
\begin{aligned}
v_{y1}&=\dot e_y-Ue_\psi,\\
r_1&=\dot e_\psi+U\rho,\\
r_2&=\dot e_\psi-\dot\phi+U\rho,\\
\phi&=\phi.
\end{aligned}
\tag{P148}
\]

### 12.6 物理模型的标量形式

将四状态模型式 (P136) 前三行写出标量形式：

\[
\boxed{
\begin{aligned}
\dot v_{y1}&=a_{11}v_{y1}+a_{12}r_1+a_{13}r_2+a_{14}\phi+\beta_1\delta,\\
\dot r_1&=a_{21}v_{y1}+a_{22}r_1+a_{23}r_2+a_{24}\phi+\beta_2\delta,\\
\dot r_2&=a_{31}v_{y1}+a_{32}r_1+a_{33}r_2+a_{34}\phi+\beta_3\delta.
\end{aligned}}
\tag{P149}
\]

### 12.7 逐步推导 \(\ddot e_y\)

将式 (P148) 代入式 (P149) 第一行：

\[
\begin{aligned}
\dot v_{y1}
={}&a_{11}(\dot e_y-Ue_\psi)
+a_{12}(\dot e_\psi+U\rho)\\
&+a_{13}(\dot e_\psi+U\rho-\dot\phi)
+a_{14}\phi+\beta_1\delta.
\end{aligned}
\tag{P150}
\]

去括号并按误差状态合并同类项：

\[
\begin{aligned}
\dot v_{y1}
={}&a_{11}\dot e_y-Ua_{11}e_\psi
+(a_{12}+a_{13})\dot e_\psi\\
&+a_{14}\phi-a_{13}\dot\phi
+U(a_{12}+a_{13})\rho+\beta_1\delta.
\end{aligned}
\tag{P151}
\]

将式 (P151) 代入式 (P141) 的 \(\ddot e_y=\dot v_{y1}+U\dot e_\psi\)：

\[
\boxed{
\begin{aligned}
\ddot e_y
={}&a_{11}\dot e_y-Ua_{11}e_\psi
+(a_{12}+a_{13}+U)\dot e_\psi\\
&+a_{14}\phi-a_{13}\dot\phi
+U(a_{12}+a_{13})\rho+\beta_1\delta.
\end{aligned}}
\tag{P152}
\]

### 12.8 逐步推导 \(\ddot e_\psi\)

将式 (P148) 代入式 (P149) 第二行：

\[
\begin{aligned}
\dot r_1
={}&a_{21}(\dot e_y-Ue_\psi)
+a_{22}(\dot e_\psi+U\rho)\\
&+a_{23}(\dot e_\psi+U\rho-\dot\phi)
+a_{24}\phi+\beta_2\delta.
\end{aligned}
\tag{P153}
\]

展开并代入式 (P143) 的 \(\ddot e_\psi=\dot r_1-U\dot\rho\)：

\[
\boxed{
\begin{aligned}
\ddot e_\psi
={}&a_{21}\dot e_y-Ua_{21}e_\psi
+(a_{22}+a_{23})\dot e_\psi\\
&+a_{24}\phi-a_{23}\dot\phi
+U(a_{22}+a_{23})\rho+\beta_2\delta-U\dot\rho.
\end{aligned}}
\tag{P154}
\]

### 12.9 逐步推导 \(\ddot\phi\)

对 \(\dot\phi=r_1-r_2\) 求导得 \(\ddot\phi=\dot r_1-\dot r_2\)。用式 (P149) 第二行减去第三行：

\[
\begin{aligned}
\ddot\phi
={}&(a_{21}-a_{31})v_{y1}
+(a_{22}-a_{32})r_1\\
&+(a_{23}-a_{33})r_2
+(a_{24}-a_{34})\phi
+(\beta_2-\beta_3)\delta.
\end{aligned}
\tag{P155}
\]

代入式 (P148) 并合并同类项：

\[
\boxed{
\begin{aligned}
\ddot\phi
={}&(a_{21}-a_{31})\dot e_y
-U(a_{21}-a_{31})e_\psi\\
&+(a_{22}-a_{32}+a_{23}-a_{33})\dot e_\psi\\
&+(a_{24}-a_{34})\phi
+(-a_{23}+a_{33})\dot\phi\\
&+U(a_{22}-a_{32}+a_{23}-a_{33})\rho
+(\beta_2-\beta_3)\delta.
\end{aligned}}
\tag{P156}
\]

### 12.10 组装六状态误差矩阵

控制状态导数为 \(\dot{\boldsymbol x}_c=[\dot e_y,\ \ddot e_y,\ \dot e_\psi,\ \ddot e_\psi,\ \dot\phi,\ \ddot\phi]^T\)。由式 (P152)、(P154)、(P156) 组装得到：

\[
\boxed{
\dot{\boldsymbol x}_c
=A_c\boldsymbol x_c+B_c\delta
+E_\rho\rho+E_{\dot\rho}\dot\rho,
}
\tag{P157}
\]

\[
\boxed{
A_c=
\begin{bmatrix}
0&1&0&0&0&0\\
0&a_{11}&-Ua_{11}&a_{12}+a_{13}+U&a_{14}&-a_{13}\\
0&0&0&1&0&0\\
0&a_{21}&-Ua_{21}&a_{22}+a_{23}&a_{24}&-a_{23}\\
0&0&0&0&0&1\\
0&a_{21}-a_{31}&-U(a_{21}-a_{31})&
a_{22}-a_{32}+a_{23}-a_{33}&
a_{24}-a_{34}&-a_{23}+a_{33}
\end{bmatrix},
}
\tag{P158}
\]

\[
\boxed{
B_c=
\begin{bmatrix}
0\\\beta_1\\0\\\beta_2\\0\\\beta_2-\beta_3
\end{bmatrix},
\qquad
E_\rho=U
\begin{bmatrix}
0\\
a_{12}+a_{13}\\
0\\
a_{22}+a_{23}\\
0\\
a_{22}-a_{32}+a_{23}-a_{33}
\end{bmatrix},
\qquad
E_{\dot\rho}=
\begin{bmatrix}
0\\0\\0\\-U\\0\\0
\end{bmatrix}.
}
\tag{P159}
\]

形式与第 2 篇式 (D140)–(D144) 完全一致；铰接纵向力 \(F_{h,x1,0}\) 通过式 (P134) 的 \(a_{14},a_{24},a_{34}\) 进入 \(A_c\) 第五列的三个元素：

\[
A_c(2,5)=a_{14},\qquad
A_c(4,5)=a_{24},\qquad
A_c(6,5)=a_{24}-a_{34},
\tag{P160}
\]

其中 \(-A_c(6,5)=-(a_{24}-a_{34})\) 为铰接角振子模态的等效回复刚度。

**文献对照：** Chen 与 Tomizuka [10] 第 4.2 节（第 12–13 页）把线性模型换到道路中心线坐标下，式 (17) 中的
\(E\dot\varepsilon_d+F\ddot\varepsilon_d\)（该文记号，\(\varepsilon_d\) 为期望横摆角，与本文阶次记号 \(\varepsilon\) 无关）与式 (P157) 的 \(E_\rho\rho+E_{\dot\rho}\dot\rho\) 结构相同，见第 2 篇 10.10 节。该文取恒速。

---

## 13. 稳态与静态稳定性

考虑恒速定曲率稳态圆周运动：令 \(\dot v_{y1}=0\)、\(\dot r_1=\dot r_2=0\)、\(\dot\phi=0\)。由 \(\dot\phi=r_1-r_2=0\) 得两车稳态偏航角速度相等，记为 \(r_1=r_2=r\)；路径曲率为 \(\rho=r/U\)，向心侧向加速度为 \(a_y=Ur=U^2\rho\)。

### 13.1 三条稳态力与力矩平衡方程

在式 (P105)（第三行）、式 (P97)（第一行）和式 (P119)（牵引车对 \(P_h\) 的力矩恒等式）中代入 \(\dot v_{y1}=\dot r_1=\dot r_2=0\) 与 \(Ur_1=Ur=a_y\)：

1. 由式 (P105) 得 \(0=-L_2F_{2r}+m_2a_2a_y\)，两边除以 \(L_2\)：

\[
F_{2r}=\frac{m_2a_2}{L_2}\,a_y.
\tag{P161}
\]

2. 由式 (P97) 得 \(0=F_{1f}+F_{1r}+F_{2r}-(m_1+m_2)a_y-F_{h,x1,0}\phi\)。将式 (P161) 代入并利用 \(L_2=a_2+b_2\) 化简 \(m_2-m_2a_2/L_2=m_2(L_2-a_2)/L_2=m_2b_2/L_2\)：

\[
\begin{aligned}
F_{1f}+F_{1r}
&=(m_1+m_2)a_y+F_{h,x1,0}\phi-\frac{m_2a_2}{L_2}a_y\\
&=\left(m_1+\frac{m_2b_2}{L_2}\right)a_y+F_{h,x1,0}\phi.
\end{aligned}
\tag{P162}
\]

3. 由式 (P119) 直接得：

\[
(a_1+d_1)F_{1f}-(b_1-d_1)F_{1r}=m_1d_1a_y.
\tag{P163}
\]

引入半挂车轴等效质量份额 \(W_{2r}\) 与计入牵引销垂向载荷份额后的牵引车等效质量 \(m_1'\)：

\[
\boxed{
W_{2r}=\frac{m_2a_2}{L_2},\qquad
m_1'=m_1+\frac{m_2b_2}{L_2}.
}
\tag{P164}
\]

合并式 (P161)–(P163) 得到稳态轮胎侧偏力满足的三条代数方程：

\[
\boxed{
\begin{aligned}
F_{2r}&=W_{2r}a_y,\\
F_{1f}+F_{1r}&=m_1'a_y+F_{h,x1,0}\phi,\\
(a_1+d_1)F_{1f}-(b_1-d_1)F_{1r}&=m_1d_1a_y.
\end{aligned}}
\tag{P165}
\]

### 13.2 逐步解出牵引车前后轴稳态侧偏力

式 (P165) 后两式是关于 \((F_{1f},F_{1r})\) 的二元一次方程组：

\[
\begin{bmatrix}
1&1\\
a_1+d_1&-(b_1-d_1)
\end{bmatrix}
\begin{bmatrix}
F_{1f}\\F_{1r}
\end{bmatrix}
=
\begin{bmatrix}
m_1'a_y+F_{h,x1,0}\phi\\
m_1d_1a_y
\end{bmatrix}.
\tag{P166}
\]

计算系数行列式：

\[
\det\begin{bmatrix}1&1\\a_1+d_1&-(b_1-d_1)\end{bmatrix}
=-(b_1-d_1)-(a_1+d_1)
=-(a_1+b_1)=-L_1\neq 0.
\tag{P167}
\]

按克拉默法则（或消元法：第一式乘 \((b_1-d_1)\) 加第二式消去 \(F_{1r}\)；第一式乘 \((a_1+d_1)\) 减第二式消去 \(F_{1f}\)）逐项求解：

\[
\begin{aligned}
L_1F_{1f}
&=(b_1-d_1)(m_1'a_y+F_{h,x1,0}\phi)+m_1d_1a_y
=\big[m_1d_1+(b_1-d_1)m_1'\big]a_y+(b_1-d_1)F_{h,x1,0}\phi,\\
L_1F_{1r}
&=(a_1+d_1)(m_1'a_y+F_{h,x1,0}\phi)-m_1d_1a_y
=\big[(a_1+d_1)m_1'-m_1d_1\big]a_y+(a_1+d_1)F_{h,x1,0}\phi.
\end{aligned}
\tag{P168}
\]

两边除以 \(L_1\)，得到：

\[
\boxed{
\begin{gathered}
F_{1f}=A_fa_y+B_fF_{h,x1,0}\phi,\qquad
F_{1r}=A_ra_y+B_rF_{h,x1,0}\phi,\\
A_f=\frac{m_1d_1+(b_1-d_1)m_1'}{L_1},\quad
A_r=\frac{(a_1+d_1)m_1'-m_1d_1}{L_1},\quad
B_f=\frac{b_1-d_1}{L_1},\quad
B_r=\frac{a_1+d_1}{L_1}.
\end{gathered}}
\tag{P169}
\]

核对恒等关系：\(A_f+A_r=m_1'\)，\(B_f+B_r=1\)。物理含义：铰接点上因坐标旋转多出的横向力 \(-F_{h,x1,0}\phi\) 由牵引车前、后轴按杠杆比 \(B_f:B_r\) 分担；当 \(d_1=b_1\)（后轴中心铰接）时 \(B_f=0\)、\(B_r=1\)，全部由牵引车后轴承担，且 \(A_f=m_1b_1/L_1\)、\(A_r=m_1a_1/L_1+m_2b_2/L_2\)。

### 13.3 稳态几何与侧偏角关系

在侧偏角定义式 (P76)、(P77) 与式 (P80) 中令 \(r_1=r_2=r=U\rho\)，分别作差消去横向速度 \(v_{y1}\)：

1. 计算 \(\alpha_{1f}-\alpha_{1r}\)：

\[
\alpha_{1f}-\alpha_{1r}
=\left(\delta-\frac{v_{y1}+a_1r}{U}\right)-\left(-\frac{v_{y1}-b_1r}{U}\right)
=\delta-\frac{(a_1+b_1)r}{U}
=\delta-L_1\rho.
\tag{P170}
\]

2. 计算 \(\alpha_{1r}-\alpha_{2r}\)（代入式 (P80)）：

\[
\begin{aligned}
\alpha_{1r}-\alpha_{2r}
&=\left(-\frac{v_{y1}-b_1r}{U}\right)-\left(-\frac{v_{y1}-d_1r-L_2r+U\phi}{U}\right)\\
&=\frac{(b_1-d_1-L_2)r}{U}+\phi
=\phi-\big[L_2-(b_1-d_1)\big]\rho.
\end{aligned}
\tag{P171}
\]

记等效半挂车轴距 \(L_2'=L_2-(b_1-d_1)\)，整理式 (P170)、(P171) 得：

\[
\boxed{
\delta=L_1\rho+\alpha_{1f}-\alpha_{1r},\qquad
\phi=L_2'\rho+\alpha_{1r}-\alpha_{2r},\qquad
L_2'=L_2-(b_1-d_1).
}
\tag{P172}
\]

### 13.4 逐步推导闭式稳态增益

将线性轮胎本构 \(\alpha_{1f}=F_{1f}/C_{1f}\)、\(\alpha_{1r}=F_{1r}/C_{1r}\)、\(\alpha_{2r}=F_{2r}/C_{2r}\) 连同式 (P165)、(P169) 代入式 (P172)：

1. 先代入式 (P172) 第二式求 \(\phi\)：

\[
\phi
=L_2'\rho+\frac{A_ra_y+B_rF_{h,x1,0}\phi}{C_{1r}}-\frac{W_{2r}a_y}{C_{2r}}
=L_2'\rho+\left(\frac{A_r}{C_{1r}}-\frac{W_{2r}}{C_{2r}}\right)a_y+\frac{B_rF_{h,x1,0}}{C_{1r}}\phi.
\tag{P173}
\]

将右端含 \(\phi\) 的项移到左端，并代入 \(a_y=U^2\rho\)：

\[
\left(1-\frac{B_rF_{h,x1,0}}{C_{1r}}\right)\phi
=\left[L_2'+\left(\frac{A_r}{C_{1r}}-\frac{W_{2r}}{C_{2r}}\right)U^2\right]\rho.
\tag{P174}
\]

2. 再代入式 (P172) 第一式求 \(\delta\)：

\[
\begin{aligned}
\delta
&=L_1\rho+\frac{A_fa_y+B_fF_{h,x1,0}\phi}{C_{1f}}-\frac{A_ra_y+B_rF_{h,x1,0}\phi}{C_{1r}}\\
&=L_1\rho+\left(\frac{A_f}{C_{1f}}-\frac{A_r}{C_{1r}}\right)U^2\rho+\left(\frac{B_f}{C_{1f}}-\frac{B_r}{C_{1r}}\right)F_{h,x1,0}\phi.
\end{aligned}
\tag{P175}
\]

统一定义四个无量纲/梯度特征参数：

\[
\boxed{
K_u=\frac{A_f}{C_{1f}}-\frac{A_r}{C_{1r}},\qquad
K_\phi=\frac{A_r}{C_{1r}}-\frac{W_{2r}}{C_{2r}},\qquad
\Gamma=1-\frac{B_rF_{h,x1,0}}{C_{1r}},\qquad
c_F=\left(\frac{B_f}{C_{1f}}-\frac{B_r}{C_{1r}}\right)F_{h,x1,0}.
}
\tag{P176}
\]

当 \(\Gamma\ne 0\) 时，由式 (P174) 解出 \(\phi\)，再代回式 (P175) 得到 \(\delta=D\rho\)：

\[
\boxed{
\phi=\frac{L_2'+K_\phi U^2}{\Gamma}\,\rho,\qquad
\delta=D\rho,\qquad
D=L_1+K_uU^2+\frac{c_F}{\Gamma}\big(L_2'+K_\phi U^2\big).
}
\tag{P177}
\]

利用 \(\rho=\delta/D\)、\(r_1=U\rho\)、\(a_y=U^2\rho\)，立即写出对前轮转角 \(\delta\) 的三个稳态传递增益：

\[
\boxed{
\frac{r_1}{\delta}=\frac{U}{D},\qquad
\frac{a_y}{\delta}=\frac{U^2}{D},\qquad
\frac{\phi}{\delta}=\frac{L_2'+K_\phi U^2}{\Gamma D}.
}
\tag{P178}
\]

牵引车质心的稳态横向速度由式 (P77) 的 \(\alpha_{1r}=-(v_{y1}-b_1r)/U=F_{1r}/C_{1r}\) 与式 (P169) 得到：

\[
\frac{v_{y1}}{\delta}=\frac{U}{D}\left[b_1-\frac{A_rU^2}{C_{1r}}-\frac{B_rF_{h,x1,0}}{C_{1r}}\cdot\frac{L_2'+K_\phi U^2}{\Gamma}\right].
\]

当 \(F_{h,x1,0}=0\) 时，\(\Gamma=1\)、\(c_F=0\)，退化为第 2 篇模型的 \(D=L_1+K_uU^2\)、\(\phi=(L_2'+K_\phi U^2)\rho\)。

### 13.5 静态发散临界车速与特征根过零判据

稳态分母 \(D=0\) 时稳态增益趋于无穷大。令式 (P177) 的 \(D=0\)：

\[
\left(L_1+\frac{c_F}{\Gamma}L_2'\right)+\left(K_u+\frac{c_F}{\Gamma}K_\phi\right)U^2=0,
\tag{P179}
\]

解出静态发散临界车速平方：

\[
\boxed{
U_{\mathrm{crit}}^2=-\frac{L_1+(c_F/\Gamma)L_2'}{K_u+(c_F/\Gamma)K_\phi}
=-\frac{\Gamma L_1+c_F L_2'}{\Gamma K_u+c_F K_\phi}
}
\tag{P180}
\]

（设 \(\Gamma>0\)（即 \(F_{h,x1,0}<C_{1r}/B_r\)，实际工况都满足）且低速极限式 (P186) 为正；\(d_1=b_1\) 时后者等价于 \(F_{h,x1,0}<C_{1r}L_1/(L_1+L_2)\)，仓库参数下约 109 kN，远超实际推力。此时右端严格为正则存在实临界车速 \(U_{\mathrm{crit}}>0\)，否则在全速域内无静态发散；若低速极限非正，\(D<0\) 使 \(\det A_p<0\)，低速下即已静态失稳。）

下面严格证明 \(\det A_p=0\Longleftrightarrow \Gamma D=0\)：
在稳态方程 \(K_e[v_{y1},\ r,\ r]^T+\boldsymbol k_\phi\phi=-\boldsymbol G_e\delta\) 中，未知量 \([v_{y1},\ r,\ \phi]^T\) 的 \(3\times 3\) 系数矩阵为
\(S_{\mathrm{ss}}=\big[(K_e)_{:,1},\ (K_e)_{:,2}+(K_e)_{:,3},\ \boldsymbol k_\phi\big]\)。直接展开三阶行列式并化简可得精确因式分解：

\[
\boxed{
\det S_{\mathrm{ss}}=\frac{C_{1f}C_{1r}C_{2r}L_1L_2\,\Gamma\,D}{U^2}.
}
\tag{P181}
\]

另一方面，对式 (P124) 的 \(4\times 4\) 矩阵 \(\mathcal K\) 做不改变行列式值的初等列变换"把第 3 列加到第 2 列"：

\[
\det\mathcal K
=\det\begin{bmatrix}
(K_e)_{:,1}&(K_e)_{:,2}+(K_e)_{:,3}&(K_e)_{:,3}&\boldsymbol k_\phi\\
0&0&-1&0
\end{bmatrix}
=(-1)^{4+3}\cdot(-1)\cdot\det S_{\mathrm{ss}}
=+\det S_{\mathrm{ss}}.
\tag{P182}
\]

又由 \(\mathcal M\dot{\boldsymbol x}_p=\mathcal K\boldsymbol x_p+\mathcal G\delta\) 有 \(A_p=\mathcal M^{-1}\mathcal K\)，且 \(\det\mathcal M=\det M_e>0\)，故：

\[
\boxed{
\det A_p=\frac{\det\mathcal K}{\det\mathcal M}=\frac{\det S_{\mathrm{ss}}}{\det M_e}=\frac{C_{1f}C_{1r}C_{2r}L_1L_2\,\Gamma\,D}{\det M_e\,U^2}.
}
\tag{P183}
\]

因此在 \(\Gamma\ne 0\)（即 \(F_{h,x1,0}\ne C_{1r}/B_r\)）时，\(D=0\) 与 \(\det A_p=0\)（\(A_p\) 出现实特征值穿过零点，发生静态发散失稳）严格等价！

考察后轴中心铰接特例 \(d_1=b_1\)：此时 \(L_2'=L_2\)，\(B_f=0\)，\(B_r=1\)，代入式 (P176) 得：

\[
\Gamma=1-\frac{F_{h,x1,0}}{C_{1r}}=\frac{C_{1r}-F_{h,x1,0}}{C_{1r}},\qquad
c_F=-\frac{F_{h,x1,0}}{C_{1r}},\qquad
\frac{c_F}{\Gamma}=-\frac{F_{h,x1,0}}{C_{1r}-F_{h,x1,0}}.
\tag{P184}
\]

记无量纲推力比 \(\gamma_F=-c_F/\Gamma\)，代入式 (P180) 得：

\[
\boxed{
U_{\mathrm{crit}}^2=-\frac{L_1-\gamma_F L_2}{K_u-\gamma_F K_\phi},\qquad
\gamma_F=\frac{F_{h,x1,0}}{C_{1r}-F_{h,x1,0}}.
}
\tag{P185}
\]

半挂车推牵引车（\(F_{h,x1,0}>0,\ \gamma_F>0\)）时分子减小，在仓库参数（\(K_u<0,\ K_\phi>0\)）下分母同时更负，临界车速显著降低；半挂车拉牵引车（\(F_{h,x1,0}<0,\ \gamma_F<0\)）时临界车速升高。

### 13.6 低速极限与两个坐标系下的稳态铰接横向力

在式 (P177) 中令 \(U\to 0\)，得到低速阿克曼转向比极限：

\[
\boxed{
\lim_{U\to0}\frac{\delta}{\rho}=L_1+\frac{c_F}{\Gamma}L_2'.
}
\tag{P186}
\]

第 2 篇模型的低速极限为纯几何轴距 \(L_1\)；本文模型中，即使 \(a_y=U^2\rho\to 0\)，非零铰接角 \(\phi\to (L_2'/\Gamma)\rho\) 仍会在铰接点产生横向投影力 \(-F_{h,x1,0}\phi\)，迫使牵引车轮胎在极低速下也产生侧偏角，从而改变同曲率所需的转角。

再求稳态铰接横向力：将稳态条件 \(\dot v_{y1}=0,Ur_1=a_y\) 与式 (P165) 第二式 \(F_{1f}+F_{1r}=m_1'a_y+F_{h,x1,0}\phi\) 代入式 (P137) 第一式，利用 \(m_1-m_1'=-m_2b_2/L_2\)：

\[
\begin{aligned}
F_{h,y1}
&=m_1a_y-(F_{1f}+F_{1r})
=m_1a_y-\big(m_1'a_y+F_{h,x1,0}\phi\big)\\
&=(m_1-m_1')a_y-F_{h,x1,0}\phi
=-\frac{m_2b_2}{L_2}a_y-F_{h,x1,0}\phi.
\end{aligned}
\tag{P187}
\]

再代入式 (P137) 第二式求半挂车坐标系 \(y_2\) 轴分量：

\[
F_{h,y2}=-F_{h,y1}-F_{h,x1,0}\phi
=\left(\frac{m_2b_2}{L_2}a_y+F_{h,x1,0}\phi\right)-F_{h,x1,0}\phi
=\frac{m_2b_2}{L_2}a_y.
\tag{P188}
\]

合并写为：

\[
\boxed{
F_{h,y1}=-\frac{m_2b_2}{L_2}a_y-F_{h,x1,0}\phi,
\qquad
F_{h,y2}=\frac{m_2b_2}{L_2}a_y.
}
\tag{P189}
\]

结论清晰明了：半挂车在半挂车系 \(y_2\) 轴上受到的稳态铰接横向力 \(F_{h,y2}\) 完全由半挂车自身的横向与偏航平衡唯一确定，在给定 \(a_y\) 时与 \(F_{h,x1,0}\) 无关（给定 \(\delta\) 时 \(a_y=U^2\delta/D\) 本身随 \(F_{h,x1,0}\) 变化）；纵向力旋转投影的全部影响都体现在牵引车系 \(y_1\) 轴分量 \(F_{h,y1}\) 比 \(-F_{h,y2}\) 多出了 \(-F_{h,x1,0}\phi\)。

### 13.7 数值常数与低速极限表

第 15 章两组参数的稳态特征常数：

| 参数 | \(A_f\) (kg) | \(A_r\) (kg) | \(W_{2r}\) (kg) | \(K_u\) (s²/m) | \(K_\phi\) (s²/m) | 第 2 篇 \(U_{\mathrm{crit}}\) |
|---|---|---|---|---|---|---|
| 仓库参数（\(C_{1r}=300\) kN/rad） | 5000.0 | 10714.3 | 10285.7 | −0.012987 | +0.015143 | 17.55 m/s |
| \(C_{1r}=600\) kN/rad | 5000.0 | 10714.3 | 10285.7 | +0.004870 | −0.002714 | 无 |

低速极限 \(\lim_{U\to 0}(\delta/\rho)\)：

| 工况 | 仓库参数 (m) | 相对 \(L_1\) | \(C_{1r}=600\) kN/rad (m) | 相对 \(L_1\) |
|---|---|---|---|---|
| 巡航，半挂车阻力 2 kN | 4.046 | +1.2% | 4.023 | +0.6% |
| 恒速，半挂车阻力 10 kN | 4.226 | +5.6% | 4.115 | +2.9% |
| 恒速，半挂车阻力 20 kN | 4.438 | +10.9% | 4.226 | +5.6% |
| 恒速，半挂车推力 10 kN | 3.759 | −6.0% | 3.881 | −3.0% |
| 恒速，半挂车推力 20 kN | 3.500 | −12.5% | 3.759 | −6.0% |

经验判据：\(d_1=b_1\) 时，低速稳态横摆增益 \(r_1/\delta\) 的相对变化按 \(F_{h,x1,0}/C_{1r}\) 一阶展开约为 \((L_2/L_1)F_{h,x1,0}/C_{1r}\)（仓库参数下，半挂车阻力 20 kN 时一阶近似给出 −11.7%，精确值 −9.9%；半挂车推力 20 kN 时一阶近似给出 +11.7%，精确值 +14.3%），车速接近临界车速时该偏差被进一步放大。

---

## 14. 适用边界的逐式推导

### 14.1 纵向匹配误差 \(e_x\) 的真实动态

沿用 12.1 节定义 \(e_x=\boldsymbol e_{x,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})\)。参考点以 \(\dot{\boldsymbol p}_{\mathrm{ref}}=U\boldsymbol e_{x,\mathrm{ref}}\) 运动，参考切向随 \(\dot\theta_{\mathrm{ref}}=U\rho\) 旋转，故 \(\dot{\boldsymbol e}_{x,\mathrm{ref}}=U\rho\,\boldsymbol e_{y,\mathrm{ref}}\)。对 \(e_x\) 逐项求导：

\[
\begin{aligned}
\dot e_x
&=\dot{\boldsymbol e}_{x,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})
+\boldsymbol e_{x,\mathrm{ref}}^T(\boldsymbol v_{O_1}-U\boldsymbol e_{x,\mathrm{ref}})\\
&=U\rho\,\boldsymbol e_{y,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})
+\boldsymbol e_{x,\mathrm{ref}}^T(U\boldsymbol e_{x1}+v_{y1}\boldsymbol e_{y1})-U.
\end{aligned}
\tag{P190}
\]

利用 \(\boldsymbol e_{y,\mathrm{ref}}^T(\boldsymbol p_{O_1}-\boldsymbol p_{\mathrm{ref}})=e_y\) 以及 \(\boldsymbol e_{x,\mathrm{ref}}^T\boldsymbol e_{x1}=\cos e_\psi\)、\(\boldsymbol e_{x,\mathrm{ref}}^T\boldsymbol e_{y1}=-\sin e_\psi\)：

\[
\boxed{
\dot e_x=U\rho e_y+U(\cos e_\psi-1)-v_{y1}\sin e_\psi=U\rho e_y+O(\varepsilon^2)U.
}
\tag{P191}
\]

结论与第 2 篇 11.1 节相同：\(e_x\equiv 0\) 不是不变流形；但式 (P139) 中被舍去的 \(-U\rho e_x=O(\varepsilon^2)U\) 本来就低于一阶保留阶次，故六状态模型只要求 \(e_x/L_1=O(\varepsilon)\)；工程上仓库每拍通过最近点投影重置 \(e_x\)。当大横向误差叠加大曲率使 \(\rho e_y\) 不再是小量时，须改用严格 Frenet 模型。

### 14.2 曲率率 \(\dot\rho\) 的时间导数关系

参考路径按弧长参数化给出 \(\kappa(s)\)，令 \(\rho(t)=\kappa(s(t))\)，由复合函数求导法则及 \(\dot s=U\)：

\[
\boxed{
\dot\rho=\frac{d\kappa}{ds}\,\dot s=U\,\frac{d\kappa}{ds}.
}
\tag{P192}
\]

`ReferencePathPoint::curvatureDerivative` 存储的是空间导数 \(d\kappa/ds\)（单位 \(\mathrm m^{-2}\)），`CurvatureSample::curvatureRate` 要求时间导数 \(\dot\rho\)（单位 \(\mathrm m^{-1}\mathrm s^{-1}\)），传入控制器前必须乘以车速 \(U\)：

```cpp
preview.push_back({reference.curvature,
                   currentSpeed_ * reference.curvatureDerivative});
```

### 14.3 适用范围内主要舍去项的阶次汇总

| 被舍去的项 | 阶次 | 来源与说明 |
|---|---|---|
| \(F_{h,y1}(1-\cos\phi)\) | \(O(\varepsilon^3)\) | 铰接力横向分量因坐标旋转缩短，式 (P88) |
| \(\tilde F_{h,x1}\,\phi\) | \(O(\varepsilon^3)\) | 横向运动诱发的 \(\tilde F_{h,x1}\) 关于横向量为偶，属 \(O(\varepsilon^2)\)，8.2 节 |
| \(F_{h,x1,0}(\sin\phi-\phi)\) | \(O(\varepsilon^3)\) | 正弦函数三次余项 |
| \((U_1-U)r_1\) | \(O(\varepsilon^3)U^2/L_1\) | \(U_1=U+O(\varepsilon^2)U\)，8.2 节 |
| \((U_2-U)r_2\) | \(O(\varepsilon^3)U^2/L_2\) | \(U_2=U+O(\varepsilon^2)U\)，式 (P44) |
| \(F_{1f}(1-\cos\delta)\) | \(O(\varepsilon^3)\) | 前轮侧偏力投影余弦余项 |
| \(U\rho e_x\) | \(O(\varepsilon^2)U\) | 一阶纵向匹配，式 (P139) |

由于刚体单轨车组关于纵轴左右对称，在恒速平面动力学中所有横向方程都是横向变量的奇函数，全部二阶偶次项精确为零，因此四状态物理模型的线性化截断误差实为 **\(O(\varepsilon^3)\)**。第 16.3 节的幅值缩放阶次检验（对数斜率恒为 `3.000`）直接验证了这一点。

### 14.4 适用范围之外的一阶遗漏项逐式推导（变速、坡道与转向桥纵向力）

当车辆存在纵向加减速（\(\dot U_1=a_x=O(1)\)）、路面沿参考切向 \(\boldsymbol e_{x,\mathrm{ref}}\) 存在坡度角 \(\theta_s\)（上坡为正，记 \(g_s=g\sin\theta_s=O(1)\)，两车质心分别受坡道重力分量 \(\boldsymbol G_i=-m_ig_s\boldsymbol e_{x,\mathrm{ref}}\)）或牵引车转向桥存在沿前轮前向 \(\boldsymbol e_{t,f}\)（式 (P18)）的纵向轮胎力 \(F_{1f,\mathrm{lon}}\)（工作点常值 \(F_{1f,\mathrm{lon},0}=O(1)\)）时，逐处重做第 5–12 章的一阶展开：

1. **铰接纵向力的工作点值**：变速或在坡道上时，半挂车有纵向加速度 \(a_x\)，并受坡道重力分量 \(-m_2g_s\)。记纵向比力（纵向加速度计读数）为

\[
f_x=a_x+g_s .
\tag{P193}
\]

牵引销除了平衡半挂车自身的纵向阻力或推力，还要给半挂车提供 \(m_2f_x\)。所以在同样的半挂车阻力或推力下，该工况的铰接纵向力工作点值比恒速平路时小 \(m_2f_x\)：

\[
F_{h,x1,0}=F_{h,x1,0}\big|_{f_x=0}-m_2f_x .
\tag{P194}
\]

本文模型只需要该工况下实际的 \(F_{h,x1,0}\)，不论其来源；转向桥纵向力 \(F_{1f,\mathrm{lon},0}\) 由牵引车承受，只改变牵引车需要的驱动力，不改变 \(F_{h,x1,0}\)。

2. **两车一阶横向与偏航方程**：
   - 前轮纵向力 \(F_{1f,\mathrm{lon}}\boldsymbol e_{t,f}\) 在牵引车系 \(y_1\) 轴上的分量为 \(F_{1f,\mathrm{lon}}\sin\delta\approx F_{1f,\mathrm{lon},0}\delta\)，对 \(O_1\) 的偏航力矩为 \(a_1F_{1f,\mathrm{lon},0}\delta\)；
   - 坡道重力 \(\boldsymbol G_i=-m_ig_s\boldsymbol e_{x,\mathrm{ref}}\) 作用在各自质心（无偏航力矩）。因 \(\theta_1-\theta_{\mathrm{ref}}=e_\psi\)、\(\theta_2-\theta_{\mathrm{ref}}=e_\psi-\phi\)，有 \(\boldsymbol e_{y1}^T\boldsymbol e_{x,\mathrm{ref}}=-\sin e_\psi\approx -e_\psi\)、\(\boldsymbol e_{y2}^T\boldsymbol e_{x,\mathrm{ref}}=-\sin(e_\psi-\phi)\approx -(e_\psi-\phi)\)，故两车横向方程右端分别多出 \(+m_1g_se_\psi\) 与 \(+m_2g_s(e_\psi-\phi)\)；
   - 铰接点速度约束式 (P67) 对时间求导时，\(\frac{d}{dt}(U\phi)=U\dot\phi+\dot U\phi=U(r_1-r_2)+a_x\phi\)，故半挂车横向加速度式 (P72) 多出 \(+a_x\phi\)：

\[
\dot v_{y2}+Ur_2=\dot v_{y1}-d_1\dot r_1-a_2\dot r_2+Ur_1+a_x\phi.
\tag{P195}
\]

3. **消去 \(F_{h,y1}\) 后的三行增量**：
   将上述新增项代入第 10 章相同的三步消元：
   - 第一行（两车横向相加）：左端惯性项多出 \(+m_2a_x\phi\)，移到右端为 \(-m_2a_x\phi\)，与右端坡道项 \(-m_2g_s\phi\) 合并为 \(-m_2f_x\phi\)；另有 \(+F_{1f,\mathrm{lon},0}\delta+(m_1+m_2)g_se_\psi\)；
   - 第二行（牵引车偏航）：\(F_{h,y1}\) 中多出 \(m_2g_s(e_\psi-\phi)-m_2a_x\phi=-m_2f_x\phi+m_2g_se_\psi\)，乘以 \(-d_1\) 进入右端得到 \(+m_2d_1f_x\phi-m_2d_1g_se_\psi\)，另有 \(+a_1F_{1f,\mathrm{lon},0}\delta\)；
   - 第三行（半挂车偏航）：\(F_{h,y1}\) 多出的 \(-m_2f_x\phi+m_2g_se_\psi\) 乘以 \(-a_2\) 进入右端，得到 \(+m_2a_2f_x\phi-m_2a_2g_se_\psi\)。

4. **误差运动学增量**：
   当 \(\dot U=a_x\) 时，式 (P141) 变为 \(\ddot e_y=\dot v_{y1}+U\dot e_\psi+a_xe_\psi\)，式 (P143) 变为 \(\ddot e_\psi=\dot r_1-U\dot\rho-a_x\rho\)。同时注意坡道列 \(\Delta\boldsymbol g_\psi=g_s[m_1+m_2,\ -m_2d_1,\ -m_2a_2]^T\) 恰好等于 \(g_s\) 乘以 \(M_e\) 的第一列，左乘 \(M_e^{-1}\) 后得到 \(M_e^{-1}\Delta\boldsymbol g_\psi=[g_s,\ 0,\ 0]^T\)，即坡道重力横向分量只进入 \(\dot v_{y1}\)，在 \(\ddot e_y\) 行与 \(a_xe_\psi\) 合并为 \((a_x+g_s)e_\psi=f_xe_\psi\)！

综上，若以式 (P194) 的实际 \(F_{h,x1,0}\) 代入本文模型：三行消元式 (P118) 缺少铰接角列增量 \(\Delta\boldsymbol k_\phi\)、转角输入列增量 \(\Delta\boldsymbol G_e\) 与坡道列 \(\Delta\boldsymbol g_\psi e_\psi\)，误差运动学缺少 \(a_xe_\psi\) 与 \(-a_x\rho\)。换算到六状态误差模型后，\(\Delta\boldsymbol k_\phi\) 经 \(a_{i4}\) 进入 \(A_c\) 第 5 列，\(\Delta\boldsymbol G_e\) 进入 \(B_c\)，坡道列的贡献 \(g_s\) 与 \(a_x\) 合并为 \(A_c(2,3)\) 中的 \(f_x\)。所以与完整一阶精确模型相比，本文模型缺少的全部一阶项为：

\[
\boxed{
\begin{gathered}
\Delta\boldsymbol k_\phi=m_2f_x\begin{bmatrix}-1\\d_1\\a_2\end{bmatrix},\qquad
\Delta\boldsymbol G_e=F_{1f,\mathrm{lon},0}\begin{bmatrix}1\\a_1\\0\end{bmatrix},\\
\Delta A_c(2,3)=f_x=a_x+g_s,\qquad
\Delta E_\rho(4)=-a_x.
\end{gathered}}
\tag{P196}
\]

其中 \(\Delta A_c(2,3)\) 的 \(g_s\) 部分就是坡道列 \(\Delta\boldsymbol g_\psi\) 的贡献，不能再把 \(\Delta\boldsymbol g_\psi\) 另行加到模型中。在恒速（\(a_x=0\)）、平路（\(g_s=0\)，故 \(f_x=0\)）、转向桥无纵向力（\(F_{1f,\mathrm{lon},0}=0\)）时，式 (P196) 四项恒等于零，本文模型一阶精确；超出该范围时式 (P196) 为非零一阶项，具体数值偏差见 15.8 节。

### 14.5 车速与 \(F_{h,x1,0}\) 的准 LPV 调度及未建模物理因素

- **准 LPV 调度**：本文矩阵依赖 \((U,F_{h,x1,0})\)。仓库在 \(|U-U_{\mathrm{sched}}|\ge0.25\,\mathrm{m/s}\) 时按当前车速重建矩阵（`DemoSession::updateAdaptiveSpeed`），\(F_{h,x1,0}\) 可按同样方式调度；但车速快速变化时式 (P196) 的 \(a_x\) 项不会因矩阵重求值而消失。
- **轮胎联合滑移与纵向载荷转移**：较大纵向力会改变垂向载荷与有效侧偏刚度，与本文讨论的坐标旋转几何刚度相独立，需另行修正 \(C_{1f},C_{1r},C_{2r}\)（铰接纵向力作用在第五轮高度，还会在牵引车前后轴之间转移载荷）。
- **气动侧力（含阻力的横向投影）**：无环境风时相对气流沿气动压力中心的速度反方向，与半挂车 \(x_2\) 轴的夹角约为该点的侧偏角。按车体轴分解，轴向分量就是本文计入 \(F_{h,x1,0}\) 的轴向气阻；横向分量（气动侧力，阻力随气流偏角的横向投影也在其中）与压力中心的横向速度成正比，相当于在压力中心（铰接点后方 \(s_a\) 处）增加一个随车速平方增大的等效侧偏刚度 \(K_a\)。\(K_e\) 中的增量与 \(C_{2r}\) 相比很小，但铰接角列增加 \(K_a[-1,\ d_1,\ s_a]^T\)，按第 6 篇附录 B.4 的放大关系，

\[
\frac{a_{14}-a_{14}\big|_{K_a=0}}{a_{14}\big|_{F_{h,x1,0}=0,\ K_a=0}}
=-\frac{K_a}{C_{2r}}\cdot\frac{I_2+m_2a_2^2-m_2a_2s_a}{m_2a_2b_2-I_2},
\]

  \(s_a\) 越接近半挂车对铰接点的撞击中心 \((I_2+m_2a_2^2)/(m_2a_2)\)（仓库参数 5.94 m），影响越小。仓库参数下每 1 kN/rad 的 \(K_a\) 使 \(a_{14}\) 变化 \(-0.19\%\times(5.94-s_a/\mathrm m)\)，\(s_a=0\) 时为 \(-1.13\%\)，所以不能只凭 \(K_a\ll C_{2r}\) 判定它可以忽略。第 1、2 篇与本文都不计入气动侧力，需要时按上式结合气动数据另行修正。
- **横坡、第五轮摩擦力矩、车身侧倾、大铰接角**：不在本文范围内；式 (P88) 的 (a) 项在 \(\phi=10^\circ\) 时约为 \(1.5\%\)。

---

## 15. 数值对比

### 15.1 参数、模型与参照真值

两组参数仅牵引车后轴侧偏刚度 \(C_{1r}\) 不同：

| 量 | 值 |
|---|---|
| \(m_1,\ I_1,\ a_1,\ b_1=d_1\) | 8000 kg，25000 kg·m²，1.5 m，2.5 m |
| \(m_2,\ I_2,\ a_2,\ b_2\) | 18000 kg，140000 kg·m²，4.0 m，3.0 m |
| \(C_{1f},\ C_{2r}\) | 220 kN/rad，500 kN/rad |
| \(C_{1r}\) | 仓库参数 300 kN/rad（`tests/test_articulated_vehicle.cpp`）；对照组 600 kN/rad |

仓库参数组属于牵引车轻度过度转向，第 2 篇原模型临界车速为 17.55 m/s；对照组 \(C_{1r}=600\) kN/rad 约对应按驱动轴静轴荷估算的轮胎刚度（第 5 篇 3.5 节的 \(5.73\,W_{1r}\)，\(W_{1r}\) 为驱动轴静轴荷，单位 N），全速域无静态发散。15.2–15.7 节为 8.3 节的恒速工况；15.8 节为超出适用范围的变速与坡道工况；15.9 节另取半挂车阻力 0、2、15 kN 的大转角稳态工况。参与对比的三种模型：

- **原模型**：第 2 篇式 (D96)，\(\boldsymbol k_\phi=C_{2r}[-1,\ d_1,\ L_2]^T\)，即仓库现有 `buildDynamicModel`；
- **本文模型**：式 (P118)，\(\boldsymbol k_\phi\) 取式 (P117)；
- **精确模型**：附录 A，两车 6 条精确非线性 Newton–Euler 方程联立铰接约束，精确 \(\arctan\) 轮胎侧偏角，不使用本文及第 2、4 篇的任何消元或近似公式。

### 15.2 线性化雅可比校核

在恒速直线工作点处对精确模型做中心差分（步长 \(10^{-6}\)）及复步导数（步长 \(10^{-30}\)）线性化，与本文模型的 \(A_p\) 前三行、\(B_p\) 和牵引车系铰接横向力 \(F_{h,y1}\) 系数比较：两组参数 × 六种恒速工况 × 三个车速（8、15、22 m/s）下，中心差分最大绝对误差为 \(1.4\times10^{-11}\)（\(F_{h,y1}\) 系数误差不超过 \(3\times10^{-11}\) kN），复步导数最大绝对误差进一步降至 \(1.2\times10^{-14}\)（双精度机器零）。原模型 \(A_p\) 的最大误差为 0.078（巡航）至 0.779（半挂车阻力或推力 20 kN），全部集中在铰接角列，与 \(|F_{h,x1,0}|\) 成正比。

### 15.3 铰接角列对比

\(\boldsymbol k_\phi\) 与 \(M_e\) 均不含车速 \(U\) 和 \(C_{1f},C_{1r}\)，下表对两组参数、任意车速均相同。由式 (P120) 恒有 \(a_{24}=-0.8\,a_{14}\)，表中只列 \(a_{14}\)。"变化"为本文模型相对原模型的比值减 1。

| 工况 | \(k_1\) (kN/rad) | \(k_2\) (kN·m/rad) | \(k_3\) (kN·m/rad) | \(a_{14}\) | 变化 | \(a_{34}\) | 变化 | \(A_c(6,5)\) | 变化 |
|---|---|---|---|---|---|---|---|---|---|
| 原模型 | −500.0 | 1250.0 | 3500.0 | 3.4596 | – | 9.9235 | – | −12.691 | – |
| 巡航，半挂车阻力 2 kN | −498.0 | 1245.0 | 3500.0 | 3.5375 | +2.3% | 9.9629 | +0.4% | −12.793 | +0.8% |
| 恒速，半挂车阻力 10 kN | −490.0 | 1225.0 | 3500.0 | 3.8492 | +11.3% | 10.1202 | +2.0% | −13.200 | +4.0% |
| 恒速，半挂车阻力 20 kN | −480.0 | 1200.0 | 3500.0 | 4.2389 | +22.5% | 10.3168 | +4.0% | −13.708 | +8.0% |
| 恒速，半挂车推力 10 kN | −510.0 | 1275.0 | 3500.0 | 3.0699 | −11.3% | 9.7269 | −2.0% | −12.183 | −4.0% |
| 恒速，半挂车推力 20 kN | −520.0 | 1300.0 | 3500.0 | 2.6803 | −22.5% | 9.5302 | −4.0% | −11.674 | −8.0% |

\(a_{14}\)、\(a_{34}\) 的单位分别为 \(\mathrm{m/(s^2\cdot rad)}\) 与 \(\mathrm s^{-2}\)。

- \(k_1\)、\(k_2\) 随 \(F_{h,x1,0}\) 线性变化，\(k_3\) 不变；\(k_1,k_2\) 本身最多变化 4%，但经 \(M_e^{-1}\) 作用后 \(C_{2r}\) 项在前两行中大量相消，使 \(a_{14}\)、\(a_{24}\) 每 kN 变化 −1.13%，在 \(\pm 20\) kN 时达 \(\mp 22.5\%\)；
- \(a_{34}\) 只变化 \(\mp 4.0\%\)（来自 \(M_e^{-1}\) 的惯性耦合）；铰接角回复刚度 \(-A_c(6,5)\) 变化 \(\pm 8.0\%\)。

### 15.4 静态发散临界车速

仓库参数，单位 m/s。本文模型列中闭式解式 (P180) 与特征值过零求根结果逐位一致；所有失稳均为实特征根穿越零点（静态发散）。

| 工况 | \(F_{h,x1,0}\) (kN) | 精确模型 | 原模型 | 本文模型 |
|---|---|---|---|---|
| 无纵向力 | 0 | 17.55 | 17.55 | 17.55 |
| 巡航，半挂车阻力 2 kN | −2 | 17.72 | 17.55 | 17.72 |
| 恒速，半挂车阻力 10 kN | −10 | 18.39 | 17.55 | 18.39 |
| 恒速，半挂车阻力 20 kN | −20 | 19.20 | 17.55 | 19.20 |
| 恒速，半挂车推力 10 kN | +10 | 16.68 | 17.55 | 16.68 |
| 恒速，半挂车推力 20 kN | +20 | 15.77 | 17.55 | 15.77 |

\(C_{1r}=600\) kN/rad 时，所有工况下三种模型在 0.5–100 m/s 内均无失稳点，差别体现在稳态增益和模态阻尼上。仓库参数下若把铰接点前移到 \(d_1=1.8\) m，闭式解式 (P180) 与特征值、精确模型同样逐位一致（36.60–46.52 m/s）。

![恒速时静态发散临界车速与铰接纵向力](images/hitch_fhx_critical_speed.svg)

横轴是恒速时的 \(F_{h,x1,0}\)。蓝线为本文模型闭式解，圆点为精确模型，红色虚线为原模型。从拉 40 kN 到推 40 kN，临界车速由 20.75 m/s
单调降到 13.81 m/s，每 10 kN 约 0.8–1.0 m/s，本文模型与精确模型在全部 10 个校验点上完全重合。

### 15.5 特征值与模态阻尼

**仓库参数，15 m/s**（接近原模型临界车速）。四个特征值为一个快实根、一对共轭复根和一个慢实根，慢实根随车速趋近临界车速而穿过零点。

| 工况 | 快实根 | 振荡根 \(\sigma\pm j\omega\)（\(\zeta\)，频率） | 慢实根 |
|---|---|---|---|
| 原模型 | −4.609 | −2.259 ± 2.672j（0.646，0.425 Hz） | −0.286 |
| 巡航，半挂车阻力 2 kN | −4.606 | −2.251 ± 2.681j（0.643，0.427 Hz） | −0.306 |
| 恒速，半挂车阻力 10 kN | −4.590 | −2.219 ± 2.722j（0.632，0.433 Hz） | −0.386 |
| 恒速，半挂车阻力 20 kN | −4.572 | −2.179 ± 2.775j（0.618，0.442 Hz） | −0.485 |
| 恒速，半挂车推力 10 kN | −4.629 | −2.300 ± 2.623j（0.659，0.417 Hz） | −0.185 |
| 恒速，半挂车推力 20 kN | −4.649 | −2.341 ± 2.577j（0.672，0.410 Hz） | −0.083 |

慢实根的时间常数从原模型的 3.5 s 变为 2.1 s（半挂车阻力 20 kN）或 12 s（半挂车推力 20 kN）。10 m/s 时同一个慢实根为：原模型 −0.959，
半挂车阻力 20 kN 为 −1.320，半挂车推力 20 kN 为 −0.651。

**\(C_{1r}=600\) kN/rad，25 m/s。** 四个特征值为两对共轭振荡根。

| 工况 | 模态 1 \(\sigma\pm j\omega\)（\(\zeta\)，频率） | 模态 2 \(\sigma\pm j\omega\)（\(\zeta\)，频率） |
|---|---|---|
| 原模型 | −1.944 ± 3.399j（0.497，0.541 Hz） | −1.581 ± 1.564j（0.711，0.249 Hz） |
| 巡航，半挂车阻力 2 kN | −1.939 ± 3.416j（0.494，0.544 Hz） | −1.586 ± 1.559j（0.713，0.248 Hz） |
| 恒速，半挂车阻力 10 kN | −1.921 ± 3.483j（0.483，0.554 Hz） | −1.605 ± 1.536j（0.722，0.244 Hz） |
| 恒速，半挂车阻力 20 kN | −1.900 ± 3.565j（0.470，0.567 Hz） | −1.626 ± 1.509j（0.733，0.240 Hz） |
| 恒速，半挂车推力 10 kN | −1.972 ± 3.312j（0.512，0.527 Hz） | −1.553 ± 1.595j（0.698，0.254 Hz） |
| 恒速，半挂车推力 20 kN | −2.005 ± 3.223j（0.528，0.513 Hz） | −1.521 ± 1.626j（0.683，0.259 Hz） |

半挂车推力 20 kN 时，模态 2 的衰减率从 1.581 降到 1.521 s⁻¹（−3.8%），阻尼比从 0.711 降到 0.683；模态 1 阻尼比反而增加（0.497 → 0.528）。
拉力工况趋势相反：半挂车阻力 20 kN 时模态 1 阻尼比下降（0.497 → 0.470），模态 2 上升（0.711 → 0.733）。

### 15.6 稳态增益

增益为每弧度前轮转角的稳态值，由式 (P178)、(P189) 计算。"变化"是本文模型相对原模型的比值减 1；\(F_{h,y2}/\delta\) 的变化相对于原模型的 \(-F_{h,y1,\mathrm{orig}}/\delta\)（原模型把半挂车系铰接横向力近似为 \(-F_{h,y1}\)）。

**仓库参数，12 m/s。** 原模型：\(r_1/\delta=5.634\) s⁻¹，\(\phi/\delta=4.310\)，\(F_{h,y1}/\delta=-521.6\) kN/rad。

| 工况 | \(r_1/\delta\) | 变化 | \(\phi/\delta\) | 变化 | \(F_{h,y1}/\delta\) (kN/rad) | 变化 | \(F_{h,y2}/\delta\) (kN/rad) | 变化 |
|---|---|---|---|---|---|---|---|---|
| 巡航，半挂车阻力 2 kN | 5.478 | −2.8% | 4.163 | −3.4% | −498.8 | −4.4% | 507.1 | −2.8% |
| 恒速，半挂车阻力 10 kN | 4.946 | −12.2% | 3.662 | −15.0% | −421.3 | −19.2% | 457.9 | −12.2% |
| 恒速，半挂车阻力 20 kN | 4.438 | −21.2% | 3.183 | −26.1% | −347.2 | −33.4% | 410.9 | −21.2% |
| 恒速，半挂车推力 10 kN | 6.618 | +17.5% | 5.237 | +21.5% | −665.0 | +27.5% | 612.6 | +17.5% |
| 恒速，半挂车推力 20 kN | 8.140 | +44.5% | 6.673 | +54.8% | −887.0 | +70.1% | 753.6 | +44.5% |

半挂车推力 20 kN 时临界车速降到 15.77 m/s，12 m/s 处稳态增益已被显著放大。8 m/s 时同一工况的变化为 \(r_1/\delta\) +21.9%、
\(\phi/\delta\) +30.6%；巡航为 −1.6% 与 −2.3%。

**\(C_{1r}=600\) kN/rad，15 m/s。** 原模型：\(r_1/\delta=2.944\) s⁻¹，\(\phi/\delta=1.254\)，\(F_{h,y1}/\delta=-340.6\) kN/rad。

| 工况 | \(r_1/\delta\) | 变化 | \(\phi/\delta\) | 变化 | \(F_{h,y1}/\delta\) (kN/rad) | 变化 | \(F_{h,y2}/\delta\) (kN/rad) | 变化 |
|---|---|---|---|---|---|---|---|---|
| 巡航，半挂车阻力 2 kN | 2.931 | −0.4% | 1.244 | −0.7% | −336.7 | −1.1% | 339.2 | −0.4% |
| 恒速，半挂车阻力 10 kN | 2.884 | −2.0% | 1.208 | −3.6% | −321.7 | −5.6% | 333.8 | −2.0% |
| 恒速，半挂车阻力 20 kN | 2.829 | −3.9% | 1.166 | −7.0% | −304.1 | −10.7% | 327.4 | −3.9% |
| 恒速，半挂车推力 10 kN | 3.008 | +2.2% | 1.303 | +3.9% | −361.0 | +6.0% | 348.0 | +2.2% |
| 恒速，半挂车推力 20 kN | 3.077 | +4.5% | 1.356 | +8.1% | −383.1 | +12.5% | 356.0 | +4.5% |

\(F_{h,y2}/\delta\) 的相对变化与 \(r_1/\delta\) 完全相同，因为 \(F_{h,y2}=m_2b_2a_y/L_2\)（式 (P189)）；而牵引车系 \(F_{h,y1}/\delta\) 的变化幅度更大，多出的正是 \(-F_{h,x1,0}(\phi/\delta)\)。

![稳态铰接角增益的变化](images/hitch_fhx_phi_gain.svg)

![稳态横摆角速度增益的变化](images/hitch_fhx_yaw_gain.svg)

两图取 \(C_{1r}=600\) kN/rad。相对变化在低速时最大，与 13.6 节的低速极限一致。5、15、30 m/s 时铰接角增益的变化分别为：巡航 −0.9%、−0.7%、−0.5%；
半挂车阻力 20 kN −8.2%、−7.0%、−4.9%；半挂车推力 20 kN +9.8%、+8.1%、+5.4%。

### 15.7 时域响应

两种激励均从 15 m/s 直线行驶出发，仿真 3 s：**自由响应**取初始铰接角 0.02 rad（1.15°）、前轮转角为零，直接检验铰接角列；
**正弦转角**取 \(\delta=0.01\sin(\pi t)\) rad，持续 2 s 后归零。精确模型在半挂车中心线上施加恒定纵向力（使直线恒速时铰接纵向力等于给定的 \(F_{h,x1,0}\)），
在牵引车后轴施加大小相等、方向相反的恒定纵向力，直线行驶时恰好恒速；横向运动诱发的二阶车速漂移不超过 0.0023 m/s。线性模型按精确模型的 \(U_1(t)\) 逐时刻更新（若严格固定 \(U\equiv 15\) m/s 不更新，下表全部百分比项仍逐字一致）。
下表列出原模型相对精确模型的相对 RMS 误差 \(\|y_{\mathrm{model}}-y_{\mathrm{exact}}\|_2/\|y_{\mathrm{exact}}\|_2\) 与铰接角最大偏差 \(\max_t|\phi_{\mathrm{model}}-\phi_{\mathrm{exact}}|\)（表中"峰值偏差"列；它不是两条曲线峰值之差）。
**本文模型在全部恒速工况下：\(\phi\) 不超过 0.02%，\(r_1\) 不超过 0.08%，\(F_{h,y1}\) 不超过 0.09%，铰接角峰值偏差不超过 0.0001°**，下表不再逐行列出。

**仓库参数**（自由响应的精确峰值即初值 1.146°；正弦转角的精确峰值为 0.851°–0.990°）：

| 工况 | 自由响应 \(\phi\) | 自由响应 \(r_1\) | 自由响应峰值偏差 | 正弦 \(\phi\) | 正弦 \(r_1\) | 正弦 \(F_{h,y1}\) | 正弦峰值偏差 |
|---|---|---|---|---|---|---|---|
| 无纵向力 | 0.0% | 0.1% | 0.0001° | 0.0% | 0.0% | 0.0% | 0.0001° |
| 巡航，半挂车阻力 2 kN | 1.8% | 6.8% | 0.0097° | 2.0% | 1.3% | 2.4% | 0.0157° |
| 恒速，半挂车阻力 10 kN | 8.2% | 27.2% | 0.0468° | 9.6% | 6.1% | 11.6% | 0.0755° |
| 恒速，半挂车阻力 20 kN | 15.1% | 42.2% | 0.0905° | 18.3% | 11.3% | 22.9% | 0.1435° |
| 恒速，半挂车推力 10 kN | 9.7% | 41.6% | 0.0504° | 10.8% | 7.2% | 12.2% | 0.0845° |
| 恒速，半挂车推力 20 kN | 21.1% | 77.3% | 0.1052° | 22.9% | 15.9% | 24.9% | 0.1795° |

**\(C_{1r}=600\) kN/rad**（正弦转角的精确峰值为 0.514°–0.555°）：

| 工况 | 自由响应 \(\phi\) | 自由响应 \(r_1\) | 自由响应峰值偏差 | 正弦 \(\phi\) | 正弦 \(r_1\) | 正弦 \(F_{h,y1}\) | 正弦峰值偏差 |
|---|---|---|---|---|---|---|---|
| 无纵向力 | 0.0% | 0.0% | 0.0000° | 0.0% | 0.0% | 0.0% | 0.0000° |
| 巡航，半挂车阻力 2 kN | 0.6% | 3.9% | 0.0047° | 0.6% | 0.4% | 1.2% | 0.0033° |
| 恒速，半挂车阻力 10 kN | 2.9% | 17.3% | 0.0233° | 3.2% | 1.8% | 5.9% | 0.0162° |
| 恒速，半挂车阻力 20 kN | 5.8% | 30.1% | 0.0458° | 6.5% | 3.6% | 12.2% | 0.0318° |
| 恒速，半挂车推力 10 kN | 3.0% | 22.0% | 0.0240° | 3.3% | 1.8% | 5.5% | 0.0170° |
| 恒速，半挂车推力 20 kN | 6.0% | 47.1% | 0.0488° | 6.5% | 3.7% | 10.8% | 0.0347° |

自由响应中牵引车几乎不偏航，\(r_1\) 幅值本身很小，因此相对误差数值偏大；更有代表性的是铰接角和正弦转角下的各项。"无纵向力"一行是两种线性模型共同的三阶几何非线性剩余误差。

![自由响应：恒速，半挂车推力 20 kN](images/hitch_fhx_free_response.svg)

上图（仓库参数）中，原模型的铰接角在 1 s 时已越过零点（−0.04°）；精确模型和本文模型 2 s 时仍为 0.10°，3 s 时约 0.096°。
这条长拖尾对应 15.5 节的慢实根：15 m/s 时真实慢根为 −0.083 s⁻¹（时间常数 12 s），原模型误算为 −0.286 s⁻¹。

![正弦转角：恒速，半挂车阻力 20 kN](images/hitch_fhx_lane_change.svg)

上图（仓库参数）中，原模型把铰接角正向峰值高估 7.6%（0.915° 对 0.851°），把反向峰值低估 25%（−0.300° 对 −0.401°）。

### 15.8 适用范围之外：变速与坡道

以下工况超出本文恒速平路范围（14.4 节），用来定量展示遗漏式 (P196) 各项时的偏差。本文模型代入式 (P194) 给出的实际 \(F_{h,x1,0}\)；精确模型的纵向力按附录 A 设置
（前五行的半挂车纵向外力依次为 −2、−2、−2、−54、−26 kN），坡道工况在两车质心加重力分量。表中 \(a_{14}\) 与车速无关（精确模型在 15 m/s 处提取数值雅可比）；
时域误差为初速 15 m/s、3 s 自由响应铰接角的相对 RMS 误差，线性模型与 15.7 节一样按精确模型的 \(U_1(t)\) 逐时刻更新矩阵，以单独分离缺少 \(\dot U\phi\) 项的误差。

| 工况 | \(F_{h,x1,0}\) (kN) | 临界车速 (m/s)：精确 / 原模型 / 本文 | \(a_{14}\) 偏差：原模型 / 本文 | 时域误差（仓库参数）：原模型 / 本文 | 时域误差（\(C_{1r}=600\)）：原模型 / 本文 |
|---|---|---|---|---|---|
| 牵引 +1 m/s² | −20 | 18.55 / 17.55 / 19.20 | −13.7% / +5.7% | 10.9% / 4.4% | 5.0% / 0.7% |
| 仅牵引车制动 −2 m/s² | +34 | 15.83 / 17.55 / 14.43 | +33.4% / −17.7% | 21.9% / 18.8% | 9.0% / 1.8% |
| 仅牵引车制动 −4 m/s² | +70 | 13.54 / 17.55 / 10.31 | +109.7% / −55.6% | 49.9% / 50.7% | 20.3% / 4.6% |
| 按质量比例制动 −3 m/s² | 0 | 19.57 / 17.55 / 17.55 | −16.6% / −16.6% | 15.1% / 15.1% | 2.4% / 2.4% |
| 仅半挂车制动 −1 m/s² | −8 | 18.88 / 17.55 / 18.22 | −13.5% / −5.7% | 11.5% / 4.8% | 3.1% / 0.8% |
| 5% 上坡恒速 | −9.8 | 18.05 / 17.55 / 18.37 | −7.2% / +3.0% | — | — |
| 5% 下坡恒速（缓速器） | +7.8 | 17.20 / 17.55 / 16.87 | +5.9% / −3.4% | — | — |

坡道两行的半挂车滚阻取 1 kN（向后）、\(g_s=\pm0.4899\ \mathrm{m/s^2}\)（5% 坡度）。

- 本文模型在这些超出范围工况下的误差仍为一阶：变速工况的阶次检验斜率约为 1（16.3 节），六状态误差模型中 \(A_c(2,3)\)、\(E_\rho(4)\) 恰好差 \(\pm a_x\)（16.4 节）；坡道工况的偏差见上表；
- 误差方向随 \(f_x\) 的符号而定：只用牵引车制动时，本文模型把临界车速算低 1.41–3.23 m/s（偏于保守），−4 m/s² 时仓库参数下的时域误差与原模型相当；牵引 +1 m/s² 与 5% 上坡（\(f_x>0\)）时则算高 0.64 m/s 与 0.32 m/s（偏于不保守）；按质量比例制动时 \(F_{h,x1,0}=0\)，两者完全相同，都漏掉了 2.02 m/s 的临界车速上升；
- 5% 坡道恒速时本文模型的临界车速偏差约 ±0.3 m/s，\(a_{14}\) 偏差约 ±3%；
- 转向桥制动力 10、20、30 kN 使所有转角增益按 \(1+F_{1f,\mathrm{lon},0}/C_{1f}\) 降低 4.5%、9.1%、13.6%（按式 (P196) 的 \(\Delta\boldsymbol G_e\) 计算，附录 A 精确模型不含转向桥纵向力；本文未计入；临界车速不受影响）。

### 15.9 精确大角度稳态转弯中两个坐标系的铰接横向力

用附录 A 的精确模型（仓库参数）直接求解稳态圆周转弯代数平衡，比较半挂车坐标系 \(y_2\) 轴上精确的铰接横向力 \(F_{h,y2}\)、近似 (D45) 给出的 \(-F_{h,y1}\)，以及式 (P87) 的一阶投影 \(-F_{h,y1}-F_{h,x1}\phi\)（两者的 \(F_{h,y1}\)、\(F_{h,x1}\) 都取该状态下的精确值）。表中"半挂车阻力"施加在半挂车中心线上，牵引车后轴纵向力维持恒速。误差相对精确 \(F_{h,y2}\)。

| 工况 | \(\phi\) | \(F_{h,x1}\) (kN) | 精确 \(F_{h,y2}\) (kN) | 近似 (D45)：\(-F_{h,y1}\) (kN) | 误差 | \(-F_{h,y1}-F_{h,x1}\phi\) (kN) | 误差 |
|---|---|---|---|---|---|---|---|
| 10 m/s，\(\delta=0.08\)，半挂车阻力 0 | 14.15° | −4.04 | 22.36 | 22.04 | −1.4% | 23.04 | +3.0% |
| 10 m/s，\(\delta=0.08\)，半挂车阻力 2 kN | 13.79° | −5.80 | 21.93 | 21.15 | −3.5% | 22.55 | +2.8% |
| 10 m/s，\(\delta=0.08\)，半挂车阻力 15 kN | 11.81° | −17.59 | 19.56 | 16.31 | −16.6% | 19.93 | +1.9% |
| 6 m/s，\(\delta=0.16\)，半挂车阻力 15 kN | 17.16° | −15.17 | 11.02 | 6.85 | −37.8% | 11.40 | +3.4% |
| 15 m/s，\(\delta=0.02\)，半挂车阻力 15 kN | 7.01° | −18.59 | 21.73 | 19.61 | −9.8% | 21.89 | +0.7% |

表中大转角工况直观展示了两个车体坐标系横向分量的物理差异：近似 (D45) 的误差与式 (P89) 的低速估计（15 kN 时 10 m/s 约 14%、6 m/s 约 38%）量级一致：6 m/s 时几乎相同，10 m/s 时实际为 16.6%，因为式 (P89) 略去了 \(K_\phi U^2\) 与 \(\Gamma\)；计入一阶旋转投影后，\(\phi=7^\circ\) 时误差仅剩 0.7%（剩余偏差来自 \(F_{h,y1}(1-\cos\phi)\) 与 \(\sin\phi-\phi\) 等三阶项）。第一行半挂车无外部阻力时 \(F_{h,x1}\) 仍有 −4.04 kN，正是大角度下 \(F_{h,y1}\sin\phi\) 等二阶纵向耦合项的体现，对应 8.2 节证明的 \(\tilde F_{h,x1}=O(\varepsilon^2)\)。

### 15.10 小结

| 关心的量 | 原模型的偏差 | 本文模型 |
|---|---|---|
| 线性化矩阵（恒速，\(\lvert F_{h,x1,0}\rvert\le20\) kN） | \(a_{14}\)、\(a_{24}\) 为 −22.5% … +22.5%，\(a_{34}\) 为 −4.0% … +4.0% | 与精确模型一致（复步导数 \(10^{-14}\)） |
| 临界车速（恒速，仓库参数） | 恒为 17.55 m/s；真实值 15.77–19.20 m/s | 一致 |
| 15 m/s 慢实根（恒速，仓库参数） | −0.286 s⁻¹；真实值 −0.083 … −0.485 s⁻¹ | 一致 |
| 稳态铰接角增益（恒速，\(C_{1r}=600\)，15 m/s） | −7.0% … +8.1% | 一致 |
| 3 s 时域铰接角 RMS 误差（恒速） | 仓库参数 1.8%–23%，\(C_{1r}=600\) 0.6%–6.5% | 不超过 0.02% |
| 临界车速（变速、坡道，超出范围） | −2.02 … +4.01 m/s | −3.23 … +0.64 m/s，仍有一阶误差 |

在恒速平路适用范围内，原模型的偏差主要由无量纲比值 \(F_{h,x1,0}/C_{1r}\) 及当前车速与临界车速的接近程度决定；超出范围时须补齐式 (P196) 的各项。

---

## 16. 独立全量校核

### 16.1 校核方案总览

为排除同源脚本自我验证的盲区，校核同时采用独立力学路线（不引入铰接力的广义坐标 Euler–Lagrange 方程、冗余坐标符号 Schur 补）与独立高精度数值方法（复步导数、非线性代数直接求根、8 阶自适应 `DOP853`）。

| 方法 | 检查对象 | 结果 |
|---|---|---|
| 独立符号路线一：广义坐标 Euler–Lagrange（16.2 节） | \(M_e,K_e,\boldsymbol k_\phi,\boldsymbol G_e\)、二阶偶次项恒零及范围外式 (P196) | 逐项严格恒等 |
| 独立符号路线二：Newton–Euler 逐式转录核对（16.2 节） | 本文与第 6 篇全部带编号公式 | 全部恒等成立 |
| 全符号域有理函数证明（16.2 节） | 第 13 章全部闭式稳态解与行列式因式分解 (P181)–(P185) | 一般符号参数下差值恒为零 |
| 复步导数雅可比（15.2、16.4 节） | 四状态矩阵 \(A_p,B_p,F_{h,y1}\) 及六状态误差矩阵 \(A_c,B_c,E_\rho,E_{\dot\rho}\) | 最大误差 \(5.7\times10^{-14}\)（机器精度） |
| 线性化阶次检验（16.3 节） | 是否存在任何遗漏的一阶或二阶项 | 范围内本文模型误差 \(\propto A^3\)，原模型 \(\propto A\)；范围外本文模型 \(\propto A\) |
| 独立路线对照（16.5 节） | 第 4 篇式 (W53)/(W56)、仓库冗余坐标 Schur 补（含多轴组） | 代数恒等，双精度差 \(\le 5.1\times10^{-14}\) |
| 精确非线性代数稳态（16.6 节） | 闭式稳态增益与铰接力 | 相对残差不超过 0.022%，按 \(\delta^2\) 收敛 |
| 文档全量校核（16.7 节） | 第 1、2、6、7 篇的术语、下标、公式、表格数字、SVG 曲线与 KaTeX 渲染 | 全部通过 |

### 16.2 符号推导与多路线交叉证明

1. **广义坐标 Euler–Lagrange 独立推导**：在全局惯性系下取四维最小广义坐标 \(\boldsymbol q_g=[X_1,\ Y_1,\ \theta_1,\ \phi]^T\)（\(X_1,Y_1\) 为牵引车质心 \(O_1\) 的全局坐标），写出两刚体精确动能并由外部轮胎力与坡道重力计算广义主动力（理想铰接内力不做虚功，\(F_{h,x1},F_{h,y1}\) 全程不出现）。换到车体准速度后做泰勒展开：
   - 恒速平路下，\(O(\varepsilon)\) 方程与式 (P118) 逐项恒等，且 \(O(\varepsilon^2)\) 项系数在 \(\dot U_1\equiv 0\) 和常纵向外力两种设定下均恒等于 `[0, 0, 0]`；
   - 计入 \(\dot U_1=a_x\)、坡道 \(g_s\) 与前轮纵向力 \(F_{1f,\mathrm{lon},0}\) 时，所得三行一阶模型减去本文模型恰好等于 14.4 节的 \(\Delta\boldsymbol k_\phi\)、\(\Delta\boldsymbol G_e\) 与坡道列 \(\Delta\boldsymbol g_\psi\)，换算到六状态误差模型即式 (P196)。
2. **Newton–Euler 逐式核对**：从式 (P2) 至式 (P196) 及第 6 篇式 (J0)–(J59)，逐式按文档 LaTeX 源码转录并用 `sympy` 验证，确认式 (P97)、(P102)、(P105) 恰好是式 (P91)、(P92) 与加速度约束式 (P72) 的精确线性组合，消元过程未引入任何额外近似。
3. **闭式稳态解的全符号域证明**：不依赖随机参数抽样，直接在一般有理函数域上化简验证 \(S_{\mathrm{ss}}[v_{y1,\mathrm{ss}},r_{\mathrm{ss}},\phi_{\mathrm{ss}}]^T+\boldsymbol G_e\equiv\boldsymbol 0\)、式 (P181)–(P183) 的行列式恒等式以及式 (P189) 的稳态铰接横向力。

### 16.3 线性化阶次检验

取激励幅值 \(A\in\{0.04,\ 0.02,\ 0.01,\ 0.005,\ 0.0025\}\) rad：自由响应的初始铰接角为 \(A\)，正弦转角的幅值为 \(A/2\)（\(A=0.02\) rad 即 15.7 节的两种激励），用 8 阶自适应 `DOP853` 记录 3 s 内的 \(\max|\phi_{\mathrm{model}}-\phi_{\mathrm{exact}}|\)，在对数坐标上做最小二乘斜率拟合：

| 参数与激励 | 工况 | 原模型斜率 | 本文模型斜率 |
|---|---|---|---|
| 两组参数 × 两种激励 | 无纵向力 | 3.000 | 3.000 |
| 两组参数 × 两种激励 | 巡航、恒速半挂车阻力 20 kN、恒速半挂车推力 20 kN | 0.996–1.009 | 3.000 |
| 两组参数，自由响应（超出范围） | 牵引 +1 m/s²、仅牵引车制动 −4 m/s² | 0.999–1.001 | 0.993–1.002 |

斜率 `1` 表示模型遗漏了一阶项，斜率 `3` 表示一阶与二阶项均精确匹配、截断误差为 \(O(A^3)\)。本文模型在适用范围内的全部 16 组工况下（无论按 \(U_1(t)\) 更新还是严格固定 \(U\equiv 15\) m/s）斜率均为 `3.000`；而在范围外的变速工况下斜率回到 `1`，与式 (P196) 完全吻合。误差系数与第 15 章一致：仓库参数、半挂车阻力 20 kN 自由响应下，原模型误差为 \(0.0790A\)，在 \(A=0.02\) rad 处给出 \(0.0905^\circ\)，即 15.7 节表中的数值。

### 16.4 六状态路径误差模型校核

按第 12 章与 14.1 节的精确非线性误差运动学（取 \(e_x=0\)，保留全部精确三角函数与式 (P190)、(P191) 的 \(\dot e_x\) 耦合项）联立精确动力学，对 \(\boldsymbol x_c,\delta,\rho,\dot\rho\) 求导并与式 (P158)、(P159) 比对：

- 两组参数、10 与 20 m/s、六种恒速工况：中心差分（步长 \(10^{-6}\)）最大块误差为 \(3.5\times10^{-9}\)，复步导数（步长 \(10^{-30}\)）最大块误差为 **\(5.7\times10^{-14}\)**；原模型最大误差为 1.02（半挂车阻力或推力 20 kN），来自 \(A_c\) 第五列；
- 超出范围时（仓库参数，15 m/s）：精确模型的 \(A_c(2,3)\) 比本文模型多出 `+1.000000`（牵引 +1 m/s²）与 `−4.000000`（仅牵引车制动 −4 m/s²），\(E_\rho(4)\) 多出 `−1.000000` 与 `+4.000000`，与式 (P196) 逐位一致。

### 16.5 独立路线与仓库实现对照

- 恒速时式 (P117) 与第 4 篇式 (W53)、(W56) 逐项相同；
- 仓库 `buildDynamicModel` 的四维冗余坐标形式（含非零多轴组回转半径）在力向量中加入第 6 篇 10.3 节的两项后，经符号 Schur 补消元与式 (P136)、(P137) 代数上严格恒等，双精度数值相差不超过 \(5.1\times10^{-14}\)；
- 无纵向力（\(F_{h,x1,0}=0\)）时，本文模型逐项退化为第 2 篇式 (D94)、(D95)。

### 16.6 精确非线性代数稳态对比

用代数求根法（`hybr`，残差 \(<1.3\times10^{-15}\)，与 80 s 闭环积分结果逐位相同）求解小转角下的精确非线性稳态，与闭式解式 (P178)、(P189) 比较（正号表示线性模型略高于精确值）：

| 参数 | 车速 | 工况 | \(\delta\) | \(r_1/\delta\)：本文 | 原 | \(\phi/\delta\)：本文 | 原 | \(F_{h,y1}/\delta\)：本文 | 原 |
|---|---|---|---|---|---|---|---|---|---|
| 仓库参数 | 12 m/s | 巡航，半挂车阻力 2 kN | 0.002 | +0.004% | +2.86% | +0.006% | +3.55% | +0.007% | +4.58% |
| 仓库参数 | 12 m/s | 恒速，半挂车阻力 10 kN | 0.002 | +0.003% | +13.9% | +0.004% | +17.7% | +0.005% | +23.8% |
| 仓库参数 | 12 m/s | 恒速，半挂车阻力 20 kN | 0.002 | +0.002% | +26.9% | +0.003% | +35.4% | +0.004% | +50.2% |
| 仓库参数 | 12 m/s | 恒速，半挂车阻力 20 kN | 0.001 | +0.000% | +26.9% | +0.001% | +35.4% | +0.001% | +50.2% |
| 仓库参数 | 12 m/s | 恒速，半挂车推力 10 kN | 0.002 | +0.007% | −14.9% | +0.010% | −17.7% | +0.012% | −21.6% |
| 仓库参数 | 12 m/s | 恒速，半挂车推力 20 kN | 0.002 | +0.014% | −30.8% | +0.020% | −35.4% | +0.022% | −41.2% |
| 仓库参数 | 12 m/s | 恒速，半挂车推力 20 kN | 0.001 | +0.004% | −30.8% | +0.005% | −35.4% | +0.005% | −41.2% |
| \(C_{1r}=600\) kN/rad | 15 m/s | 巡航，半挂车阻力 2 kN | 0.002 | +0.000% | +0.42% | +0.001% | +0.75% | +0.001% | +1.16% |
| \(C_{1r}=600\) kN/rad | 15 m/s | 恒速，半挂车阻力 20 kN | 0.002 | +0.000% | +4.05% | +0.001% | +7.51% | +0.001% | +12.0% |
| \(C_{1r}=600\) kN/rad | 15 m/s | 恒速，半挂车推力 20 kN | 0.002 | +0.001% | −4.32% | +0.001% | −7.51% | +0.001% | −11.1% |

无纵向力时两种模型相同：仓库参数下 \(r_1/\delta\) 残差为 +0.004%（\(\delta=0.002\)）与 +0.001%（\(\delta=0.001\)），
\(\phi/\delta\)、\(F_{h,y1}/\delta\) 不超过 +0.007%。半挂车推力 20 kN 时本文模型残差最大（+0.022%），原因是 12 m/s 已较接近该工况的临界车速
15.77 m/s；\(\delta\) 减半至 0.001 后残差按 \(\delta^2\) 规律缩小 4 倍至 +0.005%。

### 16.7 文档一致性、图表与排版校核

- **公式与两篇对齐**：本文 (P1)–(P196) 与第 6 篇 (J0)–(J59) 全部通过符号核对及跨篇逐项对照；
- **数值与 SVG 图像**：全部数值表、正文数字以及 `docs/images/hitch_fhx_*.svg` 五张图像的像素反演数据均与独立高精度重算结果一致；
- **术语、下标与排版**：第 1、2、6、7 篇已全部统一为"牵引车/半挂车"术语，第 6、7 篇全面采用带车体坐标系与轴向信息的铰接力分量下标（\(F_{h,x1},F_{h,y1},F_{h,x2},F_{h,y2}\)），两车纵向驱动/制动力与行驶阻力不进入横向模型、不设记号；全部数学公式段经 KaTeX 0.16.11 严格模式逐段解析，0 错误、0 警告。

### 16.8 逐章公式核对清单

| 式 | 内容 | 核对方式 | 结果 |
|---|---|---|---|
| (P1)–(P14) | 阶次、两车体坐标系基向量、点积、几何、统一力分量下标分解 | 符号 | 成立 |
| (P15)–(P34) | 精确非线性纯滚动运动学 | 符号 | 成立 |
| (P35)–(P45) | 车体坐标系速度与加速度运动链及投影 | 符号 | 成立 |
| (P46)–(P58) | 两车受力、铰接力精确坐标变换、横向与偏航方向的四条精确 Newton–Euler 方程 | 符号 + 与附录 A 的 8 方程全局模型数值对拍 | 成立 |
| (P59)–(P72) | 铰接点速度与恒速加速度约束 | 符号 | 成立 |
| (P73)–(P81) | 线性轮胎侧偏角与侧偏力展开 | 符号 | 成立 |
| (P82)–(P85) | 铰接纵向力工作点值与一阶纵横向解耦（镜像对称） | 符号 + 偶次项分析 | 成立 |
| (P86)–(P92) | 铰接力投影线性化、误差分解、两车线性横向与偏航方程 | 符号 + 大角度稳态对拍 | 成立 |
| (P93)–(P120) | 三步消元、逐行系数收集、有效矩阵、对铰接点力矩恒等式 | 符号 + Euler–Lagrange 独立推导 | 成立，无额外近似 |
| (P121)–(P137) | 描述矩阵、余子式逆、正定配方、标准四状态元素、两系铰接力输出 | 符号 + 复步导数雅可比 + 符号 Schur 补 | 成立 |
| (P138)–(P160) | 六状态路径误差运动学与状态空间矩阵 | 符号 + 复步导数精确误差雅可比 | 成立 |
| (P161)–(P189) | 稳态轴力分配、闭式稳态增益、临界车速、行列式分解、稳态铰接力 | 全符号域有理化简 + 特征值 + 非线性代数稳态 | 成立 |
| (P190)–(P192) | \(e_x\) 真实动态、曲率率时间导数 | 符号 | 成立 |
| (P193)–(P196) | 超出适用范围（变速、坡道、转向桥纵向力）时缺少的一阶项 | 符号（完整一阶模型减本文模型）+ 数值雅可比（变速、坡道工况） | 成立 |
| (J0)–(J59) | 第 6 篇全部关键公式 | 符号 + 与本文 P 式逐对校验 | 成立 |

### 16.9 结论

在第 1 章界定的适用范围（恒速、平路、转向桥不传递纵向力、小角度线性轮胎）内，本文与第 6 篇的全部推导经上述符号与数值校核成立，与精确非线性模型的复步导数雅可比一致到 \(10^{-14}\)；四状态物理模型的截断误差为三阶小量 \(O(\varepsilon^3)\)，六状态误差模型另外舍去了一阶纵向匹配的 \(-U\rho e_x=O(\varepsilon^2)U\)（14.1、14.3 节；16.4 节的雅可比校核取 \(e_x=0\)）；超出该范围（加减速、坡道、转向桥制动）时存在一阶遗漏项，其解析表达式由式 (P196) 完整给出，误差量级由 15.8 节定量给出。

---

## 附录 A：精确非线性参考模型

参考模型不使用近似 (D45)、线性化约束或第 4 篇消元方程，直接联立两刚体平面 Newton–Euler 方程与铰接点加速度重合条件。

**未知量**（8 个）：牵引车质心全局加速度 \(\boldsymbol a_{O_1}\)（2 个分量）、\(\dot r_1\)、半挂车质心全局加速度 \(\boldsymbol a_{O_2}\)（2 个分量）、\(\dot r_2\)、半挂车作用于牵引车的全局铰接力向量 \(\boldsymbol F_{h1}\)（2 个分量）。

**方程**（8 条）：

\[
\begin{aligned}
m_1\boldsymbol a_{O_1}&=\boldsymbol F_{1f}+\boldsymbol F_{1r,\mathrm{tot}}+\boldsymbol F_{h1},&
I_1\dot r_1&=a_1F_{1f}\cos\delta-b_1F_{1r}+(-d_1\boldsymbol e_{x1})\times\boldsymbol F_{h1},\\
m_2\boldsymbol a_{O_2}&=\boldsymbol F_{2,\mathrm{tot}}-\boldsymbol F_{h1},&
I_2\dot r_2&=-b_2F_{2r}+(a_2\boldsymbol e_{x2})\times(-\boldsymbol F_{h1}),
\end{aligned}
\]

\[
\boldsymbol a_{O_2}-\boldsymbol a_{O_1}+d_1\dot r_1\boldsymbol e_{y1}+a_2\dot r_2\boldsymbol e_{y2}
=d_1r_1^2\boldsymbol e_{x1}+a_2r_2^2\boldsymbol e_{x2}.
\]

最后一式即 \(\boldsymbol a_{P_h}\) 从两车算出的结果相等。外力向量为 \(\boldsymbol F_{1f}=F_{1f}\boldsymbol n_f\)；\(\boldsymbol F_{1r,\mathrm{tot}}\) 是牵引车后轴侧偏力 \(F_{1r}\boldsymbol e_{y1}\) 与沿 \(\boldsymbol e_{x1}\) 的后轴纵向力之和，\(\boldsymbol F_{2,\mathrm{tot}}\) 是半挂车轴侧偏力 \(F_{2r}\boldsymbol e_{y2}\) 与沿 \(\boldsymbol e_{x2}\) 的半挂车纵向外力之和（纵向力取值见下）。标量叉积 \(\boldsymbol p\times\boldsymbol F=p_xF_y-p_yF_x\)（按 5.1 节）。该 8 方程全局形式的横向与偏航部分与式 (P58) 代数等价，纵向部分给出 \(\dot U_1\) 与 \(F_{h,x1}\)。

**轮胎**：精确侧偏角 \(\alpha_{1f}=\delta-\arctan\frac{v_{y1}+a_1r_1}{U_1}\)、\(\alpha_{1r}=-\arctan\frac{v_{y1}-b_1r_1}{U_1}\)、
\(\alpha_{2r}=-\arctan\frac{v_{y2}-b_2r_2}{U_2}\)，其中 \(v_{y2}\)、\(U_2\) 由精确式 (P44) 计算；侧向力 \(F_{1f}=C_{1f}\alpha_{1f}\)、\(F_{1r}=C_{1r}\alpha_{1r}\)、\(F_{2r}=C_{2r}\alpha_{2r}\)。

**纵向力**：半挂车纵向外力取常值，恒速平路时它就等于直线行驶的 \(F_{h,x1,0}\)（阻力为负）；牵引车后轴纵向力取与之大小相等、方向相反的常值，使直线行驶时 \(\dot U_1=0\)。15.8、16.3、16.4 节超出范围的工况中，变速时牵引车后轴纵向力再加 \((m_1+m_2)a_x\)；坡道在两车质心另加 \(-m_ig_s\boldsymbol e_{x,\mathrm{ref}}\)，牵引车后轴纵向力再加 \((m_1+m_2)g_s\) 以维持恒速。

**输出铰接横向力**：牵引车系 \(y_1\) 轴分量 \(F_{h,y1}=\boldsymbol e_{y1}^T\boldsymbol F_{h1}\)，半挂车系 \(y_2\) 轴分量 \(F_{h,y2}=-\boldsymbol e_{y2}^T\boldsymbol F_{h1}\)。

## 附录 B：数值方法

- **线性化**：中心差分（步长 \(10^{-6}\)）及复步导数 \(\operatorname{Im}f(x_0+jh)/h\)（步长 \(h=10^{-30}\)）；
- **临界车速**：在 0.5–100 m/s 密网格扫描 \(A_p(U)\) 最大特征值实部，在变号区间用 `brentq` / 二分求根至 \(10^{-12}\)，并检验穿越处特征值虚部以区分静态发散与振荡失稳；
- **时域仿真**：四阶 Runge–Kutta（步长 2 ms）与 8 阶自适应 Dormand–Prince `DOP853`（`rtol=1e-12, atol=1e-14`，在 \(t=2\) s 导数间断点分段积分）交叉对拍；
- **精确非线性稳态**：直接用 Powell 混合法（`scipy.optimize.root(method='hybr', tol=1e-13)`）求解 \(\dot U_1=\dot v_{y1}=\dot r_1=\dot r_2=0,\ r_1=r_2\) 的非线性代数方程组（残差 \(<1.3\times10^{-15}\)），并与车速 PI 闭环 RK4 积分 60 s / 80 s 对拍一致；
- **符号推导**：`sympy` 1.14，包含 Euler–Lagrange 最小坐标法、Newton–Euler 消元法、冗余坐标符号 Schur 补与全符号域有理函数化简。

## 附录 C：公式对照

"—"表示该篇没有对应编号式；第 2 篇对应式在 \(F_{h,x1,0}=0\) 时即与本文一致。

| 本文（第 7 篇） | 第 2 篇 | 第 6 篇 | 内容 |
|---|---|---|---|
| (P1) | 第 1 章阶次表 | (J0) | 小量与纵向工作点量阶次 |
| (P2)–(P7) | (D1)–(D6) | 1.1 节 | 两车体坐标系基向量、铰接角、导数 |
| (P8)–(P12) | (D25)、(D26) | — | 两车基向量点积与展开 |
| (P13) | (D7) | (J1) | 轴距定义 |
| (P14) | (D7a)、(D38) | (J2) | 铰接力在两车体坐标系下的作用—反作用分解 |
| (P15)–(P34) | (D8)–(D29) | (J5)–(J9) | 精确非线性纯滚动运动学 |
| (P35)–(P45) | (D30)–(D34)、(D50)、(D52) | — | 车体坐标系速度与加速度运动链 |
| (P46)–(P52) | (D35)–(D39)、(D41)、(D42) | — | 二维力矩定义、牵引车系精确受力与力矩 |
| (P53)–(P55) | (D44)（对应 (P54)） | (J13) | 铰接反作用力向半挂车系的精确旋转投影 |
| (P56)–(P58) | (D47)；(D46)、(D48) 的精确形式 | — | 半挂车系精确受力与横向、偏航方向的四条精确 Newton–Euler 方程 |
| (P59)–(P70) | (D49)–(D60) | (J15)–(J19) | 铰接点速度约束与恒速加速度约束 |
| (P71)、(P72) | (D73) | — | 半挂车质心一阶横向加速度 |
| (P73)–(P81) | (D61)–(D69) | (J12)、(J20) | 线性轮胎侧偏角与侧偏力展开 |
| (P82)–(P85) | — | (J10)、(J11) | 铰接纵向力工作点值与一阶纵横向解耦 |
| (P86)–(P90) | (D45)、(D45a) 的修正 | (J13) | 铰接力投影一阶展开与误差分析 |
| (P91)、(P92) | (D40)、(D43)、(D46)、(D48) | (J14) | 两车一阶横向与偏航方程 |
| (P93)–(P113) | (D70)–(D91) | — | 三步消去铰接力与逐行系数收集 |
| (P114)–(P118) | (D92)–(D96) | (J21)–(J26) | 有效质量矩阵、速度矩阵、铰接角列与输入列 |
| (P119)、(P120) | — | (J42) | 对铰接点力矩方程与 \(a_{24}/a_{14}\) 恒等式 |
| (P121)–(P131) | (D98)–(D107) | (J27)–(J30)、(J36)–(J40) | 四状态描述矩阵、正定性与余子式逆矩阵 |
| (P132)–(P136) | (D108)–(D113) | (J32)–(J35)、(J41) | 标准四状态模型每个元素 |
| (P137) | (D40)（与 (D76) 等价） | (J31) | 两个车体坐标系下的铰接横向力输出 |
| (P138)–(P148) | (D114)–(D127)、(D129) | (J43)–(J48) | 路径误差运动学与状态转换 |
| (P149)–(P160) | (D128)、(D130)–(D145) | (J49)–(J52) | 六状态路径误差矩阵逐行推导 |
| (P161)–(P189) | — | (J53)–(J59) | 稳态力分配、闭式增益、临界车速、稳态铰接力 |
| (P190)、(P191) | (D146)–(D151) | (J3) | 纵向匹配误差 \(e_x\) 动态 |
| (P192) | (D156)、(D157) | (J4) | 曲率率时间导数 |
| (P193)–(P196) | (D152)–(D155) | 1.4.4 节 | 超出范围（变速、坡道、转向桥纵向力）的遗漏项 |

## 参考文献

以下 PDF 均保存在 [`papers/`](papers/) 目录，编号与第 2 篇相同。

1. Ljungqvist O, Evestedt N, Axehill D, Cirillo M, Pettersson H. A path planning and path-following
   control framework for a general 2-trailer with a car-like tractor. Journal of Field Robotics, 2019,
   36(8): 1345–1377. DOI: [10.1002/rob.21908](https://doi.org/10.1002/rob.21908)。
   文中位置按预印本 [arXiv:1904.01651v2](https://arxiv.org/abs/1904.01651) 标注；
   本地 [`EN6_Ljungqvist_2019_General2TrailerPlanningControl.pdf`](papers/EN6_Ljungqvist_2019_General2TrailerPlanningControl.pdf)。
2. 郑雪莲, 李显生, 王占中, 王宇宁, 王睿. 半挂汽车列车行驶稳定性问题研究. 北京理工大学学报, 2013,
   33(增刊1): 56–60. [全文](https://journal.bit.edu.cn/zr/cn/article/pdf/preview/2013S114.pdf)；
   本地 [`CN6_ZhengXuelian_2013_SemitrailerDrivingStability.pdf`](papers/CN6_ZhengXuelian_2013_SemitrailerDrivingStability.pdf)。
3. 赵晋海, 武秀恒, 宋正河, 孙浩. 基于改进粒子滤波的半挂汽车列车状态估计. 湖南大学学报(自然科学版),
   2025, 52(6): 14–23. DOI: 10.16339/j.cnki.hdxbzkb.2025172；
   本地 [`CN5_ZhaoJinhai_2025_ImprovedParticleFilterStateEstimation.pdf`](papers/CN5_ZhaoJinhai_2025_ImprovedParticleFilterStateEstimation.pdf)。
4. Gäfvert M, Lindgärde O. A 9-DOF tractor-semitrailer dynamic handling model for advanced chassis
   control studies. Technical Report TFRT-7597, Department of Automatic Control, Lund Institute of
   Technology, 2001. [LUP](https://lup.lub.lu.se/record/8602689)。期刊版：Vehicle System Dynamics,
   2004, 41(1): 51–82, DOI: 10.1076/vesd.41.1.51.23408。文中位置按技术报告页码标注；
   本地 [`EN2_Gafvert_2001_9DOFTractorSemitrailerHandlingModel.pdf`](papers/EN2_Gafvert_2001_9DOFTractorSemitrailerHandlingModel.pdf)。
5. 彭涛, 关志伟, 张荣辉, 杜峰, 宗长富, 李克宁. 半挂汽车列车高速变道稳定域估计. 交通运输工程学报,
   2018, 18(4): 90–102. DOI: 10.19818/j.cnki.1671-1637.2018.04.010；
   本地 [`CN1_PengTao_2018_LaneChangeStabilityRegion.pdf`](papers/CN1_PengTao_2018_LaneChangeStabilityRegion.pdf)。
6. 周猛, 宁一高, 赵轩, 王姝, 付子扬. 半挂汽车列车关键参数对动力学稳定性影响的量化分析. 汽车工程,
   2025, 47(7): 1369–1382. DOI: 10.19562/j.chinasae.qcgc.2025.07.014；
   本地 [`CN4_ZhouMeng_2025_KeyParametersDynamicStability.pdf`](papers/CN4_ZhouMeng_2025_KeyParametersDynamicStability.pdf)。
7. Sharma T, He Y. On trade-off relationship between static and dynamic lateral stabilities of
   articulated heavy vehicles. Designs, 2024, 8(5): 103. DOI:
   [10.3390/designs8050103](https://doi.org/10.3390/designs8050103)；
   本地 [`EN4_Sharma_2024_StaticDynamicLateralStabilityTradeoff.pdf`](papers/EN4_Sharma_2024_StaticDynamicLateralStabilityTradeoff.pdf)。
8. Morrison G, Cebon D. Sideslip estimation for articulated heavy vehicles at the limits of adhesion.
   Vehicle System Dynamics, 2016, 54(11): 1601–1628. DOI:
   [10.1080/00423114.2016.1223326](https://doi.org/10.1080/00423114.2016.1223326)；
   本地 [`EN3_Morrison_2016_SideslipEstimationArticulatedHGV.pdf`](papers/EN3_Morrison_2016_SideslipEstimationArticulatedHGV.pdf)。
9. 李道飞, 查安飞, 徐彪, 张家杰. 半挂汽车列车紧急避撞轨迹跟踪控制算法. 汽车工程, 2022, 44(7):
   1098–1106. DOI: 10.19562/j.chinasae.qcgc.2022.07.016；
   本地 [`CN3_LiDaofei_2022_EmergencyAvoidanceTrajectoryTracking.pdf`](papers/CN3_LiDaofei_2022_EmergencyAvoidanceTrajectoryTracking.pdf)。
10. Chen C, Tomizuka M. Dynamic modeling of tractor-semitrailer vehicles in automated highway systems.
    California PATH Working Paper UCB-ITS-PWP-95-8, University of California, Berkeley, 1995.
    [eScholarship](https://escholarship.org/uc/item/4cd4x08c)。会议版：Proceedings of the American
    Control Conference, 1995: 653–657, DOI: 10.1109/ACC.1995.529331。文中位置按报告页码标注；
    本地 [`EN1_Chen_1995_DynamicModelingTractorSemitrailerAHS.pdf`](papers/EN1_Chen_1995_DynamicModelingTractorSemitrailerAHS.pdf)。
