# Constraint Porjection：`g1_bimanual_com_example.py`

## 满足`[feet, com, bimanual]`的迭代投影法

* 3个constraint的Jacobian都是复用在`q0`上的Jacobian，也即每个constraint的LM的计算使用的都是在`q0`上的Jacobian。计算出各自的`dq`之后，按传入constraint的顺序进行叠加，也即`q0 ->q1(feet) -> q2(com) -> q3(bimanual)`。这样计算的缺点是，后面constraint计算出来的`dq`可能会将前序LM计算出来的满足constraint的`q`“拉出”constraint manifold。通过不断地迭代直至收敛或失败。

```txt
q0
├─ squared_error(q0) 缓存 feet/com/hands 的 e 和 J
├─ feet.step(q0)：用 q0 的 e/J 算 dq_feet，q1 = q0 - α·dq_feet
├─ com.step(q1)：仍然用 q0 的 e/J 算 dq_com，q2 = q1 - α·dq_com
├─ hands.step(q2)：仍然用 q0 的 e/J 算 dq_hands，q3 = q2 - α·dq_hands
└─ squared_error(q3)：检查总误差
```

* 如果希望“后一个约束严格保持前一个约束已满足的量”，需要把三个约束的行堆叠成一个大Jacobian做联合QP/LM，或者把每个`dq`投影到前面约束的零空间。

---

## CoM Constraint

### 有符号距离的计算

* 点积（内积）$\mathbf{m} \cdot \mathbf{n}$的物理含义是向量$\mathbf{n}$在向量$\mathbf{m}$上的投影长度$\times \|\mathbf{m}\|$。向量点积（内积）不依赖于“起点”这个概念。
* 2D平面的直线方程$\mathbf{n} \cdot \mathbf{x} = b$的物理含义是：点$\mathbf{x}$在法线方向$\mathbf{n}$上的投影（坐标）等于$b$，所有投影值相同的点组成一条**垂直于$\mathbf{n}$的直线**，$\mathbf{n}$称为这条直线的法线。$b$是这条直线相对原点的**有符号偏移**，当$\mathbf{n}$是单位向量时，则$b$是原点到直线的**有符号距离**。当$\mathbf{n}$是外法线时，任意一点$\mathbf{c}$到直线的有符号距离为$\mathbf{n} \cdot \mathbf{c} - b = \mathbf{n}^{\top}(\mathbf{c} - \mathbf{x})$，其中$\mathbf{x}$为直线上的任意一点。

![signed distance](./figures/sign_distance.png)

---

### CoM投影法

* CoM到第$i$条边的有符号距离为：

$$
r_i(\mathbf{q}) = \mathbf{n}_i^{\top} (\mathbf{c}_{xy}(\mathbf{q}) - \mathbf{a}_i) \in \mathbb{R}
$$

其中$\mathbf{a}_i$为边的起点，则“在多边形内”等价与对所有边：

$$
r_i(\mathbf{q}) \le 0, \forall i = 1,2, \cdots
$$

定义**活跃边集合**：

$$
A(\mathbf{q}) = \{i: r_i(\mathbf{q})>0\}
$$

则CoM约束的2维误差定义为：

$$
\mathbf{e}(\mathbf{q}) = \sum_{i \in A(\mathbf{q})} r_i(\mathbf{q}) \mathbf{n}_i \in \mathbb{R}^{2}
$$

平方误差定义为：

$$
d(\mathbf{q}) = \|\mathbf{e}(\mathbf{q})\|^2
$$

当CoM越过一条边，则$\mathbf{e}(\mathbf{q})$是越过该边外法线方向的“越界深度”向量；如果同时越过两条边，则$\mathbf{e}(\mathbf{q})$是越过两条外法线位移的**向量和**。

![CoM error vector](./figures/com_two_edges.png)

* 记CoM的xy Jacobian为：

$$
\mathbf{C}(\mathbf{q}) = \frac{\partial \mathbf{c}_{xy}}{\partial \mathbf{q}} = \begin{bmatrix}
    \frac{\partial c_x}{\partial q_1} & \cdots & \frac{\partial c_x}{\partial q_n} \\
    \frac{\partial c_y}{\partial q_1} & \cdots & \frac{\partial c_y}{\partial q_n} \\
\end{bmatrix} \in \mathbb{R}^{2 \times n}
$$

由于polygon是固定的，所以活跃边的法向量$\mathbf{n}_i$是常数，因此：

$$
\frac{\partial (r_i(\mathbf{q}) \mathbf{n}_i)}{\partial \mathbf{q}} = \mathbf{n}_i \frac{\partial r_i(\mathbf{q})}{\partial \mathbf{q}} = \mathbf{n}_i \frac{\partial (\mathbf{n}_i^{\top}(\mathbf{c}_{xy} - \mathbf{x}))}{\partial \mathbf{q}} = \mathbf{n}_i \mathbf{n}_i^{\top} \frac{\partial \mathbf{c}_{xy}}{\partial \mathbf{q}} = \mathbf{n}_i \mathbf{n}_i^{\top} \mathbf{C}(\mathbf{q})
$$

把活跃边加起来，得到：

$$
\begin{aligned}
\mathbf{J}(\mathbf{q}) &= \sum_{i \in A(\mathbf{q})} \mathbf{n}_i \mathbf{n}_i^{\top} \mathbf{C}(\mathbf{q}) \\
&= \begin{bmatrix}
\sum_{i} n_{ix}^2 & \sum_{i} n_{ix} n_{iy} \\
\sum_{i} n_{ix} n_{iy} & \sum_{i} n_{iy}^2 \\
\end{bmatrix} \mathbf{C}(\mathbf{q}) \\
&= \mathbf{M} \mathbf{C}(\mathbf{q})
\end{aligned}
$$

最后使用LM进行迭代求解。

---

## Feet constraint和Bimanual Constraint

* 两者均是task space constraint (TSR)，以feet constraint为例子进行说明。
* 对于每个end effector $i$，将$SE(3)$中的constraint manifold $\mathbf{T}_{\text{err}} = (\mathbf{T}^r_w)^{-1} \mathbf{T}^e_w (\mathbf{q}) (\mathbf{T}^e_r)^{-1}$通过对数映射，得到：

$$
\mathbf{e}_i(\mathbf{q}) = \begin{bmatrix}
\mathbf{T}_{\text{err}} \\ \log(\mathbf{R}_{\text{err}})^{\vee}
\end{bmatrix}
$$

对应的Jacobian矩阵为：$\mathbf{J}_i(\mathbf{q})=\frac{\partial \mathbf{e}_i}{\partial \mathbf{q}} \in \mathbb{R}^{6 \times n}$

但是其LM残差不是原始误差$\mathbf{e}_i$，而是hinge后的误差$\mathbf{h}_i$。因此LM的目标函数是：

$$
\min_{\Delta \mathbf{q}} \|\mathbf{J} \Delta \mathbf{q} + \mathbf{h}\|^2 + \lambda^2 \|\Delta \mathbf{q} \|^{2}
$$

---

### `hold_satisfied_rows`对LM求解的影响

* 对于TSR，代码中均是先算原始误差$\mathbf{e}_i(\mathbf{q})$，然后再计算hinge后的误差$\mathbf{h}_i(\mathbf{q})$，`hold_satisfied_rows`的作用是决定已满足行（也即$\mathbf{h}_{i}$的某一维度为0）的Jacobian是否是LM目标函数的其中一项。记$\mathbf{h}_i(\mathbf{q})$所有维度为0对应的Jacobian行组成$\mathbf{J}_{\text{satisfied}}$，剩下的组成$\mathbf{J}_{\text{voilated}}$。

当`hold_satisfied_rows=True`时，LM的目标函数为：

$$
\min_{\Delta \mathbf{q}} = \|\mathbf{J}_{\text{violated}} \Delta \mathbf{q} + \mathbf{h}_{\text{violated}} \|^2 + \| \mathbf{J}_{\text{satisfied}} \Delta \mathbf{q} \|^2 + \lambda^2 \|\Delta \mathbf{q} \|^2
$$

当`hold_satisfied_rows=False`时，LM的目标函数为：

$$
\min_{\Delta \mathbf{q}} = \|\mathbf{J}_{\text{violated}} \Delta \mathbf{q} + \mathbf{h}_{\text{violated}} \|^2 + \lambda^2 \|\Delta \mathbf{q} \|^2
$$

开启后，目标函数里包含$\|\mathbf{J}_{\text{satisfied}} \Delta \mathbf{q} \|^2$这一项，但是目标函数是软约束，所以实际效果是**尽量保持，而不是严格不变**。

---

## Close Loop Constraint

* 每个被切开的闭环$l$有一对frame：start frame和end frame，设其在世界坐标系中的位置为$\mathbf{p}_{s,l}(\mathbf{q})$和$\mathbf{p}_{e,l}(\mathbf{q})$。闭环的固定长度为$L_l$。误差定义为距离偏差：

$$
e_l(\mathbf{q}) = \|\mathbf{p}_{e,l}(\mathbf{q}) - \mathbf{p}_{s,l}(\mathbf{q}) \| - L_l
$$

每个loop只有一行，是等式约束$e(\mathbf{q})=0$。令：

$$
\begin{aligned}
\mathbf{d}_l(\mathbf{q}) &= \mathbf{p}_{e,l}(\mathbf{q}) - \mathbf{p}_{s,l}(\mathbf{q}) \\
\|\mathbf{d}_l \| &= (\mathbf{d}_l^{\top} \mathbf{d}_l)^{\frac{1}{2}}
\end{aligned}
$$

对向量$\mathbf{d}_l$求导，得到：

$$
\frac{\partial \| \mathbf{d}_l \|}{\partial \mathbf{d}_l} = \frac{1}{2} (\mathbf{d}_l^{\top} \mathbf{d}_l)^{-\frac{1}{2}} \cdot 2 \mathbf{d}_l^{\top} = \frac{\mathbf{d}_l^{\top}}{\|\mathbf{d}_l \|} = (\frac{\mathbf{d}_l}{\|\mathbf{d}_l \|})^{\top} = \mathbf{u}^{\top} \in \mathbb{R}^{1 \times 3}
$$

对$\|\mathbf{d}_l(\mathbf{q}) \|$求关于$\mathbf{q}$的导数：

$$
\begin{aligned}
\frac{\partial \| \mathbf{d}_l (\mathbf{q}) \|}{\partial \mathbf{q}} &= \frac{\partial \| \mathbf{d}_l \|}{\partial \mathbf{d}_l} \frac{\partial \mathbf{d}_l}{\partial \mathbf{q}} \\
&= \mathbf{u}^{\top} \frac{\partial (\mathbf{p}_{e,l} - \mathbf{p}_{s,l})}{\partial \mathbf{q}} \\
&= \mathbf{u}^{\top} (\frac{\partial \mathbf{p}_{e,l}}{\partial \mathbf{q}} - \frac{\partial \mathbf{p}_{s,l}}{\partial \mathbf{q}}) \\
&= \mathbf{u}^{\top} (\mathbf{J}_{\mathbf{p}_{e,l}} - \mathbf{J}_{\mathbf{p}_{s,l}}) \in \mathbb{R}^{1 \times n}
\end{aligned}
$$

其中$\mathbf{J}_{\mathbf{p}_{e,l}}$和$\mathbf{J}_{\mathbf{p}_{s,l}}$均$\in \mathbb{R}^{3 \times n}$，$\mathbf{u}_l$从start frame指向end frame。

对任意关节速度$\dot{\mathbf{q}}$有：$\dot{e}_l = \mathbf{u}^{\top} (\mathbf{J}_{\mathbf{p}_{e,l}} - \mathbf{J}_{\mathbf{p}_{s,l}}) \dot{\mathbf{q}} = \mathbf{u}^{\top}(\dot{\mathbf{p}}_{e,l} - \dot{\mathbf{p}}_{s,l})$，其几何解释：两个frame的相对速度$\dot{\mathbf{p}}_{e,l} - \dot{\mathbf{p}}_{s,l}$，在“连线方向”$\mathbf{u}^{\top}$上的投影（因为$\mathbf{u}$是单位向量，且当前计算是内积/点积），就是它们之间**距离的变化率**。

![close loop constraint](./figures/closed_loop_constraint.png)
