# XPBD 接入 NvCloth：从单条距离约束到整块布

[逐步实施文档目录](实施步骤/README.md) · 表格中的步骤编号可打开对应的独立手册。

[返回总计划](NvCloth求解器接入总计划.md)

**第一版交付条件**：在 CPU 上通过正常的 `Factory → Cloth → Solver` 路径驱动一块 cooked cloth。每个物理子步预测一次位置，随后对 fabric 距离约束做可调次数的 XPBD 扫描。固定点、外力、运动约束、tether、分离、碰撞、睡眠继续走现有管线。下列新增接口和状态均是设计建议。论文中的物理方程、CPU 源码的位置和建议验收值分别标明。

## 1. 先在纸上解一条边

以米、秒、千克为示例单位。令边的两个端点为 $a,b$，逆质量 $w_i=1/m_i$，固定点取 $w_i=0$。定义 $d=x_a-x_b$、$\ell=\|d\|$、静长 $L$、$n=d/\ell$。选择带符号的约束 $C=\ell-L$，于是拉长为正、压缩为负，两个端点的梯度分别为 $+n,-n$。物理刚度 $k$ 的单位是 N/m，柔度 $\alpha=1/k$ 的单位是 m/N。以下的 $h$ 是一次位置预测对应的物理时间。

| 从论文到手算 | 数学依据 | 程序里对应什么 |
|---|---|---|
| 定义材料 | 第 4 节式 (5)–(7)，$U=C^2/(2\alpha)$，$f_a=-(C/\alpha)n$（有限正柔度） | 让同一条物理弹簧在不同扫描次数下使用相同的 $\alpha$。完全刚性另取 $\alpha=0$ 的极限 |
| 定义本步未知量 | 式 (8)–(9)，$M(x-\tilde x)=J^T\lambda$，$C+\tilde\alpha\lambda=0$，$J=\partial C/\partial x$，$\tilde\alpha=\alpha/h^2$ | $\tilde x$ 是惯性预测位置，$\lambda$ 是当前物理子步的总位置乘子。距离约束的 $\lambda/h^2$ 有力的单位 |
| 从大系统到局部解 | 式 (12)–(16)，将切线矩阵近似为 $M$，忽略当前动量方程残差，再消去 $\Delta x$ | 实现只需计算 $q=JM^{-1}J^T=w_a+w_b$。这是论文的近似，耦合非线性布料会有迭代误差 |
| 解该边 | 式 (18)，$\Delta\lambda=(-C-\tilde\alpha\lambda)/(q+\tilde\alpha)$ | 从这次访问前的两个位置计算 $n,C$，同一个 $\Delta\lambda$ 用于两个端点 |
| 写回 | 式 (13)、(14)、(17)，$x_a\mathrel{+}=w_a n\Delta\lambda$，$x_b\mathrel{-}=w_b n\Delta\lambda$，$\lambda\mathrel{+}=\Delta\lambda$ | Gauss–Seidel 顺序访问各边。下一条相邻边读取刚更新的位置；同一条边下一轮读取累计乘子 |

**手算样例**。令 $x_a=0$ 固定，$x_b=1.2$，$L=1$，$w_b=1$，$h=0.01$，$\alpha=10^{-4}$，忽略外力且初速为零。第一次有 $n=-1$、$C=0.2$、$\tilde\alpha=1$、$\Delta\lambda=-0.1$，所以 $x_b=1.1$。同一子步第二轮的分子是 $-0.1-1(-0.1)=0$。若第二轮又拉短 0.05，优先检查乘子清零位置或分子是否漏项。此时端点 $b$ 的约束力为 $(-n)\lambda/h^2=-1000$ N，与伸长 0.1 m、刚度 10000 N/m 对应。参考 [XPBD 原文，第 2–3 页，Algorithm 1 与 §4.1](https://mmacklin.com/xpbd.pdf#page=2)。

## 2. 对齐子步、扫描、乘子的三个生命周期

`SwSolver::SimulatedCloth::Simulate` 对非零帧步长构造 `IterationStateFactory`。`IterationState.h` 用 $N=\max(1,\lfloor \Delta t_{frame} f_{solver}+0.5\rfloor)$ 计算每帧物理子步数，再令 `mIterDt = frameDt / N`。`SwSolverKernel::simulateCloth` 每调一次 `iterateCloth` 就调用一次 `mState.update()`。现有代码称这个外层单位为 iteration，论文 Algorithm 1 的 solver iteration 则位于一次预测之内。实现时把后者称为 sweep。

```text
帧 Δt
  // h 对应一次预测推进的时间；论文中的缩放柔度使用这个 h 的平方。
  对每个物理子步，h = mState.mIterDt
    integrateParticles → applyWind → constrainMotion → constrainTether
    // 从本次预测重新累计约束修正。把清零放进 K 层会丢掉前一轮的弹性反力。
    所有 fabric 乘子清零
    重复 K 轮（一次 sweep 包含全部已启用的 phase）
      // phase 映射到 set，CPU 的 SIMD 补齐槽应跳过。
      按 phase 顺序，遍历对应 set 的真实边
        // 后面的相邻边会读到刚改过的位置，因此扫描顺序会影响有限轮的结果。
        用当前 xyz、当前 w 和本边 λ 解一次式 (18)，立即写回
    constrainSeparation → collideParticles → selfCollideParticles → updateSleepState
    // 各轮材料扫描完成后才由外层推进子步状态。
    mState.update()
```

$K$ 是新增参数，建议调试初值为 1，随后试 2、4、8。$K$ 不参与 $h$ 的计算。上面是 **XPBD fabric 与现有碰撞算子的混合管线**。末尾的投影可能重新拉长某条边，观察内部收敛时在 fabric 刚结束和碰撞结束两个位置分别采样。论文 §6 的实验对接触使用零柔度、沿用 PBD 碰撞处理。源码中的 CCD、摩擦、虚拟粒子与自碰撞另有历史状态和副作用，做 fabric 内扫时每个物理子步调用它们一次。[时间状态](../NvCloth/src/IterationState.h) · [CPU 循环](../NvCloth/src/SwSolverKernel.cpp) · [论文 §6](https://mmacklin.com/xpbd.pdf#page=4)

## 3. 手写顺序和逐步验收

每一行可以作为一次独立修改或一次调试实验。建议把双精度解析值留在测试端，把 float 标量版本作为后续 SIMD 的参考。

| 步骤 | 写什么，在哪写 | 当步验收 |
|---|---|---|
| [X01](实施步骤/XPBD/X01.md) | 从 `tests/solver/README.md` 的命令构建 CPU 基线。读 `TestSupport.cpp` 中 `World::step`，记录默认步长、solver frequency 和 phase 配置。 | 列出并运行现有测试。单独定位 `HardEdgeDistributesCorrectionByInverseMass` 及 `LastPhaseSelectsItsMappedConstraintSet` |
| [X02](实施步骤/XPBD/X02.md) | 在测试端写一个独立的一维参考解。单固定端、始终沿同一方向时，预测长度 $\tilde\ell$ 给出 $\ell_1=L+\tilde\alpha(\tilde\ell-L)/(w_b+\tilde\alpha)$。 | 用上文手算常数得到 1.1 m。令 $\alpha=0$ 得到 1 m。无需调用实际 solver 函数 |
| [X03](实施步骤/XPBD/X03.md) | 把边求解写成可单测的标量运算，输入两个 xyz、两逆质量、静长、$\tilde\alpha$ 和一个可写乘子。若 $w_a+w_b=0$，提前返回。 | 测拉伸、压缩、自由双端和两端固定。自由双端验证质量加权质心，硬约束误差取所用场景尺度的约 $10^{-5}$ 作为首轮 float 目标 |
| [X04](实施步骤/XPBD/X04.md) | 处理 $\ell\approx0$ 导致方向未定义的情形。首版建议按相对场景长度和数值精度设下限，方向不可用时跳过此边并计数。$L>0$ 的塌缩边采用这个策略时会依赖相邻约束或外力将两点分开。需要主动恢复时另存静止方向，并验证其所在坐标系。 | 输入完全重合和极短两端；无 NaN，计数准确。另处理合法 $L=0$ 的重合目标与假边，确认 API 定义和用例一致 |
| [X05](实施步骤/XPBD/X05.md) | 使用总计划的算法选择入口。为 XPBD 提供独立的物理材质描述，至少有 `phaseIndex`、`enabled`、`compliance` 和每布/求解器的 `sweeps`。校验相位越界、$\alpha<0$、NaN、无穷和 $K<1$。默认算法沿用 legacy。 | $\alpha=0$ 的已启用相位是硬边；显式禁用则自由。加载旧数据仍可运行原有 PBD 基线 |
| [X06](实施步骤/XPBD/X06.md) | 在 `SwCloth` 一侧持有原单位材质，setter 更新后调用 `wakeUp()`。旧 `SwCloth::setPhaseConfig` 过滤 `mStiffness<=0`，`PhaseConfig.cpp::transform` 对刚度做对数变换。为 XPBD 构造独立的活跃 phase 列表。若接受旧材质，提示调用者显式给出新柔度或选定迁移预设。 | 改变 `stiffnessFrequency` 不应改变显式给定 $\alpha$ 的孤立 XPBD 边。睡眠中的布修改材质后能恢复求解 |
| [X07](实施步骤/XPBD/X07.md) | 在 `SwFabric` 创建时记下每个 set 的真实约束数量，直接取构造函数内 padding 前的 `numConstraints`。CPU 的 `mSets` 带前导零，存的是 padding 后的偏移。调试遍历按 `set=mPhases[phaseIndex]`、`j=mSets[set]+local`、`local<realCount[set]`、端点 `mIndices[2*j + {0,1}]`。 | 用 `phaseIndices={1,0}` 和一个含 9 条边的 set 验证顺序；所有访问下标小于真实粒子数。Windows 的填充宽度为 8，其他平台此构造函数取 4 |
| [X08](实施步骤/XPBD/X08.md) | 每块 `SwCloth` 独立保存可写的 `lambda` 数组，例如用 padding 后 `fabric.mRestvalues.size()` 个 float，与 $j$ 同索引。`getNumRestvalues()` 返回未填充计数。只读几何可以被多个 cloth 共享。把视图接入 `SwClothData`，提前分配，支持只读材质与可写乘子作用域。 | 同一 fabric 创建两块 cloth，设置不同质量、柔度并交错求解，结果与各自单独运行一致。复制 cloth 时拷贝配置，为新实例建立独立工作空间 |
| [X09](实施步骤/XPBD/X09.md) | 在 `iterateCloth` 的 `solveFabric()` 调用点做算法分派。进入 XPBD 分支时清零子步乘子，遍历 K 轮；每次从 `mCurParticles` 读端点 xyz 和有效 w，只改 xyz。$\tilde\alpha$ 可在每子步按相位预计算一次。 | 两点例 K=1 和 K=8 得到相同的 1.1 m；记录首次、末次 $\Delta\lambda$ 与每子步初值。确认 `dt=0` 仍走现有早退 |
| [X10](实施步骤/XPBD/X10.md) | 保留 Verlet 的历史更新。`integrateParticles` 已在预测时写 `mPrevParticles`；内扫不再积分或移动历史位置。`constrainMotion` 可将当前 w 设为 0。旧碰撞还可能改变有效逆质量或位置历史。 | 固定点、零半径 motion pin 的 xyz 在扫边时恒定。静止参考系无阻尼及碰撞时检查 $(x_{n+1}-x_n)/h$，下一子步的预测方向、大小符合该速度 |
| [X11](实施步骤/XPBD/X11.md) | 对活跃配置决定同一个 set 重复映射时的语义。建议每条实体距离约束只配置一次，启动 XPBD 时检查重复 set 并给出可定位的配置错误；若产品需表达多层材料，则每个独立能量项拥有自己的材料和乘子。 | 自定义 Fabric 传两个 phase 指向同一 set，以明确行为完成或拒绝输入，防止两种柔度静默共用同一乘子 |
| [X12](实施步骤/XPBD/X12.md) | 把 cooker 输出的 phase type 映射到材质。通过 `NvClothCookFabricFromMesh(..., phaseTypes, ...)` 得到“相位编号 → 类型”。逐相位赋经纬拉伸、剪切、弯曲代理的 $\alpha$。这些类型的 cooked 约束均有一对端点和一条静长，可以复用 X03。 | 在 `MaterialTests.cpp` 的小片上分别只启用一类，检查被激活的边及其残差。折页用例测对顶点距离；论文 §6.4 的 cloth 实验同样基于距离约束图 |
| [X13](实施步骤/XPBD/X13.md) | 支持逐边材质时，另接正柔度数组或启用掩码。用未填充的 cooked 顺序输入，在 CPU 端随 restvalue 一同填充。旧 `mStiffnessValues` 储存投影系数的对数；旧拉伸/压缩限制与 multiplier 是单独的艺术控制。先给每个模式明确可接受的参数组合，再决定是否开发有能量定义的分段弹簧。 | 9 条互不相连的边交替使用三种柔度，分别命中 X02 闭式解。旧场景如启用了限制或逐边刚度，迁移工具应显示哪些物理参数需要指定 |
| [X14](实施步骤/XPBD/X14.md) | 给每轮写出最大 $\lvert C+\tilde\alpha\lambda\rvert$、最大 $\lvert\Delta\lambda\rvert$，同时记录布片伸长率、固定点误差和每步耗时。收敛判据使用整轮结束后重新采样的残差。 | 软边允许有弹性伸长；用 $\lvert C\rvert$ 单独判失败会误报。两点例 $(C,\lambda)$ 预期为 $(0.1,-0.1)$，残差接近 0 |
| [X15](实施步骤/XPBD/X15.md) | 把 XPBD 配置接入测试的 `World`，模型专属测试在 CMake 注册独立名称。先跑干净的单边和 chain，再用真实 cooker 网格；单独打开 wind、motion、tether、角色碰撞、CCD、自碰撞和 inter-collision。 | 逐个打开后，比较开启/关闭特性的差异与当前对应 contract 判据，查明 fabric 后的穿透和伸长。legacy 路径继续运行原有 `pbd` 标签用例 |
| [X16](实施步骤/XPBD/X16.md) | 标量结果固定后再向量化同一组中可独立写入的约束。cooker 染色时会略过烹制时逆质量为零的顶点，共享固定端在并行时跳过写回。若实例把该顶点改成可动，重新验证同一批次的可动端点互斥；冲突时重新分组或退回串行。对 padding 使用显式尾掩码或标量 tail。跨 set 保持相同顺序。 | 以同一初态逐子步比 scalar / SSE / AVX 的位置与乘子，覆盖 1、4、7、8、9 条边，记录 64×64 网格同一残差阈值下的耗时和内存 |

源码入口：[SwCloth](../NvCloth/src/SwCloth.cpp) · [SwFabric](../NvCloth/src/SwFabric.cpp) · [SwClothData](../NvCloth/src/SwClothData.cpp) · [CPU kernel](../NvCloth/src/SwSolverKernel.cpp) · [cooker](../NvCloth/extensions/src/ClothFabricCooker.cpp) · [单约束测试](../NvCloth/tests/solver/ConstraintTests.cpp) · [材料测试](../NvCloth/tests/solver/MaterialTests.cpp)。

## 4. 整块布之前，做四个有判据的实验

1. **两个物理子步的乘子清零测试**。仍取上文静止单边，固定 $h=0.01$，关闭重力、普通 damping、约束 damping、风和碰撞。第一步位置 1.1，速度 −10 m/s。第二步预测为 1.0，故本步 $\lambda=0$、最终位置 1.0。若沿用上一子步的 −0.1，第二步会出现额外位移。测试用实际子步驱动，并将休眠关闭或设阈值使其不提前触发。
2. **恒载标定**。在试验单位下固定上端、挂质量 $m$ 的单质点，作用恒定向下加速度 $g$；用适当的独立速度阻尼让系统静止。在静止参考系匀步长下，平衡伸长 $\ell-L=\alpha mg$，且 $|\lambda|/h^2=mg$。以 $m=1$、$g=10$、$\alpha=10^{-3}$ 为例，应伸长 0.01 m。先验收净速度趋零，再用伸长相对误差（例如 1%）评估。两端固定的零质量边排除于载荷估计。
3. **区分步长误差与有限轮误差**。实验 A 固定 $h$，在一条耦合悬链上取 K=1、2、4、8、32，记录末端位置、顶部支反力及残差。实验 B 固定模拟时长，分别取 $h=1/60,1/120,1/240$，各自增加 K 至残差足够小，测轨迹和振幅的差异。论文 §6.1–6.2 将隐式积分误差与求解器迭代误差分别讨论。现有 `IterationStateFactory::create` 的重力偏置使用 `mIterDtAverage²`，突然切换帧率时预测含历史平滑；做理论对照先用独立实例和恒定 $h$。
4. **布片与接触**。先用固定顶边、无 tether 的规则网格测纵向伸长、下摆最低点、各 phase 残差。逐项叠加旧特性，再用两种分辨率重复。每条边相同 $\alpha$ 只定义离散弹簧网络，换网格时重新检查实际的片级刚度。工程上可从静载拟合每类边的 $k=F/\Delta L$，或者由给定截面和杆长用 $k=EA/L$ 推导单杆参数；布面拉伸、剪切和弯曲各自的本构与离散面积/厚度需要单独确定。

## 5. 两个可以后做的独立扩展

**材料内部阻尼**。论文 §5 式 (19)–(26) 对 $\dot C$ 引入阻尼系数 $\beta$。按标量、对角参数，令 $\gamma=\alpha\beta/h$，$s=J(x^i)(x^i-x^n)$。把单边的分子换为 $-C-\tilde\alpha\lambda-\gamma s$，分母换为 $(1+\gamma)(w_a+w_b)+\tilde\alpha$。先在静止参考系于预测前保存子步起始位置 $x^n$，各轮使用同一份；对移动参考系需将历史端点与迭代位置表达于同一坐标系。先令 $\beta=0$ 逐项对齐 X03；再令边作刚体平移，$s=0$；最后做自由振子，比较幅值衰减。现有 `Cloth::setDamping` 控制整体速度阻尼，试验时把两项分别打开。[XPBD §5](https://mmacklin.com/xpbd.pdf#page=3)

**升级为面材料或角度弯曲**。若需要泊松效应，可采用论文 §6.3 的三角应变向量和块柔度，用每个三角形的静止局部坐标、面积、厚度及本构定义离散能量。式 (16) 此时为小型耦合线性系统，单三角需多个乘子；静止姿态做零应变测试，单轴拉伸检查横向收缩。若需要二面角弯曲，另生成内部边的四顶点邻接和静止角，定义 $C=\theta-\theta_0$，以有限差分检查四个角度梯度，再用 $q=\sum_i w_i\|\nabla_i C\|^2$ 代入式 (18)。弯曲柔度的量纲随 $C$ 的定义变化。逐类替换可避免同一物理模式叠加两份弹性能量。[XPBD §6.3–6.4](https://mmacklin.com/xpbd.pdf#page=4)

扩展的独立实施文档见 [M01 材料内部阻尼](实施步骤/材料扩展/M01.md)、[M02 三角形面内材料](实施步骤/材料扩展/M02.md)、[M03 二面角弯曲](实施步骤/材料扩展/M03.md)。
