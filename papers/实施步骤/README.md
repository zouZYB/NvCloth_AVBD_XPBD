# NvCloth 求解器手写实施步骤

这里收录总计划中的 82 个编号步骤，并将其中提到的三项可选材料扩展整理成 M01–M03。每个链接打开一篇独立手册。各组编号用于对照总计划，实际开发可以按下表穿插进行。[总计划与共用算例](../NvCloth求解器接入总计划.md)

| 当前要实现的功能 | 先看 | 这段工作的第一个可测结果 |
|---|---|---|
| 第一根弹簧 | [S01 测试场景](共用工程/S01.md) → [X02 解析解](XPBD/X02.md) → [X03 标量更新](XPBD/X03.md) | 固定端、100 N/m、h=0.1 s 的软边由 1.2 m 到 1.1 m |
| 在一件 CPU 布上启用 XPBD | [S02 配置](共用工程/S02.md) → [S04 真实边](共用工程/S04.md) → [X07 遍历](XPBD/X07.md) → [X09 子步内扫描](XPBD/X09.md) | 同一子步第二次扫孤立软边，位置增量为零 |
| 在同一测试里写 AVBD | [A02 惯性块](AVBD/A02.md) → [A05 局部矩阵](AVBD/A05.md) → [A07 单边](AVBD/A07.md) → [A18 对偶更新](AVBD/A18.md) | 硬边按 A18 的参数，前两轮位置为 1.1、1.05 m，乘子为 10、15 N |
| 接回整布、碰撞和设备 | [X15 整布回归](XPBD/X15.md) · [A15 混合管线](AVBD/A15.md) · [K1 平面接触](碰撞/K1.md) · [P1 CPU 参考](并行基础/P1.md) | 分别记录 fabric 后和碰撞后的状态；GPU 与同序 CPU 参考比一轮中间量 |

文中示例接口与数据布局供手写时选用。源码链接指向当前仓库，公式页码链接指向作者发布的原始论文 PDF，并保留对应页码。各篇的数值是实现后的验收目标。前置步骤给出依赖，页末的上一篇、下一篇用于在同一组内翻阅。

### 手写时怎样对照伪代码

代码块用数学伪代码表达一次操作。已有的 NvCloth 入口在每篇末尾附源码链接；`solveSPD`、`observeOneStep` 一类名字表示需要实现或替换的运算。先确认这一段发生在 **建布时、每物理子步、每轮扫描、每条约束或每个顶点** 中的哪一层，再决定把变量放在哪里。

| 看到的量 | 从哪里取、什么时候变化 | 可以设的断点 |
|---|---|---|
| h、K | h 是 `mState.mIterDt`；K 是本子步内的扫描次数 | 把 K 从 1 改成 4，预测只做一次，h 保持相同 |
| xStart、y、x | xStart 在积分前保存；AVBD 的 y 在预测和风后冻结；x 是当前迭代位置 | 同一子步逐轮打印 y 与 x，只有 x 随材料更新变化 |
| XPBD 的 λ | 按约束累计位置乘子，每个新物理子步清零；距离行 λ/h² 对应有符号的力尺度 | 在 [X03](XPBD/X03.md) 比对一次更新前后的 λ 和两端 xyz |
| AVBD 的 λ、k | 硬行的力乘子、当前罚刚度；本轮顶点更新期间只读，轮末统一写回。软行保留有限的工作刚度 | 在 [A17](AVBD/A17.md) 看装配时读取的数，在 [A18](AVBD/A18.md) 看新位置产生的乘子 |
| edgeId、slot、vertexId | edgeId 标识一条真实边，slot 是后端数组槽位，vertexId 是粒子号。λ 可以按真实边或填充槽分配，读写两端须用同一方案 | 第二个 set 是发现混用下标的好地方，先对照 [S04](共用工程/S04.md) 的 1+3 条边例 |

### 调试时的源码入口

| 观察点 | 本仓库定位 |
|---|---|
| 从测试走到 CPU 内核 | [TestSupport.cpp，World::step，第 137 行](../../NvCloth/tests/solver/TestSupport.cpp) → [SwSolver.cpp，SimulatedCloth::Simulate，第 291 行](../../NvCloth/src/SwSolver.cpp) |
| 真实物理步长与一次子步的阶段 | [IterationState.h，mNumIterations 与 mIterDt，第 175 行](../../NvCloth/src/IterationState.h) → [SwSolverKernel.cpp，iterateCloth，第 811 行；solveFabric，第 610 行](../../NvCloth/src/SwSolverKernel.cpp) |
| 相位、真实边与填充槽位 | [ClothFabricCooker.cpp，NvClothCookFabricFromMesh，第 707 行](../../NvCloth/extensions/src/ClothFabricCooker.cpp) → [SwFabric.cpp，构造函数，第 45 行](../../NvCloth/src/SwFabric.cpp) → [SwFactory.cpp，extractFabricData，第 85 行](../../NvCloth/src/SwFactory.cpp) |
| 设备端同一子步的循环 | [DxSolverKernel.hlsl，simulateCloth，第 1729 行](../../NvCloth/src/dx/DxSolverKernel.hlsl) · [CuSolverKernel.cu，simulateCloth，第 1220 行](../../NvCloth/src/cuda/CuSolverKernel.cu) |

## 共用工程

建立测试、配置、状态归属与回放。[阶段总览](../NvCloth求解器接入总计划.md)

- [S01　搭出只有一条弹簧的公共测试场景](共用工程/S01.md)
- [S02　让一件 Cloth 显式选择求解算法](共用工程/S02.md)
- [S03　把相位的开关、弹性和硬约束写成明确的数据](共用工程/S03.md)
- [S04　建立真实边 ID 和 CPU 填充槽位之间的映射](共用工程/S04.md)
- [S05　分配每件布的工作区并接入 SwClothData](共用工程/S05.md)
- [S06　规定切换、重置、缩放和克隆时的状态语义](共用工程/S06.md)
- [S07　在 CTest 中区分模型测试、公共行为和后端](共用工程/S07.md)
- [S08　使场景录制与回放能够恢复新求解器](共用工程/S08.md)

## XPBD

从单条距离约束推到整块布。[阶段总览](../XPBD接入步骤.md)

- [X01　记录 CPU 基线与真实时间步](XPBD/X01.md)
- [X02　为一端固定的弹簧写解析参考解](XPBD/X02.md)
- [X03　实现标量距离约束的一次更新](XPBD/X03.md)
- [X04　处理重合端点和极短距离](XPBD/X04.md)
- [X05　定义可选择的 XPBD 材料与迭代配置](XPBD/X05.md)
- [X06　在 SwCloth 保存原单位参数并唤醒布料](XPBD/X06.md)
- [X07　建立 phase、set 与真实边槽的映射](XPBD/X07.md)
- [X08　为每件布分配独立的乘子工作区](XPBD/X08.md)
- [X09　把 K 次扫描放进一次物理预测](XPBD/X09.md)
- [X10　验证 Verlet 历史、固定点和运动约束](XPBD/X10.md)
- [X11　验证重复相位和复用 set 的语义](XPBD/X11.md)
- [X12　把 cooked 相位类型映射到布料材料](XPBD/X12.md)
- [X13　支持逐边柔度、禁用掩码和旧资产迁移](XPBD/X13.md)
- [X14　区分弹性伸长与求解残差](XPBD/X14.md)
- [X15　从测试 World 跑到 cooked 布与碰撞回归](XPBD/X15.md)
- [X16　验证 SIMD 批次、固定端写回与尾部](XPBD/X16.md)

## AVBD

从顶点局部系统推到硬约束与接触。[阶段总览](../AVBD接入步骤.md)

- [A01　为一个粒子定义标量求解输入](AVBD/A01.md)
- [A02　为动态顶点装配惯性力与惯性块](AVBD/A02.md)
- [A03　计算距离残差及顶点局部导数](AVBD/A03.md)
- [A04　把软边伸长变成两端的力](AVBD/A04.md)
- [A05　构造可验证的精确切线和正定近似](AVBD/A05.md)
- [A06　为每个顶点解一个对称 3×3 系统](AVBD/A06.md)
- [A07　用固定端弹簧打通一次完整更新](AVBD/A07.md)
- [A08　从 cooked Fabric 建立真实边与后端槽位的映射](AVBD/A08.md)
- [A09　编制从顶点到力元素的 CSR 邻接](AVBD/A09.md)
- [A10　给 fabric 相位绑定物理材料](AVBD/A10.md)
- [A11　为每件布分配历史状态和子步工作区](AVBD/A11.md)
- [A12　把 NvCloth 的预测结果冻结为惯性目标](AVBD/A12.md)
- [A13　正确处理运动学点、有效质量和位置历史](AVBD/A13.md)
- [A14　完成一次顺序顶点 Gauss–Seidel 扫描](AVBD/A14.md)
- [A15　让 fabric 求解与原有投影、碰撞共存](AVBD/A15.md)
- [A16　为硬等式引入有限罚刚度与力乘子](AVBD/A16.md)
- [A17　在 primal 阶段读取硬约束状态](AVBD/A17.md)
- [A18　在全体顶点更新后做一次 dual 与增罚](AVBD/A18.md)
- [A19　给软材料添加有上限的工作刚度](AVBD/A19.md)
- [A20　冻结子步起点的硬约束误差](AVBD/A20.md)
- [A21　在下一物理子步暖启动 k 和 λ](AVBD/A21.md)
- [A22　用三条硬等式连接动态顶点与运动学目标](AVBD/A22.md)
- [A23　建立无摩擦平面的单侧法向约束](AVBD/A23.md)
- [A24　实现乘子截断和式 (14) 的 Hessian 重缩放](AVBD/A24.md)
- [A25　从碰撞检测生成并匹配持久接触](AVBD/A25.md)
- [A26　由切向锚点位移求库仑摩擦](AVBD/A26.md)
- [A27　为顶点着色并安置位置与对偶屏障](AVBD/A27.md)
- [A28　为低扫描预算设置自适应初值](AVBD/A28.md)
- [A29　单独验证材料的局部 Rayleigh 耗散](AVBD/A29.md)
- [A30　记录逐轮误差、反力与运行成本](AVBD/A30.md)

## 并行基础

确定跨后端的边编号、颜色和对照顺序。[阶段总览](../并行后端与碰撞.md)

- [P1　建立可重放的单子步参考记录](并行基础/P1.md)
- [P2　建立跨后端的真实边编号](并行基础/P2.md)
- [P3　验证 XPBD 并行边组的写入互斥](并行基础/P3.md)
- [P4　为 AVBD 生成顶点颜色与关联约束表](并行基础/P4.md)
- [P5　分开 Fabric 的拓扑和 Cloth 的可写状态](并行基础/P5.md)
- [P6　用相同扫描顺序比较 CPU 与 GPU](并行基础/P6.md)

## DX11

移植到 Direct3D 11 compute shader。[阶段总览](../并行后端与碰撞.md)

- [D1　建立 DX11 硬件测试和着色器构建基线](DX11/D1.md)
- [D2　对齐 C++ 与 HLSL 的布数据描述](DX11/D2.md)
- [D3　分配并绑定只读表与可写工作区](DX11/D3.md)
- [D4　在 DX11 子步内解 XPBD 边组](DX11/D4.md)
- [D5　在 DX11 按顶点颜色完成 AVBD 的一轮](DX11/D5.md)
- [D6　核对 DX11 的共享内存和 UAV 同步](DX11/D6.md)

## CUDA

移植到 CUDA kernel。[阶段总览](../并行后端与碰撞.md)

- [G1　把 CUDA 真机加入 CTest 后端](CUDA/G1.md)
- [G2　把拓扑与每件布的设备状态传给 kernel](CUDA/G2.md)
- [G3　隔离 CUDA 的旧刚度变换与新物理参数](CUDA/G3.md)
- [G4　在一个 CUDA block 内执行 XPBD 扫描](CUDA/G4.md)
- [G5　让 CUDA 的三种粒子存储路径共用 AVBD](CUDA/G5.md)
- [G6　重建 CUDA 内核并比较同精度预算下的开销](CUDA/G6.md)

## 碰撞

将形状接触、摩擦和自碰撞逐类纳入求解。[阶段总览](../并行后端与碰撞.md)

- [K1　生成静止平面的单侧接触候选](碰撞/K1.md)
- [K2　实现带乘子投影的 XPBD 单侧法向行](碰撞/K2.md)
- [K3　实现 AVBD 的有界硬接触和局部矩阵](碰撞/K3.md)
- [K4　决定接触何时继承、衰减或释放历史](碰撞/K4.md)
- [K5　按库仑圆盘投影切向力](碰撞/K5.md)
- [K6　从离散球面扩展到扫掠球和胶囊](碰撞/K6.md)
- [K7　提取自碰撞粒子对并建立双向约束](碰撞/K7.md)
- [K8　将动态接触加入并行依赖图](碰撞/K8.md)
- [K9　把虚拟粒子接触分配给真实顶点](碰撞/K9.md)
- [K10　验证布间碰撞的帧末回写与跨布过滤](碰撞/K10.md)

## 材料扩展

实现原计划中的材料阻尼、三角薄膜、二面角弯曲。[阶段总览](../XPBD接入步骤.md)

- [M01　给 XPBD 距离边加入材料内部阻尼](材料扩展/M01.md)
- [M02　把面内拉伸升级为三分量三角形材料](材料扩展/M02.md)
- [M03　用四顶点的二面角约束描述折弯](材料扩展/M03.md)
