# NvCloth 求解器回归测试

每项测试的场景、判据及 CTest 标签见 [CPU 回归用例清单](TEST_CASES.md)。

这是一个独立的 CMake / CTest 工程。它直接编译仓库中的 NvCloth，通过公开的 Factory、Cloth、Solver 和 cooker API 驱动仿真。测试自行生成粒子、约束和网格，可以在无窗口环境下运行。

## 构建与运行

在仓库根目录的 PowerShell 中运行。默认启用 CPU，Windows x64 可选硬件 DX11。

```powershell
cmake -S NvCloth/tests/solver -B build/solver -G "Visual Studio 17 2022" -A x64
cmake --build build/solver --config release --target nvcloth_solver_tests
ctest --test-dir build/solver -C release --output-on-failure
```

要在同一台机器上对照 CPU 和 DX11，使用带 Windows SDK 的 Visual Studio 和支持 D3D feature level 11.0 的显卡。

```powershell
cmake -S NvCloth/tests/solver -B build/solver-dx -G "Visual Studio 17 2022" -A x64 -DNV_CLOTH_ENABLE_DX11=ON
cmake --build build/solver-dx --config release --target nvcloth_solver_tests
ctest --test-dir build/solver-dx -C release --output-on-failure
```

Visual Studio 从当前的 `DxSolverKernel.hlsl` 编译测试和 SDK 使用的计算着色器。使用自定义工程并直接嵌入旧字节码的集成需要同步重新编译着色器。当前测试驱动支持 CPU 和 DX11。

CTest 支持按后端、判据或用例名称筛选。以下命令分别列出全部用例、运行可复用的行为检查，以及复测两粒子质量分配。

```powershell
ctest --test-dir build/solver -C release -N
ctest --test-dir build/solver -C release -L contract --output-on-failure
ctest --test-dir build/solver -C release -R HardEdgeDistributesCorrectionByInverseMass --output-on-failure
```

## 复现 CPU 外力审计结果

默认 CPU 回归共 41 项。另有 3 项可选的 `audit` 用例，用于在修改求解器前后比较以下行为。在 fork 基线 `6e86b18` 上，这三个断言均会失败。

| 场景 | 判据 | Windows x64 基线结果 |
|---|---|---|
| 有效三角形在预测步变成三个共线点 | 零面积面片的风致位移应为零，粒子坐标应保持有限 | 开启风阻后出现非有限坐标 |
| 均匀风吹向由两个三角形组成的正方形 | 两个对称角点应有相同位移，交换三角形顺序应保持结果 | 两角位移分别为 0.008333 和 0.005787，换序后两值互换 |
| 重力与等值逐粒子加速度，连续走 1/64 秒、1/32 秒 | 按滤波宽度接口注释，在静止参考系中两种输入应产生相同轨迹 | 第二帧的 y 分别为 −0.0078125 和 −0.013671875。接入新算法时需要明确采用的滤波约定 |

```powershell
cmake -S NvCloth/tests/solver -B build/force-audit -G "Visual Studio 17 2022" -A x64 -DNV_CLOTH_ENABLE_FORCE_AUDIT=ON
cmake --build build/force-audit --config release --target nvcloth_solver_tests
ctest --test-dir build/force-audit -C release -L audit --output-on-failure
```

故障注入还发现，现有默认套件会漏过风载随质量、面积和密度的缩放错误，多面风载、升阻力叠加和运动参考系的相对气流错误，以及部分阻尼、拖曳和重力与逐粒子加速度叠加错误。

## 接入另一种求解算法

- 后端由 `Backend.cpp` 选择，求解器由 `TestSupport.cpp` 中的 `World` 使用 `factory.createSolver()` 创建。SDK 增加算法选择接口后，在该处传入算法选项，并在 CTest 中为新算法注册独立用例名，可以继续使用同一份场景输入。
- `contract` 覆盖用例中声明的物理模型或 API 行为，例如自由落体收敛、硬距离投影的质心、球形运动边界、材料几何恢复和碰撞。使用柔性边的实现应为硬投影用例显式选择硬约束模式，并为柔性模式另写力–伸长判据。
- `pbd` 固定当前算法的离散结果，例如固定子步的落距、参考频率下的刚度、通过对顶点距离实现的弯曲，以及单次从根向末端投影的悬链伸长。新增算法时，保留这些用例用于验证 PBD 路径，再根据新算法的更新方程添加独立参考值。
- `World::step` 会执行一帧的全部 chunks，在 `endSimulation()` 之后读取粒子，并逐帧检查当前及上一步状态是否有限。微型用例直接指定 Fabric。网格端到端用例从两种分辨率的三角网格烹制布料，并用输入几何验证静长和最终形状。
- 接触用例包括离散球面、胶囊侧壁、平面摩擦、有朝向的三角形、移动球和胶囊的连续碰撞，以及自碰撞和双布过滤。连续碰撞检查粒子最终位于碰撞体的哪一侧，用来发现粒子穿过碰撞体后仅通过末帧距离检查的情况。
- CPU 风力用例用三角布片检查斜向来流的升力方向和大小，并按每帧空气与布片的相对速度验证反向风和停风后的阻力。将布料参考系、风和重力一起旋转时，同一粒子的局部轨迹应保持一致。
- CPU 惯性用例驱动布料参考系平移和旋转。初始静止且无外力的粒子在全惯性下应保持世界坐标，在零惯性下应保持局部坐标。单独启用离心惯性时，反向旋转产生相同的径向位移，在相同步长下将角速度减半，首步径向位移应降至四分之一。
- 新增用例时，在相应测试文件写一行 `TEST_CASE(Name)`。新增源文件时将其加入 `CMakeLists.txt` 的 `test_sources`。当前 PBD 特有的用例使用 `Pbd` 前缀或列入 `pbd_cases`。用例应写清单位、步长、独立预期值和容差；长度跨尺度时使用相对误差。可用有约束与无约束的对照场景验证待测功能确实生效。
