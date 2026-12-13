# CPU 布料求解器回归用例

默认套件包含 41 项。`contract` 验证指定模型或 API 行为，`pbd` 固定当前求解器的离散数值或实现行为。另有 3 项 `audit` 复现基线已知问题，默认关闭。每次仿真步均检查当前和历史粒子状态是否有限。运行方式见 [README](README.md)。

## 积分与外力

[用例源码](IntegrationTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `PbdFreeFallDiscreteTrajectory` | `pbd` | 按 PBD 离散公式逐帧核对当前和历史落体位置、子步长及横向漂移。 |
| `FreeFallConvergesUnderRefinement` | `contract` | 细化子步后，一秒落距应趋近解析解，误差应随细化减小。 |
| `UniformVelocityAcrossVariableFrames` | `contract` | 从历史位置设定初速，改变帧长后仍应按累计时间匀速前进。 |
| `PbdPerParticleAcceleration` | `pbd` | 检查不同粒子的加速度方向与位移、跨粒子和跨布料隔离，以及清除后停止施加。 |
| `PbdWindDragOnTriangle` | `pbd` | 正入射风下核对三角形三个顶点的顺风位移和横向漂移。 |
| `TeleportPreservesLocalState` | `contract` | 瞬移后核对参考系平移和旋转，并验证粒子的局部位置保持。 |

## 布料约束

[用例源码](ConstraintTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `HardEdgeDistributesCorrectionByInverseMass` | `contract` | 拉伸硬边后，核对按逆质量分配的位置修正、目标边长和质心。 |
| `HardEdgePreservesFixedEndpoint` | `contract` | 固定一端拉伸硬边，检查锚点及自由端的预期位置。 |
| `CompressedHardEdgeExpands` | `contract` | 压缩硬边应沿原方向展开到静长。 |
| `ZeroStiffnessLeavesStretchedEdgeAlone` | `contract` | 关闭刚度后，拉伸边两端应保持原位。 |
| `LastPhaseSelectsItsMappedConstraintSet` | `contract` | 只启用最后一个相位，检查修正是否施加到映射的约束集。 |
| `PerEdgeStiffnessAcrossSimdBoundary` | `pbd` | 检查跨 SIMD 分组的九条边是否各自采用对应刚度。 |
| `PbdPhaseStiffnessUsesReferenceFrequency` | `pbd` | 核对相位刚度按参考频率和步长缩放后的位移。 |
| `AnchoredChainRelaxesToRestLengths` | `contract` | 固定端粒子链反复求解后，各点回到符合静长的预期位置。 |
| `TetherOnlyCorrectsOverextendedParticles` | `contract` | 拉紧的系绳应限制距离，松弛系绳和锚点保持原位。 |
| `TetherLengthRoundTripAtSmallScales` | `contract` | 写入并提取微小系绳长度，检查量化和还原误差。 |
| `MotionSphereConstrainsOutsideAndPinsAtZeroRadius` | `contract` | 检查越界投影、内部粒子不动，以及零半径固定和逆质量状态。 |
| `SeparationSphereOnlyExpelsInteriorParticles` | `contract` | 检查球内粒子被推出，球外粒子不受影响。 |

## 接触与克隆

[用例源码](ContactTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `SphereContactProjectsAlongRadius` | `contract` | 球内探针沿半径投到球面，球外探针保持原位。 |
| `CapsuleContactBetweenEndSpheres` | `contract` | 验证胶囊圆柱侧壁的径向推离、轴向位置及外部对照。 |
| `GroundContactAndTangentialFriction` | `contract` | 对比光滑与粗糙地面，检查法向去穿透及切向速度响应。 |
| `TriangleContactRespectsWinding` | `contract` | 核对三角形绕序决定的单面碰撞，两侧探针应表现不同。 |
| `MovingSphereCatchesPassThroughWithCCD` | `contract` | 对比离散与连续碰撞，检查被移动球扫过的探针留在球的前侧。 |
| `MovingCapsuleCatchesPassThroughWithCCD` | `contract` | 探针避开两端球，只经过扫掠的胶囊侧壁，检查前侧和轴向位置。 |
| `InterCollisionHonorsPairFilter` | `contract` | 切换双布碰撞过滤，核对配对粒子的分离距离及中心漂移。 |
| `CloneContinuesWithIndependentState` | `contract` | 检查克隆后当前和历史状态能续跑，改变克隆的重力不影响原件。 |

## 状态与稳定性

[用例源码](StateTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `FabricTriangleIndicesRoundTrip` | `contract` | 用一张和两张三角形验证索引提取完整且顺序正确。 |
| `SleepCounterAndWakeOnForceChange` | `contract` | 检查进入休眠所需的采样次数，以及重力变化后唤醒并恢复运动。 |
| `SelfCollisionFiltersRestNeighbors` | `contract` | 两对粒子在当前构型都接近，检查仅静止构型中相距较远的一对被推开。 |
| `HighMassRatioShortEdgeRemainsBounded` | `pbd` | 检查质量比 4096∶1 的短边首次修正，以及长时间运行后的边长和重端漂移。 |

## 材料响应

[用例源码](MaterialTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `PbdWovenPatchHasDirectionalStretchResponse` | `pbd` | 给经纬方向不同刚度，核对两个方向各自的边长。 |
| `DiagonalBracingRestoresShearedPatchArea` | `contract` | 对比有无剪切对角约束的布片，检查有约束时一步恢复面积与正交性。 |
| `PbdBendingEdgeRecoversFoldedHinge` | `pbd` | 用对顶点距离约束模拟折叠铰链，检查首步修正、静长和后续展开。 |
| `HangingStrandApproachesInextensibleLengthWithSubsteps` | `pbd` | 比较不同子步下悬挂链的末端伸长，并核对当前 PBD 的离散预期。 |

## 网格生成与求解

[用例源码](CookedMeshTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `CookedPatchRelaxesToInputMeshLengths` | `contract` | 从 3×3、5×5 网格生成 Fabric，对照输入几何检查静长及拉伸布片松弛后的边长和宽高。 |

## 风力

[用例源码](WindTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `PbdObliqueWindProducesTransverseLift` | `pbd` | 用两种斜向来流核对纯升力的方向和大小，并检查沿布面吹过时升力为零。 |
| `PbdWindDragRespondsToReversalAndStillAir` | `pbd` | 用相对气流的一维参考解验证持续风、反向风及停风后运动布片的阻力。 |
| `RotatingTheScenePreservesWindAndGravityResponse` | `contract` | 共同旋转初始参考系、风和重力，检查局部粒子轨迹一致且两种外力均生效。 |

## 参考系惯性

[用例源码](FrameInertiaTests.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `TranslatingFrameTransfersLinearInertiaPerAxis` | `contract` | 用两种求解频率检查参考系启动、匀速、停止和反向，以及各轴全量、半量和零惯性。 |
| `RotatingFramePreservesFreeParticleWorldPosition` | `contract` | 旋转及反转参考系，检查全惯性粒子的世界位置和零惯性粒子的局部位置。 |
| `CentrifugalInertiaActsOutwardForEitherTurnDirection` | `contract` | 检查正反转的径向位移、轴心静止，以及角速度减半时首步位移约为四分之一。 |

## 可选外力审计

[用例源码](audit/ExternalForceAudit.cpp)

| 用例 | 标签 | 场景与判据 |
|---|---|---|
| `CollapsingTriangleRemainsFiniteInWind` | `audit` | 有效三角形在预测步变成共线点，要求粒子保持有限且没有风致位移。当前基线会产生非有限坐标。 |
| `UniformWindPreservesSharedFaceSymmetry` | `audit` | 均匀风吹向双三角形正方形，要求对称角点等位移并且换序结果一致。当前基线换序会交换两角位移。 |
| `EqualGravityAndParticleAccelerationAcrossVariableSteps` | `audit` | 在固定参考系先走 1/64 秒再走 1/32 秒，按滤波接口约定比较等值重力和逐粒子加速度。当前基线第二帧位置不同。 |
