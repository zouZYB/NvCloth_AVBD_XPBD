# NvCloth 场景录制与回放

一个 Solver 对应一个场景和一个录制文件。多个 Solver 可以各自独立录制。CMake 选项 `NV_CLOTH_ENABLE_SCENE_CAPTURE` 默认开启编译，程序只有在调用 `startSceneCapture` 后才开始记录。需要从构建中移除采集功能时设置 `-DNV_CLOTH_ENABLE_SCENE_CAPTURE=OFF`，此时创建录制和回放句柄都会返回空指针。

## 录制

在上一步模拟和全部外部粒子写入任务完成后开启录制。文件路径应由调用方分配，已有文件会被覆盖。一个正在录制的 Solver 使用独占路径。GPU 外部写入遵循项目原有的同步约定，开始步进前应解除仍在使用的映射并等待写入完成。

```cpp
#include <NvCloth/SceneCapture.h>
#include <NvCloth/Solver.h>
#include <memory>

using namespace nv::cloth;
std::unique_ptr<SceneCapture> capture(startSceneCapture(*solver, "cape.nvcloth"));
if (!capture)
    return false;

// 保持项目原来的操作、dt 和 chunk 调度。
// 开关可以跨多个游戏帧保存在场景对象中。
runScene();

const uint32_t recordedSteps = capture->getFrameCount();
const bool complete = capture->stop();
```

`getStats()` 按场景汇总已完成的模拟步数、累计模拟时间、峰值布料数、各步粒子数之和及诊断操作条数。回放句柄也提供同一组统计，范围是已成功播放的步。布间碰撞参数的操作使用对象 ID 0，表示该场景的 Solver。

文件开头包含开启时所有成员的状态。可以在布料已经运动时录制，也可以先开启空 Solver 再添加布料。记录内容包括共享 Fabric、当前和历史粒子及逆质量、姿态与惯性速度、步长历史、约束、风和空气参数、碰撞几何与插值两端、逐粒子加速度、休眠状态。加入录制场景前已经完成的配置体现在该实例的首次快照里。

每个成功步进保存原始浮点 `dt`、场景成员、布间碰撞配置和过滤回调的实际判定，以及该步的两组输出粒子。输入增量取自本次步进前与上一步结束后状态的差异。这样能保留通过可写 Range 或设备缓冲直接写入的数据。连续在同一块内存上写入时，库能观察到的是步进边界的最终内容。

通过 `getOperationCount()` 和 `getOperation()` 可以读取刚播放的一步内的操作。记录保留 wind、collision 等 setter 的实参和先后顺序。名称以 `buffer.` 开头的条目表示边界处观测到的缓冲变化。每个参数使用原生 `uint32_t` 字节长度和随后的数据表示，数组按 API 元素布局排列。操作中的对象 ID 在本次场景成员关系内稳定，可用 `getClothId(cloth)` 查询。布料移出后再次加入会获得新 ID。最后一个步进与停止录制之间的修改可在 `End` 时读取。

## 按记录的 dt 重新模拟

传入使用相同后端的 Factory，生命周期需覆盖回放对象。回放在独立 Solver 中创建对象。打开后即可读取初始布料，随后每次 `step()` 对应录制中的一次模拟。

```cpp
std::unique_ptr<SceneReplay> replay(openSceneReplay(*factory, "cape.nvcloth"));
if (!replay)
    return false;

for (;;)
{
    ReplayStatus status = replay->step(); // 默认 ReplayMode::Verify
    if (status == ReplayStatus::End)
        break;
    if (status != ReplayStatus::Frame)
    {
        // Mismatch 时 getFrameIndex() 是已通过的步数，
        // getLastDt() 是失败步的 dt。getMismatchClothId()/getMismatchParticle()
        // 标出首个不同的粒子。仅过滤路径不同且粒子相同时布料 ID 为 0。
        return false;
    }
    inspectScene(replay->getSolver(), replay->getLastDt());
}
```

`Verify` 对当前及历史粒子的四个浮点分量逐字节检查。发生分歧时保留重新求解的结果并停止，便于检查第一次不同的模拟步。`step(ReplayMode::RecordedResults)` 同样先按记录的 dt 求解。发生分歧时它恢复记录的粒子、包围盒和休眠计数，返回 `Corrected`，可继续播放下一步。查看原始效果时应同时接受 `Frame` 和 `Corrected`；判断能否独立复现时只接受 `Frame`。

文件包含原生后端数据，使用可信来源、相同 SDK 构建和相同后端进行回放。GPU 浮点累加顺序可能造成逐位差异。格式包含版本、记录长度和校验和，截断或损坏的记录会被拒绝。录制会保存每步全体粒子结果，GPU 还需要同步读取状态，建议按异常场景和复现时间段启用。

## 回归测试

在仓库根目录运行以下命令，可在 Windows x64 上验证 CPU 和 DX11 硬件后端。仅验证 CPU 时省略 DX11 选项。

```powershell
cmake -S NvCloth/tests/scene_capture -B build/capture -G "Visual Studio 16 2019" -A x64 -DNV_CLOTH_ENABLE_DX11=ON
cmake --build build/capture --config Release
ctest --test-dir build/capture -C Release --output-on-failure
```

用例按后端和场景独立运行。例如，以下命令会用已启用的后端测试约束清除与重建，以及风向反转。

```powershell
ctest --test-dir build/capture -C Release -R 'constraint_interpolation|reversing_wind' -V
```

风向反转用例分别运行两次回放。第一次输出严格模式连续匹配的步数，以及首次分歧时所有粒子中的最大位置偏差。第二次输出按记录结果播放时发生校正的步数，并逐步与录制时独立保存的当前和历史粒子做逐位比对。

### SampleBase 场景

Windows 测试还会编译 SampleBase 的原始场景，在每个启用的后端逐项运行。测试使用原场景初始化、动画、网格生成和多线程求解，省略窗口、绘制和鼠标交互。以下命令列出场景并运行整组测试。

```powershell
ctest --test-dir build/capture -C Release -L sample_base -N
ctest --test-dir build/capture -C Release -L sample_base --output-on-failure
```

每个场景在预热后录制一段交替步长的模拟。风场和瞬移场景的时间段跨过原样例中的触发时刻。每个 Solver 独立写文件，测试在销毁原场景后重新打开录制，检查初始状态、每步的 dt、当前及历史粒子和场景统计。

用 `-V` 可查看每个 Solver 首次分歧前连续严格匹配的步数、单步最大位置偏差，以及另一次完整播放时的校正步数。例如只检查 DX11 风场时使用 `-R '^sample_base\.dx11\.WindScene$' -V`。CPU 必须严格复现每一步。对于 DX11 气动力和自碰撞引起的小幅分歧，测试会恢复到已记录的粒子状态，再检查下一步的原始求解结果。出现非有限粒子、逆质量变化或超出阈值的位置偏差会使测试失败。按记录结果播放时仍要求每步粒子逐位一致。
