#include "SceneCaptureTestSupport.h"
#ifdef TEST_SAMPLE_BASE
#include "SampleBaseReplay.h"
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#ifdef _MSC_VER
#include <malloc.h>
#endif
#ifdef TEST_DX11
#include <NvCloth/DxContextManagerCallback.h>
#include <d3d11.h>
#include <wrl/client.h>
#endif

using namespace capture_test;

namespace
{
struct Allocator : physx::PxAllocatorCallback
{
    void* allocate(size_t bytes, const char*, const char*, int) override
    {
#ifdef _MSC_VER
        return _aligned_malloc(bytes, 16);
#else
        void* p = nullptr;
        return posix_memalign(&p, 16, bytes) == 0 ? p : nullptr;
#endif
    }
    void deallocate(void* p) override
    {
#ifdef _MSC_VER
        _aligned_free(p);
#else
        free(p);
#endif
    }
};

struct AssertHandler : PxAssertHandler
{
    void operator()(const char* expr, const char* file, int line, bool&) override
    {
        std::fprintf(stderr, "%s:%d: %s\n", file, line, expr);
        std::abort();
    }
};

#ifdef TEST_DX11
struct HardwareContext : DxContextManagerCallback
{
    Microsoft::WRL::ComPtr<ID3D11Device> device;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context;
    std::recursive_mutex contextLock;
    void initialize()
    {
        const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
        require(SUCCEEDED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, &level, 1,
            D3D11_SDK_VERSION, device.GetAddressOf(), nullptr, context.GetAddressOf())), "D3D11 hardware unavailable");
    }
    void acquireContext() override { contextLock.lock(); }
    void releaseContext() override { contextLock.unlock(); }
    ID3D11Device* getDevice() const override { return device.Get(); }
    ID3D11DeviceContext* getContext() const override { return context.Get(); }
    bool synchronizeResources() const override { return false; }
};
#endif

const float steps[] = {1.0f/60, 1.0f/144, 1.0f/30, 1.0f/96};

std::vector<Frame> runScene(Factory& factory, const std::string& path, bool record)
{
    Scene scene(factory);
    // Start capturing a live solver with nonzero velocity and iteration history.
    scene.simulate(1.0f/72);
    scene.cloth->setTranslation(PxVec3(0.1f, 0, 0));
    scene.simulate(1.0f/50);
    std::vector<Frame> result;
    result.emplace_back(*scene.cloth);
    std::unique_ptr<SceneCapture> capture;
    if (record)
    {
        capture.reset(startSceneCapture(*scene.solver, path.c_str()));
        require(capture.get() != nullptr, "could not start capture");
    }
    for (unsigned i = 0; i < sizeof(steps)/sizeof(*steps); ++i)
    {
        if (i == 0)
        {
            scene.cloth->setWindVelocity(PxVec3(0.1f, 0.2f, 3));
            const PxVec4 spheres[] = {{1, 1, -0.1f, 0.3f}, {0, 1, -0.1f, 0.2f}};
            const uint32_t capsule[] = {0, 1};
            scene.cloth->setSpheres(range(spheres), 0, 0);
            scene.cloth->setCapsules(range(capsule), 0, 0);
            auto acceleration = scene.cloth->getParticleAccelerations();
            std::fill(acceleration.begin(), acceleration.end(), PxVec4(0, 2, 1, 0));
        }
        if (i == 1)
        {
            const PxVec4 target[] = {{1.1f, 1.1f, 0.2f, 0.4f}};
            scene.cloth->setSpheres(range(target), 0, 1);
            scene.cloth->getParticleAccelerations()[2] = PxVec4(2, 0, 5, 0);
            scene.cloth->getPreviousParticles()[1].x += 0.125f;
        }
        if (i == 2)
        {
            scene.cloth->setCapsules({}, 0, 1);
            scene.cloth->setSpheres({}, 0, scene.cloth->getNumSpheres());
            scene.cloth->clearParticleAccelerations();
            scene.cloth->setWindVelocity(PxVec3(-2, 1, 0.5f));
        }
        scene.simulate(steps[i]);
        result.emplace_back(*scene.cloth);
    }
    if (capture)
    {
        require(capture->getFrameCount() == sizeof(steps)/sizeof(*steps), "wrong capture frame count");
        require(capture->stop(), "could not finish capture");
    }
    // An ordinary step after stop must not appear in the recording.
    scene.simulate(0.1f);
    return result;
}

void checkWindOperation(const SceneReplay& replay, const PxVec3& expected)
{
    for (uint32_t i = 0; i < replay.getOperationCount(); ++i)
    {
        SceneOperation op;
        require(replay.getOperation(i, op), "unreadable operation");
        if (std::strcmp(op.name, "setWindVelocity") != 0)
            continue;
        require(op.argumentBytes == sizeof(uint32_t) + sizeof(expected), "wrong wind argument size");
        const char* bytes = static_cast<const char*>(op.arguments);
        uint32_t length;
        PxVec3 value;
        std::memcpy(&length, bytes, sizeof(length));
        std::memcpy(&value, bytes + sizeof(length), sizeof(value));
        require(length == sizeof(expected) && value == expected, "wrong wind argument");
        return;
    }
    require(false, "missing wind operation");
}

void checkDivergence(Factory& factory, const std::string& path, const std::vector<Frame>& baseline, ReplayMode mode)
{
    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay.get() != nullptr, "could not reopen recording for divergence test");
    Cloth& cloth = *replay->getSolver().getClothList()[0];
    cloth.getCurrentParticles()[3].z += 12;
    const auto status = replay->step(mode);
    require(replay->getMismatchClothId() == replay->getClothId(cloth) &&
            replay->getMismatchParticle() < cloth.getNumParticles(), "missing divergent particle");
    if (mode == ReplayMode::Verify)
    {
        require(status == ReplayStatus::Mismatch && replay->getFrameIndex() == 0, "unreported divergence");
        require(replay->getStats().simulatedTime == 0 && replay->getStats().particleSteps == 0,
                "an unverified frame contributed to replay totals");
        return;
    }
    require(status == ReplayStatus::Corrected && replay->getFrameIndex() == 1, "missing correction");
    const auto corrected = replay->getStats();
    require(corrected.frameCount == 1 && corrected.peakClothCount == 1 && corrected.particleSteps == 4 &&
            corrected.simulatedTime == double(steps[0]) && corrected.operationCount == replay->getOperationCount(),
            "incorrect totals for corrected frame");
    baseline[1].compare(Frame(cloth));
    require(replay->step() == ReplayStatus::Frame, "correction did not restore subsequent simulation");
    baseline[2].compare(Frame(cloth));
}

void checkAccelerationOperation(const SceneReplay& replay, size_t frame)
{
    for (uint32_t i = 0; i < replay.getOperationCount(); ++i)
    {
        SceneOperation op;
        require(replay.getOperation(i, op), "unreadable buffer write");
        if (std::strcmp(op.name, "buffer.mParticleAccelerations") != 0)
            continue;
        const uint32_t size = frame == 3 ? 0 : 4 * sizeof(PxVec4);
        require(op.argumentBytes == sizeof(size) + size, "wrong acceleration payload size");
        const char* bytes = static_cast<const char*>(op.arguments);
        uint32_t length;
        std::memcpy(&length, bytes, sizeof(length));
        require(length == size, "invalid acceleration block");
        for (size_t j = 0; j < size / sizeof(PxVec4); ++j)
        {
            PxVec4 value;
            std::memcpy(&value, bytes + sizeof(length) + sizeof(value) * j, sizeof(value));
            const auto expected = frame == 2 && j == 2 ? PxVec4(2, 0, 5, 0) : PxVec4(0, 2, 1, 0);
            require(value == expected, "wrong acceleration buffer contents");
        }
        return;
    }
    require(false, "missing acceleration buffer write");
}

void roundTrip(Factory& factory, const std::string& path)
{
    auto baseline = runScene(factory, path, false);
    require(!std::ifstream(path.c_str()).good(), "unexpected capture before enabling");
    auto captured = runScene(factory, path, true);
    for (size_t i = 0; i < baseline.size(); ++i)
        baseline[i].compare(captured[i]);
    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay.get() != nullptr, "could not open recording");
    require(replay->getFrameIndex() == 0, "wrong initial frame index");
    require(replay->getSolver().getNumCloths() == 1, "missing cloth in initial scene");
    baseline.front().compare(Frame(*replay->getSolver().getClothList()[0]));
    for (size_t i = 1; i < baseline.size(); ++i)
    {
        require(replay->step() == ReplayStatus::Frame, "replay did not reproduce frame");
        require(replay->getFrameIndex() == i && replay->getLastDt() == steps[i - 1], "wrong recorded timestep");
        baseline[i].compare(Frame(*replay->getSolver().getClothList()[0]));
        if (i == 1 || i == 3)
            checkWindOperation(*replay, baseline[i].wind);
        if (i <= 3)
            checkAccelerationOperation(*replay, i);
    }
    require(replay->step() == ReplayStatus::End, "missing end-of-recording");
    replay.reset();
    checkDivergence(factory, path, baseline, ReplayMode::Verify);
    checkDivergence(factory, path, baseline, ReplayMode::RecordedResults);
}

void rejectTruncation(Factory& factory, const std::string& path)
{
    std::ifstream input(path.c_str(), std::ios::binary);
    std::vector<char> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    require(bytes.size() > 1, "empty recording");
    const std::string partial = path + ".partial";
    {
        std::ofstream out(partial.c_str(), std::ios::binary);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size() - 1));
        require(out.good(), "could not create truncated sample");
    }
    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, partial.c_str()));
    if (replay)
    {
        ReplayStatus status = ReplayStatus::Frame;
        for (size_t i = 0; i <= sizeof(steps)/sizeof(*steps) && status == ReplayStatus::Frame; ++i)
            status = replay->step();
        require(status == ReplayStatus::Invalid, "truncated sample reported normal completion");
    }
    replay.reset();
    std::remove(partial.c_str());
}

int filterCalls = 0;
bool collisionAllowed = false;

bool decideCollision(void* a, void* b)
{
    ++filterCalls;
    return a != b && collisionAllowed;
}

void checkMembershipAndFilter(Factory& factory, const std::string& path)
{
    Scene scene(factory);
    scene.simulate(steps[0]);
    const PxVec4 secondParticles[] = {{0, 0, 0.03f, 0}, {1, 0, 0.03f, 1},
                                      {0, 1, 0.03f, 1}, {1, 1, 0.03f, 1}};
    std::unique_ptr<Cloth> other(factory.createCloth(range(secondParticles), *scene.fabric));
    other->setSolverFrequency(170);
    scene.cloth->setUserData(scene.cloth);
    other->setUserData(other.get());
    scene.solver->setInterCollisionDistance(0.2f);
    scene.solver->setInterCollisionNbIterations(1);
    scene.solver->setInterCollisionFilter(decideCollision);
    scene.solver->removeCloth(scene.cloth);
    std::unique_ptr<SceneCapture> capture(startSceneCapture(*scene.solver, path.c_str()));
    require(capture.get() != nullptr, "could not start capture on an empty solver");
    require(!scene.solver->beginSimulation(1.0f), "empty solver began simulation");
    require(capture->getStats().frameCount == 0, "empty solver counted a simulation step");
    scene.solver->addCloth(scene.cloth);
    scene.solver->addCloth(other.get());
    std::vector<Frame> original, second;
    for (int i = 0; i < 2; ++i)
    {
        collisionAllowed = i != 0;
        const int before = filterCalls;
        scene.simulate(steps[i]);
        require(filterCalls > before, "fixture did not invoke the inter-cloth filter");
        original.emplace_back(*scene.cloth);
        second.emplace_back(*other);
    }
    scene.solver->removeCloth(other.get());
    other.reset();
    scene.simulate(steps[2]);
    original.emplace_back(*scene.cloth);
    require(capture->stop(), "could not finish multi-cloth capture");
    const SceneCaptureStats totals = capture->getStats();
    const double duration = double(steps[0]) + steps[1] + steps[2];
    require(totals.frameCount == 3 && totals.peakClothCount == 2 &&
            totals.particleSteps == 4 * (2 + 2 + 1) && totals.simulatedTime == duration &&
            totals.operationCount >= 3, "incorrect capture totals");
    capture.reset();
    const int recordedCalls = filterCalls;

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay.get() != nullptr, "could not open multi-cloth recording");
    require(replay->getSolver().getNumCloths() == 0, "replay did not start empty");
    uint64_t operations = 0;
    for (size_t i = 0; i < original.size(); ++i)
    {
        const ReplayStatus status = replay->step();
        if (status != ReplayStatus::Frame)
        {
            std::fprintf(stderr, "step %zu, status %d, cloth %u particle %u\n", i + 1,
                         int(status), replay->getMismatchClothId(), replay->getMismatchParticle());
            require(false, "multi-cloth replay diverged");
        }
        Solver& solver = replay->getSolver();
        operations += replay->getOperationCount();
        require(solver.getNumCloths() == (i < second.size() ? 2 : 1), "replayed membership differs");
        original[i].compare(Frame(*solver.getClothList()[0]));
        Cloth* first = solver.getClothList()[0];
        require(first->getUserData() == (i ? static_cast<void*>(&original) : nullptr),
                "inter-cloth replay overwrote application user data");
        first->setUserData(&original);
        if (i < second.size())
        {
            second[i].compare(Frame(*solver.getClothList()[1]));
            require(&solver.getClothList()[0]->getFabric() == &solver.getClothList()[1]->getFabric(), "lost shared fabric");
        }
    }
    require(replay->step() == ReplayStatus::End, "wrong end of multi-cloth recording");
    const auto replayTotals = replay->getStats();
    require(replayTotals.frameCount == totals.frameCount && replayTotals.peakClothCount == totals.peakClothCount &&
            replayTotals.particleSteps == totals.particleSteps && replayTotals.simulatedTime == duration &&
            totals.operationCount == operations && replayTotals.operationCount == operations,
            "replay totals disagree with recorded frames");
    require(filterCalls == recordedCalls, "replay invoked the original application filter");
}
}

int main(int argc, char** argv)
{
    Allocator allocator;
    AssertHandler handler;
    InitializeNvCloth(&allocator, nullptr, &handler, nullptr);
    const auto nonce = std::chrono::high_resolution_clock::now().time_since_epoch().count();
    const std::string path = "scene-capture-test-" + std::to_string(nonce) + ".bin";
    try
    {
#ifdef TEST_DX11
        HardwareContext dx;
#endif
        std::unique_ptr<Factory, decltype(&NvClothDestroyFactory)> factory(nullptr, NvClothDestroyFactory);
#ifdef TEST_DX11
        if (argc >= 2 && std::strcmp(argv[1], "dx11") == 0)
        {
            dx.initialize();
            factory.reset(NvClothCreateFactoryDX11(&dx));
        }
        else
#endif
        {
            require(argc == 1 || std::strcmp(argv[1], "cpu") == 0, "unknown test backend");
            factory.reset(NvClothCreateFactoryCPU());
        }
        require(factory.get() != nullptr, "could not create test factory");
#ifdef TEST_CAPTURE_DISABLED
        Scene scene(*factory);
        scene.simulate(steps[0]);
        require(startSceneCapture(*scene.solver, path.c_str()) == nullptr, "disabled build created a recording");
        require(openSceneReplay(*factory, path.c_str()) == nullptr, "disabled build opened a replay");
        require(!std::ifstream(path.c_str()).good(), "disabled build created a file");
        scene.simulate(steps[1]);
#else
#ifdef TEST_SAMPLE_BASE
        if (argc >= 3 && std::strcmp(argv[2], "sample") == 0)
        {
            require(argc == 4, "expected sample display name");
            runSampleBaseScene(*factory, path, argv[3]);
            return 0;
        }
        if (argc == 3 && std::strcmp(argv[2], "sample-list") == 0)
        {
            listSampleBaseScenes();
            return 0;
        }
#endif
        require(argc <= 3, "expected [cpu|dx11] [scenario]");
        const std::string scenario = argc == 3 ? argv[2] : "core";
        if (scenario == "core")
        {
            roundTrip(*factory, path);
            rejectTruncation(*factory, path);
            checkMembershipAndFilter(*factory, path);
        }
        else
        {
            struct Scenario
            {
                const char* name;
                void (*run)(Factory&, const std::string&);
            };
            const Scenario scenarios[] = {
                {"teleport", checkTeleport}, {"constraint_interpolation", checkConstraintInterpolation},
                {"moving_collision", checkMovingCollision}, {"shared_fabric", checkSharedFabric},
                {"scene_isolation", checkSceneIsolation}, {"solver_transfer", checkSolverTransfer},
                {"hanging_panel", checkHangingPanel}, {"reversing_wind", checkReversingWind}
            };
            const auto found = std::find_if(std::begin(scenarios), std::end(scenarios),
                [&](const Scenario& entry) { return entry.name == scenario; });
            require(found != std::end(scenarios), "unknown capture scenario");
            found->run(*factory, path);
        }
#endif
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "%s (%s)\n", e.what(), path.c_str());
        return 1;
    }
    std::remove(path.c_str());
    return 0;
}
