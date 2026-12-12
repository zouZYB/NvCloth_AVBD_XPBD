#include "SceneCaptureTestSupport.h"

#include <cmath>
#include <cstring>

namespace capture_test
{
namespace
{
void closeTo(float actual, float expected, const char* message)
{
    require(std::fabs(actual - expected) < 0.005f, message);
}

void releaseFabric(Fabric* fabric)
{
    fabric->decRefCount();
}

void checkBatchedTethers(Factory& factory)
{
    const uint32_t count = 5600; // Same particle count per Fabric as SampleBase's Wind Scene.
    const uint32_t phases[] = {0}, sets[] = {1}, edge[] = {0, 1};
    const float rest[] = {1};
    std::vector<uint32_t> actualAnchors(count);
    std::vector<float> actualLengths(count);
    for (uint32_t trial = 0; trial < 24; ++trial)
    {
        std::vector<uint32_t> anchors[3];
        std::vector<float> lengths[3];
        for (uint32_t j = 0; j < 3; ++j)
        {
            anchors[j].assign(count, 69 + 3 * trial + j);
            lengths[j].assign(count, float(1u << j));
        }
        // All three allocations grow the shared buffer before the first readback.
        std::vector<std::unique_ptr<Fabric, decltype(&releaseFabric)>> fabrics;
        for (uint32_t j = 0; j < 3; ++j)
        {
            fabrics.emplace_back(factory.createFabric(count, range(phases), range(sets), range(rest), {},
                range(edge), {anchors[j].data(), anchors[j].data() + count},
                {lengths[j].data(), lengths[j].data() + count}, {}), releaseFabric);
            require(fabrics.back() != nullptr, "could not create batched tether fabric");
        }
        for (uint32_t j = 0; j < 3; ++j)
        {
            factory.extractFabricData(*fabrics[j], {}, {}, {}, {}, {},
                {actualAnchors.data(), actualAnchors.data() + count}, {actualLengths.data(), actualLengths.data() + count}, {});
            if (actualAnchors != anchors[j] || actualLengths != lengths[j])
                throw std::runtime_error("batched tether readback differs for fabric " + std::to_string(j) +
                                         " in trial " + std::to_string(trial));
        }
    }
}

struct AttachedCloth
{
    Solver& solver;
    std::unique_ptr<Cloth> cloth;

    AttachedCloth(Factory& factory, Solver& s, Fabric& fabric, float y) : solver(s)
    {
        const PxVec4 particles[] = {{0, y, 0, 0}, {2, y, 0, 1}};
        cloth.reset(factory.createCloth(range(particles), fabric));
        require(cloth != nullptr, "could not create shared-fabric cloth");
        cloth->setGravity(PxVec3(0));
        cloth->setDamping(PxVec3(1));
        cloth->setSolverFrequency(60);
        cloth->setStiffnessFrequency(60);
        solver.addCloth(cloth.get());
    }

    ~AttachedCloth() { solver.removeCloth(cloth.get()); }
};

// The fixed particle identifies each instance even when a backend sorts solver members.
const Cloth& atAnchorY(const Solver& solver, float y)
{
    for (int i = 0; i < solver.getNumCloths(); ++i)
    {
        const Cloth& cloth = *solver.getClothList()[i];
        if (cloth.getCurrentParticles()[0].y == y)
            return cloth;
    }
    throw std::runtime_error("could not find shared-fabric cloth at its anchor");
}

uint32_t scaleOperation(const SceneReplay& replay, const char* name, float expected)
{
    for (uint32_t i = 0; i < replay.getOperationCount(); ++i)
    {
        SceneOperation op;
        require(replay.getOperation(i, op), "unreadable fabric operation");
        if (std::strcmp(op.name, name) != 0)
            continue;
        require(op.argumentBytes == sizeof(uint32_t) + sizeof(float), "wrong fabric scale argument size");
        const auto* data = static_cast<const unsigned char*>(op.arguments);
        uint32_t bytes;
        float scale;
        std::memcpy(&bytes, data, sizeof(bytes));
        std::memcpy(&scale, data + sizeof(bytes), sizeof(scale));
        require(bytes == sizeof(float) && scale == expected && op.objectId != 0, "wrong fabric scale operation");
        return op.objectId;
    }
    throw std::runtime_error(std::string("missing fabric operation ") + name);
}
}

void checkMovingCollision(Factory& factory, const std::string& path)
{
    Scene scene(factory);
    Cloth& cloth = *scene.cloth;
    cloth.setGravity(PxVec3(0));
    cloth.setDragCoefficient(0);
    cloth.setLiftCoefficient(0);
    cloth.setSolverFrequency(60);
    cloth.setPhaseConfig({});
    cloth.enableContinuousCollision(true);
    // One probe sits inside the capsule's swept cylinder, another lies beyond both ends.
    cloth.getCurrentParticles()[3] = PxVec4(1, 4, 0, 1);
    cloth.getPreviousParticles()[3] = PxVec4(1, 4, 0, 1);
    const PxVec4 start[] = {{-2, -2, 0, 1}, {-2, 2, 0, 1}};
    const PxVec4 end[] = {{2, -2, 0, 1}, {2, 2, 0, 1}};
    const uint32_t pair[] = {0, 1};
    cloth.setSpheres(range(start), 0, 0);
    cloth.setCapsules(range(pair), 0, 0);
    scene.simulate(1.0f / 60);

    // Capture after the target was written and before it becomes the new start.
    cloth.setSpheres(range(end), 0, 2);
    std::unique_ptr<SceneCapture> capture(startSceneCapture(*scene.solver, path.c_str()));
    require(capture != nullptr, "could not start swept-capsule capture");
    const float dt[] = {1.0f / 60, 1.0f / 90, 1.0f / 48};
    std::vector<Frame> expected;
    scene.simulate(dt[0]);
    expected.emplace_back(cloth);
    closeTo(expected[0].current[1].x, 3, "CCD missed the swept capsule body");
    closeTo(expected[0].current[3].x, 1, "swept capsule moved the exterior probe");
    cloth.setCapsules({}, 0, 1);
    cloth.setSpheres({}, 0, 2);
    scene.simulate(dt[1]);
    expected.emplace_back(cloth);
    require(expected.back().spheres.empty() && !expected.back().capsules, "capsule removal did not take effect");
    scene.simulate(dt[2]);
    expected.emplace_back(cloth);
    require(capture->stop(), "could not finish swept-capsule capture");

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not open swept-capsule replay");
    const Cloth& replayCloth = *replay->getSolver().getClothList()[0];
    require(replayCloth.isContinuousCollisionEnabled() && replayCloth.getNumCapsules() == 1,
            "initial replay is missing the CCD capsule");
    for (size_t i = 0; i < expected.size(); ++i)
    {
        verifyStep(*replay, dt[i]);
        expected[i].compare(Frame(replayCloth));
    }
    require(replay->step() == ReplayStatus::End, "unexpected extra capsule step");
}

void checkSharedFabric(Factory& factory, const std::string& path)
{
    if (factory.getPlatform() == Platform::DX11) checkBatchedTethers(factory);
    const uint32_t phases[] = {0}, sets[] = {1}, indices[] = {0, 1}, anchors[] = {0, 0};
    const float lengths[] = {2}, tetherLengths[] = {0, 2};
    std::unique_ptr<Fabric, decltype(&releaseFabric)> fabric(factory.createFabric(2, range(phases),
        range(sets), range(lengths), {}, range(indices), range(anchors), range(tetherLengths), {}), releaseFabric);
    std::unique_ptr<Solver> solver(factory.createSolver());
    require(fabric && solver, "could not create shared-fabric scene");
    AttachedCloth edge(factory, *solver, *fabric, 0);
    AttachedCloth tether(factory, *solver, *fabric, 4);
    const PhaseConfig phase[] = {PhaseConfig(0)};
    edge.cloth->setPhaseConfig(range(phase));
    edge.cloth->setTetherConstraintStiffness(0);
    tether.cloth->setPhaseConfig({});
    tether.cloth->setTetherConstraintStiffness(1);
    simulateStep(*solver, 1.0f / 60);

    // An already running GPU cloth may still use its cached scale until its data is refreshed.
    fabric->scaleTetherLengths(0.75f);
    std::unique_ptr<SceneCapture> capture(startSceneCapture(*solver, path.c_str()));
    require(capture != nullptr, "could not start shared-fabric capture");
    const float dt[] = {1.0f / 60, 1.0f / 72, 1.0f / 60};
    const float scales[] = {0.5f, 0.5f, 1.5f};
    std::vector<Frame> edgeFrames, tetherFrames;
    for (size_t i = 0; i < 3; ++i)
    {
        if (i == 1)
        {
            fabric->scaleTetherLengths(scales[i]);
            tether.cloth->setTetherConstraintScale(0.8f);
        }
        else
            fabric->scaleRestvalues(scales[i]);
        simulateStep(*solver, dt[i]);
        edgeFrames.emplace_back(*edge.cloth);
        tetherFrames.emplace_back(*tether.cloth);
    }
    closeTo(edgeFrames[0].current[1].x, 1, "rest length shrink did not affect constrained edge");
    closeTo(tetherFrames[1].current[1].x, 0.6f, "updated fabric and instance tether scales did not take effect");
    closeTo(edgeFrames[2].current[1].x, 1.5f, "rest length increase did not affect constrained edge");
    require(capture->stop(), "could not finish shared-fabric capture");

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not open shared-fabric replay");
    const Solver& played = replay->getSolver();
    require(played.getNumCloths() == 2, "wrong number of shared-fabric cloths");
    const Cloth& playedEdge = atAnchorY(played, 0);
    const Cloth& playedTether = atAnchorY(played, 4);
    require(&playedEdge.getFabric() == &playedTether.getFabric(), "replay duplicated the shared fabric");
    uint32_t fabricId = 0;
    for (size_t i = 0; i < edgeFrames.size(); ++i)
    {
        verifyStep(*replay, dt[i]);
        edgeFrames[i].compare(Frame(playedEdge));
        tetherFrames[i].compare(Frame(playedTether));
        uint32_t id = scaleOperation(*replay, i == 1 ? "scaleTetherLengths" : "scaleRestvalues", scales[i]);
        require(!fabricId || id == fabricId, "fabric scale events have inconsistent object IDs");
        fabricId = id;
    }
    require(replay->step() == ReplayStatus::End, "unexpected extra shared-fabric step");
}
}
