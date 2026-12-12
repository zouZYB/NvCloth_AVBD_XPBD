#include "SceneCaptureTestSupport.h"

#include <foundation/PxQuat.h>
#include <cmath>
#include <cstring>
#include <initializer_list>

namespace capture_test
{
namespace
{
using physx::PxQuat;

void requireOperationOrder(const SceneReplay& replay, std::initializer_list<const char*> names)
{
    auto next = names.begin();
    for (uint32_t i = 0; i < replay.getOperationCount() && next != names.end(); ++i)
    {
        SceneOperation op;
        require(replay.getOperation(i, op), "missing operation");
        if (std::strcmp(op.name, *next) == 0)
            ++next;
    }
    require(next == names.end(), "operation missing or in the wrong order");
}

struct PoseFrame
{
    Frame particles;
    PxVec3 position;
    PxQuat rotation;
    float iterationDt;

    explicit PoseFrame(const Cloth& c)
        : particles(c), position(c.getTranslation()), rotation(c.getRotation()), iterationDt(c.getPreviousIterationDt()) {}

    void compare(const Cloth& c) const
    {
        particles.compare(Frame(c));
        require(c.getTranslation() == position && c.getRotation() == rotation, "replayed local frame differs");
        require(c.getPreviousIterationDt() == iterationDt, "replayed substep duration differs");
    }
};

struct ConstraintFrame : Frame
{
    std::vector<PxVec4> motion, separation;

    explicit ConstraintFrame(const Cloth& c)
        : Frame(c), motion(c.getNumMotionConstraints()), separation(c.getNumSeparationConstraints())
    {
        if (!motion.empty())
            c.getFactory().extractMotionConstraints(c, {motion.data(), motion.data() + motion.size()});
        if (!separation.empty())
            c.getFactory().extractSeparationConstraints(c, {separation.data(), separation.data() + separation.size()});
    }

    void compare(const Cloth& c) const
    {
        const ConstraintFrame actual(c);
        Frame::compare(actual);
        require(actual.motion == motion && actual.separation == separation,
                "replayed constraint arrays differ from recording");
    }
};

// Particle 1 follows a moving zero-radius motion sphere. A separate sphere
// around particle 2 displaces it out of the cloth's original plane.
void setConstraintTargets(Cloth& c, float pinHeight, float separationRadius)
{
    Range<PxVec4> motion = c.getMotionConstraints();
    Range<PxVec4> separation = c.getSeparationConstraints();
    for (uint32_t i = 0; i < c.getNumParticles(); ++i)
    {
        motion[i] = PxVec4(0, 0, 0, 10);
        separation[i] = PxVec4(0, 0, 0, 0);
    }
    motion[1] = PxVec4(1, 0, pinHeight, 0);
    separation[2] = PxVec4(0, 1, -0.1f, separationRadius);
}
}

void checkTeleport(Factory& factory, const std::string& path)
{
    Scene scene(factory);
    Cloth& c = *scene.cloth;
    c.setGravity(PxVec3(0));
    c.setLiftCoefficient(0);
    c.setDragCoefficient(0);
    c.setLinearInertia(PxVec3(0.75f));
    c.setAngularInertia(PxVec3(0.6f));
    const PxVec3 axis(0, 1, 0);
    scene.simulate(1.0f / 60);
    c.setTranslation(PxVec3(0.08f, 0, 0));
    c.setRotation(PxQuat(0.1f, axis));
    scene.simulate(1.0f / 75);
    const PoseFrame initial(c);
    require(initial.particles.current[3].z != 0.0f, "rotating local frame did not move a free particle");

    std::unique_ptr<SceneCapture> capture(startSceneCapture(*scene.solver, path.c_str()));
    require(capture != nullptr, "could not record moving character");
    const float dt[] = {1.0f/90, 1.0f/37, 1.0f/120, 1.0f/50};
    const PxVec3 landing(128, 3, -64);
    const PxVec3 offset(-40, 0, 8);
    const PxQuat landingRotation(0.8f, axis);
    std::vector<PoseFrame> frames;
    c.setTranslation(PxVec3(0.16f, 0, 0));
    c.setRotation(PxQuat(0.2f, axis));
    scene.simulate(dt[0]);
    frames.emplace_back(c);
    c.teleportToLocation(landing, landingRotation);
    c.ignoreVelocityDiscontinuity();
    scene.simulate(dt[1]);
    frames.emplace_back(c);
    require(c.getTranslation() == landing && c.getRotation() == landingRotation, "absolute teleport did not land");
    for (const auto& p : frames.back().particles.current)
        require(p.getXYZ().magnitude() < 8.0f, "world-space jump appeared in local particle positions");
    c.setTranslation(landing + PxVec3(0.2f, 0, 0));
    c.clearInertia();
    scene.simulate(dt[2]);
    frames.emplace_back(c);
    c.teleport(offset);
    scene.simulate(dt[3]);
    frames.emplace_back(c);
    require(c.getTranslation() == frames[2].position + offset, "relative teleport did not land");
    require(capture->stop(), "could not finish teleport recording");

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not open teleport recording");
    const Cloth& copy = *replay->getSolver().getClothList()[0];
    initial.compare(copy);
    for (size_t i = 0; i < frames.size(); ++i)
    {
        verifyStep(*replay, dt[i]);
        frames[i].compare(copy);
        if (i == 0) requireOperationOrder(*replay, {"setTranslation", "setRotation"});
        if (i == 1) requireOperationOrder(*replay, {"teleportToLocation", "ignoreVelocityDiscontinuity"});
        if (i == 2) requireOperationOrder(*replay, {"setTranslation", "clearInertia"});
        if (i == 3) requireOperationOrder(*replay, {"teleport"});
    }
    require(replay->step() == ReplayStatus::End, "unexpected step after teleport sequence");
}

void checkConstraintInterpolation(Factory& factory, const std::string& path)
{
    Scene scene(factory);
    Cloth& c = *scene.cloth;
    c.setGravity(PxVec3(0));
    c.setLiftCoefficient(0);
    c.setDragCoefficient(0);
    // Stiffness is converted per substep. Match the solver frequency so this
    // fixture tests a fully projected pin even on its shortest timestep.
    c.setStiffnessFrequency(c.getSolverFrequency());
    c.setMotionConstraintStiffness(1.0f);
    setConstraintTargets(c, -0.25f, 0);
    setConstraintTargets(c, 0, 0);
    scene.simulate(1.0f/30);
    // Six iterations interpolate -0.25 -> 0. The previous buffer retains
    // the fifth target, which distinguishes interpolation from an instant jump.
    require(std::fabs(Frame(c).previous[1].z + 0.25f / 6) < 0.001f,
            "the first pair of constraint writes did not retain both endpoints");
    // Enable capture between writing the next targets and consuming them.
    setConstraintTargets(c, 0.25f, 0.4f);
    const ConstraintFrame initial(c);
    std::unique_ptr<SceneCapture> capture(startSceneCapture(*scene.solver, path.c_str()));
    require(capture != nullptr, "could not record pending constraints");
    const float dt[] = {1.0f/30, 1.0f/40, 1.0f/60, 1.0f/90, 1.0f/90};
    std::vector<ConstraintFrame> frames;
    scene.simulate(dt[0]);
    frames.emplace_back(c);
    require(std::fabs(frames[0].current[1].z - 0.25f) < 0.001f && frames[0].current[1].w == 0,
            "motion constraint did not pin the free particle to its target");
    require(std::fabs(frames[0].previous[1].z - 0.25f * 5 / 6) < 0.001f,
            "updated motion constraint skipped interpolation");
    require(frames[0].current[2].z > 0.1f, "separation constraint did not displace the particle");
    setConstraintTargets(c, -0.125f, 0.2f);
    c.clearInterpolation();
    scene.simulate(dt[1]);
    frames.emplace_back(c);
    require(std::fabs(frames[1].current[1].z + 0.125f) < 0.001f, "snapped motion target was not applied");
    require(std::fabs(frames[1].previous[1].z + 0.125f) < 0.001f, "clearInterpolation retained an old endpoint");
    c.clearMotionConstraints();
    c.clearSeparationConstraints();
    scene.simulate(dt[2]);
    frames.emplace_back(c);
    require(frames[2].current[1].w > 0, "removing the constraint did not release its particle");
    scene.simulate(dt[3]);
    frames.emplace_back(c);
    for (size_t i = 2; i <= 3; ++i)
        require(frames[i].motion.empty() && frames[i].separation.empty() && frames[i].current[1].w > 0,
                "cleared constraints reappeared after simulation");
    setConstraintTargets(c, 0.5f, 0);
    scene.simulate(dt[4]);
    frames.emplace_back(c);
    require(std::fabs(frames[4].current[1].z - 0.5f) < 0.001f, "recreated motion target was not applied");
    require(capture->stop(), "could not finish constraint recording");

    std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, path.c_str()));
    require(replay != nullptr, "could not open constraint recording");
    const Cloth& copy = *replay->getSolver().getClothList()[0];
    initial.compare(copy);
    for (size_t i = 0; i < frames.size(); ++i)
    {
        verifyStep(*replay, dt[i]);
        frames[i].compare(copy);
        if (i == 1) requireOperationOrder(*replay, {"getMotionConstraints", "getSeparationConstraints", "clearInterpolation"});
        if (i == 2) requireOperationOrder(*replay, {"clearMotionConstraints", "clearSeparationConstraints"});
    }
    require(replay->step() == ReplayStatus::End, "unexpected step after constraint sequence");
}
}
