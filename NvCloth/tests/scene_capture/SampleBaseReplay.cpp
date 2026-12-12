#include "SampleBaseReplay.h"
#include "SampleBaseCases.h"
#include "SceneCaptureTestSupport.h"
#include "scene/Scene.h"

#include <algorithm>
#include <cstdio>
#include <set>

namespace capture_test
{
namespace
{
using Step = std::vector<Frame>;

struct Tethers
{
    std::vector<uint32_t> anchors;
    std::vector<float> lengths;

    explicit Tethers(const Fabric& fabric) : anchors(fabric.getNumTethers()), lengths(anchors.size())
    {
        if (!anchors.empty())
            fabric.getFactory().extractFabricData(fabric, {}, {}, {}, {}, {},
                {anchors.data(), anchors.data() + anchors.size()}, {lengths.data(), lengths.data() + lengths.size()}, {});
    }

    void compare(const Fabric& fabric) const
    {
        Tethers actual(fabric);
        require(anchors.size() == actual.anchors.size(), "wrong number of restored fabric tethers");
        for (size_t i = 0; i < anchors.size(); ++i)
            if (anchors[i] != actual.anchors[i] || lengths[i] != actual.lengths[i])
                throw std::runtime_error("wrong restored fabric tether at index " + std::to_string(i));
    }
};

struct Track
{
    std::string path;
    std::vector<Cloth*> cloths;
    std::vector<Tethers> tethers;
    std::vector<Step> states; // Entry zero is the live state at capture start.
    std::unique_ptr<SceneCapture> capture;
    SceneCaptureStats stats{};

    Track(Solver& s, std::string file) : path(std::move(file))
    {
        require(s.getNumCloths() > 0, "sample created an empty solver");
        cloths.assign(s.getClothList(), s.getClothList() + s.getNumCloths());
        for (const Cloth* c : cloths) tethers.emplace_back(c->getFabric());
        snapshot();
        capture.reset(startSceneCapture(s, path.c_str()));
        require(capture != nullptr, "could not start sample capture");
    }

    void snapshot()
    {
        states.emplace_back();
        for (const Cloth* cloth : cloths)
        {
            states.back().emplace_back(*cloth);
            const auto& frame = states.back().back();
            for (const PxVec4& p : frame.current) require(p.isFinite(), "non-finite live particle");
            for (const PxVec4& p : frame.previous) require(p.isFinite(), "non-finite live previous particle");
        }
    }
};

// Keep the correspondence for the whole replay. A solver may sort its members
// by simulation cost when they are added, so list indices need not correspond.
std::vector<Cloth*> matchInitialCloths(SceneReplay& replay, const Step& initial)
{
    Solver& s = replay.getSolver();
    require(size_t(s.getNumCloths()) == initial.size(), "wrong initial sample membership");
    std::vector<Cloth*> remaining(s.getClothList(), s.getClothList() + s.getNumCloths());
    std::vector<Cloth*> ordered;
    for (const Frame& expected : initial)
    {
        auto match = std::find_if(remaining.begin(), remaining.end(), [&](Cloth* c) {
            const Cloth& cloth = *c;
            auto cur = cloth.getCurrentParticles();
            auto prev = cloth.getPreviousParticles();
            const size_t bytes = expected.current.size() * sizeof(PxVec4);
            return cur.size() == expected.current.size() && prev.size() == expected.previous.size() &&
                std::memcmp(cur.begin(), expected.current.data(), bytes) == 0 &&
                std::memcmp(prev.begin(), expected.previous.data(), bytes) == 0;
        });
        require(match != remaining.end(), "sample initial particles do not match any replayed cloth");
        expected.compare(Frame(**match));
        ordered.push_back(*match);
        remaining.erase(match);
    }
    return ordered;
}

void compareStep(const Step& expected, const std::vector<Cloth*>& cloths)
{
    for (size_t i = 0; i < cloths.size(); ++i)
        expected[i].compare(Frame(*cloths[i]));
}

float positionError(const std::vector<PxVec4>& expected, const std::vector<PxVec4>& actual,
                    uint32_t step, uint32_t clothId, const char* buffer)
{
    require(actual.size() == expected.size(), "divergent particle count");
    float error = 0;
    for (size_t i = 0; i < actual.size(); ++i)
    {
        if (!actual[i].isFinite() || actual[i].w != expected[i].w)
        {
            const auto& a = actual[i];
            const auto& e = expected[i];
            char error[256];
            std::snprintf(error, sizeof(error), "step %u, cloth %u, %s particle %zu: expected (%g,%g,%g,%g), got (%g,%g,%g,%g)",
                step, clothId, buffer, i, e.x, e.y, e.z, e.w, a.x, a.y, a.z, a.w);
            throw std::runtime_error(error);
        }
        error = (std::max)(error, (expected[i].getXYZ() - actual[i].getXYZ()).magnitude());
    }
    return error;
}

float clothExtent(const std::vector<PxVec4>& particles)
{
    PxVec3 low = particles.front().getXYZ(), high = low;
    for (const PxVec4& p : particles)
    {
        low = low.minimum(p.getXYZ());
        high = high.maximum(p.getXYZ());
    }
    return (high - low).magnitude();
}

bool hasGpuAccumulation(const Cloth& c)
{
    return c.getFactory().getPlatform() == Platform::DX11 &&
        (c.getDragCoefficient() > 0 || c.getLiftCoefficient() > 0 ||
         (c.getSelfCollisionDistance() > 0 && c.getSelfCollisionStiffness() > 0));
}

void checkDivergence(const SceneReplay& replay, const std::vector<Cloth*>& cloths, uint32_t step)
{
    for (const Cloth* c : cloths)
        if (replay.getClothId(*c) == replay.getMismatchClothId() &&
            replay.getMismatchParticle() < c->getNumParticles() && hasGpuAccumulation(*c))
            return;
    throw std::runtime_error("unexpected strict divergence at step " + std::to_string(step + 1) +
        ", cloth " + std::to_string(replay.getMismatchClothId()) + ", particle " +
        std::to_string(replay.getMismatchParticle()));
}

void replayTrack(Factory& factory, const Track& track, const sample_cases::Case& config,
                 std::set<std::string>& operations)
{
    const uint32_t steps = track.stats.frameCount;
    uint32_t strict = 0, corrected = 0;
    float maxError = 0;
    bool sawMismatch = false;
    for (ReplayMode mode : {ReplayMode::Verify, ReplayMode::RecordedResults})
    {
        std::unique_ptr<SceneReplay> replay(openSceneReplay(factory, track.path.c_str()));
        require(replay != nullptr, "could not open sample recording");
        sample_cases::checkSetup(config, replay->getSolver());
        auto cloths = matchInitialCloths(*replay, track.states.front());
        if (mode == ReplayMode::RecordedResults)
            for (size_t j = 0; j < cloths.size(); ++j) track.tethers[j].compare(cloths[j]->getFabric());
        for (uint32_t i = 0; i < steps; ++i)
        {
            const ReplayStatus status = replay->step(mode);
            require(replay->getLastDt() == sample_cases::frameDt(i), "sample replay used the wrong dt");
            const Step& expected = track.states[i + 1];
            if (status == ReplayStatus::Mismatch && mode == ReplayMode::Verify)
            {
                require(replay->getFrameIndex() == i, "incorrect first divergent step");
                checkDivergence(*replay, cloths, i);
                for (size_t j = 0; j < cloths.size(); ++j)
                {
                    Frame actual(*cloths[j]);
                    if (!hasGpuAccumulation(*cloths[j]))
                        expected[j].compare(actual);
                    const uint32_t id = replay->getClothId(*cloths[j]);
                    float error = (std::max)(positionError(expected[j].current, actual.current, i + 1, id, "current"),
                                             positionError(expected[j].previous, actual.previous, i + 1, id, "previous"));
                    // Compare a single step starting from the recorded particle state.
                    float limit = 0.001f * (std::max)(1.0f, clothExtent(expected[j].current));
                    if (error > limit)
                        throw std::runtime_error("sample resimulation changed shape at step " + std::to_string(i + 1) +
                                ", position error " + std::to_string(error) + ", limit " + std::to_string(limit));
                    maxError = (std::max)(maxError, error);
                }
                sawMismatch = true;
                // Verify stops on a mismatch. Reopen and play the known prefix to
                // examine the raw result of the next step, before any correction.
                replay.reset();
                replay.reset(openSceneReplay(factory, track.path.c_str()));
                require(replay != nullptr, "could not resume sample verification");
                cloths = matchInitialCloths(*replay, track.states.front());
                for (uint32_t k = 0; k <= i; ++k)
                {
                    const auto prefix = replay->step(ReplayMode::RecordedResults);
                    require(prefix == ReplayStatus::Frame || prefix == ReplayStatus::Corrected, "could not restore sample prefix");
                }
                compareStep(expected, cloths);
                continue;
            }
            if (status == ReplayStatus::Corrected && mode == ReplayMode::RecordedResults)
            {
                checkDivergence(*replay, cloths, i);
                ++corrected;
            }
            else require(status == ReplayStatus::Frame, "sample replay did not produce a frame");
            require(replay->getFrameIndex() == i + 1, "wrong sample replay frame index");
            compareStep(expected, cloths);
            if (mode == ReplayMode::Verify)
            {
                if (!sawMismatch) ++strict;
            }
            else
            {
                std::set<uint32_t> windTargets;
                for (uint32_t op = 0; op < replay->getOperationCount(); ++op)
                {
                    SceneOperation operation;
                    require(replay->getOperation(op, operation), "missing sample operation");
                    operations.insert(operation.name);
                    if (std::strcmp(operation.name, "setWindVelocity") == 0)
                        windTargets.insert(operation.objectId);
                }
                if (!windTargets.empty() && std::strcmp(config.displayName, "Wind Scene") == 0)
                    require(windTargets.size() == cloths.size(), "wind update missed a sample cloth");
            }
        }
        require(replay->step(mode) == ReplayStatus::End, "missing sample recording end");
        auto totals = replay->getStats();
        require(totals.particleSteps == track.stats.particleSteps && totals.operationCount == track.stats.operationCount &&
                totals.simulatedTime == track.stats.simulatedTime && totals.peakClothCount == cloths.size(),
                "sample playback statistics differ");
    }
    std::printf("  %zu cloths, %llu particle-steps, strict prefix %u/%u, max single-step position error %.8g, corrected %u/%u\n",
        track.states.front().size(), static_cast<unsigned long long>(track.stats.particleSteps), strict, steps, maxError, corrected, steps);
}
}

void listSampleBaseScenes()
{
    for (int i = 0; i < ::Scene::GetSceneCount(); ++i)
        std::puts(::Scene::GetSceneName(i));
}

void runSampleBaseScene(Factory& factory, const std::string& path, const std::string& name)
{
    const auto& config = sample_cases::getCase(name);
    SceneController controller(factory);
    int index = 0;
    while (index < ::Scene::GetSceneCount() && name != ::Scene::GetSceneName(index)) ++index;
    require(index < ::Scene::GetSceneCount(), "sample scene missing from runtime registry");
    auto terminate = [](::Scene* s) { s->onTerminate(); delete s; };
    std::unique_ptr<::Scene, decltype(terminate)> scene(::Scene::CreateScene(index, &controller), terminate);
    scene->onInitialize();
    const auto& solvers = scene->getSolvers();
    require(solvers.size() == config.solverCount, "sample did not create the expected solvers");
    size_t clothCount = 0;
    for (const Solver* s : solvers)
    {
        sample_cases::checkSetup(config, *s);
        clothCount += s->getNumCloths();
    }
    require(clothCount == config.clothCount, "sample did not create the expected cloths");
    for (uint32_t i = 0; i < config.warmupSteps; ++i) scene->Animate(1.0f / 60);

    std::vector<Track> tracks;
    for (size_t i = 0; i < solvers.size(); ++i)
        tracks.emplace_back(*solvers[i], i == 0 ? path : path + "." + std::to_string(i));
    double recordedTime = 0;
    for (uint32_t i = 0; i < config.recordedSteps; ++i)
    {
        const float dt = sample_cases::frameDt(i);
        scene->Animate(dt);
        recordedTime += dt;
        for (auto& track : tracks)
        {
            require(track.capture->getFrameCount() == i + 1, "sample did not advance every solver once");
            track.snapshot();
        }
    }
    for (auto& track : tracks)
    {
        require(track.capture->stop(), "sample capture did not finish");
        track.stats = track.capture->getStats();
        uint64_t particles = 0;
        for (const Cloth* c : track.cloths) particles += c->getNumParticles();
        require(track.stats.particleSteps == particles * config.recordedSteps &&
                track.stats.simulatedTime == recordedTime, "wrong recorded sample statistics");
        track.capture.reset();
        track.cloths.clear();
    }
    scene.reset();
    std::printf("%s: %u warm-up steps, %u recorded steps\n", name.c_str(), config.warmupSteps, config.recordedSteps);
    std::set<std::string> operations;
    for (const auto& track : tracks)
    {
        try { replayTrack(factory, track, config, operations); }
        catch (const std::exception& e) { throw std::runtime_error(track.path + ": " + e.what()); }
    }
    if (config.requiredOperation)
        require(operations.count(config.requiredOperation) != 0, "sample did not exercise its expected operation");
    if (name == "Local/Global Scene")
        require(operations.count("buffer.mCurParticles") != 0, "missing global cloth attachment writes");
    if (name == "Teleport Scene")
        require(operations.count("ignoreVelocityDiscontinuity") != 0, "missing post-teleport velocity reset");
    for (const auto& track : tracks) std::remove(track.path.c_str());
}
}
