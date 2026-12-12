#include "NvCloth/SceneCapture.h"
#if defined(NV_CLOTH_DISABLE_SCENE_CAPTURE)
namespace nv { namespace cloth {
NV_CLOTH_API(SceneCapture*) startSceneCapture(Solver&, const char*) { return NULL; }
NV_CLOTH_API(SceneReplay*) openSceneReplay(Factory&, const char*) { return NULL; }
}}
#else
#include "NvCloth/Solver.h"
#include "SceneCaptureBackend.h"
#include "SceneCaptureFile.h"
#include "SceneCaptureInternal.h"
#include "SwInterCollision.h"
#include <algorithm>
#include <cstring>
#include <memory>
#include <mutex>
#include <set>

namespace nv { namespace cloth { namespace capture {
std::atomic<unsigned> activeScenes(0);
namespace {
class Recording;
class Playback;
struct Registry
{
    std::mutex mutex;
    std::map<Solver*, Recording*> recordings;
    std::map<Solver*, Playback*> playbacks;
};
Registry& registry() { static Registry instance; return instance; }
typedef std::lock_guard<std::mutex> Lock;
FILE* openFile(const char* path, const char* mode)
{
#ifdef _MSC_VER
    FILE* f = NULL;
    return fopen_s(&f, path, mode) == 0 ? f : NULL;
#else
    return fopen(path, mode);
#endif
}

template<class T> T* lookup(const std::map<Solver*, T*>& items, Solver& s)
{
    auto i = items.find(&s);
    return i == items.end() ? NULL : i->second;
}
Fields changes(const Fields& now, const Fields& before)
{
    Fields delta;
    for (const auto& it : now)
    {
        auto old = before.find(it.first);
        if (old == before.end() || old->second != it.second) delta.insert(it);
    }
    return delta;
}
bool appendArgument(Bytes& dest, const void* source, size_t size)
{
    if (size > UINT32_MAX - sizeof(uint32_t) || dest.size() > UINT32_MAX - sizeof(uint32_t) - size)
        return false;
    const uint32_t n = static_cast<uint32_t>(size);
    size_t start = dest.size();
    dest.resize(start + sizeof(n) + size);
    memcpy(dest.data() + start, &n, sizeof(n));
    if (size) memcpy(dest.data() + start + sizeof(n), source, size);
    return true;
}

void accumulate(SceneCaptureStats& stats, const Frame& f)
{
    ++stats.frameCount;
    stats.peakClothCount = (std::max)(stats.peakClothCount, static_cast<uint32_t>(f.members.size()));
    for (const Member& m : f.members) stats.particleSteps += m.particleCount;
    stats.operationCount += f.operations.size();
    stats.simulatedTime += f.dt;
}

class Recording : public SceneCapture
{
public:
    Solver* solver;
    FILE* file;
    std::string path;
    mutable std::mutex statsMutex;
    SceneCaptureStats stats;
    std::atomic<bool> good;
    bool inStep;
    Frame frame;
    uint32_t nextId;
    // These maps and pending operations are also accessed by hooks on other solver threads.
    std::map<const void*, uint32_t> ids;
    std::map<const Fabric*, uint32_t> fabricUsers;
    std::vector<Operation> pending;
    std::map<const Cloth*, size_t> frameSlots;
    std::map<uint32_t, Fields> clothBaseline, fabricBaseline;

    Recording(Solver& s, const char* p)
        : solver(&s), file(NULL), path(p), stats(), good(true), inStep(false), nextId(0) {}
    ~Recording() { stop(); }
    uint32_t getFrameCount() const { return getStats().frameCount; }
    SceneCaptureStats getStats() const { Lock lock(statsMutex); return stats; }
    void add(Cloth& c)
    {
        if (!ids.count(&c)) ids[&c] = ++nextId;
        Fabric& f = c.getFabric();
        if (!fabricUsers[&f]++) ids[&f] = ++nextId;
    }
    void remove(Cloth& c)
    {
        ids.erase(&c);
        Fabric& f = c.getFabric();
        if (--fabricUsers[&f] == 0) { ids.erase(&f); fabricUsers.erase(&f); }
    }
    void inputs(float dt, bool filter, bool initial)
    {
        frame = Frame();
        frameSlots.clear();
        frame.dt = dt;
        frame.hasFilter = filter ? 1u : 0u;
        frame.iterations = solver->getInterCollisionNbIterations();
        frame.stiffness = solver->getInterCollisionStiffness();
        frame.distance = solver->getInterCollisionDistance();
        {
            Lock lock(registry().mutex);
            frame.operations.swap(pending);
        }
        std::set<uint32_t> seen;
        std::map<uint32_t, Fields> nextFabrics;
        std::map<uint32_t, Fields> nextCloths;
        for (int i = 0; i < solver->getNumCloths(); ++i)
        {
            const Cloth& c = *solver->getClothList()[i];
            const Fabric& f = c.getFabric();
            Member m;
            m.id = ids.at(&c); m.fabric = ids.at(&f); m.particleCount = c.getNumParticles();
            frame.platform = static_cast<uint32_t>(c.getFactory().getPlatform());
            if (seen.insert(m.fabric).second)
            {
                Fields& fields = nextFabrics[m.fabric];
                good = snapshot(f, fields) && good;
                Fields diff = changes(fields, fabricBaseline[m.fabric]);
                if (!diff.empty()) frame.fabrics[m.fabric].swap(diff);
            }
            Fields& fields = nextCloths[m.id];
            good = snapshot(c, fields) && good;
            m.inputs = changes(fields, clothBaseline[m.id]);
            // Raw writable ranges have no commit callback. Publish their effective contents at the step boundary.
            if (!initial && !clothBaseline[m.id].empty())
            {
                const char* buffers[] = {"mCurParticles", "mPrevParticles", "mParticleAccelerations",
                    "mMotionConstraints.mStart", "mMotionConstraints.mTarget",
                    "mSeparationConstraints.mStart", "mSeparationConstraints.mTarget"};
                for (const char* name : buffers)
                {
                    auto value = m.inputs.find(name);
                    if (value == m.inputs.end()) continue;
                    Operation op = {m.id, std::string("buffer.") + name, Bytes()};
                    good = appendArgument(op.arguments, value->second.data(), value->second.size()) && good;
                    frame.operations.push_back(std::move(op));
                }
            }
            frameSlots[&c] = frame.members.size();
            frame.members.push_back(std::move(m));
        }
        fabricBaseline.swap(nextFabrics);
        clothBaseline.swap(nextCloths);
    }
    void finishFrame()
    {
        for (size_t i = 0; i < frame.members.size(); ++i)
        {
            Member& m = frame.members[i];
            Fields& state = clothBaseline[m.id];
            state.clear();
            if (!snapshot(*solver->getClothList()[i], state)) { good = false; break; }
            m.current = state["mCurParticles"];
            m.previous = state["mPrevParticles"];
            const char* outputs[] = {"mParticleBoundsCenter", "mParticleBoundsHalfExtent",
                                     "mSleepPassCounter", "mSleepTestCounter"};
            for (const char* name : outputs) m.outputState[name] = state.at(name);
            good = good && m.current.size() == size_t(m.particleCount) * sizeof(physx::PxVec4)
                        && m.previous.size() == m.current.size();
        }
        if (good) good = writeRecord(file, Record::Simulation, frame);
        if (good) { Lock lock(statsMutex); accumulate(stats, frame); }
        frame = Frame();
        inStep = false;
    }
    bool stop()
    {
        if (!file) return good;
        if (inStep) good = false;
        if (solver && good)
        {
            inputs(0, false, false);
            good = good && writeRecord(file, Record::End, frame);
        }
        {
            Lock lock(registry().mutex);
            if (solver && registry().recordings.erase(solver)) --activeScenes;
            solver = NULL;
        }
        if (fclose(file)) good = false;
        file = NULL;
        return good;
    }
};

struct ReplayMember
{
    Playback* playback;
    uint32_t id;
    Cloth* cloth;
};
class Playback : public SceneReplay
{
public:
    FILE* file;
    Factory& factory;
    Solver* solver;
    Frame frame;
    SceneCaptureStats stats;
    uint32_t mismatchCloth, mismatchParticle;
    size_t decision;
    bool filterMatches;
    ReplayStatus status;
    float lastDt;
    std::map<uint32_t, Fabric*> fabrics;
    std::map<uint32_t, ReplayMember> members;
    std::map<const Cloth*, size_t> frameSlots;
    Playback(Factory& f, FILE* input)
        : file(input), factory(f), solver(f.createSolver()), stats(), mismatchCloth(0), mismatchParticle(UINT32_MAX),
          decision(0), filterMatches(true), status(ReplayStatus::Frame), lastDt(0) {}
    ~Playback()
    {
        if (solver)
        {
            while (solver->getNumCloths()) solver->removeCloth(solver->getClothList()[0]);
            delete solver;
        }
        for (auto& it : members) delete it.second.cloth;
        for (auto& it : fabrics) it.second->decRefCount();
        fclose(file);
    }
    uint32_t getFrameIndex() const { return stats.frameCount; }
    SceneCaptureStats getStats() const { return stats; }
    float getLastDt() const { return lastDt; }
    Solver& getSolver() const { return *solver; }
    uint32_t getClothId(const Cloth& c) const
    {
        for (const auto& it : members) if (it.second.cloth == &c) return it.first;
        return 0;
    }
    uint32_t getMismatchClothId() const { return mismatchCloth; }
    uint32_t getMismatchParticle() const { return mismatchParticle; }
    uint32_t getOperationCount() const { return static_cast<uint32_t>(frame.operations.size()); }
    bool getOperation(uint32_t i, SceneOperation& result) const
    {
        if (i >= frame.operations.size()) return false;
        const Operation& op = frame.operations[i];
        result.objectId = op.id; result.name = op.name.c_str();
        result.arguments = op.arguments.data(); result.argumentBytes = static_cast<uint32_t>(op.arguments.size());
        return true;
    }
    static bool filter(void* a, void* b)
    {
        if (!a || !b) return false;
        const ReplayMember& left = *static_cast<ReplayMember*>(a);
        const ReplayMember& right = *static_cast<ReplayMember*>(b);
        Playback& replay = *left.playback;
        if (replay.decision < replay.frame.decisions.size())
        {
            const PairDecision& d = replay.frame.decisions[replay.decision++];
            if (d.first == left.id && d.second == right.id) return d.allowed != 0;
        }
        replay.filterMatches = false;
        return false;
    }
    void order(SwInterCollisionData* items, uint32_t n)
    {
        // Supply identities to the replay callback on these temporary instances only.
        for (uint32_t i = 0; i < n; ++i)
        {
            auto slot = frameSlots.find(items[i].mCloth);
            items[i].mUserData = slot == frameSlots.end() ? NULL : &members.at(frame.members[slot->second].id);
        }
        if (n != frame.collisionOrder.size()) { filterMatches = false; return; }
        for (uint32_t i = 0; i < n; ++i)
        {
            const CollisionInstance& target = frame.collisionOrder[i];
            auto m = members.find(target.id);
            if (m == members.end()) { filterMatches = false; return; }
            uint32_t j = i;
            while (j < n && items[j].mCloth != m->second.cloth) ++j;
            if (j == n) { filterMatches = false; return; }
            if (i != j) std::swap(items[i], items[j]);
            items[i].mImpulseScale = target.impulse;
        }
    }
    bool apply()
    {
        frameSlots.clear();
        if (!frame.members.empty() && frame.platform != static_cast<uint32_t>(factory.getPlatform())) return false;
        std::set<uint32_t> wanted, usedFabrics;
        for (const Member& m : frame.members)
        {
            if (!m.id || !m.fabric || !m.particleCount || !wanted.insert(m.id).second) return false;
            usedFabrics.insert(m.fabric);
        }
        for (auto i = members.begin(); i != members.end(); )
        {
            if (wanted.count(i->first)) { ++i; continue; }
            solver->removeCloth(i->second.cloth);
            delete i->second.cloth;
            i = members.erase(i);
        }
        for (auto i = fabrics.begin(); i != fabrics.end(); )
        {
            if (usedFabrics.count(i->first)) { ++i; continue; }
            i->second->decRefCount();
            i = fabrics.erase(i);
        }
        std::set<uint32_t> updated;
        for (const Member& m : frame.members)
        {
            Fabric*& f = fabrics[m.fabric];
            auto fi = frame.fabrics.find(m.fabric);
            if (!f)
            {
                if (fi == frame.fabrics.end()) { fabrics.erase(m.fabric); return false; }
                f = createRecordedFabric(factory, m.particleCount, fi->second);
                if (!f) { fabrics.erase(m.fabric); return false; }
            }
            else if (!updated.count(m.fabric) && fi != frame.fabrics.end() && !restore(*f, fi->second)) return false;
            updated.insert(m.fabric);
            if (f->getNumParticles() != m.particleCount) return false;
            auto existing = members.find(m.id);
            if (existing == members.end())
            {
                auto cur = m.inputs.find("mCurParticles");
                if (cur == m.inputs.end() || cur->second.size() != size_t(m.particleCount) * sizeof(physx::PxVec4))
                    return false;
                std::vector<physx::PxVec4> particles(m.particleCount);
                memcpy(particles.data(), cur->second.data(), cur->second.size());
                Cloth* c = factory.createCloth({particles.data(), particles.data() + particles.size()}, *f);
                if (!c) return false;
                ReplayMember& entry = members[m.id];
                entry.playback = this; entry.id = m.id; entry.cloth = c;
                if (!restore(*c, m.inputs)) return false;
                solver->addCloth(c);
            }
            else if (&existing->second.cloth->getFabric() != f ||
                     (!m.inputs.empty() && !restore(*existing->second.cloth, m.inputs))) return false;
            frameSlots[members.at(m.id).cloth] = size_t(&m - frame.members.data());
        }
        solver->setInterCollisionDistance(frame.distance);
        solver->setInterCollisionStiffness(frame.stiffness);
        solver->setInterCollisionNbIterations(frame.iterations);
        solver->setInterCollisionFilter(frame.hasFilter ? &filter : NULL);
        return true;
    }
    bool verify(const Member& m, const Bytes& expected, Range<const physx::PxVec4> actual)
    {
        if (expected.size() != size_t(actual.size()) * sizeof(physx::PxVec4)) return false;
        for (uint32_t i = 0; i < actual.size(); ++i)
            if (memcmp(&actual[i], expected.data() + size_t(i) * sizeof(actual[i]), sizeof(actual[i])))
            { mismatchCloth = m.id; mismatchParticle = i; return false; }
        return true;
    }
    ReplayStatus step(ReplayMode mode)
    {
        if (status != ReplayStatus::Frame) return status;
        frame = Frame();
        Record kind = readRecord(file, frame);
        if ((kind != Record::Simulation && kind != Record::End) || !apply()) return status = ReplayStatus::Invalid;
        if (kind == Record::End)
            return status = (fgetc(file) == EOF && !ferror(file)) ? ReplayStatus::End : ReplayStatus::Invalid;
        lastDt = frame.dt;
        decision = 0; filterMatches = true;
        {
            Lock lock(registry().mutex);
            registry().playbacks[solver] = this;
            ++activeScenes;
        }
        bool began = solver->beginSimulation(frame.dt);
        if (began)
        {
            const int chunks = solver->getSimulationChunkCount();
            for (int i = 0; i < chunks; ++i) solver->simulateChunk(i);
            solver->endSimulation();
        }
        {
            Lock lock(registry().mutex);
            registry().playbacks.erase(solver);
            --activeScenes;
        }
        if (!began || solver->hasError()) return status = ReplayStatus::Invalid;
        bool matches = filterMatches && decision == frame.decisions.size();
        mismatchCloth = 0;
        mismatchParticle = UINT32_MAX;
        for (const Member& m : frame.members)
        {
            const Cloth& c = *members.at(m.id).cloth;
            const size_t bytes = size_t(c.getNumParticles()) * sizeof(physx::PxVec4);
            if (m.current.size() != bytes || m.previous.size() != bytes) return status = ReplayStatus::Invalid;
            if (!verify(m, m.current, c.getCurrentParticles()) || !verify(m, m.previous, c.getPreviousParticles()))
            { matches = false; break; }
        }
        if (!matches)
        {
            if (mode == ReplayMode::Verify) return status = ReplayStatus::Mismatch;
            for (Member& m : frame.members)
            {
                m.outputState["mCurParticles"].swap(m.current);
                m.outputState["mPrevParticles"].swap(m.previous);
                if (!restore(*members.at(m.id).cloth, m.outputState)) return status = ReplayStatus::Invalid;
            }
            accumulate(stats, frame);
            return ReplayStatus::Corrected;
        }
        accumulate(stats, frame);
        return ReplayStatus::Frame;
    }
};

Recording* recordingFor(Solver& solver)
{
    Lock lock(registry().mutex);
    return lookup(registry().recordings, solver);
}
} // namespace

void captureOperation(const void* owner, const char* name, const Argument* args, size_t n)
{
    Lock lock(registry().mutex);
    for (auto& entry : registry().recordings)
    {
        Recording& r = *entry.second;
        if (!r.good) continue;
        auto id = r.ids.find(owner);
        if (owner != entry.first && id == r.ids.end()) continue;
        Operation op = {owner == entry.first ? 0u : id->second, name, Bytes()};
        for (size_t i = 0; i < n; ++i)
            if (!appendArgument(op.arguments, args[i].data, args[i].size)) { r.good = false; break; }
        r.pending.push_back(std::move(op));
    }
}
void captureMembers(Solver& s, bool add, Cloth* const* cloths, uint32_t count)
{
    Lock lock(registry().mutex);
    Recording* r = lookup(registry().recordings, s);
    if (!r || !r->good) return;
    for (uint32_t i = 0; i < count; ++i)
    {
        Cloth& c = *cloths[i];
        if (add) r->add(c);
        Operation op = {r->ids.at(&c), add ? "addCloth" : "removeCloth", Bytes()};
        r->pending.push_back(std::move(op));
        if (!add) r->remove(c);
    }
}
void captureBegin(Solver& s, float dt, bool hasFilter)
{
    Recording* r = recordingFor(s);
    if (r && r->good) { r->inStep = true; r->inputs(dt, hasFilter, false); }
}
void captureEnd(Solver& s)
{
    Recording* r = recordingFor(s);
    if (r && r->inStep) r->finishFrame();
}
void captureFilter(Solver& s, const Cloth& a, const Cloth& b, bool allowed)
{
    Recording* r = recordingFor(s);
    if (r && r->inStep)
    {
        PairDecision d = {r->ids.at(&a), r->ids.at(&b), allowed ? 1u : 0u};
        r->frame.decisions.push_back(d);
    }
}
float captureTetherScale(Solver& solver, const Cloth& cloth, float value)
{
    Lock lock(registry().mutex);
    Recording* r = lookup(registry().recordings, solver);
    if (r && r->inStep)
    {
        r->frame.members[r->frameSlots.at(&cloth)].tetherScale = value;
    }
    Playback* p = lookup(registry().playbacks, solver);
    if (p)
    {
        return p->frame.members[p->frameSlots.at(&cloth)].tetherScale;
    }
    return value;
}
void captureInterCollisionOrder(Solver& s, SwInterCollisionData* instances, uint32_t count)
{
    Lock lock(registry().mutex);
    Recording* r = lookup(registry().recordings, s);
    if (r && r->inStep)
    {
        for (uint32_t i = 0; i < count; ++i)
        {
            CollisionInstance item = {r->ids.at(instances[i].mCloth), instances[i].mImpulseScale};
            r->frame.collisionOrder.push_back(item);
        }
    }
    Playback* p = lookup(registry().playbacks, s);
    if (p) p->order(instances, count);
}
void captureSolverDestroyed(Solver& s)
{
    Recording* r = recordingFor(s);
    if (r) r->stop();
}
} // namespace capture

NV_CLOTH_API(SceneCapture*) startSceneCapture(Solver& solver, const char* path)
{
    using namespace capture;
    if (!path || !*path) return NULL;
    std::unique_ptr<Recording> rec(new Recording(solver, path));
    {
        Lock lock(registry().mutex);
        if (registry().recordings.count(&solver) || registry().playbacks.count(&solver)) return NULL;
        for (const auto& it : registry().recordings) if (it.second->path == path) return NULL;
        rec->file = openFile(path, "wb");
        if (!rec->file) return NULL;
        registry().recordings[&solver] = rec.get();
        for (int i = 0; i < solver.getNumCloths(); ++i) rec->add(*solver.getClothList()[i]);
        ++activeScenes;
    }
    rec->inputs(0, false, true);
    rec->good = rec->good && writeHeader(rec->file) && writeRecord(rec->file, Record::Initial, rec->frame);
    if (!rec->good) return NULL;
    rec->frame = Frame();
    return rec.release();
}

NV_CLOTH_API(SceneReplay*) openSceneReplay(Factory& factory, const char* path)
{
    using namespace capture;
    FILE* file = path ? openFile(path, "rb") : NULL;
    if (!file) return NULL;
    if (!readHeader(file)) { fclose(file); return NULL; }
    std::unique_ptr<Playback> p(new Playback(factory, file));
    if (!p->solver || readRecord(file, p->frame) != Record::Initial || !p->apply()) return NULL;
    return p.release();
}
}}
#endif
