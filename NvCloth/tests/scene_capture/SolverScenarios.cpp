#include "SceneCaptureTestSupport.h"

#include <cstdio>
#include <cstring>

namespace capture_test
{
namespace
{
Cloth& onlyCloth(const SceneReplay& replay)
{
    Solver& solver = replay.getSolver();
    require(solver.getNumCloths() == 1, "wrong number of cloths in replayed solver");
    return *solver.getClothList()[0];
}

// All operations selected by these tests target cloths, whose IDs are nonzero.
uint32_t operationCloth(const SceneReplay& replay, const char* name)
{
    uint32_t found = 0;
    for (uint32_t i = 0; i < replay.getOperationCount(); ++i)
    {
        SceneOperation op;
        require(replay.getOperation(i, op), "could not inspect operation");
        if (std::strcmp(op.name, name) == 0)
        {
            require(!found && op.objectId != 0, "unexpected duplicate or unattributed cloth operation");
            found = op.objectId;
        }
    }
    return found;
}

struct VisitSolver
{
    Scene& home;
    Solver& destination;
    VisitSolver(Scene& scene, Solver& guest) : home(scene), destination(guest)
    {
        home.solver->removeCloth(home.cloth);
        destination.addCloth(home.cloth);
    }
    ~VisitSolver()
    {
        destination.removeCloth(home.cloth);
        home.solver->addCloth(home.cloth);
    }
};
}

void checkSceneIsolation(Factory& factory, const std::string& path)
{
    Scene first(factory), second(factory);
    const std::string secondPath = path + ".second";
    const float firstDt[] = {1.f/72, 1.f/31}, secondDt[] = {1.f/140, 1.f/90, 1.f/47};
    const PxVec3 gravity[] = {{0, 2, -3}, {0, 4, -5}, {1, 3, -2}};
    std::unique_ptr<SceneCapture> a(startSceneCapture(*first.solver, path.c_str()));
    std::unique_ptr<SceneCapture> b(startSceneCapture(*second.solver, secondPath.c_str()));
    require(a && b, "could not record two solvers at once");

    std::vector<Frame> expectedA, expectedB;
    for (int i = 0; i < 3; ++i)
    {
        first.cloth->setWindVelocity(PxVec3(0, 0, float(i + 1)));
        second.cloth->setGravity(gravity[i]);
        second.simulate(secondDt[i]);
        expectedB.emplace_back(*second.cloth);
        if (i < 2)
        {
            first.simulate(firstDt[i]);
            expectedA.emplace_back(*first.cloth);
            if (i == 1) require(a->stop(), "could not stop first capture independently");
        }
        else
            first.simulate(0.05f); // This live step occurs after the first capture ended.
    }
    require(b->stop(), "could not finish second capture");
    require(a->getFrameCount() == 2 && a->getStats().particleSteps == 8 &&
            b->getFrameCount() == 3 && b->getStats().particleSteps == 12, "solver capture totals leaked between files");
    require(expectedA[0].current != expectedB[0].current, "solver trajectories did not separate");

    std::unique_ptr<SceneReplay> replayA(openSceneReplay(factory, path.c_str()));
    std::unique_ptr<SceneReplay> replayB(openSceneReplay(factory, secondPath.c_str()));
    require(replayA && replayB, "could not open independent scene files");
    for (int i = 0; i < 3; ++i)
    {
        if (i < 2)
        {
            verifyStep(*replayA, firstDt[i]);
            Cloth& c = onlyCloth(*replayA);
            expectedA[i].compare(Frame(c));
            require(operationCloth(*replayA, "setWindVelocity") == replayA->getClothId(c) &&
                    !operationCloth(*replayA, "setGravity"), "first timeline contains the wrong scene operations");
        }
        verifyStep(*replayB, secondDt[i]);
        Cloth& c = onlyCloth(*replayB);
        expectedB[i].compare(Frame(c));
        require(c.getGravity() == gravity[i] && operationCloth(*replayB, "setGravity") == replayB->getClothId(c) &&
                !operationCloth(*replayB, "setWindVelocity"), "second timeline contains the wrong scene inputs");
    }
    require(replayA->step() == ReplayStatus::End && replayB->step() == ReplayStatus::End, "unexpected extra solver step");
    require(replayA->getStats().simulatedTime == double(firstDt[0]) + firstDt[1] &&
            replayB->getStats().simulatedTime == double(secondDt[0]) + secondDt[1] + secondDt[2],
            "independent simulation clocks disagree");
    replayB.reset();
    std::remove(secondPath.c_str());
}

void checkSolverTransfer(Factory& factory, const std::string& path)
{
    Scene home(factory);
    std::unique_ptr<Solver> guest(factory.createSolver());
    require(guest.get() != nullptr, "could not create receiving solver");
    const std::string guestPath = path + ".guest";
    const float homeDt[] = {1.f/67, 1.f/43}, guestDt[] = {1.f/120, 1.f/80};
    home.cloth->getPreviousParticles()[1].z -= 0.02f;
    home.simulate(1.f/75);
    const Frame initial(*home.cloth);
    require(initial.current != initial.previous, "transfer fixture must start with velocity");
    std::unique_ptr<SceneCapture> a(startSceneCapture(*home.solver, path.c_str()));
    std::unique_ptr<SceneCapture> b(startSceneCapture(*guest, guestPath.c_str()));
    require(a && b, "could not start transfer capture");

    home.simulate(homeDt[0]);
    const Frame beforeTransfer(*home.cloth);
    std::vector<Frame> guestResults;
    {
        VisitSolver visit(home, *guest);
        home.cloth->setWindVelocity(PxVec3(0.3f, 0.1f, -0.8f));
        for (float dt : guestDt)
        {
            simulateStep(*guest, dt);
            guestResults.emplace_back(*home.cloth);
        }
    }
    require(guestResults.back().current != beforeTransfer.current, "guest did not advance the moving cloth");
    home.simulate(homeDt[1]);
    const Frame afterReturn(*home.cloth);
    require(a->stop() && b->stop(), "could not finalize transfer files");

    std::unique_ptr<SceneReplay> guestReplay(openSceneReplay(factory, guestPath.c_str()));
    require(guestReplay && guestReplay->getSolver().getNumCloths() == 0, "receiving solver should initially be empty");
    uint32_t guestId = 0;
    for (unsigned i = 0; i < guestResults.size(); ++i)
    {
        verifyStep(*guestReplay, guestDt[i]);
        Cloth& c = onlyCloth(*guestReplay);
        guestResults[i].compare(Frame(c));
        if (i == 0)
        {
            guestId = guestReplay->getClothId(c);
            require(guestId && operationCloth(*guestReplay, "addCloth") == guestId &&
                    operationCloth(*guestReplay, "setWindVelocity") == guestId, "receiving solver lost its first inputs");
        }
        else require(guestReplay->getClothId(c) == guestId, "cloth identity changed during its stay");
    }
    require(guestReplay->step() == ReplayStatus::End && guestReplay->getSolver().getNumCloths() == 0 &&
            operationCloth(*guestReplay, "removeCloth") == guestId, "receiving solver lost the final removal");
    guestReplay.reset();
    std::remove(guestPath.c_str());

    std::unique_ptr<SceneReplay> homeReplay(openSceneReplay(factory, path.c_str()));
    require(homeReplay.get() != nullptr, "could not open home solver after transfer");
    initial.compare(Frame(onlyCloth(*homeReplay)));
    const uint32_t oldId = homeReplay->getClothId(onlyCloth(*homeReplay));
    verifyStep(*homeReplay, homeDt[0]);
    beforeTransfer.compare(Frame(onlyCloth(*homeReplay)));
    verifyStep(*homeReplay, homeDt[1]);
    Cloth& returned = onlyCloth(*homeReplay);
    afterReturn.compare(Frame(returned));
    const uint32_t newId = homeReplay->getClothId(returned);
    require(oldId && newId && oldId != newId && operationCloth(*homeReplay, "removeCloth") == oldId &&
            operationCloth(*homeReplay, "addCloth") == newId && !operationCloth(*homeReplay, "setWindVelocity"),
            "home solver did not reconstruct the rejoined cloth with a fresh identity");
    require(homeReplay->step() == ReplayStatus::End && homeReplay->getStats().particleSteps == 8,
            "home solver counted simulation steps performed by the guest");
}
}
