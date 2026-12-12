#include "TestSupport.h"

using namespace nvtest;
using nv::cloth::Cloth;
using nv::cloth::PhaseConfig;
using nv::cloth::Range;
using physx::PxVec4;

namespace
{
// The CPU kernels approximate reciprocal length and inverse mass with SIMD
// instructions. These absolute bounds are for the unit-scale fixtures below.
const double projectionTolerance = 1.5e-3;

void setSinglePhaseStiffness(Cloth& cloth, float stiffness)
{
    PhaseConfig phase(0);
    phase.mStiffness = stiffness;
    cloth.setPhaseConfig(Range<const PhaseConfig>(&phase, &phase + 1));
}
}

TEST_CASE(HardEdgeDistributesCorrectionByInverseMass)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(3, 0, 0, 1.0f / 3.0f)});
    world.step();

    const PxVec4 a = current(cloth, 0);
    const PxVec4 b = current(cloth, 1);
    near(a.x, 1.5, projectionTolerance, "lighter endpoint x");
    near(b.x, 2.5, projectionTolerance, "heavier endpoint x");
    near((b.getXYZ() - a.getXYZ()).magnitude(), 1, projectionTolerance, "edge length");
    near((a.x + 3.0 * b.x) / 4.0, 2.25, 2e-6, "center of mass x");
}

TEST_CASE(HardEdgePreservesFixedEndpoint)
{
    World world;
    // The vector from the anchor to the particle has unit direction (0, 0.6, -0.8).
    Cloth& cloth = world.addCloth({PxVec4(2, 1, 3, 0), PxVec4(2, 2.8f, 0.6f, 2)});
    world.step();

    const PxVec4 anchor = current(cloth, 0);
    near(anchor.x, 2, 0, "anchor x");
    near(anchor.y, 1, 0, "anchor y");
    near(anchor.z, 3, 0, "anchor z");
    const PxVec4 end = current(cloth, 1);
    near(end.x, 2, projectionTolerance, "free endpoint x");
    near(end.y, 1.6, projectionTolerance, "free endpoint y");
    near(end.z, 2.2, projectionTolerance, "free endpoint z");
}

TEST_CASE(CompressedHardEdgeExpands)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(0.5f, 0, 0, 1)});
    world.step();
    near(current(cloth, 0).x, -0.25, projectionTolerance, "first compressed endpoint x");
    near(current(cloth, 1).x,  0.75, projectionTolerance, "second compressed endpoint x");
}

TEST_CASE(ZeroStiffnessLeavesStretchedEdgeAlone)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(3, 0, 0, 1)});
    setSinglePhaseStiffness(cloth, 0);
    world.step();
    near(current(cloth, 0).x, 0, 0, "inactive first endpoint x");
    near(current(cloth, 1).x, 3, 0, "inactive second endpoint x");
}

TEST_CASE(LastPhaseSelectsItsMappedConstraintSet)
{
    FabricSpec spec;
    spec.phaseIndices = {1, 0};
    spec.sets = {1, 2};
    spec.indices = {0, 1, 2, 3};
    spec.restvalues = {1, 1};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 0), PxVec4(3, 0, 0, 1),
                                  PxVec4(0, 2, 0, 0), PxVec4(3, 2, 0, 1)}, spec);
    PhaseConfig phases[] = {PhaseConfig(0), PhaseConfig(1)};
    phases[0].mStiffness = 0;
    cloth.setPhaseConfig(Range<const PhaseConfig>(phases, phases + 2));
    world.step();
    near(current(cloth, 1).x, 1, projectionTolerance, "edge in set 0, active phase 1");
    near(current(cloth, 3).x, 3, 0, "edge in set 1, disabled phase 0");
}

TEST_CASE(PerEdgeStiffnessAcrossSimdBoundary)
{
    // Nine disjoint edges exercise both a full SIMD batch and a padded tail.
    // Cooked stiffness is log2(1 - k); 0, -1 and -2 encode k = 0, 1/2 and 3/4.
    const unsigned edgeCount = 9;
    const float logStiffness[] = {0, -1, -2};
    const double expectedX[] = {3, 2, 1.5};
    FabricSpec spec;
    spec.sets = {edgeCount};
    spec.restvalues.assign(edgeCount, 1);
    spec.indices.clear();
    std::vector<PxVec4> particles;
    for (unsigned i = 0; i < edgeCount; ++i)
    {
        const float y = static_cast<float>(i);
        particles.push_back(PxVec4(0, y, 0, 0));
        particles.push_back(PxVec4(3, y, 0, 1));
        spec.indices.push_back(2 * i);
        spec.indices.push_back(2 * i + 1);
        spec.stiffnessValues.push_back(logStiffness[i % 3]);
    }
    World world;
    Cloth& cloth = world.addCloth(particles, spec);
    world.step();
    for (unsigned i = 0; i < edgeCount; ++i)
    {
        const PxVec4 end = current(cloth, 2 * i + 1);
        near(end.x, expectedX[i % 3], projectionTolerance, "per-edge correction");
        near(end.y, static_cast<double>(i), 0, "per-edge transverse displacement");
    }
}

TEST_CASE(PbdPhaseStiffnessUsesReferenceFrequency)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 0), PxVec4(3, 0, 0, 1)});
    setSinglePhaseStiffness(cloth, 0.5f);
    cloth.setStiffnessFrequency(120);
    world.step(); // one solver step at 60 Hz, two 120 Hz stiffness intervals
    // A 50% reduction per reference interval leaves 2 * (1/2)^2 stretch.
    near(current(cloth, 1).x, 1.5, projectionTolerance, "endpoint after stiffness scaling");
}

TEST_CASE(AnchoredChainRelaxesToRestLengths)
{
    FabricSpec spec;
    spec.phaseIndices = {0, 1};
    spec.sets = {1, 2};
    spec.indices = {0, 1, 1, 2};
    spec.restvalues = {1, 1};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 0), PxVec4(2, 0, 0, 1),
                                  PxVec4(4, 0, 0, 1)}, spec);
    cloth.setDamping(physx::PxVec3(1));
    for (unsigned i = 0; i < 32; ++i)
        world.step();
    near(current(cloth, 0).x, 0, 0, "chain anchor");
    near(current(cloth, 1).x, 1, projectionTolerance, "chain middle");
    near(current(cloth, 2).x, 2, 2 * projectionTolerance, "chain tip");
}

TEST_CASE(TetherOnlyCorrectsOverextendedParticles)
{
    FabricSpec spec;
    spec.anchors = {0, 0, 0};
    spec.tetherLengths = {0, 1, 1};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 0), PxVec4(3, 0, 0, 1),
                                  PxVec4(0, 0.75f, 0, 1)}, spec);
    setSinglePhaseStiffness(cloth, 0);
    cloth.setTetherConstraintStiffness(1);
    cloth.setTetherConstraintScale(1.5f);
    world.step();
    near(current(cloth, 0).x, 0, 0, "tether anchor");
    near(current(cloth, 1).x, 1.5, projectionTolerance, "taut tether x");
    near(current(cloth, 2).y, 0.75, 0, "slack tether y");
}

TEST_CASE(TetherLengthRoundTripAtSmallScales)
{
    for (float maxLength : {0.0f, 0.001f})
    {
        World world;
        FabricSpec spec;
        spec.anchors = {0, 0, 0};
        spec.tetherLengths = {0.0f, 0.4f * maxLength, maxLength};
        Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 0), PxVec4(1, 0, 0, 1),
                                      PxVec4(2, 0, 0, 1)}, spec);
        float restored[3] = {-1, -1, -1};
        world.factory.extractFabricData(cloth.getFabric(), {}, {}, {}, {}, {}, {},
            Range<float>(restored, restored + 3), {});
        // The DX11 format rounds to the nearest of 65536 uniformly spaced levels.
        const double tolerance = 0.51 * maxLength / 65535.0;
        for (unsigned i = 0; i < 3; ++i)
            near(restored[i], spec.tetherLengths[i], tolerance, "restored tether length");
    }
}

TEST_CASE(MotionSphereConstrainsOutsideAndPinsAtZeroRadius)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(4, 6, 0, 1), PxVec4(0.5f, 0, 0, 1),
                                  PxVec4(5, 3, 0, 2)});
    setSinglePhaseStiffness(cloth, 0);
    cloth.setMotionConstraintStiffness(1);
    Range<PxVec4> spheres = cloth.getMotionConstraints();
    spheres[0] = PxVec4(1, 2, 0, 1);
    spheres[1] = PxVec4(0, 0, 0, 1);
    spheres[2] = PxVec4(6, 3, 0, 0);
    world.step();
    near(current(cloth, 0).x, 1.6, projectionTolerance, "motion sphere boundary x");
    near(current(cloth, 0).y, 2.8, projectionTolerance, "motion sphere boundary y");
    near(current(cloth, 1).x, 0.5, 0, "interior position");
    near(current(cloth, 2).x, 6, projectionTolerance, "zero-radius sphere center");
    near(current(cloth, 2).w, 0, 0, "motion-pinned inverse mass");
    near(previous(cloth, 2).w, 2, 0, "original inverse mass");
}

TEST_CASE(SeparationSphereOnlyExpelsInteriorParticles)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(1.6f, 2.8f, 0, 1), PxVec4(4, 2, 0, 1)});
    setSinglePhaseStiffness(cloth, 0);
    Range<PxVec4> spheres = cloth.getSeparationConstraints();
    spheres[0] = spheres[1] = PxVec4(1, 2, 0, 2);
    world.step();
    near(current(cloth, 0).x, 2.2, projectionTolerance, "separation sphere boundary x");
    near(current(cloth, 0).y, 3.6, projectionTolerance, "separation sphere boundary y");
    near(current(cloth, 1).x, 4, 0, "exterior position");
}
