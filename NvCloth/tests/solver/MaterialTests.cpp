#include "TestSupport.h"
#include <cmath>

using namespace nvtest;
using nv::cloth::Cloth;
using nv::cloth::PhaseConfig;
using nv::cloth::Range;
using physx::PxVec3;
using physx::PxVec4;

namespace
{
// Four corners in bottom-left, bottom-right, top-left, top-right order.
// Parallel edges belong to the same phase and have no shared vertices.
FabricSpec wovenPatch()
{
    FabricSpec spec;
    spec.phaseIndices = {0, 1};
    spec.sets = {2, 4};
    spec.indices = {0, 1, 2, 3, 0, 2, 1, 3};
    spec.restvalues = {1, 1, 1, 1};
    spec.triangles = {0, 1, 2, 1, 3, 2};
    return spec;
}

double distance(const Cloth& cloth, unsigned a, unsigned b)
{
    return (current(cloth, a).getXYZ() - current(cloth, b).getXYZ()).magnitude();
}

// With a fixed root and unit-length taut links, the continuum-time equilibrium
// of this hanging, inextensible strand has its tip at depth linkCount.
double tipExtension(float h)
{
    const unsigned linkCount = 5;
    std::vector<PxVec4> particles{PxVec4(0, 0, 0, 0)};
    FabricSpec spec;
    spec.sets.clear();
    spec.phaseIndices.clear();
    spec.indices.clear();
    spec.restvalues.assign(linkCount, 1);
    for (unsigned i = 0; i < linkCount; ++i)
    {
        particles.push_back(PxVec4(0, -static_cast<float>(i + 1), 0, 1));
        spec.phaseIndices.push_back(i);
        spec.sets.push_back(i + 1);
        spec.indices.push_back(i);
        spec.indices.push_back(i + 1);
    }
    World world;
    Cloth& cloth = world.addCloth(particles, spec);
    cloth.setDamping(PxVec3(1.0f));
    cloth.setGravity(PxVec3(0, -36, 0));
    cloth.setSolverFrequency(1.0f / h);
    const unsigned steps = static_cast<unsigned>(4.0 / h + 0.5);
    for (unsigned i = 0; i < steps; ++i)
        world.step(h);
    return -static_cast<double>(current(cloth, linkCount).y) - linkCount;
}
}

TEST_CASE(PbdWovenPatchHasDirectionalStretchResponse)
{
    World world;
    Cloth& cloth = world.addCloth({PxVec4(0, 0, 0, 1), PxVec4(2, 0, 0, 1),
                                  PxVec4(0, 2, 0, 1), PxVec4(2, 2, 0, 1)}, wovenPatch());
    PhaseConfig phases[] = {PhaseConfig(0), PhaseConfig(1)};
    phases[0].mStiffness = 0.25f;
    phases[1].mStiffness = 0.75f;
    cloth.setPhaseConfig(Range<const PhaseConfig>(phases, phases + 2));
    world.step();
    // Initial length 2, rest length 1. Each axis removes its own fraction
    // of the unit extension without altering the perpendicular edges.
    near(distance(cloth, 0, 1), 1.75, 1.5e-3, "bottom warp length");
    near(distance(cloth, 2, 3), 1.75, 1.5e-3, "top warp length");
    near(distance(cloth, 0, 2), 1.25, 1.5e-3, "left weft length");
    near(distance(cloth, 1, 3), 1.25, 1.5e-3, "right weft length");
}

TEST_CASE(DiagonalBracingRestoresShearedPatchArea)
{
    // A unit-sided rhombus has area 0.8. Restoring its two diagonal lengths
    // to sqrt(2) recovers the unit square about the same diagonal midpoint.
    const float diagonal = std::sqrt(2.0f);
    FabricSpec spec = wovenPatch();
    spec.phaseIndices.push_back(2);
    spec.sets.push_back(6);
    spec.indices.insert(spec.indices.end(), {0, 3, 1, 2});
    spec.restvalues.insert(spec.restvalues.end(), {diagonal, diagonal});
    const std::vector<PxVec4> particles = {PxVec4(0, 0, 0, 1), PxVec4(1, 0, 0, 1),
                                            PxVec4(0.6f, 0.8f, 0, 1), PxVec4(1.6f, 0.8f, 0, 1)};
    World world;
    Cloth& braced = world.addCloth(particles, spec);
    Cloth& unbraced = world.addCloth(particles, wovenPatch());
    world.step();
    const PxVec3 origin = current(braced, 0).getXYZ();
    const PxVec3 warp = current(braced, 1).getXYZ() - origin;
    const PxVec3 weft = current(braced, 2).getXYZ() - origin;
    near(warp.cross(weft).z, 1, 2e-3, "signed area with shear resistance");
    near(warp.dot(weft), 0, 2e-3, "orthogonality of recovered material axes");
    const PxVec3 u = current(unbraced, 1).getXYZ() - current(unbraced, 0).getXYZ();
    const PxVec3 v = current(unbraced, 2).getXYZ() - current(unbraced, 0).getXYZ();
    near(u.cross(v).z, 0.8, 2e-3, "signed area with no diagonal braces");
}

TEST_CASE(PbdBendingEdgeRecoversFoldedHinge)
{
    // Vertices 0,1 form the hinge; 2 and 3 are the opposite vertices.
    // Flat rest positions for 2 and 3 are (0,-1,0) and (0,1,0).
    // Only vertex 3 moves. Start with a right-angle fold around the x axis.
    const float diagonal = std::sqrt(2.0f);
    FabricSpec spec;
    spec.phaseIndices = {0, 1, 2};
    spec.sets = {1, 2, 3};
    spec.indices = {0, 3, 1, 3, 2, 3};
    spec.restvalues = {diagonal, diagonal, 2};
    spec.triangles = {0, 2, 1, 0, 1, 3};
    World world;
    Cloth& cloth = world.addCloth({PxVec4(-1, 0, 0, 0), PxVec4(1, 0, 0, 0),
                                  PxVec4(0, -1, 0, 0), PxVec4(0, 0, 1, 1)}, spec);
    cloth.setDamping(PxVec3(1.0f));
    world.step();
    // Both side edges start at rest. The first bend correction places
    // vertex 3 two units away from vertex 2 along (0,1,1)/sqrt(2).
    const PxVec4 first = current(cloth, 3);
    near(first.y, diagonal - 1, 2e-3, "first bending correction y");
    near(first.z, diagonal, 2e-3, "first bending correction z");
    near(distance(cloth, 2, 3), 2, 2e-3, "opposite-vertex rest distance");
    for (unsigned i = 0; i < 120; ++i)
        world.step();
    const PxVec4 settled = current(cloth, 3);
    const double foldAngle = std::atan2(std::abs(settled.z), settled.y);
    require(foldAngle < 0.35, "fold should relax to within 20 degrees of flat");
    near(distance(cloth, 0, 3), diagonal, 0.02, "relaxed side edge length");
    near(distance(cloth, 1, 3), diagonal, 0.02, "other relaxed side edge length");
}

TEST_CASE(HangingStrandApproachesInextensibleLengthWithSubsteps)
{
    const double coarse = tipExtension(1.0f / 60.0f);
    const double fine = tipExtension(1.0f / 120.0f);
    // In one root-to-tip sweep, the last edge finishes at its rest length.
    // In steady state it transmits a correction g*h^2 to its predecessor,
    // each link above carries one more particle load. Residual extensions
    // are 4,3,2,1,0 times g*h^2. Both runs span four seconds.
    near(coarse, 10 * 36.0 / (60 * 60), 3e-3, "coarse tip extension");
    near(fine, 10 * 36.0 / (120 * 120), 3e-3, "fine tip extension");
}
