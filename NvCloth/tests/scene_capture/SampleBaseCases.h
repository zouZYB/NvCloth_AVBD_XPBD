#pragma once

#include <NvCloth/Cloth.h>
#include <NvCloth/Fabric.h>
#include <NvCloth/Factory.h>
#include <NvCloth/Solver.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace sample_cases
{
struct Case
{
    const char* displayName;
    uint32_t solverCount;
    uint32_t clothCount;
    uint32_t warmupSteps;
    uint32_t recordedSteps;
    const char* requiredOperation;
};

// Warm up at 60 Hz before enabling capture. Record across the 3.7 s wind
// and 4 s teleport triggers rather than storing hundreds of idle frames.
inline const Case& getCase(const std::string& displayName)
{
    static const Case cases[] = {
        {"Capsule Scene",                1, 1,  35, 12, nullptr},
        {"CCD Scene",                    1, 1,  28, 12, "setSpheres"},
        {"CCD Scene 2",                  1, 1,  28, 12, "setSpheres"},
        {"Convex Collision Scene",       1, 1,  55, 12, nullptr},
        {"Distance Constraint Scene",    1, 1,  10, 12, nullptr},
        {"Free Fall Scene",              1, 4, 120, 16, nullptr},
        {"Friction Scene",               1, 5, 100, 24, nullptr},
        {"Geodesic Scene",               1, 2,  25, 12, nullptr},
        {"Inter Collision Scene",        1, 3,  90, 16, nullptr},
        {"Local/Global Scene",           2, 2,   3, 12, "setTranslation"},
        {"Multi Solver Scene",           2, 2,  35, 12, nullptr},
        {"Plane Collision Scene",        1, 1,  65, 16, nullptr},
        {"Scaled Scene",                 1, 1,  15, 12, nullptr},
        {"Self Collision Scene",         1, 1,  60, 16, nullptr},
        {"Simple Scene",                 1, 1,   5, 12, nullptr},
        {"Sphere Scene",                 1, 1,  40, 16, nullptr},
        {"Stiffness per constraint scene",1,1,  20, 12, nullptr},
        {"Teleport Scene",               1, 1, 237, 12, "teleportToLocation"},
        {"Tether Scene",                 1, 2,  25, 12, nullptr},
        {"Time Step Scene",              1, 2,   0, 16, nullptr},
        {"Triangle Scene",               1, 1,  35, 12, nullptr},
        {"Virtual Particle Scene",       1, 1,  30, 12, "setSpheres"},
        {"Wind Scene",                   1, 3, 219, 12, "setWindVelocity"}
    };
    for (const Case& c : cases)
        if (c.displayName == displayName) return c;
    throw std::runtime_error("missing SampleBase test expectations for " + displayName);
}

inline float frameDt(uint32_t recordedStep)
{
    static const float dt[] = {1.0f / 60, 1.0f / 90, 1.0f / 45, 1.0f / 72};
    return dt[recordedStep % 4];
}

inline bool hasVirtualParticlesForStrip(const nv::cloth::Cloth& c)
{
    // One virtual particle at the centroid of each triangle of the 9 x 1 strip.
    if (c.getNumVirtualParticles() != 18 || c.getNumVirtualParticleWeights() != 1) return false;
    uint32_t indices[18][4]{};
    physx::PxVec3 weights[1]{physx::PxVec3(0)};
    c.getFactory().extractVirtualParticles(c, {indices, indices + 18}, {weights, weights + 1});
    if (weights[0] != physx::PxVec3(1.0f / 3)) return false;
    using Triangle = std::array<uint32_t, 3>;
    std::vector<Triangle> actual, expected;
    for (const auto& v : indices)
    {
        if (v[3] != 0) return false;
        actual.push_back({v[0], v[1], v[2]});
    }
    for (uint32_t x = 0; x < 9; ++x)
    {
        const uint32_t diagonal = x % 2;
        expected.push_back({x, x + 1, x + 11 - diagonal});
        expected.push_back({x + diagonal, x + 11, x + 10});
    }
    // The CPU and GPU schedulers can reorder triangles.
    std::sort(actual.begin(), actual.end());
    std::sort(expected.begin(), expected.end());
    return actual == expected;
}

// Recheck the defining inputs on both the live solver and the freshly opened
// recording, including differences between cloths regardless of solver order.
inline void checkSetup(const Case& test, const nv::cloth::Solver& solver)
{
    const std::string name(test.displayName);
    const auto check = [&name](bool ok, const char* field) {
        if (!ok) throw std::runtime_error(name + ": unexpected " + field);
    };
    check(solver.getNumCloths() == int(test.clothCount / test.solverCount), "per-solver cloth count");
    std::vector<float> coefficients;
    std::vector<uint32_t> particleCounts;
    for (int i = 0; i < solver.getNumCloths(); ++i)
    {
        const auto& c = *solver.getClothList()[i];
        const auto& fabric = c.getFabric();
        check(c.getNumParticles() == fabric.getNumParticles() && fabric.getNumPhases() > 0 &&
              fabric.getNumRestvalues() > 0, "cooked fabric topology");
        if (name == "Capsule Scene" || name == "CCD Scene" || name == "CCD Scene 2" ||
            name == "Multi Solver Scene" || name == "Virtual Particle Scene")
            check(c.getNumCapsules() == 1 && c.getNumSpheres() == 2, "capsule geometry");
        if (name == "CCD Scene")
            check(c.isContinuousCollisionEnabled() && c.getSolverFrequency() == 240, "continuous collision setup");
        if (name == "CCD Scene 2")
            check(!c.isContinuousCollisionEnabled() && c.getSolverFrequency() == 30, "30 Hz discrete collision setup");
        if (name == "Convex Collision Scene")
            check(c.getNumPlanes() > 2 && c.getNumConvexes() == 2, "two convexes");
        if (name == "Distance Constraint Scene")
            check(c.getNumMotionConstraints() == c.getNumParticles(), "motion constraints");
        if (name == "Free Fall Scene")
        {
            check(c.getNumPlanes() == 1 && c.getGravity().y == -1, "free fall against ground plane");
            particleCounts.push_back(c.getNumParticles());
        }
        if (name == "Friction Scene")
        {
            check(c.getNumPlanes() == 1 && c.getNumConvexes() == 1, "inclined plane");
            coefficients.push_back(c.getFriction());
        }
        if (name == "Geodesic Scene" || name == "Tether Scene")
            check(fabric.getNumTethers() > 0, "cooked tethers");
        if (name == "Plane Collision Scene")
            check(c.getNumPlanes() == 2 && c.getNumConvexes() == 2, "two collision planes");
        if (name == "Scaled Scene")
            check(c.getGravity().y == -980 && c.getFluidDensity() == 1e-6f, "scaled gravity and air density");
        if (name == "Self Collision Scene")
            check(c.getSelfCollisionDistance() > 0 && c.getSelfCollisionStiffness() > 0 &&
                  c.getNumSelfCollisionIndices() > 0 && c.getNumSelfCollisionIndices() < c.getNumParticles(),
                  "self collision particle subset");
        if (name == "Sphere Scene") check(c.getNumSpheres() == 1, "collision sphere");
        if (name == "Stiffness per constraint scene")
            check(fabric.getNumStiffnessValues() > 0 && c.getTetherConstraintScale() == 1.5f, "per-constraint stiffness");
        if (name == "Tether Scene") coefficients.push_back(c.getTetherConstraintStiffness());
        if (name == "Time Step Scene") coefficients.push_back(c.getSolverFrequency());
        if (name == "Triangle Scene") check(c.getNumTriangles() > 0, "collision triangles");
        if (name == "Virtual Particle Scene")
            check(hasVirtualParticlesForStrip(c), "virtual particle triangle indices or centroid weights");
        if (name == "Wind Scene")
            check(c.getDragCoefficient() > 0 && c.getLiftCoefficient() > 0, "aerodynamic response");
    }
    std::sort(coefficients.begin(), coefficients.end());
    if (name == "Friction Scene")
        for (size_t i = 0; i < coefficients.size(); ++i)
            check(coefficients[i] == float(i) * 0.2f, "five friction coefficients");
    if (name == "Time Step Scene")
        check(coefficients == std::vector<float>{60, 300}, "60 Hz and 300 Hz cloths");
    if (name == "Tether Scene")
        check(coefficients.front() == 0 && coefficients.back() > 0.999f, "disabled and enabled tethers");
    if (name == "Free Fall Scene")
    {
        std::sort(particleCounts.begin(), particleCounts.end());
        check(particleCounts == std::vector<uint32_t>{9, 25, 81, 289}, "free-fall mesh resolutions");
    }
    if (name == "Inter Collision Scene")
        check(solver.getInterCollisionNbIterations() == 8 && solver.getInterCollisionDistance() == 0.4f &&
              solver.getInterCollisionStiffness() == 0.95f, "inter-cloth collision parameters");
}
}
