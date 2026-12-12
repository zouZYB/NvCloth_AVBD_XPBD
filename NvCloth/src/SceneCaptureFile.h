#pragma once

#include "SceneCaptureState.h"
#include <stdint.h>
#include <cstdio>

namespace nv { namespace cloth { namespace capture {

struct Operation
{
    uint32_t id;
    std::string name;
    Bytes arguments;
};
struct Member
{
    Member() : id(0), fabric(0), particleCount(0), tetherScale(0) {}
    uint32_t id, fabric, particleCount;
    float tetherScale; // effective value in the GPU solver's cached cloth data
    Fields inputs;
    Fields outputState; // frame-end bounds and sleep history, used when reconciling a divergent result
    Bytes current, previous;
};
struct PairDecision { uint32_t first, second, allowed; };
struct CollisionInstance { uint32_t id; float impulse; };

struct Frame
{
    Frame() : dt(0), distance(0), stiffness(0), iterations(0), hasFilter(0), platform(UINT32_MAX) {}
    float dt, distance, stiffness;
    uint32_t iterations, hasFilter, platform;
    std::map<uint32_t, Fields> fabrics;
    std::vector<Member> members;
    std::vector<PairDecision> decisions;
    std::vector<CollisionInstance> collisionOrder;
    std::vector<Operation> operations;
};

enum class Record : uint32_t { Initial = 1, Simulation, End, Invalid };
bool writeHeader(FILE*);
bool readHeader(FILE*);
bool writeRecord(FILE*, Record, const Frame&);
Record readRecord(FILE*, Frame&);

}}}
