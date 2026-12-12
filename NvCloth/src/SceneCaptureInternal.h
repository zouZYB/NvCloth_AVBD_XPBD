#pragma once

#include "NvCloth/Range.h"
#if !defined(NV_CLOTH_DISABLE_SCENE_CAPTURE)
#include <atomic>
#endif

namespace nv { namespace cloth {
class Solver;
class Cloth;
struct SwInterCollisionData;
namespace capture {
#if defined(NV_CLOTH_DISABLE_SCENE_CAPTURE)
inline bool captureActive() { return false; }
inline void captureBegin(Solver&, float, bool) {}
inline void captureEnd(Solver&) {}
inline void captureFilter(Solver&, const Cloth&, const Cloth&, bool) {}
inline void captureSolverDestroyed(Solver&) {}
inline void captureMembers(Solver&, bool, Cloth* const*, uint32_t) {}
inline void captureInterCollisionOrder(Solver&, SwInterCollisionData*, uint32_t) {}
inline float captureTetherScale(Solver&, const Cloth&, float value) { return value; }
template<class... T> inline void operation(const void*, const char*, const T&...) {}
#else
extern std::atomic<unsigned> activeScenes;
inline bool captureActive() { return activeScenes.load(std::memory_order_relaxed) != 0; }
void captureBegin(Solver&, float dt, bool hasFilter);
void captureEnd(Solver&);
void captureFilter(Solver&, const Cloth&, const Cloth&, bool);
void captureSolverDestroyed(Solver&);
void captureMembers(Solver&, bool add, Cloth* const*, uint32_t count);
void captureInterCollisionOrder(Solver&, SwInterCollisionData*, uint32_t count);
float captureTetherScale(Solver&, const Cloth&, float value);

struct Argument { const void* data; size_t size; };
template<class T> Argument argument(const T& value)
{
    Argument a = { &value, sizeof(value) };
    return a;
}
template<class T> Argument argument(const Range<T>& value)
{
    Argument a = { value.begin(), value.size() * sizeof(T) };
    return a;
}
void captureOperation(const void*, const char*, const Argument*, size_t count);
template<class... T> void operation(const void* owner, const char* name, const T&... values)
{
    if (captureActive())
    {
        const Argument args[] = { {NULL, 0}, argument(values)... };
        captureOperation(owner, name, args + 1, sizeof...(T));
    }
}
#endif
}
}}
