#pragma once

#include "NvCloth/Callbacks.h"

namespace nv { namespace cloth {
class Factory;
class Solver;
class Cloth;

/// Totals over completed simulation steps. A particle step means one particle present for one step.
struct SceneCaptureStats
{
    uint32_t frameCount, peakClothCount;
    uint64_t particleSteps, operationCount;
    double simulatedTime;
};

/// Runtime recording is off until startSceneCapture is called. One file represents one solver.
/// Start and stop between simulation steps while the solver and its cloths are idle.
class SceneCapture
{
public:
    virtual ~SceneCapture() {}
    /// Flush and close. False means the file is incomplete or recording failed.
    virtual bool stop() = 0;
    virtual uint32_t getFrameCount() const = 0;
    virtual SceneCaptureStats getStats() const = 0;
};

enum class ReplayMode { Verify, RecordedResults };
enum class ReplayStatus { Frame, End, Mismatch, Invalid, Corrected };

struct SceneOperation
{
    uint32_t objectId;       ///< Stable within this recording.
    const char* name;
    const void* arguments;  ///< For API calls: ordered blocks, each prefixed by its uint32 byte size.
    uint32_t argumentBytes;
};

class SceneReplay
{
public:
    virtual ~SceneReplay() {}
    /// Apply the next step's inputs, simulate using its recorded dt and check both particle buffers.
    /// Verify stops on divergence. RecordedResults still simulates, restores recorded output
    /// on divergence and returns Corrected, allowing the following step to run.
    virtual ReplayStatus step(ReplayMode mode = ReplayMode::Verify) = 0;
    virtual uint32_t getFrameIndex() const = 0; ///< Number of completed playback steps.
    virtual SceneCaptureStats getStats() const = 0;
    virtual float getLastDt() const = 0;
    virtual Solver& getSolver() const = 0; ///< Replay owns this solver and all its members.
    virtual uint32_t getClothId(const Cloth&) const = 0; ///< Zero if not a member.
    virtual uint32_t getOperationCount() const = 0;
    /// Pointers remain valid until the next step or destruction.
    virtual bool getOperation(uint32_t index, SceneOperation& result) const = 0;
    virtual uint32_t getMismatchClothId() const = 0;
    virtual uint32_t getMismatchParticle() const = 0;
};

/// path must identify a separate writable binary file for this solver. Caller owns the handle.
NV_CLOTH_API(SceneCapture*) startSceneCapture(Solver& solver, const char* path);
/// Open a trusted recording produced by a matching NvCloth build/backend. Caller owns the handle.
/// Keep the factory alive until after the replay handle is deleted.
NV_CLOTH_API(SceneReplay*) openSceneReplay(Factory& factory, const char* path);
}}
