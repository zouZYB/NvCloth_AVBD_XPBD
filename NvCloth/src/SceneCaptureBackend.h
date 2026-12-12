#pragma once
#include "SceneCaptureState.h"
#include "SwCloth.h"
#if NV_CLOTH_ENABLE_CUDA
#include "cuda/CuCloth.h"
#include "cuda/CuFabric.h"
#endif
#if NV_CLOTH_ENABLE_DX11
#include "dx/DxCloth.h"
#endif

namespace nv { namespace cloth { namespace capture {

inline bool snapshot(const Cloth& c, Fields& out)
{
    switch (c.getFactory().getPlatform())
    {
    case Platform::CPU: getState(static_cast<const SwCloth&>(c), out); return true;
#if NV_CLOTH_ENABLE_CUDA
    case Platform::CUDA: return getState(static_cast<const CuCloth&>(c), out);
#endif
#if NV_CLOTH_ENABLE_DX11
    case Platform::DX11: getState(static_cast<const DxCloth&>(c), out); return true;
#endif
    default: return false;
    }
}
inline bool restore(Cloth& c, const Fields& fields)
{
    switch (c.getFactory().getPlatform())
    {
    case Platform::CPU: return setState(static_cast<SwCloth&>(c), fields);
#if NV_CLOTH_ENABLE_CUDA
    case Platform::CUDA: return setState(static_cast<CuCloth&>(c), fields);
#endif
#if NV_CLOTH_ENABLE_DX11
    case Platform::DX11: return setState(static_cast<DxCloth&>(c), fields);
#endif
    default: return false;
    }
}
inline bool snapshot(const Fabric& f, Fields& out)
{
    switch (f.getFactory().getPlatform())
    {
    case Platform::CPU: getFabric(static_cast<const SwFabric&>(f), out); return true;
#if NV_CLOTH_ENABLE_CUDA
    case Platform::CUDA: return getFabric(static_cast<const CuFabric&>(f), out);
#endif
#if NV_CLOTH_ENABLE_DX11
    case Platform::DX11: getFabric(static_cast<const DxFabric&>(f), out); return true;
#endif
    default: return false;
    }
}
inline bool restore(Fabric& f, const Fields& fields)
{
    switch (f.getFactory().getPlatform())
    {
    case Platform::CPU: return setFabric(static_cast<SwFabric&>(f), fields);
#if NV_CLOTH_ENABLE_CUDA
    case Platform::CUDA: return setFabric(static_cast<CuFabric&>(f), fields);
#endif
#if NV_CLOTH_ENABLE_DX11
    case Platform::DX11: return setFabric(static_cast<DxFabric&>(f), fields);
#endif
    default: return false;
    }
}
inline Fabric* createRecordedFabric(Factory& factory, uint32_t n, const Fields& fields)
{
#if NV_CLOTH_ENABLE_CUDA
    if (factory.getPlatform() == Platform::CUDA) return createCuCaptureFabric(factory, n, fields);
#endif
#if NV_CLOTH_ENABLE_DX11
    if (factory.getPlatform() == Platform::DX11) return createDxCaptureFabric(factory, n, fields);
#endif
    if (factory.getPlatform() != Platform::CPU || !n || n > UINT16_MAX - (PX_WINDOWS_FAMILY ? 7u : 3u))
        return NULL;
    // Construct through the factory to register ownership, then restore the recorded SIMD layout.
    const uint32_t indices[] = {0, 0}, set = 1;
    const float length = 1.0f;
    Fabric* f = factory.createFabric(n, {indices, indices + 1}, {&set, &set + 1}, {&length, &length + 1},
                                     {}, {indices, indices + 2}, {}, {}, {});
    if (f && (!restore(*f, fields) || f->getNumParticles() != n)) { f->decRefCount(); return NULL; }
    return f;
}
}}}
