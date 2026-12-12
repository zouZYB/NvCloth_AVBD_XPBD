#pragma once

#include "Renderer.h"
#include <d3d11.h>
#include <foundation/PxMat44.h>
#include <vector>

using physx::PxTwoPi;
using physx::PxVec4;

// Keep SampleBase's geometry generation. Its last step normally uploads the mesh to the renderer.
class CustomRenderMesh : public IRenderMesh
{
public:
    bool ownedByRenderer() const override { return true; }

protected:
    void initialize(const void*, uint32_t, uint32_t, const std::vector<D3D11_INPUT_ELEMENT_DESC>&,
                    const uint16_t*, uint32_t, int) {}
};
