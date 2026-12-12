#pragma once

#include <DirectXMath.h>
#include <foundation/PxTransform.h>
#include <memory>

namespace nv { namespace cloth { class ClothMeshDesc; } }

class IRenderMesh
{
public:
    virtual ~IRenderMesh() = default;
    virtual bool ownedByRenderer() const { return false; }
};

class ClothRenderMesh : public IRenderMesh
{
public:
    explicit ClothRenderMesh(const nv::cloth::ClothMeshDesc&) {}
};

enum class PrimitiveRenderMeshType { Plane, Sphere };
struct RenderMaterial {};

// Scene initialization also builds decorative collision meshes. Give them
// the same lifetime as their renderable while leaving cloth meshes to Scene.
class Renderable
{
public:
    explicit Renderable(IRenderMesh& mesh) : ownedMesh(mesh.ownedByRenderer() ? &mesh : nullptr) {}
    void setColor(const DirectX::XMFLOAT4&) {}
    void setTransform(const physx::PxTransform&) {}
    void setScale(const physx::PxVec3&) {}
private:
    std::unique_ptr<IRenderMesh> ownedMesh;
};

class Renderer
{
public:
    IRenderMesh* getPrimitiveRenderMesh(PrimitiveRenderMeshType) { return &primitive; }
    Renderable* createRenderable(IRenderMesh& mesh, RenderMaterial&) { return new Renderable(mesh); }
    void removeRenderable(Renderable* object) { delete object; }
private:
    IRenderMesh primitive;
};
