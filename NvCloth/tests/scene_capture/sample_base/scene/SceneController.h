#pragma once

#include "Renderer.h"
#include "JobManager.h"
#include <NvCloth/Factory.h>
#include <NvCloth/PhaseConfig.h>

using namespace physx;

struct ClothActor
{
    Renderable* mClothRenderable;
    ClothRenderMesh* mClothRenderMesh;
    nv::cloth::Cloth* mCloth;
};

// The scenes use the sample's normal worker pool and the factory selected by
// the test. Camera, window and material initialization are unnecessary here.
class SceneController
{
public:
    explicit SceneController(nv::cloth::Factory& f) : factory(f) {}
    JobManager* getJobManager() { return &jobs; }
    nv::cloth::Factory* getFactory() { return &factory; }
    Renderer& getRenderer() { return renderer; }
    RenderMaterial* getDefaultMaterial() { return &material; }
    RenderMaterial* getDefaultPlaneMaterial() { return &material; }
private:
    nv::cloth::Factory& factory;
    JobManager jobs;
    Renderer renderer;
    RenderMaterial material;
};
