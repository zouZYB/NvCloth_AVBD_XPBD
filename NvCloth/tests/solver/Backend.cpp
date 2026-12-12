#include "Backend.h"
#include <NvCloth/Factory.h>
#include <cstring>
#include <stdexcept>

#ifdef NVTEST_DX11
#include <NvCloth/DxContextManagerCallback.h>
#include <d3d11.h>
#include <wrl/client.h>

namespace
{
// The test runner issues all calls, including simulateChunk, on one thread.
class HardwareContext : public nv::cloth::DxContextManagerCallback
{
public:
    void initialize()
    {
        if (device.Get())
            return;
        const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
        const HRESULT result = D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
            &level, 1, D3D11_SDK_VERSION, device.GetAddressOf(), nullptr, context.GetAddressOf());
        if (FAILED(result))
            throw std::runtime_error("Could not create a D3D11 hardware device with feature level 11.0");
    }
    void acquireContext() override {}
    void releaseContext() override {}
    ID3D11Device* getDevice() const override { return device.Get(); }
    ID3D11DeviceContext* getContext() const override { return context.Get(); }
    bool synchronizeResources() const override { return false; }

private:
    Microsoft::WRL::ComPtr<ID3D11Device> device;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context;
};

HardwareContext hardware;
bool useDx11 = false;
}
#endif

void nvtest::selectBackend(const char* name)
{
    if (std::strcmp(name, "cpu") == 0)
    {
#ifdef NVTEST_DX11
        useDx11 = false;
#endif
        return;
    }
#ifdef NVTEST_DX11
    if (std::strcmp(name, "dx11") == 0)
    {
        hardware.initialize();
        useDx11 = true;
        return;
    }
#endif
    throw std::runtime_error("Unknown or disabled solver test backend");
}

nv::cloth::Factory* nvtest::createTestFactory()
{
#ifdef NVTEST_DX11
    if (useDx11)
    {
        nv::cloth::Factory* factory = NvClothCreateFactoryDX11(&hardware);
        if (!factory)
            throw std::runtime_error("Could not create a DX11 cloth factory");
        return factory;
    }
#endif
    return NvClothCreateFactoryCPU();
}
