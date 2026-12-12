#pragma once
#include <stdint.h>
#include <map>
#include <string>
#include <vector>

namespace nv { namespace cloth {
class SwCloth;
class SwFabric;
class Factory;
class Fabric;
class DxCloth;
class DxFabric;
class CuCloth;
class CuFabric;
namespace capture {
typedef std::vector<unsigned char> Bytes;
typedef std::map<std::string, Bytes> Fields;
void getState(const SwCloth&, Fields&);
bool setState(SwCloth&, const Fields&);
void getFabric(const SwFabric&, Fields&);
bool setFabric(SwFabric&, const Fields&);
#if NV_CLOTH_ENABLE_CUDA
bool getState(const CuCloth&, Fields&);
bool setState(CuCloth&, const Fields&);
bool getFabric(const CuFabric&, Fields&);
bool setFabric(CuFabric&, const Fields&);
Fabric* createCuCaptureFabric(Factory&, uint32_t, const Fields&);
#endif
#if NV_CLOTH_ENABLE_DX11
void getState(const DxCloth&, Fields&);
bool setState(DxCloth&, const Fields&);
void getFabric(const DxFabric&, Fields&);
bool setFabric(DxFabric&, const Fields&);
Fabric* createDxCaptureFabric(Factory&, uint32_t, const Fields&);
#endif
}
}}
