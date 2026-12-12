#pragma once

#include <string>

namespace nv { namespace cloth { class Factory; } }
namespace capture_test
{
void runSampleBaseScene(nv::cloth::Factory&, const std::string& path, const std::string& name);
void listSampleBaseScenes();
}
