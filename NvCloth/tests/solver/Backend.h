#pragma once

namespace nv { namespace cloth { class Factory; } }

namespace nvtest
{
void selectBackend(const char* name);
nv::cloth::Factory* createTestFactory();
}
