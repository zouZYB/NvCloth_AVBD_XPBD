#include "SceneCaptureFile.h"
#include "NvCloth/Callbacks.h"
#include <cstring>

namespace nv { namespace cloth { namespace capture {
namespace {
// Native solver checkpoints depend on the padded SIMD fabric layout.
const uint32_t header[] = { 0x5243564e, 1, NV_CLOTH_DLL_ID, sizeof(void*), PX_WINDOWS_FAMILY ? 8u : 4u, 0x01020304 };
const size_t maxRecord = 512u * 1024u * 1024u;

uint32_t checksum(const Bytes& data)
{
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < data.size(); ++i)
        hash = (hash ^ data[i]) * 16777619u;
    return hash;
}
struct Writer
{
    Bytes data;
    bool valid;
    Writer() : valid(true) {}
    void raw(const void* p, size_t n)
    {
        if (n > maxRecord - data.size()) { valid = false; return; }
        const unsigned char* bytes = static_cast<const unsigned char*>(p);
        if (n) data.insert(data.end(), bytes, bytes + n);
    }
    template<class T> void number(T n) { raw(&n, sizeof(n)); }
    void count(size_t n)
    {
        if (n > UINT32_MAX) valid = false;
        number(static_cast<uint32_t>(n));
    }
    template<class T> void blob(const T& bytes) { count(bytes.size()); raw(bytes.data(), bytes.size()); }
    void fields(const Fields& values)
    {
        count(values.size());
        for (Fields::const_iterator i = values.begin(); i != values.end(); ++i)
        { blob(i->first); blob(i->second); }
    }
};
struct Reader
{
    const Bytes& data;
    size_t pos;
    bool valid;
    explicit Reader(const Bytes& bytes) : data(bytes), pos(0), valid(true) {}
    bool available(size_t n)
    {
        if (n > data.size() - pos) valid = false;
        return valid;
    }
    template<class T> T number()
    {
        T value = T();
        if (available(sizeof(T))) { memcpy(&value, &data[pos], sizeof(T)); pos += sizeof(T); }
        return value;
    }
    uint32_t count(size_t minBytes)
    {
        uint32_t n = number<uint32_t>();
        if (n > (data.size() - pos) / minBytes) valid = false;
        return valid ? n : 0;
    }
    template<class T> void blob(T& dest)
    {
        uint32_t n = count(1);
        if (valid) { dest.assign(data.begin() + pos, data.begin() + pos + n); pos += n; }
    }
    void fields(Fields& dest)
    {
        uint32_t n = count(8);
        while (valid && n--)
        {
            std::string name;
            blob(name);
            if (name.empty() || dest.count(name)) { valid = false; return; }
            blob(dest[name]);
        }
    }
};
}

bool writeHeader(FILE* file) { return fwrite(header, sizeof(header), 1, file) == 1; }
bool readHeader(FILE* file)
{
    uint32_t actual[sizeof(header)/sizeof(*header)];
    return fread(actual, sizeof(actual), 1, file) == 1 && memcmp(actual, header, sizeof(header)) == 0;
}
bool writeRecord(FILE* file, Record kind, const Frame& f)
{
    Writer w;
    w.number(f.dt); w.number(f.distance); w.number(f.stiffness);
    w.number(f.iterations); w.number(f.hasFilter); w.number(f.platform);
    w.count(f.fabrics.size());
    for (const auto& it : f.fabrics) { w.number(it.first); w.fields(it.second); }
    w.count(f.members.size());
    for (const Member& m : f.members)
    {
        w.number(m.id); w.number(m.fabric); w.number(m.particleCount); w.number(m.tetherScale); w.fields(m.inputs);
        w.blob(m.current); w.blob(m.previous); w.fields(m.outputState);
    }
    w.count(f.decisions.size());
    for (const PairDecision& d : f.decisions) { w.number(d.first); w.number(d.second); w.number(d.allowed); }
    w.count(f.collisionOrder.size());
    for (const CollisionInstance& i : f.collisionOrder) { w.number(i.id); w.number(i.impulse); }
    w.count(f.operations.size());
    for (const Operation& op : f.operations) { w.number(op.id); w.blob(op.name); w.blob(op.arguments); }
    uint32_t prefix[] = { static_cast<uint32_t>(kind), static_cast<uint32_t>(w.data.size()), checksum(w.data) };
    return w.valid && fwrite(prefix, sizeof(prefix), 1, file) == 1 &&
           fwrite(w.data.data(), 1, w.data.size(), file) == w.data.size();
}
Record readRecord(FILE* file, Frame& f)
{
    uint32_t p[3];
    if (fread(p, sizeof(p), 1, file) != 1 || p[0] < 1 || p[0] > 3 || p[1] > maxRecord) return Record::Invalid;
    // Read in blocks so a truncated length prefix cannot trigger a large allocation.
    Bytes data;
    unsigned char block[16384];
    while (data.size() < p[1])
    {
        size_t left = p[1] - data.size();
        size_t n = left < sizeof(block) ? left : sizeof(block);
        if (fread(block, 1, n, file) != n) return Record::Invalid;
        data.insert(data.end(), block, block + n);
    }
    if (checksum(data) != p[2]) return Record::Invalid;
    Reader r(data);
    f.dt = r.number<float>(); f.distance = r.number<float>(); f.stiffness = r.number<float>();
    f.iterations = r.number<uint32_t>(); f.hasFilter = r.number<uint32_t>(); f.platform = r.number<uint32_t>();
    for (uint32_t n = r.count(8); r.valid && n; --n)
    {
        uint32_t id = r.number<uint32_t>();
        if (!id || f.fabrics.count(id)) return Record::Invalid;
        r.fields(f.fabrics[id]);
    }
    for (uint32_t n = r.count(32); r.valid && n; --n)
    {
        f.members.emplace_back();
        Member& m = f.members.back();
        m.id = r.number<uint32_t>(); m.fabric = r.number<uint32_t>(); m.particleCount = r.number<uint32_t>();
        m.tetherScale = r.number<float>();
        r.fields(m.inputs); r.blob(m.current); r.blob(m.previous); r.fields(m.outputState);
    }
    for (uint32_t n = r.count(12); r.valid && n; --n)
    {
        PairDecision d = {r.number<uint32_t>(), r.number<uint32_t>(), r.number<uint32_t>()};
        f.decisions.push_back(d);
    }
    for (uint32_t n = r.count(8); r.valid && n; --n)
    {
        CollisionInstance i = {r.number<uint32_t>(), r.number<float>()};
        f.collisionOrder.push_back(i);
    }
    for (uint32_t n = r.count(12); r.valid && n; --n)
    {
        f.operations.emplace_back();
        Operation& op = f.operations.back();
        op.id = r.number<uint32_t>(); r.blob(op.name); r.blob(op.arguments);
    }
    return r.valid && r.pos == data.size() ? static_cast<Record>(p[0]) : Record::Invalid;
}
}}}
