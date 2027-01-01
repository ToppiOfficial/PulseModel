// mdlbuffer.h - what the .mdl, .ani and .vvd writers share: the output buffer, string table, .ani block table,
// console report and each file's entry points. Private to write/.

#ifndef PULSEMODEL_MDLBUFFER_H
#define PULSEMODEL_MDLBUFFER_H

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "compile/compile.h"
#include "format/mdl.h"
#include "write/writer.h"

namespace pulse::writer::detail {

namespace fmt = pulse::format;
namespace pm = pulse::math;
namespace cm = pulse::compile;
namespace lim = pulse::limits;

// Starting commit for the .mdl and .ani buffers, whose payload has no cheap
// up-front estimate. Not a cap - Buf grows past it. The .vvd does have an
// estimate, so it is sized exactly - see VvdBufferSize.
constexpr size_t kFileBuffer = 32 * 1024 * 1024;

// stock studiomdl console report (plus the nested flexcontrollers/ik-pose/eyeballs/flexes lines):
// one byte count per block as the file is laid down. stock studiomdl prints these inline while
// writing because it knows the output path up front; this writer resolves the path at save time, so
// the lines are collected here and flushed under the "writing <path>:" header instead. Same output,
// same order.
inline std::vector<std::string> g_mdlReport;
inline std::vector<std::string> g_vvdReport;
void Report(std::vector<std::string>& into, const char* fmt, ...);
void FlushReport(std::vector<std::string>& from);

// Address-space backing for Buf.
uint8_t* MapReserve(size_t bytes);
bool MapCommit(uint8_t* base, size_t bytes);
void MapRelease(uint8_t* base, size_t bytes);

// An output file being laid out.
// Callers hold raw pointers into it across the whole write, so it can never
// move: it reserves a large range up front and commits more as `pos` advances.
// Pages arrive zeroed either way, matching the old zero-filled vector.
struct Buf {
    static constexpr size_t kReserve = size_t(4) << 30; // address space only
    static constexpr size_t kChunk = 32 * 1024 * 1024;  // commit granularity

    uint8_t* base = nullptr;
    size_t committed = 0;
    size_t cur = 0;
    bool failed = false;

    // The write sites take p() first and only then advance, so the commit has
    // to hang off the advance - hence pos being a proxy rather than a size_t.
    struct PosProxy {
        Buf* b;
        operator size_t() const { return b->cur; }
        PosProxy& operator=(size_t v) {
            b->cur = v;
            b->Commit(v);
            return *this;
        }
        PosProxy& operator+=(size_t n) { return *this = b->cur + n; }
        PosProxy& operator++() { return *this += 1; }
        size_t operator++(int) {
            size_t was = b->cur;
            *this += 1;
            return was;
        }
    };
    PosProxy pos{this}; // pData - pStart

    explicit Buf(size_t initial) {
        base = MapReserve(kReserve);
        failed = base == nullptr;
        Commit(initial);
    }
    ~Buf() {
        if (base)
            MapRelease(base, kReserve);
    }
    Buf(const Buf&) = delete;
    Buf& operator=(const Buf&) = delete;

    // Keep one chunk of headroom past `need` so the memcpy-then-advance sites
    // (strings, keyvalues) write into committed pages.
    void Commit(size_t need) {
        if (failed || need + kChunk <= committed)
            return;
        size_t want = ((need + 2 * kChunk - 1) / kChunk) * kChunk;
        if (want > kReserve) {
            failed = true;
            return;
        }
        failed = !MapCommit(base, want);
        if (!failed)
            committed = want;
    }

    uint8_t* start() { return base; }
    // `bytes` is for the memcpy sites that write before advancing pos, when the
    // blob can be bigger than the headroom Commit leaves.
    uint8_t* p(size_t bytes = 0) {
        if (bytes)
            Commit(cur + bytes);
        return base + cur;
    }
    template <typename T>
    T* Reserve(size_t count = 1) {
        T* r = reinterpret_cast<T*>(p());
        pos += sizeof(T) * count;
        return r;
    }
    void Align4() { pos = (cur + 3) & ~size_t(3); }
    void Align16() { pos = (cur + 15) & ~size_t(15); }
    // Only trips if the reserve is exhausted or the OS refused a commit; a
    // reported error beats shipping a plausible-looking corrupt file.
    bool overflowed() const { return failed || cur > committed; }
};

// stock studiomdl session string table
struct StringTable {
    struct Entry {
        size_t base;     // offset of owning struct in the buffer
        size_t ptr;      // offset of the int32 fixup slot
        std::string str;
        int dupindex;
        size_t addr = 0; // offset of the written string
    };
    std::vector<Entry> entries;

    void Begin() {
        entries.clear();
        Entry e;
        e.base = 0;
        e.ptr = SIZE_MAX;
        e.str = "";
        e.dupindex = -1;
        entries.push_back(e);
    }

    void Add(Buf& buf, const void* base, int32_t* ptr, const char* str) {
        Entry e;
        e.base = reinterpret_cast<const uint8_t*>(base) - buf.start();
        e.ptr = reinterpret_cast<uint8_t*>(ptr) - buf.start();
        e.str = str ? str : "";
        e.dupindex = -1;
        for (size_t i = 0; i < entries.size(); ++i) {
            if (entries[i].str == e.str) {
                e.dupindex = static_cast<int>(i);
                break;
            }
        }
        entries.push_back(e);
    }

    void Write(Buf& buf) {
        // force null at first address
        entries[0].addr = buf.pos;
        *buf.p() = '\0';
        buf.pos++;

        for (size_t i = 1; i < entries.size(); ++i) {
            Entry& e = entries[i];
            int32_t* fixup = reinterpret_cast<int32_t*>(buf.start() + e.ptr);
            if (e.dupindex == -1) {
                *fixup = static_cast<int32_t>(buf.pos - e.base);
                e.addr = buf.pos;
                memcpy(buf.p(), e.str.c_str(), e.str.size());
                buf.pos += e.str.size();
                *buf.p() = '\0';
                buf.pos++;
            } else {
                *fixup = static_cast<int32_t>(entries[e.dupindex].addr - e.base);
            }
        }
        buf.Align4();
    }
};

inline StringTable g_strings;
inline cm::CompiledModel* g_m = nullptr;

// ---------------------------------------------------------------------------
// $animblocksize bookkeeping. Entry 0 is the pseudo-block meaning "in the .mdl, relative to the
// animdesc", so its `start` is re-pointed at each animdesc as WriteAnimations walks them. Entries
// 1.. are byte ranges of the external .ani buffer. `count` mirrors g_numanimblocks: 0 until the
// first animation with a .ani, then >= 2.
// ---------------------------------------------------------------------------
struct AnimBlockTable {
    struct Block {
        size_t start = 0;
        size_t end = 0;
    };
    std::vector<Block> blocks;
    size_t count = 0;
    std::string name; // "models/<outname>.ani", written to the string table

    void Reset() {
        blocks.assign(1, Block{});
        count = 0;
        name.clear();
    }
    // open the first real block
    void Open(size_t start) {
        blocks.resize(2);
        blocks[1].start = start;
        count = 2;
    }
    // close the current block at `at` and start the next one there
    void Advance(size_t at) {
        blocks[count - 1].end = at;
        blocks.resize(count + 1);
        blocks[count].start = at;
        ++count;
    }
};
inline AnimBlockTable g_animblocks;

inline void CopyV3(fmt::Vector3& dst, const pm::Vector3& src) { dst = {src.x, src.y, src.z}; }
inline void CopyQ(fmt::Quaternion& dst, const pm::Quaternion& src) { dst = {src.x, src.y, src.z, src.w}; }
inline void CopyM(fmt::matrix3x4& dst, const pm::matrix3x4& src) { dst = src; }

// writemdl.cpp
void WriteBoneInfo(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m);
void WriteModel(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m);
void WriteTextures(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m);
void WriteBoneTransforms(Buf& buf, fmt::studiohdr2_t* phdr2, fmt::mstudiobone_t* pBone,
                         cm::CompiledModel& m);
void WriteBoneFlexDrivers(Buf& buf, fmt::studiohdr2_t* phdr2, cm::CompiledModel& m);
void WriteBodyGroupPresets(Buf& buf, fmt::studiohdr2_t* phdr2, cm::CompiledModel& m);
void AssignMeshIDs(Buf& buf, fmt::studiohdr_t* phdr);

// writeanim.cpp
bool WriteAnimations(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m, Buf* blockBuf,
                     std::string* err);
void WriteSequenceInfo(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m);

// writevvd.cpp
std::vector<uint8_t> BuildVvd(cm::CompiledModel& m, int32_t checksum);
bool FixupBuffers(cm::CompiledModel& m, std::vector<uint8_t>& mdlBuf,
                  std::vector<uint8_t>& vvdBuf, std::vector<uint8_t>& vtxBuf, bool legacyVtx,
                  std::string* err, std::vector<uint8_t>* vtxBuf2 = nullptr);

} // namespace pulse::writer::detail

#endif // PULSEMODEL_MDLBUFFER_H
