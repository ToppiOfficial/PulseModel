// writefiles.cpp - WriteModelFiles: builds every buffer and saves them. The checksum is taken before the fixup pass.

#include "write/mdlbuffer.h"

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <vector>

#include "common/api.h"
#include "pathcompat.h"
#include "perf.h"
#include "pulselimits.h"

namespace pulse::writer {
namespace detail {

static bool SaveFile(const std::filesystem::path& path, const void* data, size_t len, std::string* err) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    FILE* f = nullptr;
#ifdef _WIN32
    fopen_s(&f, path.string().c_str(), "wb");
#else
    f = fopen(path.string().c_str(), "wb");
#endif
    if (!f) {
        if (err) *err = "cannot open for write: " + path.string();
        return false;
    }
    fwrite(data, 1, len, f);
    fclose(f);
    return true;
}

} // namespace detail

using namespace detail;

// filled by BuildVtx in writevtx.cpp, printed by WriteModelFiles below
std::vector<std::string> g_vtxReport;

bool WriteModelFiles(cm::CompiledModel& m, const std::string& outDir, bool legacyVtx,
                     bool writeDx80, std::string* err) {
    pulse::perf::Timer tLayout("write", "mdl layout");
    Buf buf(kFileBuffer);

    fmt::studiohdr_t* phdr = buf.Reserve<fmt::studiohdr_t>();
    phdr->id = fmt::kIdStudioHeader;
    phdr->version = lim::kStudioVersion;

    std::string outname = m.outname + ".mdl";

    // $animblocksize: a second output buffer holding the demand-loaded
    // animation payload, headed by its own studiohdr.
    g_animblocks.Reset();
    std::unique_ptr<Buf> blockBuf;
    fmt::studiohdr_t* pblockhdr = nullptr;
    if (m.bones.size() > static_cast<size_t>(lim::kMaxBones)) {
        if (err)
            *err = "too many bones (" + std::to_string(m.bones.size()) + ", max " +
                   std::to_string(lim::kMaxBones) + ")";
        return false;
    }

    if (m.animblocksize != 0) {
        g_animblocks.name = "models/" + m.outname + ".ani";
        blockBuf = std::make_unique<Buf>(kFileBuffer);
        pblockhdr = blockBuf->Reserve<fmt::studiohdr_t>();
        pblockhdr->id = fmt::kIdStudioAnimGroupHeader;
        pblockhdr->version = lim::kStudioVersion;
        strncpy(pblockhdr->name, g_animblocks.name.c_str(), sizeof(pblockhdr->name) - 1);
    }

    CopyV3(phdr->eyeposition, m.eyeposition);
    CopyV3(phdr->illumposition, m.illumposition);

    // hull from sequence 0 unless $bbox
    pm::Vector3 bbox0 = m.bbox[0], bbox1 = m.bbox[1];
    if (!m.bboxset) {
        if (!m.sequences.empty()) {
            bbox0 = m.sequences[0].bmin;
            bbox1 = m.sequences[0].bmax;
        }
        // CollisionModel_ExpandBBox: the render hull has to
        // enclose the collision hull, otherwise the model is culled while its
        // physics is still visible. Only for a derived box - an authored $bbox
        // is written exactly as the script gave it.
        if (m.physCollideBoundsSet) {
            bbox0 = {std::min(bbox0.x, m.physCollideMins.x), std::min(bbox0.y, m.physCollideMins.y),
                     std::min(bbox0.z, m.physCollideMins.z)};
            bbox1 = {std::max(bbox1.x, m.physCollideMaxs.x), std::max(bbox1.y, m.physCollideMaxs.y),
                     std::max(bbox1.z, m.physCollideMaxs.z)};
        }
    }
    pm::Vector3 cbox0{}, cbox1{};
    if (m.cboxset) {
        cbox0 = m.cbox[0];
        cbox1 = m.cbox[1];
    }
    CopyV3(phdr->hull_min, bbox0);
    CopyV3(phdr->hull_max, bbox1);
    CopyV3(phdr->view_bbmin, cbox0);
    CopyV3(phdr->view_bbmax, cbox1);

    phdr->flags = m.gflags;
    ResolvePhysicsMass(m);
    phdr->mass = m.physSolids.empty() ? 1.0f : m.physTotalMass;
    phdr->constdirectionallightdot = m.constDirectionalLightDot;
    phdr->numAllowedRootLODs = m.numAllowedRootLods;

    // studiohdr2 immediately follows, always
    phdr->studiohdr2index = static_cast<int32_t>(buf.pos);
    fmt::studiohdr2_t* phdr2 = buf.Reserve<fmt::studiohdr2_t>();
    memset(phdr2, 0, sizeof(*phdr2));
    phdr2->illumpositionattachmentindex = m.illumpositionattachment;
    phdr2->flMaxEyeDeflection = m.maxEyeDeflection;

    g_strings.Begin();
    strncpy(phdr->name, outname.c_str(), sizeof(phdr->name) - 1);
    g_strings.Add(buf, phdr2, &phdr2->sznameindex, outname.c_str());

    // per-block byte accounting, in stock studiomdl's own order and wording
    g_mdlReport.clear();
    size_t sec = buf.pos;
    auto section = [&](const char* fmt, ...) {
        char line[256];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(line, sizeof(line), fmt, ap);
        va_end(ap);
        g_mdlReport.emplace_back(line);
        sec = buf.pos;
    };

    WriteBoneInfo(buf, phdr, m);
    section("bones      %7zu bytes (%d)", buf.pos - sec, phdr->numbones);

    // frames/runtime are reported alongside the animation bytes
    int totalframes = 0;
    float totalseconds = 0.0f;
    for (const cm::Anim& anim : m.anims) {
        totalframes += anim.numframes;
        if (anim.fps > 0.0f)
            totalseconds += static_cast<float>(anim.numframes) / anim.fps;
    }

    if (!WriteAnimations(buf, phdr, m, blockBuf.get(), err))
        return false;
    section("animations %7zu bytes (%d anims) (%d frames) [%d:%02d]", buf.pos - sec,
            static_cast<int>(m.anims.size()), totalframes, static_cast<int>(totalseconds) / 60,
            static_cast<int>(totalseconds) % 60);
    if (g_animblocks.count > static_cast<size_t>(lim::kMaxAnimBlocks)) {
        if (err)
            *err = "the model needs " + std::to_string(g_animblocks.count) +
                   " animation blocks, over the limit of " +
                   std::to_string(lim::kMaxAnimBlocks) + " - raise $animblocksize";
        return false;
    }
    WriteSequenceInfo(buf, phdr, m);
    section("sequences  %7zu bytes (%d seq) ", buf.pos - sec,
            static_cast<int>(m.sequences.size()));

    // WriteModel appends its own nested eyeballs/flexes lines as it goes, so
    // they land ahead of the "models" total on their own
    WriteModel(buf, phdr, m);
    section("models     %7zu bytes", buf.pos - sec);

    WriteTextures(buf, phdr, m);
    section("textures   %7zu bytes", buf.pos - sec);

    // $keyvalues (WriteKeyValues), wrapped in an "mdlkeyvalue { }" block
    // first (CapKeyValues).
    phdr->keyvalueindex = static_cast<int32_t>(buf.pos);
    phdr->keyvaluesize = 0;
    if (!m.keyvalues.empty()) {
        const std::string capped = "mdlkeyvalue\n{\n" + m.keyvalues + "}\n";
        memcpy(buf.p(capped.size() + 1), capped.data(), capped.size());
        buf.p()[capped.size()] = 0;
        phdr->keyvaluesize = static_cast<int32_t>(capped.size()) + 1;
        buf.pos += phdr->keyvaluesize;
    }
    buf.Align4();
    section("keyvalues  %7zu bytes", buf.pos - sec);

    WriteBoneTransforms(buf, phdr2,
                        reinterpret_cast<fmt::mstudiobone_t*>(buf.start() + phdr->boneindex), m);
    section("bone transforms  %7zu bytes", buf.pos - sec);

    WriteBoneFlexDrivers(buf, phdr2, m);
    section("bone flex driver %7zu bytes", buf.pos - sec);

    WriteBodyGroupPresets(buf, phdr2, m);
    section("bodygroup presets %7zu bytes", buf.pos - sec);

    g_strings.Write(buf);

    size_t total = buf.pos;

    // stock studiomdl takes this delta AFTER the string table, so it is the collision block's size
    // in the .mdl - always zero, the hulls live in .phy
    section("collision  %7zu bytes", buf.pos - total);

    // checksum over the whole buffer, BEFORE AssignMeshIDs and the fixup pass
    phdr->checksum = 0;
    for (size_t i = 0; i < total; i += 4) {
        phdr->checksum = (phdr->checksum << 1) + ((phdr->checksum & 0x8000000) ? 1 : 0) +
                         *reinterpret_cast<int32_t*>(buf.start() + i);
    }

    AssignMeshIDs(buf, phdr);
    phdr->length = static_cast<int32_t>(total);

    if (buf.overflowed() || (blockBuf && blockBuf->overflowed())) {
        if (err)
            *err = "out of memory writing the .mdl (needed " +
                   std::to_string(size_t(buf.pos) / (1024 * 1024)) + " MB, limit " +
                   std::to_string(Buf::kReserve / (1024 * 1024)) + " MB)";
        return false;
    }

    std::vector<uint8_t> mdlBuf(buf.start(), buf.start() + total);
    tLayout.Stop();

    using WClock = std::chrono::steady_clock;
    auto wt0 = WClock::now();
    auto wlog = [](const char* what, WClock::time_point a, WClock::time_point b) {
        if (pulse::perf::g_enabled)
            pulse::perf::Record("write", what,
                                std::chrono::duration<double, std::milli>(b - a).count());
    };

    // These stages are silent and slow on a big model, and the per-file reports
    // below only appear once they are all done - say what is running, and flush,
    // because stdout is fully buffered when a GUI front end pipes it.
    auto stage = [](const char* what) {
        std::printf("building %s...\n", what);
        std::fflush(stdout);
    };

    // stock studiomdl gates the vertex/strip write on numbodyparts != 0: an animation-only model
    // gets no .vvd/.vtx. Build them anyway for the fixup pass, and save the empty files only under
    // $forcewritevertexdata.
    const bool hasGeometry = !m.bodyparts.empty() || m.forceWriteVertexData;

    // .vvd first pass
    if (hasGeometry) stage("vertex data (.vvd)");
    std::vector<uint8_t> vvdBuf =
        BuildVvd(m, reinterpret_cast<fmt::studiohdr_t*>(mdlBuf.data())->checksum);
    auto wtVvd = WClock::now();
    wlog("BuildVvd", wt0, wtVvd);

    // .vtx - dx90 always; dx80 too when asked (built from the same pre-fixup
    // mdl/vvd, so both remap against one vvd sort in FixupBuffers)
    // BuildVtx fills the shared g_vtxReport; snapshot each build's lines so the
    // dx80 pass does not clobber the dx90 report before it is flushed.
    if (hasGeometry) stage("strip data (.vtx)");
    std::vector<uint8_t> vtxBuf = BuildVtx(m, mdlBuf, vvdBuf, legacyVtx);
    std::vector<std::string> vtxReport, vtxReport80;
    vtxReport.swap(g_vtxReport);
    std::vector<uint8_t> vtxBuf80;
    if (writeDx80 && hasGeometry) {
        vtxBuf80 = BuildVtx(m, mdlBuf, vvdBuf, legacyVtx, /*dx80=*/true);
        vtxReport80.swap(g_vtxReport);
    }
    auto wtVtx = WClock::now();
    wlog("BuildVtx", wtVvd, wtVtx);

    // fixup pass (mutates all three buffers, and the dx80 vtx when present)
    if (hasGeometry) stage("vertex fixups");
    if (!FixupBuffers(m, mdlBuf, vvdBuf, vtxBuf, legacyVtx, err,
                      vtxBuf80.empty() ? nullptr : &vtxBuf80))
        return false;
    wlog("FixupBuffers", wtVtx, WClock::now());

    // .phy - empty when the model has no collision data
    if (!m.physSolids.empty()) stage("collision data (.phy)");
    pulse::perf::Timer tPhy("write", "BuildPhy");
    std::vector<uint8_t> phyBuf =
        BuildPhy(m, reinterpret_cast<fmt::studiohdr_t*>(mdlBuf.data())->checksum);
    tPhy.Stop();
    PULSE_PERF("write", "save files");

    // save. stock studiomdl hardcodes a "models/" root in the disk path (not in the header name),
    // so $modelname stays prefix-free and the .mdl bytes match.
    std::filesystem::path base =
        pulse::FilePath(outDir.empty() ? "." : outDir) / "models";
    auto outputStem = [&](std::string name) {
        return (base / pulse::FilePath(name)).make_preferred();
    };
    std::filesystem::path stem = outputStem(m.outname);

    // stock studiomdl console format: a "writing <path>:" line per output file, then its stats. GUI
    // front ends scrape these lines for the full paths, so the separator must be native -
    // $modelname carries forward slashes that make_preferred flips.
    auto announce = [&](const char* ext) {
        std::string path = stem.string() + ext;
        std::printf("---------------------\n");
        std::printf("writing %s:\n", path.c_str());
        std::fflush(stdout);
        return path;
    };

    std::string mdlPath = announce(".mdl");
    FlushReport(g_mdlReport);
    std::printf("total      %7zu\n", mdlBuf.size());
    if (!SaveFile(mdlPath, mdlBuf.data(), mdlBuf.size(), err)) return false;

    std::string vvdPath, vtxPath, vtxPath80;
    if (hasGeometry) {
        vvdPath = announce(".vvd");
        FlushReport(g_vvdReport);
        if (!SaveFile(vvdPath, vvdBuf.data(), vvdBuf.size(), err)) return false;

        // which strip layout went out. SFM reads the Alien Swarm/CS:GO 35-byte
        // strips and crashes on the legacy ones, so make the format explicit.
        std::printf("VTX format: %s\n", legacyVtx ? "0 - TF2/L4D2/GMod/HL2 (legacy 27-byte strips)"
                                                  : "1 - Alien Swarm/CS:GO/SFM (35-byte strips)");
        vtxPath = announce(".dx90.vtx");
        FlushReport(vtxReport);
        std::printf("everything (%zu bytes)\n", vtxBuf.size());
        if (!SaveFile(vtxPath, vtxBuf.data(), vtxBuf.size(), err)) return false;

        // .dx80.vtx: DirectX 8 variant, same layout as the dx90 file
        if (!vtxBuf80.empty()) {
            vtxPath80 = announce(".dx80.vtx");
            FlushReport(vtxReport80);
            std::printf("everything (%zu bytes)\n", vtxBuf80.size());
            if (!SaveFile(vtxPath80, vtxBuf80.data(), vtxBuf80.size(), err)) return false;
        }
    }

    std::string aniPath, phyPath;

    if (blockBuf) {
        // the .ani sits beside the .mdl under the same "models/" root, and its
        // name is what szanimblocknameindex already recorded
        pblockhdr->length = static_cast<int32_t>(blockBuf->pos);
        aniPath = announce(".ani");
        std::printf("blocks     %7zu\n", g_animblocks.count ? g_animblocks.count - 1 : 0);
        std::printf("total      %7zu\n", blockBuf->cur);
        if (!SaveFile(aniPath, blockBuf->start(), blockBuf->pos, err))
            return false;
    }

    if (!phyBuf.empty()) {
        // the .phy filename may be overridden independently of the .mdl
        std::filesystem::path phyStem =
            m.physName.empty() ? stem : outputStem(m.physName);
        phyPath = phyStem.string() + ".phy";
        std::printf("---------------------\n");
        std::printf("writing %s:\n", phyPath.c_str());
        // one ragdollconstraint per parented body (writephy.cpp), so a
        // single-body prop reports 0 joints and a ragdoll reports solids-1
        size_t joints = 0;
        for (size_t i = 0; i < m.physSolids.size(); ++i) {
            const cm::PhysicsSolid& s = m.physSolids[i];
            if (s.parentIndex >= 0 && s.parentIndex != static_cast<int>(i))
                ++joints;
        }
        std::printf("solids     %7zu\n", m.physSolids.size());
        std::printf("joints     %7zu%s\n", joints, joints ? " (ragdoll)" : "");
        if (m.physNoSelfCollisions)
            std::printf("collisions %7s\n", "off");
        else if (!m.physCollisionPairs.empty())
            std::printf("pairs      %7zu\n", m.physCollisionPairs.size());
        std::printf("total      %7zu\n", phyBuf.size());
        if (!SaveFile(phyPath, phyBuf.data(), phyBuf.size(), err)) return false;
    }

    // footer: the shared output dir once, then each file by name with its
    // checksum (mstudiohdr_t::checksum, mdl.h - shared by .mdl/.vvd/
    // .dx90.vtx/.phy; the .ani header does not carry one) and size
    const uint32_t checksum =
        static_cast<uint32_t>(reinterpret_cast<fmt::studiohdr_t*>(mdlBuf.data())->checksum);
    auto name = [](const std::string& path) {
        return std::filesystem::path(path).filename().string();
    };
    std::printf("---------------------\n");
    std::printf("output directory: %s\n", stem.parent_path().string().c_str());
    std::printf("  %-20s 0x%08X  %10zu bytes\n", name(mdlPath).c_str(), checksum, mdlBuf.size());
    if (hasGeometry) {
        std::printf("  %-20s 0x%08X  %10zu bytes\n", name(vvdPath).c_str(), checksum,
                    vvdBuf.size());
        std::printf("  %-20s 0x%08X  %10zu bytes\n", name(vtxPath).c_str(), checksum,
                    vtxBuf.size());
        if (!vtxPath80.empty())
            std::printf("  %-20s 0x%08X  %10zu bytes\n", name(vtxPath80).c_str(), checksum,
                        vtxBuf80.size());
    }
    if (!aniPath.empty())
        std::printf("  %-20s %-10s  %10zu bytes\n", name(aniPath).c_str(), "unchecksummed",
                    blockBuf->cur);
    if (!phyPath.empty())
        std::printf("  %-20s 0x%08X  %10zu bytes\n", name(phyPath).c_str(), checksum,
                    phyBuf.size());
    if (pulse::api::Active()) pulse::api::Record("model", "{\"path\":" +
        pulse::api::String(pulse::Utf8(std::filesystem::absolute(std::filesystem::path(mdlPath)).lexically_normal())) + "}");
    return true;
}

} // namespace pulse::writer
