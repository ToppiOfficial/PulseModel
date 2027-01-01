// mdldecompiler - reads a compiled .mdl and writes back a .qc describing it.
//
// Usage:
//   mdldecompiler <file.mdl|folder> ... [-outdir <dir>] [-nodecompiledfolder] [-forceversion <n>]
//                            [-dmxencoding <enc>] [-dmxmodel <n>] [-smdanimation]
//                            [-pause]
//
// The script-level markup - names, materials, bodygroups, skeleton, attachments,
// hitboxes, skins - plus one .dmx render mesh per model (dmxwrite.cpp) and one
// clip per animation (animwrite.cpp).
//
// Output lands in a per-model folder under a "decompiled <version>" wrapper -
// beside the input (its parent), or under -outdir, mirroring a folder's subtree.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>
#include <new>

#include <nlohmann/json.hpp>

#include "apianimation.h"
#include "apioutput.h"
#include "apiprotocol.h"
#include "assets/animwrite.h"
#include "assets/dmxwrite.h"
#include "assets/flexrig.h"
#include "fatalerror.h"
#include "goldsrc.h"
#include "pathcompat.h"
#include "perf.h"
#include "qc/qcwriter.h"
#include "read/mdlread.h"

using namespace mdldecompiler;
using pulse::fatal::Fail;

// Name the writer in the crash footer without repeating its name as a string.
#define STAGE(fn, ...) (pulse::fatal::g_stage = #fn, fn(__VA_ARGS__))

// Defined by CMake from TOOL_VERSION, same value the .exe version resource gets.
static constexpr const char* kAppVersion = PULSEMODEL_VERSION;

namespace {

void PrintHeader() {
    std::printf("-------------------------------\n");
    std::printf("PulseModel [Model Decompiler]\n");
    std::printf("version:   %s (model version 10-49)\n", kAppVersion);
    std::printf("developer: Toppi\n");
    std::printf("-------------------------------\n");
}

int Usage() {
    std::printf("usage: mdldecompiler <file.mdl|folder> ... [-outdir <dir>]\n");
    std::printf("                     [-forceversion <n>] [-dmxencoding <enc>] [-dmxmodel <n>]\n");
    std::printf("                     [-smdanimation] [-newcommands]\n");
    std::printf("                     [-nomesh] [-noanimation] [-declaresequence]\n");
    std::printf("                     [-datamodeljoints]\n");
    std::printf("\n");
    std::printf("  several inputs may be given (drag-and-drop); a folder decompiles every\n");
    std::printf("  .mdl under it, recursively. each model lands in a per-model folder under\n");
    std::printf("  a \"decompiled <version>\" wrapper beside the input\n");
    std::printf("\n");
    std::printf("  -outdir <dir> put the \"decompiled <version>\" wrapper under <dir> instead of\n");
    std::printf("                beside the input; absolute, or relative to the cwd\n");
    std::printf("  -nodecompiledfolder\n");
    std::printf("                drop the \"decompiled <version>\" folder; each model lands in\n");
    std::printf("                <name>/ directly beside the input (or under -outdir)\n");
    std::printf("  -forceversion <n>\n");
    std::printf("                read the file as version <n>, ignoring the header field\n");
    std::printf("                (some compilers write a bogus one to block decompiling)\n");
    std::printf("  -newcommands use newer mdlcompiler commands in the .qc instead of stock QC\n");
    std::printf("  -smdanimation write the animation clips as .smd instead of .dmx\n");
    std::printf("  -dmxencoding <enc>\n");
    std::printf("                how the .dmx meshes are encoded: binary (default) or\n");
    std::printf("                keyvalues2 text\n");
    std::printf("  -dmxmodel <n> the `format model` version they declare: 15 (default),\n");
    std::printf("                1, 18, or 22 for Source 2 modeldoc\n");
    std::printf("  -nomesh       skip the mesh .dmx, the .phy hull and the .vrd; the script\n");
    std::printf("                still lists their commands\n");
    std::printf("  -noanimation  skip the animation clip files; the script still lists them\n");
    std::printf("  -declaresequence\n");
    std::printf("                also write a <name>.qci listing every sequence, in order, as\n");
    std::printf("                $declaresequence - paste into a model that $includemodel's this\n");
    std::printf("  -datamodeljoints\n");
    std::printf("                write hitboxes, procedural bones and jigglebones to a\n");
    std::printf("                <name>_joints.dmx the script imports with $datamodeljoints\n");
    std::printf("  -pause        wait for a keypress before exiting (drag-and-drop runs)\n");
    std::printf("  -perfmetrics  print wall time in ms per process once the run ends\n");
    std::printf("  -api          read a versioned integration request from stdin\n");
    return 1;
}

// Every .mdl under `dir`, recursively, in a stable order. Case-insensitive so a
// .MDL out of an old pack is not skipped.
void CollectMdl(const std::string& dir, std::vector<std::string>& out) {
    std::error_code ec;
    std::vector<std::string> found;
    for (const auto& e : std::filesystem::recursive_directory_iterator(
             dir, std::filesystem::directory_options::skip_permission_denied, ec)) {
        std::string ext = e.path().extension().string();
        for (char& c : ext)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (ext == ".mdl")
            found.push_back(e.path().string());
    }
    std::sort(found.begin(), found.end());
    out.insert(out.end(), found.begin(), found.end());
}

// Turn the in-flight exception into a footer - shared by the per-file guard and
// main's outer one.
int FailCaught() {
    try {
        throw;
    } catch (const std::bad_alloc&) {
        return Fail("out of memory", "an allocation failed - a bogus count in the file can ask for"
                                     " more than available RAM");
    } catch (const std::exception& e) {
        return Fail("internal error", e.what());
    } catch (...) {
        return Fail("internal error", "unknown C++ exception");
    }
}

// Output goes under a "decompiled <toolversion>" wrapper beside the input (its
// parent folder, or -outdir), mirroring the input folder's subtree - its own
// name included - then the per-model folder. A direct .mdl wraps in its own dir.
// -nodecompiledfolder drops the "decompiled <version>" level.
bool g_nodecompiledfolder = false;

std::string OutFolder(const std::string& in, const std::string& root, const char* outDir) {
    const std::string ver =
        g_nodecompiledfolder ? std::string() : std::string("decompiled ") + (*kAppVersion ? kAppVersion : "0.0.0");
    const std::filesystem::path parent =
        std::filesystem::path(root.empty() ? in : root).parent_path();
    const std::filesystem::path base = outDir ? std::filesystem::path(outDir) : parent;
    std::filesystem::path rel;
    if (!root.empty()) {
        rel = std::filesystem::path(in).parent_path().lexically_relative(parent);
        if (rel == ".")
            rel.clear();
    }
    return (base / ver / rel / BaseName(StripExt(in))).string();
}

std::string OutScript(const std::string& dir) {
    return (std::filesystem::path(dir) / (BaseName(dir) + ".qc")).string();
}

int DecompileOne(const std::string& in, const std::string& root, const char* outDir,
                 int forceVersion) {
    std::printf("Decompiling: %s\n", in.c_str());

    // GoldSrc shares only the "IDST" magic with v44+; it has its own reader.
    if (IsGoldSrcMdl(in)) {
        pulse::fatal::g_stage = "goldsrc";
        const std::string dir = OutFolder(in, root, outDir);
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        return DecompileGoldSrc(in, dir, OutScript(dir));
    }

    using Clock = std::chrono::steady_clock;
    auto ms = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto t0 = Clock::now();

    pulse::fatal::g_stage = "read";
    Mdl m;
    std::string err;
    if (!ReadFile(in.c_str(), m, forceVersion, err))
        return Fail("read error", err);
    const auto tRead = Clock::now();

    const fm::studiohdr_t& h = *m.hdr;
    if (h.numanimblocks > 1)
        ReadWhole(StripExt(in) + ".ani", m.ani);
    ComputeIkBaseRecovery(m, in);
    std::printf("model:       \"%s\"\n", h.name);
    std::printf("contents:    %d bones, %d bodyparts, %d materials, %d animations, %d sequences,\n"
                "             %d flex controllers, %d attachments, %d hitbox sets\n",
                h.numbones, h.numbodyparts, h.numtextures, h.numlocalanim, h.numlocalseq,
                h.numflexcontrollers, h.numlocalattachments, h.numhitboxsets);
    STAGE(PrintMaterials, m);

    pulse::fatal::g_stage = "output folder";
    const std::string dir = OutFolder(in, root, outDir);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::string outPath = OutScript(dir);
    std::FILE* f = std::fopen(outPath.c_str(), "wb");
    if (!f)
        return Fail("write error",
                    "cannot write \"" + outPath + "\"" +
                        (ec ? " (" + ec.message() + ")" : std::string()));

    Qc q{f};
    q.Line("// mdldecompiler version " + std::string(kAppVersion));
    q.Line("// " + in);
    q.Blank();
    STAGE(WriteHeader, q, m);
    STAGE(WriteMaterials, q, m);

    // stock has no top-level flex/eye commands - they are $model options, so
    // capture them here and let WriteBodyParts put them in the block.
    pulse::fatal::g_stage = "MeshNames";
    const std::vector<std::vector<std::string>> meshNames = MeshNames(m);
    pulse::fatal::g_stage = "BuildFlexRig";
    const FlexRig rig = BuildFlexRig(m);
    const std::string faceMesh = FaceMesh(m, meshNames);
    const std::vector<std::string> rigMeshes = RigMeshes(m, rig, meshNames);
    std::string faceBody;
    if (g_studiomdl) {
        q.sink = &faceBody;
        // Suppress stock's auto DMX rules so the explicit controllers/rules below are
        // not double-registered. Must lead the block, before any eyelid command.
        const fm::mstudioflexcontroller_t* fc = m.At<fm::mstudioflexcontroller_t>(
            m.buf.data(), m.hdr->flexcontrollerindex, m.hdr->numflexcontrollers);
        if (fc && m.hdr->numflexcontrollers > 0)
            q.Line("noautodmxrules");
        STAGE(WriteEyes, q, m, faceMesh);
        STAGE(WriteFlexes, q, m, rig, rigMeshes);
        q.sink = nullptr;
        faceBody.erase(0, faceBody.find_first_not_of('\n'));
    }
    pulse::fatal::g_stage = "WriteBodyParts";
    WriteBodyParts(q, m, meshNames, faceBody);

    // $lod / $shadowlod, right after the bodygroups. The meshes are written
    // first so the blocks only name files that exist. LOD 0 is the root the
    // loader makes on its own and has no block; a negative switch is the shadow LOD.
    std::printf("\nmeshes:\n");
    pulse::fatal::g_stage = "WriteRenderMeshes";
    const auto tMesh0 = Clock::now();
    const std::vector<LodInfo> lods = WriteRenderMeshes(m, in, dir, meshNames, rig);
    const auto tMesh1 = Clock::now();
    // The LOD meshes come out of the .vvd already rigged, so stock must not
    // re-derive their weights from LOD 0 the way an authored LOD needs.
    if (g_studiomdl && lods.size() > 1) {
        q.Blank();
        q.Line("// $skinnedlods  // Alien Swarm and newer");
    }
    for (size_t l = 1; l < lods.size(); ++l) {
        q.Blank();
        // $shadowlod eats whatever is left on its line as a switch value, so its
        // '{' has to go on the next one. $lod wants the opposite - inline.
        if (lods[l].switchPoint < 0.0f) {
            q.Line("$shadowlod");
            q.Line("{");
        } else {
            q.Line("$lod " + F(lods[l].switchPoint) + " {");
        }
        const std::vector<std::string>& removed = lods[l].removedModels;
        for (const std::vector<std::string>& part : meshNames)
            for (const std::string& name : part) {
                if (name.empty()) continue;

                // stock matches the source by filename, not by model name
                const std::string model = g_studiomdl ? MeshFile(name) : name;
                if (std::find(removed.begin(), removed.end(), name) != removed.end())
                    q.Line("    removemodel \"" + model + "\"");
                else
                    q.Line("    replacemodel \"" + model + "\" \"" +
                           MeshFile(name + "_lod" + std::to_string(l)) + "\"");
            }
        for (const auto& r : lods[l].materialReplacements)
            q.Line("    replacematerial \"" + r.first + "\" \"" + r.second + "\"");

        // A bone whose LOD-use flag is clear at this LOD was collapsed into its
        // parent (bonetreecollapse/replacebone); reconstruct it as replacebone.
        const fm::mstudiobone_t* bones =
            m.At<fm::mstudiobone_t>(m.buf.data(), m.hdr->boneindex, m.hdr->numbones);
        const std::vector<std::string> boneNames = BoneNames(m);
        const int32_t lodBit = fm::BONE_USED_BY_VERTEX_LOD0 << l;
        for (int b = 0; bones && b < m.hdr->numbones; ++b)
            if (bones[b].parent >= 0 && !(bones[b].flags & lodBit))
                q.Line("    replacebone \"" + boneNames[b] + "\" \"" +
                       boneNames[bones[b].parent] + "\"");

        q.Line(lods[l].usesFacial ? "    facial" : "    nofacial");
        q.Line("}");
    }

    if (!g_studiomdl) {
        STAGE(WriteEyes, q, m, std::string());
        STAGE(WriteFlexes, q, m, rig, rigMeshes);
    }
    STAGE(WriteSkins, q, m);
    STAGE(WriteAttachments, q, m);

    // A category the joints file carries is not written again in raw form.
    JointsInfo joints;
    if (g_datamodeljoints) {
        std::printf("\njoints:\n");
        pulse::fatal::g_stage = "WriteJointsDmx";
        const std::string jointsName = BaseName(dir) + "_joints";
        joints = WriteJointsDmx(m, dir, jointsName, std::strcmp(Archetype(m), "general") == 0);
        if (!joints.written) {
            joints = JointsInfo();
        } else {
            q.Blank();
            if (joints.namedHitboxes)
                q.Line("// " + std::to_string(joints.namedHitboxes) +
                       " hitbox name(s) are lost - a DMX hitbox has no name");
            std::string line = "$datamodeljoints \"" + MeshFile(jointsName) + "\"";
            if (joints.jiggle)
                line += " jigglebones";
            if (joints.procedural)
                line += " proceduralbones";
            if (joints.hitboxes)
                line += " hitboxes";
            q.Line(line);
        }
    }

    if (!joints.hitboxes)
        STAGE(WriteHitboxes, q, m);
    STAGE(WriteBones, q, m);
    STAGE(WriteBoneMerges, q, m);
    // stock has neither $driverbone nor $driveraimat - only the .vrd file form
    if (!joints.procedural && g_studiomdl) {
        STAGE(WriteProceduralBones, q, m, dir);
    } else if (!joints.procedural) {
        STAGE(WriteDriverBones, q, m);
        STAGE(WriteAimAtBones, q, m);
    }
    if (!joints.jiggle)
        STAGE(WriteJiggleBones, q, m);
    STAGE(WriteAnimBlocks, q, m, in);
    STAGE(WritePoseParams, q, m);
    STAGE(WriteIk, q, m);
    STAGE(WriteWeightLists, q, m);
    STAGE(WriteAnimations, q, m);
    STAGE(WriteSequences, q, m);
    STAGE(WriteIncludeModels, q, m);
    const auto tPhys0 = Clock::now();
    STAGE(WritePhysics, q, m, in, dir);
    const auto tPhys1 = Clock::now();
    STAGE(WriteKeyValues, q, m);
    std::fclose(f);

    if (h.numlocalanim > 0)
        std::printf("\nanimations:\n");
    const auto tAnim0 = Clock::now();
    if (!g_noanim)
        STAGE(WriteAnimationFiles, m, in, dir);
    const auto tAnim1 = Clock::now();
    STAGE(RecordAnimationData, m, dir);

    if (g_declareseq)
        STAGE(WriteDeclareSequenceFile, m, dir);

    pulse::fatal::g_stage = "done";
    std::printf("\nwrote %s\n", outPath.c_str());
    RecordOutput(outPath);

    if (pulse::perf::g_enabled) {
        pulse::perf::Record("total", "read", ms(t0, tRead));
        pulse::perf::Record("total", "mesh dmx write", ms(tMesh0, tMesh1));
        pulse::perf::Record("total", "physics write", ms(tPhys0, tPhys1));
        pulse::perf::Record("total", "animation write", ms(tAnim0, tAnim1));
        pulse::perf::Record("total", "whole decompile", ms(t0, Clock::now()));
    }
    return 0;
}

} // namespace

int RunDecompile(int argc, char** argv) {
    pulse::fatal::g_stage = "command line";
    std::vector<std::string> inputs;
    const char* outDir = nullptr;
    int forceVersion = 0;
    std::string dmxEncoding = "binary";
    int dmxModel = 15;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-outdir") == 0 && i + 1 < argc)
            outDir = argv[++i];
        else if (std::strcmp(argv[i], "-nodecompiledfolder") == 0)
            g_nodecompiledfolder = true;
        else if (std::strcmp(argv[i], "-forceversion") == 0 && i + 1 < argc)
            forceVersion = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-dmxencoding") == 0 && i + 1 < argc)
            dmxEncoding = argv[++i];
        else if (std::strcmp(argv[i], "-dmxmodel") == 0 && i + 1 < argc)
            dmxModel = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-smdanimation") == 0)
            SetAnimFormat(true);
        else if (std::strcmp(argv[i], "-newcommands") == 0)
            g_studiomdl = false;
        else if (std::strcmp(argv[i], "-studiomdl") == 0)
            g_studiomdl = true; // now the default; still accepted so old runs work
        else if (std::strcmp(argv[i], "-nomesh") == 0)
            g_nomesh = true;
        else if (std::strcmp(argv[i], "-noanimation") == 0)
            g_noanim = true;
        else if (std::strcmp(argv[i], "-declaresequence") == 0)
            g_declareseq = true;
        else if (std::strcmp(argv[i], "-datamodeljoints") == 0)
            g_datamodeljoints = true;
        else if (std::strcmp(argv[i], "-pause") == 0)
            pulse::fatal::g_pause = true;
        else if (std::strcmp(argv[i], "-perfmetrics") == 0)
            pulse::perf::g_enabled = true;
        else
            inputs.push_back(argv[i]);
    }
    if (inputs.empty())
        return Usage();
    if (const char* err = SetDmxOutput(dmxEncoding, dmxModel))
        return Fail("command line", err);

    // a folder input expands to the models under it; everything is collected
    // before the first decompile, so the output folders it makes are not rescanned
    std::vector<std::pair<std::string, std::string>> files; // {mdl path, input root; "" = direct file}
    for (const std::string& in : inputs) {
        std::error_code ec;
        if (std::filesystem::is_directory(in, ec)) {
            std::vector<std::string> found;
            CollectMdl(in, found);
            for (const std::string& f : found)
                files.emplace_back(f, in);
        } else {
            files.emplace_back(in, std::string());
        }
    }
    if (files.empty())
        return Fail("command line", "no .mdl files found");

    // one bad model must not end a batch, so each is guarded on its own
    int failed = 0;
    for (size_t i = 0; i < files.size(); ++i) {
        if (files.size() > 1)
            std::printf("\n===== [%zu/%zu] =====\n", i + 1, files.size());
        int rc;
        try {
            rc = DecompileOne(files[i].first, files[i].second, outDir, forceVersion);
        } catch (...) {
            rc = FailCaught();
        }
        failed += rc != 0;

        if (pulse::api::Active()) {
            std::string record = "{\"path\":" + pulse::api::String(AbsolutePath(files[i].first)) +
                                 ",\"success\":" + (rc == 0 ? "true" : "false");
            if (rc == 0) {
                const std::string script = OutScript(OutFolder(files[i].first, files[i].second, outDir));
                record += ",\"script\":" + pulse::api::String(AbsolutePath(script));
            }
            pulse::api::Record("model", record + "}");
        }
    }
    if (files.size() > 1)
        std::printf("\n%zu of %zu decompiled, %d failed\n", files.size() - failed, files.size(),
                    failed);
    pulse::perf::Report();
    return failed ? 1 : 0;
}

void mdldecompiler::RecordOutput(const std::string& path) {
    if (pulse::api::Active())
        pulse::api::Record("output", "{\"path\":" + pulse::api::String(AbsolutePath(path)) + "}");
}

// An -api decompile request carries the ordinary command line: inputs and switches.
static int RunApi(char* program) {
    pulse::api::Begin("mdldecompiler");
    const nlohmann::json request = pulse::api::ReadRequest();
    const std::string method = request.at("method").get<std::string>();
    pulse::api::Record("capability", "{\"api\":2,\"decompile\":1,\"outputs\":1,\"animation\":1}");

    if (method == "capabilities") {
        pulse::api::CheckMembers(request, {});
        return 0;
    }
    if (method != "decompile")
        throw std::runtime_error("Unknown API method \"" + method + "\"");

    pulse::api::CheckMembers(request, {"arguments"});
    std::vector<std::string> values = pulse::api::GetStrings(request, "arguments");
    std::vector<char*> arguments{program};
    for (std::string& value : values) {
        if (value.empty() || value.find('\0') != std::string::npos)
            throw std::runtime_error("API arguments must be non-empty and contain no NUL");
        if (value == "-pause")
            throw std::runtime_error("-pause is not available through the API");
        arguments.push_back(value.data());
    }
    return RunDecompile(static_cast<int>(arguments.size()), arguments.data());
}

int main(int argc, char** argv) {
    const bool api = argc == 2 && std::strcmp(argv[1], "-api") == 0;
    // progress lines are useless if they sit in the CRT buffer until exit -
    // MSVC has no line buffering (_IOLBF == _IOFBF), so go unbuffered
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    pulse::fatal::Install();
    if (!api) PrintHeader();

    // a malformed .mdl walks the writers off the end of an array as often as it
    // trips a check, so the footer names the writer that died
    int rc;
    try {
        rc = api ? RunApi(argv[0]) : RunDecompile(argc, argv);
    } catch (...) {
        rc = FailCaught();
    }

    if (api && pulse::api::Active()) pulse::api::Finish(rc);
    pulse::fatal::PauseIfAsked();
    return rc;
}
