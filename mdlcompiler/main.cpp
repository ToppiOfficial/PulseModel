// mdlcompiler - Source engine model compiler (.mdl/.vvd/.vtx/.phy).
//
// Usage:
//   mdlcompiler <file.qc|file.mdlasm> [-game <dir>] [-pause]
//   mdlcompiler -renamemdl <file.mdl> <new $modelname> [-game <dir>] [-move]

#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <new>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "compile/compile.h"
#include "common/api.h"
#include "fatalerror.h"
#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "pathcompat.h"
#include "perf.h"
#include "pulselimits.h"
#include "mdlasm/mdlasmdoc.h"
#include "mdlasm/mdlasmload.h"
#include "qc/qcloader.h"
#include "rename.h"
#include "write/writer.h"

#include <nlohmann/json.hpp>

// Defined by CMake from TOOL_VERSION, same value the .exe version resource gets.
static constexpr const char* kAppVersion = PULSEMODEL_VERSION;
static constexpr const char* kScriptFormats = ".qc or .mdlasm";

static int Fail(const char* what, const std::string& detail) {
    pulse::diag::RecordFatal(detail);
    return pulse::fatal::Fail(what, detail);
}
static const char*& g_stage = pulse::fatal::g_stage;

static void PrintHeader() {
    std::printf("-------------------------------\n");
    std::printf("PulseModel [Model Compiler]\n");
    std::printf("version:   %s (model version %d)\n", kAppVersion, pulse::limits::kStudioVersion);
    std::printf("developer: Toppi\n");
    std::printf("-------------------------------\n");
}

static int Usage() {
    std::printf("usage: mdlcompiler <%s> [-game <dir>]\n", kScriptFormats);
    std::printf("       mdlcompiler -renamemdl <file.mdl> <new $modelname> [-game <dir>] [-move]\n");
    std::printf("\n");
    std::printf("  -renamemdl <file.mdl> <new $modelname>\n");
    std::printf("                write a compiled model under a new name, without a script.\n");
    std::printf("                The name is relative to models/; -game picks that folder.\n");
    std::printf("                Existing files are replaced; -move removes the originals\n");
    std::printf("  -api          read a versioned integration request from stdin\n");
    std::printf("  -game <dir>   mod dir to install into; output goes to\n");
    std::printf("                <dir>\\models\\<modelname>.mdl (-outdir is a synonym)\n");
    std::printf("  -modelname <path>   overrides $modelname\n");
    std::printf("  -vtxformat <0|1>\n");
    std::printf("                .vtx layout, overriding the script's $vtxformat.\n");
    std::printf("                0 = legacy (TF2/L4D2/GMod/HL2), 1 = full (SFM/CS:GO/ASW)\n");
    std::printf("  -dx80         also write the DirectX 8 .dx80.vtx output (also $dx80).\n");
    std::printf("                dx80 is only written when the vtx format is 0\n");
    std::printf("  -includesearchdir <dir>\n");
    std::printf("                extra fallback dir for $include, searched after any\n");
    std::printf("                $addincludesearchdir; repeatable\n");
    std::printf("  -filesearchdir <dir>\n");
    std::printf("                extra fallback dir for source files, searched after\n");
    std::printf("                any $addsearchdir; repeatable\n");
    std::printf("  -tempcontent <dir>   synonym for -filesearchdir\n");
    std::printf("  -defvar <name> <value>\n");
    std::printf("                define a .qc script variable ($name$) before the\n");
    std::printf("                script runs; repeatable. The script cannot override it\n");
    std::printf("  -striplods    ignore all $lod and $shadowlod commands\n");
    std::printf("  -forcewritevertexdata\n");
    std::printf("                save .vvd/.vtx even when the model has no geometry;\n");
    std::printf("                same as $forcewritevertexdata in the script\n");
    std::printf("  -ignorealwayscollapse\n");
    std::printf("                ignore every $alwayscollapse bone in the script\n");
    std::printf("  -fitboneweights [poses]\n");
    std::printf("                refit the 3 kept weights of vertices with 4+ influences to\n");
    std::printf("                match the full skin over [poses] random poses; on by default\n");
    std::printf("                (2048), 0 keeps the top 3 weights. Overrides $fitboneweights\n");
    std::printf("  -flexopt auto|on|off\n");
    std::printf("                split each flexed material into a flexed mesh and a static\n");
    std::printf("                mesh so the flex cache is not overrun. auto (default) only\n");
    std::printf("                splits over budget. Overrides $flexoptimize\n");
    std::printf("  -minlod <lod> discard higher-detail LODs and promote this LOD to root;\n");
    std::printf("                overrides $minlod in the script\n");
    std::printf("  -definebones  print the compiled skeleton as $definebone lines and stop\n");
    std::printf("  -verify       compile the model without writing output files\n");
    std::printf("  -legacysequencebounds   calculate sequence bounds by skinning every vertex\n");
    std::printf("  -dumpmaterials print the names of materials used by the model\n");
    std::printf("  -pause        wait for a keypress before exiting (drag-and-drop runs)\n");
    std::printf("  -perfmetrics  print wall time in ms for each stage of the compile\n");
    return 1;
}

// definebones: dump the final bone table in $definebone form so it can be pasted back into the
// script and pin the skeleton. Both sextets are the compiled matrices, so the second one marks
// every bone pre-aligned - a re-compile must not realign an already-realigned rig.
static void DumpDefineBones(const pulse::compile::CompiledModel& model) {
    std::printf("\n--- $definebone (%zu bones) ---------------------------------\n\n",
                model.bones.size());
    for (const pulse::compile::Bone& b : model.bones) {
        const pulse::math::Vector3 rot = pulse::math::MatrixAnglesDeg(b.rawLocal);
        const pulse::math::Vector3 realignRot = pulse::math::MatrixAnglesDeg(b.srcRealign);
        std::printf("$definebone \"%s\" \"%s\" %f %f %f %f %f %f %f %f %f %f %f %f\n",
                    b.name.c_str(),
                    b.parent >= 0 ? model.bones[b.parent].name.c_str() : "",
                    b.rawLocal.m[0][3], b.rawLocal.m[1][3], b.rawLocal.m[2][3],
                    rot.x, rot.y, rot.z,
                    b.srcRealign.m[0][3], b.srcRealign.m[1][3], b.srcRealign.m[2][3],
                    realignRot.x, realignRot.y, realignRot.z);
    }
    std::printf("\n------------------------------------------------------------\n");
}

// An -api analyze or compile request as a command line plus unsaved buffers.
struct ApiCall {
    std::string method;
    std::vector<std::string> arguments;
    pulse::loader::ScriptFiles unsaved;
};

static ApiCall ParseApiCall(const nlohmann::json& request) {
    ApiCall call;
    call.method = request.at("method").get<std::string>();
    if (call.method == "analyze")
        pulse::api::CheckMembers(request, {"script", "arguments", "files"});
    else if (call.method == "compile") pulse::api::CheckMembers(request, {"script", "arguments"});
    else throw std::runtime_error("Unknown API method \"" + call.method + "\"");

    const std::string script = pulse::api::GetString(request, "script");
    if (script.empty()) throw std::runtime_error("API member \"script\" is required");
    call.arguments.push_back(script);
    for (std::string& argument : pulse::api::GetStrings(request, "arguments")) {
        if (argument.empty() || argument.find('\0') != std::string::npos)
            throw std::runtime_error("API arguments must be non-empty and contain no NUL");
        call.arguments.push_back(std::move(argument));
    }

    const auto files = request.find("files");
    if (files == request.end()) return call;
    if (!files->is_object()) throw std::runtime_error("API member \"files\" must be an object");
    for (const auto& file : files->items()) {
        if (!file.value().is_string()) throw std::runtime_error("API file text must be a string");
        if (!pulse::FilePath(file.key()).is_absolute())
            throw std::runtime_error("API file path \"" + file.key() + "\" must be absolute");
        call.unsaved.emplace_back(file.key(), file.value().get<std::string>());
    }
    return call;
}

static int RunCompile(int argc, char** argv, const ApiCall* api = nullptr) {
    if (argc < 2)
        return Usage();

    g_stage = "command line";
    const char* script = nullptr;
    std::string outdir;
    std::string modelname; // -modelname: overrides the script's $modelname
    int vtxFormat = -1; // unset; otherwise wins over the script's $vtxformat
    bool dx80 = false; // -dx80: force .dx80.vtx output, overriding the script
    int launchMinLod = -1;
    bool stripLods = false;
    bool forceWriteVertexData = false;
    int fitBoneWeights = -1; // -fitboneweights pose count; -1 = not given
    bool ignoreAlwaysCollapse = false;
    int flexOpt = -1; // -flexopt mode as a FlexOptimize value; -1 = not given
    bool legacySequenceBounds = false;
    bool definebones = false;
    bool verify = false;
    bool dumpMaterials = false;
    const bool dumpDependencies = api && api->method == "compile";
    const bool analyze = api && api->method == "analyze";
    pulse::dependencies::g_enabled = dumpDependencies || analyze;
    pulse::dependencies::g_hashes = !analyze;
    pulse::dependencies::g_keepGoing = analyze;
    pulse::loader::ScriptVars defvars;
    pulse::loader::SearchDirs includeDirs, fileDirs;
    for (int i = 1; i < argc; ++i) {
        // -game is studiomdl's name for it: the mod dir the model installs
        // into. The writer already roots output at <dir>/models, so it is the
        // same value as -outdir.
        if ((std::strcmp(argv[i], "-game") == 0 || std::strcmp(argv[i], "-outdir") == 0) &&
            i + 1 < argc) {
            outdir = argv[++i];
        } else if (std::strcmp(argv[i], "-modelname") == 0) {
            if (i + 1 >= argc)
                return Fail("bad option", "-modelname needs a model path");
            modelname = argv[++i];
        } else if (std::strcmp(argv[i], "-defvar") == 0) {
            // a .qc $definevariable, set from the launch line and pinned
            if (i + 2 >= argc)
                return Fail("bad option", "-defvar needs two arguments: <name> <value>");
            defvars.emplace_back(argv[i + 1], argv[i + 2]);
            i += 2;
        } else if (std::strcmp(argv[i], "-includesearchdir") == 0) {
            if (i + 1 >= argc)
                return Fail("bad option", "-includesearchdir needs a directory");
            includeDirs.emplace_back(argv[++i]);
        } else if (std::strcmp(argv[i], "-filesearchdir") == 0 ||
                   std::strcmp(argv[i], "-tempcontent") == 0) {
            if (i + 1 >= argc)
                return Fail("bad option", std::string(argv[i]) + " needs a directory");
            fileDirs.emplace_back(argv[++i]);
        } else if (std::strcmp(argv[i], "-vtxformat") == 0 && i + 1 < argc) {
            vtxFormat = std::atoi(argv[++i]);
            if (vtxFormat != 0 && vtxFormat != 1)
                return Fail("bad option", std::string("-vtxformat must be 0 or 1, got \"") +
                                              argv[i] + "\"");
        } else if (std::strcmp(argv[i], "-minlod") == 0) {
            if (i + 1 >= argc)
                return Fail("bad option", "-minlod needs a non-negative LOD index");
            const std::string value = argv[++i];
            try {
                size_t used = 0;
                launchMinLod = std::stoi(value, &used);
                if (used != value.size() || launchMinLod < 0)
                    throw std::invalid_argument("invalid LOD index");
            } catch (const std::exception&) {
                return Fail("bad option", "-minlod needs a non-negative LOD index, got \"" +
                                              value + "\"");
            }
        } else if (std::strcmp(argv[i], "-dx80") == 0) {
            dx80 = true;
        } else if (std::strcmp(argv[i], "-striplods") == 0) {
            stripLods = true;
        } else if (std::strcmp(argv[i], "-forcewritevertexdata") == 0) {
            forceWriteVertexData = true;
        } else if (std::strcmp(argv[i], "-ignorealwayscollapse") == 0) {
            ignoreAlwaysCollapse = true;
        } else if (std::strcmp(argv[i], "-flexopt") == 0) {
            const std::string value = i + 1 < argc ? argv[++i] : "";
            if (value == "auto") flexOpt = static_cast<int>(pulse::compile::FlexOptimize::Auto);
            else if (value == "on") flexOpt = static_cast<int>(pulse::compile::FlexOptimize::On);
            else if (value == "off") flexOpt = static_cast<int>(pulse::compile::FlexOptimize::Off);
            else return Fail("bad option", "-flexopt needs auto, on or off, got \"" + value + "\"");
        } else if (std::strcmp(argv[i], "-fitboneweights") == 0) {
            fitBoneWeights = pulse::limits::kWeightFitPoses;
            if (i + 1 < argc && std::isdigit(static_cast<unsigned char>(argv[i + 1][0]))) {
                const std::string value = argv[++i];
                try {
                    size_t used = 0;
                    fitBoneWeights = std::stoi(value, &used);
                    if (used != value.size() || fitBoneWeights < 0 ||
                        fitBoneWeights > pulse::limits::kMaxWeightFitPoses)
                        throw std::invalid_argument("invalid pose count");
                } catch (const std::exception&) {
                    return Fail("bad option", "-fitboneweights needs a pose count from 0 to " +
                                                  std::to_string(pulse::limits::kMaxWeightFitPoses) +
                                                  ", got \"" + value + "\"");
                }
            }
        } else if (std::strcmp(argv[i], "-definebones") == 0) {
            if (api) return Fail("bad API option", std::string("standalone-only option ") + argv[i]);
            definebones = true;
        } else if (std::strcmp(argv[i], "-verify") == 0) {
            if (api) return Fail("bad API option", std::string("standalone-only option ") + argv[i]);
            verify = true;
        } else if (std::strcmp(argv[i], "-legacysequencebounds") == 0) {
            legacySequenceBounds = true;
        } else if (std::strcmp(argv[i], "-dumpmaterials") == 0) {
            if (api) return Fail("bad API option", std::string("standalone-only option ") + argv[i]);
            dumpMaterials = true;
        } else if (std::strcmp(argv[i], "-perfmetrics") == 0) {
            pulse::perf::g_enabled = true;
        } else if (std::strcmp(argv[i], "-pause") == 0) {
            if (api) return Fail("bad API option", std::string("standalone-only option ") + argv[i]);
            pulse::fatal::g_pause = true;
        } else if (argv[i][0] == '-') {
            if (api) return Fail("bad API option", argv[i]);
            // studiomdl GUI front ends pass switches we do not have (-nop4,
            // -verbose, ...). Warn and carry on rather than refusing to run.
            pulse::diag::Warnf("ignoring unknown option: %s\n", argv[i]);
        } else if (!script || pulse::loader::IsQcScriptPath(argv[i])) {
            // an ignored option may have eaten a value we now see as
            // positional, so a real script extension always wins
            script = argv[i];
        }
    }
    if (!script)
        return Usage();

    std::printf("Compiling: %s\n", script);

    using Clock = std::chrono::steady_clock;
    const bool timing = pulse::perf::g_enabled;
    auto t0 = Clock::now();
    auto ms = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };

    const bool assembly = pulse::loader::IsMdlAsmPath(script);
    if (!assembly && !pulse::loader::IsQcScriptPath(script))
        return Fail("unsupported script", std::string(script) +
                                              ": only " + kScriptFormats + " files are supported");

    std::string err;
    pulse::compile::CompileInput input;
    // pre-seeded so a script without $modelname still loads under -modelname
    input.outname = modelname;
    input.stripLods = stripLods;
    g_stage = "script load";
    bool loaded;
    if (assembly && analyze) {
        // A model assembly is binary, so analyze only checks that it decodes.
        pulse::dependencies::Note(script, pulse::dependencies::Kind::Script);
        try {
            pulse::mdlasm::LoadDocument(script);
            loaded = true;
        } catch (const std::exception& error) {
            err = std::string(script) + ": " + error.what();
            loaded = false;
        }
    } else if (assembly) {
        loaded = pulse::loader::LoadMdlAsm(script, input, &err);
    } else {
        loaded = pulse::loader::LoadQcScript(script, input, &err, defvars, includeDirs, fileDirs,
                                             api ? &api->unsaved : nullptr);
    }
    if (analyze) pulse::dependencies::Print(loaded);
    if (!loaded)
        return Fail("script error", err);
    if (analyze) return 0;
    auto tLoad = Clock::now();
    // The launch options win over what the script set.
    const auto applyOptions = [&](pulse::compile::CompileInput& in) {
        in.legacySequenceBounds = legacySequenceBounds;
        if (forceWriteVertexData)
            in.forceWriteVertexData = true;
        if (fitBoneWeights >= 0)
            in.fitBoneWeightPoses = fitBoneWeights;
        if (flexOpt >= 0)
            in.flexOptimize = static_cast<pulse::compile::FlexOptimize>(flexOpt);
        if (ignoreAlwaysCollapse)
            in.alwaysCollapse.clear();
        if (stripLods)
            in.minLod = 0;
        else if (launchMinLod >= 0)
            in.minLod = launchMinLod;
        if (!modelname.empty()) {
            // -modelname wins over $modelname; extension stripped the same way
            const size_t dot = modelname.find_last_of('.');
            const size_t sep = modelname.find_last_of("/\\");
            in.outname = (dot != std::string::npos && (sep == std::string::npos || dot > sep))
                             ? modelname.substr(0, dot)
                             : modelname;
        }
    };
    applyOptions(input);
    if (!modelname.empty()) {
        for (const pulse::compile::FirstPersonLegs& legs : input.firstPersonLegs)
            if (pulse::compile::SameModelName(legs.outname, input.outname))
                return Fail("bad option", legs.label + ": the model has the same name as the main model");
    }
    if (vtxFormat >= 0)
        input.vtxArchetype = vtxFormat;
    if (dx80)
        input.dx80 = true;

    pulse::compile::CompiledModel model;
    g_stage = "compile";
    if (!pulse::compile::Compile(input, model, &err))
        return Fail("compile error", err);
    auto tCompile = Clock::now();

    if (dumpMaterials) {
        std::printf("Used materials:\n");
        for (int texture : model.mats->materialToTexture)
            std::printf("  %s\n", model.mats->textures[texture].name.c_str());
    }

    if (definebones) {
        g_stage = "definebones";
        DumpDefineBones(model);
        return 0;
    }

    // dx80 is opt-in ($dx80 / -dx80) and only ships with the legacy archetype;
    // Alien Swarm+ (archetype 1) dropped DirectX 8.
    const bool legacyVtx = input.vtxArchetype == 0;
    const bool writeDx80 = legacyVtx && input.dx80;
    const auto write = [&](pulse::compile::CompiledModel& written) {
        g_stage = "write";
        return verify || pulse::writer::WriteModelFiles(written, outdir, legacyVtx, writeDx80, &err);
    };
    if (!write(model))
        return Fail("write error", err);
    for (const pulse::compile::FirstPersonLegs& entry : input.firstPersonLegs) {
        g_stage = "first person legs";
        // A scale is baked in as the sources load, so legs with their own come from another compile of the model.
        pulse::compile::CompileInput scaledInput;
        pulse::compile::CompiledModel scaledModel;
        if (entry.ownScale) {
            std::printf("Compiling %s at its own scale\n", entry.label.c_str());
            const pulse::diag::Quiet quiet;
            scaledInput.outname = modelname;
            scaledInput.stripLods = stripLods;
            if (!pulse::loader::LoadMdlAsm(script, scaledInput, &err, entry.ownScale))
                return Fail("script error", err);
            applyOptions(scaledInput);
            if (!pulse::compile::Compile(scaledInput, scaledModel, &err))
                return Fail("compile error", err);
        }

        pulse::compile::CompiledModel legs =
            entry.ownScale ? pulse::compile::MakeFirstPersonLegs(scaledModel, scaledInput, entry)
                           : pulse::compile::MakeFirstPersonLegs(model, input, entry);
        if (!write(legs))
            return Fail("write error", err);
    }
    if (dumpDependencies)
        pulse::dependencies::Print();
    auto tWrite = Clock::now();
    g_stage = "done";

    // lodFlag is a bit per LOD. The pool is shared, so a decimated LOD adds no
    // verts to it - only a replacemodel LOD does. Per-LOD = verts it draws.
    std::vector<size_t> lodVerts(model.scriptLods.size(), 0);
    size_t vertsPool = 0;
    for (const auto& m : model.models) {
        vertsPool += m.vertices.size();
        for (const auto& v : m.vertices)
            for (size_t l = 0; l < lodVerts.size(); l++)
                if (v.lodFlag & (1 << l)) lodVerts[l]++;
    }
    std::printf("bones: %zu | verts: %zu in .vvd\n", model.bones.size(), vertsPool);
    for (size_t l = 0; l < lodVerts.size(); l++)
        std::printf("  %s%zu: %zu verts\n",
                    model.scriptLods[l].switchValue < 0 ? "shadowlod" : "lod", l, lodVerts[l]);
    std::printf("compile time: %.2f s\n", ms(t0, tWrite) / 1000.0);

    if (timing) {
        pulse::perf::Record("total", "script load", ms(t0, tLoad));
        pulse::perf::Record("total", "compile", ms(tLoad, tCompile));
        pulse::perf::Record("total", "write", ms(tCompile, tWrite));
        pulse::perf::Record("total", "whole compile", ms(t0, tWrite));
        pulse::perf::Report();
    }
    return 0;
}

static int FindRenameFlag(int argc, char** argv) {
    for (int i = 1; i < argc; ++i)
        if (std::strcmp(argv[i], "-renamemdl") == 0) return i;
    return 0;
}

static int RunRenameModel(int argc, char** argv, int flag) {
    g_stage = "command line";
    if (flag + 2 >= argc)
        return Fail("bad option", "-renamemdl needs a .mdl file and a new model name");

    std::error_code ec;
    const std::filesystem::path source = std::filesystem::absolute(pulse::FilePath(argv[flag + 1]), ec);
    if (ec) return Fail("bad option", std::string("cannot resolve ") + argv[flag + 1] + ": " + ec.message());

    std::vector<std::string> arguments{source.generic_string(), argv[flag + 2], "-overwrite"};
    for (int i = 1; i < argc; ++i) {
        if (i >= flag && i <= flag + 2) continue;

        if (std::strcmp(argv[i], "-pause") == 0) pulse::fatal::g_pause = true;
        else arguments.emplace_back(argv[i]);
    }

    g_stage = "rename";
    std::string err;
    return pulse::rename::Run(arguments, &err) ? 0 : Fail("rename error", err);
}

int main(int argc, char** argv) {
    const bool api = argc == 2 && std::strcmp(argv[1], "-api") == 0;
    // progress lines are useless if they sit in the CRT buffer until exit -
    // MSVC has no line buffering (_IOLBF == _IOFBF), so go unbuffered
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    pulse::fatal::Install();

    if (!api) PrintHeader();

    // a leak past a stage's own error path still gets named in the footer
    int rc;
    try {
        if (api) {
            pulse::api::Begin(nullptr, kAppVersion);
            const nlohmann::json request = pulse::api::ReadRequest();

            if (request.at("method") == "catalog") {
                pulse::api::CheckMembers(request, {});
                pulse::api::Record("capability", "{\"api\":2,\"catalog\":1,\"analyze\":1,\"compile\":1,"
                                                 "\"files\":1,\"mdlasm\":1,\"diagnostics\":1,\"warnings\":1,\"branches\":1,\"dependencies\":1,"
                                                 "\"rename\":1}");
                pulse::loader::PrintCommandNames();
                rc = 0;
            } else if (request.at("method") == "rename") {
                pulse::api::CheckMembers(request, {"arguments"});
                std::string err;
                rc = pulse::rename::Run(pulse::api::GetStrings(request, "arguments"), &err)
                         ? 0 : Fail("rename error", err);
            } else {
                ApiCall call = ParseApiCall(request);
                std::vector<char*> arguments{argv[0]};
                for (std::string& value : call.arguments) arguments.push_back(value.data());
                rc = RunCompile(static_cast<int>(arguments.size()), arguments.data(), &call);
            }
        } else if (const int renameFlag = FindRenameFlag(argc, argv)) {
            rc = RunRenameModel(argc, argv, renameFlag);
        } else rc = RunCompile(argc, argv);
    } catch (const std::bad_alloc&) {
        rc = Fail("out of memory", "an allocation failed - the model may exceed available RAM");
    } catch (const std::exception& e) {
        rc = Fail("internal error", e.what());
    } catch (...) {
        rc = Fail("internal error", "unknown C++ exception");
    }

    if (api && pulse::api::Active()) pulse::api::Finish(rc);

    pulse::fatal::PauseIfAsked();
    return rc;
}
