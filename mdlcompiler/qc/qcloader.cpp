// qcloader.cpp - the .qc command table and the loader that runs a script through it. See qcloader.h.

#include "qc/qcloader.h"

#include <cctype>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "common/api.h"
#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "pathcompat.h"
#include "perf.h"
#include "script/scriptapply.h"
#include "strcompat.h"
#include "qc/qccommands.h"

namespace pulse::loader {

namespace detail {

// $forcecapsules: undocumented top-level flag in Valve's survivor QCs.
// No capsule build path exists here, so it is accepted and silently ignored.
bool CmdForceCapsules(QcReader&, const Token&) { return true; }

// ---------------------------------------------------------------------------
// Command table - the whole supported surface. Add, rename or drop a line and
// the language changes; nothing else needs touching.
// ---------------------------------------------------------------------------

struct Command {
    const char* name;
    bool (*fn)(QcReader&, const Token&);
};

constexpr Command kCommands[] = {
    {"$break", CmdBreak},
    {"$assert", CmdAssert},
    {"$qcassert", CmdQcAssert},
    {"$print", CmdPrint},
    {"$definevariable", CmdDefineVariable},
    {"$redefinevariable", CmdRedefineVariable},
    {"$definemacro", CmdDefineMacro},
    {"$endmacro", CmdEndMacroOutside},
    {"$if", CmdIf},
    {"$ifdef", CmdIfdef},
    {"$ifndef", CmdIfndef},
    {"$elif", CmdElifOutside},
    {"$else", CmdElifOutside},
    {"$switch", CmdSwitch},
    {"$case", CmdCaseOutside},
    {"$default", CmdCaseOutside},
    {"$addincludesearchdir", CmdAddIncludeSearchDir},
    {"$pushd", CmdPushD},
    {"$popd", CmdPopD},
    {"$addsearchdir", CmdAddSearchDir},
    {"$modelname", CmdModelName},
    {"$rendermesh", CmdRenderMesh},
    {"$rendermeshcmdlist", CmdRenderMeshCmdList},
    {"$modelgroup", CmdModelGroup},
    {"$body", CmdLegacyBody},
    {"$bodygroup", CmdLegacyBody},
    {"$model", CmdModel},
    {"$modelgrouppreset", CmdModelGroupPreset},
    {"$bodygrouppreset", CmdModelGroupPreset},
    {"$datamodeljoints", CmdDataModelJoints},
    {"$datamodelflexes", CmdDataModelFlexes},
    {"$datamodelphysics", CmdDataModelPhysics},
    {"$wrinklescale", CmdWrinkleScale},
    {"$animation", CmdAnimation},
    {"$bindposeanimation", CmdBindPoseAnimation},
    {"$declareanimation", CmdDeclareAnimation},
    {"$sequence", CmdSequence},
    {"$bindposesequence", CmdBindPoseSequence},
    {"$declaresequence", CmdDeclareSequence},
    {"$append", CmdAppend},
    {"$prepend", CmdPrepend},
    {"$continue", CmdContinue},
    {"$includemodel", CmdIncludeModel},
    {"$cmdlist", CmdCmdList},
    {"$defaultfps", CmdDefaultFps},
    {"$motionrollback", CmdMotionRollback},
    {"$nosequence", CmdNoSequence},
    {"$defaultfadein", CmdDefaultFadeIn},
    {"$defaultfadeout", CmdDefaultFadeOut},
    {"$lcaseallsequences", CmdLCaseAllSequences},
    {"$allowactivityname", CmdAllowActivityName},
    {"$sectionframes", CmdSectionFrames},
    {"$animblocksize", CmdAnimBlockSize},
    {"$bonesaveframe", CmdBoneSaveFrame},
    {"$poseparameter", CmdPoseParameter},
    {"$ikchain", CmdIkChain},
    {"$ikautoplaylock", CmdIkAutoplayLock},
    {"$weightlist", CmdWeightList},
    {"$defaultweightlist", CmdDefaultWeightList},
    {"$modelarchetype", CmdModelArchetype},
    {"$staticprop", CmdStaticProp},
    {"$simpleprop", CmdSimpleProp},
    {"$autocenter", CmdAutoCenter},
    {"$forcewritevertexdata", CmdForceWriteVertexData},
    {"$fitboneweights", CmdFitBoneWeights},
    {"$flexoptimize", CmdFlexOptimize},
    {"$vtxformat", CmdVtxFormat},
    {"$dx80", CmdDx80},
    {"$modelbudget", CmdModelBudget},
    {"$setbindpose", CmdSetBindPose},
    {"$setflex", CmdSetFlex},
    {"$renderpass", CmdRenderPass},
    {"$opaque", CmdOpaque},
    {"$mostlyopaque", CmdMostlyOpaque},
    {"$surfaceprop", CmdSurfaceProp},
    {"$contents", CmdContents},
    {"$jointcontents", CmdJointContents},
    {"$jointsurfaceprop", CmdJointSurfaceProp},
    {"$keyvalues", CmdKeyValues},
    {"$collisiontext", CmdCollisionText},
    {"$boneflexdriver", CmdBoneFlexDriver},
    {"$flexcontroller", CmdFlexController},
    {"$flex2way", CmdFlex2Way},
    {"$flexnway", CmdFlexNWay},
    {"$flexlocalvar", CmdFlexLocalVar},
    {"$flexrule", CmdFlexRule},
    {"$flexcorrective", CmdFlexCorrective},
    {"$flexdominate", CmdFlexDominate},
    {"$morphsplitstereo", CmdMorphSplitStereo},
    {"$renamemorph", CmdRenameMorph},
    {"$flexcullmethod", CmdFlexCullMethod},
    {"$animationcullmethod", CmdAnimationCullMethod},
    {"$eyeball", CmdEyeball},
    {"$mouth", CmdMouth},
    {"$eyelid", CmdEyelid},
    {"$skiptransition", CmdSkipTransition},
    {"$calctransitions", CmdCalcTransitions},
    {"$transformmodel", CmdTransformModel},
    {"$origin", CmdOrigin},
    {"$scale", CmdScale},
    {"$upaxis", CmdUpAxis},
    {"$attachment", CmdAttachment},
    {"$declareattachment", CmdDeclareAttachment},
    {"$hboxset", CmdHitboxSet},
    {"$hbox", CmdHboxOutsideSet},
    {"$hgroup", CmdHGroup},
    {"$renamehboxset", CmdRenameHboxSet},
    {"$bonecullmethod", CmdBoneCullMethod},
    {"$collapsebones", CmdCollapseBones}, // does nothing, collapse is already on by default
    {"$physicsmodel", CmdPhysicsModel},
    {"$collisionmodel", CmdCollisionModel},
    {"$collisionjoints", CmdCollisionJoints},
    {"$physicsshape", CmdPhysicsOutsideModel},
    {"$physicsjoint", CmdPhysicsOutsideModel},
    {"$physicsmarkup", CmdPhysicsOutsideModel},
    {"$physicscollide", CmdPhysicsOutsideModel},
    {"$physicsnocollide", CmdPhysicsOutsideModel},
    {"$assumeworldspace", CmdPhysicsOutsideModel},
    {"$jigglebone", CmdJiggleBone},
    {"$driverbone", CmdDriverBone},
    {"$driveraimat", CmdDriverAimAt},
    {"$proceduralbones", CmdProceduralBones},
    {"$realignbones", CmdRealignBones},
    {"$lockbonelengths", CmdLockBoneLengths},
    {"$limitrotation", CmdLimitRotation},
    {"$root", CmdRoot},
    {"$definebone", CmdDefineBone},
    {"$unlockdefinebones", CmdUnlockDefineBones},
    {"$bonemerge", CmdBoneMerge},
    {"$donotcollapse", CmdDoNotCollapse},
    {"$norealign", CmdNoRealign},
    {"$realignbone", CmdRealignBone},
    {"$alwayscollapse", CmdAlwaysCollapse},
    {"$hierarchy", CmdHierarchy},
    {"$heirarchy", CmdHierarchy}, // stock's misspelling, same command
    {"$ambientboost", CmdAmbientBoost},
    {"$forcecapsules", CmdForceCapsules},
    {"$donotcastshadows", CmdDoNotCastShadows},
    {"$forcephonemecrossfade", CmdForcePhonemeCrossfade},
    {"$noforcedfade", CmdNoForcedFade},
    {"$casttextureshadows", CmdCastTextureShadows},
    {"$constantdirectionallight", CmdConstantDirectionalLight},
    {"$skipboneinbbox", CmdSkipBoneInBBox},
    {"$bbox", CmdBBox},
    {"$cbox", CmdCBox},
    {"$illumposition", CmdIllumPosition},
    {"$eyeposition", CmdEyePosition},
    {"$maxeyedeflection", CmdMaxEyeDeflection},
    {"$cdmaterials", CmdCdMaterials},
    {"$renamebone", CmdRenameBone},
    {"$renamematerial", CmdRenameMaterial},
    {"$overridematerial", CmdOverrideMaterial},
    {"$collapsematerial", CmdCollapseMaterial},
    {"$texturegroup", CmdTextureGroup},
    {"$meshsortorder", CmdMeshSortOrder},
    {"$minlod", CmdMinLod},
    {"$allowrootlods", CmdAllowRootLods},
    {"$lod", CmdLod},
    {"$shadowlod", CmdLod},
    {"$lodcmdlist", CmdLodCmdList},
    {"$skinnedlods", CmdSkinnedLods}, // does nothing, LOD meshes always keep their own weights
};

static std::string SupportedList();

bool IsCommandName(const std::string& name) {
    for (const Command& k : kCommands)
        if (_stricmp(k.name, name.c_str()) == 0)
            return true;
    return false;
}

// keepGoing: moves past the failed command at `start`. Only the first error is reported
// (missing files report themselves); later ones may only follow from what was skipped.
// A command whose { never closes has no end to skip to, so that stops the read.
static bool SkipFailedCommand(QcReader& c, size_t start) {
    if (!c.keepGoing || c.abortErr)
        return false;

    c.pos = start;
    const size_t end = CommandExtent(c);
    int depth = 0;
    for (size_t i = start; i < end && i < c.toks.size(); i++) {
        if (c.toks[i].quoted) continue;
        if (c.toks[i].text == "{") depth++;
        else if (c.toks[i].text == "}" && depth > 0) depth--;
    }
    if (depth > 0) {
        if (c.hadError) c.Fail(c.toks[start].line, c.toks[start].text + ": missing closing \"}\"");
        return false;
    }

    if (!c.hadError)
        pulse::diag::RecordLastFailure();
    c.hadError = true;
    c.pos = end;
    return true;
}

bool RunCommands(QcReader& c) {
    pulse::perf::SortTag("command");
    while (!c.Eof()) {
        if (c.scriptBreak) // $break, here or in a file this one $included
            return true;
        if (c.in.stripLods && !c.toks[c.pos].quoted &&
            (_stricmp(c.toks[c.pos].text.c_str(), "$lod") == 0 ||
             _stricmp(c.toks[c.pos].text.c_str(), "$shadowlod") == 0)) {
            c.pos = CommandExtent(c);
            continue;
        }
        const size_t start = c.pos;
        bool expanded;
        { PULSE_PERF("load", "expand variables"); expanded = ExpandCommandVars(c); }
        if (!expanded) {
            if (!SkipFailedCommand(c, start))
                return false;
            continue;
        }

        const Token cmd = c.toks[c.pos];
        if (cmd.quoted || cmd.text[0] != '$')
            return c.Fail(cmd.line, "expected a $command, got \"" + cmd.text + "\"");
        c.pos++;

        const Command* found = nullptr;
        for (const Command& k : kCommands) {
            if (_stricmp(k.name, cmd.text.c_str()) == 0) {
                found = &k;
                break;
            }
        }
        if (!found) {
            // not built in - a $definemacro name is the only other thing a
            // $word at command position can be
            std::string key = cmd.text.substr(1);
            for (char& ch : key)
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            auto m = c.macros.find(key);
            if (m != c.macros.end()) {
                bool ok;
                { PULSE_PERF("load", "expand macros"); ok = ExpandMacro(c, cmd, m->second); }
                if (!ok && !SkipFailedCommand(c, start))
                    return false;
                continue;
            }
            return c.Fail(cmd.line, "unknown command \"" + cmd.text +
                                    "\" - supported: " + SupportedList());
        }
        pulse::diag::Current() = {c.Path(), cmd.line};
        bool succeeded;
        { PULSE_PERF("command", found->name); succeeded = found->fn(c, cmd); }
        c.ReportOptions(succeeded);
        if (!succeeded && !SkipFailedCommand(c, start))
            return false;
    }
    return !c.abortErr; // a hard $include error surfaces as Eof
}

static std::string SupportedList() {
    std::ostringstream os;
    for (size_t i = 0; i < std::size(kCommands); ++i) {
        if (i) os << ", ";
        os << kCommands[i].name;
    }
    return os.str();
}

} // namespace detail

using namespace detail;

void PrintCommandNames() {
    for (const Command& k : kCommands) {
        if (pulse::api::Active()) pulse::api::Record("command", "{\"name\":" + pulse::api::String(k.name) + "}");
        else std::printf("%s\n", k.name);
    }
}

bool IsQcScriptPath(const char* path)
{
    const std::string ext = pulse::FilePath(path).extension().string();
    return _stricmp(ext.c_str(), ".qc") == 0 || _stricmp(ext.c_str(), ".pulseqc") == 0;
}

bool LoadQcScript(const char* rawPath, cm::CompileInput& out, std::string* err,
                  const ScriptVars& defvars, const SearchDirs& includeDirs,
                  const SearchDirs& fileDirs, const ScriptFiles* unsaved) {
    const std::string normalizedPath = pulse::FilePath(rawPath).string();
    const char* path = normalizedPath.c_str();
    QcReader c{out};
    c.unsaved = unsaved;
    c.keepGoing = pulse::dependencies::g_keepGoing;

    const std::string* unsavedText = UnsavedText(c, normalizedPath);
    pulse::dependencies::Note(normalizedPath, pulse::dependencies::Kind::Script, unsavedText);
    std::string text;
    if (unsavedText) {
        text = *unsavedText;
    } else {
        std::ifstream f(path, std::ios::binary);
        if (!f) {
            if (err) *err = std::string("cannot open \"") + path + "\"";
            return false;
        }
        std::ostringstream buf;
        buf << f.rdbuf();
        text = buf.str();
    }
    StripUtf8Bom(text);

    c.scriptDir = fs::path(path).parent_path();
    c.curDir = c.scriptDir;
    c.sourceDirStack.push_back(c.scriptDir);
    c.file = fs::path(path).filename().string();
    c.rootFile = c.file;
    c.err = err;

    // -defvar: in effect from the first line, and pinned - a later repeat on
    // the command line just wins over the earlier one
    for (const auto& kv : defvars) {
        c.variables[kv.first].text = kv.second;
        if (!c.IsLockedVar(kv.first))
            c.lockedVars.push_back(kv.first);
    }

    auto seedDirs = [](const SearchDirs& in, std::vector<fs::path>& out) {
        for (const std::string& dir : in) {
            const fs::path path = pulse::FilePath(dir);
            const fs::path full = path.is_absolute() ? path : fs::current_path() / path;
            out.push_back(full.lexically_normal().make_preferred());
        }
    };
    seedDirs(includeDirs, c.launchIncludeDirs);
    seedDirs(fileDirs, c.launchSearchDirs);

    { PULSE_PERF("load", "tokenize");
      if (!Tokenize(text, c.file, c.Path(), c.toks, err))
          return false; }
    if (pulse::api::Active()) {
        c.apiSources.push_back(pulse::Utf8(fs::absolute(pulse::FilePath(path)).lexically_normal()));
        for (auto& token : c.toks) token.apiSource = 0;
    }

    // the root of the $include cycle check
    std::error_code ec;
    const fs::path canon = fs::weakly_canonical(path, ec);
    c.includeStack.push_back(ec ? std::string(path) : canon.string());

    out.mdlPath = rawPath;

    bool ran;
    { PULSE_PERF("load", "run commands"); ran = RunCommands(c); }
    pulse::diag::Current() = {};
    if (!ran)
        return false;
    if (c.hadError) { // already reported; the end-of-script passes would only add noise
        pulse::diag::LastFailure().recorded = true;
        if (err) *err = pulse::diag::LastFailure().message;
        return false;
    }
    PULSE_PERF("load", "finish script");
    return FinishScript(c, out, err);
}

} // namespace pulse::loader
