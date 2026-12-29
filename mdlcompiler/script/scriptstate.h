// scriptstate.h - loader state shared by the .qc loader and the .mdlasm loader.

#ifndef PULSEMODEL_SCRIPTSTATE_H
#define PULSEMODEL_SCRIPTSTATE_H

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "compile/compile.h"
#include "pathcompat.h"
#include "script/facemarkup.h"
#include "script/flexreg.h"
#include "source/dmxloader.h"
#include "source/meshedit.h"
#include "source/skeletonedit.h"
#include "source/smdloader.h"
#include "source/source.h"

namespace pulse::loader {

namespace cm = pulse::compile;
namespace lim = pulse::limits;
namespace pm = pulse::math;
namespace fs = std::filesystem;

namespace detail {

// The edits one $rendermesh { } body asks for (meshedit.h).
struct MeshEdit {
    std::string name; // the $rendermesh alias, for the load print
    source::MeshFilter filter;
    source::Vector3 importOrigin, importAngles; // .mdlasm only; PlaceSource before the edits, $scale applied
    std::vector<std::vector<source::EditMeshOperation>> editBlocks;
    std::vector<std::vector<source::EditSkeletonOperation>> skeletonBlocks;
    std::vector<std::pair<bool, size_t>> editOrder; // (is skeleton, block index), script order
    // .mdlasm Meshes band edits copied onto this mesh: per editOrder entry the reach tally the block fills
    // (ApplyEditMesh `reached`), null for the mesh's own; and per editBlocks entry whether it is such a copy.
    std::vector<std::vector<char>*> sharedReach;
    std::vector<char> sharedEditBlocks;
    std::vector<char> startNoneEditBlocks;
    bool noMorph = false;
    bool ignoreMorphNormals = false; // .mdlasm only; zeroes every morph normal delta after the edits
    bool generateStereoSplit = false; // .mdlasm only; writes per-vertex balance from base vertex X
    float stereoSplitRatio = 0.9f;
    bool skeletalAwareDecimation = false; // $use_skeletalaware_decimation
    // $decimate / $decimatemesh in script order: (factor, face tag or -1 = all)
    std::vector<std::pair<float, int>> decimates;
    std::string vta; // $vta: a legacy morph file for an SMD mesh
    int vtaLine = 0;
    std::vector<source::VtaFlexOption> vtaFlexes;
    std::string vca, vcaName; // $vca: the same file played back as one NWAY run
    int vcaLine = 0;
};

// What a loader has read so far. The Apply functions (scriptapply.h) work on this alone.
struct ScriptState {
    explicit ScriptState(cm::CompileInput& input) : in(input) {}

    cm::CompileInput& in;
    std::string file;
    fs::path curDir; // dir of the file currently being parsed
    std::string* err = nullptr;
    bool abortErr = false;  // a hard .qc $include error; it is kept over the errors that follow from it
    bool keepGoing = false; // analyze: skip a failed command and read on
    bool hadError = false;  // keepGoing skipped something; the script cannot compile
    // .mdlasm only: a command has no line, so its "line" indexes this and the label names the node
    std::vector<std::string> nodeLabels;

    std::vector<fs::path> sourceDirStack; // root script dir plus nested $pushd dirs
    std::vector<fs::path> searchDirs;     // $addsearchdir, for source files - never mixed with $include dirs
    // -filesearchdir: searched only after the script's own dirs, so a script command always wins.
    std::vector<fs::path> launchSearchDirs;
    // .mdlasm only: embedded source bytes by the virtual name a command refers to them by
    std::map<std::string, std::shared_ptr<const std::string>> memorySources;
    std::map<std::string, source::Source*> rendermeshes; // $rendermesh name -> loaded source
    // filename -> shared source. A bodied $rendermesh is excluded: its edits must not leak to other refs.
    std::map<std::string, source::Source*> sourceCache;
    // full path -> parsed DMX. Read-only input, so the same file feeding several
    // loads (each $rendermesh reopens it) is read and parsed once.
    std::map<std::string, std::shared_ptr<pulse::dmx::Datamodel>> dmxCache;
    source::MaterialTable physMats; // collision-only materials, kept out of the model's texture table

    bool dataModelPhysics = false;  // a $datamodelphysics supplied the collision shapes
    int shapelessPhysicsModelLine = 0; // $physicsmodel with no $physicsshape, warned at the end
    std::map<std::string, int> namedAnims; // $animation name -> index into in.anims
    float defaultFadeIn = 0.2f;
    float defaultFadeOut = 0.2f;
    int activeHitboxSet = -1;

    // $attachment, held raw: its matrix needs the model's final default rotation,
    // not known until every source and $transformmodel angle has been seen
    struct PendingAttachment {
        std::string name;
        std::string bone; // empty = model space, anchored to root bone
        pm::Vector3 origin{};
        pm::Vector3 anglesDeg{};
        bool hasAngles = false;
        pm::matrix3x4 axes; // x_and_z_axes, the rotation as given
        bool hasAxes = false;
        pm::matrix3x4 inheritedLocal;
        bool hasInheritedLocal = false;
        bool hasOriginOverride = false;
        int type = 0;  // kAttachIs* bits
        int flags = 0; // kAttachFlag* bits, written to disk
        bool filled = true; // false = $declareattachment slot awaiting its definition
        bool noscale = false; // $illumposition: origin taken raw, not scaled like a vertex
        // vertex selectors: origin becomes an offset from their averaged position
        std::vector<std::string> flexgroups;
        std::vector<std::string> flexmorphs;
        std::vector<std::string> materials;
    };
    std::vector<PendingAttachment> attachments;

    // top-level $wrinklescale: merged into every $rendermesh loaded after it
    std::vector<source::WrinkleScaleOption> wrinkleScales;

    // $renamemorph, applied once the script is parsed so placement never matters
    struct MorphRename {
        std::string from;
        std::string to;
        int line = 0;
    };
    std::vector<MorphRename> morphRenames;

    // $flexcontroller/$flexlocalvar/$flexrule/$flexcorrective, held until the
    // bodygroup list is final - registration order can't run command by command
    ManualFlex manual;

    // $eyeball/$mouth/$eyelid, held for the same reason; one list across all
    // three because their relative order is load-bearing (indices, flexdescs)
    FaceMarkup face;

    bool Fail(int line, const std::string& msg) {
        if (abortErr) return false; // keep the first $include error, not a cascade
        if (!err) return false;

        const pulse::diag::Location at = pulse::diag::Resolve({Path(), line});
        *err = Where(line) + ": " + msg;
        pulse::diag::NoteFailure(*err, at, msg);
        return false;
    }

    // "file(line)", or "file: <node>" for a labelled .mdlasm node.
    std::string Where(int line) const {
        if (!nodeLabels.empty() && line >= 0 && static_cast<size_t>(line) < nodeLabels.size())
            return file + ": " + nodeLabels[static_cast<size_t>(line)];
        return file + "(" + std::to_string(line) + ")";
    }

    // Absolute path of the file being parsed.
    std::string Path() const { return pulse::Utf8(fs::absolute(curDir / file).lexically_normal()); }
};

} // namespace detail
} // namespace pulse::loader

#endif // PULSEMODEL_SCRIPTSTATE_H
