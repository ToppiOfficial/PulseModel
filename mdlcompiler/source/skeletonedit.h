// skeletonedit.h - PulseMDL
//
// The `$skeletonedit { ... }` block of a `$rendermesh`: bone selection plus realign, collapse,
// create and scale, applied to the render mesh's private Source after `$meshedit`.
// See docs/skeletonedit.md.
//
// Box and sphere selection, merge to, split linear to, merge to parent, set parent and bake to
// rig come only from .mdlasm documents.

#ifndef PULSEMDL_SKELETONEDIT_H
#define PULSEMDL_SKELETONEDIT_H

#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "source/meshedit.h"
#include "source/source.h"

namespace pulse::source {

// What a realign step picked in one source: a bone it turned there, or one it left for the finished skeleton.
struct RealignedBone {
    std::string name;
    bool selected = false;
    bool waits = false;
};

struct RealignStep {
    std::size_t operation = 0;
    std::vector<RealignedBone> bones; // every bone of the source at that step
};

// Kept per source while the same blocks run on every source of a compile. A realign with autoRealign or
// ignoreAnimation needs the finished skeleton, so it only reports its bones, and so does any later realign of them.
struct EverySourceEdit {
    std::set<std::string> waiting;     // lowercase names of the bones whose realigns wait
    std::vector<RealignStep> realigns; // of the last block
};

// A bone a Bone Definition adds to the skeleton.
struct DefinedBone {
    std::string name, parent;
    math::matrix3x4 local;
    bool unlocked = false;
};

// The bones definitions add around those of the sources, which every source tells about before its edits.
class DefinedBones {
public:
    explicit DefinedBones(std::vector<DefinedBone> definitions) : definitions_(std::move(definitions)) {}

    void AddSource(const Source& source, bool mesh);
    // Lowercase names of the bones that take their pose from a definition: every locked one, and an unlocked one no
    // mesh has. A realign of them waits for the finished skeleton.
    std::set<std::string> OwnPoses() const;
    // The definitions as a skeleton without meshes, so the edits can select their bones like any other.
    Source Skeleton() const;

private:
    struct SourceBone {
        std::string parent;
        math::matrix3x4 local;
    };
    std::vector<DefinedBone> definitions_;
    std::set<std::string> meshBones_;
    std::map<std::string, SourceBone> sourceBones_; // from the first source that has the bone
};

// Which bones one realign step picked. Every source reports its own selection: the meshes decide about their bones,
// other files about the ones no mesh has, and the definitions about the rest.
class RealignPicks {
public:
    enum Tier { Mesh, File, Definition };

    void Add(const RealignStep& step, Tier tier);
    // The picked bones that wait for the finished skeleton.
    std::vector<std::string> Waiting() const;
    // Adds the lowercase names of the picked bones the step turned in the sources.
    void AddTurned(std::set<std::string>& names) const;

private:
    struct Pick {
        RealignedBone bone;
        Tier tier;
    };
    std::map<std::string, Pick> bones_;
};

// Whether the X axis of `pose` already points at `child`.
bool AimsAtChild(const math::matrix3x4& pose, const Vector3& child);
// Turns `pose` about its origin until X points at `child`, keeping the nearest roll. False when the new axes are not
// perpendicular, as for a child on the origin.
bool TurnToChild(math::matrix3x4& pose, const Vector3& child);

// Multiplies the sizes of an edit step, which a .mdlasm stores without the model scale (meshedit.h ScaleVolume).
void ScaleEdit(EditSkeletonOperation& op, float scale);

// Each block starts with nothing selected. Returns false with *err / *errorLine set on failure.
// With `reached`, the block is a .mdlasm Meshes band edit applied to one of many meshes (ApplyEditMesh): a bone this
// mesh lacks skips the step, nothing warns, and reached[i] is set for each step that matched or found its bones here.
bool ApplyEditSkeleton(Source& src, const std::vector<EditSkeletonOperation>& operations,
                       std::string* err, int* errorLine, std::vector<char>* reached = nullptr,
                       EverySourceEdit* everySource = nullptr);

// The warning for a Meshes band edit step that no edited mesh reached; empty for a step that cannot miss.
std::string EditSkeletonMissWarning(const EditSkeletonOperation& op);

} // namespace pulse::source

#endif // PULSEMDL_SKELETONEDIT_H
