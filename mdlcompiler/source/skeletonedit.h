// skeletonedit.h - PulseMDL
//
// The `$skeletonedit { ... }` block of a `$rendermesh`: bone selection plus
// realign, collapse, create and scale, applied to the render mesh's private
// Source after `$meshedit`. See docs/skeletonedit.md. Box and sphere selection, merge to,
// split linear to, merge to parent and set parent come only from .mdlasm documents.

#ifndef PULSEMDL_SKELETONEDIT_H
#define PULSEMDL_SKELETONEDIT_H

#include <string>
#include <vector>

#include "source/meshedit.h"
#include "source/source.h"

namespace pulse::source {

enum class SkeletonOperation {
    SelectBone, SelectBoneTree, SelectBoneSubstring, InvertSelection, SelectUnskinned,
    RealignBone, CollapseBone, CreateBone, ScaleBone,
    SelectBox, SelectSphere, MergeTo, SplitLinearTo, MergeToParent, SetParent
};

struct EditSkeletonOperation {
    SkeletonOperation kind = SkeletonOperation::InvertSelection;
    SelectionCombine combine = SelectionCombine::Add;
    std::string name;   // bone to select / create / scale / merge to / split / parent to, or the substring
    std::string parent; // $createbone; empty = no parent
    Vector3 origin{}, angles{};
    Vector3 scale{1.0f, 1.0f, 1.0f};
    SelectionVolume volume;           // select box / select sphere, tested against bone origins
    std::vector<std::string> targets; // split targets
    float smoothness = 0.6f;          // splits: 0 = hard cut, 1 = full blend
    bool hasOrigin = false, hasAngles = false, worldAxes = false, absolute = false;
    bool affectChildren = false, affectMeshes = false;
    bool keepParents = false;    // $selectunskinnedbones
    bool selectNew = false;      // $createbone
    bool centerize = false;      // merge to: move the target's origin between it and the merged bones
    bool ignoreSelectWarn = false;
    int line = 0;
};

// Each block starts with nothing selected. Returns false with *err / *errorLine set on failure.
// With `reached`, the block is a .mdlasm Meshes band edit applied to one of many meshes (ApplyEditMesh): a bone this
// mesh lacks skips the step, nothing warns, and reached[i] is set for each step that matched or found its bones here.
bool ApplyEditSkeleton(Source& src, const std::vector<EditSkeletonOperation>& operations,
                       std::string* err, int* errorLine, std::vector<char>* reached = nullptr);

// The warning for a Meshes band edit step that no edited mesh reached; empty for a step that cannot miss.
std::string EditSkeletonMissWarning(const EditSkeletonOperation& op);

} // namespace pulse::source

#endif // PULSEMDL_SKELETONEDIT_H
