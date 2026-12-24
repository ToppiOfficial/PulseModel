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

// Each block starts with nothing selected. Returns false with *err / *errorLine set on failure.
// With `reached`, the block is a .mdlasm Meshes band edit applied to one of many meshes (ApplyEditMesh): a bone this
// mesh lacks skips the step, nothing warns, and reached[i] is set for each step that matched or found its bones here.
bool ApplyEditSkeleton(Source& src, const std::vector<EditSkeletonOperation>& operations,
                       std::string* err, int* errorLine, std::vector<char>* reached = nullptr);

// The warning for a Meshes band edit step that no edited mesh reached; empty for a step that cannot miss.
std::string EditSkeletonMissWarning(const EditSkeletonOperation& op);

} // namespace pulse::source

#endif // PULSEMDL_SKELETONEDIT_H
