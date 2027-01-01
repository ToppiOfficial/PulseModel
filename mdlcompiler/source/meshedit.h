// meshedit.h - PulseMDL
//
// The `$rendermesh <name> <file> { ... }` edit options: what a modelling tool
// would have done to the file before exporting it, done at load time instead.
//
// Edits are scoped to one $rendermesh. A $rendermesh with a body loads its own
// private Source, so an edit never reaches another reference to the same file -
// the compile is unaffected outside this render mesh.

#ifndef PULSEMDL_MESHEDIT_H
#define PULSEMDL_MESHEDIT_H

#include <string>
#include <vector>

#include "source/source.h"

namespace pulse::source {

// Null when the volume is usable, else what is wrong with it.
const char* CheckSelectionVolume(const SelectionVolume& volume, bool sphere);

// Points on the surface count as inside.
bool InsideSelectionVolume(const SelectionVolume& volume, bool sphere, const Vector3& point);

// Null when the ray is finite, else what is wrong with it.
const char* CheckSelectionRay(const SelectionRay& ray);

// True when the ray is finite and its direction has usable length.
bool HasSelectionRay(const SelectionRay& ray);

// Multiplies the sizes of an edit step, which a .mdlasm stores without the model scale. A negative scale mirrors
// positions and directions; sizes and distances stay positive.
void ScaleVolume(SelectionVolume& volume, float scale);
void ScaleEdit(EditMeshOperation& op, float scale);

// With `reached`, the block is a .mdlasm Meshes band edit applied to one of many meshes: a bone or stream this mesh
// lacks selects nothing or skips the step instead of failing, nothing warns, and reached[i] is set for each step that
// matched or found its target here. The caller warns once for the steps no mesh reached (EditMeshMissWarning).
bool ApplyEditMesh(Source& src, MaterialTable& mats,
                   const std::vector<EditMeshOperation>& operations,
                   std::string* err, int* errorLine, std::vector<char>* reached = nullptr,
                   bool startNone = false);

// The warning for a Meshes band edit step that no edited mesh reached; empty for a step that cannot miss.
std::string EditMeshMissWarning(const EditMeshOperation& op);

// $wrinklescale <morph> <scale> - what dmxedit's SetWrinkleScale would have
// baked into the DMX, minus the controller argument: wrinkle bakes per morph,
// so the combination control a scale hangs off never reaches the output.
struct WrinkleScaleOption {
    std::string shape;
    float scale = 0.0f;
    int line = 0;
    bool matched = false; // a name no source has is a hard error
};

// Bake wrinkle onto every matching morph, per vertex: |posDelta| * scale / maxDeflection. Runs
// after every source is loaded, so it overwrites whatever the file itself carried or generated.
void ApplyWrinkleScales(Source& src, std::vector<WrinkleScaleOption>& opts);

// What CloneMorph did to one source.
enum class MorphClone { Cloned, NoMorph, NameTaken };

// Adds a whole copy of the morph `from` named `to`; a stereo split of the original does not carry over. A source
// that already has a morph named `to` keeps its own.
MorphClone CloneMorph(Source& src, const std::string& from, const std::string& to);

// Moves the geometry of material m to remap[m]; materials that share a target become one mesh.
// Returns the old index of each vertex in its new place, empty when no vertex moved.
std::vector<int> RemapMaterials(Source& src, const std::vector<int>& remap);

// Merge selected vertices across UV seams, within a material and identical
// bone weights. sharpEdges preserves normal splits at each merged centroid.
void WeldVertices(Source& src, std::vector<char>& selection,
                  float distance = 0.0001f, bool sharpEdges = false);

// Reverse normals, morph normal deltas and triangle winding.
void FlipNormals(Source& src);

// Rotates the whole source around its origin (degrees, pitch yaw roll), then moves it: vertices, morphs and
// every bone in every frame, as if the file had been authored there.
void PlaceSource(Source& src, const Vector3& origin, const Vector3& anglesDeg);

// meshoptimizer decimation to `factor` (0,1] of each mesh's index count.
// dst may alias src - faces are rebuilt only after every mesh is simplified.
// The vertex pool is untouched, so the result stays rigged. `skipMaterial`, if
// given, is indexed by material ID and keeps those meshes at full detail.
// Faces simplify per Source::faceTag group; `onlyTag` >= 0 limits it to that group.
// `rigAware` adds skin centroids as an attribute so bone boundaries resist collapse.
void SimplifyFaces(Source& dst, const Source& src, float factor, bool lockBorder,
                   const std::vector<bool>* skipMaterial = nullptr, int onlyTag = -1,
                   bool rigAware = false);

// Drop disconnected face islands smaller than limit on every axis.
void RemoveSmallMeshes(Source& src, float limit);

// Fuse several loaded render meshes into ONE drawable Source - what exporting
// them together out of a single scene would have produced. Bones unify by name
// (the first part that names a bone sets its bind pose), vertices and faces are
// concatenated and re-grouped by material, and delta shapes sharing a name fuse
// into one morph so a flex authored on both halves drives both.
//
// Each part keeps the tangents it was loaded with: they were computed against
// its own faces, and being drawn beside another mesh does not change them.
//
// Two parts rigged against DIFFERENT bind transforms for the same bone name
// cannot both be right - vertices are baked into bind space at load - so the
// first one wins and the other deforms. Merge meshes off one rig.
bool MergeSources(const std::vector<Source*>& parts, Source& out, std::string* err);

} // namespace pulse::source

#endif // PULSEMDL_MESHEDIT_H
