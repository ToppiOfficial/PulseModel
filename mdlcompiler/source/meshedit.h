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

// $exceptionlist <exclusive|inclusive> { <name> ... } - a DmeMesh name filter
// applied as the DMX loads, so an excluded mesh contributes no geometry, no
// materials and no delta shapes. `inclusive` (the default) keeps only what is
// listed; `exclusive` drops it. Names are case-insensitive and match the
// DmeMesh's own name or its dag's.
struct MeshFilter {
    struct Entry {
        std::string name;
        bool matched = false; // a name that matches nothing is a hard error
    };
    std::vector<Entry> names;
    bool exclusive = false;

    bool empty() const { return names.empty(); } // $exceptionlist only

    // Filter one mesh dag, recording which entries hit.
    bool Keep(const std::string& meshName, const std::string& dagName);

    // First entry that never matched a mesh, or null.
    const std::string* Unmatched() const;

    // $decimatemesh: mesh names -> face tag (1-based per command, 0 = untagged).
    struct TagEntry {
        std::string name;
        int tag = 0;
        bool matched = false;
    };
    std::vector<TagEntry> tags;
    int Tag(const std::string& meshName, const std::string& dagName);

    struct EditStream {
        std::string name;
        int component = -1; // -1 float stream; UV 0/1; Channel 0-3
        bool found = false;
        EditStreamKind kind = EditStreamKind::Float;
    };
    std::vector<EditStream> editStreams;
    std::string editStreamError;
    bool keepMeshIdentity = false, selectMeshStreams = false;
};

enum class SelectionCombine { Add, Subtract, Intersect };
enum class MeshOperation {
    SelectStream, SelectMaterial, SelectMesh, SelectMeshByStream,
    SelectWeights, SetWeight, ShiftWeights,
    SelectAll, SelectNone, InvertSelection, DeleteFaces,
    DeleteVertices, Duplicate, ReplaceMaterial, AddMaterialSuffix, FlipNormals, Weld, Inflate,
    SwitchUV, SelectBox, SelectSphere
};

// Select box / select sphere region in the source's bind space: an oriented box
// (center, full size per axis, pitch yaw roll) or a sphere (center, radius).
struct SelectionVolume {
    Vector3 center{}, size{1.0f, 1.0f, 1.0f}, angles{};
    float radius = 1.0f;
};

// Null when the volume is usable, else what is wrong with it.
const char* CheckSelectionVolume(const SelectionVolume& volume, bool sphere);

// Points on the surface count as inside.
bool InsideSelectionVolume(const SelectionVolume& volume, bool sphere, const Vector3& point);

struct EditMeshOperation {
    MeshOperation kind = MeshOperation::SelectAll;
    SelectionCombine combine = SelectionCombine::Add;
    std::string name;
    std::string residualBone;
    int channel = -1; // $selectdatastream: -1 float stream, else a vector channel

    // $inflate: directionStream holds tangent-frame RGB encoded as 0..1
    std::string directionStream, weightStream;
    int weightChannel = -1;
    bool flipY = false, closeSeams = false;

    Vector3 offset{}, angles{};
    std::vector<std::string> materials;
    SelectionVolume volume;
    float value = 0.5f, thicknessClamp = 0.0f;
    bool replaceSelection = false, hull = true, sharpEdges = false;
    bool selectChildren = false;
    bool contains = false; // material/mesh selection: case-insensitive substring match
    bool worldAxes = false;
    bool ignoreSelectWarn = false;
    int line = 0;
};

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

// Moves the geometry of material m to remap[m]; materials that share a target become one mesh.
// Returns the old index of each vertex in its new place, empty when no vertex moved.
std::vector<int> RemapMaterials(Source& src, const std::vector<int>& remap);

// Merge selected vertices across UV seams, within a material and identical
// bone weights. sharpEdges preserves normal splits at each merged centroid.
void WeldVertices(Source& src, std::vector<char>& selection,
                  float distance = 0.0001f, bool sharpEdges = false);

// Reverse normals, morph normal deltas and triangle winding.
void FlipNormals(Source& src);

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
