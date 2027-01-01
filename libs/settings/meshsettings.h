// meshsettings.h - the settings of the mesh, skeleton and simplify edits a script asks for, as data. The compiler runs
// them (mdlcompiler/source); a tool that only reads or writes scripts needs no more than this.

#ifndef PULSE_MESHSETTINGS_H
#define PULSE_MESHSETTINGS_H

#include <cstdint>
#include <string>
#include <vector>

#include "math/math.h"

namespace pulse::source {

using math::Vector3;

enum class EditStreamKind { Float, UV, Channel };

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
    SwitchUV, SelectBox, SelectSphere, SelectFaces
};

// Select box / select sphere region in the source's bind space: an oriented box
// (center, full size per axis, pitch yaw roll) or a sphere (center, radius).
struct SelectionVolume {
    Vector3 center{}, size{1.0f, 1.0f, 1.0f}, angles{};
    float radius = 1.0f;
};

// Select faces ray in the source's bind space.
struct SelectionRay {
    Vector3 origin{}, direction{};
};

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
    SelectionRay ray;
    float value = 0.5f, thicknessClamp = 0.0f;
    bool replaceSelection = false, hull = true, sharpEdges = false;
    bool selectChildren = false;
    bool selectLinked = false;
    bool contains = false; // material/mesh selection: case-insensitive substring match
    bool worldAxes = false;
    bool ignoreSelectWarn = false;
    int line = 0;
};

enum class SkeletonOperation {
    SelectBone, SelectBoneTree, SelectBoneSubstring, InvertSelection, SelectUnskinned,
    RealignBone, CollapseBone, CreateBone, ScaleBone,
    SelectBox, SelectSphere, MergeTo, SplitLinearTo, MergeToParent, SetParent, BakeToRig
};

struct EditSkeletonOperation {
    SkeletonOperation kind = SkeletonOperation::InvertSelection;
    SelectionCombine combine = SelectionCombine::Add;
    std::string name;   // bone to select / create / scale / merge to / split / parent to, or the substring
    std::string parent; // $createbone; empty = no parent
    Vector3 origin{}, angles{};
    Vector3 scale{1.0f, 1.0f, 1.0f};
    SelectionVolume volume;           // select box / select sphere, tested against bone origins
    std::vector<std::string> targets; // split and bake targets
    float smoothness = 0.6f;          // splits and bakes: 0 = hard cut, 1 = full blend
    float reach = 1.5f;               // bake to rig: how far up a remaining bone blends, in bone lengths
    bool hasOrigin = false, hasAngles = false, worldAxes = false, absolute = false;
    bool affectChildren = false, affectMeshes = false;
    bool autoRealign = false;    // realign: aim X at the only child instead of using origin and angles
    bool ignoreAnimation = false; // realign: clips keep the old frame; only for an edit on every source
    bool keepParents = false;    // $selectunskinnedbones
    bool selectNew = false;      // $createbone
    bool centerize = false;      // merge to: move the target's origin between it and the merged bones
    bool moveRemaining = true;   // bake to rig: raise a remaining bone to the middle of its blend
    bool ignoreSelectWarn = false;
    int line = 0;
};

enum class Regularize : std::uint32_t { None, Light, Normal };

struct SimplifySettings
{
    float targetTriangles = 0.8f; // share of the model's triangles kept
    float maxError = 0.01f;       // relative to the model's extent
    bool attributeAware = true;
    float normalWeight = 1.25f;
    float uvWeight = 0.5f;
    float jointWeight = 1.0f;
    Regularize regularize = Regularize::Normal;
    bool recomputeVertices = false;
    bool prunePieces = false;
    bool removeSmallComponents = false;
    bool removeCoplanarIslands = false;
    bool weldVertices = true;
    float weldTolerance = 0.001f;
    bool acrossSeams = false;
    bool lockBorder = false;
};

} // namespace pulse::source

#endif // PULSE_MESHSETTINGS_H
