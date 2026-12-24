// simplify.h - PulseMDL
//
// Whole-model simplification for .mdlasm LODs (Source 2 ModelDoc style settings), built on meshoptimizer.
// QC LODs keep SimplifyFaces; nothing here is reachable from a .qc.

#ifndef PULSEMDL_SIMPLIFY_H
#define PULSEMDL_SIMPLIFY_H

#include <cstdint>
#include <string>
#include <vector>

#include "source/source.h"

namespace pulse::source {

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

// meshoptimizer's vertex kinds (simplifier.cpp VertexKind), as reported by its debug output.
enum class SimplifyKind : std::uint8_t { Manifold, Border, Seam, Complex, Locked };

// One debug mark on the simplified mesh: an open edge a -> b of the vertex kind of a, or a single vertex when a == b.
// Indices are into Source::vertex.
struct SimplifyMark
{
    std::uint32_t a = 0, b = 0;
    SimplifyKind kind = SimplifyKind::Manifold;
};

struct SimplifyResult
{
    int trianglesBefore = 0, trianglesAfter = 0;
    float error = 0.0f;       // meshoptimizer's result error, relative to the model's extent
    int movedCorners = 0;     // corners Simplify Across Seams pulled into another material, re-pointed to that material
    int droppedTriangles = 0; // corners that could not be re-pointed; their triangles are dropped
    int removedIslands = 0;   // Remove Coplanar Islands
};

// Drops, in place, the faces of the materials flagged in `materials` (by material id) and the faces of a fused source
// whose first corner came from a part flagged in `parts` (by index into Source::mergedParts). The vertex pool stays.
void RemoveFaces(Source& model, const std::vector<bool>& materials, const std::vector<bool>& parts);

// Simplifies every material of `model` in one pass, in place. Runs on Source::vertex (bind space, before
// RemapVerticesToGlobalBones). Without recomputeVertices only the faces change; with it the kept vertices may move.
// faceTag is cleared. `marks`, when given, receives the debug edges and vertices of the result.
SimplifyResult SimplifyModel(Source& model, const SimplifySettings& settings,
                             std::vector<SimplifyMark>* marks = nullptr);

} // namespace pulse::source

#endif
