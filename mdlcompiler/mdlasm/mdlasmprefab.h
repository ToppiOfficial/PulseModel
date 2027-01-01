// mdlasmprefab.h - Assembly prefabs: the nodes of other .mdlasm / .mdlasm_prefab files merged into a document.
//
// Mirrors Studio's modeleditor/src/assembly.cpp, so the compiled model is what the Model Assembler previews:
// - Enabled Assembly prefabs merge in Outliner order; a prefab in a band imports only that band's category, one in the
//   Prefabs band imports every category.
// - A band prefab's nodes take its row's spot among the local nodes. A Prefabs band one puts its nodes before or after
//   the local ones by its Import Type. Inherited nodes follow the local ones.
// - A name already taken by an enabled node (local, or an earlier prefab's import) keeps that node and drops the
//   prefab's. An enabled folder of the same kind and name drops the prefab folder with everything in it first.
// - Unnamed nodes, Declare Attachments, Bone Contents, Bone Merge and Always Collapse never conflict and always import.
// - The Animation and Flex graphs import only through a Prefab Out or Prefab Flex node.
// - Imported meshes bring the file's morph splits and wrinkle scales; a local entry for the morph wins.
// - Embedded sources stay in the prefab file; the merged document's findSource reaches them (inheritedSources).
// - Prefab paths are relative to the file holding the node; a prefab's own prefabs resolve against its folder.
// - Every category may inherit from an enabled Assembly prefab node: its fields not overridden come from that file,
//   and the file's nodes of its kind merge ahead of every band's prefabs, unless that prefab node's own scope already
//   imports them. Model Definition imports the file's Render, Bounding Box, View Box and Lighting Origin.

#ifndef PULSEMODEL_MDLASMPREFAB_H
#define PULSEMODEL_MDLASMPREFAB_H

#include <filesystem>
#include <string>
#include <vector>

#include "mdlasm/mdlasmdoc.h"

namespace pulse::mdlasm {

// True for a .mdlasm_prefab file, which is imported by assemblies and never compiled itself.
bool IsPrefabPath(const std::filesystem::path& path);

// The uid a node of `prefab`'s file has in the merged document.
Uid ImportedNodeUid(Uid prefab, Uid original);

struct PrefabResult
{
    // One sentence per prefab node that could not import, led by the node.
    std::vector<std::string> problems;
    // What the document still holds for a prefab without effect.
    std::vector<std::string> warnings;
    // Every prefab file read, nested ones included.
    std::vector<std::filesystem::path> files;
};

// Merges every prefab of `document` (read from `ownPath`) into it.
PrefabResult MergePrefabs(Document& document, const std::filesystem::path& ownPath);

} // namespace pulse::mdlasm

#endif // PULSEMODEL_MDLASMPREFAB_H
