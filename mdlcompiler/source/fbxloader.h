// fbxloader.h - PulseMDL
//
// Loads an .fbx mesh + skeleton into the compiler's per-file Source (source.h),
// via the vendored ufbx reader (libs/ufbx, MIT). DMX stays the primary format;
// this is an import convenience for authoring tools that only export FBX.
//
// The whole surface: node hierarchy (skeleton, rest pose), animation stacks, polygon
// meshes (triangulated, skinned, one UV set,
// plus UV and color layers as mesh edit data streams) and blend shapes (morphs). Markup is not read.

#ifndef PULSEMDL_FBXLOADER_H
#define PULSEMDL_FBXLOADER_H

#include <string>

#include "source/meshedit.h"
#include "source/source.h"

namespace pulse::source {

// Load one .fbx from `path` into `out`. `mats` is the compile-wide material registry, `scale` the
// per-source import scale. `morphSource` = blend shapes become morphs/flexkeys (the $rendermesh
// gate). `filter` = $rendermesh $exceptionlist, matched against the mesh element's name and its
// node's; a rejected mesh contributes no geometry and no materials, but its node still becomes a
// bone (same rule as the DMX loader). `animOnly` = skeleton only, so meshes contribute no geometry
// and no materials (same rule as LoadDmxSource / LoadSmdSource).
bool LoadFbxSource(const std::string& path, Source& out, MaterialTable& mats, float scale,
                   std::string* err, bool morphSource = false, MeshFilter* filter = nullptr,
                   bool animOnly = false);

// The same load from bytes already in memory (a source embedded in a .mdlasm).
bool LoadFbxSourceMemory(const std::string& bytes, Source& out, MaterialTable& mats, float scale,
                         std::string* err, bool morphSource = false, MeshFilter* filter = nullptr,
                         bool animOnly = false);

} // namespace pulse::source

#endif // PULSEMDL_FBXLOADER_H
