// applymodel.cpp - model name, render meshes, model choices, materials and LODs (scriptapply.h).

#include "script/scriptapply.h"

#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "perf.h"
#include "script/sourcefiles.h"
#include "source/smdloader.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// Sets the output name, extension stripped. Shared by both loaders.
bool ApplyModelName(ScriptState& c, int line, const std::string& name) {
    c.in.outname = StripExtension(name);
    if (c.in.outname.empty())
        return c.Fail(line, "$modelname is empty");
    return true;
}

// Loads the source and runs the edits of one $rendermesh. `startLine` is the command's line.
// Shared by the .qc and .mdlasm loaders.
bool ApplyRenderMesh(ScriptState& c, int startLine, const std::string& name, const std::string& file,
                     MeshEdit& edit) {
    // Always passes the edit, even an empty one: that is what marks the load as a
    // render mesh, and a render mesh always gets its own Source. $nomorph is the
    // load gate itself - with no morph parse there are no delta shapes, flexkeys
    // or balance data to drop later.
    pulse::perf::Timer tLoad("rendermesh", "LoadSource");
    source::Source* src = LoadSource(c, WithSourceExtension(c, file), startLine,
                                     /*morphSource=*/!edit.noMorph, &edit);
    tLoad.Stop();
    if (!src)
        return false;

    // $vta / $vca: both read a VTA-format file against the mesh just loaded, and
    // both are SMD-only - a DMX mesh carries its own delta states.
    if (!edit.vta.empty() || !edit.vca.empty()) {
        const std::string where = "$rendermesh \"" + name + "\"";
        const bool isVca = !edit.vca.empty();
        const std::string& file = isVca ? edit.vca : edit.vta;
        const char* cmdName = isVca ? "$vca" : "$vta";
        const int line = isVca ? edit.vcaLine : edit.vtaLine;

        if (!edit.vta.empty() && !edit.vca.empty())
            return c.Fail(edit.vcaLine,
                          where + ": $vca must be the only flex source, but $vta is also set");
        if (edit.noMorph)
            return c.Fail(line, where + ": " + cmdName + " and $nomorph contradict each other");
        if (!IsSmdPath(src->filename))
            return c.Fail(line, where + ": " + cmdName +
                                    " is SMD-only - a DMX mesh carries its own delta states");
        std::vector<fs::path> tried;
        const fs::path full = FindFlexFile(c, file, &tried);
        if (full.empty())
            return FailMissing(c, line, "cannot find \"" + file + "\"", tried);
        std::string loadErr;
        PULSE_PERF("load", "vta -> morphs");
        const bool ok =
            isVca ? source::LoadVcaMorphs(full.string(), *src, c.in.scale, edit.vcaName, &loadErr)
                  : source::LoadVtaMorphs(full.string(), *src, c.in.scale, edit.vtaFlexes, &loadErr);
        if (!ok)
            return c.Fail(line, "cannot load \"" + full.string() + "\": " + loadErr);
    }

    source::PlaceSource(*src, edit.importOrigin, edit.importAngles);

    for (const auto& [factor, tag] : edit.decimates) {
        PULSE_PERF("rendermesh", "$decimate");
        source::SimplifyFaces(*src, *src, factor, c.in.archetype == cm::Archetype::Static,
                              nullptr, tag, edit.skeletalAwareDecimation);
    }

    // $meshedit and $skeletonedit blocks run interleaved, in script order
    for (size_t step = 0; step < edit.editOrder.size(); ++step) {
        const auto [isSkeleton, index] = edit.editOrder[step];
        std::vector<char>* tally = step < edit.sharedReach.size() ? edit.sharedReach[step] : nullptr;
        std::vector<char> reached;
        std::string editError;
        int errorLine = startLine;
        if (isSkeleton) {
            PULSE_PERF("rendermesh", "$skeletonedit");
            if (!source::ApplyEditSkeleton(*src, edit.skeletonBlocks[index], &editError, &errorLine,
                                           tally ? &reached : nullptr))
                return c.Fail(errorLine, "$rendermesh \"" + name + "\": " + editError);
        } else {
            PULSE_PERF("rendermesh", "$meshedit");
            const bool startNone = index < edit.startNoneEditBlocks.size() && edit.startNoneEditBlocks[index];
            if (!source::ApplyEditMesh(*src, c.in.mats, edit.editBlocks[index], &editError, &errorLine,
                                       tally ? &reached : nullptr, startNone))
                return c.Fail(errorLine, "$rendermesh \"" + name + "\": $meshedit: " + editError);
        }
        if (tally)
            for (size_t i = 0; i < reached.size() && i < tally->size(); ++i) (*tally)[i] |= reached[i];
    }

    // After the edits, so none of them can bring normal deltas back.
    if (edit.ignoreMorphNormals) {
        for (auto& morph : src->morphs)
            for (auto& vertex : morph.vanims)
                vertex.normal = {};
    }

    // Matches SourceModel's stereo balance: +X is left (0.0), midline is 0.5, -X is right (1.0).
    if (edit.generateStereoSplit && !edit.noMorph && !src->vertex.empty()) {
        float low = src->vertex[0].position.x;
        float high = low;
        for (const auto& vertex : src->vertex) {
            low = std::min(low, vertex.position.x);
            high = std::max(high, vertex.position.x);
        }

        const float ratio = std::clamp(edit.stereoSplitRatio, 0.0f, 1.0f);
        const float width = (high - low) * (1.0f - ratio);
        const auto balanceAt = [width](float x) -> float {
            if (width <= 1e-12f)
                return x > 0.0f ? 0.0f : (x < 0.0f ? 1.0f : 0.5f);
            return std::clamp(0.5f - x / (2.0f * width), 0.0f, 1.0f);
        };

        for (auto& morph : src->morphs) {
            for (auto& vertex : morph.vanims) {
                if (vertex.vertex >= 0 && vertex.vertex < static_cast<int>(src->vertex.size()))
                    vertex.side = balanceAt(src->vertex[vertex.vertex].position.x);
            }
        }
        src->hasBalanceData = true;
    }

    src->editStreams.clear();
    src->editMeshes.clear();
    src->vertexEditMesh.clear();
    src->extraEditMeshes.clear();

    c.rendermeshes[name] = src;
    return true;
}

// Fuse the render meshes one `mesh` line names into a single drawable Source,
// registered like any other so the LOD commands can name it by `studio`.
static source::Source* MergeRenderMeshes(ScriptState& c, const std::vector<source::Source*>& refs,
                                  const std::string& studio, int line) {
    auto merged = std::make_unique<source::Source>();
    merged->filename = studio;
    std::string mergeErr;
    if (!source::MergeSources(refs, *merged, &mergeErr)) {
        c.Fail(line, "mesh \"" + studio + "\": " + mergeErr);
        return nullptr;
    }
    c.in.sources.push_back(std::move(merged));
    return c.in.sources.back().get();
}

// One choice of a $modelgroup: the render meshes it draws (fused when several) under `studio`, or
// a name derived from `defName` / the mesh names. Shared by the .qc and .mdlasm loaders.
bool ApplyModelChoice(ScriptState& c, int line, const std::string& where,
                      const std::vector<source::Source*>& refs,
                      const std::vector<std::string>& refNames,
                      const std::vector<std::string>& defName, bool named,
                      const std::string& studio, cm::CompileInput::InBodyPart& part) {
    if (refs.empty())
        return c.Fail(line, where + ": mesh expects a $rendermesh name or .smd/.dmx/.fbx file");

    cm::CompileInput::InModel model;
    model.name = named ? studio
                       : cm::ChoiceName(defName.empty() ? refNames : defName);
    if (model.name.empty())
        return c.Fail(line, where + ": mesh name is empty");
    // mstudiomodel_t::name is a 64-byte inline field, so the writer cuts
    // anything longer - say so here, where the line number is known
    if (model.name.size() > 63 && c.nodeLabels.empty())
        std::fprintf(stderr,
                     "warning: %s line %d: model name \"%s\" is %zu chars, "
                     "truncated to \"%.63s\" - use `name <display>` to shorten it\n",
                     c.file.c_str(), line, model.name.c_str(), model.name.size(),
                     model.name.c_str());
    else if (model.name.size() > 63)
        std::fprintf(stderr, "warning: %s: model name \"%s\" is %zu chars, truncated to \"%.63s\"\n",
                     c.Where(line).c_str(), model.name.c_str(), model.name.size(),
                     model.name.c_str());
    // one render mesh is drawn as it loaded; several are fused into a
    // private Source of their own (meshedit.h)
    model.source = refs.size() == 1 ? refs[0]
                                    : MergeRenderMeshes(c, refs, model.name, line);
    if (!model.source)
        return false;
    part.models.push_back(std::move(model));
    return true;
}

// The position as written, plus the bone it follows (empty = static). Shared by both loaders.
bool ApplyIllumPosition(ScriptState& c, int line, const pm::Vector3& pos, const std::string& bone) {
    if (c.in.illumpositionSet)
        return c.Fail(line, "duplicate $illumposition");

    c.in.illumposition = pos;
    c.in.illumpositionSet = true;

    if (bone.empty()) {
        c.in.illumposition = {-pos.y, pos.x, pos.z};
        return true;
    }

    ScriptState::PendingAttachment a;
    a.name = "__illumPosition";
    a.bone = bone;
    a.origin = pos;
    a.type = cm::kAttachIsRigid;
    a.noscale = true;
    c.in.illumpositionAttachment = a.name;
    c.attachments.push_back(std::move(a));
    return true;
}

// Rewrites the texture named `from`, exact match first, then a substring. Shared by both loaders.
bool ApplyRenameMaterial(ScriptState& c, int line, const std::string& from, std::string to) {
    to = StripExtension(to); // names are stored extension-stripped
    for (auto& tex : c.in.mats.textures) {
        if (_stricmp(tex.name.c_str(), from.c_str()) == 0) {
            tex.name = to;
            return true;
        }
    }
    for (auto& tex : c.in.mats.textures) {
        if (Lower(tex.name).find(Lower(from)) != std::string::npos) {
            std::printf("$renamematerial fell back to partial match: replacing %s with %s.\n",
                        tex.name.c_str(), to.c_str());
            tex.name = to;
            return true;
        }
    }
    return c.Fail(line, "$renamematerial: \"" + from + "\" is not a material of this model");
}

// Merges `from` into `to` for every face that loads afterwards. Shared by both loaders.
bool ApplyCollapseMaterial(ScriptState& c, int line, std::string from, std::string to) {
    from = StripExtension(from);
    to = StripExtension(to);
    if (_stricmp(from.c_str(), to.c_str()) == 0)
        return c.Fail(line, "$collapsematerial: \"" + from + "\" collapses to itself");
    for (const auto& tex : c.in.mats.textures) {
        const size_t slash = tex.name.find_last_of("/\\");
        const std::string base = slash == std::string::npos ? tex.name : tex.name.substr(slash + 1);
        if (tex.material >= 0 && (_stricmp(tex.name.c_str(), from.c_str()) == 0 ||
                                  _stricmp(base.c_str(), from.c_str()) == 0))
            return c.Fail(line, "$collapsematerial: \"" + from +
                                    "\" is already loaded; place it before the $body/$model that uses it");
    }
    c.in.mats.collapse.emplace_back(from, to);
    return true;
}

// Path- and extension-stripped name, the comparison form every LOD command uses for a model.
static std::string ModelBaseName(const std::string& s) {
    const std::string noExt = StripExtension(s);
    const size_t slash = noExt.find_last_of("/\\");
    return slash == std::string::npos ? noExt : noExt.substr(slash + 1);
}

// Resolve a model name written in replacemodel/decimatemodel to the source it
// names: a $rendermesh alias first, then any loaded source's base filename.
source::Source* FindModelSource(ScriptState& c, const std::string& name) {
    auto it = c.rendermeshes.find(name);
    if (it != c.rendermeshes.end())
        return it->second;
    const std::string want = ModelBaseName(name);
    for (auto& sp : c.in.sources)
        // only a Model-kind source is drawable: an animation source has no
        // geometry at all, and a collision source's materials index a private
        // table, so neither can stand in as LOD geometry
        if (sp->kind == source::LoadKind::Model &&
            _stricmp(ModelBaseName(sp->filename).c_str(), want.c_str()) == 0)
            return sp.get();
    return nullptr;
}

// Appends one $lod / $shadowlod block; the shadow LOD must stay last. Shared by both loaders.
bool ApplyLod(ScriptState& c, int line, cm::ScriptLod lod) {
    for (const cm::ScriptLod& prev : c.in.scriptLods)
        if (prev.IsShadow())
            return c.Fail(line, "$shadowlod must be the last LOD and there can be only one");
    // +1 for the implicit root LOD, which no $lod block writes
    if (c.in.scriptLods.size() + 2 > static_cast<size_t>(pulse::limits::kMaxNumLods))
        return c.Fail(line, "too many $lod blocks");

    c.in.scriptLods.push_back(std::move(lod));
    return true;
}

} // namespace pulse::loader::detail
