// sourcefiles.cpp - see sourcefiles.h.

#include "script/sourcefiles.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "pathcompat.h"
#include "perf.h"
#include "source/fbxloader.h"
#include "source/smdloader.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// "\n    <path>" per candidate, for a "looked in:" error
static std::string LookedIn(const std::vector<fs::path>& tried) {
    std::string s;
    for (const fs::path& p : tried)
        s += "\n    " + p.string();
    return s;
}

// Under keepGoing every missing file is reported and listed as a dependency,
// at its first candidate path, since each one is independent of the others.
bool FailMissing(ScriptState& c, int line, const std::string& what, const std::vector<fs::path>& tried,
                 pulse::dependencies::Kind kind) {
    c.Fail(line, what + " - looked in:" + LookedIn(tried));
    if (!c.keepGoing)
        return false;
    if (!tried.empty())
        pulse::dependencies::NoteMissing(tried.front().string(), kind);
    pulse::diag::RecordLastFailure();
    c.hadError = true;
    return false;
}

// Where a source file (.dmx/.smd/.vrd) actually is: the current $pushd
// directory first, then each $addsearchdir dir in registration order.
// Empty return = nowhere, and `tried` then holds every candidate.
fs::path FindSourceFile(const ScriptState& c, const std::string& filename,
                        std::vector<fs::path>* tried) {
    if (c.memorySources.count(filename))
        return pulse::FilePath(filename);
    const fs::path rel = pulse::FilePath(filename);
    std::vector<fs::path> cands;
    if (rel.is_absolute()) {
        cands.push_back(rel);
    } else {
        cands.push_back(c.sourceDirStack.back() / rel);
        for (const fs::path& dir : c.searchDirs)
            cands.push_back(dir / rel);
        for (const fs::path& dir : c.launchSearchDirs)
            cands.push_back(dir / rel);
    }
    for (fs::path& p : cands) {
        p = p.lexically_normal().make_preferred();
        std::error_code ec;
        if (fs::is_regular_file(p, ec)) return p;
    }
    if (tried) *tried = std::move(cands);
    return {};
}

std::string Lower(std::string s) {
    for (char& ch : s)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

std::string StripExtension(const std::string& s) {
    const size_t dot = s.find_last_of('.');
    const size_t slash = s.find_last_of("/\\");
    if (dot != std::string::npos && (slash == std::string::npos || dot > slash))
        return s.substr(0, dot);
    return s;
}

static bool HasExtension(const std::string& s) {
    const size_t dot = s.find_last_of('.');
    const size_t slash = s.find_last_of("/\\");
    return dot != std::string::npos && (slash == std::string::npos || dot > slash);
}

// $datamodeljoints/$datamodelflexes read the datamodel directly, so their
// extensionless reference is always .dmx - never probed for an .smd.
std::string WithDmxExtension(const std::string& s) {
    return HasExtension(s) ? s : s + ".dmx";
}

// keyvalues1 scripts conventionally drop the source extension. Resolve it by
// probing the search dirs in preference order - .dmx wins over a .smd or .fbx
// of the same name. Nothing found falls back to .dmx so the not-found error
// names the primary format.
std::string WithSourceExtension(const ScriptState& c, const std::string& s) {
    if (HasExtension(s))
        return s;
    for (const char* ext : {".dmx", ".smd", ".fbx"})
        if (!FindSourceFile(c, s + ext, nullptr).empty())
            return s + ext;
    return s + ".dmx";
}

fs::path FindFlexFile(const ScriptState& c, const std::string& file, std::vector<fs::path>* tried) {
    return FindSourceFile(c, HasExtension(file) ? file : file + ".vta", tried);
}

// legacy SMD is picked purely by extension; everything else routes through the DMX reader. An
// extensionless reference got its extension from WithSourceExtension.
bool IsSmdPath(const std::string& s) {
    auto ends = [&](const char* ext) {
        const size_t n = std::strlen(ext);
        if (s.size() < n) return false;
        return _stricmp(s.c_str() + s.size() - n, ext) == 0;
    };
    return ends(".smd") || ends(".sma") || ends(".phys");
}

bool IsFbxPath(const std::string& s) {
    return s.size() >= 4 && _stricmp(s.c_str() + s.size() - 4, ".fbx") == 0;
}

// Load-or-reuse a source file, keyed by filename. `edit` marks the load as a
// render mesh, always PRIVATE (never cached, never reused) since edits must
// not leak to another reference and a render mesh is never an animation
// source. `kind` (source::LoadKind) gates both how much gets read and what a
// cached entry may satisfy - a cache hit needs kind >= what's requested, and
// the store only ever raises a key's kind.
// Parse a DMX once per file. The document is immutable input - the Source each
// caller builds from it is still built fresh and stays private.
static std::shared_ptr<pulse::dmx::Datamodel> LoadDmxCached(ScriptState& c, const fs::path& full,
                                                     std::string* err) {
    const auto embedded = c.memorySources.find(full.string());
    if (embedded == c.memorySources.end())
        pulse::dependencies::Note(full.string());
    const std::string key = Lower(full.string());
    auto it = c.dmxCache.find(key);
    if (it != c.dmxCache.end())
        return it->second;
    std::shared_ptr<pulse::dmx::Datamodel> dm;
    { PULSE_PERF("load", "dmx parse");
      if (embedded != c.memorySources.end())
          dm = pulse::dmx::Datamodel::LoadFromMemory(
              reinterpret_cast<const uint8_t*>(embedded->second->data()), embedded->second->size(), err);
      else
          dm = pulse::dmx::Datamodel::Load(full.string().c_str(), err); }
    if (dm && pulse::dependencies::g_enabled) {
        pulse::dependencies::Markup markup;
        markup.modelVersion = dm->format_version;
        for (const auto& element : dm->elements) {
            const std::string& name = element->className;
            markup.jiggleBones += name == "DmeJiggleBone";
            markup.proceduralBones += name == "DmeQuatInterpBone" || name == "DmeAimAtBone";
            markup.physicsShapes += name == "DmePhysicsShape" || name == "DmePhysicsBox" ||
                                    name == "DmePhysicsSphere" || name == "DmePhysicsCapsule";
        }
        pulse::dependencies::NoteMarkup(full.string(), markup);
    }
    if (dm && !source::ValidateDmxModel(*dm, full.string(), err))
        return nullptr;
    if (dm)
        c.dmxCache[key] = dm;
    return dm;
}

source::Source* LoadSource(ScriptState& c, const std::string& filename, int line,
                           bool morphSource, MeshEdit* edit, source::LoadKind kind) {
    const bool priv = edit != nullptr;
    const bool animOnly = kind == source::LoadKind::Animation;
    // a collision hull is never drawn, so keep its materials out of the model's
    // texture table (the indices still have to exist - Source groups faces by
    // material - they just index a scratch table nothing reads)
    source::MaterialTable& mats =
        kind == source::LoadKind::Collision ? c.physMats : c.in.mats;

    const std::string key = Lower(filename);
    if (!priv) {
        auto it = c.sourceCache.find(key);
        if (it != c.sourceCache.end() && it->second->kind >= kind)
            return it->second;
    }

    std::vector<fs::path> tried;
    const fs::path full = FindSourceFile(c, filename, &tried);
    if (full.empty()) {
        FailMissing(c, line, "cannot find \"" + filename + "\"", tried);
        return nullptr;
    }
    std::string loadErr;

    // one line per file actually read - a cache reuse above prints nothing.
    // a render mesh names its alias and prints the basename only (the same file
    // loads once per $rendermesh); errors keep the full path. A DMX prints after
    // the read so the line can carry its "<format> <ver>, <encoding> <ver>".
    const auto reported = pulse::FilePath(full.string());
    const std::string head =
        priv ? "loading rendermesh \"" + edit->name + "\": " + reported.filename().string()
             : std::string("loading ") +
                   (kind == source::LoadKind::Animation     ? "animation"
                    : kind == source::LoadKind::Collision   ? "collision"
                                                            : "model") +
                   ": " + reported.string();

    auto src = std::make_unique<source::Source>();
    // the name AS WRITTEN, not where it was found - it is the cache key above,
    // and the SMD path derives cdtextures from it
    src->filename = filename;
    src->kind = kind;

    // SMD has no data streams or mesh names. An FBX on disk takes stream selectors but not mesh names,
    // which an FBX embedded in a .mdlasm keeps. A .mdlasm Meshes band edit matches nothing instead.
    const bool smd = IsSmdPath(filename);
    const bool unnamedFbx = IsFbxPath(filename) && c.memorySources.count(filename) == 0;
    if (edit && (!edit->filter.editStreams.empty() || edit->filter.keepMeshIdentity) &&
        (smd || unnamedFbx)) {
        for (size_t index = 0; index < edit->editBlocks.size(); ++index) {
            if (index < edit->sharedEditBlocks.size() && edit->sharedEditBlocks[index]) continue;
            for (const auto& op : edit->editBlocks[index]) {
                const bool streamStep = op.kind == source::MeshOperation::SelectStream ||
                                        op.kind == source::MeshOperation::SelectMeshByStream ||
                                        op.kind == source::MeshOperation::SwitchUV ||
                                        (op.kind == source::MeshOperation::Inflate &&
                                         (!op.directionStream.empty() || !op.weightStream.empty()));
                if (op.kind == source::MeshOperation::SelectMesh || (smd && streamStep)) {
                    const char* selector = op.kind == source::MeshOperation::SelectStream ? "$selectdatastream"
                        : op.kind == source::MeshOperation::SelectMesh
                            ? (op.contains ? "$selectmeshsubstring" : "$selectmesh")
                        : op.kind == source::MeshOperation::SwitchUV ? "$switchuv"
                        : op.kind == source::MeshOperation::Inflate ? "$inflate streams"
                        : "$selectmeshbystream";
                    const char* needs = streamStep ? " needs a DMX or FBX source" : " needs a DMX source";
                    c.Fail(op.line, std::string("$meshedit: ") + selector + needs);
                    return nullptr;
                }
            }
        }
    }

    if (IsSmdPath(filename)) {
        std::printf("%s\n", head.c_str());
        // SMD triangles are grouped by material, not by named mesh - there is
        // nothing for an $exceptionlist to name
        if (edit && !edit->filter.empty()) {
            c.Fail(line, "$exceptionlist needs a DMX source - an SMD has no named meshes");
            return nullptr;
        }
        if (edit && !edit->filter.tags.empty()) {
            c.Fail(line, "$decimatemesh needs a DMX or FBX source - an SMD has no named meshes");
            return nullptr;
        }
        PULSE_PERF("load", "smd -> source");
        if (!source::LoadSmdSource(full.string(), *src, mats, c.in.scale, &loadErr,
                                   morphSource, edit ? &edit->filter : nullptr, animOnly)) {
            c.Fail(line, "cannot load \"" + full.string() + "\": " + loadErr);
            return nullptr;
        }
    } else if (IsFbxPath(filename)) {
        std::printf("%s\n", head.c_str());
        const auto embedded = c.memorySources.find(full.string());
        source::MeshFilter* filter = edit ? &edit->filter : nullptr;
        const bool loaded =
            embedded != c.memorySources.end()
                ? source::LoadFbxSourceMemory(*embedded->second, *src, mats, c.in.scale, &loadErr,
                                              morphSource, filter, animOnly)
                : source::LoadFbxSource(full.string(), *src, mats, c.in.scale, &loadErr, morphSource,
                                        filter, animOnly);
        if (!loaded) {
            c.Fail(line, "cannot load \"" + full.string() + "\": " + loadErr);
            return nullptr;
        }
        // an inclusive filter naming a mesh the file does not have would silently
        // drop the geometry it was written to keep
        if (edit) {
            if (const std::string* miss = edit->filter.Unmatched()) {
                c.Fail(line, "$exceptionlist names \"" + *miss + "\", which is not a mesh in \"" +
                                 filename + "\"");
                return nullptr;
            }

            for (const source::MeshFilter::TagEntry& e : edit->filter.tags)
                if (!e.matched) {
                    c.Fail(line, "$decimatemesh names \"" + e.name +
                                     "\", which is not a kept mesh in \"" + filename + "\"");
                    return nullptr;
                }
        }
    } else {
        auto dm = LoadDmxCached(c, full, &loadErr);
        if (!dm) {
            c.Fail(line, "cannot load \"" + full.string() + "\": " + loadErr);
            return nullptr;
        }
        std::printf("%s (%s %d, %s %d)\n", head.c_str(), dm->format.c_str(), dm->format_version,
                    dm->encoding.c_str(), dm->encoding_version);
        PULSE_PERF("load", "dmx -> source");
        if (!source::LoadDmxSource(*dm, *src, mats, c.in.scale, &loadErr, morphSource,
                                   edit ? &edit->filter : nullptr, animOnly)) {
            c.Fail(line, "cannot parse \"" + full.string() + "\": " + loadErr);
            return nullptr;
        }
        // an inclusive filter naming a mesh the file does not have would silently
        // drop the geometry it was written to keep
        if (edit) {
            if (const std::string* miss = edit->filter.Unmatched()) {
                c.Fail(line, "$exceptionlist names \"" + *miss + "\", which is not a mesh in \"" +
                                 filename + "\"");
                return nullptr;
            }

            for (const source::MeshFilter::TagEntry& e : edit->filter.tags)
                if (!e.matched) {
                    c.Fail(line, "$decimatemesh names \"" + e.name +
                                     "\", which is not a kept mesh in \"" + filename + "\"");
                    return nullptr;
                }
        }
    }

    if (edit) {
        const auto streamMissing = [&](const std::string& name, source::EditStreamKind kind, int component) {
            for (const auto& stream : edit->filter.editStreams)
                if (stream.kind == kind && (component < 0 || stream.component == component) && !stream.found &&
                    _stricmp(name.c_str(), stream.name.c_str()) == 0)
                    return true;
            return false;
        };

        // a missing UV or $inflate stream is a hard error, unlike $selectdatastream's skip; a .mdlasm Meshes band
        // edit skips what this mesh lacks instead (ApplyEditMesh)
        const auto shared = [&](size_t block) {
            return block < edit->sharedEditBlocks.size() && edit->sharedEditBlocks[block];
        };
        for (size_t index = 0; index < edit->editBlocks.size(); ++index) {
            if (shared(index)) continue;
            for (const auto& op : edit->editBlocks[index]) {
                const char* missing = nullptr;
                std::string missingName;
                if (op.kind == source::MeshOperation::SwitchUV &&
                    streamMissing(op.name, source::EditStreamKind::UV, -1)) {
                    missing = "UV stream";
                    missingName = op.name;
                } else if (op.kind == source::MeshOperation::Inflate) {
                    if (!op.directionStream.empty() &&
                        streamMissing(op.directionStream, source::EditStreamKind::Channel, 0)) {
                        missing = "vector stream";
                        missingName = op.directionStream;
                    } else if (!op.weightStream.empty() &&
                               streamMissing(op.weightStream,
                                             op.weightChannel < 0 ? source::EditStreamKind::Float
                                                                  : source::EditStreamKind::Channel,
                                             op.weightChannel)) {
                        missing = "stream";
                        missingName = op.weightStream;
                    }
                }
                if (missing) {
                    c.Fail(op.line, "$rendermesh \"" + edit->name + "\": $meshedit: no kept mesh has " +
                                        missing + " \"" + missingName + "\"");
                    return nullptr;
                }
            }
        }
        for (size_t index = 0; index < edit->editBlocks.size(); ++index) {
            if (shared(index)) continue;
            auto& block = edit->editBlocks[index];
            block.erase(std::remove_if(block.begin(), block.end(), [&](const auto& op) {
                if (op.kind != source::MeshOperation::SelectStream) return false;

                const source::EditStreamKind kind = op.channel < 0 ? source::EditStreamKind::Float
                                                                   : source::EditStreamKind::Channel;
                for (const auto& stream : edit->filter.editStreams) {
                    if (stream.kind != kind || stream.component != op.channel ||
                        _stricmp(op.name.c_str(), stream.name.c_str()) != 0 || stream.found) continue;

                    if (!op.ignoreSelectWarn)
                        pulse::diag::WarnAt({c.Path(), op.line}, "$rendermesh \"" + edit->name +
                            "\": $meshedit: no kept mesh has float stream \"" + op.name +
                            "\"; $selectdatastream skipped");
                    return true;
                }

                return false;
            }), block.end());
        }
    }

    c.in.sources.push_back(std::move(src));
    source::Source* loaded = c.in.sources.back().get();
    if (!priv) {
        source::Source*& cached = c.sourceCache[key];
        if (!cached || cached->kind < kind) // raise only - see the cache rule above
            cached = loaded;
    }
    return loaded;
}

// Locate a rig file for a $datamodel* command. Empty = not found (already
// reported).
static fs::path FindRigFile(ScriptState& c, int line, const std::string& filename) {
    std::vector<fs::path> tried;
    const fs::path full = FindSourceFile(c, filename, &tried);
    if (full.empty())
        FailMissing(c, line, "cannot find \"" + filename + "\"", tried);
    return full;
}

// Open a DMX for its rig alone. It never becomes a Source, so nothing in it
// reaches the skeleton, the bodygroups or the material table.
std::shared_ptr<pulse::dmx::Datamodel> LoadRigDmx(ScriptState& c, int line,
                                                 const std::string& filename,
                                                 const std::string& what) {
    const fs::path full = FindRigFile(c, line, filename);
    if (full.empty())
        return nullptr;
    std::string loadErr;
    auto dm = LoadDmxCached(c, full, &loadErr);
    if (!dm) {
        c.Fail(line, "cannot load \"" + full.string() + "\": " + loadErr);
        return nullptr;
    }
    std::printf("loading %s: %s (%s %d, %s %d)\n", what.c_str(), pulse::FilePath(full.string()).filename().string().c_str(),
                dm->format.c_str(), dm->format_version, dm->encoding.c_str(),
                dm->encoding_version);
    return dm;
}

// The animation a `$animation`-style source name loads as: the virtual name of an embedded file or a path.
source::Source* LoadAnimationSource(ScriptState& c, int line, const std::string& file) {
    return LoadSource(c, WithSourceExtension(c, file), line, /*morphSource=*/false, /*edit=*/nullptr,
                      source::LoadKind::Animation);
}

} // namespace pulse::loader::detail
