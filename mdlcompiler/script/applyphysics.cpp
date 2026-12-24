// applyphysics.cpp - physics shapes (scriptapply.h).

#include "script/scriptapply.h"

#include <memory>
#include <string>
#include <utility>

#include "common/diagnostic.h"
#include "pathcompat.h"
#include "script/sourcefiles.h"

namespace pulse::loader::detail {

bool LoadPhysicsFileShape(Ctx& c, int line, const std::string& ref, cm::PhysicsShape& sh) {
    const std::string file = WithSourceExtension(c, ref);
    sh.source = LoadSource(c, file, line, false, nullptr, source::LoadKind::Collision);
    if (!sh.source)
        return false;
    sh.name = pulse::FilePath(file).stem().string();
    return true;
}

// Validates one $physicsshape fromfile / fromrendermesh / fromrender and resolves its sources.
// `importType` is perjoint, singlejoint or singlehull. Shared by both loaders.
bool ApplyPhysShape(Ctx& c, int line, const std::string& mode, const std::string& ref,
                    const std::string& importType, cm::PhysicsShape& sh) {
    const bool fromRender = mode != "fromfile";
    const bool fromMesh = mode == "fromrendermesh";
    const std::string where = "$physicsshape " + mode;
    if (sh.importScale <= 0.0f)
        return c.Fail(line, where + ": importscale must be greater than 0");

    if (fromMesh) {
        auto it = c.rendermeshes.find(ref);
        if (it == c.rendermeshes.end())
            return c.Fail(line, where + ": references unknown rendermesh \"" +
                                    ref + "\"");
        sh.source = it->second;
    }

    if (fromRender) {
        // parentbone carves ONE body out of a skinned character. A prop has no
        // bone to cull against, so omitting it means "the whole render mesh",
        // bound to the root - and extrabone/cullweight go unused.
        sh.name = fromMesh ? ref : (sh.parentBone.empty() ? "generated" : sh.parentBone);
        if (sh.decimationFactor > 1.0f) sh.decimationFactor = 1.0f;
        if (sh.decimationFactor > 0.0f && sh.decimationFactor < 0.1f)
            sh.decimationFactor = 0.1f;
        if (sh.cullWeight < 0.0f) sh.cullWeight = 0.0f;
        if (sh.cullWeight > 1.0f) sh.cullWeight = 1.0f;
        // 0 = "however many the split produced", which still means the safety
        // ceiling - VHACD merges down to whatever it is given.
        if (sh.maxHulls <= 0) {
            sh.maxHulls = pulse::limits::kMaxGeneratedHulls;
        } else if (sh.maxHulls > pulse::limits::kMaxGeneratedHulls) {
            pulse::diag::Warnf("PhysicsShapeFromRender \"%s\" asks for %d hulls, "
                        "clamped to %d\n",
                        sh.name.c_str(), sh.maxHulls, pulse::limits::kMaxGeneratedHulls);
            sh.maxHulls = pulse::limits::kMaxGeneratedHulls;
        }
        if (sh.extraSkinnedBones.size() >
            static_cast<size_t>(pulse::limits::kMaxExtraSkinnedBones))
            return c.Fail(line, where + ": too many extrabone entries (max " +
                                    std::to_string(pulse::limits::kMaxExtraSkinnedBones) + ")");
        // the filter excludes rather than selects, so a name that resolves to
        // nothing would silently fail to exclude anything
        for (const std::string& name : sh.exceptionMeshNames) {
            auto it = c.rendermeshes.find(name);
            if (it == c.rendermeshes.end())
                return c.Fail(line, where + ": filters unknown rendermesh \"" + name + "\"");
            sh.exceptionSources.push_back(it->second);
        }
        return true;
    }

    if (!LoadPhysicsFileShape(c, line, ref, sh))
        return false;

    // perjoint = keep the source's own rigging (the only mode that can produce
    // a ragdoll on its own); singlejoint = pin every part onto parentbone
    // whatever it was rigged to; singlehull = keep only parentbone's share and
    // drop the rest.
    if (importType == "perjoint")         sh.importType = cm::PhysicsImportType::Skinned;
    else if (importType == "singlejoint") sh.importType = cm::PhysicsImportType::ToOneBone;
    else if (importType == "singlehull")  sh.importType = cm::PhysicsImportType::OneBoneOnly;
    else
        return c.Fail(line, where + ": unknown importtype \"" + importType +
                                "\" (expected perjoint/singlejoint/singlehull)");
    if (sh.importType != cm::PhysicsImportType::Skinned && sh.parentBone.empty())
        return c.Fail(line, where + ": importtype " + importType +
                                " but no parentbone");
    return true;
}

// Appends one finished shape. Shared by both loaders.
bool ApplyPhysShapeAdd(Ctx& c, int line, cm::PhysicsShape sh) {
    c.in.physShapes.push_back(std::move(sh));
    if (c.in.physShapes.size() > static_cast<size_t>(pulse::limits::kMaxPhysShapes))
        return c.Fail(line, "too many physics shapes (max " +
                            std::to_string(pulse::limits::kMaxPhysShapes) + ")");
    return true;
}

// Reads the collision shapes of a DMX as one concave shape. Shared by both loaders.
bool ApplyDataModelPhysics(Ctx& c, int line, const std::string& file) {
    const Token cmd{"$datamodelphysics", line, false};
    if (c.in.physBuildMode != cm::PhysicsBuildMode::Auto)
        return c.Fail(cmd.line, "$datamodelphysics cannot be combined with $collisionmodel "
                                "or $collisionjoints");

    const std::string resolved = WithDmxExtension(file);
    auto dm = LoadRigDmx(c, cmd, resolved, "physics");
    if (!dm)
        return false;
    auto src = std::make_unique<source::Source>();
    src->filename = resolved;
    src->kind = source::LoadKind::Collision;
    std::string err;
    if (!source::LoadDmxSource(*dm, *src, c.physMats, c.in.scale, &err, false, nullptr, false,
                               /*physicsShapes=*/true))
        return c.Fail(cmd.line, "$datamodelphysics \"" + file + "\": " + err);
    if (src->face.empty())
        return c.Fail(cmd.line, "$datamodelphysics \"" + file + "\" has no DmePhysicsShape "
                                "or physics primitive");

    // concave: each shape is its own island, so it gets its own hull even when
    // several shapes share a bone
    cm::PhysicsShape sh;
    sh.name = pulse::FilePath(resolved).stem().string();
    sh.source = src.get();
    sh.concave = true;
    c.in.sources.push_back(std::move(src));
    c.in.physShapes.push_back(std::move(sh));
    if (c.in.physShapes.size() > static_cast<size_t>(pulse::limits::kMaxPhysShapes))
        return c.Fail(cmd.line, "too many physics shapes (max " +
                                std::to_string(pulse::limits::kMaxPhysShapes) + ")");
    c.dataModelPhysics = true;
    return true;
}

} // namespace pulse::loader::detail
