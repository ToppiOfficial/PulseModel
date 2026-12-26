// qcmeshedit.cpp - the $meshedit and $skeletonedit blocks.

#include "qc/qccommands.h"

#include <cctype>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

static void RequestEditStream(source::MeshFilter& filter, const std::string& name,
                       source::EditStreamKind kind, int component) {
    for (const auto& stream : filter.editStreams)
        if (stream.kind == kind && stream.component == component &&
            _stricmp(stream.name.c_str(), name.c_str()) == 0)
            return;

    filter.editStreams.push_back({name, component, false, kind});
}

// Strip a trailing .r/.g/.b/.a or .x/.y/.z/.w. Returns its channel, or -1 if none.
static int SplitStreamChannel(std::string& name) {
    if (name.size() < 3 || name[name.size() - 2] != '.') return -1;

    const char suffix = static_cast<char>(std::tolower(static_cast<unsigned char>(name.back())));
    size_t channel = std::string("rgba").find(suffix);
    if (channel == std::string::npos) channel = std::string("xyzw").find(suffix);
    if (channel == std::string::npos) return -1;

    name.resize(name.size() - 2);
    return static_cast<int>(channel);
}

bool ParseEditMesh(QcReader& c, const Token& cmd, MeshEdit& edit) {
    bool ignoreSelectWarn = false;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().line == cmd.line &&
        Lower(c.Cur().text) == "ignoreselectwarn") {
        ignoreSelectWarn = true;
        ++c.pos;
        c.MarkOption();
    }

    if (c.Eof() || c.Cur().quoted || c.Cur().text != "{")
        return c.Fail(cmd.line, "$meshedit expects '{'");
    ++c.pos;
    c.MarkOption();

    std::vector<source::EditMeshOperation> operations;
    for (;;) {
        const Token* t = c.Next();
        if (!t)
            return c.Fail(cmd.line, "$meshedit is missing '}'");
        c.MarkOption();
        if (!t->quoted && t->text == "}")
            break;

        std::string name = Lower(t->text);
        if (!name.empty() && name.front() == '$') name.erase(0, 1);
        source::EditMeshOperation op;
        op.line = t->line;
        op.ignoreSelectWarn = ignoreSelectWarn;
        const std::string where = "$meshedit: " + t->text;
        auto hasArg = [&] {
            return !c.Eof() && c.Cur().line == t->line &&
                   (c.Cur().quoted || (c.Cur().text != "}" && c.Cur().text != "{" &&
                                      c.Cur().text.front() != '$'));
        };
        auto want = [&](const char* what, std::string& value) {
            if (!hasArg()) return c.Fail(t->line, where + " expects " + what);
            value = c.Next()->text;
            return true;
        };
        auto number = [&](const char* what, float& value) {
            if (!hasArg()) return c.Fail(t->line, where + " expects " + what);
            if (!c.WantFloat(what, *t, value)) return false;
            return std::isfinite(value) || c.Fail(t->line, where + " requires finite values");
        };

        using source::MeshOperation;
        if (t->quoted)
            return c.Fail(t->line, "$meshedit expects an unquoted operation");
        if (name == "selectdatastream" || name == "selectmaterial" ||
            name == "selectmaterialsubstring" || name == "selectmesh" ||
            name == "selectmeshsubstring" || name == "selectmeshbystream" ||
            name == "selectweights") {
            if (hasArg() && !c.Cur().quoted) {
                const std::string mode = Lower(c.Cur().text);
                if (mode == "add" || mode == "subtract" || mode == "intersect") {
                    ++c.pos;
                    c.MarkOption();
                    if (mode == "subtract") op.combine = source::SelectionCombine::Subtract;
                    if (mode == "intersect") op.combine = source::SelectionCombine::Intersect;
                }
            }
            if (name == "selectmaterial" || name == "selectmaterialsubstring") {
                op.kind = MeshOperation::SelectMaterial;
                op.contains = name == "selectmaterialsubstring";
                if (!op.contains && hasArg() && !c.Cur().quoted && Lower(c.Cur().text) == "contains") {
                    ++c.pos;
                    c.MarkOption();
                    op.contains = true;
                }

                while (hasArg()) {
                    std::string material = c.Next()->text;
                    if (material.empty()) return c.Fail(t->line, where + " requires nonempty material names");
                    op.materials.push_back(std::move(material));
                }
                if (op.materials.empty()) return c.Fail(t->line, where + " expects one or more material names");
            } else if (name == "selectmesh" || name == "selectmeshsubstring" || name == "selectmeshbystream") {
                const bool byStream = name == "selectmeshbystream";
                op.kind = byStream ? MeshOperation::SelectMeshByStream : MeshOperation::SelectMesh;
                op.contains = name == "selectmeshsubstring";
                if (!want(byStream ? "a stream name"
                          : op.contains ? "a DMX mesh name substring"
                                        : "a DMX mesh name", op.name))
                    return false;
                if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty name");
                edit.filter.keepMeshIdentity = true;
                edit.filter.selectMeshStreams = edit.filter.selectMeshStreams || byStream;
            } else if (name == "selectweights") {
                op.kind = MeshOperation::SelectWeights;
                op.value = 0.001f;
                if (!want("a bone name", op.name)) return false;

                bool thresholdSeen = false;
                while (hasArg()) {
                    if (!c.Cur().quoted && Lower(c.Cur().text) == "selectchildren") {
                        if (op.selectChildren)
                            return c.Fail(t->line, where + ": selectchildren written twice");
                        ++c.pos;
                        c.MarkOption();
                        op.selectChildren = true;
                    } else if (!thresholdSeen) {
                        if (!number("a selection threshold", op.value)) return false;
                        if (op.value < 0.0f || op.value > 1.0f)
                            return c.Fail(t->line, where + ": threshold must be between 0 and 1");
                        thresholdSeen = true;
                    } else {
                        return c.Fail(t->line, where + ": unexpected argument \"" + c.Cur().text + "\"");
                    }
                }
            } else {
                op.kind = MeshOperation::SelectStream;
                if (!want("a float stream name", op.name)) return false;
                if (hasArg() && !number("a selection threshold", op.value)) return false;

                op.channel = SplitStreamChannel(op.name);
                RequestEditStream(edit.filter, op.name,
                                  op.channel < 0 ? source::EditStreamKind::Float : source::EditStreamKind::Channel,
                                  op.channel);
            }
        } else if (name == "switchuv") {
            op.kind = MeshOperation::SwitchUV;
            if (!want("a UV stream name", op.name)) return false;
            if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty name");

            RequestEditStream(edit.filter, op.name, source::EditStreamKind::UV, 0);
            RequestEditStream(edit.filter, op.name, source::EditStreamKind::UV, 1);
        } else if (name == "setweight") {
            op.kind = MeshOperation::SetWeight;
            op.value = 1.0f;
            if (!want("a bone name", op.name)) return false;
            if (hasArg() && !number("a weight", op.value)) return false;
            if (op.value < 0.0f || op.value > 1.0f)
                return c.Fail(t->line, where + ": weight must be between 0 and 1");
        } else if (name == "shiftweights") {
            op.kind = MeshOperation::ShiftWeights;
            if (!want("a bone name", op.name) ||
                !number("an X offset", op.offset.x) ||
                !number("a Y offset", op.offset.y) ||
                !number("a Z offset", op.offset.z) ||
                !number("a pitch", op.angles.x) ||
                !number("a yaw", op.angles.y) ||
                !number("a roll", op.angles.z))
                return false;
            while (hasArg()) {
                if (!c.Cur().quoted && Lower(c.Cur().text) == "worldaxes") {
                    if (op.worldAxes) return c.Fail(t->line, where + ": worldaxes written twice");
                    ++c.pos;
                    c.MarkOption();
                    op.worldAxes = true;
                } else if (op.residualBone.empty()) {
                    if (!want("a residual bone name", op.residualBone)) return false;
                    if (op.residualBone.empty())
                        return c.Fail(t->line, where + ": residual bone must be nonempty");
                } else {
                    return c.Fail(t->line, where + ": unexpected argument \"" + c.Cur().text + "\"");
                }
            }
        } else if (name == "selectall") {
            op.kind = MeshOperation::SelectAll;
        } else if (name == "selectnone") {
            op.kind = MeshOperation::SelectNone;
        } else if (name == "invertselection") {
            op.kind = MeshOperation::InvertSelection;
        } else if (name == "deleteselection") {
            std::string mode;
            if (!want("faces or vertices", mode)) return false;
            c.MarkOption();
            mode = Lower(mode);
            if (mode == "faces") op.kind = MeshOperation::DeleteFaces;
            else if (mode == "vertices") op.kind = MeshOperation::DeleteVertices;
            else if (mode == "edges")
                return c.Fail(t->line, where + ": edges mode is not supported yet");
            else return c.Fail(t->line, where + " expects faces or vertices");
        } else if (name == "duplicatemesh") {
            op.kind = MeshOperation::Duplicate;
            if (hasArg() && !c.Cur().quoted && Lower(c.Cur().text) == "replaceselection") {
                ++c.pos;
                c.MarkOption();
                op.replaceSelection = true;
            }
        } else if (name == "replacematerial") {
            op.kind = MeshOperation::ReplaceMaterial;
            if (!want("a material name", op.name)) return false;
            if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty material");
        } else if (name == "addmaterialsuffix") {
            op.kind = MeshOperation::AddMaterialSuffix;
            if (!want("a material suffix", op.name)) return false;
            if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty suffix");
        } else if (name == "flipnormals") {
            op.kind = MeshOperation::FlipNormals;
        } else if (name == "weld") {
            op.kind = MeshOperation::Weld;
            op.value = 0.0001f;
            if (hasArg() && Lower(c.Cur().text) != "sharpedges") {
                if (!number("a merge distance", op.value)) return false;
                if (op.value < 0.0f)
                    return c.Fail(t->line, where + ": merge distance must be 0 or above");
            }
            if (hasArg() && !c.Cur().quoted && Lower(c.Cur().text) == "sharpedges") {
                ++c.pos;
                c.MarkOption();
                op.sharpEdges = true;
            }
        } else if (name == "inflate") {
            op.kind = MeshOperation::Inflate;
            if (!number("an inflation amount", op.value)) return false;
            bool modeSeen = false, clampSeen = false;
            while (hasArg()) {
                const std::string option = Lower(c.Next()->text);
                c.MarkOption();
                if ((option == "normals" || option == "hull") && !modeSeen) {
                    op.hull = option == "hull";
                    modeSeen = true;
                } else if (option == "thicknessclamp" && !clampSeen) {
                    if (!number("a thickness clamp factor", op.thicknessClamp)) return false;
                    if (op.thicknessClamp < 0.0f)
                        return c.Fail(t->line, where + ": thicknessclamp must be 0 or above");
                    clampSeen = true;
                } else if (option == "directionstream" && op.directionStream.empty()) {
                    if (!want("a vector stream name", op.directionStream)) return false;
                    if (op.directionStream.empty())
                        return c.Fail(t->line, where + ": directionstream requires a nonempty name");
                } else if (option == "weightstream" && op.weightStream.empty()) {
                    if (!want("a stream name", op.weightStream)) return false;
                    if (op.weightStream.empty())
                        return c.Fail(t->line, where + ": weightstream requires a nonempty name");
                } else if (option == "flipy" && !op.flipY) {
                    op.flipY = true;
                } else if (option == "closeseams" && !op.closeSeams) {
                    op.closeSeams = true;
                } else return c.Fail(t->line, where + ": unexpected option \"" + option + "\"");
            }

            if (op.directionStream.empty()) {
                if (op.flipY || op.closeSeams)
                    return c.Fail(t->line, where + ": flipy and closeseams need directionstream");
            } else {
                if (modeSeen && op.hull)
                    return c.Fail(t->line, where + ": directionstream cannot be combined with hull");
                if (SplitStreamChannel(op.directionStream) >= 0)
                    return c.Fail(t->line, where + ": directionstream reads RGB and takes no channel");
                op.hull = false;
                for (int component = 0; component < 3; ++component)
                    RequestEditStream(edit.filter, op.directionStream, source::EditStreamKind::Channel, component);
            }

            if (!op.weightStream.empty()) {
                op.weightChannel = SplitStreamChannel(op.weightStream);
                RequestEditStream(edit.filter, op.weightStream,
                                  op.weightChannel < 0 ? source::EditStreamKind::Float
                                                       : source::EditStreamKind::Channel,
                                  op.weightChannel);
            }
        } else {
            return c.Fail(t->line, "$meshedit: unknown operation \"" + t->text + "\"");
        }

        if ((op.kind == MeshOperation::SelectWeights || op.kind == MeshOperation::SetWeight ||
             op.kind == MeshOperation::ShiftWeights) && op.name.empty())
            return c.Fail(t->line, where + ": bone name must be nonempty");
        if (hasArg())
            return c.Fail(c.Cur().line, where + ": unexpected argument \"" + c.Cur().text + "\"");
        operations.push_back(std::move(op));
    }

    edit.editOrder.emplace_back(false, edit.editBlocks.size());
    edit.editBlocks.push_back(std::move(operations));
    return true;
}

bool ParseEditSkeleton(QcReader& c, const Token& cmd, MeshEdit& edit) {
    bool ignoreSelectWarn = false;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().line == cmd.line &&
        Lower(c.Cur().text) == "ignoreselectwarn") {
        ignoreSelectWarn = true;
        ++c.pos;
        c.MarkOption();
    }

    if (c.Eof() || c.Cur().quoted || c.Cur().text != "{")
        return c.Fail(cmd.line, "$skeletonedit expects '{'");
    ++c.pos;
    c.MarkOption();

    using source::SkeletonOperation;
    std::vector<source::EditSkeletonOperation> operations;
    for (;;) {
        const Token* t = c.Next();
        if (!t)
            return c.Fail(cmd.line, "$skeletonedit is missing '}'");
        c.MarkOption();
        if (!t->quoted && t->text == "}")
            break;
        if (t->quoted)
            return c.Fail(t->line, "$skeletonedit expects an unquoted operation");

        std::string name = Lower(t->text);
        if (!name.empty() && name.front() == '$') name.erase(0, 1);
        source::EditSkeletonOperation op;
        op.line = t->line;
        op.ignoreSelectWarn = ignoreSelectWarn;
        const std::string where = "$skeletonedit: " + t->text;
        auto hasArg = [&] {
            return !c.Eof() && c.Cur().line == t->line &&
                   (c.Cur().quoted || (c.Cur().text != "}" && c.Cur().text != "{" &&
                                      c.Cur().text.front() != '$'));
        };
        auto want = [&](const char* what, std::string& value) {
            if (!hasArg()) return c.Fail(t->line, where + " expects " + what);
            value = c.Next()->text;
            return true;
        };
        auto number = [&](const char* what, float& value) {
            if (!hasArg()) return c.Fail(t->line, where + " expects " + what);
            if (!c.WantFloat(what, *t, value)) return false;
            return std::isfinite(value) || c.Fail(t->line, where + " requires finite values");
        };
        auto vec3 = [&](const char* what, pulse::math::Vector3& v) {
            return number(what, v.x) && number(what, v.y) && number(what, v.z);
        };
        // add|subtract|intersect may sit before or after the bone name
        auto takeMode = [&] {
            if (!hasArg() || c.Cur().quoted) return false;
            const std::string mode = Lower(c.Cur().text);
            if (mode != "add" && mode != "subtract" && mode != "intersect") return false;
            ++c.pos;
            c.MarkOption();
            if (mode == "subtract") op.combine = source::SelectionCombine::Subtract;
            if (mode == "intersect") op.combine = source::SelectionCombine::Intersect;
            return true;
        };
        auto flag = [&](const char* word, bool& value) {
            if (!hasArg() || c.Cur().quoted || Lower(c.Cur().text) != word) return false;
            ++c.pos;
            c.MarkOption();
            value = true;
            return true;
        };

        if (name == "selectbone" || name == "selectbonetree" || name == "selectbonesubstring") {
            op.kind = name == "selectbone" ? SkeletonOperation::SelectBone
                      : name == "selectbonetree" ? SkeletonOperation::SelectBoneTree
                                                 : SkeletonOperation::SelectBoneSubstring;
            takeMode();
            if (!want(op.kind == SkeletonOperation::SelectBoneSubstring ? "a bone name substring"
                                                                         : "a bone name", op.name))
                return false;
            if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty name");
            takeMode();
        } else if (name == "invertselection") {
            op.kind = SkeletonOperation::InvertSelection;
        } else if (name == "selectunskinnedbones") {
            op.kind = SkeletonOperation::SelectUnskinned;
            while (takeMode() || flag("keepparents", op.keepParents)) {}
        } else if (name == "realignbone") {
            op.kind = SkeletonOperation::RealignBone;
            while (hasArg()) {
                if (flag("worldaxes", op.worldAxes) || flag("absolute", op.absolute) ||
                    flag("affectchildren", op.affectChildren) || flag("affectmeshes", op.affectMeshes))
                    continue;
                const std::string option = c.Cur().quoted ? std::string() : Lower(c.Cur().text);
                if (IsOriginWord(option) && !op.hasOrigin) {
                    ++c.pos;
                    c.MarkOption();
                    if (!vec3("an X Y Z origin", op.origin)) return false;
                    op.hasOrigin = true;
                } else if (IsAnglesWord(option) && !op.hasAngles) {
                    ++c.pos;
                    c.MarkOption();
                    if (!vec3("a pitch yaw roll", op.angles)) return false;
                    op.hasAngles = true;
                } else {
                    return c.Fail(t->line, where + ": unexpected argument \"" + c.Cur().text + "\"");
                }
            }
            if (!op.hasOrigin && !op.hasAngles)
                return c.Fail(t->line, where + " expects origin and/or angles");
        } else if (name == "collapsebone") {
            op.kind = SkeletonOperation::CollapseBone;
        } else if (name == "createbone") {
            op.kind = SkeletonOperation::CreateBone;
            if (!want("a bone name", op.name) || !want("a parent bone name or \"\"", op.parent) ||
                !vec3("an X Y Z origin", op.origin) || !vec3("a pitch yaw roll", op.angles))
                return false;
            if (op.name.empty()) return c.Fail(t->line, where + " requires a nonempty name");
            flag("selected", op.selectNew);
        } else if (name == "scalebone") {
            op.kind = SkeletonOperation::ScaleBone;
            float factor = 1.0f;
            if (!want("a bone name", op.name) || !number("a scale factor", factor))
                return false;
            if (!(factor > 0.0f))
                return c.Fail(t->line, where + ": factor must be > 0");

            bool axis[3] = {}, anyAxis = false;
            while (hasArg()) {
                if (flag("affectchildren", op.affectChildren)) continue;
                const std::string a = c.Cur().quoted ? std::string() : Lower(c.Cur().text);
                if (a != "x" && a != "y" && a != "z")
                    return c.Fail(t->line, where + ": unexpected argument \"" + c.Cur().text + "\"");
                ++c.pos;
                c.MarkOption();
                axis[a[0] - 'x'] = anyAxis = true;
            }
            op.scale = {!anyAxis || axis[0] ? factor : 1.0f, !anyAxis || axis[1] ? factor : 1.0f,
                        !anyAxis || axis[2] ? factor : 1.0f};
        } else {
            return c.Fail(t->line, "$skeletonedit: unknown operation \"" + t->text + "\"");
        }

        if (hasArg())
            return c.Fail(c.Cur().line, where + ": unexpected argument \"" + c.Cur().text + "\"");
        operations.push_back(std::move(op));
    }

    edit.editOrder.emplace_back(true, edit.skeletonBlocks.size());
    edit.skeletonBlocks.push_back(std::move(operations));
    return true;
}

} // namespace pulse::loader::detail
