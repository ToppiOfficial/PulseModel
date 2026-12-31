// firstpersontorso.cpp - the still torso of a legs model: bones no animation has, and the poses that crouch and turn it.

#include "compile/firstpersonlegs.h"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "compile/stages.h"

namespace pulse::compile {
namespace {

using namespace detail;

// Valve's crouch lowers the torso by this much of the spine bone's height and moves it back by a tenth of that.
constexpr float kCrouchDrop = 0.472f;
constexpr float kCrouchBack = kCrouchDrop / 10.0f;
constexpr float kCrouchLean = 20.0f * pm::kDeg2Rad;
// The hips of a standing survivor are turned this far from straight ahead, and the torso with them.
constexpr float kStanceTurn = 45.0f * pm::kDeg2Rad;
constexpr float kQuarterTurn = 90.0f * pm::kDeg2Rad;

enum class Skin : char {
    Own,    // stays with its bone
    Shared, // between the spine bone and the still chest, by place
    Still,
};

// The way from the spine bone to the chest in the bind pose. What lies on it goes over to the still chest evenly.
struct Span {
    Vector3 from, way;

    float StillShare(const Vector3& at) const {
        const float length = way.x * way.x + way.y * way.y + way.z * way.z;
        if (length <= 0.0f) return 1.0f;

        const float along = (at.x - from.x) * way.x + (at.y - from.y) * way.y + (at.z - from.z) * way.z;
        return std::clamp(along / length, 0.0f, 1.0f);
    }
};

struct StillBone {
    int original = -1;
    int parent = -1; // place in the list of still bones
};

matrix3x4 Turn(float roll, float yaw) {
    matrix3x4 turn;
    pm::AngleMatrix(RadianEuler{roll, 0.0f, yaw}, turn);
    return turn;
}

const matrix3x4& BindPose(const CompiledModel& model, int bone) {
    return model.bones[static_cast<size_t>(bone)].boneToPose;
}

Vector3 BindPlace(const CompiledModel& model, int bone) {
    return pm::VectorTransform(Vector3{}, BindPose(model, bone));
}

int ParentOf(const CompiledModel& model, int bone) {
    return model.bones[static_cast<size_t>(bone)].parent;
}

// `top` and every bone that hangs from it. Parents come before their children.
std::vector<char> Branch(const CompiledModel& model, int top) {
    std::vector<char> branch(model.bones.size(), 0);
    branch[static_cast<size_t>(top)] = 1;
    for (size_t i = static_cast<size_t>(top) + 1; i < model.bones.size(); ++i) {
        const int parent = model.bones[i].parent;
        branch[i] = parent >= 0 && branch[static_cast<size_t>(parent)];
    }
    return branch;
}

// The bone right above `spine` on the way to the chest, or -1 when the chest does not hang from it.
int FirstAbove(const CompiledModel& model, int spine, int chest) {
    for (int bone = chest; bone >= 0; bone = ParentOf(model, bone))
        if (ParentOf(model, bone) == spine) return bone;
    return -1;
}

// Where an animation of the bind pose puts the model. The crouch poses count from a torso that looks a quarter turn right.
matrix3x4 TorsoPlace(const CompileInput& input, bool crouchPoses) {
    matrix3x4 turn;
    pm::AngleMatrix(DefaultRotation(input), turn);

    const Vector3 shift = pm::VectorRotate(Vector3{-input.adjust.x, -input.adjust.y, -input.adjust.z}, turn);
    MatrixSetColumn(shift, 3, turn);
    return crouchPoses ? pm::ConcatTransforms(Turn(0.0f, -kQuarterTurn), turn) : turn;
}

Bone MakeStillBone(const Bone& original, int parent, const matrix3x4& local) {
    Bone bone;
    bone.name = original.name + "_still";
    bone.parent = parent;
    bone.flags = BONE_USED_BY_VERTEX_LOD0 | BONE_USED_BY_ATTACHMENT;
    bone.bDontCollapse = true;
    bone.surfaceprop = original.surfaceprop;
    bone.contents = original.contents;
    bone.rawLocal = local;
    bone.boneToPose = original.boneToPose;
    bone.poseToBone = original.poseToBone;
    pm::MatrixAngles(local, bone.rot, bone.pos);
    return bone;
}

template <class T>
void InsertEntries(std::vector<T>& values, size_t bones, int at, const std::vector<T>& added) {
    if (values.size() == bones) values.insert(values.begin() + at, added.begin(), added.end());
}

// Puts the bones into the table at `at`. No sequence moves them, so each stays at its rest place.
void InsertBones(CompiledModel& model, int at, std::vector<Bone> added) {
    const size_t bones = model.bones.size();
    const int count = static_cast<int>(added.size());

    std::vector<int> place(bones);
    for (size_t i = 0; i < bones; ++i) place[i] = static_cast<int>(i) + (static_cast<int>(i) >= at ? count : 0);
    RenumberBones(model, place);
    for (Model& part : model.models)
        for (LodVertex& vertex : part.vertices)
            for (int i = 0; i < vertex.boneweight.numbones; ++i)
                vertex.boneweight.bone[i] = place[static_cast<size_t>(vertex.boneweight.bone[i])];

    std::vector<source::SrcBonePose> rest, unmoved(added.size());
    for (const Bone& bone : added) rest.push_back({bone.pos, bone.rot});

    const std::vector<float> weightless(added.size(), 0.0f);
    for (Anim& anim : model.anims) {
        InsertEntries(anim.weight, bones, at, weightless);
        InsertEntries(anim.posweight, bones, at, weightless);
        for (auto& frame : anim.sanim) InsertEntries(frame, bones, at, (anim.flags & STUDIO_DELTA) ? unmoved : rest);
        for (auto& section : anim.anim) InsertEntries(section, bones, at, std::vector<AnimChannels>(added.size()));
    }
    for (Sequence& sequence : model.sequences) InsertEntries(sequence.weight, bones, at, weightless);

    model.bones.insert(model.bones.begin() + at, std::make_move_iterator(added.begin()), std::make_move_iterator(added.end()));
}

void MoveSkin(Model& part, const std::vector<Skin>& skin, const Span& span, int spine, int still) {
    for (LodVertex& vertex : part.vertices) {
        float moving = 0.0f, held = 0.0f;
        source::SrcBoneWeight weights;
        for (int i = 0; i < vertex.boneweight.numbones; ++i) {
            const int bone = vertex.boneweight.bone[i];
            const float weight = vertex.boneweight.weight[i];
            switch (skin[static_cast<size_t>(bone)]) {
            case Skin::Shared: moving += weight; break;
            case Skin::Still: held += weight; break;
            case Skin::Own:
                weights.bone[weights.numbones] = bone;
                weights.weight[weights.numbones++] = weight;
                break;
            }
        }
        if (moving <= 0.0f && held <= 0.0f) continue;

        const float share = span.StillShare(vertex.position);
        held += moving * share;
        moving -= moving * share;

        for (const auto& [bone, weight] : {std::pair{still, held}, std::pair{spine, moving}}) {
            weights.bone[weights.numbones] = bone;
            weights.weight[weights.numbones++] = weight;
        }
        weights.numbones = source::SortAndBalanceBones(weights.numbones, lim::kMaxBoneWeights, weights.bone, weights.weight);
        vertex.boneweight = weights;
    }
}

// An attachment on the held torso goes to the still chest, and so does one on a bone without skin right on the chest, which
// is there to carry it. The others stay on their bones.
void MoveAttachments(CompiledModel& model, const std::vector<Skin>& skin, const std::vector<char>& culled, int chest, int still) {
    const matrix3x4 toStill = pm::MatrixInvert(BindPose(model, still));
    for (Attachment& attachment : model.attachments) {
        if (attachment.bone < 0) continue;

        const size_t index = static_cast<size_t>(attachment.bone);
        const Bone& bone = model.bones[index];
        const bool carrier = bone.parent == chest && !bone.skinned;
        if (skin[index] == Skin::Own || (culled[index] && !carrier)) continue;

        attachment.local = pm::ConcatTransforms(pm::ConcatTransforms(toStill, bone.boneToPose), attachment.local);
        attachment.bone = still;
        attachment.bonename = model.bones[static_cast<size_t>(still)].name;
    }
}

// A one-frame pose that moves and turns `bone`, both in the space of the model, on top of whatever plays.
int AddPose(CompiledModel& model, const char* name, int bone, const Vector3& move, const matrix3x4& turn) {
    const size_t bones = model.bones.size(), moved = static_cast<size_t>(bone);

    Anim anim;
    anim.name = name;
    anim.flags = STUDIO_DELTA;
    anim.disableAnimblocks = true;
    anim.weight.assign(bones, 0.0f);
    anim.weight[moved] = 1.0f;
    anim.posweight = anim.weight;
    anim.sanim.assign(1, std::vector<source::SrcBonePose>(bones));
    anim.anim.assign(1, std::vector<AnimChannels>(bones));

    // The turn applies after the bone's own rotation, so it is brought into the axes of the bone.
    matrix3x4 rest;
    pm::AngleMatrix(model.bones[moved].rot, rest);
    source::SrcBonePose& pose = anim.sanim[0][moved];
    pm::MatrixAngles(pm::ConcatTransforms(pm::ConcatTransforms(pm::MatrixInvert(rest), turn), rest), pose.rot, pose.pos);
    pose.pos = move;

    // A channel with one value; the writer takes a one-frame pose from sanim.
    const bool moves = move.x != 0.0f || move.y != 0.0f || move.z != 0.0f;
    const bool turns = !pm::MatricesAreEqual(turn, matrix3x4{});
    AnimChannels& channels = anim.anim[0][moved];
    for (int axis = 0; axis < 3; ++axis) {
        channels.num[axis] = moves ? 2 : 0;
        channels.num[axis + 3] = turns ? 2 : 0;
    }
    if (!moves && !turns) anim.flags |= STUDIO_ALLZEROS;

    model.anims.push_back(std::move(anim));
    return static_cast<int>(model.anims.size()) - 1;
}

int PoseParameter(CompiledModel& model, std::string_view name, float from, float to) {
    const auto found = std::ranges::find_if(model.poseparams, [&](const PoseParam& parameter) {
        return _stricmp(parameter.name.c_str(), std::string(name).c_str()) == 0;
    });
    const int index = static_cast<int>(found - model.poseparams.begin());
    if (found == model.poseparams.end()) model.poseparams.push_back({std::string(name), from, to});

    PoseParam& parameter = model.poseparams[static_cast<size_t>(index)];
    parameter.min = std::min(parameter.min, from);
    parameter.max = std::max(parameter.max, to);
    return index;
}

// A sequence that always plays, on top of the others, and blends its three poses over a pose parameter.
void AddPoseBlend(CompiledModel& model, const char* name, int bone, const char* parameter, float from, float to,
                  std::vector<int> poses) {
    Sequence sequence;
    sequence.name = name;
    sequence.flags = STUDIO_DELTA | STUDIO_POST | STUDIO_HIDDEN | STUDIO_AUTOPLAY;
    sequence.groupsize[0] = static_cast<int>(poses.size());
    sequence.numblends = static_cast<int>(poses.size());
    sequence.animIndices = std::move(poses);
    sequence.paramindex[0] = PoseParameter(model, parameter, from, to);
    sequence.paramstart[0] = from;
    sequence.paramend[0] = to;
    sequence.param0 = {from, (from + to) * 0.5f, to};
    sequence.param1 = {0.0f};
    sequence.weight.assign(model.bones.size(), 0.0f);
    sequence.weight[static_cast<size_t>(bone)] = 1.0f;
    if (!model.sequences.empty()) {
        sequence.bmin = model.sequences.front().bmin;
        sequence.bmax = model.sequences.front().bmax;
    }
    model.sequences.push_back(std::move(sequence));
}

// Valve's sequences and pose parameters, which the game sets. `bone` carries the whole torso, up to `height` above it.
void AddCrouchPoses(CompiledModel& model, int bone, float height) {
    const matrix3x4 none, stance = Turn(0.0f, kStanceTurn), crouch = Turn(kCrouchLean, kStanceTurn);

    // The lean turns around the middle of the torso rather than the bone under it.
    const float ground = model.bones[static_cast<size_t>(bone)].pos.z;
    const Vector3 middle{0.0f, 0.0f, height * 0.5f};
    const Vector3 leaned = pm::VectorRotate(middle, crouch);
    const Vector3 down{middle.x - leaned.x - kCrouchBack * ground, middle.y - leaned.y,
                       middle.z - leaned.z - kCrouchDrop * ground};

    AddPoseBlend(model, "body_trans_z", bone, "body_crouch", -1.0f, 0.0f,
                 {AddPose(model, "a_body_trans_dwn", bone, down, crouch),
                  AddPose(model, "a_body_trans", bone, {}, none),
                  AddPose(model, "a_body_trans_up", bone, {}, stance)});
    AddPoseBlend(model, "body_turn_y", bone, "body_turn", -90.0f, 90.0f,
                 {AddPose(model, "a_body_turn_right", bone, {}, Turn(0.0f, -kQuarterTurn)),
                  AddPose(model, "a_body_turn", bone, {}, none),
                  AddPose(model, "a_body_turn_left", bone, {}, Turn(0.0f, kQuarterTurn))});
}

} // namespace

void detail::HoldTorsoStill(CompiledModel& model, const CompileInput& input, const FirstPersonLegs& legs,
                            std::vector<char>& culled) {
    const int spine = FindNamedBone(model, legs, legs.spine, "spine bone");
    const int chest = legs.chest.empty() ? -1 : model.FindBone(legs.chest.c_str());
    if (spine < 0 || chest < 0) return;

    const int first = FirstAbove(model, spine, chest);
    if (first < 0) {
        pulse::diag::WarnAt({}, legs.label + ": the chest bone does not hang from the spine bone \"" + legs.spine
                                    + "\", so the torso moves with the animations");
        return;
    }

    const Vector3 spinePlace = BindPlace(model, spine), chestPlace = BindPlace(model, chest);
    const Span span{spinePlace, {chestPlace.x - spinePlace.x, chestPlace.y - spinePlace.y, chestPlace.z - spinePlace.z}};

    // Jigglebones keep their own skin and motion, on a still copy of the bone they hang from. One closer to the spine bone
    // than to the chest stays on its bone, as most of the skin around it moves.
    const std::vector<char> held = Branch(model, first), overChest = Branch(model, chest);
    std::vector<char> anchors(model.bones.size(), 0);
    for (size_t i = 0; i < anchors.size(); ++i) anchors[i] = held[i] && !culled[i];
    const std::vector<char> jiggles = HeldJigglebones(model, anchors);

    std::vector<Skin> skin(model.bones.size(), Skin::Own);
    std::vector<char> loose(model.bones.size(), 0);
    std::vector<std::pair<int, int>> hanging; // a jigglebone and the still bone it goes to
    std::vector<StillBone> copies{{spine, -1}, {chest, 0}};
    for (size_t i = static_cast<size_t>(first); i < model.bones.size(); ++i) {
        if (!held[i]) continue;

        const int parent = model.bones[i].parent;
        const bool parentLoose = loose[static_cast<size_t>(parent)] != 0;
        loose[i] = parentLoose || (jiggles[i] && !culled[i]);
        if (!loose[i]) skin[i] = overChest[i] ? Skin::Still : Skin::Shared;
        if (!loose[i] || parentLoose) continue;
        if (!overChest[i] && span.StillShare(BindPlace(model, static_cast<int>(i))) < 0.5f) continue;

        auto copy = std::ranges::find(copies, parent, &StillBone::original);
        if (copy == copies.end()) copy = copies.insert(copies.end(), {parent, 1});
        hanging.emplace_back(static_cast<int>(i), static_cast<int>(copy - copies.begin()));
    }

    const int at = spine + 1, count = static_cast<int>(copies.size());
    std::vector<Bone> added;
    for (const StillBone& copy : copies) {
        const bool root = copy.parent < 0;
        const matrix3x4 above = root ? TorsoPlace(input, legs.crouchPoses)
                                     : pm::MatrixInvert(BindPose(model, copies[static_cast<size_t>(copy.parent)].original));
        added.push_back(MakeStillBone(model.bones[static_cast<size_t>(copy.original)], root ? -1 : at + copy.parent,
                                      pm::ConcatTransforms(above, BindPose(model, copy.original))));
    }

    InsertBones(model, at, std::move(added));
    culled.insert(culled.begin() + at, copies.size(), 0);
    skin.insert(skin.begin() + at, copies.size(), Skin::Own);
    for (const auto& [bone, copy] : hanging) model.bones[static_cast<size_t>(bone + count)].parent = at + copy;

    const int still = at + 1;
    MoveAttachments(model, skin, culled, chest + count, still);
    for (Model& part : model.models) MoveSkin(part, skin, span, spine, still);

    if (legs.crouchPoses) {
        const matrix3x4 place = TorsoPlace(input, true);
        AddCrouchPoses(model, at, pm::VectorTransform(chestPlace, place).z - pm::VectorTransform(spinePlace, place).z);
    }
}

} // namespace pulse::compile
