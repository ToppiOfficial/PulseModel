// mdlasmanim.cpp - the Animation Graph of a model assembly, turned into animations, sequences, weight lists and
// pose parameters. A copy of Studio's modeleditor/src/animgraph.cpp emit (the Studio preview runs the same
// code), so the graph means the same thing in the editor and here.

#include "mdlasm/mdlasmanim.h"

#include <algorithm>
#include <cctype>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <set>

namespace pulse::mdlasm {
namespace {


// Animation and sequence flags as the compiler reads them (studioflags.h).
constexpr int kLooping = 0x0001;
constexpr int kSnap = 0x0002;
constexpr int kDelta = 0x0004;
constexpr int kAutoplay = 0x0008;
constexpr int kPost = 0x0010;
constexpr int kRealtime = 0x0100;
constexpr int kLocal = 0x0200;
constexpr int kHidden = 0x0400;
constexpr int kCyclePose = 0x0080;
constexpr int kOverride = 0x0800;
constexpr int kWorld = 0x4000;
constexpr int kNoForceLoop = 0x8000;
constexpr int kWorldAndRelative = 0x20000;
constexpr int kRootXform = 0x40000;
constexpr int kAlSpline = 0x0040;
constexpr int kAlXfade = 0x0080;
constexpr int kAlNoblend = 0x0200;
constexpr int kAlLocal = 0x1000;
constexpr int kAlPose = 0x4000;

constexpr float kDegToRad = 3.14159265358979f / 180.0f;

bool sameName(std::string_view a, std::string_view b)
{
    return std::ranges::equal(a, b, [](unsigned char x, unsigned char y) { return std::tolower(x) == std::tolower(y); });
}

std::string lowered(std::string text)
{
    for (char& ch : text) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    return text;
}

constexpr const char* WalkInputs[9] = {"Center", "N", "NE", "E", "SE", "S", "SW", "W", "NW"};

// The link feeding a Subgraph output, from whichever of its Graph Output nodes has one.
const AnimLink* inputLink(const Document& document, Uid uid, int socket);

const AnimLink* graphOutputLink(const Document& document, Uid graph, int socket)
{
    for (const auto& node : document.animNodes) {
        if (node.graph != graph || node.type != AnimNodeType::GraphOutput || node.muted) continue;
        if (const auto* link = inputLink(document, node.uid, socket)) return link;
    }
    return nullptr;
}

AnimSocket declaredKind(const Document& document, Uid from, int socket)
{
    const auto* node = document.findAnimNode(from);
    if (!node) return AnimSocket::Any;

    const auto* owner = node->type == AnimNodeType::GraphInput ? document.findAnimNode(node->graph) : node;
    if (!owner || owner->type != AnimNodeType::Subgraph) return AnimSocket::Any;

    const auto& sockets = node->type == AnimNodeType::GraphInput ? owner->graphInputs : owner->graphOutputs;
    return socket >= 0 && socket < int(sockets.size()) ? sockets[std::size_t(socket)].kind : AnimSocket::Any;
}

AnimSocket outputKind(AnimNodeType type)
{
    switch (type) {
    case AnimNodeType::Animation: return AnimSocket::Animation;
    case AnimNodeType::Sequence:
    case AnimNodeType::Layer: return AnimSocket::Sequence;
    case AnimNodeType::WeightList: return AnimSocket::Weights;
    case AnimNodeType::Blend:
    case AnimNodeType::Walk: return AnimSocket::ClipSet;
    case AnimNodeType::PoseParam: return AnimSocket::Pose;
    case AnimNodeType::ActivityModifier: return AnimSocket::Modifier;
    case AnimNodeType::IkLock: return AnimSocket::IkLock;
    case AnimNodeType::IkRule: return AnimSocket::IkRule;
    case AnimNodeType::KeyValues: return AnimSocket::KeyValues;
    case AnimNodeType::IncludeModel: return AnimSocket::Model;
    case AnimNodeType::DeclareSequence: return AnimSocket::Declare;
    case AnimNodeType::DeclareAnimation: return AnimSocket::DeclareAnim;
    case AnimNodeType::Transition: return AnimSocket::Transition;
    default: return AnimSocket::Clip;
    }
}

// Whether an input of a node takes what a link carries after its Subgraph borders are removed.
bool inputFits(const AnimNode& to, int socket, AnimSocket kind)
{
    if (kind == AnimSocket::Any) return true;

    switch (to.type) {
    case AnimNodeType::Out:
        return kind == AnimSocket::Model || kind == AnimSocket::Sequence || kind == AnimSocket::Animation ||
               kind == AnimSocket::Declare || kind == AnimSocket::DeclareAnim;
    case AnimNodeType::Animation:
        if (socket >= 2) return kind == AnimSocket::IkRule;
        return socket == 0 ? kind == AnimSocket::Clip : kind == AnimSocket::Weights;
    case AnimNodeType::Sequence:
        if (socket >= 5)
            return kind == AnimSocket::Modifier || kind == AnimSocket::IkLock || kind == AnimSocket::IkRule || kind == AnimSocket::KeyValues;
        if (socket >= 3) return kind == AnimSocket::Transition;
        if (socket == 2) return kind == AnimSocket::Pose;
        return socket == 0 ? kind == AnimSocket::Clip || kind == AnimSocket::ClipSet || kind == AnimSocket::Animation ||
                                 kind == AnimSocket::DeclareAnim
                           : kind == AnimSocket::Weights;
    case AnimNodeType::Command: return kind == AnimSocket::Clip || (socket == 1 && kind == AnimSocket::Animation);
    case AnimNodeType::Blend:
    case AnimNodeType::Walk:
        if (to.type == AnimNodeType::Blend ? socket < 2 : socket >= 9) return kind == AnimSocket::Pose;
        if (to.type == AnimNodeType::Blend && socket < 5) return kind == AnimSocket::Animation;
        return kind == AnimSocket::Clip || kind == AnimSocket::Animation || kind == AnimSocket::DeclareAnim;
    case AnimNodeType::Layer:
        if (socket == 2) return kind == AnimSocket::Pose;
        return kind == AnimSocket::Sequence || (socket == 1 && kind == AnimSocket::Declare);
    default: return false;
    }
}

void listOuts(const Document& document, Uid graph, std::vector<Uid>& outs)
{
    for (const auto& node : document.animNodes) {
        if (node.graph != graph) continue;

        if (node.type == AnimNodeType::Out) outs.push_back(node.uid);
        else if (node.type == AnimNodeType::Subgraph && !node.muted) listOuts(document, node.uid, outs);
    }
}

struct FlatAnimGraph
{
    std::vector<AnimLink> links; // node to node, without Subgraph and socket nodes
    std::vector<Uid> outs;       // Animation Outs in compile order, a Subgraph's at its place
    std::vector<Problem> problems;
};

// The links in the ordered input list; fixed sockets before it are not counted.
int linkedInputCount(const Document& document, Uid uid, int first = 0)
{
    return int(std::ranges::count_if(document.animLinks, [&](const AnimLink& link) { return link.to == uid && link.toSocket >= first; }));
}

// The first input of an ordered list: a Blend's clips, an Animation's or Sequence's entries.
int animOrderedFirst(AnimNodeType type)
{
    switch (type) {
    case AnimNodeType::Animation: return 2;
    case AnimNodeType::Blend:
    case AnimNodeType::Sequence: return 5;
    default: return 0;
    }
}

// The input socket that takes a Pose Param node: `which` is the axis of a Blend or Walk, 0 for the others.
int animPoseSocket(AnimNodeType type, int which = 0)
{
    switch (type) {
    case AnimNodeType::Blend: return which == 0 ? 0 : 1;
    case AnimNodeType::Walk: return which == 0 ? 9 : 10;
    case AnimNodeType::Sequence:
    case AnimNodeType::Layer: return 2;
    default: return -1;
    }
}

// The Sequence input that takes the Transition node it starts from, or with `exit` the one it ends in.
int animTransitionSocket(bool exit)
{
    return exit ? 4 : 3;
}

// The Blend input that takes the Animation it reads as its reference (0), comparison (1) or center (2).
int animReferenceSocket(int which)
{
    return 2 + which;
}

const AnimLink* inputLink(const Document& document, Uid uid, int socket)
{
    for (const auto& link : document.animLinks)
        if (link.to == uid && link.toSocket == socket) return &link;
    return nullptr;
}

// The root graph's Animation Out nodes in document order.
std::vector<Uid> animOuts(const Document& document)
{
    std::vector<Uid> outs;
    for (const auto& node : document.animNodes)
        if (node.type == AnimNodeType::Out && !node.graph) outs.push_back(node.uid);
    return outs;
}

// Ordered lists are read as contiguous inputs, so those of dropped links close up.
void closeInputGaps(const Document& document, std::vector<AnimLink>& links)
{
    for (const auto& node : document.animNodes) {
        const bool ordered = node.type == AnimNodeType::Out || node.type == AnimNodeType::Blend ||
                             node.type == AnimNodeType::Sequence || node.type == AnimNodeType::Animation;
        if (!ordered) continue;

        const int first = animOrderedFirst(node.type);
        std::vector<AnimLink*> own;
        for (auto& link : links)
            if (link.to == node.uid && link.toSocket >= first) own.push_back(&link);

        std::ranges::stable_sort(own, {}, [](const AnimLink* link) { return link->toSocket; });
        int next = first;
        for (auto* link : own) link->toSocket = next++;
    }
}

FlatAnimGraph flattenAnimGraph(const Document& document)
{
    FlatAnimGraph flat;
    const bool nested = std::ranges::any_of(document.animNodes, [](const AnimNode& node) { return node.type == AnimNodeType::Subgraph; });
    if (!nested) {
        flat.links = document.animLinks;
        flat.outs = animOuts(document);
        return flat;
    }

    listOuts(document, 0, flat.outs);

    for (const auto& link : document.animLinks) {
        const auto* to = document.findAnimNode(link.to);
        if (!to || to->type == AnimNodeType::Subgraph || to->type == AnimNodeType::GraphOutput) continue;
        if (animGraphMuted(document, to->graph)) continue;

        const auto source = animSourceOf(document, link.from, link.fromSocket);
        if (!source.node || source.muted) continue;

        // Only a link that crossed a border can carry what its input does not take.
        if (source.node->uid != link.from && !inputFits(*to, link.toSocket, animLinkKind(document, link))) {
            flat.problems.push_back({to->uid, "A Subgraph socket brings a link this input does not take."});
            continue;
        }
        flat.links.push_back({source.node->uid, link.to, source.socket, link.toSocket});
    }
    closeInputGaps(document, flat.links);
    return flat;
}

} // namespace

AnimSource animSourceOf(const Document& document, Uid from, int fromSocket)
{
    bool muted = false;

    // A loop through socket nodes ends once every node was passed.
    for (std::size_t step = 0; step <= document.animNodes.size(); ++step) {
        const auto* node = document.findAnimNode(from);
        if (!node) return {};
        muted = muted || node->muted;

        const AnimLink* link = nullptr;
        if (node->type == AnimNodeType::GraphInput) link = inputLink(document, node->graph, fromSocket);
        else if (node->type == AnimNodeType::Subgraph) link = graphOutputLink(document, node->uid, fromSocket);
        else return {node, fromSocket, muted || animGraphMuted(document, node->graph)};

        if (!link) return {};
        from = link->from;
        fromSocket = link->fromSocket;
    }
    return {};
}

const AnimNode* animInput(const Document& document, const AnimNode& node, int socket)
{
    const auto* link = inputLink(document, node.uid, socket);
    if (!link) return nullptr;

    const auto source = animSourceOf(document, link->from, link->fromSocket);
    return source.muted ? nullptr : source.node;
}

std::vector<Uid> animEntries(const Document& document, const AnimNode& node, AnimNodeType type)
{
    if (node.type != AnimNodeType::Sequence && node.type != AnimNodeType::Animation) return {};

    const int first = animOrderedFirst(node.type);
    std::vector<Uid> found;
    for (int i = 0; i < linkedInputCount(document, node.uid, first); ++i) {
        const auto* source = animInput(document, node, first + i);
        if (source && source->type == type) found.push_back(source->uid);
    }
    return found;
}

std::vector<const AnimNode*> animSequenceCells(const Document& document, const AnimNode& sequence)
{
    const auto* top = animInput(document, sequence, 0);
    if (!top) return {};
    if (top->type != AnimNodeType::Blend && top->type != AnimNodeType::Walk) return {top};

    const bool walk = top->type == AnimNodeType::Walk;
    const int first = walk ? 0 : animOrderedFirst(top->type);
    const int count = walk ? int(std::size(WalkInputs)) : linkedInputCount(document, top->uid, first);

    std::vector<const AnimNode*> cells;
    for (int i = 0; i < count; ++i)
        if (const auto* cell = animInput(document, *top, first + i)) cells.push_back(cell);
    return cells;
}

bool animUsesClipSettings(const Document& document, const AnimNode& sequence)
{
    const auto cells = animSequenceCells(document, sequence);
    return cells.empty() || std::ranges::any_of(cells, [](const AnimNode* cell) {
        return cell->type != AnimNodeType::Animation && cell->type != AnimNodeType::DeclareAnimation;
    });
}

AnimSocket animLinkKind(const Document& document, const AnimLink& link)
{
    const auto source = animSourceOf(document, link.from, link.fromSocket);
    return source.node ? outputKind(source.node->type) : declaredKind(document, link.from, link.fromSocket);
}

bool animGraphMuted(const Document& document, Uid graph)
{
    for (std::size_t step = 0; graph && step <= document.animNodes.size(); ++step) {
        const auto* node = document.findAnimNode(graph);
        if (!node) return false;
        if (node->muted) return true;
        graph = node->graph;
    }
    return false;
}

bool animCommandHasReference(const AnimCommand& command)
{
    switch (command.kind) {
    case AnimCommand::Subtract:
    case AnimCommand::Align:
    case AnimCommand::Match:
    case AnimCommand::MatchBlend:
    case AnimCommand::WorldspaceBlend:
    case AnimCommand::AppendAnim:
    case AnimCommand::RefMotion: return true;
    case AnimCommand::CopyPose: return !command.copyBindPose;
    default: return false;
    }
}

std::vector<Uid> animUpstream(const Document& document, Uid uid)
{
    std::vector<Uid> found;
    std::set<Uid> seen{uid};
    std::vector<Uid> stack{uid};

    while (!stack.empty()) {
        const Uid current = stack.back();
        stack.pop_back();

        for (const auto& link : document.animLinks) {
            if (link.to != current) continue;

            const auto source = animSourceOf(document, link.from, link.fromSocket);
            if (!source.node || !seen.insert(source.node->uid).second) continue;
            found.push_back(source.node->uid);
            stack.push_back(source.node->uid);
        }
    }
    return found;
}

namespace {


class Emitter
{
public:
    // The nodes and the link into each input, indexed once: a graph of a thousand slots is read many times per emit.
    explicit Emitter(const Document& document) : document_(document), flat_(flattenAnimGraph(document))
    {
        for (const auto& node : document.animNodes) nodes_.emplace(node.uid, &node);
        for (const auto& link : flat_.links) inputs_.emplace(std::pair{link.to, link.toSocket}, &link);
        script_.problems = flat_.problems;
    }

    AnimScript run()
    {
        declareParameters();

        for (const Uid out : flat_.outs) listOut(out);

        // Layers name other sequences; the ones no Out lists are written after the listed ones.
        while (!pending_.empty()) {
            const Uid uid = pending_.back();
            pending_.pop_back();
            if (emitted_.contains(uid)) continue;
            if (const auto* node = find(uid)) sequenceOf(*node);
        }
        return std::move(script_);
    }

private:
    void problem(Uid node, std::string message) { script_.problems.push_back({node, std::move(message)}); }

    const AnimNode* find(Uid uid) const
    {
        const auto found = nodes_.find(uid);
        return found == nodes_.end() ? nullptr : found->second;
    }

    // The node feeding an input, null when the input is free or its source is muted.
    const AnimNode* input(const AnimNode& node, int socket) const
    {
        const auto found = inputs_.find({node.uid, socket});
        const auto* source = found == inputs_.end() ? nullptr : find(found->second->from);
        return source && !source->muted ? source : nullptr;
    }

    int linked(Uid uid, int first) const
    {
        int count = 0;
        for (auto it = inputs_.lower_bound({uid, first}); it != inputs_.end() && it->first.first == uid; ++it) ++count;
        return count;
    }

    // animEntries over the index.
    std::vector<Uid> entries(const AnimNode& node, AnimNodeType type) const
    {
        if (node.type != AnimNodeType::Sequence && node.type != AnimNodeType::Animation) return {};

        const int first = animOrderedFirst(node.type);
        std::vector<Uid> found;
        for (int i = 0; i < linked(node.uid, first); ++i) {
            const auto* source = input(node, first + i);
            if (source && source->type == type) found.push_back(source->uid);
        }
        return found;
    }

    void addAnim(AnimScriptAnim anim)
    {
        animNames_.emplace(lowered(anim.anim.name), anim.node);
        script_.anims.push_back(std::move(anim));
    }

    void addSequence(AnimScriptSequence sequence)
    {
        sequenceNames_.insert(lowered(sequence.sequence.name));
        script_.sequences.push_back(std::move(sequence));
    }

    // Another node's animation already took the name.
    bool animTaken(const std::string& name, Uid node) const
    {
        const auto found = animNames_.find(lowered(name));
        return found != animNames_.end() && found->second != node;
    }

    bool sequenceTaken(const std::string& name) const { return sequenceNames_.contains(lowered(name)); }

    void listOut(Uid out)
    {
        std::vector<const AnimLink*> listed;
        for (const auto& link : flat_.links)
            if (link.to == out) listed.push_back(&link);
        std::ranges::stable_sort(listed, [](const AnimLink* a, const AnimLink* b) { return a->toSocket < b->toSocket; });

        for (const auto* link : listed) {
            const auto* node = find(link->from);
            if (!node || node->muted) continue;

            switch (node->type) {
            case AnimNodeType::IncludeModel: include(*node); break;
            case AnimNodeType::DeclareSequence: declared(*node); break;
            case AnimNodeType::DeclareAnimation: declaredAnim(*node); break;
            case AnimNodeType::Animation: namedAnim(*node); break;
            default: sequenceOf(*node); break;
            }
        }
    }

    // One Include Model node linked to several Outs is included once.
    void include(const AnimNode& node)
    {
        const bool listed = std::ranges::any_of(script_.includeModels, [&](const AnimScriptInclude& include) { return include.node == node.uid; });
        if (listed) {
            problem(node.uid, "The model is included more than once.");
            return;
        }
        script_.includeModels.push_back({node.name, node.uid});
    }

    int weightList(const AnimNode& node)
    {
        const auto found = weights_.find(node.uid);
        if (found != weights_.end()) return found->second;

        compile::WeightList list;
        list.name = node.name;
        for (const auto& entry : node.weights.entries) {
            compile::WeightList::Entry out;
            out.bone = entry.bone;
            out.weight = entry.weight;
            out.posweight = entry.posSet ? entry.posWeight : entry.weight;
            list.entries.push_back(std::move(out));
        }
        script_.weightLists.push_back(std::move(list));
        return weights_[node.uid] = int(script_.weightLists.size()) - 1;
    }

    // The Pose panel's parameters come first, in list order, so they get the lowest indices.
    void declareParameters()
    {
        for (const auto& declared : document_.poseParameters) {
            if (declared.name.empty()) continue;

            const bool taken = std::ranges::any_of(script_.poseParams, [&](const compile::PoseParam& existing) {
                return sameName(existing.name, declared.name);
            });
            if (taken) continue;

            compile::PoseParam param;
            param.name = declared.name;
            param.min = declared.min;
            param.max = declared.max;
            script_.poseParams.push_back(std::move(param));
            declared_.insert(lowered(declared.name));
        }
    }

    const AnimPoseParameter* declaredParameter(std::string_view name) const
    {
        const auto found = std::ranges::find_if(document_.poseParameters, [&](const AnimPoseParameter& param) {
            return sameName(param.name, name);
        });
        return found == document_.poseParameters.end() ? nullptr : &*found;
    }

    // The Pose Param node linked to an input, or null.
    const AnimNode* poseSource(const AnimNode& node, int socket) const
    {
        const auto* source = input(node, socket);
        return source && source->type == AnimNodeType::PoseParam ? source : nullptr;
    }

    // The name an input stands for: the linked Pose Param node, otherwise the typed name.
    std::string poseName(const AnimNode& node, int socket, const std::string& typed) const
    {
        const auto* source = poseSource(node, socket);
        return source ? source->name : typed;
    }

    // The state an entry or exit stands for: the linked Transition node, otherwise the typed name.
    std::string transitionName(const AnimNode& node, bool exit, const std::string& typed) const
    {
        const auto* source = input(node, animTransitionSocket(exit));
        return source && source->type == AnimNodeType::Transition ? source->name : typed;
    }

    // The animation a Blend reads by name: the linked Animation, otherwise the typed name.
    std::string referencedAnim(const AnimNode& node, int which, const std::string& typed)
    {
        const auto* source = input(node, animReferenceSocket(which));
        if (!source || source->type != AnimNodeType::Animation) return typed;
        return script_.anims[std::size_t(namedAnim(*source))].anim.name;
    }

    // A linked axis takes its name and range from the declared parameter the node names.
    AnimBlendAxis blendAxis(const AnimNode& node, int index) const
    {
        auto axis = node.blend.axis[index];
        const auto* source = poseSource(node, animPoseSocket(node.type, index));
        if (!source) return axis;

        axis.name = source->name;
        if (const auto* declared = declaredParameter(axis.name)) {
            axis.min = declared->min;
            axis.max = declared->max;
        }
        return axis;
    }

    void declarePose(const AnimNode& node, const AnimBlendAxis& axis)
    {
        if (axis.name.empty() || axis.calc) return;

        compile::PoseParam param;
        param.name = axis.name;
        param.min = axis.min;
        param.max = axis.max;
        if (axis.wrap || axis.loop != 0.0f) {
            param.flags |= kLooping;
            param.loop = axis.wrap ? axis.max - axis.min : axis.loop;
        }

        for (auto& existing : script_.poseParams) {
            if (!sameName(existing.name, param.name)) continue;

            // A declared parameter owns its range; the axis only adds looping when the parameter has none.
            if (declared_.contains(lowered(existing.name))) {
                if ((axis.wrap || axis.loop != 0.0f) && existing.flags == 0) {
                    existing.flags |= kLooping;
                    existing.loop = axis.wrap ? existing.max - existing.min : axis.loop;
                }
                return;
            }

            if (existing.min != param.min || existing.max != param.max || existing.flags != param.flags || existing.loop != param.loop)
                problem(node.uid, "Pose parameter \"" + param.name + "\" is declared with another range elsewhere.");
            return;
        }
        script_.poseParams.push_back(std::move(param));
    }

    static void applyProps(compile::CompileInput::InAnim& anim, const AnimProps& props)
    {
        anim.fps = props.fps;
        if (props.loop) anim.flags |= kLooping;
        if (props.snap) anim.flags |= kSnap;
        if (props.post) anim.flags |= kPost;
        if (props.noForceLoop) anim.flags |= kNoForceLoop;
        anim.ignorescale = props.ignoreScale;
        anim.noAutoIK = props.noAutoIk;

        if (props.fudgeLoop) {
            anim.fudgeloop = true;
            anim.flags |= kLooping;
        }
        if (props.startLoop != 0) {
            anim.looprestart = props.startLoop;
            anim.flags |= kLooping;
        }
        if (props.startLoopPercent != 0.0f) {
            anim.looprestartpercent = props.startLoopPercent;
            anim.flags |= kLooping;
        }

        if (props.originSet) {
            anim.adjust = props.origin;
            anim.adjustSet = true;
        }
        if (props.anglesSet) {
            anim.rotation = math::RadianEuler{props.angles.x * kDegToRad, props.angles.y * kDegToRad,
                                              (props.angles.z + 90.0f) * kDegToRad};
            anim.rotationSet = true;
        }
        anim.scale = props.scale;
        anim.disableAnimblocks = props.disableAnimBlocks;
        anim.isFirstSectionLocal = props.firstSectionLocal;
        anim.numNostallFrames = props.noStallFrames;
    }

    std::vector<AnimIkRule> ikRules(const AnimNode& node) const
    {
        std::vector<AnimIkRule> rules;
        for (const Uid uid : entries(node, AnimNodeType::IkRule)) rules.push_back(find(uid)->ikRule);
        return rules;
    }

    // The weight list on the Weights input and the fixed length, which run before the clip's own commands.
    void addSetup(compile::CompileInput::InAnim& anim, const AnimNode& node, const AnimProps& props)
    {
        const auto* weights = input(node, 1);
        if (weights && weights->type == AnimNodeType::WeightList) {
            weightList(*weights);
            anim.cmds.push_back({AnimCommand::Weights, weights->name});
        }
        if (props.numFrames > 0) {
            AnimCommand frames;
            frames.kind = AnimCommand::NumFrames;
            frames.numframes = props.numFrames;
            anim.cmds.push_back(frames);
        }
    }

    void checkProps(const AnimNode& node, const AnimProps& props)
    {
        if (props.fps <= 0.0f) problem(node.uid, "The frame rate must be above 0.");
        if (props.startLoop != 0 && props.startLoopPercent != 0.0f) problem(node.uid, "Start loop and percent start loop are both set.");
        if (props.numFrames < 0 || props.numFrames > pulse::limits::kMaxAnimFrames)
            problem(node.uid, "The frame count must be 1 to " + std::to_string(pulse::limits::kMaxAnimFrames) + ".");
    }

    // Walks the commands from `top` back to the clip; returns the clip node and the commands in script order.
    // A No Animation with no clip linked ends the chain itself and stands on the bind pose.
    const AnimNode* chain(const AnimNode& top, std::vector<const AnimNode*>& commands)
    {
        const AnimNode* current = &top;
        std::set<Uid> seen;

        while (current && current->type == AnimNodeType::Command) {
            if (!seen.insert(current->uid).second) return nullptr;
            commands.push_back(current);

            const auto* next = input(*current, 0);
            if (!next && current->command.kind == AnimCommand::NoAnim) break;
            current = next;
        }
        std::ranges::reverse(commands);
        if (!current) return nullptr;
        return current->type == AnimNodeType::Clip || current->type == AnimNodeType::Command ? current : nullptr;
    }

    static bool bindPoseClip(const AnimNode& clip) { return clip.type == AnimNodeType::Command || clip.clip.bindPose; }

    static Uid clipSource(const AnimNode& clip) { return bindPoseClip(clip) ? 0 : clip.clip.source; }

    // The animation a command names as its reference: a named animation, or a clip written as one of its own.
    std::string referenceName(const AnimNode& command)
    {
        const auto* ref = input(command, 1);
        if (!ref) {
            problem(command.uid, "Connect the reference clip.");
            return {};
        }
        if (ref->type == AnimNodeType::Animation) return script_.anims[std::size_t(namedAnim(*ref))].anim.name;

        std::vector<const AnimNode*> commands;
        const auto* clip = chain(*ref, commands);
        if (!clip) {
            problem(command.uid, "The reference clip does not lead back to an Anim Clip.");
            return {};
        }

        if (clip->type != AnimNodeType::Clip) {
            problem(command.uid, "The reference clip needs an Anim Clip to name it.");
            return {};
        }

        const std::string name = clip->name;
        const auto found = referenced_.find(ref->uid);
        if (found != referenced_.end()) return script_.anims[std::size_t(found->second)].anim.name;

        compile::CompileInput::InAnim anim;
        anim.name = name;
        fillClip(anim, *clip);
        for (const auto* inner : commands) anim.cmds.push_back(commandOf(*inner));
        addAnim({std::move(anim), clip->uid, clipSource(*clip)});
        referenced_[ref->uid] = int(script_.anims.size()) - 1;
        return name;
    }

    static void fillClip(compile::CompileInput::InAnim& anim, const AnimNode& clip)
    {
        anim.bindpose = bindPoseClip(clip);
        if (clip.type != AnimNodeType::Clip) return;

        anim.blockname = clip.clip.clip;
        anim.startframe = clip.clip.startFrame;
        anim.endframe = clip.clip.bindPose ? 0 : clip.clip.endFrame;
    }

    compile::CompileInput::InAnim::InCmd commandOf(const AnimNode& node)
    {
        auto cmd = node.command;
        if (animCommandHasReference(cmd)) cmd.name = referenceName(node);
        // The travel is measured at the frame it ends on.
        if (cmd.kind == AnimCommand::Motion) cmd.srcframe = cmd.motionEndFrame;
        return cmd;
    }

    int namedAnim(const AnimNode& node)
    {
        const auto found = named_.find(node.uid);
        if (found != named_.end()) return found->second;

        compile::CompileInput::InAnim anim;
        anim.name = node.name;
        applyProps(anim, node.animation);
        anim.ikrules = ikRules(node);
        checkProps(node, node.animation);
        addSetup(anim, node, node.animation);

        Uid source = 0;
        const auto* top = input(node, 0);
        if (!top) {
            problem(node.uid, "Connect an Anim Clip.");
        } else {
            std::vector<const AnimNode*> commands;
            const auto* clip = chain(*top, commands);
            if (!clip) {
                problem(node.uid, "The clip does not lead back to an Anim Clip.");
            } else {
                fillClip(anim, *clip);
                source = clipSource(*clip);
                for (const auto* command : commands) anim.cmds.push_back(commandOf(*command));
            }
        }

        if (animTaken(anim.name, node.uid))
            problem(node.uid, "Another animation is named \"" + anim.name + "\".");

        addAnim({std::move(anim), node.uid, source});
        return named_[node.uid] = int(script_.anims.size()) - 1;
    }

    int xnode(const std::string& name)
    {
        for (std::size_t i = 0; i < script_.xnodes.size(); ++i)
            if (sameName(script_.xnodes[i], name)) return int(i) + 1;
        script_.xnodes.push_back(name);
        return int(script_.xnodes.size());
    }

    // The Sequence node at the bottom of a layer chain, with the layers on the way, nearest first.
    const AnimNode* rootOf(const AnimNode& top, std::vector<const AnimNode*>& layers)
    {
        const AnimNode* current = &top;
        std::set<Uid> seen;

        while (current && current->type == AnimNodeType::Layer) {
            if (!seen.insert(current->uid).second) return nullptr;
            layers.push_back(current);
            current = input(*current, 0);
        }
        std::ranges::reverse(layers);
        return current && current->type == AnimNodeType::Sequence ? current : nullptr;
    }

    void sequenceOf(const AnimNode& top)
    {
        std::vector<const AnimNode*> layers;
        const auto* root = rootOf(top, layers);
        if (!root) {
            problem(top.uid, "A layer needs a Sequence at the start of its chain.");
            return;
        }
        if (!emitted_.insert(root->uid).second) {
            problem(root->uid, "The sequence is listed more than once.");
            return;
        }
        sequence(*root, layers);
    }

    // A `$declaresequence` slot: a name and the override flag, which lets an included model's sequence of that
    // name take the slot.
    void declared(const AnimNode& node)
    {
        AnimScriptSequence out;
        out.sequence.name = node.name;
        out.sequence.isDeclare = true;
        out.sequence.flags = kOverride;
        out.node = node.uid;
        out.members = {node.uid};

        if (sequenceTaken(node.name)) problem(node.uid, "Another sequence is named \"" + node.name + "\".");
        addSequence(std::move(out));
    }

    // A `$declareanimation` slot: an empty override animation an included model's animation of that name fills.
    // Written once however many Outs and sequences name it.
    int declaredAnim(const AnimNode& node)
    {
        const auto found = named_.find(node.uid);
        if (found != named_.end()) return found->second;

        compile::CompileInput::InAnim anim;
        anim.name = node.name;
        anim.isDeclare = true;
        anim.flags = kOverride;

        if (animTaken(node.name, node.uid)) problem(node.uid, "Another animation is named \"" + node.name + "\".");
        addAnim({std::move(anim), node.uid, 0});
        return named_[node.uid] = int(script_.anims.size()) - 1;
    }

    void sequence(const AnimNode& root, const std::vector<const AnimNode*>& layers)
    {
        const auto& data = root.sequence;
        AnimScriptSequence out;
        auto& seq = out.sequence;
        seq.name = root.name;
        out.node = root.uid;
        out.members = animUpstream(document_, root.uid);
        out.members.push_back(root.uid);

        if (sequenceTaken(seq.name)) problem(root.uid, "Another sequence is named \"" + seq.name + "\".");

        seq.fadeintime = data.fadeIn;
        seq.fadeouttime = data.fadeOut;
        seq.exitphase = data.exitPhase;
        if (data.snap) seq.flags |= kSnap;
        if (data.autoPlay) seq.flags |= kAutoplay;
        if (data.hidden) seq.flags |= kHidden;
        if (data.realTime) seq.flags |= kRealtime;
        if (data.post) seq.flags |= kPost;
        if (data.delta == AnimDeltaMode::Delta) seq.flags |= kDelta | kPost;
        if (data.delta == AnimDeltaMode::PreDelta) seq.flags |= kDelta;
        if (data.worldSpace) seq.flags |= kWorld | kPost;
        if (data.worldRelative) seq.flags |= kWorldAndRelative | kPost;
        if (!data.rootDriver.empty()) {
            seq.flags |= kRootXform;
            seq.rootdriverBone = data.rootDriver;
        }
        const auto poseCycle = poseName(root, animPoseSocket(root.type), data.poseCycle);
        if (!poseCycle.empty()) {
            seq.flags |= kCyclePose;
            seq.posecycle = poseCycle;
        }

        if (!data.activity.empty()) {
            seq.activityname = data.activity;
            seq.actweight = data.activityWeight != 0 ? data.activityWeight : -1;
        }
        for (const Uid uid : entries(root, AnimNodeType::ActivityModifier))
            seq.activitymodifiers.push_back(lowered(find(uid)->name));
        seq.events = data.events;
        seq.animtags = data.animTags;
        for (const Uid uid : entries(root, AnimNodeType::KeyValues)) {
            if (!seq.keyvalues.empty()) seq.keyvalues += '\n';
            seq.keyvalues += find(uid)->text;
        }
        for (const Uid uid : entries(root, AnimNodeType::IkLock)) seq.iklocks.push_back(find(uid)->ikLock);

        const auto entryState = transitionName(root, false, data.entryNode);
        const auto exitState = transitionName(root, true, data.exitNode);
        if (!entryState.empty() || !exitState.empty()) {
            seq.entrynode = xnode(entryState.empty() ? exitState : entryState);
            seq.exitnode = xnode(exitState.empty() ? entryState : exitState);
            if (data.reversible) seq.nodeflags |= 1;
        }

        cells(root, out);

        for (const auto* layer : layers) {
            compile::CompileInput::InAutoLayer entry;
            const auto& l = layer->layer;

            std::vector<const AnimNode*> inner;
            // A declared slot is layered by name; the included model's sequence fills it.
            const auto* target = input(*layer, 1);
            const bool declaredTarget = target && target->type == AnimNodeType::DeclareSequence;
            const auto* targetRoot = target && !declaredTarget ? rootOf(*target, inner) : nullptr;
            if (!targetRoot && !declaredTarget) {
                problem(layer->uid, "Connect the sequence to layer.");
                continue;
            }
            if (targetRoot && targetRoot->uid == root.uid) problem(layer->uid, "A sequence cannot layer itself.");

            entry.sequence = declaredTarget ? target->name : targetRoot->name;
            if (l.add) {
                if (l.local) {
                    entry.flags |= kAlLocal;
                    seq.flags |= kLocal;
                }
            } else {
                entry.start = l.start;
                entry.peak = l.peak;
                entry.tail = l.tail;
                entry.end = l.end;
                if (l.xfade) entry.flags |= kAlXfade;
                if (l.spline) entry.flags |= kAlSpline;
                if (l.noBlend) entry.flags |= kAlNoblend;
                if (l.local) {
                    entry.flags |= kAlLocal;
                    seq.flags |= kLocal;
                }
                const auto* poseNode = poseSource(*layer, animPoseSocket(layer->type));
                if (l.usePose || poseNode) {
                    entry.flags |= kAlPose;
                    entry.poseparameter = poseName(*layer, animPoseSocket(layer->type), l.poseParameter);
                }
            }
            seq.autolayers.push_back(std::move(entry));
            out.members.push_back(layer->uid);
            for (const Uid uid : animUpstream(document_, layer->uid)) out.members.push_back(uid);

            if (targetRoot && !emitted_.contains(targetRoot->uid)) pending_.push_back(targetRoot->uid);
        }

        std::ranges::sort(out.members);
        out.members.erase(std::unique(out.members.begin(), out.members.end()), out.members.end());
        addSequence(std::move(out));
    }

    // The animations of the sequence: one for a clip, the grid cells for a Blend or Walk node.
    void cells(const AnimNode& root, AnimScriptSequence& out)
    {
        auto& seq = out.sequence;
        const auto* top = input(root, 0);
        if (!top) {
            problem(root.uid, "Connect a clip.");
            return;
        }

        std::vector<const AnimNode*> sources;
        if (top->type == AnimNodeType::Blend || top->type == AnimNodeType::Walk) {
            blendSetup(*top, seq, sources);
        } else {
            sources.push_back(top);
        }

        std::vector<int> blends;
        std::vector<AnimCommand> firstCommands;
        bool usesSettings = false;
        for (std::size_t i = 0; i < sources.size(); ++i) {
            if (!sources[i]) {
                problem(top->uid, "A cell of the grid has no clip.");
                blends.push_back(-1);
                continue;
            }
            blends.push_back(cell(root, seq.name, *sources[i], int(i), firstCommands, usesSettings));
        }
        if (usesSettings) checkProps(root, root.sequence.anim);

        if (top->type == AnimNodeType::Blend) {
            seq.paramanim = referencedAnim(*top, 0, top->blend.reference);
            seq.paramcompanim = referencedAnim(*top, 1, top->blend.compare);
            seq.paramcenter = referencedAnim(*top, 2, top->blend.center);
        }

        if (blends.empty() || std::ranges::find(blends, -1) != blends.end()) return;

        seq.animIndex = blends.front();
        if (blends.size() > 1) seq.blendAnims = std::move(blends);
    }

    void blendSetup(const AnimNode& node, compile::CompileInput::InSequence& seq, std::vector<const AnimNode*>& sources)
    {
        if (node.type == AnimNodeType::Walk) {
            const auto& walk = node.walk;

            // Move X and Move Y keep their meaning when the axes are swapped; only the grid turns.
            AnimBlendAxis moves[2];
            for (int i = 0; i < 2; ++i) {
                moves[i].name = i == 0 ? walk.xName : walk.yName;
                moves[i].min = walk.min;
                moves[i].max = walk.max;

                if (const auto* source = poseSource(node, animPoseSocket(node.type, i))) {
                    moves[i].name = source->name;
                    if (const auto* declared = declaredParameter(source->name)) {
                        moves[i].min = declared->min;
                        moves[i].max = declared->max;
                    }
                }
            }
            const auto& first = walk.swapAxes ? moves[1] : moves[0];
            const auto& second = walk.swapAxes ? moves[0] : moves[1];

            seq.numblendparams = 2;
            seq.blendparams[0] = {first.name, first.min, first.max, false};
            seq.blendparams[1] = {second.name, second.min, second.max, false};
            seq.blendwidth = 3;

            declarePose(node, moves[0]);
            declarePose(node, moves[1]);

            // Cell (column, row): the first parameter runs along the columns. N is the high end of the first
            // parameter and E the high end of the second.
            constexpr int Column[9] = {1, 2, 2, 1, 0, 0, 0, 1, 2};
            constexpr int Row[9] = {1, 1, 2, 2, 2, 1, 0, 0, 0};
            sources.assign(9, nullptr);
            for (int cell = 0; cell < 9; ++cell) {
                const int column = walk.swapAxes ? Row[cell] : Column[cell];
                const int row = walk.swapAxes ? Column[cell] : Row[cell];
                sources[std::size_t(row * 3 + column)] = input(node, cell);
            }
            return;
        }

        const auto& blend = node.blend;
        seq.numblendparams = blend.axes;
        for (int i = 0; i < blend.axes; ++i) {
            const auto axis = blendAxis(node, i);
            seq.blendparams[i] = {axis.name, axis.min, axis.max, axis.calc};
            seq.paramattachment[i] = axis.calc ? axis.attachment : std::string();
            seq.paramcontrol[i] = axis.calc ? axis.control : 0;
            declarePose(node, axis);
        }
        seq.blendwidth = blend.blendWidth;

        const int first = animOrderedFirst(node.type);
        for (int i = 0; i < linked(node.uid, first); ++i) sources.push_back(input(node, first + i));

        const int count = int(sources.size());
        if (blend.blendWidth > 0 && count % blend.blendWidth != 0)
            problem(node.uid, "The clip count is not a multiple of the blend width.");
        if (blend.blendWidth == 0 && count >= 4) {
            int side = 0;
            while (side * side < count) ++side;
            if (side * side != count) problem(node.uid, "The grid is not square; set the blend width.");
        }
        if (blend.axes == 1 && count < 2) problem(node.uid, "Blend two or more clips.");
    }

    // An Animation brings its own settings; a clip takes the Sequence's, whatever its place in the blend. A later clip
    // with no commands repeats those of the first (`firstCommands`), as a `.qc` sequence body applies them to every clip.
    int cell(const AnimNode& root, const std::string& sequence, const AnimNode& source, int index,
             std::vector<AnimCommand>& firstCommands, bool& usesSettings)
    {
        if (source.type == AnimNodeType::Animation) return namedAnim(source);
        if (source.type == AnimNodeType::DeclareAnimation) return declaredAnim(source);

        std::vector<const AnimNode*> nodes;
        const auto* clip = chain(source, nodes);
        if (!clip) {
            problem(root.uid, "A clip does not lead back to an Anim Clip.");
            return -1;
        }

        compile::CompileInput::InAnim anim;
        fillClip(anim, *clip);
        applyProps(anim, root.sequence.anim);
        anim.ikrules = ikRules(root);
        addSetup(anim, root, root.sequence.anim);
        usesSettings = true;

        std::vector<AnimCommand> commands;
        for (const auto* node : nodes) commands.push_back(commandOf(*node));
        const bool implied = index == 0 || commands.empty();
        anim.name = implied ? "@" + sequence : sequence + "_" + std::to_string(index + 1);

        if (index == 0) firstCommands = commands;
        else if (commands.empty()) commands = firstCommands;
        anim.cmds.insert(anim.cmds.end(), commands.begin(), commands.end());

        const Uid sourceUid = clipSource(*clip);
        addAnim({std::move(anim), clip->uid, sourceUid});
        return int(script_.anims.size()) - 1;
    }

    const Document& document_;
    const FlatAnimGraph flat_; // the index below points into its links
    std::unordered_map<Uid, const AnimNode*> nodes_;
    std::map<std::pair<Uid, int>, const AnimLink*> inputs_;
    std::unordered_map<std::string, Uid> animNames_;
    std::unordered_set<std::string> sequenceNames_;
    AnimScript script_;
    std::map<Uid, int> named_, weights_, referenced_;
    std::set<std::string> declared_;
    std::set<Uid> emitted_;
    std::vector<Uid> pending_;
};

} // namespace

AnimScript emitAnimScript(const Document& document)
{
    return Emitter(document).run();
}

} // namespace pulse::mdlasm
