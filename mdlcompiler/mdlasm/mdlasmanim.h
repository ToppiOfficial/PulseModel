// mdlasmanim.h - the animations and sequences an Animation Graph writes.

#ifndef PULSEMODEL_MDLASMANIM_H
#define PULSEMODEL_MDLASMANIM_H

#include <string>
#include <vector>

#include "compile/compile.h"
#include "mdlasm/mdlasmdoc.h"

namespace pulse::mdlasm {

struct Problem
{
    Uid node = 0;
    std::string message;
};

struct AnimScriptAnim
{
    compile::CompileInput::InAnim anim;
    Uid node = 0;   // the Animation or Clip node the animation comes from
    Uid source = 0; // the embedded source it reads, 0 for the bind pose
};

struct AnimScriptSequence
{
    compile::CompileInput::InSequence sequence;
    Uid node = 0;               // the Sequence or Declare Sequence node
    std::vector<Uid> members;   // every node the sequence draws on, for the highlight
};

struct AnimScriptInclude
{
    std::string path; // below models/, as `$includemodel` takes it
    Uid node = 0;
};

struct AnimScript
{
    // In Animation Out order, which is the order the included models are merged in.
    std::vector<AnimScriptInclude> includeModels;
    std::vector<compile::WeightList> weightLists;
    std::vector<compile::PoseParam> poseParams;
    // Transition node names; a sequence's entry and exit node are 1-based indexes into this list.
    std::vector<std::string> xnodes;
    std::vector<AnimScriptAnim> anims;
    std::vector<AnimScriptSequence> sequences;
    std::vector<Problem> problems;
};

// The graph as the compiler reads it. Only what Animation Out reaches is written: its order, then what the
// sequences name (layers) after it. A muted node is left out.
AnimScript emitAnimScript(const Document& document);

// The node behind an output: Graph Input and Subgraph outputs are followed to what feeds them.
struct AnimSource
{
    const AnimNode* node = nullptr; // null when the path ends in a free socket
    int socket = 0;
    bool muted = false;             // the node, its Subgraph or a socket node on the way is muted
};

AnimSource animSourceOf(const Document& document, Uid from, int fromSocket);
// What a link carries: the output of the node behind it, else the kind of the free interface socket.
AnimSocket animLinkKind(const Document& document, const AnimLink& link);
// Whether a Subgraph holding the graph is muted, `graph` itself included.
bool animGraphMuted(const Document& document, Uid graph);

// The nodes a Sequence or Animation reads, upstream of `uid` (not including it).
std::vector<Uid> animUpstream(const Document& document, Uid uid);

// The node feeding an input, null when the input is free or its source is muted.
const AnimNode* animInput(const Document& document, const AnimNode& node, int socket);
// The entries of one type a Sequence or Animation lists, in order; muted ones are left out.
std::vector<Uid> animEntries(const Document& document, const AnimNode& node, AnimNodeType type);
// What a Sequence plays: the cells of its blend, else the one clip or animation linked to it.
std::vector<const AnimNode*> animSequenceCells(const Document& document, const AnimNode& sequence);
// Whether a Sequence's own clip settings apply: false when it only plays Animation nodes, which have their own.
bool animUsesClipSettings(const Document& document, const AnimNode& sequence);

// Whether the command takes a second clip (its reference animation) as an input.
bool animCommandHasReference(const AnimCommand& command);

} // namespace pulse::mdlasm

#endif // PULSEMODEL_MDLASMANIM_H
