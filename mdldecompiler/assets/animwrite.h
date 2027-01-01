// animwrite.h - rebuilds the animation clips the .mdl/.ani were compiled from.

#ifndef MDLDECOMPILER_ANIMWRITE_H
#define MDLDECOMPILER_ANIMWRITE_H

#include <string>

#include "assets/dmxwrite.h"
#include "read/mdlfile.h"

namespace mdldecompiler {

// -smdanimation writes the clips as SMD instead of DMX.
void SetAnimFormat(bool smd);

// ".dmx" or ".smd" - what the .qc has to name.
const char* AnimExt();

// Detect and store the IK base-pose recovery (see Mdl::ikRecovered). Call once
// after the .mdl and its .ani are loaded, before any animation/sequence output.
void ComputeIkBaseRecovery(Mdl& m, const std::string& mdlPath);

// One anims/<name>.<ext> per local animation that carries data, named by the
// AnimRefs() alias the .qc writes. `mdlPath` locates a sibling .ani for
// demand-loaded clips. Reports what it wrote and never fails the decompile.
void WriteAnimationFiles(const Mdl& m, const std::string& mdlPath, const std::string& dir);

// Local animation `anim` as WriteAnimationFiles writes it, reading block data from
// m.ani. False when that data is missing or short.
bool DecodeClip(const Mdl& m, int anim, std::vector<std::vector<AnimPose>>& frames);

// Frame 0 of the first animation the written script declares, as the .mdl stores it. The compiler
// poses a single-body collision hull with it. False when no clip can be read.
bool FirstClipPose(const Mdl& m, const std::string& mdlPath, std::vector<AnimPose>& pose);

// The skeleton's bind pose in the space DecodeClip returns.
std::vector<AnimPose> BindPose(const Mdl& m);

} // namespace mdldecompiler

#endif // MDLDECOMPILER_ANIMWRITE_H
