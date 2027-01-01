// firstpersonlegs.h - what the two files of the legs model share. Private to compile/.

#ifndef PULSEMODEL_FIRSTPERSONLEGS_H
#define PULSEMODEL_FIRSTPERSONLEGS_H

#include <string>
#include <vector>

#include "compile/compile.h"

namespace pulse::compile::detail {

// The bone of that name, or -1. A name the model does not have is warned about as `what`.
int FindNamedBone(const CompiledModel& model, const FirstPersonLegs& legs, const std::string& name, const char* what);

// The jigglebones that hang from an anchor bone, each with the jigglebones that follow it down its chain.
std::vector<char> HeldJigglebones(const CompiledModel& model, const std::vector<char>& anchors);

// Moves every bone index the model stores outside its bone table and vertices to place[index], and the parents of the bones.
void RenumberBones(CompiledModel& model, const std::vector<int>& place);

// Moves the skin and attachments between the spine bone and the chest, and all above it, onto still bones made here, so no
// animation shifts them. `culled` holds one entry per bone and gets the new ones. Without a spine bone nothing changes.
void HoldTorsoStill(CompiledModel& model, const CompileInput& input, const FirstPersonLegs& legs, std::vector<char>& culled);

} // namespace pulse::compile::detail

#endif
