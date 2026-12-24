// apianimation.h - the -api records that describe a model's animations and sequences.

#ifndef MDLDECOMPILER_APIANIMATION_H
#define MDLDECOMPILER_APIANIMATION_H

#include <string>

#include "read/mdlfile.h"

namespace mdldecompiler {

void RecordAnimationData(const Mdl& m, const std::string& dir);

} // namespace mdldecompiler

#endif // MDLDECOMPILER_APIANIMATION_H
