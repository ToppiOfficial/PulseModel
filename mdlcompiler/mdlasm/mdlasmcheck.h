// mdlasmcheck.h - warnings for what a model assembly holds that the compile accepts but skips, ignores or cannot use as
// meant. A problem that stops the compile is reported where it stops.

#ifndef PULSEMODEL_MDLASMCHECK_H
#define PULSEMODEL_MDLASMCHECK_H

#include "mdlasm/mdlasmanim.h"
#include "mdlasm/mdlasmdoc.h"

namespace pulse::mdlasm {

// Everything but the Animation Graph. `document` has its prefabs merged (MergePrefabs).
void WarnInputs(const Document& document);

// The Animation Graph and the pose parameters, with the script the graph wrote.
void WarnAnimationInputs(const Document& document, const AnimScript& script);

} // namespace pulse::mdlasm

#endif // PULSEMODEL_MDLASMCHECK_H
