// scriptapply.h - the semantic half of the compile-script commands, shared by the .qc loader
// (which parses tokens into these values) and the .mdlasm loader (which builds them from a document).

#ifndef PULSEMODEL_SCRIPTAPPLY_H
#define PULSEMODEL_SCRIPTAPPLY_H

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include "script/dmxrig.h"
#include "script/scriptstate.h"

namespace pulse::loader::detail {

// $rendermesh: loads the source, runs its decimate and edit blocks, registers it by `name`.
bool ApplyRenderMesh(ScriptState& c, int startLine, const std::string& name, const std::string& file,
                     MeshEdit& edit);

// One choice of a $modelgroup, appended to `part`.
bool ApplyModelChoice(ScriptState& c, int line, const std::string& where,
                      const std::vector<source::Source*>& refs,
                      const std::vector<std::string>& refNames,
                      const std::vector<std::string>& defName, bool named,
                      const std::string& studio, cm::CompileInput::InBodyPart& part);

// $modelname.
bool ApplyModelName(ScriptState& c, int line, const std::string& name);
// $illumposition: the position as written plus the bone it follows (empty = static).
bool ApplyIllumPosition(ScriptState& c, int line, const pm::Vector3& pos, const std::string& bone);
// $renamematerial and $collapsematerial.
bool ApplyRenameMaterial(ScriptState& c, int line, const std::string& from, std::string to);
bool ApplyCollapseMaterial(ScriptState& c, int line, std::string from, std::string to);

// Bone commands. FindOrAddMarkup is the shared per-bone entry that $bonemerge, $donotcollapse and
// $norealign write their flags into.
bool ApplyDefineBone(ScriptState& c, int line, cm::ImportBone ib);
bool ApplyRealignBone(ScriptState& c, int line, const std::string& name, const cm::BoneRealignEdit& edit);
cm::BoneMarkup& FindOrAddMarkup(ScriptState& c, const std::string& name);

// Script degrees to radians and back, rounded the way stock studiomdl does.
float DegToRad(float deg);
float RadToDeg(float rad);

// Attachments, hitboxes and bone markup. AddTrigger appends one $driverbone trigger (degrees in,
// scaled position); `capped` drops the ones past kMaxProceduralTriggers.
bool ApplyAttachment(ScriptState& c, ScriptState::PendingAttachment a);
void ApplyDeclareAttachment(ScriptState& c, std::string name);
bool ApplyHbox(ScriptState& c, int line, cm::HitboxSet& set, cm::HitBox hb);
bool ApplyHitboxSet(ScriptState& c, int line, cm::HitboxSet set);
bool ApplyJiggleBone(ScriptState& c, int line, cm::JiggleBone jb);
bool ApplyProceduralBone(ScriptState& c, int line, cm::ProceduralBone pb);
bool ApplyAimAtBone(ScriptState& c, int line, cm::AimAtBone ab);
bool ApplyIkChain(ScriptState& c, int line, cm::IkChain chain);
bool ApplyIkAutoplayLock(ScriptState& c, int line, cm::IkLock lock);
bool AddTrigger(ScriptState& c, int line, cm::ProceduralBone& pb, float tolDeg,
                const pm::Vector3& driverRotDeg, const pm::Vector3& helperRotDeg,
                const pm::Vector3& pos, bool absolutePose, bool capped = true);

// Animations and sequences. ApplyAnimation registers a named $animation, AddImpliedAnimation one only a $sequence
// owns (it returns the index into the animation list). ApplySequence takes the indexes of its blend animations;
// `inherit` copies anim 0's settings onto the implied ones after it, as the .qc reader does.
bool ApplyWeightList(ScriptState& c, int line, cm::WeightList list);
bool ApplyPoseParameter(ScriptState& c, int line, const cm::PoseParam& param);
bool ApplyAnimation(ScriptState& c, int line, cm::CompileInput::InAnim anim);
int AddImpliedAnimation(ScriptState& c, cm::CompileInput::InAnim anim);
bool ApplySequence(ScriptState& c, int line, cm::CompileInput::InSequence seq, std::vector<int> blends, bool inherit);
// $includemodel (a compiled .mdl below models/) and $declaresequence (an override slot an included model fills).
// `command` is how the script spelled the command, for the messages.
bool ApplyIncludeModel(ScriptState& c, int line, const std::string& command, const std::string& name);
void ApplyDeclareSequence(ScriptState& c, std::string name);

// A $lod / $shadowlod block, and the model lookup its rules use: a render mesh name, a source
// file name or a fused choice by its name.
bool ApplyLod(ScriptState& c, int line, cm::ScriptLod lod);
source::Source* FindModelSource(ScriptState& c, const std::string& name);

// Physics shapes, and the two rig imports a prefab makes.
bool ApplyPhysShape(ScriptState& c, int line, const std::string& mode, const std::string& ref,
                    const std::string& importType, cm::PhysicsShape& sh);
bool ApplyPhysShapeAdd(ScriptState& c, int line, cm::PhysicsShape sh);
bool LoadPhysicsFileShape(ScriptState& c, int line, const std::string& ref, cm::PhysicsShape& sh);
// The rig parts an import takes, comma-joined for the load print.
std::string RigImportList(std::initializer_list<std::pair<bool, const char*>> opts);
bool ApplyDataModelJoints(ScriptState& c, int line, const std::string& file, bool jiggle, bool procedural,
                          bool hitboxes, bool attachments, const HitboxImport* hitboxImport = nullptr);
bool ApplyDataModelPhysics(ScriptState& c, int line, const std::string& file);

// The passes that need the whole script read; run once after the last command.
bool FinishScript(ScriptState& c, cm::CompileInput& out, std::string* err);

} // namespace pulse::loader::detail

#endif // PULSEMODEL_SCRIPTAPPLY_H
