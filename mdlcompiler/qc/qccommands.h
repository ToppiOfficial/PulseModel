// qccommands.h - the .qc command handlers, by file, and what they share. The kCommands table (qcloader.cpp) names them.

#ifndef PULSEMODEL_QCCOMMANDS_H
#define PULSEMODEL_QCCOMMANDS_H

#include <filesystem>
#include <string>
#include <vector>

#include "qc/qcreader.h"

namespace pulse::loader::detail {

// qcloader.cpp: the dispatch loop, which $include and macros reenter, and the kCommands lookup.
bool RunCommands(QcReader& c);
bool IsCommandName(const std::string& name);

// qcpreprocess.cpp
bool Tokenize(const std::string& s, const std::string& file, const std::string& path,
              std::vector<Token>& out, std::string* err);
void StripUtf8Bom(std::string& text);
const std::string* UnsavedText(const QcReader& c, const fs::path& path);
size_t CommandExtent(const QcReader& c);
bool ExpandCommandVars(QcReader& c);
bool ExpandMacro(QcReader& c, const Token& cmd, const QcReader::Macro& m);
bool CmdPushD(QcReader& c, const Token& cmd);
bool CmdPopD(QcReader& c, const Token&);
bool CmdAddSearchDir(QcReader& c, const Token& cmd);
bool CmdAddIncludeSearchDir(QcReader& c, const Token& cmd);
bool CmdBreak(QcReader& c, const Token& cmd);
bool CmdPrint(QcReader& c, const Token& cmd);
bool CmdAssert(QcReader& c, const Token& cmd);
bool CmdQcAssert(QcReader& c, const Token& cmd);
bool CmdDefineVariable(QcReader& c, const Token& cmd);
bool CmdRedefineVariable(QcReader& c, const Token& cmd);
bool CmdDefineMacro(QcReader& c, const Token& cmd);
bool CmdEndMacroOutside(QcReader& c, const Token& cmd);
bool CmdIf(QcReader& c, const Token& cmd);
bool CmdIfdef(QcReader& c, const Token& cmd);
bool CmdIfndef(QcReader& c, const Token& cmd);
bool CmdSwitch(QcReader& c, const Token& cmd);
bool CmdElifOutside(QcReader& c, const Token& cmd);
bool CmdCaseOutside(QcReader& c, const Token& cmd);

// qcmeshedit.cpp
bool ParseEditMesh(QcReader& c, const Token& cmd, MeshEdit& edit);
bool ParseEditSkeleton(QcReader& c, const Token& cmd, MeshEdit& edit);

// qcmodel.cpp
bool CmdModelName(QcReader& c, const Token& cmd);
bool CmdWrinkleScale(QcReader& c, const Token& cmd);
bool CmdRenderMesh(QcReader& c, const Token& cmd);
bool CmdModelGroup(QcReader& c, const Token& cmd);
bool CmdModelGroupPreset(QcReader& c, const Token& cmd);
bool CmdDataModelJoints(QcReader& c, const Token& cmd);
bool CmdDataModelFlexes(QcReader& c, const Token& cmd);
bool CmdLegacyBody(QcReader& c, const Token& cmd);
bool CmdModel(QcReader& c, const Token& cmd);
bool CmdRenderMeshCmdList(QcReader& c, const Token& cmd);

// qcanimation.cpp
bool HasActPrefix(const std::string& o);
int ApplyAnimOption(QcReader& c, const Token& t, cm::CompileInput::InAnim& a);
bool ParseAnimBody(QcReader& c, const Token& cmd, const std::string& name,
                   cm::CompileInput::InAnim& a);
bool ParseEvent(QcReader& c, const Token& cmd, cm::CompileInput::InSequence& seq);
int LookupControl(const std::string& s);
int LookupXNode(QcReader& c, const std::string& name);
bool CmdCmdList(QcReader& c, const Token& cmd);
bool CmdAnimation(QcReader& c, const Token& cmd);
bool CmdBindPoseAnimation(QcReader& c, const Token& cmd);
bool CmdDeclareAnimation(QcReader& c, const Token& cmd);
bool CmdDeclareSequence(QcReader& c, const Token& cmd);
bool CmdIncludeModel(QcReader& c, const Token& cmd);
bool CmdSkipTransition(QcReader& c, const Token& cmd);
bool CmdCalcTransitions(QcReader& c, const Token&);
bool CmdAnimationCullMethod(QcReader& c, const Token& cmd);
bool CmdDefaultFps(QcReader& c, const Token& cmd);
bool CmdMotionRollback(QcReader& c, const Token& cmd);
bool CmdNoSequence(QcReader&, const Token&);
bool CmdDefaultFadeIn(QcReader& c, const Token& cmd);
bool CmdDefaultFadeOut(QcReader& c, const Token& cmd);
bool CmdLCaseAllSequences(QcReader& c, const Token&);
bool CmdAllowActivityName(QcReader& c, const Token& cmd);
bool CmdSectionFrames(QcReader& c, const Token& cmd);
bool CmdAnimBlockSize(QcReader& c, const Token& cmd);
bool CmdBoneSaveFrame(QcReader& c, const Token& cmd);

// qcsequence.cpp
bool CmdSequence(QcReader& c, const Token& cmd);
bool CmdBindPoseSequence(QcReader& c, const Token& cmd);
bool CmdAppend(QcReader& c, const Token& cmd);
bool CmdPrepend(QcReader& c, const Token& cmd);
bool CmdContinue(QcReader& c, const Token& cmd);
bool CmdPoseParameter(QcReader& c, const Token& cmd);
bool CmdIkChain(QcReader& c, const Token& cmd);
bool CmdIkAutoplayLock(QcReader& c, const Token& cmd);
bool CmdWeightList(QcReader& c, const Token& cmd);
bool CmdDefaultWeightList(QcReader& c, const Token& cmd);

// qcflex.cpp
bool CmdBoneFlexDriver(QcReader& c, const Token& cmd);
bool CmdFlexController(QcReader& c, const Token& cmd);
bool CmdFlex2Way(QcReader& c, const Token& cmd);
bool CmdFlexNWay(QcReader& c, const Token& cmd);
bool CmdFlexLocalVar(QcReader& c, const Token& cmd);
bool CmdFlexRule(QcReader& c, const Token& cmd);
bool CmdEyeball(QcReader& c, const Token& cmd);
bool CmdMouth(QcReader& c, const Token& cmd);
bool CmdEyelid(QcReader& c, const Token& cmd);
bool CmdFlexCorrective(QcReader& c, const Token& cmd);
bool CmdFlexDominate(QcReader& c, const Token& cmd);
bool CmdMorphSplitStereo(QcReader& c, const Token& cmd);
bool CmdRenameMorph(QcReader& c, const Token& cmd);
bool CmdFlexCullMethod(QcReader& c, const Token& cmd);

// qcbones.cpp
bool WantOpenBrace(QcReader& c, const Token& cmd, const std::string& what);
bool CmdAttachment(QcReader& c, const Token& cmd);
bool CmdDeclareAttachment(QcReader& c, const Token& cmd);
bool CmdBoneCullMethod(QcReader& c, const Token& cmd);
bool CmdCollapseBones(QcReader&, const Token&);
bool CmdSkinnedLods(QcReader&, const Token&);
bool CmdRealignBones(QcReader& c, const Token&);
bool CmdLockBoneLengths(QcReader& c, const Token&);
bool CmdLimitRotation(QcReader& c, const Token& cmd);
bool CmdRoot(QcReader& c, const Token& cmd);
bool CmdUnlockDefineBones(QcReader& c, const Token&);
bool CmdDefineBone(QcReader& c, const Token& cmd);
bool CmdBoneMerge(QcReader& c, const Token& cmd);
bool CmdDoNotCollapse(QcReader& c, const Token& cmd);
bool CmdRealignBone(QcReader& c, const Token& cmd);
bool CmdNoRealign(QcReader& c, const Token& cmd);
bool CmdRenameBone(QcReader& c, const Token& cmd);
bool CmdAlwaysCollapse(QcReader& c, const Token& cmd);
bool CmdHierarchy(QcReader& c, const Token& cmd);
bool CmdJiggleBone(QcReader& c, const Token& cmd);
bool CmdDriverBone(QcReader& c, const Token& cmd);
bool CmdDriverAimAt(QcReader& c, const Token& cmd);
bool CmdProceduralBones(QcReader& c, const Token& cmd);
bool CmdHitboxSet(QcReader& c, const Token& cmd);
bool CmdHboxOutsideSet(QcReader& c, const Token& cmd);
bool CmdHGroup(QcReader& c, const Token& cmd);
bool CmdRenameHboxSet(QcReader& c, const Token& cmd);

// qcmaterials.cpp
bool CmdCdMaterials(QcReader& c, const Token& cmd);
bool CmdRenameMaterial(QcReader& c, const Token& cmd);
bool CmdOverrideMaterial(QcReader& c, const Token& cmd);
bool CmdCollapseMaterial(QcReader& c, const Token& cmd);
bool CmdAllowRootLods(QcReader& c, const Token& cmd);
bool CmdMinLod(QcReader& c, const Token& cmd);
bool CmdLod(QcReader& c, const Token& cmd);
bool CmdLodCmdList(QcReader& c, const Token& cmd);
bool CmdTextureGroup(QcReader& c, const Token& cmd);
bool CmdMeshSortOrder(QcReader& c, const Token& cmd);

// qcphysics.cpp
bool WantVec3(QcReader& c, const Token& cmd, pm::Vector3& v);
bool CmdPhysicsModel(QcReader& c, const Token& cmd);
bool CmdCollisionModel(QcReader& c, const Token& cmd);
bool CmdCollisionJoints(QcReader& c, const Token& cmd);
bool CmdDataModelPhysics(QcReader& c, const Token& cmd);
bool CmdPhysicsOutsideModel(QcReader& c, const Token& cmd);

// qcsettings.cpp
bool IsOriginWord(const std::string& w);
bool IsAnglesWord(const std::string& w);
bool ParseKeyValues(QcReader& c, const Token& cmd, std::string& out,
                    bool normalizeModelPaths = false);
bool CmdKeyValues(QcReader& c, const Token& cmd);
bool CmdCollisionText(QcReader& c, const Token& cmd);
bool CmdModelArchetype(QcReader& c, const Token& cmd);
bool CmdStaticProp(QcReader& c, const Token&);
bool CmdSimpleProp(QcReader& c, const Token&);
bool CmdAutoCenter(QcReader& c, const Token&);
bool CmdForceWriteVertexData(QcReader& c, const Token&);
bool CmdFitBoneWeights(QcReader& c, const Token& cmd);
bool CmdFlexOptimize(QcReader& c, const Token& cmd);
bool CmdVtxFormat(QcReader& c, const Token& cmd);
bool CmdDx80(QcReader& c, const Token&);
bool CmdModelBudget(QcReader& c, const Token& cmd);
bool CmdRenderPass(QcReader& c, const Token& cmd);
bool CmdOpaque(QcReader& c, const Token&);
bool CmdMostlyOpaque(QcReader& c, const Token&);
bool CmdSetBindPose(QcReader& c, const Token& cmd);
bool CmdSetFlex(QcReader& c, const Token& cmd);
bool CmdSurfaceProp(QcReader& c, const Token& cmd);
bool CmdContents(QcReader& c, const Token& cmd);
bool CmdJointContents(QcReader& c, const Token& cmd);
bool CmdJointSurfaceProp(QcReader& c, const Token& cmd);
bool CmdTransformModel(QcReader& c, const Token& cmd);
bool CmdOrigin(QcReader& c, const Token& cmd);
bool CmdScale(QcReader& c, const Token& cmd);
bool CmdUpAxis(QcReader& c, const Token& cmd);
bool CmdAmbientBoost(QcReader& c, const Token&);
bool CmdDoNotCastShadows(QcReader& c, const Token&);
bool CmdForcePhonemeCrossfade(QcReader& c, const Token&);
bool CmdNoForcedFade(QcReader& c, const Token&);
bool CmdCastTextureShadows(QcReader& c, const Token&);
bool CmdConstantDirectionalLight(QcReader& c, const Token& cmd);
bool CmdSkipBoneInBBox(QcReader& c, const Token&);
bool CmdBBox(QcReader& c, const Token& cmd);
bool CmdCBox(QcReader& c, const Token& cmd);
bool CmdIllumPosition(QcReader& c, const Token& cmd);
bool CmdEyePosition(QcReader& c, const Token& cmd);
bool CmdMaxEyeDeflection(QcReader& c, const Token& cmd);

} // namespace pulse::loader::detail

#endif // PULSEMODEL_QCCOMMANDS_H
