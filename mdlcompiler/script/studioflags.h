// studioflags.h - .mdl flag values the script loaders set, mirrored from format/mdl.h.

#ifndef PULSEMODEL_STUDIOFLAGS_H
#define PULSEMODEL_STUDIOFLAGS_H

namespace pulse::loader::detail {

// Animation/sequence flags mirrored from format/mdl.h.
constexpr int kStudioLooping = 0x0001;
constexpr int kStudioSnap = 0x0002;
constexpr int kStudioDelta = 0x0004;
constexpr int kStudioAutoplay = 0x0008;
constexpr int kStudioPost = 0x0010;
constexpr int kStudioRealtime = 0x0100;
constexpr int kStudioLocal = 0x0200;
constexpr int kStudioHidden = 0x0400;
constexpr int kStudioOverride = 0x0800;
constexpr int kStudioCyclePose = 0x0080;
constexpr int kStudioWorld = 0x4000;
constexpr int kStudioNoForceLoop = 0x8000;
constexpr int kStudioWorldAndRelative = 0x20000;
constexpr int kStudioRootXform = 0x40000;
// BSP contents flags, the subset $contents names (mirrored likewise)
constexpr int kContentsSolid = 0x1;
constexpr int kContentsGrate = 0x8;
constexpr int kContentsMonster = 0x2000000;
constexpr int kContentsDebris = 0x4000000;
constexpr int kContentsLadder = 0x20000000;
// autolayer flags (STUDIO_AL_*)
constexpr int kStudioAlSpline = 0x0040;
constexpr int kStudioAlXfade = 0x0080;
constexpr int kStudioAlNoblend = 0x0200;
constexpr int kStudioAlLocal = 0x1000;
constexpr int kStudioAlPose = 0x4000;

} // namespace pulse::loader::detail

#endif // PULSEMODEL_STUDIOFLAGS_H
