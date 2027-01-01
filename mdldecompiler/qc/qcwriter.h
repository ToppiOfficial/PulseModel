// qcwriter.h - writing the .qc: the output file, number and file name spelling, and each file's sections.

#ifndef MDLDECOMPILER_QCWRITER_H
#define MDLDECOMPILER_QCWRITER_H

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "assets/animwrite.h"
#include "assets/flexrig.h"
#include "read/mdlread.h"

namespace mdldecompiler {

// Angles we recover through trig (acos, MatrixAngles' atan2/asin) come back a
// hair off - 22 degrees reads as 21.999996. Snap to the places that survive the
// round trip. Numbers read straight out of the file are exact and skip this.
inline std::string Deg(float radians) {
    return F(static_cast<float>(std::round(radians * pm::kRad2Deg * 10000.0) / 10000.0));
}

inline std::string V3Deg(const pm::Vector3& radians) {
    return Deg(radians.x) + " " + Deg(radians.y) + " " + Deg(radians.z);
}

// $definebone and $attachment read their angles as QAngle degrees - pitch, yaw,
// roll - while a RadianEuler holds the same rotation as (roll, pitch, yaw).
// Writing one straight out cycles the three components and the recompile
// rebinds every vertex to a twisted skeleton. ($driverbone is the exception -
// its triggers are RadianEuler-ordered, so they go out through V3Deg.)
inline std::string QAngleDeg(const pm::RadianEuler& r) {
    return Deg(r.y) + " " + Deg(r.z) + " " + Deg(r.x);
}

// The compiler swizzles a script-space point into model space as (-y, x, z);
// $eyeposition and the bone-less $illumposition both go through it.
inline pm::Vector3 Unswizzle(const pm::Vector3& v) {
    return {v.y, -v.x, v.z};
}

struct Qc {
    std::FILE* f;
    std::string* sink = nullptr; // set to capture output instead of writing it
    void Line(const std::string& s) {
        if (sink)
            sink->append(s).append("\n");
        else
            std::fprintf(f, "%s\n", s.c_str());
    }
    void Blank() { Line(""); }
};

// Source filenames. studiomdl's $addsearchdir does nothing, so a studiomdl .qc
// spells the folder into every reference instead.
inline std::string MeshFile(const std::string& name) {
    return (g_studiomdl ? "meshes/" : "") + name + ".dmx";
}
inline std::string AnimFile(const std::string& name) {
    return (g_studiomdl ? "anims/" : "") + name + AnimExt();
}

// Re-emit captured text at `indent`, blank lines left blank.
inline void Indent(Qc& q, const std::string& text, const char* indent) {
    for (size_t p = 0; p < text.size();) {
        const size_t e = text.find('\n', p);
        const std::string line = text.substr(p, e - p);
        q.Line(line.empty() ? line : indent + line);
        p = e == std::string::npos ? text.size() : e + 1;
    }
}

// qcwritemodel.cpp
void WriteHeader(Qc& q, const Mdl& m);
void WriteMaterials(Qc& q, const Mdl& m);
void PrintMaterials(const Mdl& m);
void WriteSkins(Qc& q, const Mdl& m);
void WriteBodyParts(Qc& q, const Mdl& m, const std::vector<std::vector<std::string>>& meshNames,
                    const std::string& faceBody);
void WriteIncludeModels(Qc& q, const Mdl& m);
void EmitKeyValues(Qc& q, const std::string& text, std::string indent,
                   bool normalizeModelPaths = false);
void WriteKeyValues(Qc& q, const Mdl& m);

// qcwritebones.cpp
void WriteBones(Qc& q, const Mdl& m);
void WriteBoneMerges(Qc& q, const Mdl& m);
void WriteJiggleBones(Qc& q, const Mdl& m);
void WriteDriverBones(Qc& q, const Mdl& m);
void WriteAimAtBones(Qc& q, const Mdl& m);
void WriteProceduralBones(Qc& q, const Mdl& m, const std::string& dir);
void WriteAttachments(Qc& q, const Mdl& m);
void WriteHitboxes(Qc& q, const Mdl& m);

// qcwritephysics.cpp
void WritePhysics(Qc& q, const Mdl& m, const std::string& mdlPath, const std::string& dir);

// qcwriteflex.cpp
std::string FaceMesh(const Mdl& m, const std::vector<std::vector<std::string>>& names);
std::vector<std::string> RigMeshes(const Mdl& m, const FlexRig& rig,
                                   const std::vector<std::vector<std::string>>& names);
void WriteEyes(Qc& q, const Mdl& m, const std::string& faceMesh);
void WriteFlexes(Qc& q, const Mdl& m, const FlexRig& rig,
                 const std::vector<std::string>& rigMeshes);

// qcwriteanim.cpp
void WritePoseParams(Qc& q, const Mdl& m);
void WriteIk(Qc& q, const Mdl& m);
void WriteWeightLists(Qc& q, const Mdl& m);
void WriteAnimBlocks(Qc& q, const Mdl& m, const std::string& mdlPath);
void WriteAnimations(Qc& q, const Mdl& m);
void WriteDeclareSequenceFile(const Mdl& m, const std::string& dir);
void WriteSequences(Qc& q, const Mdl& m);

} // namespace mdldecompiler

#endif // MDLDECOMPILER_QCWRITER_H
