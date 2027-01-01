// sourcefiles.h - finding and loading the files a script names, shared by the .qc and .mdlasm loaders.

#ifndef PULSEMODEL_SOURCEFILES_H
#define PULSEMODEL_SOURCEFILES_H

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "common/dependencies.h"
#include "script/scriptstate.h"

namespace pulse::loader::detail {

std::string Lower(std::string s);

// File names: the extension helpers, and which reader an extension picks.
std::string StripExtension(const std::string& s);
std::string WithDmxExtension(const std::string& s);
std::string WithSourceExtension(const ScriptState& c, const std::string& s);
// A .vta / .vca by name; one written without an extension is a .vta.
fs::path FindFlexFile(const ScriptState& c, const std::string& file, std::vector<fs::path>* tried);
bool IsSmdPath(const std::string& s);
bool IsFbxPath(const std::string& s);

// Where a source file is, or empty with every candidate in `tried`. FailMissing reports that.
fs::path FindSourceFile(const ScriptState& c, const std::string& filename, std::vector<fs::path>* tried);
bool FailMissing(ScriptState& c, int line, const std::string& what, const std::vector<fs::path>& tried,
                 pulse::dependencies::Kind kind = pulse::dependencies::Kind::Source);

// Loads a source file, or an embedded one by its virtual name. LoadRigDmx opens a DMX for its rig alone.
source::Source* LoadSource(ScriptState& c, const std::string& filename, int line,
                           bool morphSource = false, MeshEdit* edit = nullptr,
                           source::LoadKind kind = source::LoadKind::Model);
source::Source* LoadAnimationSource(ScriptState& c, int line, const std::string& file);
std::shared_ptr<pulse::dmx::Datamodel> LoadRigDmx(ScriptState& c, int line,
                                                 const std::string& filename,
                                                 const std::string& what);

} // namespace pulse::loader::detail

#endif // PULSEMODEL_SOURCEFILES_H
