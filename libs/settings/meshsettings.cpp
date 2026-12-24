// meshsettings.cpp - see meshsettings.h.

#include "settings/meshsettings.h"

#include "strcompat.h"

namespace pulse::source {

bool MeshFilter::Keep(const std::string& meshName, const std::string& dagName) {
    if (names.empty())
        return true;
    bool hit = false;
    for (Entry& e : names) {
        if (_stricmp(e.name.c_str(), meshName.c_str()) == 0 ||
            _stricmp(e.name.c_str(), dagName.c_str()) == 0) {
            e.matched = true;
            hit = true;
        }
    }
    return exclusive ? !hit : hit;
}

int MeshFilter::Tag(const std::string& meshName, const std::string& dagName) {
    for (TagEntry& e : tags)
        if (_stricmp(e.name.c_str(), meshName.c_str()) == 0 ||
            _stricmp(e.name.c_str(), dagName.c_str()) == 0) {
            e.matched = true;
            return e.tag;
        }
    return 0;
}

const std::string* MeshFilter::Unmatched() const {
    for (const Entry& e : names)
        if (!e.matched)
            return &e.name;
    return nullptr;
}

} // namespace pulse::source
