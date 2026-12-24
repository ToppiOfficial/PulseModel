// mdlread.h - loading a .mdl and its .phy, and what the script writers work out from them.

#ifndef MDLDECOMPILER_MDLREAD_H
#define MDLDECOMPILER_MDLREAD_H

#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "read/mdlfile.h"

namespace mdldecompiler {

// One `section { "key" "value" ... }` out of the .phy's plain-text tail. Every
// physics setting a script authored is in there except the hull geometry, which
// is the binary half of the file.
struct PhySection {
    std::string name;
    std::vector<std::pair<std::string, std::string>> kv;
    std::string raw;

    const std::string* Find(const char* key) const {
        for (const auto& p : kv)
            if (p.first == key)
                return &p.second;
        return nullptr;
    }
    std::string Get(const char* key) const {
        const std::string* v = Find(key);
        return v ? *v : std::string();
    }
    float Getf(const char* key, float dflt = 0.0f) const {
        const std::string* v = Find(key);
        return v ? static_cast<float>(std::atof(v->c_str())) : dflt;
    }
};

// An eyeball plus the two things its own struct does not carry: the eye
// material (sznameindex and texture are never written - they stay zero) and a
// synthesized name, since $eyeball and $eyelid both have to say one.
struct EyeballRef {
    const fm::mstudioeyeball_t* e;
    std::string material;
    std::string name;
    pm::Vector3 origin; // script space, what $eyeball origin took
};

// $defaultweightlist / $weightlist. A seqdesc keeps the resolved per-bone
// rotation weights, so the lists come back as values - the names they were
// authored under are not in the file, and neither are position weights (an
// entry with no `posweight` takes the weight, which is how most are written).
struct WeightLists {
    std::vector<std::pair<std::string, std::vector<float>>> lists;
    bool sawPlain = false; // some sequence kept the untouched all-ones default
    std::vector<std::string> animLists; // per local animation, "" when it needs none

    // "" when the array is that plain default, which needs no command
    std::string NameFor(const std::vector<float>& v) const {
        for (const auto& l : lists)
            if (l.second == v)
                return l.first;
        return std::string();
    }

    bool HasName(const std::string& n) const {
        for (const auto& l : lists)
            if (l.first == n)
                return true;
        return false;
    }

    // True when the sole list is emitted as $defaultweightlist - it auto-applies
    // to every sequence, so none gets (or references) a per-sequence weightlist.
    bool DefaultApplies() const { return lists.size() == 1 && !sawPlain; }
};

// Where one clip's data ended up. Only the leading sections can stay in the
// .mdl - that is what `nostallframes` buys - so counting them is enough.
struct BlockUse {
    bool external = false;
    int localSections = 0;
};

std::string AbsolutePath(const std::string& path);
bool ReadFile(const char* path, Mdl& m, int forceVersion, std::string& err);
const char* Archetype(const Mdl& m);
int IllumAttachment(const Mdl& m);
std::vector<std::vector<std::string>> MeshNames(const Mdl& m);
int FacePart(const Mdl& m);
bool ModelHasFlexes(const Mdl& m, const fm::mstudiomodel_t& mo);
std::vector<PhySection> ReadPhy(const std::string& mdlPath);
std::vector<std::string> PoseParamNames(const Mdl& m);
std::vector<std::string> NodeNames(const Mdl& m);
std::vector<EyeballRef> GatherEyeballs(const Mdl& m);
std::vector<bool> DescHasGeometry(const Mdl& m);
std::string KeyValuesBody(std::string text);
WeightLists GatherWeightLists(const Mdl& m);
BlockUse AnimBlockUse(const Mdl& m, const fm::mstudioanimdesc_t& a);
bool AnimBlockHighRes(const Mdl& m, const fm::mstudioanimdesc_t* a, int count, int numbones,
                      const fm::mstudioanimblock_t* blocks, int numblocks,
                      const std::vector<char>& ani);
std::vector<std::string> SequenceLabels(const Mdl& m);

} // namespace mdldecompiler

#endif // MDLDECOMPILER_MDLREAD_H
