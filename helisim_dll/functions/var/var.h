#ifndef BMKHS_HELISIM_DLL_VAR_H
#define BMKHS_HELISIM_DLL_VAR_H

#include "functions/config/config.h"

#include <cctype>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <vector>

namespace bmkhs {

struct Heli;

//The aircraft's variables by name, bmkhs_ and all, as a pack's gates, switches and displays name them. A name
//Core has a field of its own for is that field (BoundVar); any other is kept here. Names match in any case, as Arma's.
using VarValue = std::variant<bool, double, std::string>;

struct Var {
    VarValue value;
    bool networked = false;             //every machine in a multiplayer game has it as it changes
};

//Without the C library's, which asks the machine's language for every letter
inline char varLower(char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c; }

struct VarHash {
    using is_transparent = void;
    std::size_t operator()(std::string_view name) const {
        std::uint64_t hash = 14695981039346656037ull;
        for (const char c : name) hash = (hash ^ static_cast<unsigned char>(varLower(c))) * 1099511628211ull;
        return static_cast<std::size_t>(hash);
    }
};
struct VarSame {
    using is_transparent = void;
    bool operator()(std::string_view a, std::string_view b) const {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i) if (a[i] != b[i] && varLower(a[i]) != varLower(b[i])) return false;
        return true;
    }
};
using Vars = std::unordered_map<std::string, Var, VarHash, VarSame>;

//A name that is one of Core's own fields. Each group lists its own: systemsBound, fmcBound, engineBound.
struct BoundVar {
    const char* name;
    bool networked;
    VarValue (*get)(const Heli& heli);
    void (*set)(Heli& heli, const VarValue& value);
};
const BoundVar* varBound(std::string_view name);
std::span<const BoundVar* const> varBoundAll();

bool varHas(const Heli& heli, std::string_view name);
VarValue varGet(const Heli& heli, std::string_view name);
bool varTrue(const Heli& heli, std::string_view name, bool none = false);
double varNumber(const Heli& heli, std::string_view name, double none = 0.0);
std::string varText(const Heli& heli, std::string_view name);
//varSeed declares one at init (utilSeed). varSet writes one, declaring a name nobody has.
void varSeed(Heli& heli, std::string_view name, const VarValue& value, bool networked = false);
void varSet(Heli& heli, std::string_view name, const VarValue& value);
void varSeedGates(Heli& heli, const Config& config);

//A value as a truth or a number, whichever it was written as
inline bool varAsTrue(const VarValue& value) {
    if (const bool* truth = std::get_if<bool>(&value)) return *truth;
    if (const double* number = std::get_if<double>(&value)) return *number != 0.0;
    return false;
}
inline double varAsNumber(const VarValue& value) {
    if (const double* number = std::get_if<double>(&value)) return *number;
    if (const bool* truth = std::get_if<bool>(&value)) return *truth ? 1.0 : 0.0;
    return 0.0;
}

}

#endif