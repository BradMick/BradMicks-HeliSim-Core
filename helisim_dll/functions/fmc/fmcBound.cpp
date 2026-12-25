/* ----------------------------------------------------------------------------
Function: fmcBound

Description:
    The FMC's and the trim's fields that a pack, a gate or a crew station names.

Parameters:
    None

Returns:
    The names and their fields
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

namespace bmkhs {

namespace {

constexpr std::array ATT_WORDS{"pos", "vel", "att", "spd"};
constexpr std::array ALT_WORDS{"rad", "bar"};
constexpr std::array HDG_WORDS{"hdg", "trn", "yaw", "aut"};

template <auto Field>
constexpr BoundVar truth(const char* name) {
    return {name, true, [](const Heli& h) { return VarValue(h.fmc.*Field); }, [](Heli& h, const VarValue& v) { h.fmc.*Field = varAsTrue(v); }};
}

template <auto Field>
constexpr BoundVar number(const char* name) {
    return {name, true, [](const Heli& h) { return VarValue(h.fmc.*Field); }, [](Heli& h, const VarValue& v) { h.fmc.*Field = varAsNumber(v); }};
}

template <auto Field, const auto& Words>
constexpr BoundVar word(const char* name) {
    return {name, true,
        [](const Heli& h) { return VarValue(std::string(Words[static_cast<std::size_t>(h.fmc.*Field)])); },
        [](Heli& h, const VarValue& v) {
            const std::string* text = std::get_if<std::string>(&v);
            for (std::size_t i = 0; text && i < Words.size(); ++i) {
                if (*text == Words[i]) h.fmc.*Field = static_cast<std::remove_reference_t<decltype(h.fmc.*Field)>>(i);
            }
        }};
}

const BoundVar BOUND[] = {
    truth<&Fmc::fmcPitchOn>("bmkhs_fmcPitchOn"),
    truth<&Fmc::fmcRollOn>("bmkhs_fmcRollOn"),
    truth<&Fmc::fmcYawOn>("bmkhs_fmcYawOn"),
    truth<&Fmc::fmcCollOn>("bmkhs_fmcCollOn"),
    truth<&Fmc::fmcTrimOn>("bmkhs_fmcTrimOn"),
    truth<&Fmc::fmcSasAvail>("bmkhs_fmcSasAvail"),
    truth<&Fmc::fmcAttHoldAvail>("bmkhs_fmcAttHoldAvail"),
    truth<&Fmc::fmcAltHoldAvail>("bmkhs_fmcAltHoldAvail"),
    truth<&Fmc::fmcHdgHoldAvail>("bmkhs_fmcHdgHoldAvail"),
    truth<&Fmc::fmcFdAvail>("bmkhs_fmcFdAvail"),
    number<&Fmc::fdWptBearing>("bmkhs_fdWptBearing"),
    number<&Fmc::fdWptDistance>("bmkhs_fdWptDistance"),
    truth<&Fmc::forceTrimInterupted>("bmkhs_forceTrimInterupted"),
    truth<&Fmc::attHoldActive>("bmkhs_attHoldActive"),
    word<&Fmc::attHoldSubMode, ATT_WORDS>("bmkhs_attHoldSubMode"),
    number<&Fmc::attHoldDesiredSpd>("bmkhs_attHoldDesiredSpd"),
    truth<&Fmc::altHoldActive>("bmkhs_altHoldActive"),
    number<&Fmc::altHoldDesiredAlt>("bmkhs_altHoldDesiredAlt"),
    word<&Fmc::altHoldSubMode, ALT_WORDS>("bmkhs_altHoldSubMode"),
    number<&Fmc::altHoldCollRef>("bmkhs_altHoldCollRef"),
    truth<&Fmc::hdgHoldActive>("bmkhs_hdgHoldActive"),
    number<&Fmc::hdgHoldDesiredHdg>("bmkhs_hdgHoldDesiredHdg"),
    number<&Fmc::hdgHoldDesiredSideslip>("bmkhs_hdgHoldDesiredSideslip"),
    word<&Fmc::hdgHoldSubMode, HDG_WORDS>("bmkhs_hdgHoldSubMode"),
    {"bmkhs_trimOn", false, [](const Heli& h) { return VarValue(h.trim.trimOn); }, [](Heli& h, const VarValue& v) { h.trim.trimOn = varAsTrue(v); }},
};

}

std::span<const BoundVar> fmcBound() {
    return BOUND;
}

}