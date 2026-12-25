/* ----------------------------------------------------------------------------
Function: fmcVariables

Description:
    Loads the aircraft's declared FMC (class FMC - see \bmkhs_helisim\fmc.hpp), the
    casual assists' gains and the control mixes.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cctype>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

namespace {

std::vector<std::string> texts(const ConfigArray& array) {
    std::vector<std::string> out;
    for (const ConfigValue& entry : array) {
        if (const std::string* text = std::get_if<std::string>(&entry.value)) out.push_back(*text);
    }
    return out;
}

bool has(const std::vector<std::string>& list, std::string_view name) {
    return std::find(list.begin(), list.end(), name) != list.end();
}

//The sub-modes declared, of those there are; the defaults where none is
std::vector<std::string> subModes(const Config& config, const std::vector<std::string>& known, const std::vector<std::string>& none) {
    std::vector<std::string> modes = texts(getArray(config, "subModes"));
    std::erase_if(modes, [&](const std::string& mode) { return !has(known, mode); });
    return modes.empty() ? none : modes;
}

//One declared feature, read: its numbers, lists and gains, and what gains it lacks
struct Feature {
    const Config& config;
    std::vector<std::string> missing;

    double number(const char* name, double none) const { return isNumber(config, name) ? getNumber(config, name) : none; }

    template <std::size_t N>
    std::array<double, N> list(const char* name, std::array<double, N> none) const {
        if (!isArray(config, name)) return none;
        const std::vector<double> given = configNumbers(getArray(config, name));
        std::array<double, N> out{};
        for (std::size_t i = 0; i < N && i < given.size(); ++i) out[i] = given[i];
        return out;
    }

    //Gains are declared per pilot unit; the loops run in SI. perSi: pilot units per SI unit
    Pid pid(const char* name, double perSi) {
        const std::vector<double> gains = configNumbers(getArray(config, name));
        if (gains.size() < 4) {
            missing.push_back(name);
            return pidCreate(0.0, 0.0, 0.0, 0.0);
        }
        return pidCreate(gains[0] * perSi, gains[1] * perSi, gains[2] * perSi, gains[3]);
    }

    //The gains a feature runs are required; the rest are 0
    bool complete(Heli& heli, const char* feature, const std::vector<std::string>& needs) {
        std::string lacks;
        for (const std::string& name : missing) {
            if (has(needs, name)) lacks += (lacks.empty() ? "" : ", ") + name;
        }
        if (lacks.empty()) return true;
        utilConfigError(heli, std::string("[BMKHS] FMC CONFIG ERROR: ") + feature + " needs gains {kp, ki, kd, limit}: " + lacks + ". Skipped.");
        return false;
    }
};

void readSas(Heli& heli, const Config& config) {
    Feature f{config, {}};
    Sas sas;
    sas.gate      = getArray(config, "gate");
    sas.authority = f.list<3>("authority", FMC_SAS_AUTHORITY);
    sas.pitch     = f.pid("pitch", RAD_TO_DEG);     //deg/s
    sas.roll      = f.pid("roll", RAD_TO_DEG);
    sas.yaw       = f.pid("yaw", RAD_TO_DEG);
    if (f.complete(heli, "Sas", {"pitch", "roll", "yaw"})) heli.fmc.sas = std::move(sas);
}

void readAttitudeHold(Heli& heli, const Config& config) {
    Feature f{config, {}};
    AttitudeHold att;
    const std::vector<std::string> modes = subModes(config, {"pos", "vel", "att", "spd"}, FMC_ATT_SUB_MODES);
    att.gate        = getArray(config, "gate");
    att.subModes    = {has(modes, "pos"), has(modes, "vel"), has(modes, "att"), has(modes, "spd")};
    att.posBelowKts = f.number("posBelowKts", FMC_ATT_POS_BELOW_KTS);
    att.velBelowKts = f.number("velBelowKts", FMC_ATT_VEL_BELOW_KTS);
    att.attBelowKts = f.number("attBelowKts", FMC_ATT_ATT_BELOW_KTS);
    att.authority   = f.number("authority", FMC_ATT_AUTHORITY);
    att.alwaysOn    = f.number("alwaysOn", FMC_ATT_ALWAYS_ON);
    att.spdAboveKts = f.number("spdAboveKts", FMC_ATT_SPD_ABOVE_KTS);
    att.breakout    = f.number("breakout", FMC_ATT_BREAKOUT);
    att.trimGain    = f.list<2>("trimGain", FMC_ATT_TRIM_GAIN);
    att.posPitch    = f.pid("posPitch", MPS_TO_KNOTS);  //kt
    att.posRoll     = f.pid("posRoll", MPS_TO_KNOTS);
    att.attPitch    = f.pid("attPitch", 1.0);           //deg
    att.attRoll     = f.pid("attRoll", 1.0);
    att.spdPitch    = f.pid("spdPitch", MPS_TO_KNOTS);
    std::vector<std::string> needs;
    if (has(modes, "pos") || has(modes, "vel")) needs.insert(needs.end(), {"posPitch", "posRoll"});
    if (has(modes, "att") || has(modes, "spd")) needs.insert(needs.end(), {"attPitch", "attRoll"});
    if (has(modes, "spd")) needs.push_back("spdPitch");
    if (f.complete(heli, "AttitudeHold", needs)) heli.fmc.attitudeHold = std::move(att);
}

void readAltitudeHold(Heli& heli, const Config& config) {
    Feature f{config, {}};
    AltitudeHold alt;
    alt.gate        = getArray(config, "gate");
    alt.radBelowFt  = f.number("radBelowFt", FMC_ALT_RAD_BELOW_FT);
    alt.radBelowKts = f.number("radBelowKts", FMC_ALT_RAD_BELOW_KTS);
    alt.engageFpm   = f.number("engageFpm", FMC_ALT_ENGAGE_FPM);
    alt.collBand    = f.number("collBand", FMC_ALT_COLL_BAND);
    alt.dropAboveTq = f.number("dropAboveTq", FMC_ALT_DROP_ABOVE_TQ);
    alt.beep        = configNumbers(getArray(config, "beep"));
    alt.rad         = f.pid("rad", METERS_TO_FEET);     //ft
    alt.bar         = f.pid("bar", METERS_TO_FEET);
    if (f.complete(heli, "AltitudeHold", {"rad", "bar"})) heli.fmc.altitudeHold = std::move(alt);
}

void readHeadingHold(Heli& heli, const Config& config) {
    Feature f{config, {}};
    HeadingHold hold;
    const std::vector<std::string> modes = subModes(config, {"hdg", "yaw", "trn"}, FMC_HDG_SUB_MODES);
    hold.gate            = getArray(config, "gate");
    hold.hasYaw          = has(modes, "yaw");
    hold.hasTrn          = has(modes, "trn");
    hold.hdgBelowKts     = f.number("hdgBelowKts", FMC_HDG_BELOW_KTS);
    hold.blendToKts      = f.number("blendToKts", FMC_HDG_BLEND_TO_KTS);
    hold.authority       = f.number("authority", FMC_HDG_AUTHORITY);
    hold.trnEnterBankDeg = f.number("trnEnterBankDeg", FMC_HDG_TRN_ENTER_BANK_DEG);
    hold.breakout        = f.list<3>("breakout", FMC_HDG_BREAKOUT);
    hold.trnExit         = f.list<3>("trnExit", FMC_HDG_TRN_EXIT);
    hold.hdg             = f.pid("hdg", 1.0);           //deg
    hold.trn             = f.pid("trn", 1.0);           //g
    std::vector<std::string> needs;
    if (has(modes, "hdg")) needs.push_back("hdg");
    if (hold.hasYaw || hold.hasTrn) needs.push_back("trn");
    if (f.complete(heli, "HeadingHold", needs)) heli.fmc.headingHold = std::move(hold);
}

void readFlightDirector(Heli& heli, const Config& config, const Config& attitudeHold) {
    Feature f{config, {}};
    FlightDirector fd;
    fd.gate  = getArray(config, "gate");
    fd.modes = texts(getArray(config, "modes"));
    const std::vector<std::string> known{"ralt", "alt", "altp", "ias", "hdg", "nav", "hvr"};
    std::erase_if(fd.modes, [&](const std::string& mode) { return !has(known, mode); });
    fd.altGain       = f.number("altGain", FMC_FD_ALT_GAIN);
    fd.vsMaxFpm      = f.number("vsMaxFpm", FMC_FD_VS_MAX_FPM);
    fd.vsAccelFpm    = f.number("vsAccelFpm", FMC_FD_VS_ACCEL_FPM);
    fd.tqBand        = f.number("tqBand", FMC_FD_TQ_BAND);
    fd.tqFpmGain     = f.number("tqFpmGain", FMC_FD_TQ_FPM_GAIN);
    fd.captureFt     = f.number("captureFt", FMC_FD_CAPTURE_FT);
    fd.iasAccelKts   = f.number("iasAccelKts", FMC_FD_IAS_ACCEL_KTS);
    fd.maxPitchDeg   = f.number("maxPitchDeg", FMC_FD_MAX_PITCH_DEG);
    fd.pitchRateDps  = f.number("pitchRateDps", FMC_FD_PITCH_RATE_DPS);
    fd.maxBankDeg    = f.number("maxBankDeg", FMC_FD_MAX_BANK_DEG);
    fd.turnRateDps   = f.number("turnRateDps", FMC_FD_TURN_RATE_DPS);
    fd.bankPerDeg    = f.number("bankPerDeg", FMC_FD_BANK_PER_DEG);
    fd.rollRateDps   = f.number("rollRateDps", FMC_FD_ROLL_RATE_DPS);
    fd.bankAboveKts  = f.number("bankAboveKts", FMC_FD_BANK_ABOVE_KTS);
    fd.hvrDecelKts   = f.number("hvrDecelKts", FMC_FD_HVR_DECEL_KTS);
    fd.floorKts      = f.number("floorKts", FMC_FD_FLOOR_KTS);
    fd.collAuthority = f.number("collAuthority", FMC_FD_COLL_AUTHORITY);
    fd.cycAuthority  = f.number("cycAuthority", FMC_FD_CYC_AUTHORITY);
    fd.pedAuthority  = f.number("pedAuthority", FMC_FD_PED_AUTHORITY);
    fd.vs       = f.pid("vs", MPS_TO_FPM);              //fpm
    fd.ias      = f.pid("ias", MPS_TO_KNOTS);           //kt
    fd.pitch    = f.pid("pitch", 1.0);                  //deg
    fd.roll     = f.pid("roll", 1.0);
    fd.yaw      = f.pid("yaw", 1.0);
    fd.hvrPitch = f.pid("hvrPitch", MPS_TO_KNOTS);      //kt to deg
    fd.hvrRoll  = f.pid("hvrRoll", MPS_TO_KNOTS);
    const auto any = [&fd](std::initializer_list<std::string_view> modes) {
        return std::any_of(modes.begin(), modes.end(), [&fd](std::string_view mode) { return has(fd.modes, mode); });
    };
    std::vector<std::string> needs;
    if (any({"ralt", "alt", "altp"})) needs.push_back("vs");
    if (any({"ias"}))                 needs.insert(needs.end(), {"ias", "pitch"});
    if (any({"hdg", "nav"}))          needs.insert(needs.end(), {"roll", "yaw"});
    if (any({"hvr"}))                 needs.insert(needs.end(), {"hvrPitch", "hvrRoll", "pitch", "roll"});
    if (!f.complete(heli, "FlightDirector", needs)) return;

    //HVR hands the hover to the attitude hold's position hold
    if (any({"hvr"}) && (!heli.fmc.attitudeHold || getArray(attitudeHold, "posPitch").size() < 4)) {
        utilConfigError(heli, "[BMKHS] FMC CONFIG ERROR: FlightDirector hvr needs AttitudeHold posPitch[] and posRoll[]. hvr skipped.");
        std::erase(fd.modes, "hvr");
    }
    //The targets - {min, max, step, wraps} each. Declared in ft, kt and deg; held in m, m/s and deg.
    const Config& targets = configPath(config, "Targets");
    for (const auto& [name, si] : {std::pair{"ralt", FEET_TO_METERS}, std::pair{"alt", FEET_TO_METERS}, std::pair{"altp", FEET_TO_METERS},
                                   std::pair{"ias", KNOTS_TO_MPS}, std::pair{"hdg", 1.0}}) {
        const std::vector<double> t = configNumbers(getArray(targets, name));
        if (t.size() >= 3) fd.targets[name] = FdTarget{t[0] * si, t[1] * si, t[2] * si, t.size() > 3 && t[3] > 0.0};
    }
    heli.fmc.flightDirector = std::move(fd);
}

}

void fmcVariables(Heli& heli, const Config& config) {
    //The aircraft's active waypoint is an input the aircraft writes: it stands
    const std::optional<Vec3> waypoint = heli.fmc.fdWaypoint;
    heli.fmc            = Fmc{};
    heli.fmc.fdWaypoint = waypoint;
    Fmc& fmc            = heli.fmc;

    //The FMC - one entry per declared feature
    const Config& declared = configPath(config, "FMC");
    if (const Config* found = configClass(declared, "Sas"))            readSas(heli, *found);
    if (const Config* found = configClass(declared, "AttitudeHold"))   readAttitudeHold(heli, *found);
    if (const Config* found = configClass(declared, "AltitudeHold"))   readAltitudeHold(heli, *found);
    if (const Config* found = configClass(declared, "HeadingHold"))    readHeadingHold(heli, *found);
    if (const Config* found = configClass(declared, "FlightDirector")) readFlightDirector(heli, *found, configPath(declared, "AttitudeHold"));

    //An undeclared row is a loop with no gains
    const auto pidFrom = [&config](const char* name) {
        const std::vector<double> gains = configNumbers(getArray(config, name));
        const auto gain = [&gains](std::size_t k) { return (k < gains.size()) ? gains[k] : 0.0; };
        return pidCreate(gain(0), gain(1), gain(2), gain(3));
    };
    fmc.pid_autoPedalHdg  = pidFrom("pidAutoPedalHdg");
    fmc.pid_autoPedalNtt  = pidFrom("pidAutoPedalNtt");
    fmc.pid_autoPedalAero = pidFrom("pidAutoPedalAero");

    //Control mixing - the aircraft's declared mixes, read once. A mix with no table or an
    //unknown source or target is skipped.
    const auto lower = [](std::string text) {
        std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return text;
    };
    for (const std::unique_ptr<Config>& mixing : configPath(config, "ControlMixing").classes) {
        const std::vector<std::string> axes{"pitch", "roll", "yaw", "collective"};
        const auto target        = std::find(axes.begin(), axes.end(), lower(getText(*mixing, "target")));
        const std::string source = lower(getText(*mixing, "source"));
        ControlMix mix;
        mix.name  = mixing->name;
        mix.table = configRows<2>(getArray(*mixing, "table"));
        if (target == axes.end() || (source != "collective" && source != "pedal") || mix.table.empty()) {
            utilConfigError(heli, "[BMKHS] MIXING CONFIG ERROR: " + mix.name + " needs source, target and table[]. Skipped.");
            continue;
        }
        mix.fromPedal = source == "pedal";
        mix.target    = static_cast<std::size_t>(target - axes.begin());
        mix.airspeed  = configRows<2>(getArray(*mixing, "airspeed"));
        mix.gate      = getArray(*mixing, "gate");
        fmc.mixes.push_back(std::move(mix));
    }

    //Flight director - a mode flag for each declared mode, a target for each declared target
    if (fmc.flightDirector) {
        for (const std::string& mode : fmc.flightDirector->modes) varSeed(heli, "bmkhs_fd_" + mode, false, true);
        for (const auto& [name, target] : fmc.flightDirector->targets) varSeed(heli, "bmkhs_fdTgt_" + name, target.min, true);
    }
    //Attitude Hold
    fmc.attHoldDesiredPos = heli.sim.pos;
}

}