/* ----------------------------------------------------------------------------
AH-6J Little Bird - DCS flight model

    The AH-6J's flight model is HeliSim Core (bmkhs_helisim_core.dll). This DLL
    holds none of it: each DCS call is handed to Core's DCS entry, ed_fm_<name>
    to dcs<Name> (docs/DLL_PORT_PLAN.md 3.15).

    - Core's DLL is loaded from this DLL's own folder, the mod's bin\, by full
      path - not from where Windows searches.
    - The declarations are the mod's HeliSim\bmkhs_ah6j_config.hpp, found from
      this DLL's folder and given at each start.
    - Core's log (coreLog) goes to HeliSim\bmkhs_core.log, emptied at each start:
      the flight log and Core's errors, nothing else - no path, nothing personal.
    - Each frame the cockpit gets its values, and the model's rotor hub its pose
      (MH6HubAnimation.h, V1.4's), from what Core publishes (coreGetNumber),
      through ED's cockpit parameters.
    - The mod's special options come the other way, from the cockpit's parameters
      to Core's settings (coreSetSetting).

    The exports are declared by ED's own headers (include\, from DCS's API), so
    each signature is checked against ED's; DCS finds each export by its name.
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"

#include <windows.h>
#include <delayimp.h>

//ED's declarations of the EFM API: each export below is checked against them
#define EXPORT_ED_FM_PHYSICS_IMP extern "C" __declspec(dllexport)
#include "FM/wHumanCustomPhysicsAPI_ImplementationDeclare.h"
//ED's cockpit header calls GetModuleHandle with a narrow string: that call alone takes the A version
#pragma push_macro("GetModuleHandle")
#undef GetModuleHandle
#define GetModuleHandle GetModuleHandleA
#include "Cockpit/ccParametersAPI.h"
#pragma pop_macro("GetModuleHandle")

#include "MH6HubAnimation.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

//DCS flies Core's aircraft 0 (bmkhs_helisim_core.h)
constexpr int CORE_HELI = 0;

//The trim ball's full travel, lateral g - the AH-64D's and the UH-60's
constexpr double SLIP_FULL_G = 0.15;

//This DLL's folder: the mod's bin folder
std::filesystem::path binFolder() {
    HMODULE self = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
        reinterpret_cast<LPCWSTR>(&binFolder), &self);
    std::wstring path(MAX_PATH, L'\0');
    for (;;) {
        const DWORD length = GetModuleFileNameW(self, path.data(), static_cast<DWORD>(path.size()));
        if (length < path.size()) {
            path.resize(length);
            break;
        }
        path.resize(path.size() * 2);
    }
    return std::filesystem::path(path).parent_path();
}

std::filesystem::path heliSimFolder() {
    return binFolder().parent_path() / L"HeliSim";
}

//Core reads the path in the system's code page
const std::string& declarations() {
    static const std::string path = (heliSimFolder() / L"bmkhs_ah6j_config.hpp").string();
    return path;
}

//Core's log: emptied at each start, each frame's lines added. Only what Core logs goes in.
void logStart() {
    std::ofstream log(heliSimFolder() / L"bmkhs_core.log", std::ios::trunc);
}
void logFrame() {
    const char* lines = coreLog(CORE_HELI);
    if (lines && *lines) {
        std::ofstream log(heliSimFolder() / L"bmkhs_core.log", std::ios::app);
        log << lines << '\n';
    }
}

//The special options' trim modes, by name from the cockpit (EFM_Helper.lua), to Core's settings
void readOptions() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto read   = api.pfn_ed_cockpit_parameter_value_to_number;
    if (!handle || !read) return;
    static void* const cyclicHandle = handle("EFM_CYCLIC_CENTER_TRIM_MODE");
    static void* const pedalHandle  = handle("EFM_PEDAL_CENTER_TRIM_MODE");

    double cyclic = 0.0;
    double pedal  = 0.0;
    if (read(cyclicHandle, cyclic, false)) coreSetSetting(CORE_HELI, "bmkhs_cyclicCenterTrimMode", cyclic);
    if (read(pedalHandle, pedal, false)) coreSetSetting(CORE_HELI, "bmkhs_pedalCenterTrimMode", pedal);
}

//The cockpit's values, by name: the control indicator, the trim ball, the electrics, and the engine and rotor displays
//(Avionics.lua, J_Rotor_Sound.lua, MH6_Hub.lua, EFM_Helper.lua). Nothing without the cockpit (CockpitBase.dll).
void publishCockpit() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto set    = api.pfn_ed_cockpit_update_parameter_with_number;
    if (!handle || !set) return;
    static void* const pitchHandle      = handle("PITCH_INPUT");
    static void* const rollHandle       = handle("ROLL_INPUT");
    static void* const pedalHandle      = handle("PEDAL_INPUT");
    static void* const collectiveHandle = handle("COLLECTIVE_INPUT");
    static void* const slipHandle       = handle("EFM_SLIP");
    static void* const dcPowerHandle    = handle("DC_POWER_AVAIL");
    static void* const dcVoltsHandle    = handle("DC_Bus_Voltage");
    static void* const acVoltsHandle    = handle("AC_115_Bus_Voltage");
    static void* const n1Handle         = handle("EFM_N1_RPM");
    static void* const n2Handle         = handle("EFM_N2_RPM");
    static void* const nrHandle         = handle("EFM_NR_RPM");
    static void* const totHandle        = handle("ENGINE_TOT");
    static void* const trqHandle        = handle("ENGINE_TRQ");
    const auto core = [](const char* name) { return coreGetNumber(CORE_HELI, name, 0); };

    //The indicator's senses: pitch + forward, roll + right, pedal + left - each as far as the rotor takes it
    set(pitchHandle, std::clamp(core("bmkhs_fltCtrlPitchOut"), -1.0, 1.0));
    set(rollHandle, std::clamp(-core("bmkhs_fltCtrlRollOut"), -1.0, 1.0));
    set(pedalHandle, std::clamp(-core("bmkhs_fltCtrlYawOut"), -1.0, 1.0));
    set(collectiveHandle, std::clamp(core("bmkhs_fltCtrlCollOut"), 0.0, 1.0));

    //The trim ball, -1..1. The model's ball goes left on + (its arg 905), where Core's + hangs it
    set(slipHandle, std::clamp(core("bmkhs_aero_beta_g") / SLIP_FULL_G, -1.0, 1.0));

    //The buses at their nominal volts: the instruments need 20 V DC, their gyros 100 V AC
    const bool dc = core("bmkhs_dcBusOn") > 0.5;
    const bool ac = core("bmkhs_acBusOn") > 0.5;
    set(dcPowerHandle, dc ? 1.0 : 0.0);
    set(dcVoltsHandle, dc ? 28.0 : 0.0);
    set(acVoltsHandle, ac ? 115.0 : 0.0);

    //The displays' units: N1, N2 and Nr in %, TOT in deg C, torque's % read as psi
    set(n1Handle, core("bmkhs_engPctNg") * 100.0);
    set(n2Handle, core("bmkhs_engPctNp") * 100.0);
    set(nrHandle, core("bmkhs_rtrRpm") * 100.0);
    set(totHandle, core("bmkhs_engTgt"));
    set(trqHandle, core("bmkhs_engPctTq") * 100.0);
}

//The model's rotor hub, as V1.4's EFM gave it: MH6_Hub.lua reads MH6_HUB_ARG_600..808 once
//MH6_HUB_FRAME is even - odd while they are written. Nothing without the cockpit (CockpitBase.dll).
void publishHub() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto set    = api.pfn_ed_cockpit_update_parameter_with_number;
    if (!handle || !set) return;
    static void* const frameHandle = handle("MH6_HUB_FRAME");
    static void* const validHandle = handle("MH6_HUB_VALID");
    static void* argHandles[MH6Hub::ARG_COUNT] = {};
    if (!argHandles[0]) {
        char name[32];
        for (int i = 0; i < MH6Hub::ARG_COUNT; ++i) {
            std::snprintf(name, sizeof(name), "MH6_HUB_ARG_%d", MH6Hub::BASE + i);
            argHandles[i] = handle(name);
        }
    }
    static double frame = 0.0;

    //Core's values as Core publishes them, turned at the call into the hub's senses:
    //pitch + aft, roll + right, pedal + right, phase in turns
    const double rpm   = coreGetNumber(CORE_HELI, "bmkhs_rtrRpm", 0);
    const double phase = -coreGetNumber(CORE_HELI, "bmkhs_rtrAzimuth", 0) / 360.0;
    struct VisualArgument { float f; } visual[MH6Hub::BASE + MH6Hub::ARG_COUNT] = {};
    const bool valid = MH6Hub::animate(visual, MH6Hub::BASE + MH6Hub::ARG_COUNT,
        coreGetNumber(CORE_HELI, "bmkhs_fltCtrlCollOut", 0), -coreGetNumber(CORE_HELI, "bmkhs_fltCtrlPitchOut", 0),
        -coreGetNumber(CORE_HELI, "bmkhs_fltCtrlRollOut", 0), phase, coreGetNumber(CORE_HELI, "bmkhs_fltCtrlYawOut", 0),
        rpm);
    set(frameHandle, ++frame);
    for (int i = 0; i < MH6Hub::ARG_COUNT; ++i) set(argHandles[i], visual[MH6Hub::BASE + i].f);
    set(validHandle, valid ? 1.0 : 0.0);
    set(frameHandle, ++frame);
}

//Core's DLL from this DLL's folder, on its first call
FARPROC WINAPI loadCore(unsigned notify, PDelayLoadInfo info) {
    if (notify == dliNotePreLoadLibrary && _stricmp(info->szDll, "bmkhs_helisim_core.dll") == 0) {
        const std::filesystem::path core = binFolder() / L"bmkhs_helisim_core.dll";
        return reinterpret_cast<FARPROC>(LoadLibraryExW(core.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH));
    }
    return nullptr;
}

}

ExternC const PfnDliHook __pfnDliNotifyHook2 = loadCore;

void ed_fm_cold_start() {
    logStart();
    dcsColdStart(declarations().c_str());
}

void ed_fm_hot_start() {
    logStart();
    dcsHotStart(declarations().c_str());
}

void ed_fm_hot_start_in_air() {
    logStart();
    dcsHotStartInAir(declarations().c_str());
}

void ed_fm_set_surface(double h, double h_obj, unsigned surface_type, double normal_x, double normal_y,
    double normal_z) {
    dcsSetSurface(h, h_obj, surface_type, normal_x, normal_y, normal_z);
}

void ed_fm_set_atmosphere(double h, double t, double a, double ro, double p, double wind_vx, double wind_vy,
    double wind_vz) {
    dcsSetAtmosphere(h, t, a, ro, p, wind_vx, wind_vy, wind_vz);
}

void ed_fm_set_current_mass_state(double mass, double center_of_mass_x, double center_of_mass_y,
    double center_of_mass_z, double moment_of_inertia_x, double moment_of_inertia_y, double moment_of_inertia_z) {
    dcsSetCurrentMassState(mass, center_of_mass_x, center_of_mass_y, center_of_mass_z, moment_of_inertia_x,
        moment_of_inertia_y, moment_of_inertia_z);
}

void ed_fm_set_current_state(double ax, double ay, double az, double vx, double vy, double vz, double px,
    double py, double pz, double omegadotx, double omegadoty, double omegadotz, double omegax, double omegay,
    double omegaz, double quaternion_x, double quaternion_y, double quaternion_z, double quaternion_w) {
    dcsSetCurrentState(ax, ay, az, vx, vy, vz, px, py, pz, omegadotx, omegadoty, omegadotz, omegax, omegay, omegaz,
        quaternion_x, quaternion_y, quaternion_z, quaternion_w);
}

void ed_fm_set_current_state_body_axis(double ax, double ay, double az, double vx, double vy, double vz,
    double wind_vx, double wind_vy, double wind_vz, double omegadotx, double omegadoty, double omegadotz,
    double omegax, double omegay, double omegaz, double yaw, double pitch, double roll,
    double common_angle_of_attack, double common_angle_of_slide) {
    dcsSetCurrentStateBodyAxis(ax, ay, az, vx, vy, vz, wind_vx, wind_vy, wind_vz, omegadotx, omegadoty, omegadotz,
        omegax, omegay, omegaz, yaw, pitch, roll, common_angle_of_attack, common_angle_of_slide);
}

void ed_fm_set_command(int command, float value) {
    dcsSetCommand(command, value);
}

void ed_fm_suspension_feedback(int idx, const ed_fm_suspension_info* info) {
    if (info) dcsSuspensionFeedback(idx, info->acting_force);
}

void ed_fm_simulate(double dt) {
    readOptions();
    dcsSimulate(dt);
    publishCockpit();
    publishHub();
    logFrame();
}

void ed_fm_add_local_force(double& x, double& y, double& z, double& pos_x, double& pos_y, double& pos_z) {
    double force[3];
    double pos[3];
    dcsAddLocalForce(force, pos);
    x = force[0];
    y = force[1];
    z = force[2];
    pos_x = pos[0];
    pos_y = pos[1];
    pos_z = pos[2];
}

void ed_fm_add_local_moment(double& x, double& y, double& z) {
    double moment[3];
    dcsAddLocalMoment(moment);
    x = moment[0];
    y = moment[1];
    z = moment[2];
}

double ed_fm_get_param(unsigned param_enum) {
    return dcsGetParam(param_enum);
}
