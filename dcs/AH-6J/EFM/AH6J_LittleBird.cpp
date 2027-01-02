/* ----------------------------------------------------------------------------
AH-6J Little Bird - DCS flight model

    The AH-6J's flight model is HeliSim Core (bmkhs_helisim_core.dll). This DLL
    holds none of it: each DCS call is handed to Core's DCS entry, ed_fm_<name>
    to dcs<Name> (docs/DLL_PORT_PLAN.md 3.15).

    - Core's DLL is loaded from this DLL's own folder, the mod's bin\, by full
      path - not from where Windows searches.
    - The declarations are the mod's HeliSim\bmkhs_ah6j_config.hpp, found from
      this DLL's folder and given at each start.
    - Core's log (coreLog) goes to HeliSim\bmkhs_core_<date>_<time>.log, a new one
      each start, the last LOGS_KEPT kept: the flight log and Core's errors,
      nothing else - no path, nothing personal.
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
#include <array>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace {

//DCS flies Core's aircraft 0 (bmkhs_helisim_core.h)
constexpr int CORE_HELI = 0;

//The trim ball's full travel, lateral g - the AH-64D's and the UH-60's
constexpr double SLIP_FULL_G = 0.15;

//The stations that carry a gun, DCS's numbers, 0 up
constexpr std::array<int, 4> GUN_STATIONS = {0, 1, 3, 4};
//The weapons plank's place in class DcsEquipment, 0 up (helisim_dcs.hpp)
constexpr int PLANK = 0;

//The debug window's lines, its title one of them - HeliSimDebug_page.lua draws as many
constexpr int DEBUG_LINES = 17;

//Core's logs kept, this start's among them
constexpr std::size_t LOGS_KEPT = 5;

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

//This start's log, the lines written to it, and whether the last went in
std::filesystem::path logPath;
int logLines = 0;
bool logGood = true;

//Room for one more log: the empty ones go, then the oldest. Their names sort by time.
void logClear() {
    std::error_code error;
    std::vector<std::filesystem::path> logs;
    for (std::filesystem::directory_iterator at(heliSimFolder(), error), end; !error && at != end; at.increment(error)) {
        const std::wstring name = at->path().filename().wstring();
        if (name.starts_with(L"bmkhs_core_") && name.ends_with(L".log")) logs.push_back(at->path());
    }
    std::erase_if(logs, [](const std::filesystem::path& log) {
        std::error_code ignored;
        return std::filesystem::file_size(log, ignored) == 0 && std::filesystem::remove(log, ignored);
    });
    std::sort(logs.begin(), logs.end());
    for (std::size_t i = 0; i + LOGS_KEPT <= logs.size(); ++i) std::filesystem::remove(logs[i], error);
}

//Core's log: a new one each start, each frame's lines added. Only what Core logs goes in.
void logStart() {
    logLines = 0;
    logGood  = true;
    logClear();
    SYSTEMTIME now;
    GetLocalTime(&now);
    wchar_t name[48];
    swprintf_s(name, L"bmkhs_core_%04d-%02d-%02d_%02d-%02d-%02d.log", now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond);
    logPath = heliSimFolder() / name;
    std::ofstream log(logPath, std::ios::app);
}
void logFrame() {
    const char* lines = coreLog(CORE_HELI);
    if (lines && *lines) {
        std::ofstream log(logPath, std::ios::app);
        log << lines << '\n';
        log.flush();
        logGood = log.good();
        if (logGood) logLines += 1 + static_cast<int>(std::count(lines, lines + std::strlen(lines), '\n'));
    }
}

//The special options' trim modes and proportional collective, by name from the cockpit (EFM_Helper.lua), to Core's settings
void readOptions() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto read   = api.pfn_ed_cockpit_parameter_value_to_number;
    if (!handle || !read) return;
    static void* const cyclicHandle = handle("EFM_CYCLIC_CENTER_TRIM_MODE");
    static void* const pedalHandle  = handle("EFM_PEDAL_CENTER_TRIM_MODE");
    static void* const collectiveHandle = handle("EFM_PROPORTIONAL_COLLECTIVE");

    double cyclic     = 0.0;
    double pedal      = 0.0;
    double collective = 0.0;
    if (read(cyclicHandle, cyclic, false)) coreSetSetting(CORE_HELI, "bmkhs_cyclicCenterTrimMode", cyclic);
    if (read(pedalHandle, pedal, false)) coreSetSetting(CORE_HELI, "bmkhs_pedalCenterTrimMode", pedal);
    if (read(collectiveHandle, collective, false)) coreSetSetting(CORE_HELI, "bmkhs_proportionalCollective", collective);
}

//The guns' rounds left and the plank, by name from the cockpit (Weapons.lua), to Core
void readStores() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto read   = api.pfn_ed_cockpit_parameter_value_to_number;
    if (!handle || !read) return;
    static void* roundsHandles[GUN_STATIONS.size()] = {};
    for (std::size_t i = 0; i < GUN_STATIONS.size(); ++i) {
        if (!roundsHandles[i]) roundsHandles[i] = handle(("HELISIM_ROUNDS_" + std::to_string(GUN_STATIONS[i])).c_str());
        double rounds = 0.0;
        if (read(roundsHandles[i], rounds, false)) dcsSetRounds(GUN_STATIONS[i], rounds);
    }
    static void* const plankHandle = handle("HELISIM_PLANK");
    double plank = 0.0;
    if (read(plankHandle, plank, false)) dcsSetEquipment(PLANK, plank > 0.5);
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
    static void* const trimPitchHandle  = handle("HELISIM_TRIM_PITCH");
    static void* const trimRollHandle   = handle("HELISIM_TRIM_ROLL");
    static void* const trimPedalHandle  = handle("HELISIM_TRIM_PEDAL");
    static void* const sasPitchHandle   = handle("HELISIM_SAS_PITCH");
    static void* const sasRollHandle    = handle("HELISIM_SAS_ROLL");
    static void* const sasPedalHandle   = handle("HELISIM_SAS_PEDAL");
    static void* const slipHandle       = handle("EFM_SLIP");
    static void* const dcPowerHandle    = handle("DC_POWER_AVAIL");
    static void* const dcVoltsHandle    = handle("DC_Bus_Voltage");
    static void* const acVoltsHandle    = handle("AC_115_Bus_Voltage");
    static void* const n1Handle         = handle("EFM_N1_RPM");
    static void* const n2Handle         = handle("EFM_N2_RPM");
    static void* const nrHandle         = handle("EFM_NR_RPM");
    static void* const totHandle        = handle("ENGINE_TOT");
    static void* const trqHandle        = handle("ENGINE_TRQ");
    static void* const fuelHandle       = handle("MH6_INTERNAL_FUEL_KG");
    const auto core = [](const char* name) { return coreGetNumber(CORE_HELI, name, 0); };

    //The control indicator's senses: pitch + forward, roll + right, pedal + right
    CoreCtrlVis controls = {};
    coreCtrlVis(CORE_HELI, &controls);
    set(pitchHandle, controls.pitch);
    set(rollHandle, -controls.roll);
    set(pedalHandle, controls.pedal);
    set(collectiveHandle, controls.collective);
    set(trimPitchHandle, controls.trimPitch);
    set(trimRollHandle, -controls.trimRoll);
    set(trimPedalHandle, controls.trimPedal);
    set(sasPitchHandle, controls.sasPitch);
    set(sasRollHandle, -controls.sasRoll);
    set(sasPedalHandle, controls.sasPedal);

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
    //The fuel gauge reads the internal tank, kg
    set(fuelHandle, dcsGetInternalFuel());
}

//Core's debug lines, one to a parameter, HELISIM_DEBUG_1 the title (HeliSimDebug_page.lua). Nothing without the cockpit.
void publishDebug() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto set    = api.pfn_ed_cockpit_update_parameter_with_string;
    if (!handle || !set) return;
    static void* lineHandles[DEBUG_LINES] = {};
    if (!lineHandles[0]) {
        for (int i = 0; i < DEBUG_LINES; ++i) lineHandles[i] = handle(("HELISIM_DEBUG_" + std::to_string(i + 1)).c_str());
    }

    char text[2048] = {};
    dcsDebugWatch(0, text, sizeof(text));
    std::istringstream lines(text);
    for (void* const lineHandle : lineHandles) {
        std::string line;
        std::getline(lines, line);
        set(lineHandle, line.c_str());
    }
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
        coreGetNumber(CORE_HELI, "bmkhs_fltCtrlCollOut", 0), -coreGetNumber(CORE_HELI, "bmkhs_cyclicShown", 0),
        -coreGetNumber(CORE_HELI, "bmkhs_cyclicShown", 1), phase, coreGetNumber(CORE_HELI, "bmkhs_fltCtrlYawOut", 0),
        rpm);
    set(frameHandle, ++frame);
    for (int i = 0; i < MH6Hub::ARG_COUNT; ++i) set(argHandles[i], visual[MH6Hub::BASE + i].f);
    set(validHandle, valid ? 1.0 : 0.0);
    set(frameHandle, ++frame);
}

//The flight log's label: shown while it is on, with the lines that have gone into the file (HeliSimLog_page.lua)
void publishLog() {
    static const cockpit_param_api api = ed_get_cockpit_param_api();
    const auto handle = api.pfn_ed_cockpit_get_parameter_handle;
    const auto number = api.pfn_ed_cockpit_update_parameter_with_number;
    const auto text   = api.pfn_ed_cockpit_update_parameter_with_string;
    if (!handle || !number || !text) return;
    static void* const shownHandle = handle("SHOW_HELISIM_LOG");
    static void* const textHandle  = handle("HELISIM_LOG");
    number(shownHandle, coreGetNumber(CORE_HELI, "bmkhs_flightLog", 0));
    text(textHandle, logGood ? ("FLIGHT LOG  " + std::to_string(logLines)).c_str() : "FLIGHT LOG  NOT WRITING");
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

void ed_fm_set_internal_fuel(double fuel) {
    dcsSetInternalFuel(fuel);
}

double ed_fm_get_internal_fuel() {
    return dcsGetInternalFuel();
}

void ed_fm_set_external_fuel(int station, double fuel, double x, double y, double z) {
    dcsSetExternalFuel(station, fuel, x, y, z);
}

double ed_fm_get_external_fuel() {
    return dcsGetExternalFuel();
}

void ed_fm_unlimited_fuel(bool value) {
    dcsUnlimitedFuel(value);
}

bool ed_fm_change_mass(double& delta_mass, double& delta_mass_pos_x, double& delta_mass_pos_y, double& delta_mass_pos_z,
    double& delta_mass_moment_of_inertia_x, double& delta_mass_moment_of_inertia_y, double& delta_mass_moment_of_inertia_z) {
    double pos[3];
    double inertia[3];
    if (!dcsChangeMass(delta_mass, pos, inertia)) return false;
    delta_mass_pos_x = pos[0];
    delta_mass_pos_y = pos[1];
    delta_mass_pos_z = pos[2];
    delta_mass_moment_of_inertia_x = inertia[0];
    delta_mass_moment_of_inertia_y = inertia[1];
    delta_mass_moment_of_inertia_z = inertia[2];
    return true;
}

void ed_fm_release() {
    dcsRelease();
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
    readStores();
    dcsSimulate(dt);
    publishCockpit();
    publishDebug();
    publishHub();
    logFrame();
    publishLog();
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

size_t ed_fm_debug_watch(int level, char* buffer, size_t maxlen) {
    return static_cast<size_t>(dcsDebugWatch(level, buffer, maxlen));
}

//Core's numbers for the fuel (dcs.h) are ED's
static_assert(ED_FM_FUEL_INTERNAL_FUEL == 2119 && ED_FM_FUEL_TOTAL_FUEL == 2120);

double ed_fm_get_param(unsigned param_enum) {
    return dcsGetParam(param_enum);
}
