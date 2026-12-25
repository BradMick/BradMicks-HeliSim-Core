/* ----------------------------------------------------------------------------
Function: armaFlightModel

Description:
    The flight model alone, in fn_coreUpdateFlightModel's place: the rotors, the
    fuselage and the wings. For an aircraft whose systems, FMC or wheels are not in
    the DLL. The SQF flies everything else and gives this what it reads of it.

    It keeps nothing from one frame to the next: a rotor's filtered torque and
    azimuth and the stabilator's angle come in and go back. A trim solve's run is
    a call like any other.

Parameters:
    id    - The SQF's number for the aircraft [Number]
    state - fn_dllFlightModel's, in the order read here [Array]

Returns:
    [force, moment, stabilator, thrust, azimuth, imbalance, torque, torque
    unfiltered, inertia] for parseSimpleArray: the force N s at the center of mass
    and its moment N m s, model space, right-handed; the last six one to a rotor.
    Empty where the state is not what this reads [String]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/arma/arma.h"
#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"

namespace bmkhs {

std::string armaFlightModel(int id, const std::vector<double>& state) {
    Heli& heli = coreHeli(id);
    if (!heli.configured) return "";

    std::size_t at    = 0;
    const auto number = [&] { return at < state.size() ? state[at++] : (++at, 0.0); };
    const auto truth  = [&] { return number() > 0.5; };
    const auto vector = [&] {
        Vec3 v;
        v.x = number();
        v.y = number();
        v.z = number();
        return v;
    };
    //A role's damage, as damageGet reads one: a hitpoint of its own name
    const auto damage = [&](const std::string& role) {
        heli.damagePoints[role]       = {role};
        heli.sim.hitPointDamage[role] = number();
    };

    heli.force  = Vec3{};
    heli.moment = Vec3{};

    heli.state.deltaTime         = number();
    heli.trim.trimSolving        = truth();
    heli.state.velModelSpace     = vector();
    heli.state.angVelModelSpace  = vector();
    heli.state.vel2D             = number();
    heli.environment.rho         = number();
    heli.environment.barAlt      = number();
    heli.sim.centerOfMass        = vector();
    heli.mass.gwt                = number();
    heli.sim.vectorDir           = vector();
    heli.sim.vectorUp            = vector();
    //The hub's height needs the model center's height over the getPosASL point, and that one's over the ground
    heli.sim.posASL              = Vec3{};
    heli.sim.posWorld            = Vec3{0.0, 0.0, number()};
    heli.state.radAlt            = number();
    heli.input.fltCtrlPitchOut   = number();
    heli.input.fltCtrlRollOut    = number();
    heli.input.fltCtrlYawOut     = number();
    heli.input.fltCtrlCollOut    = number();
    heli.input.collectiveOutput  = number();
    heli.xmsnOutputRpm           = number();
    heli.systems.dcBusOn         = truth();
    heli.stabilatorPosition      = number();
    damage("stabilator");
    heli.partsLost.clear();
    for (const char* part : {"verticalFin", "stabilator", "tailboom"}) if (truth()) heli.partsLost.push_back(part);
    for (std::size_t i = 0; i < heli.simpleRotors.size(); ++i) {
        SimpleRotorRuntime& runtime = heli.simpleRotorRuntime[i];
        damage(heli.simpleRotors[i].damageRole);
        runtime.reqEngTorque = number();
        runtime.rtrAzimuth   = number();
        for (BladeState& blade : runtime.bladeState) {
            blade.failureMode = static_cast<int>(number());
            blade.trackError  = number();
        }
    }
    if (at != state.size()) return "";

    coreUpdateFlightModel(heli);

    Writer w;
    w.open();
    double force[3], moment[3];
    coreForces(id, force, moment, true);
    w.put(force);
    w.put(moment);
    w.put(heli.stabilatorPosition);
    const auto rotors = [&](double SimpleRotorRuntime::*field) {
        w.open();
        for (const SimpleRotorRuntime& runtime : heli.simpleRotorRuntime) w.put(runtime.*field);
        w.close();
    };
    rotors(&SimpleRotorRuntime::rtrThrust);
    rotors(&SimpleRotorRuntime::rtrAzimuth);
    rotors(&SimpleRotorRuntime::rtrImbalance);
    rotors(&SimpleRotorRuntime::reqEngTorque);
    rotors(&SimpleRotorRuntime::reqEngTorqueInstant);
    rotors(&SimpleRotorRuntime::rtrMoi);
    w.close();
    return w.text;
}

}
