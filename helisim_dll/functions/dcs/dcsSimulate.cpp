/* ----------------------------------------------------------------------------
Function: dcsSimulate

Description:
    ed_fm_simulate: one frame. The mission clock moves on by it, what DCS gave
    goes to Core, a start's coreInit and coreConfig run with it in place, and
    Core flies the frame. Its force and moment are kept in DCS's body axes for
    ed_fm_add_local_force and ed_fm_add_local_moment.

Parameters:
    dt - The frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"
#include "functions/frame/frame.h"

void dcsSimulate(double dt) {
    bmkhs::Heli& heli = bmkhs::coreHeli(bmkhs::DCS_HELI);
    bmkhs::Dcs& dcs   = bmkhs::dcsEntry();

    //CBA_missionTime: the sim's frames, summed
    bmkhs::coreMission().missionTime += dt;
    bmkhs::dcsSim(heli);
    //Set up with the sim's state in - environmentVariables solves the air from it
    if (dcs.startPending) {
        dcs.startPending = false;
        coreInit(bmkhs::DCS_HELI);
        coreConfig(bmkhs::DCS_HELI, dcs.config.c_str());
        //The tanks' places are known now, and so the fuel's share of the mass
        bmkhs::dcsFuelPlace(heli);
        bmkhs::dcsSim(heli);
        //The controls DCS gave before Core was up
        for (const bmkhs::DcsPending& pending : dcs.pending) bmkhs::dcsSetCommand(heli, pending.command, pending.value);
        dcs.pending.clear();
    }
    bmkhs::dcsAmmoUpdate(heli);
    bmkhs::dcsEquipmentUpdate(heli);
    coreUpdate(bmkhs::DCS_HELI, dt);
    bmkhs::dcsFuelBurn(heli, dt);

    double force[3];
    double moment[3];
    coreForces(bmkhs::DCS_HELI, force, moment, false);
    dcs.force  = bmkhs::frameFromCore(bmkhs::Game::dcs, bmkhs::Axes::model, bmkhs::Quantity::vector,
        bmkhs::Vec3{force[0], force[1], force[2]});
    dcs.moment = bmkhs::frameFromCore(bmkhs::Game::dcs, bmkhs::Axes::model, bmkhs::Quantity::rotation,
        bmkhs::Vec3{moment[0], moment[1], moment[2]});

    //The suspension says again for the next frame
    dcs.contact = false;
}
