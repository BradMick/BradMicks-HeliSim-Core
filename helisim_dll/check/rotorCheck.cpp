//One rotor flight, flown by the DLL's own code, for python/dev/dllcheck.py to fly again on the rig. Not part of the DLL.
#include "functions/core/core.h"
#include "functions/config/config.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using namespace bmkhs;

//Made up so that everything moves at once: the controls, the airspeed, air up and down through the disc, the turning, the height over the
//ground and the rotor starting from a stop. dllcheck.py's flight() is the same, line for line
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("rotorCheck <config>\n");
        return 1;
    }
    Config file;
    std::string error;
    if (!configRead(argv[1], file, error)) {
        std::printf("config: %s\n", error.c_str());
        return 1;
    }
    const Config& config = *configClass(file, "BMKHS_HeliSim");
    coreSettings().rotorModel = 1;

    Heli heli;
    airfoilVariables(heli, config);
    simpleRotorVariables(heli, config);
    rotorVariables(heli, config);
    if (!heli.rotorConfigured) {
        for (const std::string& line : heli.configErrors) std::printf("%s\n", line.c_str());
        std::printf("the BET rotor is not configured\n");
        return 1;
    }

    const double designRpm = std::stod(argv[2]);
    heli.sim.centerOfMass  = {std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5])};
    const double dt        = 1.0 / 30.0;
    heli.state.deltaTime   = dt;
    for (int frame = 0; frame < 900; ++frame) {
        const double t = frame * dt;
        heli.environment.rho  = 1.1448;
        heli.environment.fat  = 15.0;
        heli.xmsnOutputRpm    = designRpm * std::min(t / 5.0, 1.01);

        heli.input.collectiveOutput  = heli.input.fltCtrlCollOut = 0.45 + 0.35 * std::sin(0.4 * t);
        heli.fmc.forceTrimPosPitch   = 0.5;
        heli.fmc.forceTrimPosRoll    = 0.15;
        heli.input.cyclicFwdAft      = 0.6 * std::sin(1.3 * t);
        heli.input.cyclicLeftRight   = 0.5 * std::cos(0.9 * t);
        heli.input.fltCtrlPitchOut   = inputFromTrim(heli.input.cyclicFwdAft, 0.5) + 0.05;
        heli.input.fltCtrlRollOut    = inputFromTrim(heli.input.cyclicLeftRight, 0.15) - 0.03;
        heli.input.fltCtrlYawOut     = 0.7 * std::sin(0.7 * t);

        heli.sim.posASL.z    = 100.0;
        heli.state.radAlt    = 100.0;
        heli.sim.vectorDir   = {0.0, 1.0, 0.0};
        heli.sim.vectorUp    = {0.0, 0.0, 1.0};
        heli.sim.posWorld.z  = 8.0 + 7.5 * std::sin(0.6 * t);
        heli.state.velModelSpace    = {3.0 * std::sin(t), 40.0 + 25.0 * std::sin(0.3 * t), 12.0 * std::sin(0.5 * t)};
        heli.state.angVelModelSpace = {0.6 * std::sin(1.1 * t), 0.8 * std::cos(1.7 * t), 0.3 * std::sin(0.8 * t)};

        for (int r = 0; r < static_cast<int>(heli.rotors.size()); ++r) {
            heli.force  = {};
            heli.moment = {};
            rotor(heli, r, heli.rotors[r]);
            if (frame % 10 == 9) {
                std::printf("%d %d %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n", frame, r, heli.force.x, heli.force.y, heli.force.z,
                    heli.moment.x, heli.moment.y, heli.moment.z, heli.simpleRotorRuntime[r].rtrThrust, heli.rotorState.rotorReactionTorque[r]);
            }
        }
    }
    return 0;
}
