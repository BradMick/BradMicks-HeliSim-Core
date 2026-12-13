/* ----------------------------------------------------------------------------
Function: simpleRotorTorque

Description:
    Refers a rotor's torque to the engine shaft and publishes what the
    transmission and the torque gauge read.

    The rotor's drag torque IS what the drivetrain feels - the drag table
    carries induced and profile together, and its airspeed columns carry how
    they vary with speed. Nothing is derived here; the torque arrives already
    computed.

Parameters:
    heli        - The helicopter [Heli]
    rotorIndex  - Which rotor [Number]
    rotorTorque - Torque at the rotor shaft, Nm [Number]
    gearRatio   - Rotor to engine shaft [Number]
    numBlades   - Blade count [Number]
    bladeMass   - Mass of one blade, kg [Number]
    bladeRadius - Blade radius, m [Number]
    torqueTau   - Torque filter time constant, s [Number]
    deltaTime   - Frame time, s [Number]
    destroyed   - The rotor has come apart, so there is nothing left to spin [Boolean]

Returns:
    Nothing. Publishes the rotor's reqEngTorque and rtrMoi.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <cmath>

namespace bmkhs {

void simpleRotorTorque(Heli& heli, int rotorIndex, double rotorTorque, double gearRatio, double numBlades,
    double bladeMass, double bladeRadius, double torqueTau, double deltaTime, bool destroyed) {
    SimpleRotorRuntime& runtime = heli.simpleRotorRuntime[rotorIndex];

    //A destroyed rotor produces nothing
    if (destroyed) {
        numBlades = 0;
        bladeMass = 0.0;
    }

    //The transmission divides by it, so zero means Nr never moves.
    runtime.rtrMoi = numBlades * ((1.0 / 3.0) * bladeMass * (bladeRadius * bladeRadius));

    const double reqEngTorque = (gearRatio > 0.0) ? rotorTorque / gearRatio : 0.0;
    runtime.reqEngTorqueInstant = reqEngTorque;

    //1 - exp(-dt/tau), so the filter is the same at 30 fps and 144.
    double tqSmoothed    = runtime.reqEngTorque;
    const double tqAlpha = 1.0 - std::exp(-deltaTime / torqueTau);
    tqSmoothed           = tqSmoothed + ((reqEngTorque - tqSmoothed) * tqAlpha);
    if (mathIsNan(tqSmoothed) || mathIsInf(tqSmoothed)) tqSmoothed = 0.0;

    runtime.reqEngTorque = tqSmoothed;
}

}
