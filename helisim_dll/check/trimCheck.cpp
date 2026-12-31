//Steady flight, solved on the DLL's own flight model, for python/dev/dlltrim.py. Not part of the DLL.
#include "functions/core/core.h"
#include "functions/config/config.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "functions/core/core.hpp"

using namespace bmkhs;

namespace {

//Pitch, sideslip, the free one (the collective in level flight, the flight path with it held), stick forward, stick left, pedal right
using Unknowns = std::array<double, 6>;
constexpr Unknowns DELTA{0.05, 0.05, 0.002, 0.002, 0.002, 0.002};
constexpr Unknowns STEP{2.0, 2.0, 0.05, 0.1, 0.1, 0.1};
//Four places round a quarter turn: the blades' passing averaged out
constexpr std::array<double, 4> AZIMUTHS{0.0, 22.5, 45.0, 67.5};
constexpr double BALANCED = 1.0e-4;     //of the weight

struct Flight {
    double kt = 0.0;
    std::optional<double> collective;   //held at this; none, level flight
};

//The six equations over the weight, wings level: the forces with gravity, then the moments
std::array<double, 6> residual(Heli& heli, std::vector<RotorState>& settled, const Flight& flight, const Unknowns& x, TrimForces* found) {
    const double path = flight.collective ? x[2] : 0.0;
    const double coll = flight.collective ? *flight.collective : x[2];
    const double V    = flight.kt * KNOTS_TO_MPS;
    const double aoa  = x[0] - path;

    heli.sim.vectorDir = {0.0, cosDeg(x[0]), sinDeg(x[0])};
    heli.sim.vectorUp  = {0.0, -sinDeg(x[0]), cosDeg(x[0])};
    heli.sim.pitch     = x[0];
    heli.state.velModelSpace       = {V * sinDeg(x[1]), V * cosDeg(x[1]) * cosDeg(aoa), -V * cosDeg(x[1]) * sinDeg(aoa)};
    heli.state.velModelSpaceNoWind = heli.state.velModelSpace;
    heli.state.vel2D               = std::max(heli.state.velModelSpace.y, 0.0);
    heli.state.vel3D               = V;

    TrimForces sum;
    for (std::size_t i = 0; i < AZIMUTHS.size(); ++i) {
        for (RotorRuntime& runtime : heli.rotorRuntime) runtime.rtrAzimuth = AZIMUTHS[i];
        const TrimForces at = trimForces(heli, {coll, x[3], x[4], x[5]}, &settled[i]);
        const double share  = 1.0 / static_cast<double>(AZIMUTHS.size());
        sum.force  = sum.force + (at.force * share);
        sum.moment = sum.moment + (at.moment * share);
        sum.torque += at.torque * share;
        sum.stabilatorPosition = at.stabilatorPosition;
    }
    if (found) *found = sum;
    const double weight = heli.mass.gwt * GRAVITY;
    return {sum.force.x / weight, sum.force.y / weight - sinDeg(x[0]), sum.force.z / weight - cosDeg(x[0]),
        sum.moment.x / weight, sum.moment.y / weight, sum.moment.z / weight};
}

double worst(const std::array<double, 6>& left) {
    double most = 0.0;
    for (const double v : left) most = std::max(most, std::abs(v));
    return most;
}

//Newton's method, trim6.py's way. What is left over, of the weight
double solve(Heli& heli, std::vector<RotorState>& settled, const Flight& flight, Unknowns& x) {
    std::array<double, 6> left = residual(heli, settled, flight, x, nullptr);
    for (int iteration = 0; iteration < 40 && worst(left) > BALANCED; ++iteration) {
        std::vector<std::vector<double>> effect(6, std::vector<double>(6));
        for (std::size_t j = 0; j < 6; ++j) {
            Unknowns moved = x;
            const double delta = (j == 2 && flight.collective) ? 0.05 : DELTA[j];
            moved[j] += delta;
            const std::array<double, 6> there = residual(heli, settled, flight, moved, nullptr);
            for (std::size_t k = 0; k < 6; ++k) effect[k][j] = (there[k] - left[k]) / delta;
        }
        std::vector<double> wanted;
        for (const double v : left) wanted.push_back(-v);
        const std::optional<std::vector<double>> step = mathSolveLinear(effect, wanted);
        if (!step) break;
        double share = 1.0;
        for (std::size_t j = 0; j < 6; ++j) {
            const double most = (j == 2 && flight.collective) ? 2.0 : STEP[j];
            if (std::abs((*step)[j]) > most) share = std::min(share, most / std::abs((*step)[j]));
        }
        for (std::size_t j = 0; j < 6; ++j) x[j] += (*step)[j] * share;
        left = residual(heli, settled, flight, x, nullptr);
    }
    return worst(left);
}

void print(Heli& heli, std::vector<RotorState>& settled, const Flight& flight, const Unknowns& x) {
    TrimForces found;
    const double left = worst(residual(heli, settled, flight, x, &found));
    std::printf("%d %.1f %.4f %.4f %.4f %.1f %.4f %.4f %.4f %.2f %.2f %.6f\n", flight.collective ? 1 : 0, flight.kt, x[0], x[1],
        flight.collective ? *flight.collective : x[2], flight.collective ? flight.kt * KNOTS_TO_MPS * sinDeg(x[2]) * 196.85 : 0.0,
        x[3], x[4], x[5], found.torque * 100.0, found.stabilatorPosition, left);
}

}

//trimCheck <config> <kg> <density> <deg C> <boundingCenter x y z> <center of mass x y z> <kt>...
int main(int argc, char** argv) {
    if (argc < 12) {
        std::printf("trimCheck <config> <kg> <density> <deg C> <boundingCenter x y z> <center of mass x y z> <kt>...\n");
        return 1;
    }
    Config file;
    std::string error;
    if (!configRead(argv[1], file, error)) {
        std::printf("config: %s\n", error.c_str());
        return 1;
    }
    const Config* config = configClass(file, "BMKHS_HeliSim");
    if (!config) {
        std::printf("config: no class BMKHS_HeliSim\n");
        return 1;
    }
    const auto number = [&](int i) { return std::stod(argv[i]); };

    Heli heli;
    heli.frame.armaBoundingCenter = {number(5), number(6), number(7)};
    coreInit(heli);
    coreConfig(heli, *config);
    for (const std::string& line : heli.configErrors) std::printf("%s\n", line.c_str());
    if (!heli.rotorConfigured || heli.engines.empty()) {
        std::printf("the rotors or the engines are not configured\n");
        return 1;
    }

    heli.mass.gwt           = number(2);
    heli.environment.rho    = number(3);
    heli.environment.fat    = number(4);
    heli.sim.centerOfMass   = {number(8), number(9), number(10)};
    heli.sim.posASL.z       = heli.sim.posWorld.z = heli.sim.pos.z = 1000.0;     //out of ground effect
    heli.state.radAlt       = 1000.0;
    heli.state.deltaTime    = 1.0 / 60.0;
    heli.state.rtrRpm       = heli.engines[0].npFly;
    heli.xmsnOutputRpm      = heli.engDesignRpm * heli.engines[0].npFly;
    heli.systems.dcBusOn    = true;

    std::vector<RotorState> settled(AZIMUTHS.size(), heli.rotorState);
    Unknowns level{-2.0, 5.0, 0.5, 0.2, 0.1, -0.1};
    for (int i = 11; i < argc; ++i) {
        Flight flight{number(i), std::nullopt};
        solve(heli, settled, flight, level);
        print(heli, settled, flight, level);

        //Down to no collective in steps, each from the one before
        const double from = level[2];
        std::vector<RotorState> down = settled;
        Unknowns x = level;
        x[2]       = 0.0;
        for (int step = 1; step <= 8; ++step) {
            flight.collective = from * (1.0 - (step / 8.0));
            solve(heli, down, flight, x);
        }
        print(heli, down, flight, x);
    }
    return 0;
}
