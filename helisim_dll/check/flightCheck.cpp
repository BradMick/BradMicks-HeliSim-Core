//A flight on the DLL's own code, every frame of it, for python/dev/dllfly.py. Not part of the DLL.
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/config/config.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "functions/core/core.hpp"

using namespace bmkhs;

namespace {

constexpr int HELI = 1;
constexpr double EVERY = 0.1;       //s between lines

//The sim's part of a frame: the aircraft where Core's rigid body has put it, over level ground at 0 m
void place(Heli& heli, const Vec3& pos, const Vec3& vel, const Vec3& dir, const Vec3& up, const Vec3& angVel) {
    Sim& sim      = heli.sim;
    sim.posASL    = pos;
    sim.posWorld  = pos;
    sim.pos       = pos;
    sim.velocity  = vel;
    sim.vectorDir = dir;
    sim.vectorUp  = up;

    const Vec3 right       = vectorCrossProduct(dir, up);
    sim.velocityModelSpace = Vec3{vectorDotProduct(vel, right), vectorDotProduct(vel, dir), vectorDotProduct(vel, up)};
    sim.angularVelocityModelSpace = angVel;
    sim.direction = std::fmod(atan2Deg(dir.x, dir.y) + 360.0, 360.0);
    sim.pitch     = asinDeg(std::clamp(dir.z, -1.0, 1.0));
    sim.bank      = atan2Deg(-right.z, up.z);
}

std::vector<double> numbers(const std::string& text) {
    std::vector<double> out;
    std::stringstream in(text);
    for (std::string part; std::getline(in, part, ',');) out.push_back(std::stod(part));
    return out;
}

}

//flightCheck <config> name=value...
int main(int argc, char** argv) {
    std::map<std::string, std::string> given;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        const std::size_t at  = arg.find('=');
        if (at != std::string::npos) given[arg.substr(0, at)] = arg.substr(at + 1);
    }
    const auto row = [&](const char* name, std::vector<double> otherwise) { return given.count(name) ? numbers(given[name]) : otherwise; };
    const auto number = [&](const char* name, double otherwise) { return row(name, {otherwise})[0]; };

    Config file;
    std::string error;
    if (argc < 2 || !configRead(argv[1], file, error)) {
        std::printf("config: %s\n", error.c_str());
        return 1;
    }
    const Config* config = configClass(file, "BMKHS_HeliSim");
    if (!config) {
        std::printf("config: no class BMKHS_HeliSim\n");
        return 1;
    }

    Heli& heli = coreHeli(HELI);
    const std::vector<double> bc = row("bc", {0.0, 0.0, 0.0}), com = row("com", {0.0, 0.0, 0.0});
    heli.frame.armaBoundingCenter = {bc[0], bc[1], bc[2]};

    Sim& sim                 = heli.sim;
    sim.crewHasPlayer        = true;
    sim.currentPilotIsPlayer = true;
    sim.isEngineOn           = true;
    sim.placedInAir          = true;
    sim.airGiven             = true;
    sim.airTemperature       = number("fat", 15.0);
    sim.airPressure          = number("hpa", 1013.25);
    sim.airDensity           = number("rho", 1.225);
    sim.massGiven            = true;
    sim.mass                 = number("kg", 0.0);
    sim.centerOfMass         = {com[0], com[1], com[2]};
    sim.fuel                 = 1.0;
    //The pilot's hands off the stick and lever, his feet off the pedals: auto pedal has them
    sim.inputGiven           = true;
    sim.piloted              = true;
    sim.pitchScheme          = 1;
    sim.rollScheme           = 1;
    sim.pedalScheme          = 0;

    //pose: pitch + nose up, bank + right, deg, heading north
    const std::vector<double> pose = row("pose", {0.0, 0.0});
    const Vec3 dir{0.0, cosDeg(pose[0]), sinDeg(pose[0])};
    const Vec3 level{0.0, -sinDeg(pose[0]), cosDeg(pose[0])};
    const Vec3 up = (level * cosDeg(pose[1])) + (Vec3{1.0, 0.0, 0.0} * sinDeg(pose[1]));
    const double speed = number("kt", 0.0) * KNOTS_TO_MPS;
    place(heli, {0.0, 0.0, number("ft", 140.0) / METERS_TO_FEET}, {0.0, speed, 0.0}, dir, up, {});

    //role:hitpoint,... as fn_damageVariables reads them off the vehicle: the systems are counted by them
    std::stringstream points(given["hitpoints"]);
    for (std::string point; std::getline(points, point, ',');) {
        const std::size_t at = point.find(':');
        heli.damagePoints[point.substr(0, at)].push_back(point.substr(at + 1));
        heli.sim.hitPointDamage[point.substr(at + 1)] = 0.0;
    }

    coreInit(heli);
    coreConfig(heli, *config);
    for (const std::string& line : heli.configErrors) std::printf("%s\n", line.c_str());
    coreSettings().autoPedal = true;
    coreSettings().flightLog = false;
    //pickup: the collective's up key held this long, s, from under a foot-high hover, the keyboard flying the attitude
    const double pickup = number("pickup", -1.0);
    //The collective is Core's: it holds the height
    coreSettings().proportionalCollective = true;
    sim.keyboardCollective = true;
    if (pickup >= 0.0) {
        sim.pitchScheme           = 0;
        sim.rollScheme            = 0;
        heli.input.propCollRising = true;
    }

    if (heli.fmc.attitudeHold) {
        const auto take = [&](const char* name, Pid& pid) {
            const std::vector<double> r = row(name, {});
            if (r.size() == 4) pid = pidCreate(r[0], r[1], r[2], r[3]);
        };
        take("posPitch", heli.fmc.attitudeHold->posPitch);
        take("posRoll", heli.fmc.attitudeHold->posRoll);
        take("attPitch", heli.fmc.attitudeHold->attPitch);
        take("attRoll", heli.fmc.attitudeHold->attRoll);
    }

    if (heli.fmc.sas) {
        const std::vector<double> r = row("sasPitch", {});
        if (r.size() == 4) heli.fmc.sas->pitch = pidCreate(deg(r[0]), deg(r[1]), deg(r[2]), r[3]);     //per deg/s, run on rad/s
    }

    const double dt = 1.0 / number("fps", 40.0), secs = number("secs", 30.0), hold = number("hold", 0.5);
    const std::vector<double> drift = row("drift", {0.0, 0.0});
    //turn: the pedal key, -1 left, 1 right, and how long it is held, s; the keyboard flies the attitude
    const std::vector<double> turn = row("turn", {0.0, 0.0});
    if (turn[0] != 0.0) {
        sim.pitchScheme = 0;
        sim.rollScheme  = 0;
    }
    bool engaged = false;
    Vec3 spot;
    double next = 0.0;
    for (double t = 0.0; t <= secs + hold; t += dt) {
        coreMission().missionTime += dt;
        //Core leaves the lever of an air start where it is until the pilot moves it
        sim.inputCollectiveMoved = engaged;
        sim.inputPedal     = (engaged && t < hold + turn[1]) ? turn[0] : 0.0;
        sim.inputPedalBind = sim.inputPedal;
        sim.inputCollectiveKey   = (engaged && t < hold + pickup) ? 1 : 0;
        if (!engaged && t >= hold) {
            //As the pilot engages it: the speed he is still carrying, kt forward and right
            engaged = true;
            Vec3& vel = heli.rigidBody.rigidBodyVel;
            vel       = vel + ((sim.vectorDir * drift[0]) + (vectorCrossProduct(sim.vectorDir, sim.vectorUp) * drift[1])) * KNOTS_TO_MPS;
            place(heli, sim.posASL, vel, sim.vectorDir, sim.vectorUp, sim.angularVelocityModelSpace);
            heli.fmc.attHoldActive = false;
            //The trim he has it at, off the hover's
            heli.fmc.forceTrimPosPitch += row("trimoff", {0.0, 0.0})[0];
            heli.fmc.forceTrimPosRoll  += row("trimoff", {0.0, 0.0})[1];
            if (pickup < 0.0 && turn[0] == 0.0) fmcAttitudeHoldEnable(heli, true);
            spot = sim.pos;
        }
        coreUpdate(heli, dt);
        const RigidBody& body = heli.rigidBody;
        if (body.rigidBodyWritten) place(heli, body.writtenPosASL, body.rigidBodyVel, body.rigidBodyDir, body.rigidBodyUp, body.rigidBodyAngVel);
        if (!engaged || t - hold < next - 1.0e-9) continue;
        next += EVERY;

        const Fmc& fmc     = heli.fmc;
        const double knots = std::hypot(sim.velocity.x, sim.velocity.y) * MPS_TO_KNOTS;
        std::printf("%.2f %d %d %d %.3f %.3f %.3f %.2f %.3f %.3f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.1f %.4f %.4f %.3f %.3f\n", t - hold, static_cast<int>(fmc.attHoldSubMode),
            fmc.attHoldActive ? 1 : 0, fmc.fmcAttHoldAvail ? 1 : 0, knots, sim.pitch, sim.bank, sim.direction, sim.pos.x - spot.x, sim.pos.y - spot.y,
            fmc.fmcAttHoldCycPitchOut, fmc.fmcAttHoldCycRollOut, fmc.fmcSasPitchOut, fmc.fmcSasRollOut, heli.input.fltCtrlPitchOut, heli.input.fltCtrlRollOut,
            heli.input.fltCtrlYawOut, heli.input.collectiveOutput, sim.pos.z * METERS_TO_FEET, heli.state.rtrRpm,
            heli.engineRuntime[0].engPctTq, deg(heli.state.angVelModelSpace.z), heli.input.propCollRoom);
    }
    if (given.count("show")) {
        std::stringstream in(given["show"]);
        for (std::string name; std::getline(in, name, ',');) std::printf("%s = %g\n", name.c_str(), coreGetNumber(HELI, name.c_str(), 0));
    }
    if (given.count("log")) std::printf("%s\n", coreLog(HELI));
    return 0;
}
