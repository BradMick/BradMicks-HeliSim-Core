/* ----------------------------------------------------------------------------
Function: suspensionVariables

Description:
    Loads class Wheels - every wheel the aircraft declares, or none - and seeds
    the suspension's state. Fits the static load split and the wheel plane once.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

void suspensionVariables(Heli& heli, const Config& config) {
    Suspension suspension;
    const Config& cfg = configPath(config, "Wheels");

    //A declared control: one of Controls with somewhere to move to
    const auto control = [&config](const std::string& name) -> const Config* {
        for (const std::unique_ptr<Config>& declared : configPath(config, "Controls").classes) {
            if (getText(*declared, "variableName") == name && !configPath(*declared, "Positions").classes.empty()) return declared.get();
        }
        return nullptr;
    };
    //The brake and lock controls are worked from the pilot seats, so they must say which
    const auto requireCrew = [&](const char* field, const std::string& name) {
        if (!isArray(*control(name), "crew")) {
            utilConfigError(heli, std::string("[BMKHS] WHEELS CONFIG ERROR: ") + field + " '" + name + "' declares no crew[]. Core refuses it from every seat.");
        }
    };

    suspension.muRoll         = getNumber(cfg, "muRoll");
    suspension.muBrake        = getNumber(cfg, "muBrake");
    suspension.muSide         = getNumber(cfg, "muSide");
    suspension.muCastorFree   = getNumber(cfg, "muCastorFree");
    suspension.muCastorLocked = getNumber(cfg, "muCastorLocked");
    suspension.castorTrail    = getNumber(cfg, "castorTrail");
    suspension.castorPinAngle = getNumber(cfg, "castorPinAngle");
    suspension.brakeControl   = getText(cfg, "brakeControl");
    suspension.weightOnWheels = getText(cfg, "weightOnWheels");

    if (!suspension.brakeControl.empty()) {
        if (!control(suspension.brakeControl)) {
            utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: brakeControl '" + suspension.brakeControl
                + "' is not a declared control. The wheels have no brake.");
            suspension.brakeControl.clear();
        } else {
            requireCrew("brakeControl", suspension.brakeControl);
        }
    }

    std::vector<Wheel> wheels;
    //As declared, in the frame Core flies in - Arma's are offset by its boundingCenter
    const auto position = [&heli](const Config& w, const char* name) {
        const std::vector<double> at = configNumbers(getArray(w, name));
        return frameDeclaredPosition(heli, Vec3{at.size() > 0 ? at[0] : 0.0, at.size() > 1 ? at[1] : 0.0, at.size() > 2 ? at[2] : 0.0});
    };
    for (const std::unique_ptr<Config>& declared : cfg.classes) {
        const Config& w = *declared;
        Wheel wheel;
        wheel.name              = getText(w, "name");
        wheel.position          = position(w, "position");
        wheel.extended          = position(w, "extended");
        wheel.radius            = getNumber(w, "radius");
        wheel.castors           = getNumber(w, "castors") > 0;
        wheel.braked            = getNumber(w, "braked") > 0;
        wheel.lockControl       = getText(w, "lockControl");
        wheel.animationSource   = getText(w, "animationSource");
        wheel.compressionSource = getText(w, "compressionSource");
        if (wheel.name.empty()) wheel.name = "wheel " + std::to_string(wheels.size() + 1);

        //The stroke, full extension to static; its vertical part is the strut's sag
        wheel.stroke = wheel.position - wheel.extended;
        wheel.sag    = wheel.stroke.z;
        if (wheel.sag <= 0.0) {
            utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: " + wheel.name + " extended[] is not below position[]. The suspension is off.");
            wheels.clear();
            break;
        }

        if (wheel.braked && suspension.brakeControl.empty()) {
            utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: " + wheel.name + " is braked but Wheels declares no brakeControl. It rolls free.");
            wheel.braked = false;
        }
        if (!wheel.lockControl.empty()) {
            if (!control(wheel.lockControl)) {
                utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: " + wheel.name + " lockControl '" + wheel.lockControl
                    + "' is not a declared control. It never pins.");
                wheel.lockControl.clear();
            } else {
                requireCrew("lockControl", wheel.lockControl);
            }
        }

        wheels.push_back(std::move(wheel));
    }

    //The static load split and the wheel plane, about the wheels' centroid
    if (!wheels.empty()) {
        std::vector<Vec3> bottoms;
        Vec3 mid;
        for (const Wheel& wheel : wheels) {
            bottoms.push_back(wheel.position - Vec3{0.0, 0.0, wheel.radius});
            mid = mid + wheel.position;
        }
        const std::optional<Vec3> normal = suspensionPlane(bottoms);
        mid = mid * (1.0 / static_cast<double>(wheels.size()));
        double sxx = 0.0;
        double sxy = 0.0;
        double syy = 0.0;
        for (const Wheel& wheel : wheels) {
            const Vec3 p = wheel.position - mid;
            sxx += p.x * p.x;
            sxy += p.x * p.y;
            syy += p.y * p.y;
        }
        const double det = (sxx * syy) - (sxy * sxy);

        if (wheels.size() < 3 || !normal || std::abs(det) < 0.000001) {
            utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: fewer than three wheels, or all in a line. The suspension is off.");
            wheels.clear();
        } else {
            suspension.wheelPlaneNormal = *normal;
            suspension.wheelLoadFit     = WheelLoadFit{mid.x, mid.y, syy / det, -sxy / det, sxx / det};
        }
    }

    //The squat switch: the wheel named by weightOnWheels, or -1 for any wheel
    if (!wheels.empty() && !suspension.weightOnWheels.empty()) {
        const auto wow = std::find_if(wheels.begin(), wheels.end(),
            [&suspension](const Wheel& wheel) { return configSameName(wheel.name, suspension.weightOnWheels); });
        if (wow != wheels.end()) {
            suspension.wheelWow = static_cast<int>(wow - wheels.begin());
        } else {
            utilConfigError(heli, "[BMKHS] WHEELS CONFIG ERROR: weightOnWheels '" + suspension.weightOnWheels
                + "' names no wheel. Any wheel on the ground counts.");
        }
    }

    suspension.numWheels = static_cast<int>(wheels.size());
    suspension.wheelCompression.assign(wheels.size(), -1.0);
    suspension.wheelGripBend.assign(wheels.size(), {0.0, 0.0});
    suspension.wheelCastorAngle.assign(wheels.size(), 0.0);
    suspension.wheelCastorPinned.assign(wheels.size(), false);
    suspension.wheels = std::move(wheels);
    heli.suspension   = std::move(suspension);
}

}
