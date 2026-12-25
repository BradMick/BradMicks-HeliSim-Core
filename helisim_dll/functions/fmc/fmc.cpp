/* ----------------------------------------------------------------------------
Function: fmc

Description:
    The flight management computer's frame: which declared features' gates hold, the holds,
    the SAS and the flight director, what each adds to the controls, and the control mixes.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>

#include "fmc.hpp"

namespace bmkhs {

void fmc(Heli& heli) {
    Fmc& f                   = heli.fmc;
    const Settings& settings = coreSettings();

    //Each declared feature runs while its gate[] holds - the same form as a component gate. A
    //closed gate is the feature switched off; an undeclared one does not exist.
    const auto open = [&heli](const auto& feature) { return feature && utilGateOpen(heli, feature->gate); };
    f.fmcSasAvail     = open(f.sas);
    f.fmcAttHoldAvail = open(f.attitudeHold);
    f.fmcAltHoldAvail = open(f.altitudeHold);
    f.fmcHdgHoldAvail = open(f.headingHold);
    f.fmcFdAvail      = open(f.flightDirector);

    //Attitude Hold
    auto [attHoldCycPitchOut, attHoldCycRollOut] = fmcAttitudeHold(heli, f.fmcAttHoldAvail);
    //Altitude Hold
    double altHoldCollOut = fmcAltitudeHold(heli, f.fmcAltHoldAvail);
    //Heading Hold
    double hdgHoldPedalYawOut = fmcHeadingHold(heli, f.fmcHdgHoldAvail);
    //Stability Augmentation System (SAS)
    auto [sasPitchOut, sasRollOut, sasYawOut] = fmcSas(heli, f.fmcSasAvail);

    //Flight director - an axis it holds replaces that axis's hold, blended in and out
    const FdOutput fdOut = fmcFlightDirector(heli, f.fmcFdAvail);
    if (fdOut.coll) altHoldCollOut = *fdOut.coll;
    const double step = heli.state.deltaTime / FMC_FD_HANDOFF_SEC;
    const auto blend  = [step](Fmc::Blend& share, const std::optional<double>& director, double hold) {
        if (director) {
            share.last   = *director;
            share.weight = std::min(share.weight + step, 1.0);
        } else {
            share.weight = std::max(share.weight - step, 0.0);
        }
        return share.weight * share.last + (1.0 - share.weight) * hold;
    };
    attHoldCycPitchOut = blend(f.fmcFdBlend[0], fdOut.pitch, attHoldCycPitchOut);
    attHoldCycRollOut  = blend(f.fmcFdBlend[1], fdOut.roll, attHoldCycRollOut);
    hdgHoldPedalYawOut = blend(f.fmcFdBlend[2], fdOut.yaw, hdgHoldPedalYawOut);

    if (settings.springlessPedals || (settings.autoPedal && heli.input.pedalScheme != PedalScheme::hotas)) hdgHoldPedalYawOut = 0.0;

    if (!f.fmcPitchOn) {
        attHoldCycPitchOut = 0.0;
        sasPitchOut        = 0.0;
    }
    if (!f.fmcRollOn) {
        attHoldCycRollOut = 0.0;
        sasRollOut        = 0.0;
    }
    if (!f.fmcYawOn) {
        hdgHoldPedalYawOut = 0.0;
        sasYawOut          = 0.0;
    }
    if (!f.fmcCollOn) altHoldCollOut = 0.0;

    //A flight director vertical mode drives the collective lever itself, from where the lever was
    //when the mode coupled - so the lever is always where the collective is, and whoever takes it
    //back takes it from there (inputWrite). The altitude hold still adds on top of the lever.
    double& lever = heli.input.collectiveOutput;
    if (fdOut.coll && f.fmcCollOn) {
        FlightDirector& fd = *f.flightDirector;
        if (!fd.collBase) fd.collBase = lever;
        lever          = std::clamp(*fd.collBase + altHoldCollOut, 0.0, 1.0);
        altHoldCollOut = 0.0;
    } else if (f.flightDirector) {
        f.flightDirector->collBase.reset();
    }

    //Control mixing - mechanical mixes always apply; electronic ones carry their own gates. It
    //sees the collective the rotor gets, the pilot's and the coupler's.
    const ControlMixing mix = fmcControlMixing(heli, std::clamp(lever + altHoldCollOut, 0.0, 1.0));

    //Control mixing outputs
    f.mixPitchOut = mix[0];
    f.mixRollOut  = mix[1];
    f.mixYawOut   = mix[2];
    f.mixCollOut  = mix[3];
    //Flight Management Computer (FMC) outputs
    f.fmcAttHoldCycPitchOut = attHoldCycPitchOut;
    f.fmcAttHoldCycRollOut  = attHoldCycRollOut;
    f.fmcHdgHoldPedalYawOut = hdgHoldPedalYawOut;
    f.fmcAltHoldCollOut     = altHoldCollOut;
    //Stability Augmentation System
    f.fmcSasPitchOut = sasPitchOut;
    f.fmcSasRollOut  = sasRollOut;
    f.fmcSasYawOut   = sasYawOut;
}

}