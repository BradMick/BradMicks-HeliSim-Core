#ifndef BMKHS_HELISIM_DLL_FMC_H
#define BMKHS_HELISIM_DLL_FMC_H

#include "functions/pid/pid.h"

namespace bmkhs {

struct Config;
struct Heli;

//The FMC. Only what the input reads is here - auto pedal's loops, the channel switches, force trim and the
//outputs the input adds to the controls; the rest comes with the FMC's own functions. fmcVariables seeds it.
struct Fmc {
    Pid pid_autoPedalHdg;
    Pid pid_autoPedalNtt;
    Pid pid_autoPedalAero;

    //What the FMC and the control mixes add to the controls
    double fmcAttHoldCycPitchOut = 0.0;
    double fmcSasPitchOut = 0.0;
    double fmcSasRollOut = 0.0;
    double fmcHdgHoldPedalYawOut = 0.0;
    double fmcSasYawOut = 0.0;
    double fmcAltHoldCollOut = 0.0;
    double fmcAttHoldCycRollOut = 0.0;
    double mixPitchOut = 0.0;
    double mixRollOut = 0.0;
    double mixYawOut = 0.0;
    double mixCollOut = 0.0;

    //The channel switches
    bool fmcPitchOn = true;
    bool fmcRollOn = true;
    bool fmcYawOn = true;
    bool fmcCollOn = true;
    bool fmcTrimOn = true;
    //Declared and its gate holding - set by fn_fmc
    bool fmcSasAvail = false;
    bool fmcAttHoldAvail = false;

    //Force trim
    bool forceTrimInterupted = false;
    double forceTrimPosPitch = 0.0;
    double forceTrimPosRoll = 0.0;
    double forceTrimPosYaw = 0.0;

    bool attHoldActive = false;
};

void fmcVariables(Heli& heli, const Config& config);

}

#endif
