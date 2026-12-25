/* ----------------------------------------------------------------------------
Function: fmcCarried, fmcLoops

Description:
    What of the FMC, the trim and auto taxi goes over with the aircraft, besides its
    variables: the holds' references, and every declared loop's memory.

Parameters:
    c - The way it goes [Carrier]
    h - The helicopter [Heli]

Returns:
    fmcCarried - The list
---------------------------------------------------------------------------- */
#include "functions/net/carry.h"

#include "functions/core/core.hpp"
#include "fmc.hpp"

namespace bmkhs {

namespace {

void pair(Carrier& c, std::array<double, 2>& v) {
    c.open();
    c(v[0]);
    c(v[1]);
    c.close();
}

//One the SQF keeps as a plain number once it has run
void once(Carrier& c, std::optional<double>& v) {
    double value = v.value_or(0.0);
    c(value);
    if (c.in) v = value;
}

const Carried CARRIED[] = {
    {"bmkhs_attHoldDesiredPos",  [](Carrier& c, Heli& h) { c.position(h.fmc.attHoldDesiredPos); }},
    {"bmkhs_attHoldDesiredVel",  [](Carrier& c, Heli& h) { pair(c, h.fmc.attHoldDesiredVel); }},
    {"bmkhs_attHoldDesiredAtt",  [](Carrier& c, Heli& h) { pair(c, h.fmc.attHoldDesiredAtt); }},
    {"bmkhs_attHoldSpdPending",  [](Carrier& c, Heli& h) { c(h.fmc.attHoldSpdPending); }},
    {"bmkhs_attHoldSpdPrev",     [](Carrier& c, Heli& h) { once(c, h.fmc.attHoldSpdPrev); }},
    {"bmkhs_attHoldSpdRate",     [](Carrier& c, Heli& h) { c(h.fmc.attHoldSpdRate); }},
    {"bmkhs_hdgHoldTrnSettle",   [](Carrier& c, Heli& h) { c(h.fmc.hdgHoldTrnSettle); }},
    {"bmkhs_hdgHoldBankDeg",     [](Carrier& c, Heli& h) { c(h.fmc.hdgHoldBankDeg); }},
    {"bmkhs_trimBeepDelta",      [](Carrier& c, Heli& h) { pair(c, h.trim.trimBeepDelta); }},
    //Auto taxi
    {"bmkhs_autoTaxiRegime",     [](Carrier& c, Heli& h) { c.word(h.input.autoTaxiRegime, std::array{"off", "taxi", "takeoff", "climb"}); }},
    {"bmkhs_autoTaxiSpd",        [](Carrier& c, Heli& h) { c(h.input.autoTaxiSpd); }},
    {"bmkhs_autoTaxiOut",        [](Carrier& c, Heli& h) { c(h.input.autoTaxiOut); }},
    {"bmkhs_autoTaxiRollOut",    [](Carrier& c, Heli& h) { c(h.input.autoTaxiRollOut); }},
};

}

std::span<const Carried> fmcCarried() {
    return CARRIED;
}

void fmcLoops(Carrier& c, Heli& h) {
    Fmc& fmc = h.fmc;
    if (fmc.sas) {
        for (Pid* pid : {&fmc.sas->pitch, &fmc.sas->roll, &fmc.sas->yaw}) c(*pid);
    }
    if (fmc.attitudeHold) {
        AttitudeHold& att = *fmc.attitudeHold;
        for (Pid* pid : {&att.posPitch, &att.posRoll, &att.attPitch, &att.attRoll, &att.spdPitch}) c(*pid);
    }
    if (fmc.altitudeHold) {
        for (Pid* pid : {&fmc.altitudeHold->rad, &fmc.altitudeHold->bar}) c(*pid);
    }
    if (fmc.headingHold) {
        for (Pid* pid : {&fmc.headingHold->hdg, &fmc.headingHold->trn}) c(*pid);
    }
    if (fmc.flightDirector) {
        FlightDirector& fd = *fmc.flightDirector;
        for (Pid* pid : {&fd.vs, &fd.ias, &fd.pitch, &fd.roll, &fd.yaw, &fd.hvrPitch, &fd.hvrRoll}) c(*pid);
    }
    c(h.input.pid_autoTaxi);
    c(h.input.pid_autoTaxiRoll);
}

}