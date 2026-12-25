//HeliSim's flight control actions, grouped for the controls menu.
//
//The second view of the cockpit-control row table: an aircraft includes its rows once in
//CfgUserActions to emit the classes, then again inside a group[] with these definitions to
//emit the names. Keep them adjacent to the originals - a name in a group with no matching
//class is a bind that appears in the menu and does nothing, with no build error.
//
//Core declares no group of its own: filling one would mean naming an aircraft's header.
#define QUOTE(x) #x
#undef BMKHS_CONTROL
#define BMKHS_CONTROL(cname,ptok,pnum,vdisplayName) QUOTE(bmkhs_ctrl_##cname##_##ptok)
#undef BMKHS_CONTROL_SEP
#define BMKHS_CONTROL_SEP() ,

class UserActionGroups {
    class bmkhs_flightControls {
        name = "HeliSim Flight Controls";
        group[] = {
            "bmkhs_kbPitchForward",
            "bmkhs_kbPitchBackward",
            "bmkhs_kbRollLeft",
            "bmkhs_kbRollRight",
            "bmkhs_kbGamepadPedalLeft",
            "bmkhs_kbGamepadPedalRight",
            "bmkhs_hotasGamepadPitchForward",
            "bmkhs_hotasGamepadPitchBackward",
            "bmkhs_hotasGamepadRollLeft",
            "bmkhs_hotasGamepadRollRight",
            "bmkhs_hotasPedalLeft",
            "bmkhs_hotasPedalRight",
            "bmkhs_mousePitchForward",
            "bmkhs_mousePitchBackward",
            "bmkhs_mouseRollLeft",
            "bmkhs_mouseRollRight",
            "bmkhs_mousePedalLeft",
            "bmkhs_mousePedalRight",
            "bmkhs_collectiveUp",
            "bmkhs_collectiveDn",
            "bmkhs_kbCollectiveUp",
            "bmkhs_kbCollectiveDn",
            "bmkhs_forceTrim",
            "bmkhs_forceTrimPanic",
            "bmkhs_holdModeAltitude",
            "bmkhs_holdModeAttitude",
            "bmkhs_holdModesOff",
            "bmkhs_beepTrimForward",
            "bmkhs_beepTrimBackward",
            "bmkhs_beepTrimLeft",
            "bmkhs_beepTrimRight",
            "bmkhs_altBeepUp",
            "bmkhs_altBeepDn",
            "bmkhs_stickyInterrupt",
            "bmkhs_parkingBrake",
            "bmkhs_tailWheelLock",
            "bmkhs_ctrlVisToggle",
            "bmkhs_coreToggle",
            "bmkhs_fdRalt",
            "bmkhs_fdAlt",
            "bmkhs_fdAltp",
            "bmkhs_fdIas",
            "bmkhs_fdHdg",
            "bmkhs_fdNav",
            "bmkhs_fdHvr",
            "bmkhs_fdRaltUp",
            "bmkhs_fdRaltDn",
            "bmkhs_fdRaltSync",
            "bmkhs_fdRaltTarget",
            "bmkhs_fdAltUp",
            "bmkhs_fdAltDn",
            "bmkhs_fdAltSync",
            "bmkhs_fdAltTarget",
            "bmkhs_fdAltpUp",
            "bmkhs_fdAltpDn",
            "bmkhs_fdAltpSync",
            "bmkhs_fdAltpTarget",
            "bmkhs_fdIasUp",
            "bmkhs_fdIasDn",
            "bmkhs_fdIasSync",
            "bmkhs_fdIasTarget",
            "bmkhs_fdHdgUp",
            "bmkhs_fdHdgDn",
            "bmkhs_fdHdgSync",
            "bmkhs_fdHdgTarget"
        };
    };
};

class UserActionsConflictGroups {
    class bmkhs_flightControls {
        group[] = {
            "bmkhs_kbPitchForward",
            "bmkhs_kbPitchBackward",
            "bmkhs_kbRollLeft",
            "bmkhs_kbRollRight",
            "bmkhs_kbGamepadPedalLeft",
            "bmkhs_kbGamepadPedalRight",
            "bmkhs_hotasGamepadPitchForward",
            "bmkhs_hotasGamepadPitchBackward",
            "bmkhs_hotasGamepadRollLeft",
            "bmkhs_hotasGamepadRollRight",
            "bmkhs_hotasPedalLeft",
            "bmkhs_hotasPedalRight",
            "bmkhs_mousePitchForward",
            "bmkhs_mousePitchBackward",
            "bmkhs_mouseRollLeft",
            "bmkhs_mouseRollRight",
            "bmkhs_mousePedalLeft",
            "bmkhs_mousePedalRight",
            "bmkhs_collectiveUp",
            "bmkhs_collectiveDn",
            "bmkhs_kbCollectiveUp",
            "bmkhs_kbCollectiveDn",
            "bmkhs_forceTrim",
            "bmkhs_forceTrimPanic",
            "bmkhs_holdModeAltitude",
            "bmkhs_holdModeAttitude",
            "bmkhs_holdModesOff",
            "bmkhs_beepTrimForward",
            "bmkhs_beepTrimBackward",
            "bmkhs_beepTrimLeft",
            "bmkhs_beepTrimRight",
            "bmkhs_altBeepUp",
            "bmkhs_altBeepDn",
            "bmkhs_stickyInterrupt",
            "bmkhs_parkingBrake",
            "bmkhs_tailWheelLock"
        };
    };
};
