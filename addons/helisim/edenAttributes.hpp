#ifndef BMKHS_HELISIM_EDENATTRIBUTES_HPP
#define BMKHS_HELISIM_EDENATTRIBUTES_HPP

//The editor's Hot Start checkbox. A pack puts it in its own vehicle class's Attributes,
//beside any it already has:
//
//  class Attributes {
//      BMKHS_EDEN_HOT_START
//  };
//
//It only marks the aircraft; bmkhs_fnc_engineUpdate starts it. Nothing is marked inside the editor.

#define BMKHS_EDEN_HOT_START \
    class bmkhs_hotStart { \
        displayName  = "Hot Start"; \
        tooltip      = "Placed on the ground with a player aboard, it starts with the engines running. With no player aboard it starts cold."; \
        property     = "bmkhs_hotStart"; \
        control      = "Checkbox"; \
        expression   = "if (!is3DEN) then {_this setVariable ['bmkhs_hotStart', _value, true]};"; \
        defaultValue = "false"; \
        typeName     = "BOOL"; \
        condition    = "objectVehicle"; \
    };

#endif
