dofile(LockOn_Options.script_path.."command_defs.lua")

-- This device is used to help initialize clickable switches and to interface keyboard bindings with clickables
-- performClickableAction doesn't seem to send the command to the EFM, so dispatch_action is used for that

-- Exterior rotor flex follows EFM_NR_RPM, the EFM rotor-speed parameter.
-- Argument 512: 0 = original parked blades; 1 = original flight-state blades.
local rotor_visual_rpm = get_param_handle("EFM_NR_RPM")
local function update_rotor_blade_flex()
    local nr = rotor_visual_rpm:get()
    if nr ~= nr then nr = 0 end -- Reject NaN before writing a model argument.
    local blend = (nr - 10) / 80
    if blend < 0 then blend = 0 elseif blend > 1 then blend = 1 end
    set_aircraft_draw_argument_value(512, blend * blend * (3 - 2 * blend))
end

local update_rate = 0.03
make_default_activity(update_rate)
local dev = GetSelf()

local SHOW_CONTROLS  = get_param_handle("SHOW_CONTROLS")
local SHOW_HELISIM_DEBUG = get_param_handle("SHOW_HELISIM_DEBUG")
local option_aimingMarkRemove = get_plugin_option_value("AH-6J Little Bird","aimingMarkRemove","local")

-- The trim mode options (Options/optionsDb.lua), by name to the EFM: 0 Instant, 1 Central Position.
-- Not by dispatch_action: sent that way, Central Position locked the keyboard (flown 2026-12-16).
local trim_mode_params = {
    cyclicCenterTrimMode = get_param_handle("EFM_CYCLIC_CENTER_TRIM_MODE"),
    pedalCenterTrimMode  = get_param_handle("EFM_PEDAL_CENTER_TRIM_MODE"),
}
-- Proportional Collective, a check box: on unless it is cleared.
local proportional_collective_param = get_param_handle("EFM_PROPORTIONAL_COLLECTIVE")


function post_initialize()
    for option, param in pairs(trim_mode_params) do
        local mode = get_plugin_option_value("AH-6J Little Bird", option, "local")
        param:set(mode == 1 and 1 or 0)
    end
    local proportional = get_plugin_option_value("AH-6J Little Bird", "proportionalCollective", "local")
    proportional_collective_param:set((proportional == false or proportional == 0) and 0 or 1)
	SHOW_CONTROLS:set(1)
	SHOW_HELISIM_DEBUG:set(0)
    local birth = LockOn_Options.init_conditions.birth_place
    if birth=="AIR_HOT" or birth=="GROUND_HOT" then
		dev:performClickableAction(EFM_commands.throttleIdleCutoff, 0, true)
		dev:performClickableAction(EFM_commands.batterySwitch,1,true) 
		dev:performClickableAction(EFM_commands.generatorSwitch,1,true)
		dev:performClickableAction(EFM_commands.inverterSwitch,1,true)
    elseif birth=="GROUND_COLD" then
		dev:performClickableAction(EFM_commands.throttleIdleCutoff, 1, true)
		dev:performClickableAction(EFM_commands.batterySwitch,0,true) 
		dev:performClickableAction(EFM_commands.generatorSwitch,0,true)
		dev:performClickableAction(EFM_commands.inverterSwitch,0,true)
    end
	
	if option_aimingMarkRemove == true then
		set_aircraft_draw_argument_value(510,1)
	else
		set_aircraft_draw_argument_value(510,0)
	end
end



dev:listen_command(Keys.BattSwitch)
dev:listen_command(Keys.ExtPwrSwitch)
dev:listen_command(Keys.ThrottleIncrease)
dev:listen_command(Keys.ThrottleDecrease)
dev:listen_command(Keys.ThrottleCutoff)
dev:listen_command(Keys.showControlInd)
dev:listen_command(Keys.showHeliSimDebug)

function SetCommand(command,value)
	PwrSwpos = get_cockpit_draw_argument_value(17)
	Throtpos = get_cockpit_draw_argument_value(4)
	if command == Keys.BattSwitch then
		if PwrSwpos == 1 then
			dev:performClickableAction(EFM_commands.batterySwitch,0,true)
			dispatch_action(nil,EFM_commands.batterySwitch,0)
		elseif PwrSwpos < 1 then
			dev:performClickableAction(EFM_commands.batterySwitch,1,true)
			dispatch_action(nil,EFM_commands.batterySwitch,1)
		end
	elseif command == Keys.ExtPwrSwitch then
		if PwrSwpos == -1 then
			dev:performClickableAction(EFM_commands.batterySwitch,0,true)
			dispatch_action(nil,EFM_commands.batterySwitch,0)
		elseif PwrSwpos > -1 then
			dev:performClickableAction(EFM_commands.batterySwitch,-1,true)
			dispatch_action(nil,EFM_commands.batterySwitch,-1)
		end
	elseif command==Keys.ThrottleIncrease then
		local amount = Throtpos + 0.002
		if amount > 0.998 then
			amount = 0.998
		end
		dev:performClickableAction(EFM_commands.throttle,amount,true)
		dispatch_action(nil,EFM_commands.throttle,amount)
	elseif command==Keys.ThrottleDecrease then
		dev:performClickableAction(EFM_commands.throttle,Throtpos - 0.002,true)
		dispatch_action(nil,EFM_commands.throttle,Throtpos - 0.002)
	elseif command==Keys.ThrottleCutoff then
		ICpos = get_cockpit_draw_argument_value(5)
		dev:performClickableAction(EFM_commands.throttleIdleCutoff,1-ICpos,true)
		dispatch_action(nil,EFM_commands.throttleIdleCutoff,1-ICpos)
	elseif command == Keys.showControlInd then
		SHOW_CONTROLS:set(1-SHOW_CONTROLS:get())
	elseif command == Keys.showHeliSimDebug then
		SHOW_HELISIM_DEBUG:set(1-SHOW_HELISIM_DEBUG:get())
	end
end

external_power = get_param_handle("EXTERNAL_POWER")
external_power:set(0)

dev:listen_event("GroundPowerOn")
dev:listen_event("GroundPowerOff")
function CockpitEvent(event,val)
    if event == "GroundPowerOn" then
        external_power:set(1)
    elseif event == "GroundPowerOff" then
        external_power:set(0)
    end
end

function update()
    update_rotor_blade_flex()
--print_message_to_user(FMtest:get())
end


need_to_be_closed = false -- close lua state after initialization