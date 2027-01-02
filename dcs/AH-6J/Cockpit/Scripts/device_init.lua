dofile(LockOn_Options.script_path.."devices.lua")
dofile(LockOn_Options.common_script_path.."tools.lua")
	
MainPanel = {"ccMainPanel",LockOn_Options.script_path.."mainpanel_init.lua"}
	
creators = {}
creators[devices.ELECTRIC_SYSTEM]	= {"avSimpleElectricSystem"} -- needed for simpleRWR to work
creators[devices.WEAPON_SYSTEM]		= {"avSimpleWeaponSystem"	,LockOn_Options.script_path.."Systems/Weapons.lua"}
creators[devices.RWR]	 			= {"avSimpleRWR"			,LockOn_Options.script_path.."RWR/device/RWR_device.lua"}	
creators[devices.EXTLIGHTS]			= {"avLuaDevice"			,LockOn_Options.script_path.."Systems/ExternalLights.lua"}
creators[devices.AVIONICS]    		= {"avLuaDevice"            ,LockOn_Options.script_path.."Systems/Avionics.lua"}
creators[devices.DIGITAL_CLOCK]    	= {"avLuaDevice"            ,LockOn_Options.script_path.."M880A_digitalClock/M880A_device.lua"}
creators[devices.EFM_HELPER]    	= {"avLuaDevice"            ,LockOn_Options.script_path.."Systems/EFM_Helper.lua"} 
creators[devices.INTERCOM]     		= {"avIntercom"             ,LockOn_Options.script_path.."Systems/Intercom.lua", {devices.UHF_RADIO} }
creators[devices.UHF_RADIO]     	= {"avUHF_ARC_164"          ,LockOn_Options.script_path.."Systems/UHF_radio.lua", {devices.INTERCOM, devices.ELECTRIC_SYSTEM} } 
creators[devices.HELMET_DEVICE] 	= {"avNightVisionGoggles"}

creators[devices.HUB_ANIMATION] = {"avLuaDevice", LockOn_Options.script_path.."Systems/MH6_Hub.lua"}

-- J-specific instrument windows, anchored to named model connectors.
indicators = {}
indicators[#indicators + 1] = {"ccControlsIndicatorBase", LockOn_Options.script_path.."ControlsIndicator/ControlsIndicator.lua", nil}
indicators[#indicators + 1] = {"ccControlsIndicatorBase", LockOn_Options.script_path.."HeliSimDebug/HeliSimDebug.lua", nil}
indicators[#indicators + 1] = {"ccControlsIndicatorBase", LockOn_Options.script_path.."HeliSimLog/HeliSimLog.lua", nil}


indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/RALT/init.lua",devices.AVIONICS,{{"J_DISPLAY_RALT",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/CLOCK/init.lua",devices.AVIONICS,{{"J_DISPLAY_CLOCK",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/CLOCK_ET/init.lua",devices.AVIONICS,{{"J_DISPLAY_CLOCK_ET",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/HEADING/init.lua",devices.AVIONICS,{{"J_DISPLAY_HEADING",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/TOT/init.lua",devices.AVIONICS,{{"J_DISPLAY_TOT",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/TRQ/init.lua",devices.AVIONICS,{{"J_DISPLAY_TRQ",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/N2/init.lua",devices.AVIONICS,{{"J_DISPLAY_N2",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/NR/init.lua",devices.AVIONICS,{{"J_DISPLAY_NR",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/FUEL/init.lua",devices.AVIONICS,{{"J_DISPLAY_FUEL",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/TOT_BAR/init.lua",devices.AVIONICS,{{"J_DISPLAY_TOT_BAR",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/TRQ_BAR/init.lua",devices.AVIONICS,{{"J_DISPLAY_TRQ_BAR",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/N2_BAR/init.lua",devices.AVIONICS,{{"J_DISPLAY_N2_BAR",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/NR_BAR/init.lua",devices.AVIONICS,{{"J_DISPLAY_NR_BAR",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/TEMP_UNIT/init.lua",devices.AVIONICS,{{"J_DISPLAY_TEMP_UNIT",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/FUEL_ARC/init.lua",devices.AVIONICS,{{"J_DISPLAY_FUEL_ARC",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/CLOCK_MODE/init.lua",devices.AVIONICS,{{"J_DISPLAY_CLOCK_MODE",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/RALT_FLAGS/init.lua",devices.AVIONICS,{{"J_DISPLAY_RALT_FLAGS",nil,nil},{nil}}}
indicators[#indicators+1]={"ccIndicator",LockOn_Options.script_path.."J_Instruments/RWR/init.lua",devices.AVIONICS,{{"J_DISPLAY_RWR",nil,nil},{nil}}}

dofile(LockOn_Options.common_script_path.."KNEEBOARD/declare_kneeboard_device.lua")

creators[devices.PANEL_SHAKE] = {"avLuaDevice", LockOn_Options.script_path.."Systems/J_Shake.lua"}

creators[devices.ROTOR_MANEUVER_SOUND] = {"avLuaDevice", LockOn_Options.script_path.."Systems/J_Rotor_Sound.lua"}

creators[devices.CLICKABLE_BATCH] = {"avLuaDevice", LockOn_Options.script_path.."Systems/J_Clickable_Batch.lua"}

-- Temporary, read-only cockpit torque-test beeps.
creators[devices.TORQUE_TEST_ALERT] = {"avLuaDevice", LockOn_Options.script_path.."Systems/J_Torque_Test.lua"}

creators[devices.LB_PASSENGER_HEAD] = {"avLuaDevice", LockOn_Options.script_path.."Systems/LB_Passenger_Head.lua"}

creators[devices.LB_FLIGHT_CREW] = {"avLuaDevice", LockOn_Options.script_path.."Systems/LB_Flight_Crew.lua"}
