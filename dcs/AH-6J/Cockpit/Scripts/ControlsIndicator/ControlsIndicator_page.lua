-- Arma's control indicator: its layout, proportions and default colors (Core's RscCtrlVis.hpp and
-- fn_ctrlVisUpdate.sqf), bottom left.
dofile(LockOn_Options.script_path.."HeliSimUI/elements.lua")

local H      = 0.48				-- 0.24 of the screen's height
local W      = H * 0.16 / 0.24 * 4 / 3	-- Arma's units are 4/3 wider than they are high
local margin = 0.02
local thin   = 0.002

local ACTUAL   = {51, 255, 51, 255}		-- the pilot's control
local TRIM     = {255, 140, 13, 255}	-- force trim
local SAS      = {255, 38, 38, 255}		-- the SAS and the holds
local INACTIVE = {153, 153, 153, 178}
local FRAME    = {115, 115, 115, 204}
local CROSS    = {89, 89, 89, 140}

-- The rows, bottom to top: pedals, collective and cyclic, modes, title
local yawY   = H * 0.055
local yawH   = H * 0.120
local mainY  = yawY + yawH
local mainH  = H * 0.660
local modeY  = mainY + mainH
local modeH  = H * 0.090
local titleY = modeY + modeH
local titleH = H * 0.075
local collW  = W * 0.155
local cycW   = W - collW
local small  = 0.026

local base = Window("base", -LockOn_Options.screen.aspect + margin, -1 + margin, W, H, {0, 0, 0, 191}, "SHOW_CONTROLS")

Rect(base, 0, titleY, W, titleH, {13, 51, 13, 230})
Label(base, 0.5 * W, titleY + 0.5 * titleH, small, "CenterCenter", {178, 255, 178, 255}, "Control Inputs")

-- The holds: none in Core's DLL yet, so none lights
for i, mode in ipairs({"ALT", "ATT-POS", "VEL", "ATT"}) do
	Label(base, (i - 0.5) * W / 4, modeY + 0.5 * modeH, small, "CenterCenter", INACTIVE, mode)
end
Label(base, 0.5 * collW, yawY + 0.5 * yawH, small, "CenterCenter", INACTIVE, "HDG")

-- Collective
local collPad = mainH * 0.04
Frame(base, 0, mainY, collW, mainH, thin, FRAME)
Label(base, 0.5 * collW, mainY + mainH - 0.5 * titleH, small, "CenterCenter", INACTIVE, "C")
Mark(base, 0.5 * collW, mainY + collPad, collW * 0.88, H * 0.022, ACTUAL,
	{"COLLECTIVE_INPUT"}, {{"move_up_down_using_parameter", 0, mainH - 2 * collPad}})

-- Cyclic
local cx, cy  = collW + 0.5 * cycW, mainY + 0.5 * mainH
local cycX    = cycW * 0.43
local cycY    = mainH * 0.43
local ringR   = mainH * 0.03
local ringL   = ringR * 0.25
local sasSize = mainH * 0.042
local function cyclic(roll, pitch)
	return {roll, pitch}, {{"move_left_right_using_parameter", 0, cycX}, {"move_up_down_using_parameter", 1, cycY}}
end
Frame(base, collW, mainY, cycW, mainH, thin, FRAME)
Rect(base, cx - cycX, cy - 0.5 * thin, 2 * cycX, thin, CROSS)
Rect(base, cx - 0.5 * thin, cy - cycY, thin, 2 * cycY, CROSS)
Mark(base, cx, cy, sasSize, thin, SAS, cyclic("HELISIM_SAS_ROLL", "HELISIM_SAS_PITCH"))
Mark(base, cx, cy, thin, sasSize, SAS, cyclic("HELISIM_SAS_ROLL", "HELISIM_SAS_PITCH"))
Ring(base, cx, cy, 0.5 * ringR, ringL, TRIM, cyclic("HELISIM_TRIM_ROLL", "HELISIM_TRIM_PITCH"))
Ring(base, cx, cy, ringR, ringL, ACTUAL, cyclic("ROLL_INPUT", "PITCH_INPUT"))

-- Pedals
local pedalY = yawY + 0.5 * yawH
local function pedal(param)
	return {param}, {{"move_left_right_using_parameter", 0, cycW * 0.44}}
end
Frame(base, collW, yawY, cycW, yawH, thin, FRAME)
Rect(base, cx - 0.5 * thin, yawY + 0.2 * yawH, thin, 0.6 * yawH, CROSS)
Mark(base, cx, pedalY, 0.004, 0.026, TRIM, pedal("HELISIM_TRIM_PEDAL"))
Mark(base, cx, pedalY, 0.004, 0.026, ACTUAL, pedal("PEDAL_INPUT"))
Mark(base, cx, pedalY, 0.004, 0.026, SAS, pedal("HELISIM_SAS_PEDAL"))