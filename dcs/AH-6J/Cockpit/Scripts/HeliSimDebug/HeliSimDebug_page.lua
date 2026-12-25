-- The HeliSim debug window, top left: Core's lines (dcsDebugWatch), which the EFM gives as strings
dofile(LockOn_Options.script_path.."HeliSimUI/elements.lua")

local LINES  = 17		-- the title one of them; the EFM's DEBUG_LINES
local lineH  = 0.042
local height = 0.032
local margin = 0.02
local pad    = 0.015
local W      = 0.80
local H      = LINES * lineH + 2 * pad

local base = Window("base", -LockOn_Options.screen.aspect + margin, 1 - margin - H, W, H, {0, 0, 0, 191}, "SHOW_HELISIM_DEBUG")

Rect(base, 0, H - pad - lineH, W, lineH + pad, {13, 51, 13, 230})
for i = 1, LINES do
	local color = (i == 1) and {178, 255, 178, 255} or {51, 255, 51, 255}
	TextLine(base, pad, H - pad - (i - 0.5) * lineH, height, "LeftCenter", color, "HELISIM_DEBUG_"..i)
end