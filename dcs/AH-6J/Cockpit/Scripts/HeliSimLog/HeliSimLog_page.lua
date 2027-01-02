-- The flight log's label, top center: shown while it is on, its count the lines gone into this start's bmkhs_core_<date>_<time>.log
dofile(LockOn_Options.script_path.."HeliSimUI/elements.lua")

local W = 0.50
local H = 0.06

local base = Window("base", -0.5 * W, 1 - 0.02 - H, W, H, {115, 0, 0, 230}, "SHOW_HELISIM_LOG")
TextLine(base, 0.5 * W, 0.5 * H, 0.032, "CenterCenter", {255, 255, 255, 255}, "HELISIM_LOG")
