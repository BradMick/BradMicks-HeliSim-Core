-- What HeliSim's screen windows are drawn with. Positions are from the window's bottom left corner,
-- in half screen heights, the page's own unit.
dofile(LockOn_Options.common_script_path.."elements_defs.lua")

SetCustomScale(1.0)

local FONT       = {used_DXUnicodeFontData = "font_dejavu_lgc_sans_22_white"}
local FONT_UNIT  = 0.09		-- a string's size to its height on the page
local FONT_WIDTH = 0.3		-- and its letters' width to their height

local count = 0
local function add(element, parent, name)
	count = count + 1
	element.name           = name or ("helisim_"..count)
	element.parent_element = parent
	element.screenspace    = ScreenType.SCREENSPACE_TRUE
	element.use_mipfilter  = true
	Add(element)
	return element.name
end

local function box(x, y, w, h)
	return {{x, y}, {x, y + h}, {x + w, y + h}, {x + w, y}}
end

-- The window's back, shown while its parameter is 1. Everything else is drawn on it.
function Window(name, x, y, w, h, color, shown)
	local back = CreateElement "ceMeshPoly"
	back.primitivetype   = "triangles"
	back.material        = MakeMaterial(nil, color)
	back.vertices        = box(0, 0, w, h)
	back.indices         = default_box_indices
	back.init_pos        = {x, y}
	back.element_params  = {shown}
	back.controllers     = {{"parameter_in_range", 0, 0.9, 1.1}}
	back.h_clip_relation = h_clip_relations.REWRITE_LEVEL
	back.level           = 8
	return add(back, nil, name)
end

function Rect(parent, x, y, w, h, color)
	local rect = CreateElement "ceMeshPoly"
	rect.primitivetype = "triangles"
	rect.material      = MakeMaterial(nil, color)
	rect.vertices      = box(x, y, w, h)
	rect.indices       = default_box_indices
	add(rect, parent)
end

function Frame(parent, x, y, w, h, line, color)
	Rect(parent, x, y, w, line, color)
	Rect(parent, x, y + h - line, w, line, color)
	Rect(parent, x, y, line, h, color)
	Rect(parent, x + w - line, y, line, h, color)
end

-- A mark w by h about {x, y}, moved by its parameters: params in the order controllers number them
function Mark(parent, x, y, w, h, color, params, controllers)
	local mark = CreateElement "ceMeshPoly"
	mark.primitivetype  = "triangles"
	mark.material       = MakeMaterial(nil, color)
	mark.vertices       = box(-0.5 * w, -0.5 * h, w, h)
	mark.indices        = default_box_indices
	mark.init_pos       = {x, y}
	mark.element_params = params
	mark.controllers    = controllers
	add(mark, parent)
end

function Ring(parent, x, y, radius, line, color, params, controllers)
	local ring = CreateElement "ceMeshPoly"
	ring.primitivetype  = "triangles"
	ring.material       = MakeMaterial(nil, color)
	set_circle(ring, radius, radius - line, 360, 24)
	ring.init_pos       = {x, y}
	ring.element_params = params
	ring.controllers    = controllers
	add(ring, parent)
end

local function text(x, y, height, align, color)
	local str = CreateElement "ceStringPoly"
	str.material   = MakeFont(FONT, color)
	str.alignment  = align
	str.stringdefs = {FONT_UNIT * height, FONT_UNIT * FONT_WIDTH * height, 0, 0}
	str.init_pos   = {x, y}
	return str
end

function Label(parent, x, y, height, align, color, value)
	local str = text(x, y, height, align, color)
	str.value = value
	add(str, parent)
end

-- A line of text from a parameter that holds a string
function TextLine(parent, x, y, height, align, color, param)
	local str = text(x, y, height, align, color)
	str.element_params = {param}
	str.formats        = {"%s"}
	str.controllers    = {{"text_using_parameter", 0, 0}}
	add(str, parent)
end