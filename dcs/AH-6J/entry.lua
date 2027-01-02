local self_ID = "AH-6J Little Bird"
declare_plugin(self_ID,
{
dirName			= current_mod_path,
displayName		= _("AH-6J Little Bird"),
fileMenuName	= _("AH-6J Little Bird"),
--version 		= "0.4",
state			= "installed",
info			= _("The AH-6J Little Bird is a light attack helicopter used by the 160th Special Operations Aviation Regiment (SOAR) of the US Army."),

binaries =
{ 
'AH6J_LittleBird',
},
Skins =
{
	{
		name	= "AH-6J Little Bird",
		dir		= "Skins/1"
	},
},
Missions =
{
	{
		name	= _("AH-6J Little Bird"),
		dir		= "Missions",
	},
},
LogBook =
{
	{
		name	= _("AH-6J Little Bird"),
		type	= "AH-6J Little Bird",
	},
},
InputProfiles = 
{
	["AH-6J Little Bird"] = current_mod_path .. '/Input',	
},
Options =
{
    {
        name		= _("AH-6J Little Bird"),
        nameId		= "AH-6J Little Bird",
        dir			= "Options",
        CLSID		= "{AH6J_LittleBird options}"
    },
},
})
-------------------------------------------------------------------------------
mount_vfs_model_path(current_mod_path.."/Shapes")
mount_vfs_liveries_path(current_mod_path.."/Liveries")
mount_vfs_texture_path(current_mod_path.."/Textures")
mount_vfs_texture_path(current_mod_path.."/Textures/Avionics")--for textures used in cockpit systems i.e. digital fonts
mount_vfs_texture_path(current_mod_path.."/Skins/1/ME")

dofile(current_mod_path..'/Weapons/AH6J_LittleBird_Weapons.lua')
dofile(current_mod_path..'/AH-6J Little Bird.lua')
dofile(current_mod_path..'/UnitPayloads/AH-6J Little Bird.lua')
dofile(current_mod_path.."/Views.lua")
make_view_settings('AH-6J Little Bird', ViewSettings, SnapViews)

local FM =
{
	[1] = self_ID,
	[2] = "AH6J_LittleBird", -- name of dll
	center_of_mass = {0,0,0},  -- center of mass position relative to object 3d model center for empty aircraft
	moment_of_inertia = {442.3, 961.1, 1246.7, 185.4}, -- (Ixx,Iyy,Izz,Ixz) in kgm^2: the empty airframe's. DCS adds the fuel and stores
}

-- Restore skid contact settings used by the Nibbylot flight model.
FM.suspension = dofile(current_mod_path .. '/AH6J_EFM_Ground.lua')

make_flyable('AH-6J Little Bird',current_mod_path..'/Cockpit/Scripts/', FM, current_mod_path..'/comm.lua')

plugin_done()