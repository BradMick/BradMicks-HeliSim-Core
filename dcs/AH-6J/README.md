# AH-6J Little Bird on HeliSim Core - DCS

The AH-6J's own flight model is replaced by HeliSim Core. This folder is the part of the AH-6J
mod that changes: it goes over an installed AH-6J, `AH-6J Little Bird V1.4`. The whole mod
(3.9 GB, mostly textures) is not in this repository.

The design, the decisions and what is still to do are in `docs/DLL_PORT_PLAN.md`: 3.15 (Core's
DCS entry), 3.16 (this aircraft), 4 (the work, in order) and 5 (what is open).

## What is here

| Path | What it is |
|---|---|
| `bin/AH6J_LittleBird.dll` | The AH-6J's flight model DLL (EFM). It holds none of the flight model: it hands each DCS call to Core |
| `bin/bmkhs_helisim_core.dll` | HeliSim Core. The flight model |
| `HeliSim/bmkhs_ah6j_config.hpp` | The AH-6J's declarations, read by Core at each start |
| `HeliSim/bmkhs_config/*.hpp` | The declarations, one file per domain |
| `EFM/` | The EFM's source and Visual Studio project |

The DLLs are built from this branch, at the commit that adds them.

## Install, on the DCS computer

The installed AH-6J is the folder under `Saved Games\DCS...\Mods\aircraft\` that holds its
`entry.lua` and `bin\AH6J_LittleBird.dll`.

1. Close DCS.
2. Copy the installed `bin\AH6J_LittleBird.dll` somewhere outside the mod, to go back to it later.
3. Copy this folder's `bin\AH6J_LittleBird.dll` and `bin\bmkhs_helisim_core.dll` into the
   installed mod's `bin\`, replacing `AH6J_LittleBird.dll`.
4. Copy this folder's `HeliSim\` into the installed mod's folder, beside its `bin\`.

The result:

```
<AH-6J mod>\
    entry.lua                  (as installed)
    bin\AH6J_LittleBird.dll    (this folder's)
    bin\bmkhs_helisim_core.dll (this folder's)
    HeliSim\bmkhs_ah6j_config.hpp
    HeliSim\bmkhs_config\*.hpp
```

To go back: put the old `AH6J_LittleBird.dll` back in `bin\`. Core's DLL and `HeliSim\` are not
read without the new EFM.

The new EFM has the old one's file name, `AH6J_LittleBird`, the name V1.4's `entry.lua` loads, so
it loads unchanged. Leave the mod's `bin\AH6J_AudioState.dll` where it is: the rotor sound's Lua
loads it, not the EFM. The DLLs need the Visual C++ x64 runtime, as the old EFM did.

## Flying it

- **Starts.** Take a hot start: on the ground, or in the air. On the ground the engine is running
  and the rotor at governed speed. In the air the controls start in trim for the speed DCS places
  it at, and the collective is held until the lever meets it: move the collective lever slowly
  through its travel and it takes over when it comes to the held position. A cold start does not
  start yet: Core's Engines Start is not bound (below).
- **Controls.** Fly on HOTAS axes: DCS's own pitch, roll, rudder and collective axes, which the
  installed mod's input files already bind. The keyboard and the mouse do not fly it yet: the
  AH-6J's keys send the old EFM's commands, which Core does not read, and the declarations have no
  rate command rows (the log says so, three lines).
- **The flight values** are the OH-6A pack's, which are the Bo 105's as a flyable placeholder (the
  declarations' header says so). Positions are moved onto the DCS model, and the rotors' speeds
  are in Core 1.6's units.

## What does not work yet

The hover is as fitted. Forward flight is not yet: trimmed level, it takes 26% torque at 58 kt and
34% at 117 kt, against the fit's 31% and 57%. The declarations' fuselage is the OH-6A pack's from
before Core 1.6 (plan 3.16 and 5).

The old EFM also ran the AH-6J's systems and fed the cockpit. Core does not publish those to DCS
yet (3.16 lists each), so expect, unverified until flown:

- The cockpit gauges, clock, radar altimeter, RPM and torque displays, RWR, external lights and
  weapons read `DC_POWER_AVAIL`, which nothing sets now: dark or not working.
- The fuel gauge reads 0 (`MH6_INTERNAL_FUEL_KG`). The rotor's own sound gets 0 for the rotor's
  rpm, torque and inflow (`EFM_NR_RPM`, `V6_MR_TORQUE`, `V7_MR_INFLOW`).
- The stick, collective and pedals do not move in the cockpit. The rotor's blade flex
  (`N2_RPM`) does not follow the rotor.
- Engine sound and heat blur: DCS's engine parameters read 0. The rotor turns, and sounds, at
  Core's rotor rpm (484) against the mod's `rotor_RPM` of 477.
- No fuel: DCS gives the dry mass and the old EFM added the fuel's mass. The aircraft flies
  without its fuel's weight, and the fuel does not burn.
- No damage, no failures, no force feedback, no rotor brake.

## What to report

- `<AH-6J mod>\HeliSim\bmkhs_core.log`. It is started new at each start; its first line names the
  start and the declarations Core read. No log at all means DCS did not load the new EFM.
- `Saved Games\DCS...\Logs\dcs.log`, the lines about the AH-6J or its EFM.
- For each start you fly: whether it stays together, sits on its skids, lifts and hovers, where
  the collective sits in the hover, how it holds in forward flight, and anything that looks wrong.

## Building

Visual Studio with the v143 toolset, x64:

```
MSBuild.exe dcs\AH-6J\EFM\AH6J_LittleBird.vcxproj -p:Configuration=Release -p:Platform=x64
```

It builds Core first (the project references `helisim_dll\bmkhs_helisim_core.vcxproj`), then the
EFM into `dcs\AH-6J\bin\`, and copies Core's DLL there beside it. A Debug build stays in
`EFM\x64\Debug\`.
