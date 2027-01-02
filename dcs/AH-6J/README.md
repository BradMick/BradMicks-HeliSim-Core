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
| `entry.lua` | V1.4's, with the empty airframe's moments of inertia from the author's workbook: DCS adds the fuel and stores, and turns the aircraft with them |
| `Input/keyboard/default.lua` | The AH-6J's keyboard binds: V1.4's, with Core's flight controls and Flight Log added and the old EFM's binds taken out |
| `Input/joystick/default.lua` | The same for a joystick's buttons and axes: Force Trim, Force Trim Reset, Sticky Control Interrupt, Engines Start and Stop, and Flight Log added |
| `Cockpit/Scripts/` | V1.4's cockpit Lua that reads Core's values by name: the rotor hub, blade flex and RPM display read Nr as `EFM_NR_RPM`, the N1 display and rotor sound read N1 as `EFM_N1_RPM`, and the trim ball reads `EFM_SLIP`. `EFM_Helper.lua` also gives the EFM the trim mode options. `ControlsIndicator` is Arma's control indicator and `HeliSimDebug` the debug window, both drawn with `HeliSimUI/elements.lua`; `device_init.lua` adds the window and `command_defs.lua` its key |
| `Options/` | The mod's page in DCS's special options: V1.4's, with Cyclic Trim Mode, Pedal Trim Mode and Proportional Collective added |
| `EFM/` | The EFM's source and Visual Studio project |
| `EFM/include/` | ED's headers from DCS's `API\include\`, unchanged |
| `EFM/MH6HubAnimation.h` | V1.4's rotor hub pose, unchanged |

The DLLs are built from this branch, at the commit that adds them.

## Install, on the DCS computer

The installed AH-6J is the folder under `Saved Games\DCS...\Mods\aircraft\` that holds its
`entry.lua` and `bin\AH6J_LittleBird.dll`.

1. Close DCS.
2. Copy this folder's `bin\AH6J_LittleBird.dll` and `bin\bmkhs_helisim_core.dll` into the
   installed mod's `bin\`, replacing `AH6J_LittleBird.dll`.
3. Copy this folder's `HeliSim\` into the installed mod's folder, beside its `bin\`.
4. Copy this folder's `Input\` over the installed mod's: two files, each replacing its own.
5. Copy this folder's `Cockpit\` over the installed mod's: nine files, each replacing its own, and three new ones.
6. Copy this folder's `Options\` over the installed mod's: three files, each replacing its own.
7. Copy this folder's `entry.lua` and `Weapons\` over the installed mod's.

The result:

```
<AH-6J mod>\
    entry.lua                     (this folder's)
    bin\AH6J_LittleBird.dll       (this folder's)
    bin\bmkhs_helisim_core.dll    (this folder's)
    HeliSim\bmkhs_ah6j_config.hpp
    HeliSim\bmkhs_config\*.hpp
    Input\keyboard\default.lua    (this folder's)
    Input\joystick\default.lua    (this folder's)
    Cockpit\Scripts\Systems\MH6_Hub.lua, EFM_Helper.lua, Avionics.lua, J_Rotor_Sound.lua, Weapons.lua
    Cockpit\Scripts\RPM_Display\base_page.lua    (this folder's)
    Cockpit\Scripts\device_init.lua, command_defs.lua    (this folder's)
    Cockpit\Scripts\ControlsIndicator\ControlsIndicator_page.lua    (this folder's)
    Cockpit\Scripts\HeliSimUI\elements.lua    (new)
    Cockpit\Scripts\HeliSimDebug\HeliSimDebug.lua, HeliSimDebug_page.lua    (new)
    Options\options.dlg, optionsData.lua, optionsDb.lua    (this folder's)
```

To go back: copy `bin\AH6J_LittleBird.dll`, `entry.lua`, `Weapons\AH6J_LittleBird_Weapons.lua`, the two `Input\` files, the nine `Cockpit\`
files and the three `Options\` files back from the V1.4 download, `AH-6J Little Bird V1.4`. Core's DLL and `HeliSim\` are not read
without the new EFM.

The new EFM has the old one's file name, `AH6J_LittleBird`, the name V1.4's `entry.lua` loads. Leave
the mod's `bin\AH6J_AudioState.dll` where it is: the rotor sound's Lua loads it, not the EFM. The
DLLs need the Visual C++ x64 runtime, as the old EFM did.

## Flying it

- **Starts.** Take a hot start: on the ground, or in the air. On the ground the engine is running,
  the rotor at governed speed and the collective down. In the air the controls start in trim for
  the speed DCS places it at, and the collective is held until you take it: the first collective
  key, or the lever moved slowly through its travel until it meets the held position. A cold start
  is Engines Start (RShift+Home); not yet tried.
- **Keyboard, as in Arma.** In DCS's controls, under "HeliSim Flight Controls":

  | Control | Key |
  |---|---|
  | Pitch forward, back | W, S |
  | Roll left, right | A, D |
  | Pedal left, right | Q, E |
  | Collective up, down | R, F - 1000 fpm up or down; with Proportional Collective off, a quarter of its travel a second |
  | Engines Start, Stop | RShift+Home, RShift+End |
  | Force Trim, Force Trim Reset, Sticky Control Interrupt | unbound, as in Arma |

  The cyclic keys ask for a rate; released, the attitude is held. Auto pedal is on, as Core's
  default. The old EFM's own binds are gone from the list.
- **Trim mode.** In DCS's options, Special, AH-6J Little Bird: "Cyclic Trim Mode" and "Pedal Trim Mode".
  - Instant, the default: the trim is set when Force Trim is released, and the control moves from there at
    once.
  - Central Position: a control left off center when Force Trim is released does nothing until it is back
    in the center. One lock serves both: the stick and your own pedals must all be centered to clear it.
  - The pedals' choice does nothing while auto pedal has the pedals. A change is taken the next time you
    get in.
  - "Enable Cyclic Force Feedback [INOP]" does nothing: the flight model has no force feedback.
- **Proportional collective.** On the same page, the "Proportional Collective (keyboard)" check box, on by default. A held collective key climbs
  or descends at 1000 fpm; released, the aircraft levels off: under 40 kt it holds its height, faster the collective stays where it is. It stays
  inside the engine's continuous limits, 59 psi of torque, so a heavy AH-6J may not lift off: clear the box for 59 to 80 psi. A lever is not
  changed. A change is taken the next time you get in. Let go of the up key under 35 kt, it holds the height it levels at. Flown 2027-01-01.
- **The flight log.** "Flight Log", under "HeliSim Debug" in DCS's controls, is unbound: bind a key.
  Each press switches it on or off, and it is off at each start. While on, Core writes the flight
  to Core's log, `HeliSim\bmkhs_core_<date>_<time>.log`, 10 times a second - Arma's flight log columns, blank where Core does
  not keep the value yet (plan 3.17). `python/dev/flightlog.py <path to the log>` reads it.
- **The debug window.** RCtrl+RShift+Enter shows and hides it, top left ("Debug Window", under "HeliSim Debug"): HeliSim's
  weight, center of gravity (m from FS 100 and the centerline), fuel, engine, flight and controls. `Aircraft, crew, stores` is
  DCS's weight without the fuel. It is off at each start.
- **The control indicator** is Arma's, bottom left; RCtrl+Enter shows and hides it. Green is your control, orange the force
  trim, red what the SAS and the holds add. ALT, ATT-POS, VEL, ATT and HDG stay gray: Core's DLL has no holds yet.
- **HOTAS** works: DCS's own pitch, roll, rudder and collective axes. Moving an axis gives it
  that control; pressing a key gives it back to the keys. Force Trim, Force Trim Reset, Engines Start,
  Engines Stop and Flight Log can each go on a button. Force Trim: held, the trim is interrupted;
  released, it is set where the stick and the pedals are.
- **The flight model** is the Arma AH-6J pack's whole, on Core's blade element rotor. Only the positions are
  moved, onto the DCS model. A held key asks 90 deg/s in pitch, 105 in roll and 60 on the pedals. The tail rotor
  goes from 0 to 27 deg, and the stick and pedals have no lag. Flown in Arma and DCS 2027-01-01.
- **Auto pedal.** In the hover a tap of a pedal key moves the heading 1 degree; held, it is a turn that builds and, let go, eases off, inside the engine's torque limit. On
  the skids the pedal rests at neutral and feeds in as the aircraft gets light.
- **The rotor** turns, and its swashplate, blades and links move with the controls, as V1.4's did:
  the EFM gives V1.4's hub its pose from Core's rotor and controls.
- **The cockpit** reads Core: the control indicator shows the pilot's controls, as Arma's does; the
  instruments have power while Core's buses are on; the trim ball hangs to the low side by Core's side
  force, full travel at 0.15 g; N1, N2, NR, TOT and torque are Core's engine and rotor. Torque reads Core's % torque as psi: 80% reads 80.

## What does not work yet

The old EFM also ran the AH-6J's systems and fed the cockpit. Core does not publish those to DCS
yet (3.16 lists each), so expect, unverified until flown:

- Oil pressure and temperature read 0, and the caution lamps are dark.
- The rotor's own sound gets 0 for the rotor's
  torque and inflow (`V6_MR_TORQUE`, `V7_MR_INFLOW`): its turbine whine, start and ETL transition
  play, its load and blade slap do not.
- The stick, collective and pedals do not move in the cockpit.
- Engine sound and heat blur: DCS's engine parameters read 0.
- The keys are Core's own command numbers, 20000 and up since 2026-12-16 (10000 and up before). If no
  key does anything, that is the first thing to report.
- A bind DCS saved for one of Core's commands before then, such as Flight Log's, is to be set again.
- Sticky Control Interrupt does nothing: Core's keyboard sticky settings are off, and cannot be set
  in DCS yet.
- The weapons plank weighs 198 lb whenever it shows, and the M134s carry 3,000 rounds. The guns' rounds weigh what linked rounds do, by the rounds left. The fuel, the
  Goliath tank's too, weighs what it should and burns off, at the pack's own tank positions.
- No damage, no failures, no force feedback, no rotor brake.

## What to report

- The newest `<AH-6J mod>\HeliSim\bmkhs_core_<date>_<time>.log`. Each start makes its own and the last five are kept. It holds only Core's errors and,
  with the flight log on, the flight, row by row: no folder paths and nothing personal. Empty, with the
  time of your start, is a flight with no errors. No log, or one older than your start, means DCS did
  not load the new EFM.
- `Saved Games\DCS...\Logs\dcs.log`, the lines about the AH-6J or its EFM.
- For each start you fly: whether it stays together, sits on its skids, lifts and hovers, where
  the collective sits in the hover, how it holds in forward flight, and anything that looks wrong.
- Whether each key moves its control the right way, and the collective at its speed.
- Whether the rotor turns, the way it should, and whether the swashplate and blades lean the way
  the stick does.

## Building

Visual Studio with the v143 toolset, x64:

```
MSBuild.exe dcs\AH-6J\EFM\AH6J_LittleBird.vcxproj -p:Configuration=Release -p:Platform=x64
```

It builds Core first (the project references `helisim_dll\bmkhs_helisim_core.vcxproj`), then the
EFM into `dcs\AH-6J\bin\`, and copies Core's DLL there beside it. A Debug build stays in
`EFM\x64\Debug\`. The EFM's exports are declared by ED's own header in `EFM\include\`, so a
signature that is not ED's does not build.
