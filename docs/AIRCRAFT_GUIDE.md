# Building an aircraft on HeliSim

How to take a helicopter from nothing to a full flight model with modelled
systems. Follow it in order - each step depends on the ones before it.

**HeliSim Core (`bmkhs_helisim`) knows no airframe.** It provides functions and
reads declarations. Everything specific to your aircraft lives in your own
addon, which this guide calls the PACK. The AH-64's pack is
`fza_ah64_helisim`, and it is the worked example throughout.

Four field references sit beside this one and are the authority on what each
field means:

- `addons/helisim/components.hpp` - systems: producers, converters,
  storage, circuits, consumers
- `addons/helisim/controls.hpp` - switches, buttons and levers
- `addons/helisim/engine.hpp` - the gas turbine engine, station by station
- `addons/helisim/fmc.hpp` - the flight controls: trim, SAS, the holds and the flight director, and their defaults

This guide is the ORDER. Those are the DETAIL.

Those four cover what you DECLARE. What Core PUBLISHES back - every variable, event and
read function a pack can use - is the **Reference** at the end of this guide.

---

## Step 0 - What you need before starting

A flyable Arma helicopter: a p3d, a `CfgVehicles` class, and the memory points
the model needs. HeliSim replaces the flight model and adds systems; it does not
give you an aircraft.

Know these numbers about your airframe before you begin, because the flight
model needs them and guessing produces an aircraft that flies like nothing:

- Rotor radius, blade count, chord, twist, design RPM
- Empty mass and its centre of gravity, in model space
- Engine: power at 100% torque, compressor pressure ratio and airflow, power
  turbine RPM, Ng/Np/TGT limits, and the Maximum Torque Available charts
- Transmission gear ratio, drivetrain torque ratings

---

## Step 1 - Create the pack

A new addon. The AH-64's is `addons/fza_ah64_helisim`; copy its shape.

    yourAircraft_helisim/
        $PBOPREFIX$
        addon.toml
        config.cpp
        version.hpp
        CfgFunctions.hpp
        XEH_preInit.sqf
        config/
            CfgEventHandlers.hpp
            cfgVehicles.hpp
            yourAircraft_config.hpp
            bmkhs_config/          <- the declarations, one file per domain
        functions/
            fn_perFrame.sqf
            fn_setup.sqf
        headers/
            bmkhs_controls.hpp     <- keybind rows, if you declare controls

### config.cpp

```cpp
class CfgPatches {
    class yourAircraft_helisim {
        units[] = {};
        weapons[] = {};
        requiredVersion = 2.10;
        requiredAddons[] = {"bmkhs_helisim"};
        //THE AIRFRAME THIS PACK DRIVES. XEH_preInit reads this to know what to
        //schedule, so a pack for another aircraft changes one line and no SQF.
        bmkhsBaseClass = "yourAircraftBase";
        #include "version.hpp"
    };
};

#include "CfgFunctions.hpp"
#include "config\CfgEventHandlers.hpp"
#include "config\CfgUserActions.hpp"    //only if you declare controls
#include "config\cfgVehicles.hpp"
```

`bmkhsBaseClass` is load-bearing: it is how the per-frame scheduler finds your
aircraft. Get it wrong and nothing runs, with no error.

### Building your mod against Core's headers

**Your mod ships a committed copy of the Core headers it uses.** Anything in your
mod that writes `#include "\bmkhs_helisim\..."` is preprocessed at BUILD time, and
HEMTT resolves `\bmkhs_helisim\` from your project's `include\bmkhs_helisim\`
folder. So that folder must hold real files, committed to your repo - the same
arrangement mods already use for CBA and ACE headers (`include\x\cba`,
`include\z\ace`).

Done this way, a fresh clone builds with nothing but `hemtt build`: no submodule
to forget, no junction, no setup script, no network step. That is the point -
this is the arrangement with the fewest ways to fail for someone building your
mod for the first time.

**Do not junction or symlink it to a Core checkout.** It works on the one machine
that has the link and nowhere else: git cannot track files through a junction,
so a clone gets an empty folder and every Core include fails. That is precisely
how the AH-64's first outside build broke.

**Copy only the headers your mod includes, keeping Core's paths.** Find them
with a search for `\bmkhs_helisim\` across your mod. The AH-64 needs seven:

| Core header | what it carries |
|---|---|
| `functions\systems\systems.hpp` | `SYS_*` damage and pressure thresholds |
| `functions\core\core.hpp` | unit conversions, speeds, mode constants |
| `functions\fuel\fuel.hpp` | fuel transfer and advisory thresholds |
| `fmOverride.hpp` | the flight model override block for your vehicle class |
| `edenAttributes.hpp` | the editor's Hot Start checkbox, for your vehicle class's `Attributes` |
| `hitPoints.hpp` | Core's hitpoint base |
| `controlMacros.hpp` | the keybind row macros, if you declare controls |

Core's field references (`components.hpp`, `controls.hpp`) are documentation, not
headers you include - they do not need copying.

**Put a README in the folder** naming the Core version the copy came from and
saying not to edit it. The AH-64's is `include\bmkhs_helisim\README.md`.

#### When Core's headers change

**The copy must match the Core mod loaded in game.** Headers are constants baked
into your PBO at build time, while Core's functions run from the Core mod at
runtime. A stale copy builds without a single warning and then misbehaves - a
threshold one side thinks is 0.85 and the other 0.9, or a macro that no longer
exists evaluating to nil in game.

Refresh the copy whenever you move your mod to a new Core version:

1. Copy the files from Core's `addons\helisim\` into your `include\bmkhs_helisim\`,
   keeping their paths. From your mod's root, in PowerShell:

   ```powershell
   $core = "<path to Core checkout>\addons\helisim"
   $dest = "include\bmkhs_helisim"
   "functions\systems\systems.hpp", "functions\core\core.hpp", "functions\fuel\fuel.hpp",
   "fmOverride.hpp", "edenAttributes.hpp", "hitPoints.hpp", "controlMacros.hpp" | ForEach-Object {
       New-Item -ItemType Directory -Force (Split-Path "$dest\$_") | Out-Null
       Copy-Item "$core\$_" "$dest\$_"
   }
   ```

2. Update the Core version in the folder's README.
3. `hemtt check`. A macro your mod uses that Core removed or renamed shows up
   here as an unresolved name - fix it now, not in game.
4. Commit the copy on its own, with the Core version in the message, so the
   history shows exactly when your mod moved to which Core.

**Never edit the copy.** A change belongs in Core, then comes back over with the
next refresh. An edit made only in the copy is silently lost the next time
anyone refreshes it.

---

## Step 2 - Wire up initialisation

**Core does not start itself, and neither should anything outside your pack.**
The pack starts itself from its own event handler, so nothing else has to know
HeliSim exists.

`config/CfgEventHandlers.hpp`:

```cpp
class Extended_PreInit_EventHandlers {
    class yourAircraft_helisim_preInit {
        init = "call compile preprocessFileLineNumbers 'yourAircraft_helisim\XEH_preInit.sqf';";
    };
};

//The pack starts itself. Nothing outside it calls in.
class Extended_Init_EventHandlers {
    class yourAircraftBase {
        class yourAircraft_helisim_init_eh {
            init = "_this call yourAircraft_helisim_fnc_setup";
        };
    };
};

class Extended_GetIn_EventHandlers {
    class yourAircraftBase {
        class yourAircraft_helisim_getin_eh {
            getIn = "_this call bmkhs_fnc_eventGetIn";
        };
    };
};
```

The GetIn handler restarts the aircraft's frame clock when the player climbs
in, so the first frame does not see the whole time the aircraft sat empty.

`fn_setup.sqf`:

```sqf
params ["_heli"];

//Once per aircraft.
if (_heli getVariable ["bmkhs_initialised", false]) exitWith {};

//Aircraft equipment that is not flight model state. Set BEFORE coreConfig -
//fuelSet runs inside it and reads these with no default.
if (local _heli) then {
    _heli setVariable ["bmkhs_ctrTankInstalled", true, true];
};

[_heli] call bmkhs_fnc_coreInit;
[_heli, configOf _heli >> "BMKHS_HeliSim"] call bmkhs_fnc_coreConfig;
```

`coreInit` sets `bmkhs_initialised`, which everything downstream gates on - and
which the guard above uses so a second call cannot double-init.

**Anything `fn_setup` depends on, it must set itself.** It runs from an XEH init
with no guarantee about what else has run, so a variable `coreConfig` reads with
no default has to be written in the lines above the call, not by some other
addon's init.

### The per-frame tick and your event handler

`XEH_preInit.sqf`, copied from the AH-64's:

```sqf
//This pack's own airframe, from its own CfgPatches entry - never another pack's.
yourAircraft_helisim_baseClass = getText (configFile >> "CfgPatches" >> "yourAircraft_helisim" >> "bmkhsBaseClass");

//Core's events for THIS pack's aircraft. Optional - leave it out and events are ignored.
[yourAircraft_helisim_baseClass, {
    params ["_heli", "_event", ["_data", []]];
    switch (_event) do {
        case "apuStateChanged": { /* your cockpit light */ };
    };
}] call bmkhs_fnc_utilNotifyRegister;

yourAircraft_helisim_frameHandler = addMissionEventHandler ["EachFrame", {
    {
        if (alive _x && {_x getVariable ["bmkhs_initialised", false]}) then {
            [_x] call yourAircraft_helisim_fnc_perFrame;
        };
    } forEach (vehicles select {local _x && {_x isKindOf yourAircraft_helisim_baseClass}});
}];
```

**Each aircraft runs on its own.** Every frame, the handler ticks each aircraft
of your base class that is local to this machine, one at a time - the one you
are flying, and any AI or empty ones this machine owns. Each keeps its own state;
nothing is shared between them. An aircraft owned by another machine is ticked
on that machine, not this one.

An empty aircraft is still ticked: it still burns fuel, and its engines and
gearboxes still take damage.

**Tick only what this machine owns - Core handles the rest.** Every aircraft
this machine does not own, crewed or not, is Core's job, not yours: Core passes
it to `coreUpdate` itself, which keeps it current from what its owner publishes
rather than solving it. Never widen your handler to include it - your
`fn_perFrame` would then run owner-only work, publishing included, on a machine
that does not own the aircraft.

**Use your own base class and nothing else.** Every installed pack has its own
handler for its own aircraft type. If yours also ticked another pack's aircraft,
they would be ticked twice a frame and every force on them doubled.

**Register your event handler; never assign a global.** Core hands each event to
the handler registered for that aircraft's base class, so two packs never hear
each other's aircraft. A shared global would give every aircraft's events to
whichever pack loaded last.

`fn_perFrame.sqf` makes one call:

```sqf
params ["_heli"];

[_heli] call bmkhs_fnc_coreUpdate;
```

`coreUpdate` runs the whole frame for that aircraft. Do not call any other Core
function from here - it is already run, and a second call runs it twice. Work
of your own aircraft's goes after the call.

---

## Step 3 - Declare the flight model

Create `config/yourAircraft_config.hpp` with a `class BMKHS_HeliSim`, and split
the declarations one file per domain under `bmkhs_config/`:

```cpp
class BMKHS_HeliSim {
    //Systems are ALL OR NOTHING. Start with 0 and fly it before turning it on.
    useSystems = 0;

    //How many engines, when no hitpoints declare them (Step 4). With engine hitpoints,
    //the count comes from those and this is ignored.
    numEngines = 2;

    //The drivetrain is rated by each engine's tqLimits / tqLimitsSe in helisim_engine.hpp.
    //With useSystems = 0 Core builds it: a transmission, plus a gearbox per engine on a
    //multi-engine aircraft (components.hpp).

    #include "bmkhs_config\helisim_airfoils.hpp"
    #include "bmkhs_config\helisim_engine.hpp"
    #include "bmkhs_config\helisim_flightControls.hpp"
    #include "bmkhs_config\helisim_fuel.hpp"
    #include "bmkhs_config\helisim_fuselage.hpp"
    #include "bmkhs_config\helisim_mass.hpp"
    #include "bmkhs_config\helisim_misc.hpp"      //the pack's own data, which Core does not read
    #include "bmkhs_config\helisim_rotor.hpp"
    #include "bmkhs_config\helisim_simpleRotor.hpp"
    #include "bmkhs_config\helisim_wheels.hpp"    //only if it has wheels
    #include "bmkhs_config\helisim_wings.hpp"
};
```

Include it from your `cfgVehicles.hpp` inside the vehicle class.

**Speeds are written in pilot units.** Airspeeds in kt, vertical speeds in fpm, altitudes in ft:
the rotor tables' airspeed columns, `sideForceCorrection[]`, `downwashTable[]`, `autoTorque` (per
fpm of descent), `pidAutoTaxi[]` (per kt of taxi speed error). Core converts them as it reads the
config and works in m/s inside; nothing it publishes changes.

**Every table is written in one layout**, by hand and by every tool:

```cpp
liftCoefTable[] =
{
 {"A/S",      0,     20}
,{-1.00, 0.9193, 0.6146}   //a comment at the end of a row stays with the row
,{ 1.00,-2.0163, 0.1379}
};
```

The braces line up: the first row is set in one space, every other opens on its comma, and the columns
are right-aligned. The tools write it with `python/dev/hpp.py`, which writes a table into the pack's file in place
and leaves the rest of the file alone. Run on a config folder, `python python/dev/hpp.py <bmkhs_config>` puts every
table there in the layout and reads each file back, writing it only if every value is the same to the last
digit. A table with a comment line between its rows is left as it is, and named.

**Get it flying before you go further.** Systems off, no components, no controls.
An aircraft that does not fly well will not fly better with hydraulics.

### The engines

`bmkhs_config/helisim_engine.hpp`, one `class EngineNN` per engine inside
`class Engines`. `engine.hpp` in Core is the field reference and carries a full
template; copy it rather than starting from nothing.

**The engine is physics worked from Ng, not a schedule.** You declare what a
data sheet gives you - pressure ratio, airflow, power, limits - and Core works
the compressor, combustor and both turbines every frame. Starts, idle, spool-up,
hot and cold days and altitude all come out of that. Core carries the T700-701C's
compressor map, normalised, and scales it by your engine's numbers. An engine
that is not a T700 can declare its own `Compressor >> compressorMap[]`; see
`engine.hpp`.

**Placed running.** (Flown 2026-12-17: in the air on the AH-64D and the OH-6A, on
the ground on the AH-64D.) An aircraft
whose engine is already on at its first frame - a mission's flying start, a sim's
hot start - starts running, with or without systems. An engine turned on after
that first frame starts from OFF as before. `engine/fn_engineSeedRunning.sqf`
does it in one frame, each step on the last one's result:

| Step | What it does | Why there |
|---|---|---|
| Wheels | Sits an aircraft with wheels on the ground, if it is there (`bmkhs_fnc_suspensionPlace`) | The squat switch says nothing until this is done, and the rest asks whether it is on the ground |
| Switches | Moves each control that declares `running` to that position (Step 6). In the air the parking brake, `class Wheels`' `brakeControl`, goes to its position with value 0; on the ground it stays at rest | The battery has to be on before the systems are solved |
| Engines | Each ON, its lever at FLY; the drivetrain at governed speed | The rotor drives the pumps and the generators |
| Systems | Solved once with 10 s to settle (`GT_SEED_SYSTEMS_SEC`), so pumps and buses are up. Without systems there is nothing to solve | The trim needs the controls supplied and the stabilator's bus |
| Level | In the air, the vertical speed set to nothing (`trim/fn_trimSeedVelocity.sqf`) | Nothing holds the aircraft up before Core's first frame, and the trim holds whatever sink it finds: the AH-64D started at 434 ft/min down and kept it |
| Trim | In the air, the controls that hold it (below) | It says what torque the rotors take |
| Load | Each engine settled at that torque (`engine/fn_engineSeedLoad.sqf`) | So no engine has to catch up with the rotor |

The load step asks the engine model where it settles at that torque
(`engine/turboShaftEngine/fn_turboShaftEngineSteadyState.sqf`): the Ng between
`idleNg` and the Ng limiter that makes it, with the TGT and fuel it takes. The
governor is then set to be asking for that fuel already: the collective's share
(`ffwdGain`), the integral up to its limit (the last number of `pid[]`), and the
rest from Np sitting a little under its reference. An aircraft with a small
integral limit so starts at the rotor speed it would settle at, not at 100%. Ng
used to start at `idleNg`, which makes almost no torque: the OH-6A's rotor sagged
to 91% and the engine overshot to 100% torque bringing it back.

An engine type of your own needs both its function and `<engineType>SteadyState`.

In the air its controls start in trim (`trim/fn_trimSeedRunning.sqf`): Core
solves the collective, and the cyclic and pedal trim, that hold the aircraft at
the speed, attitude and weight it was placed with, so a centred stick and pedals
fly it. The collective is held there until the pilot's lever meets it - within
0.03 of it, or the first key on a keyboard collective - so nothing jumps. A trim
that takes more than the continuous torque, the first tier of `tqLimits[]`
(`tqLimitsSe[]` single engine), is not flown. Level flight takes less torque with
some forward speed, so Core raises the airspeed along the nose, 5 kt at a time
(`TRIM_SEED_KTS_STEP`), to the first that holds the aircraft level inside the
limit, and starts it there:
`[BMKHS] Too heavy to hold level at <kt> kt, <ft> ft. Started level at <kt> kt.`
The attitude stays as it was placed, so it goes on gaining speed. With no speed up
to 80 kt (`TRIM_SEED_KTS_MAX`) that does, it keeps the speed it was placed with,
the collective goes where the torque meets the limit, and the aircraft descends.
That, or a speed or altitude it cannot be trimmed at, is said too:
`[BMKHS] Unable to trim at <kt> kt, <ft> ft. Trimmed to a flyable state: ...`.
Both go to the RPT, and to the chat of a player aboard; the altitude is pressure
altitude. The stabilator is trimmed, and starts, where
its schedule has it. With the blade element rotor (`bmkhs_rotorModel` 1) the
controls start at rest and the engines at idle Ng.

**Hot Start, in the editor.** (Flown on the AH-64D and the OH-6A, 2026-12-17.) Arma leaves the engine of an aircraft
placed on the ground off, so there it starts cold. A pack can give its aircraft a
Hot Start checkbox in the Eden editor, off by default. Include Core's
`edenAttributes.hpp` and put its macro in your vehicle class's `Attributes`,
beside any you already have:

```cpp
class yourAircraftBase : Helicopter_Base_F {
    class Attributes {
        BMKHS_EDEN_HOT_START
    };
};
```

If the class you build on already has `Attributes`, inherit them
(`class Attributes : Attributes`), or yours hide its own.

| The aircraft, with Hot Start ticked | It starts |
|---|---|
| On the ground, a player in any seat | Running, through the same steps as above, the parking brake set |
| Nobody aboard, or only AI | Cold. A player who gets in later starts it as usual |
| In the air, engine already on | Running, as it does without the tick |

The checkbox only marks the aircraft (`bmkhs_hotStart`). On Core's first frame
`core/fn_coreUpdate.sqf` takes the mark off an aircraft with no player aboard, and
`engine/fn_engineUpdate.sqf` uses it once on any other, so it never starts an
aircraft later in the mission. A mission script can set the same mark:
`_heli setVariable ["bmkhs_hotStart", true, true]`. AI crews start cold until Core
flies AI aircraft.

**Spawned in the air with nobody aboard.** (Flown 2026-12-17, with a known bug, below.) An aircraft cannot start in
the air without a crew, so an empty one goes on the ground, cold, with or without
Hot Start. `core/fn_corePlaceEmpty.sqf` does it for every aircraft; a pack adds
nothing.

| Step | What it does | Why |
|---|---|---|
| Look | Once, when it spawns. Crewed, carried, slung, or within 0.5 m of the surface under it (`PLACE_EMPTY_HEIGHT`), it is left alone | An aircraft that empties later, or is dropped from a sling, must not jump to the ground |
| Wait | Holds it where it spawned for 1 s (`PLACE_EMPTY_WAIT`) | A mission script may create the aircraft and then put the crew in. A crew that boards in that second has it in the air, at the speed it was spawned with |
| Put down | Engine off, and onto the first surface under it - a roof, a deck or the terrain - with its heading kept | |
| Wheels | An aircraft with wheels is sat on them (`bmkhs_fnc_suspensionPlace`) | Skids are left to Arma, as on any landing |

Over open water there is nothing to stand it on, and it falls in. An aircraft with
only AI aboard is not moved.

**Known bug, to fix: it goes on the ground, but with its engine running.** Flown
2026-12-17 (`Arma3_x64_2026-12-17_13-24-46.rpt`). Core itself had not started it: an
aircraft Core is running writes flight log rows, and this one wrote none. That leaves
Arma's own engine, which Arma has on for an aircraft spawned flying. Core switches it
off once, in the frame it moves the aircraft. The cause is not proven:

| It may be | What it would mean | How to tell |
|---|---|---|
| Arma's engine stayed on, or came back on | The first player in gets it running: an engine already on at Core's first frame is taken as placed running | `isEngineOn` is true 15 s after it is down |
| The engine is off and Arma's rotor was still slowing down | It is cold, and only looks as if it is running | `isEngineOn` is false |

To check, look at it before anyone gets in, and run in the debug console:
`[isEngineOn cursorObject, cursorObject getVariable "bmkhs_engState", cursorObject getVariable "bmkhs_rtrRpm"]`.

Set it up in this order:

1. **Spec numbers.** `pressureRatio`, `massFlow`, `powerKw`, `designRpm`,
   `npFly`, `maxNg`, `ngOvrspdProt` (if the engine has Ng fly weights), `npOvrspdProt`, and the book limits.
2. **Idle.** Adjust `fuelIdle` until the engine, lever at IDLE, settles at
   `idleNg`.
3. **Start.** `startFuelBase` sets the peak TGT, `Starter >> torque` how quickly
   it lights, `motoringNg` where it motors with no fuel.
4. **Max torque available.** Fly or run max power at each FAT on your Maximum
   Torque Available chart and set that row of `airflowTable` - below 1.0 where
   the engine makes too much, above where too little. Leave the 15 C row at 1.0:
   a standard day is the untrimmed engine. The Ng and TGT limiters then decide
   which limit holds, as on the real engine. From an OGE hover chart instead,
   `python/dev/airflow_trim.py` works the multiplier per FAT through the rig -
   its docstring gives the chart file and options.

**An engine that is not a T700 - build its compressor map.** If you have the
engine's limitations table (N1, T45 and torque for each rating, at sea level and
a stated temperature), Core's release ships a generator in `@bmkhs/python/tools/`.
It needs Python 3 and nothing else.

1. Fill in the spec numbers in your `helisim_engine.hpp` first (step 1 above).
2. Write a ratings file, one rating per line, fractions for N1 and torque:

       #name  FAT_C  N1     T45_C  torque
       MCP    5      0.950  894    0.940
       TOP    5      0.968  928    1.006
       MAX    5      0.987  962    1.085
       SUP    5      1.015  1036   1.339

3. Run it against your pack's config folder:

       python tools\compressor_map.py path\to\yourPack\addons\...\config\bmkhs_config ratings.txt

4. Paste the printed `compressorMap[] = {...};` into your engine's
   `class Compressor`, and set `fuelIdle` to the value it reports.

It also flies every rating in its own copy of the engine and prints what it
reached against what you asked for. Each line should land near its target: the
map is smoothed, so a rating lands within about a point of N1 and ten degrees
of T45, not on it (the EC665's: within 1 point and 9 C on the airflow trim its
map was fitted on; today's trim lands them lower, a drift not looked into).
Rows below your lowest rating (start, idle, flat pitch) come from Core's T700
map scaled to your pressure ratio, and rows above your highest rating carry on
along your last two. Then, from just below your lowest rating, the map is
smoothed: every column a monotone cubic through the rows with a row every 0.005,
and airflow and the turbine's share one cubic fitted to your ratings, straight
on past the highest. The checks fly your `helisim_simpleRotor.hpp` with every
engine your pack declares, `Engine01` onward.

**A map must have no step.** Where airflow or the turbine's share jumps across a
short stretch of Ng, torque against Ng goes near vertical, and below about 25 fps
the governor carries Ng over the step and back every few frames: the torque
cycles at a held collective. The EC665's map had one - four T700 rows kept inside
the gap the generator leaves below the first rating - and cycled 0.10 to 0.83
peak to peak at 22 to 15 fps. So the generator's last check holds the collective
from 0.30 to 1.00 at 20 and 15 fps and prints the torque's swing: every line
should read 0.000. A map made before Core 1.6.1.0 is smoothed, without solving
the ratings again, with `--smooth`; paste the block it prints, as in step 4:

    python tools\compressor_map.py path\to\yourPack\addons\...\config\bmkhs_config ratings.txt --smooth

A smoothed map moves maximum power: the EC665's sea-level maximum torque moved
-7.7 to +1.5 points across -40 to 45 C.

**`maxNg` is also the compressor map's scale.** The map's Ng axis runs 0 to 1 as
a fraction of it, so set it to the true mechanical maximum.

**`maxFuelFlow` is physical.** The combustor burns fuel units times
`maxFuelFlow` kg/s, so it sets how much heat a unit of fuel carries, not just
the gauge.

**The governor never pulls Ng below idle in flight.** A power-on autorotation
holds Ng at `idleNg` while the clutch releases and the rotor runs free - an
engine below `ngMin` is an engine out.

### The fuselage and wings - model them, do not type them

You do not write `helisim_fuselage.hpp` or `helisim_wings.hpp` by hand. You
model every aerodynamic surface as flat four-sided faces in a small model,
`fm.p3d`, and a generator in Core's release writes both files from it. The old
wing fields - `span`, `chord`, `sweep`, `twist`, `tipWidthScalar`, `pos`,
`pitch`, `roll`, `isStabilator` - are gone; the geometry is the model.

**What the surfaces do.** Each quad is a surface's outline. Every surface, fuselage
and wing alike, runs the same code: each quad is cut into `numElements` strips
along its span (`fn_aeroSurface`), and the strips are put together into one element:
their summed area at their area-weighted point, chord and normal
(`fn_aeroSurfaceGroup`). That element makes lift and drag at its one angle of
attack, from the air at its one point - the aircraft's motion and its rotation.
Lift acts across the relative wind, drag along it, at `chordLinePos` on the strips
(`fn_aeroSurfaceAddForce`).

- **Wings** - wings, fins and stabilizers, each with its own `numElements`,
  `chordLinePos` and airfoil.
- **Fuselage** - three sets. The top and side read their lift and drag from their
  own `coefTable[]`; the front makes drag only, from its `dragCoefTable[]` by
  pressure altitude.

One surface has one angle and one point, so it does not resist turning about its own
middle. Give the two sides of the aircraft a surface each (`leftWing`, `rightWing`),
and split a fin whose halves need an airfoil or a scale of their own.

#### 1. Make fm.p3d

Create a new model in Object Builder and save it as `fm.p3d` in your pack's
addon folder, beside your `config.cpp` (the Tiger's is
`addons/helisim/fm.p3d`). Keep it there: it is the source for every regeneration.
It is never loaded or referenced in game - it is only read by the tool.

- **Save it unbinarized** - the normal Object Builder save. The tool cannot read
  a binarized p3d. Your build packs it into the PBO like any other file in the
  folder; that is harmless, nothing uses the packed copy.
- **One LOD.** Everything goes in the first resolution LOD, `0.000`. The tool
  reads only that LOD. No Memory LOD. Named selections that hold points, or a line
  drawn as a face with no width - the datum, the CG limits, the rotor pivots and
  masts (section 8) - are references: the tool passes over them, and you read them
  yourself.
- **Same space as your aircraft.** Build the faces over your aircraft's model -
  in your modeller of choice, from the model or from blueprints - and import them
  into fm.p3d, so they sit on the airframe in Object Builder where they act. The
  tool writes the coordinates exactly as they are in fm.p3d, and Core moves them
  into Arma's frame by your model's `boundingCenter` when the aircraft starts.
  Copying your aircraft's model into the LOD as a reference is the easiest way to
  check; delete it before running the tool, because every named selection left in
  the LOD must be a surface.

#### 2. Model each surface as quads

Every panel must be a **quad** - exactly four corners. A triangle is taken as a
quad with one corner repeated. Panels with more corners are rejected.

**An export that cuts quads into triangles is fine.** The tool joins the faces of a
selection along the edges they share and keeps the corners around the outside, so two
triangles are the quad again. Both triangles have to face the same way. The stored file
is not changed.

**A quad is the surface's outline, not its shape.** Do not model an airfoil
section, camber or thickness - the section comes from the `airfoil` the surface
is given (section 6), and Core works its lift and drag from that. Model the
quad's planform, place it where the surface is, and set its angle:

- **Incidence and dihedral** - tilt the quad.
- **Taper and sweep** - shape the outline.
- **Twist (washout)** - twist the quad: move the tip's corners so it is no
  longer flat. The surface flies at its strips' area-weighted average, so a twist
  sets its average incidence and not how it changes along the span.

A surface can have more than one quad where its outline changes along the span
- the Tiger's wings are two each, inboard and outboard. Each quad is cut into
`numElements` strips of its own, and all of them make the one surface.

Give **every quad its own named selection**: select the face (its four vertices
come with it) and name the selection. The selection must hold that one panel - the
face, or the triangles it was cut into - and its four vertices and nothing else.

The selection's name is the surface it belongs to, from this list, exactly as
written (it is case-sensitive):

| Name | Kind | What Core does with it |
|---|---|---|
| `fuselageTop` | Fuselage | Lift and drag across the top of the body |
| `fuselageSide` | Fuselage | Lift and drag across the side - the weathervane |
| `fuselageFront` | Fuselage | Drag against airspeed |
| `leftWing`, `rightWing` | Wing | Lift and drag |
| `horizontalStabilizer` | Wing | Lift and drag; **fixed** |
| `stabilator` | Wing | Lift and drag; **moves** - Core schedules its incidence from `heliSimStabTable`, it is damaged through the `"stabilator"` damage role, and it animates `Hstab` |
| `verticalFin` | Wing | Lift and drag - the side force |
| `leftVerticalFin`, `rightVerticalFin` | Wing | Lift and drag - end-plate fins |

**Number the quads of a surface** - `fuselageSide01`, `fuselageSide02`, ...
`fuselageSide14`. The number only keeps the selections apart; all of a
surface's quads become one surface. A surface with one quad needs no number
(`verticalFin`).

**A vertical fin can be split** into surfaces of its own, each with its own airfoil and
`dynPressureRatio`: put a word after the name, `verticalFinUpper` and
`verticalFinLower`. Core takes any wing whose name starts with `verticalFin` as part of
the fin, and drops them all when the fin or the tail boom is lost (`fn_wingUpdate`). The
OH-6A's fin is split this way.

**All three fuselage surfaces are required.** Wings are optional - declare only
the ones your aircraft has, or none.

#### 3. Point each face the way its force acts

Every face points one way - the order its corners run in decides which. That
direction is its **facing**. You do not type it; the tool reads it from the
face, and reversing the face in Object Builder reverses it.

Without Object Builder, reverse it in the .p3d itself. In the 0.000 LOD each face is a 72-byte
record, its corner count and then 16 bytes per corner (point index, normal index, u, v), followed by
its texture and material names (`read_lod0` in `fm_generateAeroSurfacePoints.py`). Write the
corners' 16-byte entries back in reverse order and change nothing else. The stored normals are left
pointing the old way; the generator reads only the point indices. Then run the generator into a
scratch folder and check the facing it prints. The EC665's stabilizer and centre fin were reversed
this way, with a scratch script (`fits/ec665.txt`).

**Each face's lift is reckoned from the face itself**: Core takes the normal of
every quad, every fuselage panel included, from its corners, and `facing` only
says which side of it is the front. A quad you tilt 5° acts 5° tilted.

The tool prints each surface's facing when it runs (section 5) as one of `up`,
`down`, `left`, `right`, `forward`, `backward` - the axis the face points along
most. **Check that list**: a surface showing the wrong direction is a face to
reverse.

- **Wings, stabilisers:** point them where their lift goes. A wing lifts `up`.
  A horizontal stabiliser that holds the tail down (a cambered section mounted
  upside down) faces `down`.
- **Fins:** point them to the side their cambered side faces.
- **Fuselage:** `fuselageTop` must face `up` or `down`, `fuselageSide` `left` or
  `right`, `fuselageFront` `forward` or `backward`. The fuselage's section is
  symmetric, so which of the pair makes no difference to the force.

**Every quad of a surface should face the same way.** If most of them agree and
a few face exactly the opposite way, the tool turns those few to match and
tells you which - `fuselageSide04 was flipped to conform to its neighbours`. Fix
them in the model when you next touch it. If there is no majority (two up, two
down) the tool stops.

#### 4. Corner order does not matter

Place the four corners in any order. The tool sorts them itself: it winds them
around the face and starts each quad at its **leading edge** - of the two edges
running across the airflow, the one further forward. The leading edge is what
the chord line is measured from, where the force acts (`chordLinePos`), and the
hinge a stabilator turns about.

#### 5. Run the generator

Core's release ships it in `@bmkhs/python/tools/`. It needs Python 3 and nothing
else. From `@bmkhs/python/`:

    python tools\fm_generateAeroSurfacePoints.py path\to\yourPack\addons\yourAddon\fm.p3d path\to\yourPack\addons\yourAddon\config\bmkhs_config

The first path is your `fm.p3d`; the second is the folder that holds your
`helisim_fuselage.hpp` and `helisim_wings.hpp`. It checks the whole model
first, then lists what it found:

      fuselageFront          forward  18 quads
      fuselageTop            up       5 quads
      fuselageSide           right    14 quads
      leftWing               up       2 quads
      ...
      Placement: turn 0 pitch 0.000 roll 0.000 yaw 0.000 forward 0.000 down 0.000 right 0.000

      helisim_fuselage.hpp   panels, facings and placement replaced, everything else kept
      helisim_wings.hpp      new: every value at its default

    Continue? (y/n)

**Placing a model that was not built over the aircraft.** If your fm.p3d was built
in another frame - from blueprints, or facing the other way - the tool places it as
it reads it:

| Option | Effect |
|---|---|
| `--turn` | Turn it 180 deg about vertical - for a model built facing aft |
| `--pitch DEG` `--roll DEG` `--yaw DEG` | Then rotate it about the fm.p3d's own origin, degrees, as a rotor's `rotation[]` |
| `--forward M` `--down M` `--right M` | Then shift it, metres |
| `--add` | Add the angles and the shift to the placement recorded in the current files, keeping its turn |

The placement is written in the header of both files, so `--add` always has the last
one to add to, and as `fmPlacement[]` in `helisim_fuselage.hpp`, where the nudge
reads it - it rotates about the fm.p3d's origin where the placement put it. Find the
placement in game with `tools/fm_nudge.sqf` (section 7), which prints the `--add`
command. A file with no recorded placement refuses `--add`: regenerate it once with
the full placement first. A file placed before the angles existed still adds; run
`--add` with nothing else once to write `fmPlacement[]` before rotating it in game.

Answer `y` to write both files. Anything else writes nothing.

- **A file that is not there yet** is written in full, every value but the geometry and
  facing at its default.
- **A file that is there** keeps everything you tuned. Only each surface's `panels[]` and
  `facing`, the placement line and `fmPlacement[]` are replaced, so fm.p3d can be changed and
  the tool run again at any time. Comments inside a `panels[]` are lost; the rest stay.
- **A surface new to the model** is added to the file at the defaults. One the file has and the
  model does not stops the tool: model it, or take its class out.
- **To start a file over** at the defaults, delete it and run the tool.

A panel typed into the file by hand is replaced like any other: put the change in fm.p3d too.

If the model has a problem, the tool writes nothing and says what:

| Message | Fix |
|---|---|
| `you didn't name X correctly - it must be one of: ...` | Rename the selection to a name from the table, with or without a number, or to `verticalFin` with a word after it |
| `the config has a surface fm.p3d does not: X - ...` | Model the surface, or take its class out of the file |
| `the class named X has no facing or no panels[]` | Put the missing field back in that class, or delete the class and run the tool again |
| `the config has no class X` | The file has lost its `class Wings` or `class FuselagePanels` - delete the file and run the tool again |
| `X must be one 4-sided panel, or a triangle - whole, or cut into triangles that face the same way` | The selection holds more than one panel, a panel with more than four corners, stray vertices, a face with no area, or triangles facing opposite ways - reselect just the quad, or reverse the wrong triangle |
| `quad facing mismatch, please ensure all quads are facing the same direction on surface X` | The surface's quads split evenly between two directions, or one faces along a different axis - reverse the wrong ones |
| `X faces Y - it must face ...` | A fuselage surface faces the wrong axis - reverse or remodel it |
| `the fuselage needs all three surfaces - X missing` | Model the missing fuselage surface |
| `... is not an unbinarized (MLOD) .p3d` | Point it at the Object Builder save, not a binarized copy |
| `... has no 0.000 LOD` | Put the quads in the first resolution LOD |

#### 6. What it writes

Both files are included from `class BMKHS_HeliSim` (see the top of this step).

**`helisim_fuselage.hpp`:**

| Field | Written as | What it is |
|---|---|---|
| `numElements` | `1` | Strips each fuselage quad is cut into along its span - one entry for every set |
| `chordLinePos` | `0.50` | Where along the chord each quad's point sits, as a fraction back from the leading edge - 0.50 is the quad's center. The set's force acts at its quads' area-weighted center |
| `class FuselagePanels` | three classes | One per fuselage surface |
| ... `name` | the surface | `fuselageFront` (always the first class), `fuselageTop`, `fuselageSide` - Core finds each set by it |
| ... `facing` | from the model | See section 3 |
| ... `coefTable[]` | `fuselageTop` and `fuselageSide`, `{angle deg, CL, CD}` rows | The set's lift and drag on its summed area, by the set's angle - for the side, CL is the side force. Padfield's generalized fuselage coefficients (*Helicopter Flight Dynamics*, Table 4B.4), CD as its rise over the 0 deg value: the base drag is the front's. A fourth number, `{angle, CL, CD, CM}`, is the set's moment coefficient on its area and its length along the chord, + turning the leading edge the way the set faces: on the top + is nose up, on a right-facing side + is nose right. A row of three has none. A set's force acts at one point, so without CM a fuselage makes no moment of its own: the OH-6A's top takes its from NASA TN D-1363 (model B, fig 15(c)), its side's slope from NASA CR-3144 Table II-4 case 20 (the OH-6A's yaw stiffness at 100 kt, less the rest of the rig), faired to 20 deg and straight into Padfield Table 4B.4 at 70 |
| ... `dragCoefTable[]` | `fuselageFront` only, `{altitude ft, CD}` rows | The front's drag coefficient against pressure altitude, 0.800 at sea level rising to 3.000 at 8,000 ft. The 0 ft row is the sea level fit and the rows above it the altitude fit - "Fitting the main rotor tables", steps 3 and 7 |
| ... `panels[]` | from the model | Each quad's four corners `{right, forward, up}` in m, leading edge first |

**`helisim_wings.hpp`:**

| Field | Written as | What it is |
|---|---|---|
| `class Wings` | one class per surface | Core reads every class inside |
| ... `name` | the surface | `stabilator` is the one that moves |
| ... `facing` | from the model | See section 3 |
| ... `numElements` | `4` | Strips each quad is cut into along its span before they are put together as one surface. More strips place the surface's point closer on a tapered or swept quad |
| ... `airfoil` | `"NACA 4418"`; `"NACA 0012"` for `stabilator` and `horizontalStabilizer`; or a section of your own (below) | Section, by name from `helisim_airfoils.hpp` |
| ... `chordLinePos` | `0.25` | Where along the chord the force acts, as a fraction back from the leading edge |
| ... `panels[]` | from the model | Each quad's four corners `{right, forward, up}` in m, leading edge first |
| ... `downwashTable[]` | optional; a horizontal stabilizer or stabilator | Rotor downwash at the surface: `{airspeed kt, downwash fpm}` rows, added straight down to the air the surface meets. Not declared: none. See "The stabilator's downwash" below |
| ... `dynPressureRatio` | optional; `0.4` on the UH-60's stabilator | The dynamic pressure the surface works in over the free stream's - a tail in the fuselage's wake. Not declared: `1.0` |
| `heliSimStabTable[]` | only with a `stabilator` | The stabilator's incidence, deg, by collective (rows) and airspeed (columns). The first row is the speeds, `{"A/S", 30, 40, ...}` in kt, as many as it needs, and every row after it starts with its collective. Core checks it as the aircraft loads. A table it logs as bad, or one with no speeds, leaves the stabilator at 0 deg |

Tune `airfoil`, `numElements`, `chordLinePos`, the fuselage tables and the
stabilator schedule in the written files once the geometry is right. Running the
generator again keeps them.

**A section of your own.** When no section in `helisim_airfoils.hpp` is what a surface is, make one
in the pack's file:

- Copy a section's class to the next `AirfoilNN`, raise `numAirfoils`, and give it a name of its
  own. The wing's `airfoil` names it, and Core matches the name exactly.
- Keep the 17-row table. The ±90, ±135 and ±180 rows stay as they are, and the 11 rows between
  them carry the section, sorted by angle. Past the last row Core draws a straight line to the
  anchor's zero at 90 deg.
- Say where every number comes from in the section's comment, and give the method in the fit
  record.

The AH-64D's `"AH-64D Vertical Fin"` is the NACA 4418 moved 3 deg, so the fin shares the main
rotor's torque with the tail rotor at speed (AH-64D pack commit f15e1ace1).

The EC665's `"Laminar Flat Plate"` is for its end plates, which are flat plates:

- 3 / 6 / 8 deg: lift from thin-airfoil theory, cl = 2π·α. NACA TN 3221 (Wick, 1954,
  https://ntrs.nasa.gov/citations/19930084119) finds it adequate for a flat plate below about
  8 deg (pp. 1, 8). The drag is not from the theory, which gives none; the report says neither
  theory predicts plate drag (p. 4). It is cd = cl·tan α, the plate carrying normal force only
  (p. 4; eqs 6-7, p. 7). The report's measured points, uncorrected and read off figure 2(c), are
  about 0.02 / 0.07 / 0.14 at 3 / 6 / 9 deg.
- 15 and 30 deg from TN 3221 p. 5's wall-corrected Fage and Johansen pressures:
  cn = Plav − Puav, cl = cn cos α, cd = cn sin α.
- Skin friction on every row: Prandtl-Schlichting with a laminar start,
  C_D = 0.455/(log10 Re)^2.58 − 1700/Re (F. Stern, ME:5160, file "Chapter 7.5 Turbulent Boundary
  Layer", pages headed Chapter 7.7, pp. 8-10,
  https://stern.lab.uiowa.edu/sites/stern.lab.uiowa.edu/files/2025-01/Chapter%207.5%20Turbulent%20Boundary%20Layer.pdf).
  - C_D is per side (p. 8: D = ∫τw b dx over ½ρU²bL). Times 2 for the plate's two faces, on
    planform area; the doubling is ours, not the source's.
  - 0.0062 is worked on a 0.797 m chord at 129 kt, ν 1.461e-5 m²/s: the EC665's stabilizer, on the
    section at first. Kept for the end plates. Their chords from the panels are 0.91 m where the
    stabilizer meets them, 0.68 m at the top and 0.46 m at the lower tip, giving 0.0059 / 0.0055 /
    0.0045 at 41 kt, 0.0062 / 0.0061 / 0.0057 at 70 kt and 0.0060 to 0.0062 from 88 to 138 kt.
  - Both faces to 8 deg; above it the lower face's half. Each times cos α, the friction pulling
    along the plate. Its small lift share is left out. The split by faces and the cos α are ours,
    not the sources': TN 3221 has the upper face separating and reattaching below 8 deg and fully
    separated above.
  - The source warns there are "no definitive values for turbulent conditions" (p. 10).
- Only angles that fit the table: 0, ±3, ±6, ±8, ±15, ±30. Past 30 deg Core draws the line to the
  anchor's zero at 90 deg, where the report has cn 1.84.

The EC665's stabilizer stays on the NACA 4418, facing down so its camber pushes the tail down at
speed. The pack author first named it a plate, then "maybe the stabilizer is cambered with the
4418"; no source settles which. On the plate, at its 5 deg incidence and 0.4 of the dynamic
pressure, it trimmed 129 kt 4.7 deg nose low and was unstable in pitch at 138 kt (`fits/ec665.txt`,
the plate end fin refit's step 0).

**The stabilator's downwash.** A stabilator scheduled trailing edge down at low speed - the UH-60's
sits 40 deg down below 45 kt - is being lined up with the main rotor's downwash. Core has no
rotor wake, so without that air the surface meets the free stream at its full incidence: it lifts
the tail, the aircraft trims nose low with the stick aft, and past its stall the surface stops
stabilizing. Give the surface the downwash its schedule was built against:

```cpp
downwashTable[] =    //{airspeed kt, downwash fpm}
{
 {  0,    0}
,{ 40, 3400}
,{100, 1785}
,{140, 1276}
};
dynPressureRatio = 0.4;
```

- **Up to the middle of the schedule** each row is the airspeed times the tangent of the scheduled
  incidence there, one row per schedule column: the stabilator then lies along the local air in
  trim, carrying no lift, as the cruise anchor asks of it ("Fitting the main rotor tables", 3).
  The hover row is zero - the tail is outside the wake until it sweeps back.
- **Above it** hold the proportion to the rotor's mean induced velocity that the schedule shows
  at its last matched row (the UH-60: 3.0 at 100 kt), so the downwash falls off as the induced
  velocity does and not to zero with the schedule. The stabilator then carries a download that
  grows with speed, which is what holds the aircraft's speed stable at cruise.
- **`dynPressureRatio`** is the tail's dynamic pressure over the free stream's, from the
  aircraft's data where it has one. It sets how hard the surface holds the nose.

The table is by airspeed alone, at the fit weight: it does not follow the rotor's thrust. A
downwash that does - the induced velocity times a factor - grows with angle of attack as the
thrust does, takes the stabilator's slope with it and leaves the airframe unstable in pitch. Run
`stability.py` on any change to either value, and fly the trims with the SAS off as well
(`sixdof.py --no-sas`). A fixed horizontal stabilizer takes both fields the same way. A surface
that declares neither is unchanged.

#### 7. Check it in game

Turn on **Enable FM Debugging** (CBA settings, *BradMick's HeliSim* > *Testing*)
and look at the aircraft. Every quad is drawn where Core has it:

- The outline of each wing quad, its **leading edge in red** and the other
  three edges white. A red edge anywhere but the front is a quad the tool could
  not read the way you meant - check that surface in the model.
- Each surface's chord line in blue and its facing in white, once, at the point its
  force acts; the airflow in red; lift in green and drag in red, scaled. The strips it
  is cut into are white.
- The fuselage quads outlined red and white.

The quads should lie on the airframe. If they sit off it, the faces in fm.p3d
do not overlay your aircraft's model in Object Builder - paste the model in and
compare, or move them in game with the nudge.

**The nudge - `tools/fm_nudge.sqf`.** It moves the aerosurfaces, each rotor hub and
the centre of mass live, because Core reads all of them from the vehicle every
frame. With FM debugging on, sit in the aircraft, paste it into the debug console
and LOCAL EXEC:

| Key | Does |
|---|---|
| Numpad 0 | Next target: fuselage + wings, each simple rotor, centre of mass |
| Numpad 7 | Mode. Fuselage + wings: move, rotate (about the fm.p3d's origin). A rotor: move (`pivot[]`), rotate (`rotation[]`), mast (`mastLength`) |
| Numpad 8 / 2 | Forward / aft - rotate mode: pitch |
| Numpad 6 / 4 | Right / left - rotate mode: roll |
| Numpad 9 / 3 | Up / down - rotate mode: yaw; mast mode: longer / shorter |
| Numpad + / - | Double / halve the current mode's step (0.05 m, 0.5 deg, 0.05 m to start) |
| Numpad 5 | Copy every value that changed, one line each |

Numpad 5 copies every change since the tool was pasted, each line labelled with where
it goes, and prints them to the chat. The hint marks the current target's changed lines
with `*`.

- **Fuselage + wings** - the generator's `--add` command, shift and angles (section 5). Put your two paths
  in place of `FM_P3D` and `BMKHS_CONFIG` and run it from `@bmkhs/python/`.
- **A rotor** - its `pivot[]`, `rotation[]` and `mastLength` lines for
  `helisim_simpleRotor.hpp`.
- **Centre of mass** - `comCorrection[]` for `helisim_mass.hpp`.

It counts from what is loaded. Re-enter the aircraft before pasting it again.

The tool carries no comments: a debug console that does not strip them fails on the
first one past the start of the code ("Invalid number in expression").

#### 8. Reference points - datum, CG limits and rotors

Put the aircraft's other reference positions in fm.p3d too, as named selections of
points, or of a line drawn as a face with no width, in the same LOD as the quads. The generator does not write
them, but they sit in the same frame as the surfaces and take the same placement, so
there is one source for every position and nothing is measured twice.

| Selection | What it holds | Read off it |
|---|---|---|
| `referenceDatum` | A vertical line at FS 0 | y |
| `fwdCgLimit`, `aftCgLimit` | A vertical line at each limit station | y |
| `mainRotorPivot` | One point - the pivot | {x, y, z} |
| `mainRotorMast` | Two points - the pivot and the hub | the distance between them, and its direction |
| `tailRotorPivot`, `tailRotorMast` | As the main | as the main |
| more rotors | Name them the same way | |

**Read them with the generator's own reader.** It is the only way to get exact
values, and it uses the same axis order as the tool. From the pack's root:

    python -I -c "
    import sys; sys.path.insert(0, r'PATH/TO/@bmkhs/python/tools')
    import fm_generateAeroSurfacePoints as g
    pts, faces, sels = g.read_lod0('addons/helisim/fm.p3d')
    n = len(pts)
    for name, data in sels:
        if g.surface_of(name): continue
        print(name, ['{%.3f, %.3f, %.3f}' % (x, z, y) for i, (x, y, z) in enumerate(pts) if data[i]])
    "

MLOD stores points as (right, up, forward); the print turns them into Core's
{right, forward, up}. These are **fm.p3d** values - before the placement.

**Apply the placement.** If the files carry a placement (their header,
`fmPlacement[]`), every reference point takes it exactly as the quads do, in this
order (`build()` in the tool):

1. `--turn`: x and y change sign.
2. Rotate by pitch, roll and yaw about the fm.p3d's origin (`fn_mathVectorRotate`).
3. Shift: **x + right, y + forward, z - down**.

`--down` is a distance *down*, so `--down -1.850` **raises** everything 1.850 m. With
no rotation, a point {x, y, z} in fm.p3d is {x + right, y + forward, z - down} in
the model frame. Check your sign against a quad: read a corner in fm.p3d and find it
in the written `panels[]`.

**Where each one goes.** Placed values are model-frame values (the frame of the
aircraft's own p3d, the same as `seats.sqf` reports).

| Config value | Frame | From the placed reference |
|---|---|---|
| `fsDatum` | Model | `referenceDatum` y |
| `fwdCgLimit`, `aftCgLimit` | Model | each line's y |
| Tank, seat, station, magazine and equipment `arm[]` | Model | as placed; or `fsDatum - FS (m)` for y |
| `emptyMom` | **About the datum** | `emptyMass x (fsDatum - empty CG y)` - see below |
| Rotor `pivot[]` | **Arma** | placed pivot **minus `boundingCenter`** |
| Rotor `mastLength` | Along the rotor's up axis | see below |

Core subtracts `boundingCenter` from every panel when the aircraft starts
(`fn_fuselageVariables`, `fn_wingVariables`), and the mass code subtracts it from the
CG. **It does not subtract it from a rotor's `pivot[]`** (`fn_simpleRotor` uses it as
it is), so you do. Get `boundingCenter` in game - `boundingCenter vehicle player` in the
debug console, or the first line `seats.sqf` prints. It differs between models, so
measure it in the variant you fly.

**`mastLength` and its sign.** The hub sits at `pivot + u x mastLength`, where `u` is
the rotor's up axis, `{0, 0, 1}` turned by `rotation[]`:

    u = {sin(roll) cos(pitch),  -sin(pitch),  cos(roll) cos(pitch)}

    mastLength = (hub - pivot) . u

| `rotation[]` | `u` points | Hub above / right / left of the pivot |
|---|---|---|
| `{0, 0, 0}` | up | positive above |
| `{p, -90, 0}` | **left** | positive to the left, negative to the right |
| `{p, 90, 0}` | right | positive to the right |

So a tail rotor on the left of the fin (OH-6A, AH-64, AH-1G) with `rotation[]` roll
-90 takes a **positive** `mastLength`. The mast line in fm.p3d is only its length
and direction; check the direction against the aircraft, not the line.

**Every placement change moves them all.** After an `--add`, the generator rewrites
the panels, but every reference value above is yours to redo: the datum, both CG
limits, every arm you took from fm.p3d, and both rotor pivots. `emptyMom` does **not**
change - it is measured from the datum, so a shift that moves the datum and the
empty CG together leaves it as it was. `fsDatum - emptyMom / emptyMass` must still
give the empty CG's new y.

**`comCorrection` x and y stay 0.** With every arm and limit in the model frame, the
CG Core works out is already where it belongs. Every pack's `comCorrection` is
`{0, 0, z}` (Bo 105, EC665, OH-6A, MH-47G, AH-64D). If the nudge or the overlay seems
to want a y offset, an arm or the datum is in the wrong frame: fix that instead. A y
correction found while the datum was in the old frame double-counts the placement as
soon as the datum is fixed. The z is the height Core sets the CoM at: use the z of the
`centre of mass` line `seats.sqf` prints.

**Worked example, AH-1G** (2026-10-31). fm.p3d built over image planes, placed
`--forward -2.150 --down -1.850`; `boundingCenter` of `vn_b_air_ah1g_02` is
`{-0.004, -1.370, 2.740}`.

| Reference | fm.p3d | Placed (model) | Config |
|---|---|---|---|
| `referenceDatum` | y 7.460 | y 5.310 | `fsDatum = 5.310` |
| `fwdCgLimit` | y 2.634 | y 0.484 | `fwdCgLimit = 0.484` (FS 190.0 in) |
| `aftCgLimit` | y 2.347 | y 0.197 | `aftCgLimit = 0.197` (FS 201.3 in) |
| `mainRotorPivot` | {0, 2.380, 1.310} | {0, 0.230, 3.160} | `pivot[] = {0.004, 1.600, 0.420}` |
| `mainRotorMast` | up 0.55 | | `mastLength = 0.55` |
| `tailRotorPivot` | {0, -5.770, 0.870} | {0, -7.920, 2.720} | `pivot[] = {0.004, -6.550, -0.020}` |
| tail hub | left of the fin, 0.45 | | `rotation[] = {-1, -90, 0}`, `mastLength = 0.45` |

Fuel at FS 198.1 in: y = 5.310 - 198.1 x 0.0254 = 0.278. Empty CG at FS 195.7 in with
`emptyMass` 524: `emptyMom = 524 x 4.970 = 2604.28`, both before and after the shift.

Check the rotors in game with FM debugging on: the hub is where the white blade
lines meet. If one is off, move it with the nudge's rotor target, then put the
change back into fm.p3d so the two agree.

### Rotor control map

A simple rotor reads its `liftCoefTable` and `dragCoefTable` by its control - collective for a
main rotor, pedal for a tail rotor. `controlMap[]` (optional) reshapes that control into the
table's key:

```cpp
controlMap[] =               //{control, table key}
{
 {-1.0, -1.0}
,{ 1.0,  1.0}
};
```

A tail rotor fitted with `tailfit.py` takes none. Its three rows carry the whole shape:

```cpp
liftCoefTable[] =
{
 {"A/S", 0,      20,     ...}   //airspeed, kt
,{-1.00, ...                }   //full left pedal
,{ 0.00, ...                }   //zero pedal: cancels the torque on the ground, then the power curve's pedal
,{ 1.00, ...                }   //full right pedal
};
```

A map made for one aircraft does not fit another. The UH-60's, copied into other packs, is centered
on neutral pedal and flat near the stops, where the pedals of a hovering aircraft are neither
centered nor short of work: on the OH-6A it made full right pedal turn the aircraft 5.5 times as fast
as full left (`tailfit.py`, 2026-12-14: 102 deg/s against 18).

### The cyclic's lift tables

`pitchLiftCoefTable[]` and `rollLiftCoefTable[]` are the main rotor's pitch and roll control power: the
cyclic's coefficient by stick (rows) and airspeed (columns), read as the tail rotor's table is read by
pedal. Forward stick and left stick are +. They replace the single numbers `pitchLiftCoef` and
`rollLiftCoef`, in the same formula:

```
blades' lift coefficient change = stick x coefficient(stick, airspeed) x the collective fade (cyclicFade[], 1.0 without one)
```

The change is taken off the blade on one side of the disc and put on the other, so the moment comes out of
real forces at real positions. It is added to the lift the collective has the blades making, never a share of
it, so the aircraft keeps its pitch and roll control with the collective full down. A coefficient near 0 or
under it gives that away: the stick then only tilts the disc.

```cpp
pitchLiftCoefTable[] =
{
 {"A/S", 0,      20,     ...}   //airspeed, kt
,{-1.00, ...                }   //full aft
,{ 0.00, ...                }   //centered
,{ 1.00, ...                }   //full forward
};
```

The fit gives each airspeed one number, the same in all three rows, so the aircraft answers the stick the same at every airspeed,
forward and aft. Full stick is a full 1 from the trim, either way (`bmkhs_fnc_inputFromTrim`). A table whose
stops differ from its center is steeper at some sticks than at others, and the aircraft jumps where it is steep (the AH-64D
from 100 kt up, flown 2026-12-26).

Where the stick trims is the table's doing, not an input to it.
Do not hold it at the real aircraft's: the lift that takes grows with speed, the nose drops as the
aircraft speeds up, and it does not come back. On the OH-6A, held at NASA's sticks, the pitch at 100 kt left by
25 deg in 28 s in the rig where the pack before it was 2.5 deg off (`stability.py`, 2026-12-15).

`ratefit.py` writes both tables ("Fitting the whole aircraft", step 2). Every main rotor declares both -
without one Core logs it by name and that axis has only the disc's tilt. A rotor with no cyclic lift on
an axis (a tandem's pitch) declares two rows of zeros. A tail rotor declares neither.

### Rotor side force correction

A simple rotor makes side force only by tilting its disc, and tilting the disc rolls the aircraft
through the hub. A real rotor also makes side force in its plane, which four blade positions
cannot. Without it the tail rotor's push is left to sideslip: the aircraft flies ball centered with
the flight path well off the nose. `sideForceCorrection[]` (optional) adds that side force, as a
fraction of the rotor's thrust by in-plane airspeed, toward the retreating side - left for a
counter-clockwise rotor. It is a force only, applied with no torque: it pushes the aircraft without
rolling it, so the lateral cyclic is left to the disc's own lean. The AH-64D's:

```cpp
sideForceCorrection[] =      //{in-plane airspeed kt, fraction of thrust}
{
 {  0, 0.0287}
,{ 40, 0.0616}
,{ 70, 0.0551}
,{ 90, 0.0621}
,{120, 0.0852}
,{140, 0.1131}
};
```

Fit it in the rig against the real aircraft: the hover bank (sideslip 0) and the ball-centered,
wings-level sideslip at a few airspeeds - one row per airspeed, each to its own target.
`python/dev/sidefit.py` solves the rows from the aircraft's targets file ("Fitting the whole
aircraft", below). The fraction is small - a few hundredths, about a tenth at high speed. A row far
outside that, or one that swings sign between speeds, means something else is carrying a side
force it should not: find that part, do not fit around it.

Set the magnitudes so hover trim sits where the pilot should hold it. Hover torque against
full-pedal authority decides it: full left at many times hover torque puts trim near centre,
however the map is shaped. `python/dev/forces.py` (the rig) solves hover trim at every collective
for a pack's config.

No map: the control is the key, as before. Cone angle, autorotation and control mixing read
the control itself, not the mapped key.

**Inflow is read along the thrust.** The descent and VRS law takes the rotor's axial speed in
the direction it is actually pushing. A main rotor always pushes up its mast; a tail rotor
pushes either way with the pedal, and its sideslip is read against whichever way that is.
Air coming down through a main rotor's disc - a climb, or the disc tilted into the wind - costs
the blades angle of attack: it comes off the collective the lift table is read at, so the pilot
pulls collective to get the lift back. The descent and VRS factor acts only in descent. A tail
rotor takes both through the factor.

**The disc tilts as one.** Cyclic tilts the whole disc and every blade's lift with it. Flap back
comes from the rotor's own state, with nothing to declare: the disc tilts aft with speed and
sideways with coning toward the advancing side (a counter-clockwise rotor right, a clockwise one
left - Padfield 4.2), taking blade pitch
as collective times 10 deg for every rotor. Each blade's own inflow, read along its lift in the
tilted, coned disc, changes its lift - the forward blade lifts more than the aft - and the pilot
holds forward cyclic against it. An aircraft that pitches or rolls moves its blades through the air
too, and that resists the turn. A main rotor's damping is sized by the lift that holds
`fitGrossMass` level, whatever the collective, so a stick turns the aircraft as fast in a climb as in level flight, and a rotor
pushed over until it has no lift still damps. It follows the air's density and the rotor's speed as the stick's lift does. It grows
with the g the rotor pulls over 1, most at 3.5 g, then falls off, so a hard pull at speed can dig in ("What each table does", the damping). A tandem's `lctSchedule[]` is longitudinal cyclic on that disc,
deg, - forward, + aft; the masts stay where `rotation[]` puts them.

**Cyclic authority fades with collective.** `cyclicFade[]` (aircraft level, beside `nrLimits[]`)
is {scale at the floor, collective at or below which the floor applies, collective at or above
which authority is full}. Core scales what the cyclic's lift tables give by it, linear between
the two collectives, so full authority at taxi power does not lift a wheel. It is for ground taxi
only: never set it for the stick's authority in flight. Core reads only the collective, though, so in
an autorotation the floor is what the cyclic's lift has. The UH-60 was flown so and it stays; the rig leaves the fade out
("Refitting an aircraft, start to finish", A). Required on an aircraft that declares `class Wheels` - without
it Core reports a config error and does not fade. Optional otherwise.

### Fitting the main rotor tables

Declare the fit's mid gross weight in the pack as `fitGrossMass` (kg, beside `nrLimits[]`). The fit pins that one
weight in forward flight; away from it Core adjusts lift for gross weight from this value, so a heavier aircraft
takes more torque at every speed and a lighter one less. Without it there is no adjustment, and above about
100 kt torque falls as weight rises. The adjustment is by weight over air density, against `fitGrossMass` at
sea level and 15 C, so thin air counts as weight: 18,000 lb at 6,000 ft and 0 C flies as 21,300 lb does at
sea level, its torque scaled by the density.

The main rotor's `liftCoefTable` and `dragCoefTable` are solved in `python/dev/airframe.py` - the
rig, the virtual wind tunnel. The rig is a 1:1 port of Core's force path (`fn_simpleRotor`, the
fuselage, every wing and the stabilator schedule), so it IS the rotor model: fit the tables
through it as it is written. Do not generate them from outside rotor theory, and do not change
the rig to make a fit work - if the rig and the SQF disagree, the SQF is right.

The UH-60 and the EC665 Tiger are fitted this way, at sea level (`python/dev/fits/uh60.txt`,
`python/dev/fits/ec665.txt`).

The tables have two axes and each gets its own shape. Down the rows, collective: the blade's
lift curve, which rises, peaks and stalls (step 4). Across the columns, airspeed: the standard
power curve, which every column is fitted to (step 5).

**1. Targets.** From the aircraft's performance data, at its mid gross weight, sea level, 15 C,
out of ground effect:

| Target | What it sets | UH-60 (18,000 lb) |
|---|---|---|
| OGE hover: torque, and the collective it should sit near | the collective shape's hover row | 81%, ~0.64 (lands at 0.606) |
| Heavier OGE hovers: weight and torque | the collective shape above the hover | 22,000 lb 105%; 23,500 lb 115% (the heaviest) |
| Max endurance: speed and torque | the power curve's sag | 68 kt, 44% |
| Max range: speed, from the performance data | where the drag starts to climb (step 6.3) | 129 kt |
| Cruise attitude: the main rotor's mast tilt, as nose-low pitch | the front fuselage drag | 3 deg nose low at 129 kt |

Every aerodynamic value that sets these trims is solved for them together - the rotor tables,
the front fuselage drag and the stabilator schedule - not one at a time. Values Core takes as a
convention stay as Core has them: the flap values keep their sign and are not fitting variables.

**2. Mass and centre of mass.** Load the aircraft to the target weight from its own
`helisim_mass.hpp`, the way `fn_massUpdate` does:

- The empty airframe: `emptyMass`, its arm `fsDatum - emptyMom / emptyMass`.
- The variant's default equipment. A part is fitted when its animation source's `initPhase`
  (from the vehicle's `AnimationSources`, the variant's own `ANIM_INIT` overrides first) is on
  the same side of 0.5 as its `installedPhase`.
- Crew in their seats, then troops or cargo; magazine rounds at `massPerRound`; fuel in each
  tank at its arm. Trim the fuel to land on the target weight exactly.

Then, with every arm `{right, forward, up}`:

    longCG = (emptyMass * fsDatum - emptyMom + sum(mass * arm.forward)) / gwt
    latCG  = sum(mass * arm.right) / gwt
    CoM    = [latCG, longCG, 0] - boundingCenter + comCorrection

Give the rig `--bc` (`boundingCenter vehicle player`, from the game) and `--cg` (the CoM above)
and it solves cyclic for zero pitching moment. Without them it only balances forces, at a
cyclic you hand it, and the pitch attitudes it prints are not the aircraft's.

Check the CoM against the game before fitting: load the aircraft as above, then read
`getCenterOfMass vehicle player`. Fit with the
game's value. The UH-60 at 18,000 lb reads [0.028, 1.787, 0.300]; the sum above gave 1.578, and
the logged attitudes matched only the game's.

**3. The stabilator - zero angle of attack at cruise.** An aircraft with a surface named
`stabilator` flies its `heliSimStabTable` in the rig, settled where `fn_wing` puts it.

At the cruise anchor the stabilator sits parallel to the airflow: zero angle of attack, carrying
no lift. In level flight that is parallel to the ground, so its incidence there equals the cruise
pitch attitude - and the cruise attitude is the main rotor's mast tilt. A mast tilted 3 deg
forward (`rotation[] = {-3, 0, 0}`) flies 3 deg nose low, and the stabilator reads -3 there
(negative is trailing edge down). The stabilator does not hold the attitude: a stabilator
trimming the aircraft with lift at cruise is fighting a rotor or airframe that is wrong.

The attitude itself comes from the force balance. The disc must lean forward far enough for its
thrust to pull against the airframe's drag, and the airframe follows the disc; with the rotor's
values as Core has them, the front fuselage drag sets how far. Solve it with the rotor tables
(step 5) so the cruise anchor trims at the mast tilt with the stabilator at that incidence. The
UH-60's front drag coefficient came out 0.928 at sea level.

`fn_fuselageFront` reads that table by `bmkhs_barAlt`. This step solves its 0 ft row and nothing
else; the rows above 0 ft are the altitude fit (step 7). The UH-60's, OH-6A's and EC665 Tiger's
are stand-ins (step 7, no chart) - their altitude is not fitted yet.

The nose sits at the mast tilt at max range speed, or at the attitude the data gives at another
speed - the fastest speed it gives one for anchors the most drag. Try each front drag with
`windtunnel.py --front <CD>`. The AH-64D's is 10 deg nose low at 130 kt (max range 120 kt). Only the front drag moves
for it - a stabilator schedule already vetted against the real aircraft is kept as it is - and
the attitude at every other speed is whatever the force balance then gives, so check it against
what the aircraft flies rather than fitting it: the AH-64D should come out near 5 deg nose low
at 90 kt.

Where the aircraft has its own schedule, keep it, as the UH-60 does. With none, it is rebuilt from the AH-64D's, the most complete stabilator schedule there is:
scaled about its -25 deg low-speed end so the cruise anchor's collective and speed read the
cruise attitude, which keeps its shape - trailing edge down at low speed against the rotor
wash, easing toward the incidence at speed. The speeds are the table's own, in its first row. Core had
14 written into it until 1.6.2, and the AH-64D's rows have 15 values, so above 57.5 kt each value
was flown at the next speed up: at 80 kt, 7.5 deg trailing edge down for 5.1.

**4. The collective shape - a blade's lift curve.** Down the rows, lift behaves like an airfoil's
lift against angle of attack: one straight line from collective 0 up to a peak, then a fall-off
as the blade stalls. Do not build it from offsets or an airfoil table - offsets put a step in
lift above a row, so a little collective buys a lot of thrust and torque stops answering density
and speed.

This step builds the HOVER COLUMN only - the 0 kt column of both tables. Every rig call is a
level hover at 0 kt, sea level (`density(0, 15)`), out of ground effect, at the fitting CoM.
Inputs: the hover points - weight and torque - from the lightest (the mid gross weight) to the
heaviest; the pack's current drag at collective 0; the peak collective `cp` (UH-60: 0.85).

Every hover point between the lightest and the heaviest gets its own drag row, so the more points
the data gives, the closer the hover torque follows it - give them all. The heaviest is the
peak: past it the blade stalls, so pick the most torque the aircraft can pull in a hover, not
its continuous limit, or the pilot runs out of collective at 100%. AH-64D: 18,000 lb 94%,
19,200 lb 100%, 20,260 lb 112%, 21,000 lb 125% (the peak).

If the aircraft's hover collective is known, solve `cp` to land it instead of choosing it:
`hoverColl` in the targets file takes the mid gross weight's hover collective and walks `cp` (a secant, starting
from `peak`) until step 4.4 puts that weight there. The peak sets the slope of the lift line,
so it alone decides where each lighter weight lands. AH-64D: 0.64 at 18,000 lb.

CL (`liftCoefTable`), hover column:

1. Rows: `0`, `cp`, and three fall-off rows evenly spaced from `cp` to 1.0 (UH-60: 0, 0.85,
   0.90, 0.95, 1.00).
2. Write the column in terms of the peak value `CLp`:
   `CL(0) = 0.106 * CLp`, `CL(cp) = CLp`, then `0.957 * CLp`, `0.883 * CLp`, `0.766 * CLp`.
   Collective 0 to `cp` is then one straight line; past `cp` the blade stalls.
3. Solve `CLp`: the rotor's thrust at collective `cp` must equal the HEAVIEST hover weight, plus
   0.1% so that weight still trims just below the peak (exactly at it, rounding can leave it a
   hair short and the trim fails). Repeat `CLp = CLp * (Wmax * g * 1.001) / thrust(cp)` until
   it settles, where `thrust(cp)` is the main rotor's vertical force from
   `airframe.Airframe(...).forces` at 0 kt, collective `cp`.
4. Trim each lighter hover weight in the rig (`trim6.py`'s six-axis trim, 0 kt, no sideslip). The collective it
   lands on is that weight's hover collective `ci` - it falls out of the line, it is not chosen.
   UH-60: 18,000 lb at 0.606, 22,000 lb at 0.762.

CD (`dragCoefTable`), hover column:

5. Rows: `0`, each hover collective `ci` from step 4 (ascending), `cp`, and the same three
   fall-off rows. The two grids are separate, so their rows need not match.
6. `CD(0)` stays the pack's own value - the torque at flat pitch, idle, does not move.
7. Solve `CD(ci)` for each lighter hover, and `CD(cp)` for the heaviest: trim each hover weight
   and repeat `CD = CD * torqueTarget / torqueTrimmed` for its row until every hover takes its
   torque (they couple, so iterate all together). Between rows drag runs in straight segments,
   which bend gently upward from one hover to the next.
8. Past the peak, the stall: `1.3 * CD(cp)`, `1.8 * CD(cp)`, `2.6 * CD(cp)` at the three fall-off
   rows, so full collective overtorques.

The UH-60's hover column:

| Collective | 0 | 0.606 (18,000 lb, 81%) | 0.762 (22,000 lb, 105%) | 0.85 peak (23,500 lb, 115%) | 0.90 | 0.95 | 1.00 |
|---|---|---|---|---|---|---|---|
| Lift | 0.0390 | (on the line) | (on the line) | 0.3677 | 0.3519 | 0.3247 | 0.2817 |
| Drag | 0.0078 | 0.0341 | 0.0446 | 0.0512 | 0.0665 | 0.0921 | 0.1331 |

Lift and drag are separate grids, so their rows need not match. Every airspeed column has this
same shape, scaled (step 6).

**5. The standard power curve.** Across the columns, torque against airspeed follows one
dimensionless shape - torque over the OGE hover torque, against airspeed over the max-range
speed. It is the mid gross weight line: a steep fall out of the hover as translational lift
builds, a flat bucket, then a hard climb as parasite power takes over:

| V / V_maxrange | 0 | .071 | .143 | .214 | .286 | .357 | .429 | .486 | .500 | .571 | .643 | .714 | .786 | .857 | .929 | 1.000 | 1.071 | 1.143 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TQ / TQ_OGE | 1.000 | .914 | .778 | .667 | .593 | .568 | .543 | .543 | .543 | .543 | .568 | .617 | .679 | .765 | .864 | 1.000 | 1.210 | 1.407 |
| UH-60 kt | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 68 | 70 | 80 | 90 | 100 | 110 | 120 | 130 | 140 | 150 | 160 |
| UH-60 TQ% | 81 | 74 | 63 | 54 | 48 | 46 | 44 | 44 | 44 | 44 | 46 | 50 | 55 | 62 | 70 | 81 | 98 | 114 |

Three set points place it for an aircraft: OGE hover torque `TQh`, max endurance (`Vme`, `TQme`)
and max range `Vmr`. The standard's own max range is where its torque is back to `TQh` - not true
of every aircraft (the UH-60's curve is back to its hover torque at 140 kt; its max range is
129 kt), so with your own curve take max range from the data. With
`S(x)` the standard row above and `x = V / Vmr`:

- Sag: `r = TQme / TQh`. Between the hover and max range (`x <= 1`) the curve deepens or
  flattens toward its floor in the same shape: `S'(x) = 1 - (1 - S(x)) * (1 - r) / (1 - 0.543)`.
  Past max range it keeps the standard: `S'(x) = S(x)`.
- Bucket position: the standard's bucket sits at `x = 0.486`. If `Vme / Vmr` differs, move it
  there by stretching the speed axis in two straight pieces, `0 -> 0.486` onto `0 -> Vme/Vmr` and
  `0.486 -> 1` onto `Vme/Vmr -> 1`.
- Torque target at any speed: `TQ(V) = TQh * S'(V / Vmr)`.

Placed with the UH-60's 18,000 lb points (`TQh` 81%, `Vme` 68 kt at 44%) and `Vmr` 140 kt, where
its curve is back to hover torque, this gives back its curve exactly. The UH-60 is fitted to its
own curve (`curve`) with its max range, 129 kt.

**The aircraft's own curve.** When the performance data gives the whole curve at the mid gross
weight, fit to that instead - it is the aircraft, the standard is only a shape for when you have
three points. `curve` takes it as `kt:torque%` pairs in place of `maxEndurance`, and every column is
fitted to it as written. It must start at 0 kt on the first `hover` point's torque.

- Give max range with it, `maxRange`, from the data. Without it, it is read off the curve where torque
  climbs back to the hover's - the standard's definition, and wrong for the AH-64D: 135.6 kt
  read, 120 kt real.
- Every point becomes a fitted column. Give every 10 kt the chart has; a speed it skips is
  filled in its shape - the AH-64D's 10 kt is 89.4%, the standard's share of the 0 to 20 kt fall.
- **End the curve at the fastest speed the aircraft is fitted to. Nothing extrapolated goes in it** (the pack author,
  2026-12-26). The AH-64D's ends at 130 kt, 85%. The speeds past it are table columns, not targets: `--extra-cols 140 150 160 180`
  continues the lift from the last two fitted columns, and `ratefit.py` gives them the last fitted column's cyclic. With 140 kt in
  the curve the fit ran out of left pedal there, and the whole cyclic stopped on it (fits/ah64d.txt 34).

**6. Solve the airspeed columns.** The hover column (step 4) is scaled into every other column:

1. Columns, in kt: one at each power-curve speed, plus one past the end at 180 kt. Core reads any
   column set. UH-60: 0, 10, 20, 30, 40, 50, 60, 68, 70, 80, 90, 100, 110, 120, 130, 140, 150,
   160, 180.
2. Each column `k` is the hover column times two numbers: `CL(row, k) = sL[k] * CL(row, 0)` and
   `CD(row, k) = sD[k] * CD(row, 0)`, every row but drag at collective 0 (step 6.6). The hover
   column has `sL = sD = 1`.
3. `sD` is set, not solved - a collective is a torque, so a pilot holding collective holds
   torque through an acceleration. With `xe = 40/140` of max range (translational lift in):
   - through ETL, `V <= xe * Vmr`: `sD = 1 - drop * (TQh - TQ(V)) / (TQh - TQ(xe * Vmr))` -
     torque at a held collective falls by `drop` in the power curve's own shape (UH-60: 0.05);
   - from ETL to max range: `sD = 1 - drop`, flat;
   - past max range: up in a straight line to `top` at the last curve point. The stall caps
     every column's torque at what its drag gives at the peak collective, so `top` is whatever
     puts the top of the curve just below that: `1.03 * TQ(last) / TQ(peak hover)`, never less
     than 1. In forward flight the stall comes a little before the peak collective, so if the
     last column still falls short the tool raises `top` by the shortfall and solves again, and
     says so. UH-60: 114% against a 115% peak, `top` 1.02. AH-64D: 133% against 125%, `top` 1.10,
     raised to 1.15.
4. `sL` is solved: at the mid gross weight, sea level, 15 C, level flight at the column's speed,
   `trim6.py`'s six-axis trim, must take `TQ(V)` from step 5. Drag fixes which collective gives that torque;
   lift decides whether that collective holds the weight - more lift, less collective, less
   torque. Solve each column by bracketing `sL` (a trim that fails is past the stall: too little
   lift), lowest speed first with the columns above riding along, then repeat passes over all
   columns until none moves. The power curve's sag is carried by collective: UH-60 0.606 in the
   hover, 0.331 in the bucket, 0.812 at 160 kt.
5. The extra columns (`--extra-cols`, default 180 kt alone): `sL` continues the line through
   the last two fitted columns; `sD` repeats the last.
6. Drag at collective 0 is not scaled by `sD`. Full-down collective is flat pitch's idle torque
   in the hover and next to nothing once air moves through the disc - if it stays at the idle
   torque, a power-on autorotation never lets the rotor overrun the engines and the needles
   never split. Torque is the coefficient times a constant that airspeed does not enter, so
   `CD(0, k) = CD(0, 0) * z(V)`, with `z` from the table below, flat past 60 kt. Tail rotors do
   not autorotate and keep their own rows.

   | kt | 0 | 10 | 20 | 30 | 40 | 50 | 60+ |
   |---|---|---|---|---|---|---|---|
   | `z` | 1 | 1/2 | 1/4 | 1/6 | 1/12 | 1/18 | 1/36 |
   | AH-64D, % per engine | 18 | 9 | 4.5 | 3 | 1.5 | 1 | 0.5 |

   Lift at collective 0 balances the rate of descent in an autorotation, and `autoTorque` spins
   the rotor up. Set `autoTorque` at `fitGrossMass`, the aircraft's autorotation speed, level, the
   collective full down, the cyclic holding the speed. Nr settles above the normal band, about
   1.15 (past the maximum is fine), and the pilot holds it with the collective.
7. Round to four places and write both tables: CL rows from step 4.1, CD rows from step 4.5, the
   columns above.

The UH-60's fit landed every power-curve point within 0.2%, and holding 0.58 collective gives 73.3%
from 40 to 140 kt. `rotortables.py --etl-drop` sets the drop. The table's columns are the rotor's
disc-plane speed, not the airspeed - the rig reads the trimmed velocity in the disc's own plane.

**Running steps 4 to 6 - `rotortables.py`.** One command does the hover column (step 4), the power
curve (step 5) and every airspeed column (step 6), through the rig, with the pack's own config.
Everything it fits to is in the targets file ("The targets file", below):

```
set BMKHS_CONFIG=<pack>\config\bmkhs_config
python python/dev/rotortables.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from <kt> --log <file>
```

Every aircraft's fit is kept in `python/dev/fits/<aircraft>.txt`: where its pack lives, the exact
command, and everything the run printed. When you fit or refit an aircraft, write its record there
in the same commit as the pack's tables, so a fit can always be rerun and its targets are never lost.

| From the targets file | What it takes | Default |
|---|---|---|
| `bc`, `cg` | `boundingCenter vehicle player` and the fitting CoM (step 2), model space. | - |
| `hover = W:TQ ...` | OGE hover points, sea level, 15 C: weight (kg, or lb with an `lb` suffix) and torque %. The lightest is the mid gross weight, the heaviest the peak. | - |
| `curve = KT:TQ ...` | The aircraft's own power curve at the mid gross weight (step 5). | - |
| `maxRange` | Max range at 0 ft. Without it, it is read off the curve (step 5). | - |
| `maxEndurance = KT:TQ` | Max endurance, with `maxRange`, to place the standard curve when there is no `curve`. | - |
| `peak` | The peak collective `cp`. With `hoverColl`, only the first guess. | 0.85 |
| `hoverColl` | The mid gross weight's hover collective: solves `cp` to land it (step 4). | - |

| Option | What it takes | Default |
|---|---|---|
| `--log FILE` | The file every write to the pack is logged to. Required. | - |
| `--etl-drop F` | How far torque at a held collective falls through ETL (step 6.3). | 0.05 |
| `--peak-margin F` | Thrust at the peak over the heaviest hover weight. | 1.001 |
| `--extra-cols KT ...` | Columns past the curve's last point, extrapolated rather than fitted (step 6.5). The AH-64D's: 140 150 160 180. | 180 |
| `--wings-level-from KT` | Below it the trims hold no sideslip, from it wings level, as `trim6.py`. | 40 |

It does not touch the front fuselage drag: `drag_trim.py` fits every row of it (step 7). Its hover starts from the pack's own
`dragCoefTable`, so the pack needs a real one there before the first run: far too much drag runs the tail out of pedal.

Every trim is `trim6.py`'s six-axis one: the pedal, both cyclics and the bank or sideslip are
solved. On the AH-64D, 2026-12-18, its torque and `trim6.py`'s agreed within 0.1% at the eight other
speeds `trim6.py` prints (0, 20, 70, 90, 100, 120, 130, 140 kt, 18,000 lb); at 40 kt rotortables trimmed at 62.1% and `trim6.py` did not trim (63.8% when it stopped). Until 2026-12-18 it trimmed only
pitch, collective and fore-aft stick with the pedal at 0, so the tail's power was zero pedal's,
not the solved pedal's. The AH-64D's new tail showed it: rotortables 94% in the hover, `trim6.py`
101.5% (fits/ah64d.txt 27).

It prints, in order: max range; each peak tried, with `hoverColl`; the hover collectives; every
column as it is solved; then the written (rounded) tables flown against every curve point, every
extra column and every hover. It writes both tables into the main rotor's class of
`helisim_simpleRotor.hpp` on every run, through `hpp.write_table`, and logs every cell that changed,
old and new, to `--log`. A fit with problems is written too, its problems listed after, exit 1.

**When it fails, it says so.** Every column prints a line with its torque and time as it is
solved, so a slow one shows. Anything that misses or does not converge - a column that cannot
reach its torque, a secant out of steps, a written point or hover off by more than 0.5% (1% for
a hover) - prints `FAILED:` at once with what it got. The run ends with either `Fit OK` or a list
of every problem and exit code 1. Every loop is bounded, so it cannot sit there indefinitely.

A column that falls short of its torque at the stall edge has its drag raised, with every column
above it, by its shortfall and the top margin, then solved again (at most 4 times). A column
proven out of reach is not solved again until its drag scale changes. "At the stall edge" means
the trim stopped converging - check the collective before reading it as blade stall.

A plain fit takes under a minute (the AH-64D's, 29 s on 2026-12-19). `hoverColl` reruns the hover
column for each peak it tries, so expect a few minutes; once it has answered, put the peak in
`peak`. A failing trim costs about 50 times a good one, so a column that takes many seconds is
fighting the stall.

The AH-64D's inputs are in `python/dev/fits/ah64d_targets.txt`:

```
hover = 18000lb:94 19200lb:100 20260lb:112 21000lb:125
curve = 0:94 10:89.4 20:82 30:72 40:62 50:54 60:50 70:48 80:49 90:52 100:56 110:63 120:72 130:85
peak  = 0.766
```

Its first fit found the peak with `hoverColl` 0.64.

**7. Altitude - the front drag rows above 0 ft.** Steps 3 to 6 are the sea level fit. It is the
baseline, and nothing in this step moves it. `fuselageFront`'s `dragCoefTable[]` is read by
pressure altitude: its 0 ft row is step 3's, and the rows above it are how the aircraft is fitted
away from sea level.

Solve each row above 0 ft against the aircraft's max range chart at `fitGrossMass`: the front
drag coefficient at which, at that pressure altitude, level flight at the chart's max range speed
takes the chart's max range torque. A row serves every temperature, so take the mean across the
chart's FATs.

Judge the result where the aircraft can fly: max range speed and torque, and the speed where
torque runs out - the lower of 100% and dual engine max torque available. A chart torque above
that limit cannot be reached and is not a target.

The AH-64D (18,000 lb, its `TASTable` max range points): 1.247 at 0 ft, then 1.502, 1.589, 1.715
and 1.912 at 2,000, 4,000, 6,000 and 8,000 ft. From 2,000 to 8,000 ft max range lands within
3.5 kt of the chart at every FAT but -40 C at 2,000 ft (4.9 kt), and the speed where torque runs
out within 9 kt. Away from `fitGrossMass` the rows cost: at 15,000 lb torque runs out 6 to 25 kt
early.

`python/dev/drag_trim.py` does it, every row, 0 ft included, from the targets file's max range lines
("The targets file", below): at each `maxRangeAlt`, the front drag coefficient at which level flight
at that altitude's max range speed takes that altitude's max range torque, within 0.005.

```
set BMKHS_CONFIG=<pack>\config\bmkhs_config
python python/dev/drag_trim.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from <kt> --log <file>
```

Each altitude is flown only at itself, so each row is solved by itself: a secant on its coefficient
from the pack's own, three decimals as the pack holds it, a status line for every try. It writes
`fuselageFront`'s `dragCoefTable[]` in `helisim_fuselage.hpp` on every run, logged cell by cell to
`--log`, and prints the table as written beside each target. A row that misses is written as
reached, listed after, exit 1. Add the run - its command and output - to the aircraft's record in
`python/dev/fits/`.

The AH-64D, 2026-12-19 (18,000 lb, 15 C, 110 s): 1.309, 1.414, 1.484, 1.700 and 1.904 at 0, 2,000,
4,000, 6,000 and 8,000 ft, every row within 0.2 torque points of its target (0 ft: 77.2% at 124 kt;
each row above, its shares of both). NOT FLOWN.

For the speed where torque runs out, sweep that altitude and temperature (`airframe.py sweep
--pa --fat --gwt`, step 9) and read where torque crosses the limit.

A refit of the sea level drag (step 3) leaves these rows as the pack has them: solve them again
after it. Before 1.6.0 `rotortables.py` wrote its sea level drag into every row, so a pack fitted
with `--cruise-pitch` before then has a flat front table and flies fast at altitude.

No max range chart for the aircraft? Then the rows above 0 ft are stand-ins, not a fit. Raise the
0 ft row as the AH-64D's fitted rows rose over its own 0 ft row when `fits/uh60.txt` and
`fits/oh6a.txt` took them (2026-12-01): 1.247, 1.508, 1.600, 1.729, 1.931 - x1.209, x1.283, x1.387
and x1.549 at 2,000, 4,000, 6,000 and 8,000 ft - each written to 3 decimals. These are not the
AH-64D rows quoted above (1.502 to 1.912). Say in the pack's comment and the record that they are
stand-ins, and sweep them as those records do: `airframe.py sweep --pa --fat 20 --gwt <fitGrossMass>
--bc --cg` at each height, recording the speed at the max range torque of the standard curve (the
`maxRange` speed's torque). A refit of the 0 ft row (step 3) moves them: raise the new row the same way.
Replace them with a `drag_trim.py` solve when the chart is in hand.

**8. Control mixing.** Where the aircraft's mixing unit is published, its gains are the mixes,
and refitting these tables does not move them. Map each one through the real travels (see
"Control mixing"). The UH-60's come from its mixing unit's: NASA CR-166309 and TM-85890, worked in the
pack's `ControlMixing` and `python/dev/fits/uh60.txt`. Its collective to yaw is the exception, solved so pedals centered hold
an OGE hover at the weight the pack author gives, 18,250 lb (2026-12-26): keep the row's value at collective 0, change the one at 1, run
`tailfit.py`, read the hover's pedal with `trim6.py --kt 0 --gwt <kg>`, and again until it is 0. Then the order from step 6.

With no published mixing, the collective mixes (`CollectiveToYaw`, `CollectiveToRoll`,
`CollectiveToPitch`) are the hover trims of these tables, so they change with them. Regenerate
them with `forces.py` at the same CoM and a compensation fraction (0.8 leaves the pilot holding
some left pedal with power):

    python python/dev/forces.py --cg X Y Z --gwt KG --fraction 0.8

Its pedal mixes come from the tail rotor; they move only if its tables did.

**A canted tail rotor: when collective to yaw carries the hover, the pitch has to follow it.** The cant pushes the nose down with every bit of tail thrust, 22.5 kNm on the UH-60, all of it in the hover. With the pedals centered by the
mixing, pedal to pitch adds nothing against it, and the hover took 0.47 aft stick: on the keyboard, keys centered, it went over on its nose at lift-off (2026-12-26). Add a collective to pitch row that puts a centered stick on the hover
at the weight the yaw row is solved for, and fade it with `airspeed[]` as the tail unloads. Solve the two rows together, then refit. **After any change to the mixing or the tail, read the stick in the hover, not the pedals alone.**

An aircraft without mechanical mixing - the AH-64D has none - declares no `ControlMixing`, and
this step does not apply.

**9. Check.** The written tables are rounded to four places: sweep again with the written
values, not the solver's. The fit is sea level; sweep at altitude (`--pa`, `--fat`) to see what
it does there. `replay` flies the log in the air it recorded - its `baroAltFt` and `fatC`. A trim that reports `NO` at collective 1.0 past the cruise anchor may
be the solver's starting guess, not the aircraft: the command line starts `trim` at pitch -1,
collective 0.6, cyclic 0, and a sweep starts each speed from the last one's answer. Start it from
the cruise anchor's trim before believing it:

```python
import airframe as A
af = A.Airframe(bc, cg)
t = A.trim(af, kt / A.MPS_TO_KNOTS, gwt, A.density(0, 15), 0, solveCyc=True,
           guess=(cruisePitch, cruiseColl, cruiseCyc))
```

Then fly it with the flight log on and `replay` the log through the rig.

```
set BMKHS_CONFIG=<pack>\config\bmkhs_config
python python/dev/airframe.py trim  --kt 140 --gwt 8165 --bc 0 0 0 --cg 0.028 1.787 0.300
python python/dev/airframe.py sweep --gwt 8165 --bc 0 0 0 --cg 0.028 1.787 0.300
python python/dev/airframe.py replay <Arma3.rpt> --gwt 8165
```

These tables are one part of the aircraft. They are fitted in the pitch plane - weight, drag and
torque - and say nothing about the pedals, the sideslip, the rates or whether the aircraft is
stable. On Core's rigid body, go on to the next section.

### Refitting an aircraft, start to finish

The whole job on one aircraft, from a pack on an older Core to one that has been flown and accepted. **This is the standard: every
aircraft is brought to it this way** (the pack author, 2026-12-27). The method carries over, the numbers do not: the author gives the rates, the
tools solve the rest. "Fitting the main rotor tables" (above) and "Fitting the whole aircraft" (below) hold each tool's detail: read both before starting.

**The UH-60 is the worked example**, flown and accepted 2026-12-27, "we are there". Its record is `python/dev/fits/uh60.txt`, its printouts and tables the pack's
`logs/standard_2026-12-27`. The airframe (B) is the OH-6A's, `python/dev/fits/oh6a.txt`; "record 18" below is item 18 of that file's AFTER THE FLIGHT.

**What the aircraft has to do when it is done:**

- The stick answers the same at every airspeed, forward and aft, left and right (`ratefit.py`).
- Full pedal has the hover turning against the torque at the author's rate one second later. The response fades smoothly with speed, no sudden drop, and a climb leaves pedal in hand (`tailfit.py`).
- A held pedal key eases into its rate and holds it. Let go, the nose stops and stays. A tap turns it 1 deg.
- The cyclic works with the collective on the floor. In an autorotation at any speed, aft stick brings the nose up.
- Air coming up through the rotor in a descent or a flare raises its lift, which slows the descent and lets the pilot cushion the landing, and it speeds the rotor up. It never throws the nose.
- A hard banked pull digs in: past about 2.5 g the nose keeps coming, more with every g, and never all at once.
- It trims at every speed up to VNE, on the chart's torque.

**Rules for the job:**

- **I WILL NOT STOP UNTIL AN ENTIRE TUNING PASS IS COMPLETE.** (The pack author, 2026-12-18.)
- **One aircraft at a time**, finished before the next is opened.
- **Finish the airframe before the first table.** Every table is solved through the panels, hubs, center of mass, inertia and
  cone. Change one of those and every table is refitted from the top. The OH-6A's were, three times.
- **Fit on the pack's own files.** Paste a table into the pack and run the tools on it. No copies of the config and no throwaway scripts:
  their numbers describe an aircraft nobody flies.
- **Start from numbers that have flown**, never from a guess or another aircraft's. For the cyclic that means fitted tables that trim at
  every speed. One number in every cell flies, but it is not a fit: started from it, the AH-64D's cyclic would not solve (its record, 31 and 32).
- **Take the steps in the order they are written, from step 1**, and start from the last build the author liked. Its tables, mixing and gains are saved in the pack's logs first, so it can be gone back to.
- **One change to a flight, and lock an axis the moment the author says it is right.** The UH-60's damping flew alone, then the tail with its gains, then the foot and the taps, then the heading hold.
- **A stronger control needs everything that uses it looked at:** the mixing, the SAS, the holds, the keys and every auto pedal row, each tested in its own regime.
- **Do not fit to a speed past the aircraft's data.** It is extrapolated ("Fitting the main rotor tables", step 5).
- **A tool that stops is not run again hoping for another answer, and not changed to get past it.** Say what it stopped on: the speed, the control that ran
  out, the numbers. The tools, the targets and this order are the pack author's to change. Changing one takes their go on the exact change.
- **What the pilot feels beats what the rig says.** When the two part, the measurement is suspect first. Put the flight's own seconds through the rig before saying what caused something.
- **Say what a rate is every time:** deg/s, the SAS off, at the fit weight, the stick's near the trim or the pedals' one second after full pedal ("How the author gives a rate", below). In the targets, the records,
  the comments and every word to the author. A rate read any other way is not written down.
- **Work from known to unknown.** Put the flown numbers on the new Core and run the process on them as they stand first. What goes wrong
  there belongs to the aircraft or to Core; what goes wrong after a change belongs to the change. Bring the airframe's changes (B) in after
  that, checking each. Any table fitted before the airframe is finished is fitted again. The AH-64D's inertia, cone, scales and drag went
  in together first, and nothing said which of them moved its torque (its record, 15).
- **The rates and which source wins are the pack author's to choose.** Ask. Do not pick.
- **Once the author says go, build it and fly it.** A number the rig misses goes in the report as one line. It does not hold
  the build. The flight is the verdict.
- **The fit is all of D or it is not done.** A new cyclic on the old rotor and tail is half a fit, however well it flies, and the
  report says so in its first line. The OH-6A was built and flown after step 3, with 87% torque at 130 kt for the chart's 71
  (record 18). Running the rest took two rounds (record 20).
- **Before taking a change out of Core, list everything else its commit did.** The OH-6A's damping was taken out along with a
  formula that was being put back, and it took two flights to find out (records 15 to 17).
- **Have the work checked.** Core comes with a guide enforcer, `.claude/agents/guide-enforcer.md`, a Claude Code agent that holds
  the work to this guide and to your own rules and answers PASS or FAIL. Call it before each step, before each write to a pack and
  before reporting a result. In Core's folder Claude Code finds it by itself. From a pack's folder, have an agent read that file, and
  give it the paths to Core and the pack.

#### A. Bring the pack to Core 1.6.2

| Where | Change | Why |
|---|---|---|
| Main rotor | `pitchLiftCoef` and `rollLiftCoef` out, `pitchLiftCoefTable[]` and `rollLiftCoefTable[]` in. Put the pack's old number in every cell to begin with: the formula is the same, and it flies as it did. It is not a fit, and not a start for one. Rows -1, 0, 1; columns 0, 20, 40, 70, 90, 100, 120, 130, 140 kt or the aircraft's own range | Core no longer reads the two numbers. Without the tables the stick only tilts the disc, and Core logs it |
| Tail rotor | `controlMap[]` out, when `tailfit.py`'s rows go in | The rows carry the whole shape |
| Both rotors | `reacTqScalar` 1.00 | The airframe gets the rotor's full torque. At half of it the tail is fitted to half the job |
| `helisim_mass.hpp` | `inertia[]`, `inertiaProducts[]`; `useCoreRigidBody = 1` in `class BMKHS_HeliSim` | The fits are flown on Core's rigid body |
| Beside `nrLimits[]` | `fitGrossMass` | The weight the tables are fitted at |
| `gndEffValue` | new = 1 + (old - 1) / (1 - hub height on its gear / rotor diameter) | Ground effect is by the rotor hub's height, the center of the disc. The AH-64D: hub 3.751 m up, disc 14.63 m, 1.225 to 1.303 |
| `helisim_flightControls.hpp` | `rateCommandPitch[]`, `Roll[]`, `Yaw[]` out; with wheels, `autoPedalTaxiRate` | A held key and full mouse travel ask the rotors' `pitchRate`, `rollRate` and `yawRate`, a tap a quarter of it (`RATECMD_TAP_SHARE`). `autoPedalTaxiRate` is what a held pedal asks on the wheels, 20. Without a rate that axis does nothing on the keys, and Core logs it |
| `helisim_flightControls.hpp`, required on skids | `autoPedalCollective[]`, {pedal per unit of collective in the hover, kt it has faded out by} | Auto pedal's foot moves with the collective, on the skids, at the pickup and slowing into the hover. Without it the foot waits for the nose, and on skids stays at neutral until they are off the ground, and Core logs it. How to choose it: "Tuning auto pedal from a flight", below |
| `helisim_flightControls.hpp` | `pidRateCommandPitch[]`, `Roll[]`, `Yaw[]`; `pidAutoPedalAero[]`'s third value resized | Keyboard and mouse fly from them. On the rigid body the third value is pedal per deg/s of yaw rate: an old 0.1 puts the pedal on its stop in a turn (record 11) |
| Wings | One surface each side of the aircraft, not one across both | A surface acts at one point, so one across both sides does not resist roll |
| `heliSimStabTable[]`, with a `stabilator` | A first row of speeds, `{"A/S", 30, 40, ...}` in kt, one for each value in the rows under it | Core took the speeds from its own list of 14 until 1.6.2. Without the row the stabilator sits at 0 deg, and Core logs it |
| Wings, fins, fuselage sides | Check every scale and area again | Core 1.6.2 measures swept panels right; before, the OH-6A's upper fin read 12% too big |
| Anything that draws the stick or pedals | Call `bmkhs_fnc_inputFromTrim`, held to -1 to 1. `bmkhs_fnc_inputGetInterp` is gone | The trim plus the input. The old sum draws the wrong position |
| Main and tail rotor | `rateClass` beside `fitGrossMass`; `pitchRate` and `rollRate` in the main rotor, `yawRate` in the tail | The turn rates the tools tune to, deg/s, and the class Core compares them with in the RPT ("How the author gives a rate") |
| Targets file | `rateYaw`, `rateYawBy`, `pedalCurve` | The pedals' response at speed and where the hover's has eased to it, tool settings, and level flight's pedal ("Fitting the whole aircraft") |

**`cyclicFade[]`, on an aircraft with wheels,** is for ground taxi: it keeps the stick from lifting a wheel. Core reads only the collective, so it halves the cyclic's lift in an autorotation too. The UH-60's was flown so, "like a dream",
and it stays as it is (the author, 2026-12-27). The rig leaves it out: a rate the tools print with the collective down is about double what is flown.

#### B. The airframe, part by part

Do these in order, with a source for each number. Say in the pack's comment where it came from.

**1. Positions.** `fm.p3d` is the file of record for every surface, hub, mast, datum and CG limit. The flight model follows it and the
manuals' stations, not the game's 3D model: the OH-6A's 3D model has a longer tail than the aircraft. Check `fm.p3d` against the
manual's stations part by part and write the differences down (record 7). Moving the placement moves the hubs, datum, limits and
every mass arm with it (section 8 of the surfaces, above).

**2. The mast and the angles.** Draw the fuselage level and lean the mast in `rotation[]` by what the manual gives (the OH-6A: 3 deg
forward). A report's pitch angles are about its own reference line. If `fm.p3d` is drawn with that line level, use them as printed;
do not take the mast's lean off them as well.

**3. Mass, center of mass and inertia.** Load the aircraft to the target weight and read `getCenterOfMass` ("Fitting the main rotor
tables", step 2). Take the inertia from flight test or a report where there is one (the OH-6A: NASA CR-3144, 1,186 / 415 / 934 kg m2
pitch, roll and yaw, product 127), from the geometry LOD where there is not.

**4. The cone.** `coneAngle` is degrees at full collective; Core flies it times the collective. Never carry one over. Work it out in
the hover:

    cone, deg  = deg((blade lift x 0.75 R - blade weight moment) / (flapping inertia x rotor speed^2))
    coneAngle  = cone / hover collective

The OH-6A: 2,447 N a blade at 0.75 x 4.015 m, less 148 Nm of blade weight, over 63.49 kg m2 x 50.68^2 is 2.54 deg; over 0.686 of
collective, 3.7. It had the Bo 105's 12, and the air through those coned blades held the nose up with 3,120 Nm at 100 kt (record 6).
**A nose too high in cruise is the cone or a surface, not the front drag.** Do not turn `coneAngle` to place the nose either.

**5. Stabilizer and fins.** The airfoil table is an endless wing's, 0.110 of lift coefficient per degree. A short wing gives less. Put
both the area and the short span into `dynPressureRatio`:

    dynPressureRatio = (real area / fm.p3d area) x AR / (AR + 2)         AR = span^2 / area

| OH-6A | Real / panel area, m2 | AR | Scale |
|---|---|---|---|
| Stabilizer | 0.678 / 0.792 | 3.84 | 0.560 |
| Upper fin | 0.328 / 0.391 | 4.35 | 0.575 |
| Lower fin | 0.139 / 0.158 | 2.67 | 0.505 |

It is an estimate: no source is recorded for AR / (AR + 2), and the scale cuts the drag and the stall lift as much as the slope. Left at
full size the surfaces make the nose too stiff, so the same rate takes more stick and pedal: the OH-6A's stabilizer first gave 730 Nm per
degree at 100 kt where NASA's whole aircraft has about 16. It is still far stiffer than NASA's, about 254 after the refit. If the
tail sits in the rotor's or fuselage's wake and there is data for it, multiply that in too.

- **Airfoil:** what the real surface is. The generator writes a cambered 4418 for fins; the OH-6A's is symmetric, `NACA 0012`.
- **Cant and incidence** are drawn in `fm.p3d`. A canted stabilizer also makes yaw: 25 deg of cant on the OH-6A is where its yaw swings
  with pitch came from (record, the 07:15 flight).
- **A fin whose halves differ** is split, `verticalFinUpper` and `verticalFinLower`, so each has its own scale.
- **Every surface goes through `bmkhs_fnc_aeroSurfaceGroup`.** No surface gets code of its own.

**6. The fuselage.** Three sets, each tuned to the aircraft:

- **Front** (`dragCoefTable[]`): drag only. The 0 ft row puts the nose at the mast tilt at max range speed, or at the attitude the data gives at another speed (`windtunnel.py --front <CD>`), the rows
  above it from the max range chart (`drag_trim.py`). When the panels change, keep coefficient times area: the OH-6A's went 0.265 on
  2.086 m2 to 0.238 on 2.326. It does not fix a nose that sits wrong for another reason.
- **Top** (`coefTable[]`): Padfield's table is a general fuselage. Inside 10 deg a slim cabin and boom lifts almost nothing (NASA
  TN D-1363, model B), so the OH-6A has {10, 0.006, 0.009} there.
- **Side** (`coefTable[]`): two points from the aircraft. At 90 deg, the extra bank it holds in sideward flight: 6.25 deg at 35 kt and
  2,170 lb is 1,051 N, over 198.6 Pa x 6.828 m2 about 0.77. Near 0, the report's side force per degree of sideslip, less the fins'
  and the canted stabilizer's share. Scale Padfield's shape between them.

**7. What is left alone.** The disc's tilt limits (`pitchFlap*`, `rollFlap*`) stay as they are; they are not fitting variables.
`autoTorque` is set by flying autorotations, not by a tool. Read the rotor's speed with the collective down beside `nrLimits[]`. The OH-6A's:

| `autoTorque`, per fpm | Flown, collective down | Rotor, % | Then |
|---|---|---|---|
| 0.0279 | 2026-12-16 04:48, from 68 kt, to 3,700 fpm | 99.3 to 103.4 | 10% more |
| 0.0307 | 2026-12-16 06:24, 61 to 28 kt, to 3,970 fpm | 99.4 to 104.1 | 30% more |
| 0.0399 | The AH-6J in DCS, on the same flight model, 2026-12-16 07:22, 76 to 15 kt, to 3,300 fpm | 99.3 to 104.6 | |

#### C. The targets

Fill in `python/dev/fits/<pack>_targets.txt` ("The targets file", below), one weight and one day. Put the source, with its page, beside
every number. Then, with the pack's author:

| Key | What to settle |
|---|---|
| `pitchRate`, `rollRate` | How strongly the aircraft answers the stick, near the trim, brought to full stick, deg/s, the SAS off, at the fit weight, the same at every airspeed: the author's numbers |
| `yawRate` | How fast the hover is turning AGAINST THE TORQUE one second after the pedal goes to its stop, OGE, at the fit weight, the SAS off: the author's number, or what leaves the pedal they ask for at the weight they name |
| `rateYaw`, `rateYawBy` | **Not asked for**, and left out where the pedals that flew fade well, as the UH-60's. The curve defines the fall-off over speed (the author, 2026-12-26). `rateYaw` is the pedals' response at speed, a tool setting: start from what flew, and raise it if a climb runs short of pedal. The hover's falls to it along the pedal curve, there at neutral. `rateYawBy` only with it, where the hover is about centered |
| `pedalNeutral` | The airspeed, kt, level flight has the pedals at zero: the author's number |
| `pedalCurve` | The pedal in level flight by airspeed: neutral, then the next defined speed past it, `90:0 140:-0.25`, with the author's points between if they give any ("Setting it up, on every aircraft") |
| `curve` | The power curve, ending at the fastest speed that is data and not extrapolated |

A report's rate is often for one inch of control. Check before using it as full control. Run every tool with the same
`--wings-level-from`, 40: the aircraft is flown ball centered, so it is fitted ball centered.

#### D. The fit, in order

Set `BMKHS_CONFIG` to the pack's `config\bmkhs_config`, run from Core's folder, and give every tool `--targets`. Paste, then run the next.

| | Run | Paste | It is right when |
|---|---|---|---|
| 1 | `windtunnel.py`, `trim6.py` | nothing | You have the starting numbers on record |
| 2 | `ratefit.py --check`, `tailfit.py --check` | nothing | You have the turn rates at full stick and full pedal as they are, full aft with the collective dropped, and the pedal |
| 3 | `ratefit.py` | both cyclic tables | `--check` is within 5% of `pitchRate` and `rollRate` each way at every speed (the UH-60: 78 to 83 for 80). The autorotation check (E) is read and reported, not passed or failed: the UH-60's came out 5 to 13 deg/s under step 2's from 70 kt up, and flew. The rate a second after full stick is printed under it: it goes on record, nothing is fitted to it. If a speed loses its trim on the way to a rate far from the start's, fit a rate partway first, steps 3 to 7 until settled, then go to the author's rate from step 3. The UH-60 went to 60 in pitch, then 80 |
| 4 | `rotortables.py` | main `liftCoefTable`, `dragCoefTable` | `Fit OK`, and `trim6.py` shows the chart's torque at every speed |
| 5 | 3 and 4 again | the same | Nothing moves past the third decimal. Finish each round on the rotor. The OH-6A settled in two rounds, the third printing the same cells (record 20); the AH-64D in five. One cell that keeps wandering inside the tool's 5% is not chased (its aft stop at 130 kt) |
| 6 | `sidefit.py` | `sideForceCorrection[]` | The rows are a few hundredths and keep one sign. If they swing sign, leave it out and write that down (the OH-6A). |
| 7 | `tailfit.py` | tail `liftCoefTable`, `dragCoefTable` | Every speed trims on `pedalCurve` (the power curve's pedal without one), zero pedal leaves nothing over on the ground, full pedal has the hover turning at `yawRate` against the torque one second later, its net torque inertia x rate / time (the UH-60: 69,667 N m for 69,658), the response fades smoothly, to `rateYaw` by `rateYawBy` where they are given, and a second run moves nothing past the third decimal but in a steep column. |
| | 6 and 7 again | the same | The second pass moves the third decimal ("The order", step 6) |
| | the collective to yaw mix, where the pack has one, by hand; 7 again each time | its full-collective end | Centered pedals hold an OGE hover at the weight the author names, `trim6.py --gwt <kg> --kt 0` (the UH-60: 18,250 lb, -0.6371 to -0.0468). Nose and stick are where they were at every speed; write down what the torque moved (the UH-60: 0.7 points at the most, 48.0 to 48.7% at 40 kt) |
| 8 | `ratefit.py`, `rotortables.py`, `sidefit.py`, `tailfit.py`, in that order, and round again | all their tables | Nothing moves past the third decimal. The UH-60 took two rounds |
| 9 | `trim6.py`, `windtunnel.py` | nothing | Every speed to VNE trims; every column read against the targets |
| 10 | `stability.py` | nothing | One line for the report. It is there to make you aware, not to pass or fail the fit |
| 11 | the gains ("The order", step 9, below) | `fmc.hpp`'s and `helisim_flightControls.hpp`'s rows | Each row is scaled once, by the old control power over the new |
| | the pedal key, `loopbench.py` | `pidRateCommandYaw[]` | It eases in, reaches the rate in about 2 s and holds it, each way (the UH-60 for 80: 36 / 69 / 79 / 84 left at 1 / 1.5 / 2 / 3 s; right, with the torque, 46 / 93 / 90 / 80, 103 at the most) |
| | the heading hold, `loopbench.py` | `pidAutoPedalHdg[]` | All three tests pass ("Tuning auto pedal from a flight", below). It is tuned, never only scaled |
| 12 | `hemtt check`, `hemtt build`, Core and pack | | Both built from the same day's files |

**The commands, for the UH-60**, from Core's folder:

```
set BMKHS_CONFIG=G:\H-60\addons\h60_helisim\config\bmkhs_config
set A=--targets python/dev/fits/uh60_targets.txt --wings-level-from 40
set L=--log G:\H-60\addons\h60_helisim\logs\<fit>\writes.log

python python/dev/windtunnel.py %A%                                      step 1
python python/dev/trim6.py      %A%
python python/dev/ratefit.py    %A% --check                              step 2
python python/dev/tailfit.py    %A% --check
python python/dev/ratefit.py    %A% %L%                                  step 3
python python/dev/rotortables.py %A% %L% --extra-cols 150 160 180        step 4
  the last two again, until nothing moves                                step 5
python python/dev/sidefit.py    %A% %L%                                  step 6
python python/dev/tailfit.py    %A% %L%                                  step 7
  the last two again
python python/dev/trim6.py      %A% --gwt 8278 --kt 0                    the mix
python python/dev/ratefit.py    %A% %L%                                  step 8
python python/dev/rotortables.py %A% %L% --extra-cols 150 160 180
python python/dev/sidefit.py    %A% %L%
python python/dev/tailfit.py    %A% %L%
  the last four again, until nothing moves
python python/dev/trim6.py      %A%                                      step 9
python python/dev/windtunnel.py %A%
python python/dev/stability.py  %A%                                      step 10
```

Keep each printout, named by its step, beside the log, and a copy of `helisim_simpleRotor.hpp` as each step left it: the tables of every build
that flies are saved, so any of them can be gone back to.

**Step 12, the build.** Arma closed. A Core change in the C++ first, then Core, then the pack:

1. `msbuild helisim_dll\bmkhs_helisim_core.vcxproj -p:Configuration=Release -p:Platform=x64`, and copy `helisim_dll\x64\Release\bmkhs_helisim_core.dll`
   to `bmkhs_helisim_core_x64.dll` at Core's root.
2. `hemtt check`, then `hemtt build`, in Core; the same in the pack. Look at the time on every built file: a failed build can leave the folder empty or old.
3. HEMTT installed by winget is a launcher that updates itself. 1.25.0 refused a double comma in the AH-64D's `model.cfg` that 1.24.0 had
   built since 2023 (fixed 2026-12-26), so when a build stops where nothing was changed, check the version first: `hemtt --version`.

**The tuning loop in place of steps 2 to 9.**
With the pack author's go for the aircraft, `tuneloop.py` runs the fit (docs/TUNING_LOOP_PLAN.md, section 5): the cyclic, the pitch axis, the main rotor and front drag, the side axis and the yaw axis, the diagnosis after each, every write logged. Steps 1 and 10 to 12, and E to I, stay as they are. Its report takes the place of steps 2 to 9's pastes: each miss it leaves is a line in it.

**Every SQF change is made in the DLL in the same change.** A Core SQF function changed means its `helisim_dll/functions` counterpart changes with it, and a pack's new rows go into `dcs/<aircraft>/HeliSim/bmkhs_config`. Then the DLL is built, installed and compared file by file. A change in one alone is not done.

**Why this order.** The cyclic sets the trim stick, the stick sets the attitude, and the attitude sets the drag and so the torque: so the
cyclic comes before the rotor. The torque sets the tail's thrust: so the rotor comes before the tail. A table fitted out of order is
fitted to an aircraft that no longer exists. Change the cyclic and the rotor is stale: after its last cyclic the OH-6A's old rotor
tables took 87% torque at 130 kt where the chart has 71.

**What each table does, and how to tell it is wrong:**

- **Main rotor lift** (collective by airspeed): which collective holds the weight at each speed. Too little and the collective and the
  torque both run high; `windtunnel.py`'s main lift factor says by how much, 1.00 being right.
- **Main rotor drag:** the torque that collective costs. The row at 0 collective lets the rotor overrun the engine in an autorotation.
- **The cyclic's lift** (stick by airspeed): the stick times the cell is lift added on one side of the disc and taken off the other, on
  top of whatever the collective gives. It is the only pitch and roll power that does not fade as the collective goes down. The disc's
  tilt needs the rotor to be lifting. Each speed has one number, the same at both stops and in the middle, so the response is a straight line
  through the trim. A cell near 0 means the disc's tilt is doing the work, and there is nothing left with the
  collective down.
- **The damping** is not a table. Turning moves each blade through the air, and Core turns that into lift that resists the turn, sized by
  level flight's lift at the fitted weight. Over 1 g it grows, to 1.8 times that at 3.5 g, and past it falls off smoothly: **dig in**. A hard pull at speed tilts the thrust aft and lengthens it, and past a point the nose keeps coming (the pack author, 2026-12-27). Judge it in break turns at 100 to 120 kt, never in an autorotation. It is Core's, for every aircraft: do not change it for one.
  The multiplier is 1 + `ROTOR_DAMP_G_GAIN` * x * e^(1 - x), where x = (g - 1) / `ROTOR_DAMP_G_PEAK` and g is never under 1. **Fit the
  cyclic on it:** without it the OH-6A's aft cell at 100 kt came out at 0.002, because the nose ran away in the pull by itself; with it,
  0.0887. That cell is the authority in the autorotation (records 16 and 18).
- **The tail rotor** (pedal by airspeed): the thrust at each pedal. Full pedal against the torque sets the turn rate, zero cancels the
  torque on the ground and then follows the pedal's curve, and the other stop is on their line. The nose stiffens with speed, so
  the push has to grow: with the hover's push in every column the OH-6A could not center the ball past 50 kt (record 13). It takes a column every 10 kt or so:
  the rate and the pedal are only solved at a column.
- **Side force:** the small sideways push a real rotor makes in its plane. It moves the sideslip and the hover's bank, nothing else.
- **The gains** are sized for the control power. Twice the power on the same gain is twice the correction: scale by old over new, then test each loop where it works.
- **The input law** is Core's, not a table, and it can undo an even table. The control is the trim plus the input. When a push and a pull differ in flight and not in
  the rig, look there before the tables: put the control moved (`trim + input`), not the hand, beside the rate (the AH-64D, flown 11:04 on 2026-12-26: a push gave a seventh
  of what the same pull did, on an even table).

**The trim stick is a result.** No cyclic table puts it at the real aircraft's. The disc's tilt does the trimming, so the stick moves only
when the airframe does (the OH-6A trims at 0.11 forward at 100 kt, NASA's at 0.39). Record the miss.

#### E. The autorotation check

Do it on every cyclic fit, and again before the build. `ratefit.py` prints it: the last column of
the check, full aft with the collective dropped. Put it beside the same block from step 2.

| The UH-60 as accepted | 0 | 40 | 70 | 100 | 120 | 140 kt |
|---|---|---|---|---|---|---|
| Full aft, the collective dropped, deg/s, no `cyclicFade[]` | 74 | 73 | 70 | 63 | 58 | 51 |

On these tables, before the dig in, it flew an autorotation from 106 kt to the flare, 0.57 aft at the most and 1.76 g: "like a dream". That is the bar for the next aircraft.

The rates under power do not show this: an aircraft can be even and quick there and have nothing with the collective down.
It is read, not solved.

#### F. The flight, and reading it

Fly Core and pack built together, with the CBA setting Enable Flight Log on. Write down which builds flew: the version number alone does
not say.

Before the flight: load Core and the pack from their `.hemttout\build` folders, turn off the Workshop copy of the same aircraft, and turn BattlEye off or it
blocks the DLL. After it, check in the log which files were loaded and that `core` reads DLL (or SQF, if that is what was meant) before reading anything else.

| Fly | For |
|---|---|
| Steady level flight, 5 s or more, at four or five speeds | Torque, attitude and stick against the rig |
| Short stick inputs forward, aft, left and right, from a settled trim in the hover and every 20 to 30 kt to the top speed | The response: the same at every speed, both ways |
| Full stick each way at 60 and 100 kt, held about a second | That there is a full 1 each way from the trim |
| Full pedal each way in an OGE hover at the fit weight, held 2 to 3 s, then pedal each way at 20, 40 and 60 to 100 kt | The rate one second after the pedal goes in, for `yawRate`, and that the pedals fade with no sudden drop |
| The pedal key held 1, 2 and 3 s each way in the hover, let go each time, then single taps and quick runs of them | That it eases in and holds its rate, that the nose stops and stays, and 1 deg to a tap |
| Break turns at 100 to 120 kt, pulling through 2 to 3.5 g and past | The dig in: a ramp, not a wall |
| A climb at full power from 30 to 80 kt | That there is pedal left. The AH-6J took 0.98 left at 57% torque and 3,200 lb (2026-12-26) |
| A decel from 70 to 90 kt with the collective on the floor | That the nose does not run away |
| An autorotation from 100 kt to the ground | Nose up on demand, the flare, the rotor's speed |
| On auto pedal, no pedal input: a takeoff through 50 kt, steep turns, collective changes, back to a hover, a landing and a taxi | Each auto pedal row in its own regime. The rig has no ground |
| Each key held on its own: pitch, roll and pedals, each way, pedals in the hover and at speed | That the key does something, the rate asked against the rate flown, and that the control stays off its stop |

Then read the log, every time, whatever the pilot says:

```
python python/dev/flightlog.py <rpt> --csv flight.csv
python python/dev/airframe.py replay <rpt> --gwt <the log's massKg> --bc <bc> --cg <com>
python python/dev/loopbench.py <rpt> --t0 162 --secs 10 --step 0.5 --stick
```

**Reading a turn rate off the log.** Find where the stick or pedal leaves a settled trim for a full 1, or the pedal's stop, and is held, and read the rate one second later. For the pedals that is `yawRate`'s own unit. For the stick it is not `pitchRate`'s:
put it beside the one-second rates `ratefit.py --check` prints. The SAS is in the flight and not in the targets, so an aircraft with one reads lower in flight than its number. Then fly the same seconds in the rig with `loopbench.py --stick`. No tool does the first part yet (H).

**Reading the keys.** `kbPitch`, `kbRoll` and `kbGamepadPedal` are the keys, `rcPitchOn`, `rcRollOn` and `rcYawOn` the rate command taking them,
`rcPitchCmd`, `rcRollCmd` and `rcYawCmd` the rate asked. A key down with its `On` at 0 is a key Core is not acting on: the fault is in the code, not in a gain.

The log's signs, which are not all the way one expects:

| Column | + is |
|---|---|
| `pitch`, `bank` | nose up, right |
| `pRateDps`, `rRateDps`, `yRateDps` | nose **down**, roll **left**, nose right |
| `cyc`, `ftPitch` / `cycLR`, `ftRoll` / `pedal`, `ftYaw` | forward / left / right |
| `forces`, each part's `Fx\|Fy\|Fz\|Mx\|My\|Mz` | Mx nose up. `wing 0` is the first class in `class Wings` |

`cyc` and `pedal` are the pilot's input, not the control. The control is `trim + input`, either way, with `ftPitch`, `ftRoll` or `ftYaw` as the
trim, and then whatever the SAS, the holds and the mixing add (`sasP`, `attP`, `mixP` and the same for roll and yaw). The input alone is not where
the stick was. A log from before 2026-12-26 was flown on the old law, `trim + (1 - trim) x input` toward the + stop and `trim + (1 + trim) x input`
toward the - one, and the rig flies the new one: do not judge the rig on an old log's stick off a trim that is not centered.

**When something is wrong in flight:**

1. Find the seconds in the CSV and write down what the pilot held and what the aircraft did.
2. Add up `forces` there, part by part. The part pushing the wrong way is usually plain: on the OH-6A, rotor 3,144 Nm nose up against a
   stabilizer 3,431 and a fuselage 398 down.
3. Fly the same seconds in the rig on the pilot's own stick, `loopbench.py --stick`. **The rig has to show the fault before it can
   show the cure.** Within 2 or 3 deg of the flight's pitch over 5 to 10 s is a rig that can be trusted there.
4. Make the change in the pack or Core and fly the same seconds again.
5. Build, fly, and look at the same maneuver in the new log.

**What the UH-60 flew, the SAS on**, for the next one to be put beside:

| | Flown 2026-12-27 |
|---|---|
| Pitch | Forward 92 deg/s a second after a full key at 117 kt; aft, a pull begun at 62 kt in a 73 deg bank, 74 a second on, the stick at 0.74 and the aircraft at 31 kt |
| Roll | Left 68 and 71 a second after a full key at 104 kt; right 77 to 80 at the most |
| Yaw in the hover | On the key 40 left at one second. On pedals 64 right a second after 0.77 of right pedal went in against a 51 deg/s left turn |

#### G. What does not work

Tried, or proposed and ruled out. Do not go back to one without a new reason.

| Idea | Why not |
|---|---|
| Table cells as the finished lift, the disc's tilt taken off | Even rates under power, nothing with the collective down. Flown 17:05 (record 14) |
| The stick pinned to the real aircraft's at each speed | The lift that takes grows with speed, the nose drops as it speeds up, and it does not come back |
| Solving the rate with the aircraft held at its trim | 79 forward and 240 aft at 130 kt when it was let go |
| Solving the cyclic in the hover only | 120 in the hover, 35 at 100 kt |
| Solving the full rate with the collective dropped | No solution aft at 130 kt, and it was never what the good numbers did |
| No stop under half the center row | 16 of 32 cells sat on the limit and all of them missed |
| Fitting on damping that does not follow the lift | Full aft at the least a cell may be from 100 kt up: no authority in an autorotation |
| The descent's lift factor on the stick's own lift | Ruled out, not run. The stick's lift is the stick times its cell, on its own. It would not have helped the cells of the day either: 6 times nearly nothing |
| `cyclicFade[]` over 1, for more stick with the collective down | Ruled out, not run. That setting is for ground taxi. Do not give a setting a second job |
| The hover's tail push at every speed | Out of pedal past 50 kt |
| Judging the pedals by the two ways' mean alone | A weak left and a strong right average to a good number. Print both |
| Another aircraft's `controlMap[]`, `coneAngle`, auto pedal row | Full right pedal 5.5 times as fast as left; the nose held up in cruise; the pedal on its stop in a turn |
| Front drag to bring a high nose down | The drag was right. The cone was holding the nose up (record 6) |
| A strong ball loop in auto pedal | The pedal barely moves the ball: the foot walks to its limit and makes sideslip |
| Reading a rate after the control has been held | By then the airframe has pushed back, so at speed the fit took far more lift to reach the number, all of it in the first instant: even on paper, a twitchy nose from 100 kt up in flight (AH-64D, 32 to 35). On the UH-60, one second after full stick with a number for each stop, aft from 70 kt up took cells of 79 to 5,869. It is read, never fitted. The pedals are the exception, in the hover |
| Damping that grows with g without end | It took 113,824 N m of a full aft pull at 100 kt, the stabilator 27,291: 52 deg/s there for 119 in the hover, and no dig in |
| The pedal key without its build-up | The pedal kicks the wrong way, then goes stop to stop |
| The foot at 2.0 pedal/s on a held key | Flown: "the rate slams on" |
| The heading hold scaled with the other yaw rows | The nose trailed the taps by 3 to 4 deg |
| The heading hold firmed up on taps alone | After a full turn it swung on its own, 82 left to 122 deg/s right, no key down. All three tests, every time |
| Fitting or quoting a rate with the SAS on | The SAS takes about half of it away, a different share on each axis and aircraft. The number then says nothing about the aircraft |
| The hover's pedal response straight to a slower one past it | A sudden loss of pedal by 10 to 20 kt, and a swing (the AH-6J, flown 2026-12-26). It falls along the pedal curve |
| A pedal rate per full travel past the trim, as the hover's number | The hover already uses half or more of the pedal, so that number is never reached against the torque. The author gives, and the tool flies, the turn with the pedal at its stop |
| Setting the hover by the pedal left over | 30% left sounded like a margin and was a cut: the AH-64D had 52%. Show the pedal used, the pedal left and the turn against the torque, before and after, or the number means nothing |
| Wings level from 20 kt on the AH-64D | It had 43 deg of sideslip at 30 kt, and the rotor fitted to that took 89 to 94% torque for the chart's 72. From 40 kt it lands on the chart |
| Fitting the pedals at no sideslip | On its curve only when banked. Wings level the AH-6J needed 0.54 left where the curve is neutral |
| Easing the cells by hand at the speeds that felt sharp | It helped, and it is not a fit: the speeds next to them, roll, and the next run of the tool all moved again (AH-64D 35) |
| Starting `ratefit.py` from one number in every cell | It lost the trim at the top speed each time. The rotor and tail around it were fitted to that cyclic (AH-64D 31, 32) |
| Fitting to an extrapolated speed | 140 kt ran out of left pedal and stopped the cyclic at every speed (AH-64D 34) |
| The power curve's pedal past neutral | 0.48 and 0.71 left at 130 and 140 kt. The pedal is the author's curve, 0.25 left at 140 (AH-64D 31) |
| The input as a share of the travel left on its side | Every trim off center gives a push and a pull of different size (AH-64D 36) |
| The same response both ways, held at the near stop | Even close to the trim, but a full push had only 0.22 left to give. The trim is the zero, with a full 1 each way |
| Reading a rate over the first part of an input that goes on growing | Roll read as twice as fast above 125 kt. The rig on the same stick matched the flight |
| Holding a build until `stability.py` passes | It flies with the controls frozen for 40 s. The fit it called UNSTABLE was flown the same hour and was a pleasure to fly |

#### H. Known gaps

- **Every pack's `gndEffValue` needs correcting for 1.6.2.0.** Ground effect is by the rotor hub's height since 2026-12-25, not the aircraft's.
  To keep what a pack had on its gear: new = 1 + (old - 1) / (1 - hub height on its gear / rotor diameter). Done: the AH-6J, the AH-64D, the UH-60 and the OH-6A. No tool checks it: the rig is out of ground effect.
- The rig and `loopbench.py` leave `cyclicFade[]` out (A, above): a replay with the collective down gives the stick twice what it had.
- **Auto pedal's ball row in a hard turn.** The UH-60 came out of a 68 deg bank at 2.4 g with 14.6 deg of sideslip, where the author's own feet kept it inside 7.
- With the collective down, forward stick and roll are quicker than under power: on the OH-6A 120 to 144 deg/s forward for 80, and 199
  to 240 of roll for 100. One cell serves both.
- `diagnose.py`, and so `tuneloop.py`, judges the pedals' rate in the hover only, not the fade.
- No tool reads the turn rates out of a flight log. It is done from the CSV, as in F.
- Full aft with the collective dropped is read on a new method since 2026-12-26, so it does not compare with a number written down before.
- The tail rotor's rows end at the stops, so from a hover trimmed 0.48 left, left pedal stops building at 0.52 of the input.
- The input law and the dig in are flown on the DLL, with a stick, pedals and the keys. The mouse and the SQF side are not.
- In the rig, full aft held for 3 s at speed with the collective down takes the nose past the vertical.
- The aft cell at 20 kt and the forward one in the hover came out at next to nothing on the OH-6A (0.0022 and 0.0020). Not looked into.
- Auto pedal slowing into the hover. Core takes the heading the moment the aircraft is under 10 kt forward, turning or not. The OH-6A
  came in at 42 deg/s, and on the Bo 105's hover row the pedal then went stop to stop and the nose to 139 deg/s with no key pressed
  (records 19 and 23). A row fitted on that stretch holds it on the bench; not flown yet. No one has tuned a nose-to-tail row on the
  bench: the OH-6A's is still the Bo 105's, and let that turn build.
- Auto pedal's keys past the hover. The rate is not eased in there, and a key pressed as the foot comes back from the last turn still
  starts from where the foot is, so what a key does depends on the one before it. On the OH-6A's bench a key held 1.5 s for 45 deg/s,
  left first then right, gives 26 and 28 at 60 kt and 16 and 23 at 120, and the nose comes back as much as 13 deg. Right first from the
  60 kt trim gives 42, and the nose comes back 45 (records 23 and 25). A tap there asks a rate and moves the nose 0.3 deg.
- `loopbench.py` has no ground and no HOTAS, so nothing but a flight shows auto pedal's lift-off from skids (the OH-6A's is flown, before the collective moved the foot,
  record 25) or the keys taking over from the HOTAS in the hover (not flown).
- The rotor's speed rises little in a decel: 102 to 103% in the OH-6A's flares with the collective down (record 22).
- `trim6.py --kt 60.1` never finishes: give whole knots. `stability.py --wings-level-from 200` needs `--kt`.

#### I. What to write down

In the same commit as the tables, so the fit can be run again and nothing is worked out twice:

- **`python/dev/fits/<pack>.txt`:** each command as run, what it printed, the tables it replaced, every source with its page, every miss,
  what was tried and dropped, and each flight: the log's name, which builds, what the pilot said, the numbers.
- **`python/dev/fits/<pack>_targets.txt`:** the source of every number, beside it.
- **The pack's config comments:** where the number came from, and flown or NOT FLOWN with the date. Short.
- **The pack's `CHANGELOG.md` and `STATUS.md`:** what changed, what is open, what is next.
- **This guide:** anything learned that the next aircraft needs.

Commit a stage once it has been flown, on the release branch, never on master. Core and pack go together: a pack fitted on Core 1.6.2
does not fly right on an earlier one.

### Fitting the whole aircraft

Each tool and step in detail. For a whole refit, work from "Refitting an aircraft, start to finish" (above) and
come here for the step you are on.

The main rotor tables (above) make the aircraft carry its weight at the right torque. They do not
make it fly like the aircraft: where the stick and the pedals sit, how it hangs in the hover, the
sideslip it carries with the ball centered, how fast it rolls, and whether it stays where it is
put. Those come out of every part acting together on Core's rigid body (`useCoreRigidBody`,
below), and they are fitted together, in the rig, before the pack is built.

**The rule: every target at once.** Everything on a helicopter is coupled. The cyclic's lift tables
set the stick position; the stick sets the attitude; the attitude sets the drag and the torque; the
torque sets the tail's thrust and the pedal; the tail's thrust and the fin set the sideslip; the
sideslip moves the drag again. Change one number to land one target and three others move. So:

- **Never fit one number against one target.** After every change run the whole check
  (`trim6.py`) and read every column, not the one you were working on.
- **Know what a change does to stability.** A fit can land every trim number on an aircraft that will not stay
  there. The AH-64D's stabilator cut to 13% of its lift put every attitude target on the number -
  and flew with a growing pitch oscillation, because the surface that made the aircraft stable
  was the one removed. `stability.py` shows it. It is for awareness: the flight decides.
- **Every part stays believable.** If a target only falls with a wing at twice its lift, or a
  fuselage panel at six times its drag, the model cannot reach that target. Record the miss in
  the fit record and leave the parts at their own values. A scale factor is not a fit.
- **Do not chase what the aircraft cannot do.** A speed past the fitted range that will not trim
  is the edge of the model, not a target.

**What you need.**

| | From |
|---|---|
| `useCoreRigidBody = 1` and the inertia tensor in `helisim_mass.hpp` | "Core's rigid body", below |
| The aircraft at the target weight: `getMass`, `getCenterOfMass`, `boundingCenter` | the game, loaded as in step 2 above |
| Torque by airspeed at that weight | the performance chart - the curve the main rotor tables were fitted to |
| How fast the hover turns against the torque, the pedal at its stop, and the airspeeds the pedals are neutral at and 0.25 at | the pack author's choice |
| The pedal in level flight, by airspeed, from the hover up, on -1 to 1 | the aircraft's flight test. Inches from neutral over that side's travel |
| Sideslip with the ball centered, by airspeed; the bank it hovers at | the flight path marker's offset from the nose; the hover attitude |
| Pitch attitude at a cruise speed or two; stick position by airspeed | the aircraft |
| The pedal's yaw power per inch, if there is flight data | yaw acceleration per inch of pedal times the yaw inertia: a check on the tail fit, printed beside it |
| How strongly it answers the stick near the trim, brought to full stick, pitch and roll, one number each for every airspeed | the pack author's choice, from how a build flew |

All of it at ONE weight and condition (the AH-64D: 18,000 lb, sea level, 15 C, out of ground
effect). A number taken at another weight or power is a different trim: the pedal alone moves a
fifth of its travel between 54% and 73% torque at 100 kt.

**How the author gives a rate** (the pack author, 2026-12-26: easy to understand terms, or it is invalid). Every rate is deg/s at the fit weight, out of ground effect, with the SAS off:

- **Stick, `pitchRate` and `rollRate`: how strongly it answers the stick near the trim**, brought to full deflection, the same at every airspeed. It is not the rate after a second of full stick: `ratefit.py --check` prints that beside it. Say which one a number is.
- **Pedals, `yawRate`: how fast the hover is turning AGAINST THE TORQUE one second after the pedal goes to its stop.** Nothing is scaled.

Only the UH-60's `yawRate` is the rate at one second. The others' is the hover's mean from 3 to 6 s, until each is refitted:

| Aircraft, fit weight | `pitchRate` | `rollRate` | `yawRate` | Hover pedal | Set by, in an OGE hover |
|---|---|---|---|---|---|
| AH-64D, 18,000 lb | 50 | 100 | 90 | 0.34 left | the author, 2026-12-27; 51% of the pedal left at 21,000 lb is the result. NOT FLOWN |
| UH-60, 18,000 lb | 80 | 80 | 80 | centered by its mixing | the author, 2026-12-27; 116 with the torque is the result. Flown and accepted |
| EC665, 4,923 kg | 44 | 78 | 56 | 0.58 right | 20% left at 6,000 kg |
| OH-6A, 2,200 lb | 75 | 75 | 84 | 0.65 left | 10% left at 2,640 lb |
| AH-6J, 3,000 lb | 75 | 75 | 105 | 0.58 left | 10% left at 3,950 lb |

The author may give the pedal left at a weight they name, maximum gross mass here, in place of the rate. Then `yawRate` is moved until the hover at that weight sits there, and the rate is a result: show both before and after. A
maximum gross mass the rotor cannot lift OGE is replaced by the heaviest it can.

**The rates are set in the pack, and nowhere else** (the pack author, 2026-12-27): `pitchRate` and `rollRate` in the main rotor's class, `yawRate` in the tail's, `helisim_simpleRotor.hpp`. The tools tune to them, and stop on a targets file
that still gives one. A held key asks a new number at once, but the aircraft does not have it until it is refitted: the rate moves the trim, the torque and the hover's pedal with it. `rateClass`, beside `fitGrossMass`, names the row Core writes them to the RPT against,
`[BMKHS] TURN RATES`, one line for each aircraft type. The rows are typical, the author's chart, its source not recorded; over or under one is not a fault:

| `rateClass` | Pitch | Roll | Yaw |
|---|---|---|---|
| `cargo` (CH-47, CH-53) | 10 to 20 | 20 to 40 | 20 to 40 |
| `utility` (UH-60, AW139) | 20 to 35 | 40 to 65 | 40 to 60 |
| `light` (OH-6A, Bell 206, R44) | 30 to 45 | 50 to 80 | 50 to 80 |
| `attack` (AH-64D, AH-1Z, Bo 105) | 35 to 55+ | 70 to 110+ | 60 to 95+ |

Always write and talk in these numbers, and give the weight. Beside a pedal number put the pedal the hover uses and the pedal left. With the torque the same tail turns far faster, to Core's limit of 240: the pedal has more travel that way and the torque helps.

The stick's number is read close to the trim, where the response is a straight line, before the airframe pushes back: a tenth of the stick, the most rate in 0.7 s, times ten (`ratefit.py`, `rate`). The pedals' is flown as it is said: the pedal to its stop
at once and held, everything else held, and the rate read one second later (`tailfit.py`, `against`). `rateYaw` is the same at speed, the mean of the two ways, a setting of the tool.

The Bo 105, AH-1G and OH-58A have no numbers yet. A teetering rotor is slower than an articulated one: start low and ask. Before taking a rate from a report or a summary, check whether it is at full
control or for an inch of it. The OH-6A's flight test gives 31 deg/s of roll in the hover (AD0855043 para 50): that is
for one inch, about a sixth of the stick's throw from center.

**Check them against ADS-33E-PRF and the aircraft's own flight test before the first fit.** ADS-33E's rates are the least an aircraft has to reach ("shall be at least", 3.3.4, 3.3.8 and 3.4.6.3), not
the most, so they say what is enough. They are rates achieved in a maneuver, which come out lower than the targets' number. Level 1, deg/s:

| Agility | Hover and low speed (Table VI, p. 68): pitch / roll / yaw | Forward flight, over 45 kt (Table IX, p. 69): roll |
|---|---|---|
| Limited | 6 / 21 / 9.5 | 15 |
| Moderate | 13 / 50 / 22 | 30 |
| Aggressive | 30 / 50 / 60 | 50 |
| Target acquisition and track | 30 / 50 / 60 | 90 |

In forward flight it gives no pitch rate (3.4.2 asks for the load factor limits) and for yaw a heading change in the first second, the
lesser of 16 deg or the sideslip limit (3.4.8.2). Weight does not come into it. A flight test gives the aircraft's own rate for an inch
of stick, from small inputs: the YAH-64's 17 to 18 in pitch and 30 in roll at 80 kt were flown to about 1.3 in of a throw of 5.1 and 4.6,
so times the throw they are a guide, not a measurement.

**Pedal position is inches from center.** Full left travel is -1, full right is +1, centered is 0,
and each side is scaled by its own travel (the AH-64D: 3.032 in left, 2.84 in right). Check the
sign and where zero is before fitting anything to it. The AH-64D's tail was first fitted to a set
that sat 0.275 too far left: the hover came out at 0.60 left pedal instead of 0.33, with 0.40 of
travel left to the left stop against 1.60 to the right.

**Only aerodynamic trim is a target.** A pedal position taken while holding the nose on the
ground track at 20 or 40 kt is not where the aircraft trims in the air. Leave it out (`-`), or
put those speeds on the curve through the rest: the pedal follows the torque (Padfield, *Helicopter
Flight Dynamics*, Eq. 4.20 - tail thrust is main rotor torque over the tail arm), left in the
hover, furthest right near the bottom of the power curve, back left as power rises, with the fin
taking the load at speed.

**The pedal in level flight follows `pedalCurve`**, or without one the power curve, neutral at `pedalNeutral`; a pedal column in the targets file is not fitted to
("The order", step 5). For comparison, the AH-64A hovers about 0.20 left and cruises about 0.30 right (NASA TM 108863, fig. 3f), the OH-6A
0.16 and 0.37 (AD0855043, figs. 150 and 68).

**The targets file.** `python/dev/fits/<pack>_targets.txt` holds the real numbers: the conditions
as `name = value` lines, then one table, a row per airspeed. A `-` is a number the data does not
give; nothing is solved against it. Every tool below reads it with `--targets`.

```
gwt = 8165                  # kg
pa  = 0                     # pressure altitude, ft
fat = 15                    # C
bc  = -0.002 -0.725 1.395   # boundingCenter vehicle player
cg  = 0.002 1.952 -0.895    # getCenterOfMass vehicle player, at this weight
rateYaw   = 28              # the pedals' response at speed, a tool setting
pedalNeutral = 90           # kt, level flight has the pedals at zero; sets no pedal while pedalCurve is given
pedalCurve = 90:0 140:-0.25 # kt:pedal, + right: neutral, then the next defined speed
hover = 18000lb:94 19200lb:100 20260lb:112 21000lb:125
curve = 0:94 10:89.4 20:82 30:72 40:62 50:54 60:50 70:48 80:49 90:52 100:56 110:63 120:72 130:85   # ends where the data does
peak  = 0.766

kt    sideslip  bank   pedal    pitch  cycFwd  cycLeft
0     0         -3     -0.600   -      -0.07   0.06
90    2.7       0      0.275    -5     0.26    0.11
120   3.1       0      0.18     -8     0.50    0.12
140   3.3       0      0.05     -      0.68    0.15
```

Those are some of the AH-64D's rows (`ah64d_targets.txt`). Nothing is fitted to the pedal
column: `windtunnel.py` imposes it.

Sideslip is + with the air from the right (flight path marker right of the nose). Bank is +
right. Pitch is - nose low. `cycFwd` is + forward and `cycLeft` + left,
1 = full throw: nothing is fitted to them, every tool prints the rig's stick beside them. Put the rows on the airspeeds the rotor tables have columns for.

Torque is not a column: it is `curve`, the power curve as `kt:torque%` per engine, and each row's torque is read off it. A row
past the curve's last speed has none, and is not fitted. `hover` (weight:torque%, lightest first, a weight in kg or with an `lb` suffix) and `peak`
are the main rotor's, for `rotortables.py`; so are the optional `maxEndurance = kt:torque%` (the standard curve, when there is
no `curve`) and `hoverColl`.

Max range is the speed that covers the most distance per unit of fuel. The pack author gives it at 0 ft; its torque is the
curve's there. How both change with altitude are shares of 0 ft's:

```
maxRange            = 124                       # kt at 0 ft, in the file's air temperature, at gwt
maxRangeAlt         = 0 2000 4000 6000 8000     # ft, the fuselage front's dragCoefTable rows
maxRangeShare       = 1 0.986 0.978 0.946 0.907
maxRangeTorqueShare = 1 0.979 0.955 0.943 0.958
```

Each row's speed is `maxRange` times its share, its torque the curve's at `maxRange` times its torque share. The AH-64D's shares
are its own `TASTable0`-`4`, at 15 C, over 0 ft's: the RNG column for the speed, RNGQ for the torque. `drag_trim.py` fits the
front drag to them and `diagnose.py` checks them.

`noTailRotorFrom = 100` (kt) is the speed from which the heading holds with no tail rotor, and below which it does not. The
AH-64D's is the pack author's, 2026-12-19; no document on file. `diagnose.py` checks it; left out, it is not read.

**The tools.** All in `python/dev`, all run with `BMKHS_CONFIG` set to the pack's
`config\bmkhs_config`, all reading the pack as it is written. The fitting tools (`rotortables.py`,
`ratefit.py`, `sidefit.py`, `tailfit.py`, `drag_trim.py`) write their tables into the pack on every
run through `hpp.write_table`, each changed cell logged old and new to `--log`, then list any
problem and exit 1; `--check` on `ratefit.py` and `tailfit.py` writes nothing. `ratefit.py` holds a speed that
loses its trim at the lowest it trims at, fits the rest and lists it as a problem; only the pack as written losing a trim
stops it with nothing written. The rest write
nothing. They fly the airframe with the pack's `ControlMixing` applied as Core applies
it (see "Control mixing"), so every stick and pedal they take or print is the pilot's - the same
thing the real aircraft's numbers are.

| Tool | Does | Changes |
|---|---|---|
| `trim6.py` | six-axis trim at every speed, the rig beside the real numbers; `--no-tail-rotor` trims each speed again with the tail rotor out (no thrust, no power) and the pedal held | nothing - the check |
| `windtunnel.py` | imposes the real state at every speed and solves what the aircraft needs to hold it; what-if on the global numbers | nothing - where it stands |
| `ratefit.py` | the cyclic's lift tables, for the same answer to the stick at every airspeed | main `pitchLiftCoefTable`, `rollLiftCoefTable` |
| `rotortables.py` | the main rotor tables to the power curve (the section above) | main `liftCoefTable`, `dragCoefTable` |
| `drag_trim.py` | the front drag, every altitude row, to the torque at max range speed (step 7) | `fuselageFront` `dragCoefTable[]` |
| `sidefit.py` | the side force rows for the real sideslip and hover bank; each speed solved with the whole table in place and every speed again until no cell moves, since the trim reads the table at the speed in the disc's plane; five decimals | `sideForceCorrection[]` |
| `tailfit.py` | the tail rows from the pedals' turn rates and the pedal curve: full pedal, zero on the ground, the curve's pedal in level flight | tail `liftCoefTable`, `dragCoefTable`; `controlMap` goes |
| `stability.py` | pitch and yaw stability at every speed, static and flown | nothing - awareness |
| `sixdof.py` | Core's rigid body on the rig: fly a trim after a disturbance | nothing |
| `loopbench.py` | a window of a logged flight re-flown with a control law in the pilot's place, or with `--stick` on the pilot's own logged cyclic, to see whether a change cures an upset; with `--hover`, auto pedal whole, the hover and the pedal keys in it | nothing - see "Tuning auto pedal from a flight" |
| `diagnose.py` | every number in the targets file read at once: what misses, by how much, which step of the tuning loop owns it, which to run next | nothing - the first piece of the tuning loop (`docs/TUNING_LOOP_PLAN.md`); not yet in table D |
| `scales.py` | the settings with no airspeed in them: a column of the fuselage top's or side's `coefTable[]` scaled whole (CL, CD, CM), and the lift of the wings', stabilator's and fin's airfoil sections between their ±90 rows; the groups by how each surface faces; run alone it lists each and where it lives | the column or section's CL; a section that is not the surface's own is copied first ("A section of your own") - the tuning loop's, not yet in table D |
| `limits.py` | how far each of `scales.py`'s settings may go, from published data: section lift slope, and the whole fuselage measured as wind tunnels measured real ones; run alone it prints the published measures, the pack's, and each range | nothing - read by `axisfit.py` |
| `tuneloop.py` | the tuning loop: steps 2 to 6 in turn, each step's tools as their own processes, `diagnose.py` after each; CONTINUE, GO BACK, STOPPED, DONE or STUCK | what its steps' tools write - not yet in table D |
| `axisfit.py` | the shared-axis solve: one step's scales moved together, the miss split by sensitivity, then the setting by airspeed on top (step 3 nose attitude; 4 torque at max range, then `drag_trim.py`; 5 sideslip, then `sidefit.py`; 6 no tail rotor) | the scales, and the step's table by airspeed - the tuning loop's, not yet in table D |

**`diagnose.py`.** `--targets`, `--wings-level-from` and `--out <file>`; `--json <file>` adds the misses, the speeds that trim
and what runs next, for `tuneloop.py`. It reads, at the targets' conditions:

| Number | Read with | Passes within | Owner step |
|---|---|---|---|
| Every speed trims; where one does not, what is left over and each part's share of it | `trim6.py`, every part's forces | 1e-5 of the weight, controls inside their travel | the force or moment most left over |
| Torque | `trim6.py` | 0.005 | 4, main rotor and front drag |
| Torque at max range speed, each altitude row | `drag_trim.py`'s level flight | 0.005 | 4 |
| The answer to the stick near the trim, brought to full stick, deg/s, the SAS off, each way, under power | `ratefit.py` | 5% of `pitchRate`, `rollRate` | 2, cyclic |
| Nose attitude | `trim6.py` | 0.5 deg | 3, pitch axis |
| Hover bank; sideslip from `--wings-level-from` | `trim6.py` | 0.5 deg | 5, side axis |
| Pedal against the power curve's | `trim6.py`, `tailfit.py` | 0.05 | 6, yaw axis |
| The hover's turn against the torque one second after the pedal goes to its stop, deg/s, the SAS off | `tailfit.py` | 5% of `yawRate` | 6 |
| Zero pedal on the ground, what it leaves of the main rotor's torque | `tailfit.py` | 1% of it (Claude's, not yet the pack author's) | 6 |
| No tail rotor: the lowest speed from which every faster one holds, against `noTailRotorFrom`. Holds = trims with the tail rotor out, and stable in yaw there (`stability.py`) | `trim6.py --no-tail-rotor`, from `--wings-level-from` | ranked in 10 kt | 6 |
| Main rotor lift factor and side force needed against the pack's | `windtunnel.py` | the third decimal | 4, 5 |

The tolerances are the pack author's of 2026-12-19 for the angles and pedal, the tools' own for the rest; the no tail rotor's
10 kt is only the unit it is ranked in, Claude's, not yet the pack author's. Full aft with
the collective dropped is read and printed, not judged: it is the autorotation check. A speed that does not trim belongs to the step
of the force or moment most left over there: side or yaw 5, fore-aft or vertical 4, pitch 3, roll 2; with everything balanced, to the
control at its stop. RUN NEXT is the earliest step owning a speed that does not trim, else the earliest owning a miss. Past the
targets' last torque is past the chart: printed, never run next on. The screen lists the misses largest first, each as a multiple of
its tolerance, then the tables `windtunnel.py` needs at each speed above the pack's, a `*` where they differ past the third decimal.
Those are what each table would have to be, not misses of their own: they stay out of the ranking and count toward RUN NEXT.
`--out` gets every number behind them. While it reads it prints a status line for each part, each speed's rates and
yaw and each altitude's max range, with the seconds since it started. A part that goes 60 s with no status line prints the code it
is in, every 60 s, so it never sits silent.

**`axisfit.py`.** `--step 3|4|5|6`, `--targets`, `--wings-level-from` and `--log <file>`, or `--check` to write nothing.

| Step | Scales (`scales.py`) | Then, by airspeed | Read against |
|---|---|---|---|
| 3, pitch axis | top CL, top CM, stabilator lift, wings lift | - | nose attitude, every targets speed that gives one, 0.5 deg |
| 4, front drag | top CD, side CD | `drag_trim.py` | torque at max range speed, each `maxRangeAlt`, 0.005 |
| 5, side axis | side CL | `sidefit.py` | sideslip from `--wings-level-from`, 0.5 deg |
| 6, yaw axis | fin lift, side CM | - | no tail rotor: holds at the first targets speed from `noTailRotorFrom`, not at the one below |

A scale is a factor on the pack as it is: 1 changes nothing. Each pass moves every scale 5% on its own and reads every number
again with the rest in place (the sensitivities), then moves them together by the least-squares step on the misses over their
tolerances: with one number and several scales, each takes the miss in proportion to how far it moves it (docs/TUNING_LOOP_PLAN.md,
section 4). A step that does not shrink the misses is halved, up to five times. A number that loses its trim when one scale moves
is left out of that pass's step and still judged by what the step leaves. Step 6 moves the scales along their step, doubling it until
the heading holds, then halves back to where it just holds. On steps 4 and 5 the scales stop at their best fit over every speed, and
the table by airspeed takes the rest; a step is judged after it. A scale that would reach 0, turning its source's shape over, stops
the step. The scales reached are written through `scales.write`, the table by airspeed after them, every change logged. Exit 1 when a
number misses at the end.

Every scale stays inside the limits `limits.py` works out, printed at the start of each run. A scale at its limit that the step would
push past is held there and the rest are solved again without it; a step that puts a fuselage measure outside its span is halved.
Where the step stops, each scale at its limit is named with the limit and its source. A miss left with the scales at their limits
is the finding: the shape the published data allows does not give that number, and something outside the scales is the cause.

**`limits.py`.** `--targets` (or `--gwt`, `--bc`, `--cg`). The limits are worked out for any aircraft from published data; one
aircraft's own numbers go only in its targets file.

| Setting | Measure | Held between |
|---|---|---|
| wings, stabilator, fin lift | the section's lift slope at zero lift | 0.074 per deg, the lowest of NACA Report 824's sections, rough (fig. 38(e), p. 32, read off the graph), and 2π per rad, thin airfoil theory, which the sections come very close to (p. 30) |
| top CL | the whole fuselage's lift slope, over q R² | the published fuselages' lowest and highest |
| top CM | its pitch moment slope about the CG, over q R³ | the same |
| top CD | its body-axis drag at ±10 deg incidence over that at 0, over q R² | the same |
| side CL | its side force slope, over q R² | the same |
| side CM | its yaw moment slope about the CG, over q R³ | the same |
| side CD | none published | held where it is |

The whole fuselage is the front, top and side sets together, at 30.48 m/s and sea level; R is the main rotor's radius, so fuselages of
any size compare. The published fuselages are Padfield's wind tunnel fits for the Lynx, Bo105 and Puma (*Helicopter Flight Dynamics*,
eqns 4B.1 to 4B.15, pp. 267-268; their radii pp. 261, 263, 265). The book gives no density for them: sea level is assumed. Eqn 4B.2 is
printed X; it is in sideslip alone, the side force. Adding another published fuselage to `limits.FUSELAGES`, with its source, widens
the spans for every aircraft. An aircraft's own published fuselage goes in its targets file, each derivative over q in m² or m³ per
rad, and widens its own spans only:

| Targets key | Sign |
|---|---|
| `fuselageLiftPerQ` | + up |
| `fuselagePitchPerQ` | + nose up |
| `fuselageSidePerQ` | + right |
| `fuselageYawPerQ` | + nose right |

A setting the pack already has outside its span may move only back toward it. A group with no surfaces, or a CM column the pack does
not have, is held. The groups come from how each surface faces: horizontal and named for a wing, the wings; any other horizontal one,
the stabilator; vertical, the fin. A group's surfaces must name one section.

**`tuneloop.py`.** `--targets`, `--wings-level-from` and `--log <file>`. The steps, each tool run as its own process so it reads
the pack as the last one wrote it:

| Step | Tools |
|---|---|
| 2, cyclic | `ratefit.py` |
| 3, pitch axis | `axisfit.py --step 3` |
| 4, main rotor and front drag | `rotortables.py`, then `axisfit.py --step 4` |
| 5, side axis | `axisfit.py --step 5` |
| 6, yaw axis | `tailfit.py`, then `axisfit.py --step 6` |

`diagnose.py` reads every target before the first step and after each (`--json`; its report and detail beside the log as
`<log>.step<n>.<run>.txt`). A step ends CONTINUE when every check that passed before still passes and none of its own misses is
left; GO BACK to the earliest step owning a check that passed and has moved past its tolerance, or a speed that no longer trims;
STOPPED when its own numbers still miss after it, with every one named and what its tools said was wrong, and the loop goes on to
the next step. It is DONE when a full pass from step 2 to step 6 goes back nowhere, the misses its STOPPED steps left listed at
the end; STUCK when one step sends it back to the same step twice. Every tool's writes and every step's end go to the log. Exit 0
only when DONE with nothing STOPPED.

Each pack keeps its loop logs in its own helisim folder, `logs/` (the AH-64D's `addons\fza_ah64_helisim\logs`). Its
`.hemtt/project.toml` keeps them out of every build, the same line in every pack:

```toml
[files]
exclude = [
    "**/logs/**",
]
```

**The order.**

1. **See where it stands.** Before changing anything:

   ```
   set BMKHS_CONFIG=<pack>\config\bmkhs_config
   python python/dev/windtunnel.py --targets python/dev/fits/<pack>_targets.txt
   python python/dev/trim6.py      --targets python/dev/fits/<pack>_targets.txt
   ```

   `windtunnel.py` imposes the real sideslip, bank, pedal and torque at each speed and prints what
   the aircraft needs to hold them - a factor on the main lift column, the side force fraction,
   the tail's thrust coefficient - beside what the pack has, and the attitude and stick that
   result beside the real ones. The three table values are free: their fits (steps 3 to 5) will
   move them. The attitude and the stick are what is left when everything else is satisfied. If
   THEY miss, no table fit will fix it: the lever is on the airframe ("Refitting an aircraft,
   start to finish", B). Change it in the pack and run both again. Last it prints how fast the hover turns at full stick, each way, and against the torque with the pedal at its stop,
   beside the targets' numbers. Each pair should be close.

2. **The cyclic** - `ratefit.py`, from `pitchRate` and `rollRate` in the pack's main rotor. **Even response** is the target: the stick is answered
   the same from the hover to the fastest speed fitted, both ways, and part stick by that part of it (the pack author, 2026-12-26).

   - **The number is the author's**, deg/s, read near the trim and brought to full stick, the SAS off. Show them what the flown tables give at every speed, `ratefit.py --check`, and they pick.
     It does not carry to another aircraft unless the author says so.
   - **How the tool reads it:** from level flight the stick moves a tenth of its travel, and the rate the aircraft picks up within 0.7 s is brought to full
     deflection. Close to the trim and that soon the response is a straight line and the airframe has not pushed back. The rate a second after full stick, and the net torque that is, are printed under it: read, not fitted.
   - **The rig has to show the flight's response first.** Fly the pilot's own moves on the build that flew, `loopbench.py --stick` for
     under a second each, and put the rates beside the log's. Do not divide a logged rate by the first part of a move: the pilot
     keeps pushing. Where they do part, leave that axis's key out and the tool leaves its table as it is.
   - **One number at each airspeed**, the same in all three rows, so the response is a straight line through the trim. It starts from
     the table's value at the stick each speed trims at, which leaves that trim where it was. It is solved to within 5%, the mean of the two ways.
   - **Start from tables that have flown**, fitted ones. A speed past the power curve is extrapolated: it is not fitted, and takes the
     next slower column.
   - **The collective dropped**, full aft, is printed as the autorotation check (E): what the stick adds over the nose's own motion.
   - **Never solve it with the aircraft held at its trim, on a held control, or with the SAS on** (G).
   - A speed that loses its trim on the way is held where it last trimmed, and named.
   - The disc's tilt is left alone, and nothing is taken off the cells for it.

   Do this first: these tables move the stick at every speed, and everything after is solved with them in place.

3. **The main rotor tables** - `rotortables.py`, the section above. Run it again whenever the
   cyclic tables or the front drag change: they move the trim attitude, and the attitude
   moves the torque.

4. **The side force** - `sidefit.py`. One `sideForceCorrection[]` row per airspeed that has both
   a sideslip and a bank, solved so the aircraft holds them with all six forces and moments
   balanced. Paste the rows into the main rotor.

5. **The tail** - `tailfit.py`. The pack author gives it how fast the hover turns against the torque, in the pack's tail rotor, and the pedal's curve, in the targets file. It
   solves and writes both tables:

   ```
   python python/dev/tailfit.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from <kt> --log <file>
   ```

   This is the procedure, for a counter-clockwise main
   rotor; a clockwise one is mirrored. It is the only one, on every aircraft (the pack author, 2026-12-23):

   1. **Full left pedal sets the turn rate.** The pack author gives it. Full left is the anchor because it needs the most pedal: it
      has to beat the main rotor's torque and still turn the aircraft. It is tuned to that rate, then left alone.
   2. **Zero pedal cancels the main rotor's torque.** Rotor at full operating speed, collective fully down, on the ground. Zero is
      adjusted until the nose holds straight.
   3. **Full right follows the line** through those two points. It is not tuned.
   4. **Over the speed range, the pedal follows the main rotor's power curve.** The starting point is an OGE hover, where the most pedal
      is required. From there it follows the power curve to neutral by the airspeed the tool is given (the AH-64D's is 90 kt). Past
      that point, progressively more left pedal is required. Full left stays where step 1 put it; zero is adjusted at each speed so
      level flight lands on that curve, and full right follows. If the pack author gives `pedalCurve` (kt:pedal), level flight's pedal is a
      smooth curve from the hover's pedal through those points, in place of the power curve and `pedalNeutral`.
   5. **Fly it.** The pack author judges it. With the ball centered at 90 kt, 2 to 3 deg of right sideslip is correct on the AH-64D.
   6. **Then tune auto pedal,** so a held pedal turns the nose at the same rate in both directions ("Tuning auto pedal from a flight").

   **Setting it up, on every aircraft** (the pack author, 2026-12-25). The rate goes in the pack's tail rotor, the rest in the targets file. Do not ask how, and
   do not use another curve:

   1. `yawRate`: how fast the hover is turning against the torque one second after the pedal goes to its stop, deg/s, OGE, at the fit weight, the SAS off. The tool flies that turn and solves full left for it. It also sets where the
      hover sits, since the pedal is a line from zero to full left: the AH-6J hovers on 0.57 left at 105, 0.74 at 60 and 0.88 at 30. **The fit weight only.** Say in the report what the heaviest hover on the chart takes; it does not change the number.
   2. The OGE hover's pedal is not given. The tool calculates it at the pack's `fitGrossMass`.
   3. `pedalCurve`: only the airspeeds that define the curve, `kt:pedal`, + right. First neutral, then the next defined speed past it.
      The tool draws one smooth curve from the hover's pedal to 0 at neutral, then smoothly more left to the next speed, and holds that past it.
      From neutral to that speed the pedal moves about 0.25 left, not near full left (the pack author, 2026-12-24).
   4. **No rate at speed is asked for: the curve defines the fall-off over speed** (the author, 2026-12-26). `rateYaw` starts from what the aircraft flew with, and the hover's response falls to it in the shape of the pedal curve, hover to neutral, with no `rateYawBy` in the file (an ease of its own left a dip the author saw on the graph). Then
      check a climb. The curve is level flight's, and climb power needs pedal past it: the AH-6J at 40 took 0.98 left at 57% torque, 33 to 72 kt. At 55 the same climb works out at the hover's 0.75 (pedal past the curve goes by old over new).
   5. Run `tailfit.py --targets <file> --wings-level-from <kt> --log <file>`. It writes both tables and prints every speed beside the curve.
   6. Read the check: zero pedal leaves nothing over on the ground, every speed that trims is on the curve, the hover turns at `yawRate` against the torque.

   ```
   rateYaw     = 55               # the pedals' response at speed, a tool setting
   pedalNeutral = 80              # kt, sets no pedal while pedalCurve is given
   pedalCurve  = 80:0 130:-0.25   # neutral at 80 kt, 0.25 left at 130; the author's points between go in too
   ```

   | AH-64D, flown 2026-12-26 | OGE hover | 20 | 40 | 70 | 90 | 100 | 120 | 130 | 140 kt |
   |---|---|---|---|---|---|---|---|---|---|
   | Pedal | -0.481 | -0.311 | -0.160 | -0.015 | 0 | -0.023 | -0.119 | -0.182 | -0.250 |

   | AH-6J, 2026-12-26 | OGE hover | 10 | 20 | 30 | 40 | 60 | 80 | 100 | 130 kt |
   |---|---|---|---|---|---|---|---|---|---|
   | Pedal in level flight | -0.576 | -0.467 | -0.362 | -0.263 | -0.175 | -0.046 | 0 | -0.055 | -0.250 |
   | The pedals' response, a share of the hover's | 100% | 87% | 75% | 64% | 54% | 39% | 34% | 34% | 34% |

   The line stays straight: full left is the defined point, there is no bend in it and no mixing added to get one. Everything is at the fit weight, out of ground effect.

   **Fit the pedals the way the aircraft is flown, ball centered:** `--wings-level-from 40`. Fitted at no sideslip, the AH-6J was on its curve only when banked: wings level it needed 0.54 left at
   80 kt, where the curve is neutral. **Give the tail a column every 10 kt or so:** between far ones the pedal leaves the curve by 0.1 and the rate is anything.

   What the tool does with it:

   - **The hover** is flown: the pedal to its stop and held, the SAS off, the rate one second later. **At speed** the same, the mean of the two ways, solved at every column.
     With no `rateYaw` in the file every speed past the hover keeps the pack's own full left, times what the hover's changed by. The UH-60 is fitted so: 80 in the hover fades to 28 left at 60 kt and 7 at 100, every speed on its pedal curve. On the OH-6A it left no pedal at all from 120 kt (2026-12-26): read the pedal left at every speed first, and give `rateYaw` where it runs short.
   - **The hover's pedal is calculated** at the pack's `fitGrossMass`, in an OGE hover, on a standard day (sea level, 15 C): where the line
     meets the thrust that hover needs. The tool stops if the targets file is at another weight or in other air. A faster hover rate brings it toward center.
   - **The curve:** pedal = hover pedal x (torque - torque at neutral) / (hover torque - torque at neutral), the torques off `curve`.
   - **Mixing** is added to the pedal before the table is read, so each point is placed where it puts it. Full collective to yaw mixing
     leaves the pilot little pedal to fly, and little right pedal on the ground with the collective down: the UH-60 flies half of its
     mixing unit's.
   - **Three rows, no `controlMap[]`.** A map bends the pedal and moves the hover off the line: the AH-64D's put it at 0.49 left for 0.61.

   Shape the pedal with the power curve, never the thrust. The thrust the aircraft needs falls with the torque too, so a table scaled by
   it takes the same left pedal at every speed (the AH-64D's first try, flown 2026-12-23: 0.48 left at 66 kt).

   A second run moves the rows in the third decimal, more where a column is steep (the AH-64D's 140 kt).

6. **Once more round.** Steps 4 and 5 move each other a little (the tail's thrust is a side
   force; the side force decides the sideslip the fin works at). Paste, then run `sidefit.py` and
   `tailfit.py` again: the second pass changes rows in the third decimal place. Stop there. An
   aircraft with no side force fit runs `tailfit.py` again alone: its drag is read off the rows it
   replaced, so the second pass should print the first's back.

7. **Check everything** - `trim6.py`. Every column, every speed, against the targets file. A
   speed that prints `NO` does not trim.

8. **Stability** - `stability.py`. See below. Run it once, put one line in the report, and go on. It does not hold
   a build.

9. **The loop gains follow the control power.** The SAS, the holds, the rate commands and auto
   pedal are sized against what the controls do. If a fit changed the pedal's yaw power or the
   cyclic's pitch or roll power by a factor, the gains on that axis were sized for the old one: scale them by
   old over new (the AH-64D's yaw rows went up four times when its pedal came down to the real
   power). The SAS authority is the aircraft's; leave it.

   **Pitch's and roll's factor is the old rate over the new**, both from today's tools with the SAS off: `ratefit.py --check` on the build whose gains flew, over `ratefit.py --check`
   on the new one, the mean of both ways over the speeds that were fitted. **Yaw's is the tail's own lift, old over new: full left less full right in the hover column** (the UH-60: 0.630 over 1.422, x0.443). Take it once, when the tables have settled.
   Then the pedal key and the heading hold are tuned on the bench ("Tuning auto pedal from a flight"), not left at the scaled number.

   Which rows follow which axis (as `fits/uh60.txt` step 9; the fields are `fmc.hpp`'s):
   - pitch: `Sas` `pitch[]`, `AttitudeHold` `posPitch[]` and `attPitch[]`, `FlightDirector`
     `pitch[]`, `pidRateCommandPitch[]`, `pidAutoTaxi[]`;
   - roll: `Sas` `roll[]`, `AttitudeHold` `posRoll[]` and `attRoll[]`, `FlightDirector` `roll[]`,
     `pidRateCommandRoll[]`, `pidAutoTaxiRoll[]`;
   - yaw: `Sas` `yaw[]`, `HeadingHold` `hdg[]` and `trn[]`, `FlightDirector` `yaw[]`,
     `pidRateCommandYaw[]`, `pidAutoPedalHdg[]`, `pidAutoPedalNtt[]`, `pidAutoPedalAero[]`.

   Scale kp, ki and kd; leave the limit, the fourth value. Rows that output an attitude or the
   collective are not scaled: `AttitudeHold` `spdPitch[]`, `FlightDirector` `ias[]`, `hvrPitch[]`,
   `hvrRoll[]` and `vs[]`, and `AltitudeHold`. Scale the rows as the pack has them, and write each
   gain to 4 significant figures.

   **The keys ask the same rates** (the pack author, 2026-12-27). A held key and full mouse travel ask `pitchRate`, `rollRate` and `yawRate`; a key's first 0.15 s, the tap, asks a quarter of it (`RATECMD_TAP_SHARE`).
   There is nothing to set. The key holds that rate with the SAS and the airframe in it, so in flight it takes more than full control gives on its own: expect the control on its stop on a long press where the SAS works against
   it, and the rate a little under. The control also touches its stop as a key is first held if the rate still to go times the row's `kp` is over 1.
   The SAS and the holds add to the control after the pilot's input, in plain travel. With one number at each airspeed a unit of
   travel does the same either way, from any trim, for them as for the pilot.

10. **Build, fly, read the log.** Fly with the flight log on (CBA setting Enable Flight Log).
    Then compare like with like - the rig at the flight's own weight, and at the pedal and power
    the pilot actually had - and `replay` the steady stretches:

    ```
    python python/dev/trim6.py --targets <file> --gwt 9039 --kt 98 --hold pedal=-0.15
    python python/dev/airframe.py replay <Arma3.rpt> --gwt 9039
    ```

    If the rig and the flight disagree, the rig is wrong: find out why before fitting anything
    to either.

**Checking stability.** `stability.py` measures each speed two ways:

```
python python/dev/stability.py --targets python/dev/fits/<pack>_targets.txt

   90 kt | pitch per deg  -1.55, yaw per deg  -3.91 | damping per deg/s: pitch -1.680 roll -0.881 yaw -0.706
         | pitch, every 4 s: +0.0 +0.2 +0.2 +0.1 -0.0 -0.1 -0.1 -0.1 -0.1 -0.0 +0.0
         | sideslip, every 2 s: +5.0 -0.7 -0.0 -0.1 -0.1 -0.1 -0.1 -0.1 -0.1 -0.1 -0.0
```

- **Static** - the moment the airframe makes when it is turned off its trim with the controls
  fixed, in kNm. `pitch per deg` is per degree of angle of attack, `yaw per deg` per degree of
  sideslip. **Negative is stable**: nose up brings a nose-down moment; air from the right brings
  the nose right into it. The damping numbers are the moment per deg/s of rate, negative when the
  turn is resisted.
- **Flown** - the aircraft flown on the rigid body from that trim, controls held and the SAS
  damping: from a 1 deg/s pitch kick, and from 5 deg of sideslip off. A trace that dies away is
  stable. One that grows is not, whatever the static numbers say.

A slow pitch wander of a few degrees that comes back is a helicopter's phugoid, and real. A
static number that is positive while the flown trace still returns is printed as a note: the
damping is carrying that speed, and it is where the aircraft will first go wrong if a later change
eats the margin. `UNSTABLE` means the flown trace left, with the controls frozen for 40 s and nobody on the stick. The pass mark has no
outside source: the OH-6A fit it called UNSTABLE at six speeds was flown and was pleasant to fly (2026-12-15). Report it
and fly the aircraft. The surfaces that
buy pitch stability are the stabilator and the wings behind the center of mass; the fin and the
tail rotor buy yaw.

**Reading a miss.** Not every target will land, and the fit record should say which and why. The
AH-64D's, with every part at its own values:

| | Real | Rig | |
|---|---|---|---|
| Sideslip 40 / 70 / 90 / 120 / 140 kt | 6 / 2 / 2.5 / 4 / 5 | 6.1 / 2.0 / 2.5 / 4.0 / 5.0 | fitted |
| Hover bank | 3 deg left | 3.0 | fitted |
| Pitch attitude, 90 kt | -5 | -5.2 | lands |
| Pitch attitude, 120 kt | -8 | -6.7 | accepted: the levers that reach it cost stability |
| Forward stick, 90 / 120 / 140 kt | 0.26 / 0.50 / 0.68 | 0.28 / 0.63 / 0.86 | accepted: the stick runs out past 140 kt |
| Lateral stick | 0.11 to 0.24 left | 0.03 to 0.05 left | never right of center, smaller than real |
| Torque | the chart | 1 to 4.5 points above it | see below |

**The AH-64D as it stands**, in the rig, on the cyclic, tail and curve this guide describes:

| kt | 0 | 40 | 70 | 90 | 100 | 120 | 130 |
|---|---|---|---|---|---|---|---|
| Full stick, forward / aft, deg/s, for 50 | 51 / 48 | 51 / 49 | 50 / 50 | 50 / 50 | 49 / 51 | 50 / 50 | 50 / 50 |
| Full stick, left / right, for 100 | 98 / 102 | 97 / 104 | 98 / 102 | 98 / 102 | 98 / 102 | 99 / 102 | 98 / 103 |
| Torque, %, for the curve's | 94.0 / 94 | 62.1 / 62 | 48.0 / 48 | 52.0 / 52 | 56.1 / 56 | 72.1 / 72 | 85.0 / 85 |
| Pedal, on its curve | -0.342 | -0.100 | +0.002 | 0 | -0.027 | -0.124 | -0.185 |

The hover turns 90 deg/s against the torque. It is the fit of 2026-12-27, on Core's rotor damping of that day, NOT FLOWN, wings level from 40 kt: 20 kt closes on it, 82.0% torque for 82. The nose is about -7.3 at 120 kt for -8. The table before it is an older fit's,
kept for how a miss is written down. That one is from before 2026-12-18, when the main rotor fit trimmed in the pitch plane with
the pedal centered and did not see the power the tail takes at the real pedal: after the tail fit
the six-axis torque sat a little above the curve, or under it once `tailfit.py`'s rows were in (the
AH-64D, 2026-12-16, 2 to 6 points under from 40 to 140 kt). `rotortables.py` now trims with
`trim6.py`'s six-axis trim, the pedal solved: on the AH-64D the two agreed within 0.1% at the eight
other speeds `trim6.py` prints (0, 20, 70, 90, 100, 120, 130, 140 kt, 18,000 lb); 40 kt `trim6.py` did not trim (fits/ah64d.txt 27). NOT FLOWN. `windtunnel.py`'s main lift factor says how much lift each column
is short of at the chart's torque.

**The AH-64D, worked.** Its targets file is `python/dev/fits/ah64d_targets.txt` and its fit record
`python/dev/fits/ah64d.txt`. The runs below are old, from before the
tail's three rows and the cyclic's tables, and only show what the tools print; the order to run them in is table D's.

```
set BMKHS_CONFIG=E:\AH-64D\addons\fza_ah64_helisim\config\bmkhs_config
python python/dev/sidefit.py    --targets python/dev/fits/ah64d_targets.txt
   90 |   +2.5    +0.0 |  +0.0621  (+0.0621)  |   +0.276 (+0.275)   +0.030 (+0.11)    -5.22  0.360   53.2%


python python/dev/trim6.py      --targets python/dev/fits/ah64d_targets.txt
   kt | pitch (real)   | bank  (real) | sideslip (real) | pedal   (real)  | cyc fwd (real)  | cyc left (real) | coll  | torque (real)
    0 |  +1.11 (     ) | -3.00 (-3.0) |   +0.00 (+0.0)  | -0.330 (-0.330) | +0.051 (-0.07)  | +0.050 (+0.06)  | 0.639 |  98.5% ( 94.0)
   90 |  -5.22 ( -5.0) | +0.00 (+0.0) |   +2.54 (+2.5)  | +0.274 (+0.275) | +0.275 (+0.26)  | +0.030 (+0.11)  | 0.360 |  53.2% ( 52.0)
  140 |  -9.08 (     ) | +0.00 (+0.0) |   +5.00 (+5.0)  | +0.051 (+0.050) | +0.862 (+0.68)  | +0.052 (+0.15)  | 0.684 | 103.6% (101.0)

python python/dev/stability.py  --targets python/dev/fits/ah64d_targets.txt
  Flown stable at every speed checked.
```

### The FMC

SAS, the attitude, altitude and heading holds and the flight director are declared in `class FMC`, beside the
flight control gains, one class per feature - `fmc.hpp` is the field reference. A feature
not declared does not exist. Each takes a `gate[]` in component form for what it needs to
work - the hydraulics its servos run on, the bus its computer runs on - and drops out while
the gate is shut. Its gains, switch speeds, breakouts and authority are the aircraft's.

```cpp
class FMC {
    class Sas {
        gate[]      = {{"UTIL_HYD", 1260}, "bmkhs_dcBusOn"};
        authority[] = {0.2, 0.1, 0.1};
        pitch[] = {...}; roll[] = {...}; yaw[] = {...};
    };
};
```

The flight director's modes and targets are Core's own actions (`bmkhs_fd<Mode>`,
`bmkhs_fd<Target>Up/Dn/Sync`, `bmkhs_fd<Target>Target`). A cockpit button or knob calls them
through `bmkhs_fnc_inputControlHandle` / `bmkhs_fnc_inputAnalogHandler` by the same names a
keybind uses, and passes the aircraft. A dragged knob passes its position as a fraction of the
target's range - the pack converts its animation to that, Core does the rest. The aircraft
writes `bmkhs_fdWaypoint` for NAV.

The director works in m, m/s and deg and publishes its targets that way; its config is in
pilot units (ft, kt, fpm), converted as read. A readout converts the target to whatever the
cockpit shows. Every command is eased onto at a declared rate, so a target step never steps a
control. ALT and ALTP fly pressure altitude, `bmkhs_barAlt` - the environment's base altitude
included, as the barometric altimeter reads it; RALT flies radar height. HVR slows the aircraft to a stop at `hvrDecelKts` and engages the attitude hold's
position hold over the spot; it has the cyclic, so HDG / NAV turn by pedal under it.

### Control mixing

For an airframe whose controls are mixed - the UH-60's mixing unit, compensating its canted
tail rotor - declare `class ControlMixing` beside the flight control gains. An airframe with
none declares nothing.

Each mix adds control travel to one rotor axis from one control's position:

```cpp
class ControlMixing {
    class YawToPitch {
        source  = "pedal";       //"collective" (0..1) or "pedal" (-1..1, + right; the pilot's, over its trim)
        target  = "pitch";       //"pitch" (+ fwd), "roll" (+ left), "yaw" (+ right pedal) or "collective" (+ up)
        table[] =                //{source position, added travel}
        {
         {-1.0, -0.060}
        ,{ 1.0,  0.060}
        };
    };
    class CollectiveAirspeedToYaw {
        source     = "collective";
        target     = "yaw";
        table[] =
        {
         {0.0,  0.000}
        ,{1.0, -0.050}
        };
        airspeed[] =             //optional scale by airspeed, {knots, scale}
        {
         {  0, 1.0}
        ,{ 40, 1.0}
        ,{100, 0.0}
        };
        gate[]     = {"bmkhs_fmcYawOn", "bmkhs_dcBusOn"};
    };
};
```

A `"collective"` source is the collective the rotor gets - the pilot's plus what the altitude
hold or flight director adds - so the mixes work against coupled power changes too. A `"pedal"`
source is the pilot's pedal over its trim, auto pedal's included, before any mix - as the UH-60's
mixing unit takes it (NASA CR-166309 fig. 5.1.6(c): the pitch mix reads THRSUM; fig. 5.1.6(d):
THRSUM sums XP+2, XP+1, XPOLS and XPILS - the pilot's input, the simulation's trimming input, the
FPS and the SAS actuator, as the report's Flight Control System Module description, item (e),
names them on the pitch channel). Core's sum leaves out the FPS and SAS: the SAS and the heading
hold add to the tail rotor after the mixes, so they do not drive a pedal mix.

**From a published mixing unit.** Its gains are in degrees of blade pitch per degree or inch of
control. Turn each into Core's units through the real travels: the collective's whole travel is
0..1, each cyclic and pedal axis -1..1 over its travel either side of center. A mix onto a rotor
axis adds travel in that axis's own units, so a degree of cyclic it adds is divided by the
degrees a unit of stick gives.

Then fly it. A mix that gives a large, uncontrolled response is too big: scale it down until it
does not. The UH-60's YawToPitch at its published 0.309 pitched the nose up past the attitude hold
as auto pedal stroked the pedal through 50 kt; it flies at 0.060, 0.2 of it (fits/uh60.txt).

Where the tail rotor's pitch range is wider than what the pedals give it, map the tail rotor's
range onto the yaw axis's -1..1, then give the pedal its share with a pedal-to-yaw mix. The UH-60:
- Tail rotor pitch is 7.0 deg + 16 deg per unit of collective - 14.9 deg per unit of pedal.
- The head stops are 36.5 and 4.5 deg, so -1..1 is 32 deg, 16 deg a unit.
- `CollectiveToYaw` carries the 7.0 deg and the collective's 16 deg: {0, +0.844}, {1, -0.156}.
- The pedal alone moves the axis a unit, 16 deg; `PedalToYaw` takes it back to the real 14.9
  (0.931): {-1, +0.069}, {1, -0.069}.

**No gate means mechanical** - linkage, always applied. **A gate makes it electronic**: every
entry must hold, in the same form as a component gate. Gate an FCC-driven mix on its FMC
channel and the bus that powers the computer, so it drops out with either.

The per-axis totals are published as `bmkhs_mix<Axis>Out` and
added to the rotor's control sum (see the Reference). Use the signs above - they are Core's
control conventions, not the aircraft manual's.

The mixes read the previous frame's controls: `fn_fmc` runs before the input is written. The
rig (`python/dev/airframe.py`) applies them the same way otherwise - each mix on the collective
the rotor gets or the pilot's pedal, the cyclic and pedals held to their stops -
on the same frame's controls, and with every gate open (the rig has no systems). Every fit flies the
mixing: leave it out and the fit is wrong. `tailfit.py` keys the tail rows on the pilot's pedal with
the mixing added, so each stop is the pilot's; `rotortables.py` flies it in its trims
and its peak-lift step. Every tool reads the pack's `ControlMixing`; a pack with none gets none.
`forces.py` works the collective and pedal mixes out on the rotors unmixed - it is for an
aircraft with no published mixing (step 8 of the main rotor fit).

### Core's rigid body

Arma's helicopter classes turn the aircraft toward its own velocity vector on every step, whatever
its config says. With nothing from Core acting, an AH-64D thrown 5 deg off its velocity at 90 kt
swings its nose 5 deg toward it in two seconds. In flight that reads as a yaw moment no force
accounts for, and the aircraft will not hold the sideslip its tables were fitted to.

`useCoreRigidBody = 1` in `class BMKHS_HeliSim` has Core move and turn the aircraft itself: the six
degrees of freedom of the airframe, integrated by Core (Padfield, *Helicopter Flight Dynamics*,
Eqs. 3.1-3.6). Each frame in flight every force is gathered instead of being handed to Arma. The
forces over the mass, plus gravity, change the velocity; the moments about the center of mass,
through the whole inertia tensor and with the gyroscopic coupling between the axes, change the body
rates; the rates turn the attitude and the velocity moves the position; and all four are written to
the aircraft. On Core's wheels (Wheels and suspension, below) it has the aircraft on the ground
too: the struts and tire grip are forces of the frame like any other, so nothing of Arma's - its
damping among them - moves or turns it there. Under Arma's physics a taxiing UH-60 turned at 3.4 deg/s
on full pedal, the same at 3 kt as at 6 kt (flown 2026-12-11). Arma's physics has the aircraft
while it is held on its wheels, on the ground without wheels, and for a second
(`RIGID_BODY_CONTACT_TIME`) after touching anything (`EpeContactStart`): collisions are Arma's.
What one of Core's wheels on the ground stands on - the terrain, a roof, a deck - is not a
collision: it is the model's own wheels, which Core's carry (`bmkhs_fnc_rigidBodyContact`). With the
flight log each touch writes a `CONTACT` line - `arma` or `ignored`, what it touched, the point in
the model frame, and what the wheels on the ground stand on.
Arma steps the aircraft once more after each write, so while the rigid body has it the wheels read
Core's velocity, rates and position, not the engine's.
Core limits the result: the body rates to 240 deg/s in pitch, roll and yaw and the speed
to 250 kt (`RIGID_BODY_RATE_MAX_*`, `RIGID_BODY_SPEED_MAX` in `core.hpp`) - above what an aircraft
should be fitted to reach, so only a runaway meets them.

```cpp
useCoreRigidBody = 1;                    //class BMKHS_HeliSim
inertia[]         = {66225, 9933, 68326};   //helisim_mass.hpp - the tensor's diagonal {pitch, roll, yaw}, kg m2
inertiaProducts[] = {-83, 143, -1921};      //its off-diagonal terms {xy, xz, yz}, kg m2
```

The tensor is about the center of mass in model space (x right, y forward, z up). Take it from flight
test or a report where there is one, as the OH-6A's is (NASA CR-3144); otherwise from the model's
geometry LOD, which is what Arma turns the aircraft on. Nothing damps the rates but the
aircraft's own parts - every rotor and surface meets the air at its own point, the airframe's
turning included - and Arma's own rate damping, several times a real helicopter's, no longer acts.
Pitch, roll and yaw response therefore change with the switch: fit the cyclic's lift tables and the
tail rotor rows with it on. With the switch off Arma's physics moves the aircraft as before. The
blade element rotor (`fn_rotorBlade`) applies its forces directly and does not work with it.

**Turning it on is a refit, not a switch.** An aircraft fitted under Arma's physics was fitted
against Arma's damping and its pull on the nose. With the rigid body on, do "Fitting the whole
aircraft" (above) from the top: the cyclic's lift tables for the rate the stick should give, the main
rotor tables, the side force rows, the tail rows, then `stability.py`, then the loop gains - the
SAS, the holds, the rate commands and auto pedal were all sized for the control power the aircraft
had before. Resize `pidAutoPedalAero[]`'s third value: on the rigid body it is pedal per deg/s of
yaw rate ("Tuning auto pedal from a flight", below).

With the nose free the trim ball answers the pedals as it does in the aircraft: pedal turns the nose
against the airstream, the ball follows the sideslip, and stepping on the ball centers it. Heading
hold's turn coordination and auto pedal work the pedals that way with the switch on. Draw the ball
to the low side at every speed (minus `bmkhs_aero_beta_g`); a display that turned it about at speed
for Arma's physics reads backwards here.

A pack can draw the ball on a display it does not own, such as another mod's helmet display. Put
that mod in `requiredAddons`, so the pack loads after it, and reopen its classes exactly as it
declares them, with the same parents, `Turrets` and `MainTurret` included, down to each seat's
display. On the display's ball bone override five keys: `source = "user"`, `sourceIndex`,
`sourceScale = 1`, `min = -1` and `max = 1`. The index must be one nothing else uses (no
`source = "user"` on it in the mod's displays, no `setUserMFDValue` on it in the mod's scripts) and
under the vehicle's `mfdMaxUserValues`, 50 unless it sets more (BI wiki, `setUserMFDValue`). Every
frame, on each crew member's own machine, set that value (`setUserMFDValue`) to minus
`bmkhs_aero_beta_g` over 0.15 g, clamped to -1 to +1, so -1 must draw on the left. Check the side
in game: on BW-Mod's Tiger HMD, with the mod's own `minPos[]` at x 0.41 and `maxPos[]` at x 0.59,
+0.21 drew left of centre (2026-12-13; why is not known), so the EC665 overrides both, `minPos[]`
at x 0.59 and `maxPos[]` at x 0.41. 0.15 g is the AH-64D's full scale
(`fn_avionicsSlipIndicator.sqf`) and the UH-60's (its trim ball bone's `min` and `max`). Core sends
`bmkhs_aero_beta_g` to every machine, so each seat draws its own ball, as the AH-64D's IHADSS
does. The EC665 keeps the AH-64D's reading of `bmkhs_useCoreRigidBody`: if Core turns its rigid
body off on a config error (`fn_rigidBodyVariables.sqf`), the ball turns about from 10 kt, fully at
30 kt, as the AH-64D draws it on Arma's physics. On a machine that does not own the aircraft that
switch is nil until Core has configured its copy, so set nothing until it is there: a guess turns
the ball about at speed. The EC665 pack does this for BW-Mod's Tiger HMD on user value 0
(`config/custom/hmdTrimBall.hpp`, `config/cfgVehicles.hpp`,
`functions/custom/fn_updateTrimBall.sqf`). Where the mod declares the same class twice in one
class (BW-Mod's Tiger declares `MFD` twice for each seat with a helmet display, once for it and
once for a cockpit screen, and its RMK declares `Turrets` twice), check in game which copy the
patch landed on: on the EC665's first flight with it (2026-12-13) the pilot's helmet display
(`BWA3_Tiger`) took it, and with the ends swapped its ball reads correctly (flown 2026-12-13). The
gunner's reads correctly too (flown 2026-12-13).

In multiplayer the rigid body's velocity, rates and whether it is flying the aircraft ride in the
packed running state, and a machine that does not own the aircraft keeps its position and attitude
where it draws the aircraft, so a new owner carries on from there. The tensor is config: every
machine builds its own.

### Tuning auto pedal from a flight

Auto pedal is the pilot's feet for players without pedals. It is not an assist laid over the
controls: the foot it moves IS the pedal, at a pilot's pace. Each regime's row in
`helisim_flightControls.hpp` is the law that decides where the foot goes:

| Row | Regime | Holds | Its numbers |
|---|---|---|---|
| `pidAutoPedalHdg[]` | hover; on the wheels under 10 kt | the heading | pedal per deg of heading error |
| `pidAutoPedalNtt[]` | accelerating, low; on the wheels above 10 kt | the nose on the ground track | pedal per deg of track off the nose |
| `pidAutoPedalAero[]` | above 50 ft and 50 kt | the ball centered | pedal per g of ball |

Each is `{kp, ki, kd, limit}`.

**The limit is the most pedal the loop can hold.** It bounds what the integral can push, and the
loop takes over from wherever the foot is - the hover's hold, taken after a turn, from the yaw
trim - clamped to it. A limit smaller than the pedal the
regime needs does two things: the loop cannot reach trim, so it sits with a standing error (the
AH-64D's hover held 9 deg off its heading on a 0.15 limit, needing 0.50 of pedal), and at the
hand-off from the regime before it the foot is thrown back inside the limit - the wrong way.
Size it from the pedal the aircraft trims at in that regime: the hover and nose-to-tail rows,
which the wheels use too, the whole pedal; the forward-flight row enough for every level trim and a climb, and no more, because on a
full-power acceleration the ball-centered pedal can lie beyond the stop and the loop will walk
the foot to wherever the limit lets it.

**On Core's rigid body the forward-flight row's third value is yaw damping.** `kp` and `ki` are
pedal per g of ball. `kd` is pedal per deg/s of yaw rate - the same thing the hover and
nose-to-tail rows' `kd` is in effect, since theirs acts on the rate of a heading. The ball is a
poor thing to steer by alone: on the rigid body it answers the pedal late, and the wrong way
first (the tail's own side force arrives before the sideslip it causes). A foot that read only
the ball lagged every torque change. Dropping the collective at 80 kt and pulling it back sent an
AH-64D into a 100 deg/s yaw swing. With the nose damped the foot answers a swing at once, and `ki`
can be raised for pace. `ki` raised WITHOUT it goes unstable. (Under Arma's physics the row's
`kd` still acts on the ball's rate, as it always did.)

**Tune it against flights, on the bench.** `python/dev/loopbench.py` takes a window out of a
logged flight - the collective the pilot moved, the attitude they held - and re-flies it on the
rig's rigid body with the row you give it working the pedal.

1. **Fly the pattern yourself.** Auto pedal off, real pedals, flight log on: collective changes
   at cruise, a climb-out at high power, a turn, and trim the ball each time. That flight is the
   reference for what the feet should do and how fast. (The AH-64D's: a 15-point torque change at
   92 kt, the ball out to 0.018 g, 0.2 of pedal put in over about 4 s, the ball back inside 0.006
   g ten seconds after the collective moved.)
2. **Fly auto pedal and upset it.** With the row as it stands: the same, then drop the collective
   to the floor and pull it back. The log of what it did wrong is a window too.
3. **Find the times.** `python python/dev/flightlog.py <rpt> --csv out.csv`; the `t` column is
   the bench's `--t0`. Start each window a second or two before the collective moves, with the
   aircraft steady.
4. **Check the bench on each window.**

   ```
   python python/dev/loopbench.py <rpt> --t0 222 --secs 16
   ```

   With no rows it flies only the logged foot. The rig's ball and sideslip should follow the
   flight's. If they do not, do not tune on that window - most often the pack on disk is not the
   pack that flight was flown with: a replay is only good against the rows that were in the game.
5. **Fly the candidates.** Several rows at once, on every window:

   ```
   python python/dev/loopbench.py <rpt> --t0 222   --secs 16 --rows 2.4,8,0.03,0.5 2.4,4,0.03,0.5
   python python/dev/loopbench.py <rpt> --t0 125.5 --secs 14 --rows 2.4,8,0.03,0.5 2.4,4,0.03,0.5 --step 0.5
   ```

   Each prints the foot, ball, sideslip and yaw rate through the window, then the largest yaw rate
   and sideslip, the seconds the ball spent outside 0.006 g, how far the foot went, and its
   fastest stroke over 0.1 s.
6. **Choose on all of them together.** Pace on the collective change, calm on the upset, the foot
   short of its stop in the climb, the ball back in the turn. A row that wins one window and loses
   another is not the answer. Then build and fly it.

**Re-fly an upset on the pilot's own stick.** With `--stick` the bench flies the logged cyclic over the
logged force trim, from the logged rates, in place of its hands, and prints pitch and the three rates
beside the flight's:

```
python python/dev/loopbench.py <rpt> --t0 97.2 --secs 3 --step 0.2 --stick
python python/dev/loopbench.py <rpt> --t0 169  --secs 6 --step 0.2 --stick
```

Fly a window the change does not touch first: if the rig does not follow the flight there, do not trust
the next one. Nothing holds the attitude, so keep a window to a few seconds - and once the rig leaves the
flight, the pilot's later stick answers an upset the rig is not in.

What the AH-64D's row came from, `{2.4, 8.0, 0.03, 0.50}`:

| | `ki` 4.0, no yaw damping | `ki` 8.0, `kd` 0.03 on the yaw rate |
|---|---|---|
| Collective down at 95 kt: ball outside 0.006 g | 14.5 s | 7.0 s |
| Pilot's own collective change at 92 kt | 8.0 s | 5.5 s |
| Collective dumped at 80 kt: largest yaw rate | 27 deg/s on the rig, 100 in the flight | 16 deg/s on the rig |
| `ki` 8.0 with no yaw damping | diverges | - |
| 117 kt turn: ball outside 0.006 g | 3.0 s | 4.5 s |

The yaw damping costs a second or so in a turn entry, where the foot briefly holds the nose
against the turn. Past `ki` 8 the collective case gains little and the turn loses more.

**The hover, and the pedal keys.** In the hover auto pedal holds a heading. A tap moves that heading by
1 deg, and a held key asks for a rate of turn. What happens, by event (`fn_inputAutoPedal`,
`fn_inputRateCommand`, `fn_inputWrite`):

| Event | What the foot does |
|---|---|
| On skids | The collective's pedal, the pack's `autoPedalCollective[]`: neutral at flat pitch, coming in with the lever. No heading is held |
| Lift-off | That pedal is the trim, and the heading is held from it |
| The collective moves in the hover | The foot moves with it, at once. The heading hold does the rest |
| Accelerating | The collective's pedal fades out, to nothing at the row's speed. From there the loops have all of it |
| Slowing to the hover | It washes back in with the speed, the collective moving or not |
| Key down, up to `AUTOPEDAL_TAP_TIME`, 0.25 s | The heading held moves `AUTOPEDAL_TAP_DEG`, 1 deg. The hold keeps the foot |
| Key held past it | A turn. The rate asked builds at `RATECMD_EASE_YAW`, 80 deg/s2, from the press, to the tail rotor's `yawRate`. The foot is the trim plus what `pidRateCommandYaw[]` puts in for the rate still missing |
| Key up after a turn | It eases to the trim, less `AUTOPEDAL_FEEL` per deg/s of yaw left |
| The turn stopped: yaw under 2 deg/s, or the foot on the pedal it was easing to | The heading there is held on `pidAutoPedalHdg[]`, starting on the trim |
| A tap while a turn is still stopping | Kept, and added to that heading |
| Yaw under 1 deg/s for 0.5 s, no key | The foot is the new trim |
| The HOTAS has the pedals | The foot and the trim follow the pedal and no heading is held, so the keys take over from where it is |
| Touchdown on skids | On the collective's pedal again, and to neutral as the lever goes down |

A tap moves the heading, not the rate, because no rate works for both: the pilot's taps are 0.10 to 0.24 s
long, and a rate that built at 30 deg/s2, as it did then, had asked for 3 to 7 deg/s by then, which moved the OH-6A's nose
next to nothing. The turn counts its build from the press, so waiting out the tap costs it nothing.

**The heading hold's three tests.** On the bench, all three before every build that touches the tail, the gains or the row:

```
python python/dev/loopbench.py --trim 0 --secs 12.2 --step 0.5 --keys 0:1 L:2.2 0:9 --targets <file> --hover pack pack/<1.5 times the row>
python python/dev/loopbench.py --trim 0 --secs 6 --step 0.1 --keys 0:1 R:0.12 0:4.88 --targets <file> --hover pack
```

1. **Let go of a turn**, left and right, held 1, 1.5, 2.2 and 3.2 s: the nose is stopped 5 s after, every time.
2. **The same at 1.5 times the row:** it still settles. The aircraft swings sooner than the rig.
3. **Taps:** one turns the nose about 0.8 deg in half a second and 1 deg in one. Ten quick ones are within 0.6 deg half a second after the last.

The same bench shows the held key: `RATECMD_EASE_YAW` builds what it asks, and `AUTOPEDAL_FOOT_RATE_MAX`, 1.0 pedal/s, is the foot's pace. Both are Core's, for every aircraft. The UH-60's rows are `pidRateCommandYaw[]` {0.05, 0.02, 0.01, 1} and `pidAutoPedalHdg[]` {0.04, 0.01, 0.025, 1}.

On skids nothing can hold a heading: the skids keep the foot from turning the nose, so a heading hold
there winds over. The OH-6A's went to full right pedal in three minutes and the nose swung 58 deg at
lift-off (record 24). A pilot starts from neutral and feeds in pedal as the collective comes up.

**The collective's pedal, `autoPedalCollective[]`.** The loops only answer the nose once it has moved, so on their own
the foot is late at the pickup and slowing into the hover. A pilot's feet move with the lever. The foot's pedal is
the row's first number times the collective, against the main rotor's torque, times what is left of the fade: all of
it stopped, none at the row's speed and over. Each frame, what that pedal moved by is added to the pedal the running
loop carries and to the trim, so the loops still carry the rest and nothing steps. Core works out the side from the main rotor's
`direction`. On the wheels it does nothing.

**Choosing it:**

1. Pedal per collective: `trim6.py --kt 0` at `fitGrossMass`, the pedal over the collective. The OH-6A's 0.715 over 0.688 is 1.04.
   Ground effect needs no number of its own: it takes less collective, and less pedal with it.
2. The speed: fly a logged approach on the bench with the fade ending at several speeds, starting above the highest of them, and
   compare yaw swing and sideslip up to where the rig leaves the flight. The author picks. The OH-6A's 20 kt came from a window that
   started at 29, so 40 kt was not whole in it.
3. Fly a logged approach on the bench with it and without: `--hover pack --feed 0,40`. The bench has no ground, so only a
   flight checks the pickup.

The trim is the pedal that holds the heading. In the air it is only ever a foot that has settled: taken as a key
went down, it was the foot in the middle of stopping the turn before, and the OH-6A reached 98 deg/s
for 45 asked on the second of two quick turns. The collective moves it too, with the foot. The turn and its release are the DLL branch's, flown on the
AH-6J in DCS; the taps and the skids are not in it.
The hold can take the heading with the nose still turning, so the nose runs on and comes back: 4 to 9 deg
on the OH-6A's bench. **Do not make the hover wait for both the yaw and the foot, as the wheels do.** It was
tried, and with a wrong trim stored the foot never arrives, so nothing holds the heading while the nose
spins (record 24).

`--hover` flies all of it, nose-to-tail and the ball too, with the key from the log or from `--keys`:

```
python python/dev/loopbench.py <rpt> --t0 175.6 --secs 12 --hover pack pack/0.02,0.005,0.02,1
python python/dev/loopbench.py <rpt> --t0 355.2 --secs 5 --step 0.5 --stick --hover pack pack/0.02,0.005,0.02,1
python python/dev/loopbench.py --trim 0 --hold-ft 20 --secs 22 --keys 0:1 R:1.5 0:6 L:1.5 0:6 --targets python/dev/fits/<pack>_targets.txt --hover pack
python python/dev/loopbench.py <rpt> --t0 210 --secs 8 --hover pack --ntt 0.02,0.004,0.02,1 --feed 0,40
```

`--ntt` flies the same on another `pidAutoPedalNtt[]`, for slowing to the hover. `--feed` flies every `--hover` and `--ntt` again on
another `autoPedalCollective[]`; `0,40` is none. `pack` is the pack's rows. `YAW/HDG` is a row for `pidRateCommandYaw[]` and one for
`pidAutoPedalHdg[]`, either of them `pack`. For each press it prints the most yaw rate reached, the
seconds to stop, how far the nose came back and went on, and how far it has moved by the next press: for a
tap that last one is the figure, 1 deg wanted.

1. Start a window where the heading is held and the aircraft steady. The log does not carry the loops'
   state, and the bench starts with the nose still, so for an upset already turning use `--stick`, which
   starts from the logged rates. Check the logged foot against the flight first, as above.
2. **Size the heading row on the worst swing in the logs, not on the keys.** On the keys every row looks
   the same. The OH-6A slowed into the hover turning at 43 deg/s: at `kp` 0.05, 20 deg of heading is all
   the pedal there is, and it went stop to stop (126 deg/s). At 0.02, with 0.02 of damping, the nose
   swung back once, at 22 deg/s. A softer row lets a collective pull move the nose further first.
3. Then the keys: one at a time each way, a quick reversal, a long hold, a tap, three quick taps. With the
   rate eased in, the OH-6A's key row needed no change.
4. `pidRateCommandYaw[]` works the keys past the hover as well. Fly `--trim 60` and a cruise speed before
   changing it, with `--wings-level-from 200` where the aircraft does not trim wings level. Fly them left
   first and right first, and write down the whole `--keys` line: past the hover the order changes the numbers.

**Flown on the AH-64D on the DLL, 2026-12-26 12:48:** a held key asks 34 deg/s and the hover gives 26 left and 31 right; nose-to-tail, right gives 18. If the keys do nothing at
all, look at `rcYawOn` in the log before any row: at 0 with the key down, auto pedal is not seeing the press. That was the DLL reading its own binds, which Arma does not
fill. It reads `bmkhs_inputPedalBind`, which `fn_inputRead` publishes and sends.

On the wheels Core works the same heading row `AUTOPEDAL_TAXI_FOOT_GAIN` times harder; the bench has no
wheels.

**From nose-to-tail to the ball.** `--laws` flies the forward-flight pedal where nose-to-tail
hands over to the ball, on the pack's own `pidAutoPedalNtt[]` and `pidAutoPedalAero[]`:

| Law | What it is |
|---|---|
| `switch` | Today's: one loop at a time, the ball above `AUTOPEDAL_AERO_IN_FT` and `_IN_KTS`, nose-to-tail below `_OUT_FT` or `_OUT_KTS` |
| `A` | Candidate: the two loops' pedals weighted by height - all nose-to-tail at 50 ft and under, all ball at 200 ft and over - each loop running while it has weight |
| `B` | Candidate: the same weight on one integral - each frame the pedal moves by each loop's push, weighted, and both carry on from the pedal the blend gave |
| `A:T`, `B:T` | The same, the weight taking at least T seconds across the band |

The speed gate is today's in every law. A and B are not in the SQF yet.

```
python python/dev/loopbench.py <rpt> --t0 202.5 --settle 3 --secs 32 --laws switch A B B:10
python python/dev/loopbench.py --trim 52 --targets python/dev/fits/uh60_targets.txt --gwt 9276 --ramp-ft 200 40 --fpm 3000 --settle 5 --secs 30 --laws switch B B:10
python python/dev/loopbench.py --trim 52 --targets python/dev/fits/uh60_targets.txt --gwt 9276 --hold-ft 125 --secs 120 --laws A B
```

`--settle` flies that many seconds before `--t0`, so a law has settled by then; only `--t0` on is
printed. A window takes its height and ground speed from the log. `--trim` flies from the rig's
level trim in place of a log, held at `--hold-ft`; with `--ramp-ft FROM TO` and `--fpm` the
height runs through the band while the aircraft stays level at trim - the blend on its own,
without the collective a real climb moves. Fly it where the two trims lie furthest apart, just
over the 50 kt gate at the weight flown, or it tests nothing: the AH-64D at 52 kt on its targets
file trims ball-centered at 1.3 deg of sideslip, 0.55 deg past the nose-to-tail deadband, and
every law sits still.

### Mass and balance - converting the CG

`bmkhs_config/helisim_mass.hpp`. Three coordinate frames are involved, and
every number has to go into the right one.

| Frame | What it is | Which config values |
|---|---|---|
| **Model** | Object Builder (p3d) coordinates, metres. x right, **y toward the nose**, z up. | `fsDatum`, `fwdCgLimit`, `aftCgLimit`, every `arm[]` (seats, tanks, stations, magazines, equipment) |
| **Fuselage station (FS)** | The flight manual's. Distance **aft** of the datum, in inches or metres. | `emptyMom` and each `EmptyMassVariants` `moment` |
| **Arma** | Where Arma places everything in game - the centre of mass, forces, debug lines: the model frame minus the model's `boundingCenter` (`boundingCenter vehicle player` in the debug console). | None. Core converts every config position to it. Never enter a number from it. |

Only the longitudinal (y) position is computed. Lateral comes from the item arms,
with the empty airframe on the centreline. Vertical is not computed: the z of
`comCorrection` sets it.

**1. Place the datum.** Find FS 0 on the model and read its y in Object Builder.
That y is `fsDatum`. If the manual gives the datum relative to something on the
model, add the distances. The Tiger's datum is 7.04 m forward of the main rotor
hub, which sits at y 1.555, so `fsDatum = 1.555 + 7.04 = 8.595`.

**2. Convert a station to a model y.** Stations run aft and model y runs forward,
so:

    model y = fsDatum - FS (metres)        FS (m) = FS (in) x 0.0254

**3. CG limits.** Convert each limit station with step 2. The forward limit is
the larger y.

    fwdCgLimit = fsDatum - FS of the forward limit
    aftCgLimit = fsDatum - FS of the aft limit

If you already have the limits as model positions, enter them as they are.

**4. Empty moment.** `emptyMom` is the empty mass times the empty CG's station,
in kg x m:

    emptyMom = emptyMass x FS of the empty CG (metres)

If you have the empty CG as a model position instead:

    emptyMom = emptyMass x (fsDatum - empty CG model y)

Check it by going back the other way: `fsDatum - emptyMom / emptyMass` must give
the empty CG's model y. **`emptyMom` is not `emptyMass x empty CG y`** - Core takes
`emptyMass x fsDatum - emptyMom` as the empty airframe's moment, so a value worked
from the y alone puts the empty CG at `fsDatum - y`, metres from where it belongs. The same applies to every `EmptyMassVariants` `mass` and
`moment` pair.

**5. Item arms.** Seats, tanks, wing stations, magazines and equipment are model
positions `{x, y, z}`. Read them in Object Builder, or convert a manual station
with step 2 for y.

When the aircraft's config or model cannot be read on disk, measure it in game.
Sit in it, paste into the debug console and LOCAL EXEC:

- `tools/seats.sqf` - every seat's arm (at the occupant's pelvis) and every pylon's,
  in the model frame. It fills empty seats with temporary soldiers, so close the
  pause menu after running it.
- `tools/dump.sqf` - every variant of your pack's base class: turrets, weapons,
  magazines, pylons and animation sources (for `Equipment`).

Both write to the RPT and the clipboard.

`seats.sqf` prints Arma positions with `boundingCenter` added back, so every arm it
gives is in the **model** frame and goes into the config as it is. Its first line is
the `boundingCenter` itself - the offset rotor pivots need (section 8 of the fuselage
and wings). Its last line, `centre of mass`, is the CoM the game has *now*, in the
model frame: its z is the `comCorrection` z, and its y is only the result of whatever
config is loaded, not a value to enter. A long `dump.sqf` output is better saved to a
file than pasted - a chat paste is cut off at about 50,000 characters.

**Magazines and stores - matched by name.** `class Magazines` (rounds in the
airframe - every turret's and the driver's) and `class Stores` (what a pylon carries)
each give a `match` string. Core lower-cases both it and the magazine's class name
and takes it as a **substring** (`BIS_fnc_inString`):

- A magazine entry counts every loaded magazine whose name contains `match`, and all
  of them add `rounds x massPerRound` at the entry's `arm[]`.
- A station takes the first loaded pylon of its `pylons[]`, then the **first** store
  whose `match` is in that magazine's name (`findIf`), and adds `launcherMass` plus
  `rounds x massPerRound` at the station's `arm[]`. A magazine no store matches adds
  nothing - no error.

Because the first store that matches wins, a general `match` placed before a specific
one swallows it. When the launcher's mass depends on its size, match the size:
`m151_he_x7` and `m151_he_x19`, not `vn_rocket_ffar_m151`. Check every pylon
magazine `dump.sqf` lists - including every preset - against the list, so none falls
through. `massPerRound` is the real round's mass, never the magazine's Arma `mass`.

**Fitted equipment.** Parts the aircraft fits and removes by showing and hiding
them - a probe, a hoist, pylon wings, doors, seats - are declared in
`class Equipment`, one numbered class each, `numEquipment` of them. Make
`emptyMass` the airframe with none of them fitted; each adds its weight while it
is aboard.

    numEquipment = 2;
    class Equipment {
        class Equipment01 {  //ESSS
            animation      = "ESSS_show";            //the source, as the aircraft defines it
            installedPhase = 1;                      //the phase at which the part is fitted
            mass           = 198;                    //kg
            arm[]          = {0.000, 1.000, -0.500};
        };
        class Equipment02 {  //Rescue hoist
            animation      = "Hoist_hide";
            installedPhase = 0;                      //the source hides it, so 0 is installed
            mass           = 50;
            arm[]          = {1.100, 1.800, 0.900};
        };
    };

`installedPhase` is the one thing to get right: an airframe's sources read either
way round, so each item names its source exactly as the aircraft defines it and
the phase at which the part is fitted - 1 for a `_show` source, 0 for a `_hide`
one. A part counts while its source is on the same side of halfway as
`installedPhase`. Equipment reads the aircraft's own sources live, so whatever
fits or removes a part - an Eden attribute, an ACE action, a script - changes the
mass with no other wiring.
`EmptyMassVariants` is for the one case equipment cannot express: a fitted part
that replaces the whole empty mass and moment rather than adding to them.

**6. What Core does with them, every frame** (`fn_massUpdate`):

    longMom = emptyMass x fsDatum - emptyMom          (the empty airframe, model frame)
            + sum of (mass x arm y) over every item aboard
    CG y    = longMom / total mass
    CG x    = sum of (mass x arm x) / total mass
    setCenterOfMass [CG x - boundingCenter x + comCorrection x,
                     CG y - boundingCenter y + comCorrection y,
                        - boundingCenter z + comCorrection z]

An empty seat, an uninstalled removable tank, an empty pylon and a removed
piece of equipment add nothing.
Fuel moves the CG as it burns, because each tank's mass sits at its own arm.

**7. Reading it back.** Core publishes the CG in the model frame as `bmkhs_cg`.
Compare that against your limits. The FM debug overlay's `_centerOfMass` is Arma's
`getCenterOfMass`, in the Arma frame. To compare it with the limits, convert it
back:

    model y = overlay y + boundingCenter y - comCorrection y

(`boundingCenter vehicle player` in the debug console gives the offset.) The
overlay's gross weight is in pounds. Every mass in the config is in kg.

**Worked example, AH-64D.** `fsDatum = 6.4`. Empty CG at FS 205.00 in = 5.207 m,
so `emptyMom = 6314 x 5.207 = 32877`, which puts the empty CG at model y
6.4 - 5.207 = 1.193. CG limits FS 201 in (5.105 m) and 207 in (5.258 m) give
`fwdCgLimit = 1.295` and `aftCgLimit = 1.142`.

### Wheels and suspension

`bmkhs_config/helisim_wheels.hpp`, for an aircraft on wheels. Core's wheels carry it: delete
Arma's own wheels - the vehicle's `class Wheels`, and the `damper` and `wheel` animation sources
that read them - and, where the model allows, its land contacts. Whatever stays holds the aircraft
too while Arma's physics has it. Wheels the model keeps (the EC665 Tiger's) touching what Core's
wheels stand on - the terrain, a roof, a deck - do not hand the aircraft to Arma ("Core's rigid
body", above). With `useCoreRigidBody` the wheels' forces go to Core's rigid body on the ground as
in flight ("Core's rigid body", above). An aircraft on skids declares no
`class Wheels`, keeps its land contacts and changes nothing.

```cpp
class Wheels {
    brakeControl   = "parkBrake";   //the control whose On brakes every braked wheel
    weightOnWheels = "left main";   //the wheel, by name, whose strut carries the squat switch
    muRoll         = 0.015;         //along a rolling wheel
    muBrake        = 0.8;           //along a braked wheel with the brake on
    muSide         = 0.7;           //across a wheel that cannot swivel
    muCastorFree   = 0.1;           //across a castoring wheel, swivelling
    muCastorLocked = 0.8;           //across a castoring wheel, pinned
    castorTrail    = 0.09;          //m, a castoring wheel behind its swivel axis
    castorPinAngle = 5.0;           //deg, the lock pin drops in within this of centre
    class Wheel01 {
        name            = "right main";
        position[]      = {0.998, 2.399, -1.310};   //axle at static load, model frame
        extended[]      = {0.998, 2.654, -1.582};   //axle at full extension, model frame
        radius          = 0.346;                    //m
        castors         = 0;
        braked          = 1;
        lockControl     = "";                       //a castoring wheel's lock; "" for none
        animationSource = "";                       //swivel angle, degrees; "" for none
        compressionSource = "gearRight";            //strut stroke, 0 extended to 1 static; "" for none
    };
    class Wheel02 { /* left main */ };
    class Wheel03 {
        name            = "tail";
        position[]      = {-0.002, -8.105, -1.432};
        extended[]      = {-0.002, -8.026, -1.568};
        radius          = 0.155;
        castors         = 1;
        braked          = 0;
        lockControl     = "tailWheelLock";
        animationSource = "tailWheelCastor";
        compressionSource = "gearTail";
    };
};
```

**The gear animates from the strut, not from `altRadar`.** Each wheel's `compressionSource` is a
user animation source Core drives with the stroke as a fraction of `sag`: 0 at full extension,
1 at static, above 1 compressed past static, and 0 off the ground. Declare it in your
`AnimationSources` and point the gear's `model.cfg` rotation at it (`minValue = 0`,
`maxValue = 2`, its angles as below). One source per wheel, so the model needs a selection and
axis per leg for the wheels to move independently.

**Any number of wheels, three at least and not in a line.** Core splits the static load across
them from the centre of mass each frame, so a four-wheel aircraft needs no more than four
classes. Fewer than three, or three in a row, is a WHEELS CONFIG ERROR and the suspension is off.

**`position[]` is the axle at static load and `extended[]` the axle at full extension, both in
the model frame**, like every other position (Core subtracts `boundingCenter`). The vector
between them is the stroke: Core's debug wheel moves along it, and its vertical part is the
strut's sag, the compression at which it carries the static load. The strut is soft near full
extension and stiffens as it compresses; its stiffness follows the sag. The forces, the ground
ray and the load split are at `position[]`. `extended[]` must be below `position[]`, or it is a
WHEELS CONFIG ERROR and the suspension is off.

**Core matches the model, never the other way round.** A strut swings its wheel on an arc about
a pivot, so both axles are where the model's own strut animation puts its axle. Axles taken
straight up and down from the drawn one part from the model's wheels.

1. **Read the model.** From the p3d's Memory LOD: the wheel's axle point, and the two points of
   its strut animation's `axis`, the pivot. The model frame is x right, y forward, z up; the MLOD
   file stores a point as (-x, z, -y). The AH-64D's and UH-60's p3ds both read that way against
   their configs.
2. **Take the strut's two angles from its own animation**, the gear's original one: the angle at
   full extension and at static, from the pose the p3d draws.
3. **Swing the axle about the pivot to each angle**, in the plane of y and z. With the pivot at
   (py, pz) and the drawn axle at (ay, az), L = √((ay − py)² + (az − pz)²) and
   α = atan2(az − pz, ay − py); a swing of θ puts the axle at (py + L·cos(α + θ), pz + L·sin(α + θ)).
   x stays the axle's. θ goes the way the animation moves the wheel: down to full extension, up
   to static.
4. **`extended[]` is the axle at the extended angle, `position[]` the axle at the static angle.**
5. **In `model.cfg`, `angle0` is the extended angle and `angle1` the angle at 2**: the swing from
   extended to static once more past static, 2 × static − extended.
6. **Check with the wheel debug draw.** Core's circles sit on the model's wheels in flight (0) and
   at rest (1). Core moves the axle in a straight line while the strut swings an arc, so between
   them they part a little, and past static more.

| | Pivot | Extended | Static | `angle0` / `angle1` |
|---|---|---|---|---|
| AH-64D mains | `osa_maingear_l` / `_r` | 0, as drawn | +15°, its old `altRadar` animation on the ground | 0 / +30° |
| AH-64D tail | `osa_twsus` | 0, as drawn | +10° | 0 / +20° |
| UH-60 mains | `wheel_1_1_damper_axis` | +0.31 rad, its old `damper` animation | -0.2 rad | +0.31 / -0.71 rad |
| UH-60 tail | `wheel_2_1_damper_axis` | -0.07 rad | +0.2 rad | -0.07 / +0.47 rad |

Each model's angle signs are its own: check them by eye. An aircraft already flown on axles taken
straight up and down moves its sag and contact points when they are matched, so fly it again: the
UH-60's sag went from 0.35 to 0.369 m on the mains and from 0.25 to 0.232 m on the tail.

**The brake and the lock are controls, declared in `class Controls` like any other** (Step 6),
and named here by `variableName`. Core reads `bmkhs_<name>On`. A `braked` wheel with no
`brakeControl`, or a control the aircraft does not declare, is a WHEELS CONFIG ERROR: the wheel
rolls free, or never pins. A castoring wheel with `lockControl = ""` castors always.

**Core's engine display reads them too** (shown with `useSystems = 0`, or the debug setting):
`PRK BRK` while the brake control is on, and for each castoring wheel with a lock, `TW LOCK` while
its pin is in - locked and within `castorPinAngle` of centre - and `TW UNLK` while it is out. It
says TW for any castoring wheel. The pin is `bmkhs_wheelCastorPinned`.

**Both need `crew[]`, the pilot seats that can reach them** (Step 6, Crew). Without it, it is a
WHEELS CONFIG ERROR and Core refuses the control from every seat. Core's "Parking Brake -
Release/Set" and "Tail Wheel - Unlock/Lock" binds step them, so declare two positions and
`wraps = 1`. Declare the brake set at `rest`: placed running in the air, Core releases it.

```cpp
class ParkBrake {
    variableName = "parkBrake";
    rest         = 1;    //set, as the aircraft is shut down
    wraps        = 1;
    networked    = 1;
    crew[]       = {"pilot"};    //the AH-64D's CPG cannot reach it
    class Positions {
        class Off { displayName = "Parking Brake - Release"; value = 0; };
        class On  { displayName = "Parking Brake - Set";     value = 1; };
    };
};
```

**What Core does.** Each wheel casts a ray from above its lowest point to its full stroke and
is a spring and damper on the compression it finds, with tire grip that holds a steady force at
rest. Each tire also resists the aircraft turning over it, as a physics engine's torsional
friction: each frame the yaw torque that stops the turn, on the declared `inertia[]` and shared by
the wheels on the ground, up to (2/3) x `muSide` x its load x `SUSP_TWIST_RADIUS` of its radius.
That is the full radius, more than a real contact patch, so a released turn stops on the wheels
and stays stopped. A swivelling castor turns on its swivel and has none; pinned, it has
`muCastorLocked`'s. Without `inertia[]` (no Core rigid body) the tires have no twist. A castoring wheel trails the direction it moves and, with its lock selected, pins once it
swings back within `castorPinAngle` of centre; its `animationSource` is driven in degrees. At
load-in Core sits the aircraft on its wheels - the plane through the wheel bottoms onto the
ground under them - and holds it there through the mission's long first frames. A parked
aircraft is held still: idle with nobody aboard, or crewed with the brake on and the collective
down, waking when either changes, its mass changes or something moves it. The constants are
Core's (`suspension/suspension.hpp`).

**Weight on wheels.** With declared wheels, `bmkhs_fnc_stateOnGround` is the
squat switch: true while the wheel named by `weightOnWheels` is compressed (the AH-64D's is on the
left main). With no wheel named, any compressed wheel counts; a name that matches no wheel is a
WHEELS CONFIG ERROR and any wheel counts. The compressions are `bmkhs_wheelCompression`, one
value per wheel, -1 off the ground, in the net state - a wheel is off once the ground is beyond
its stroke. Without wheels it is the `isTouchingGround` / radar altitude test.

---

## Step 4 - Declare hitpoints

Hitpoints have to live in `class HitPoints` inside the vehicle class, where Arma
requires them - so they are separate from the component declarations.

**`damageRole` is the join between the two**, and it is what makes member count
automatic:

```cpp
BMKHS_HITPOINT(hit_elec_generator1, "hit_elec_generator1", ..., "generators", 0)
BMKHS_HITPOINT(hit_elec_generator2, "hit_elec_generator2", ..., "generators", 1)
```

Two hitpoints claiming `"generators"` means two generators. Add a third and you
have three, with no config change and no code change anywhere else.

Rules worth knowing before you write them:

- **A role nothing claims means the airframe does not have that component.**
  It is absent, not failed.
- **Declaring NO role is different** - present, but not separately damageable.
  The accumulator does this: no p3d selection, so it cannot be shot out.
- **Damage is read AT THE MEMBER'S INDEX.** Reading a role without one returns
  the WORST member, which would fail all three generators because one is
  destroyed.
- **Arma's default hitpoints stand in where no role is claimed:** `hitengine`
  for every engine, `hithrotor` for `mainRotor`, `hitvrotor` for `tailRotor`.
  An aircraft config-patched onto another mod declares none of these.
- **`transmission` is required with `useSystems = 1`** - logged at load as a
  DAMAGE CONFIG ERROR if missing. With `useSystems = 0` Core keeps the
  drivetrain's damage itself.
- **A gearbox per engine with no gearbox hitpoints:** declare it with no
  `damageRole` and `perEngine = 1`, and Core keeps its damage
  (`components.hpp`).

### G-stress

Core accrues fatigue from positive g (`damage/fn_damageGStress.sqf`, constants in
`damage/gStress.hpp`) and fails main rotor blades and the tail structure from it. The
rules are Core's: no pack sets or switches them. What a pack declares is how a lost part
is shown - a function Core calls as `[_heli, selection, visible]`, and the selection for
each of Core's part names:

```cpp
class DamageParts {
    function      = "yourAircraft_fnc_partVisible";
    tailboom      = "skin_tailboom";
    verticalFin   = "skin_vtail";
    stabilator    = "hstab";
    rotor0_blade1 = "blade1";   // rotor<simple rotor index>_blade<n>, n from 1
};
```

Core zeroes surfaces by wing name: a lost stabilator takes `stabilator` or
`horizontalStabilizer` and the end plates `leftVerticalFin` / `rightVerticalFin`; a lost fin
takes every wing whose name starts with `verticalFin`, so a split fin goes whole; the boom takes
all of them, and a tail rotor stops with the fin or the boom. A pack that declares no `DamageParts` loses the part but
does not show it.

---

## Step 5 - Declare components

`bmkhs_config/helisim_components.hpp`. This is where systems come from, and
`components.hpp` in Core is the field reference.

The five kinds:

| kind | is |
|---|---|
| Producer | puts a value onto a circuit, given whatever drives it |
| Converter | consumes from one circuit, produces onto another - creates nothing |
| Storage | a producer holding a charge, which drains and refills |
| Circuit | publishes whether a named node is up |
| Consumer | supplied if ANY of its circuits is up, or ALL with `needsAll` |

**Circuits are named nodes carrying a value** in whatever unit the domain uses -
psi, volts, Nr as a fraction. You choose the names; Core matches them as
strings. Several feeders on one node take the HIGHEST value rather than summing,
which is what makes a seamless handover work: the APU and a running engine both
put 1.0 on `PNEU`, so either holds it up.

Build it in dependency order and test as you go:

1. **Drive** - the transmission, driven by `Nr`, feeding an accessory circuit
2. **Electrical** - battery (Storage), generators (Producer), rectifiers
   (Converter), and the bus Circuits that report them
3. **Hydraulics** - reservoirs (Storage), pumps (Producer), accumulator
4. **APU** - one component with two outputs, drive and bleed air
5. **Consumers** - what stops working without supply

**A component is a physical thing.** What it puts out is not: an APU driving the
accessory section AND supplying bleed air is one component with two outputs.

Then flip `useSystems = 1` and cold-start it.

---

## Step 6 - Declare controls

`bmkhs_config/helisim_controls.hpp`, with `controls.hpp` in Core as the field
reference.

**A control is N POSITIONS, each with a value.** The index is canonical.

```cpp
class Controls {
    class BattSwitch {
        variableName = "battSwitch";
        rest         = 0;
        wraps        = 1;
        networked    = 1;
        class Positions {
            class Off { displayName = "Battery - Off"; value = 0; };
            class On  { displayName = "Battery - On";  value = 1; };
        };
    };
};
```

Each control publishes `bmkhs_<name>Idx`, `Val`, and `On` (`Val != 0`), plus one flag
per position, `bmkhs_<name>_<Position>`, true while it sits there. A gate names a switch
position with that flag: `gate[] = {"bmkhs_airSource_Apu"}` holds only with AIR SOURCE at APU.

**THE NAMING IS LOAD-BEARING.** `variableName = "battSwitch"` publishes
`bmkhs_battSwitchOn`, which is the name your Battery component gates on. Get it
wrong and the bus silently never comes up - no error, just a gate never
satisfied.

**Index 0 is the first class declared.** Order is declaration order, so
reordering positions renumbers everything.

**`rest` is the cold aircraft, `running` the running one.** Both are indexes. `running`
is optional: where the control sits on an aircraft placed with its engines running, on
the ground or in the air. With systems, the battery switch needs it, or the buses start
dead: `running = 1;`. Core moves the power levers and the parking brake itself.

### Consumers read, controls do not push

A control publishes a value and stops. Whatever cares reads it:

- A component **gates** on `bmkhs_apuBtnOn`
- The engine controller reads `bmkhs_eng1PwrLvrVal` each frame and moves
  `bmkhs_engState` itself

This is why Core needs no switch semantics. Do not look for a way to make a
switch "do" something - make the consumer read it.

### Interlocks

Declared per control, or per POSITION where only one is affected:

```cpp
class Fly { value = 1.0; inhibitedBy[] = {"bmkhs_rotorBrakeOn"}; };
```

The rotor brake blocks the power lever reaching FLY without blocking IDLE, so a
locked-rotor start still works. `enabledBy[]` is the opposite - all must hold.

**An inhibited control does not move.** It is a mechanical stop, not a veto on
the consequence.

**Ask Core, don't re-check.** `[_heli, "eng1PwrLvr", 2] call bmkhs_fnc_controlAllowed`
answers whether a control may move to a position - the same check Core makes when it moves
it. A cockpit that refuses a click before animating asks this; it never re-implements the
interlocks.

**These are MECHANICAL interlocks, not electrical.** A switch is a piece of
metal and moves whether or not the bus is up - what stops an unpowered switch
doing anything is the gate on the component. There is deliberately no
`poweredBy`.

### Crew

`crew[]` names the pilot seats that can reach a control: `"pilot"` (the driver) and
`"copilot"` (the turret Arma marks `isCopilot = 1` - a copilot, a CPG). Required on the
controls `class Wheels` names; a control without it is not checked.

```cpp
crew[] = {"pilot", "copilot"};
```

`[_name, _pos] call bmkhs_fnc_controlCrewSet` is a crew member's move: refused if their seat
is not named, otherwise `controlSet` on the owner - from another seat it is sent there.
`[_heli, _name, player] call bmkhs_fnc_controlCrewAllowed` asks the seat question alone, for a
cockpit's pre-move condition.

### Keybinds

Core ships the macros, your pack ships the rows - there is no config-time loop
in Arma's preprocessor, and a row naming your switch is airframe knowledge.

`headers/bmkhs_controls.hpp`, one row per position:

```cpp
#pragma hemtt suppress pw3_padded_arg file
BMKHS_CONTROL(battSwitch,p0,0,"Battery - Off") BMKHS_CONTROL_SEP()
BMKHS_CONTROL(battSwitch,p1,1,"Battery - On") BMKHS_CONTROL_SEP()
```

Two tokens for the position: `##` cannot paste a bare number into a class name,
so `ptok` is an identifier and `pnum` a number. They must agree - nothing checks.

A row calls `bmkhs_fnc_controlCrewSet`, so the control's `crew[]` holds and a bind from another
seat reaches the owner.

Include that file TWICE from `config/CfgUserActions.hpp` - once to emit the
classes, once with the macros redefined to emit the group list. One data table,
two views, so the binds and the group cannot drift apart. Copy the AH-64's file.

**A dangling group entry fails SILENTLY** - a name in the group with no matching
class gives a keybind that appears in the menu and does nothing, with no build
error.

**The flight controls and the FMC are Core's own actions.** Cyclic, pedals, collective, force
trim, the hold modes and the flight director are in Core's `CfgUserActions`, in its "HeliSim
Flight Controls" group. Your pack ships no rows for them; a cockpit button or knob calls Core's
action by name (see the cockpit framework, Step 7).

**So are the wheels' toggles.** "Parking Brake - Release/Set" (`bmkhs_parkingBrake`) steps the
control `class Wheels` names as `brakeControl`; "Tail Wheel - Unlock/Lock" (`bmkhs_tailWheelLock`)
steps each wheel's `lockControl`. Both go through `controlCrewSet`, so `crew[]` decides who can.
Your pack ships no toggle bind of its own.

---

## Step 7 - Animation and audio

Core raises events to the handler your pack registers for its base class, in
`XEH_preInit.sqf` (see Step 2):

```sqf
[yourAircraft_helisim_baseClass, {
    params ["_heli", "_event", ["_data", []]];
    switch (_event) do {
        case "controlMoved": {
            _data params ["_name", "_idx", "_prevIdx", "_value", "_posName"];
            //The control's VALUE is the animation phase. Nothing here restates
            //what a position is worth - move a detent in config and this follows.
        };
    };
}] call bmkhs_fnc_utilNotifyRegister;
```

**One handler per base class.** Registering again for the same class replaces
it; another pack's aircraft never reach it.

**Core drives two sound controllers** for the translational lift, high speed and VRS
effects: `CustomSoundController32` (intensity) and `CustomSoundController31` (blend, 0
outside every band). Use them in your sound config for those effects; leave them free
for anything else.

### When the cockpit framework animates

Some interaction frameworks (Hatchet's lever interactions) animate a control
themselves when it is clicked. Then the framework, not `controlMoved`, is the
animator, and these hold:

- **One animator.** The framework moves every cockpit control - clicks,
  keybinds and linked controls alike. The pack never animates one as well, or the
  two run on different clocks.
- **Tell Core when the move starts, not when it ends.** Call `controlSet` from
  the framework's start hook, so the engine and the lever move together.
- **Refuse before moving.** Ask `bmkhs_fnc_controlAllowed` and
  `bmkhs_fnc_controlCrewAllowed` in the framework's pre-move condition, so a refused control
  never moves rather than snapping back. Core answers; the cockpit never re-checks the
  interlocks or the seats itself.
- **Tell Core with `controlCrewSet`.** It runs `controlSet` where the aircraft is local, and
  sends a click from another seat to the owner.
- **Linked controls go through the framework too.** Two power levers advancing
  together are both moved by the framework, at one rate.
- **Match the framework's rate to Core's.** A lever's travel time is the
  engine's `leverTravelTime`.
- **FMC buttons and knobs send Core's action.** A button calls
  `bmkhs_fnc_inputControlHandle` with the action's name (`bmkhs_fdAlt`); its light follows
  `fdModeChanged`. Forward it to the owner, as `controlSet` is.
- **A dragged knob passes a fraction.** On the framework's drag hooks, turn the knob's
  animation into a fraction 0..1 of the target's range and call
  `bmkhs_fnc_inputAnalogHandler` with the target's action (`bmkhs_fdAltTarget`) - the same
  input an axis gives. Core clamps, wraps, snaps and publishes. Turn the knob to Core's
  published target when it changes from elsewhere (a sync, a step, a capture), but not while
  it is being dragged.

The H-60's `docs/HATCHET.md` is the worked example.

---

## Step 8 - Verify

**`hemtt check` after every config edit.** It is fast and catches macro and
config errors that otherwise ship silently.

Then in game, in this order - stop at the first failure rather than pressing on:

1. **Cold and dark.** Battery on, bus up.
2. **APU.** Button, spool, accessory drive, pumps, generators.
3. **Engines.** Start switch, both engines to idle, then fly.
4. **Interlocks.** Confirm each one actually blocks.
5. **Damage.** Shoot a component and confirm what it takes with it.
6. **Walk cost.** `fn_systemsDebug` shows `walk N peak N` - near zero on a
   settled aircraft, spiking only when something changes.
7. **The flight model.** After any change to a rotor, wing, stabilator or fuselage row, before
   building: `python/dev/trim6.py` and `python/dev/stability.py` against the aircraft's targets
   file - every target at once, and stable at every speed ("Fitting the whole aircraft"). Then
   fly it with the flight log on and read the log against the rig at the flight's own weight.

### Multiplayer

**The solve runs where the aircraft is local; everyone else reads published
results.** Anything a crew station displays or acts on needs `networked = 1`.

This fails SILENTLY in singleplayer, which looks perfect either way. If a value
is read outside the flight model, network it.

**Running state travels packed.** What changes continuously - engine speeds,
temperatures, the governor's terms, drivetrain rpm - is sent by the owner as the
one variable `bmkhs_netState`, 10 times a second (`core/fn_coreNetSend.sqf`), and
unpacked on every other machine (`core/fn_coreNetReceive.sqf`, which `coreUpdate`
runs for every living aircraft this machine does not own - Core schedules those
itself, from `event/fn_eventPreInit.sqf`). A player outside the aircraft reads it
too, so a sound driven from it plays for them. The list is
`core/netState.hpp`: everything a crew station displays, and everything a new
owner needs to carry on rather than start cold. A value the model carries from one
frame to the next and that a handover must not reset belongs in it.

**Your own computed values ride along with `netStateVars[]`.** Anything your pack
computes on the owner that the other crew station displays - the AH-64's PERF page
results, for one - is declared by name in your `BMKHS_HeliSim` config:

```cpp
netStateVars[] = {"yourAircraft_perfMaxTq", "yourAircraft_perfHoverTq"};
```

Core appends them to its own list and carries them in the same packet. Keep computing
them where you do now; the other machine receives them rather than computing them.

---

## Things that will catch you

Learned the hard way.

**Core publishes everything you declare, from init - so read it plainly.** Core
seeds every declared component's variable when the aircraft initialises, straight
from your declarations, so your pack reads `_heli getVariable "bmkhs_x"` with no
default. A declared variable that is nil is a Core bug; a default in your reader
would only hide it, and that is exactly how the reservoir levels went unpublished
for weeks while Core's own defaulted readers looked fine. If you publish a NEW
networked variable from your own code, seed it plainly first:
`bmkhs_fnc_utilUpdateNetworkGlobal` only writes on a change, and never writes a
variable that has never been set.

**Fuel stays out of the systems model - for transfer and for supply.** Fuel moves
mass from one tank to another and must conserve it; a circuit is a
highest-feeder-wins level that conserves nothing. Flow indicators are declared per
path in your fuel config (`flowingVar` on a transfer tank's `Outputs` or an aux
tank, `xferFlowingVars[]` for the pump), named by you, never as circuits.

**Absent is not failed.** Undeclared circuits publish NOTHING rather than zero,
so the read-side defaults that keep a no-hydraulics airframe flying still fire.

**A store must compare against OTHER sources, not the whole node.** Otherwise it
reads its own supply back, decides it is covered, and cuts its feed.

**Rates are defined over a RANGE.** A recharge that spans 0..1 finishes in half
its configured time when the store only moves through the band above its floor.

**`_x` is rebound by every inner `forEach`.** Capture the outer one first. This
defect has recurred repeatedly in this codebase.

**A gate that reads a variable published later in the same solve is a frame
stale**, and that can deadlock a start. Gates can name a circuit instead, which
reads the live value.

**A pedal position is inches from center, each way on its own travel.** Full left is -1, full
right +1, centered 0. Check the sign and where zero is before a single row is fitted to it. The
AH-64D's tail was fitted to a set sitting 0.275 too far left: the hover trimmed at 0.60 left pedal
instead of 0.33.

**The trim is the input's zero, and the pilot has a full 1 either way from it** (`bmkhs_fnc_inputFromTrim`), one law for pitch, roll and
the pedals (the pack author; flown 2026-12-26: the stick, and the keys in pitch, roll and pedals; HOTAS pedals not flown). The control is the trim plus the input. A push and a pull of
the same size move it the same, all the way to full, from any trim. So off a trim that is not centered the control goes past 1: trimmed 0.70, a full
push is 1.70. The main rotor takes it, the cyclic's lift going on in a straight line and the disc's tilt stopping at its own limit. The tail
rotor's rows end at the stops, so its thrust stops there: trimmed 0.48 left in the hover, left pedal does no more past 0.52. The trim force trim
saves, and the controls a pack draws, are held to -1 to 1. A full pull reaches the trim less 1, not the aft stop: trim aft for the rest.
Until 2026-12-26 Core 1.6.2 gave the input the share of the travel left on its side: an AH-64D even by its rotor gave 0.6 deg/s for 0.1 of push and
4.5 for 0.1 of pull, trimmed 0.70 (flown 11:04). A pack that draws the stick or the pedals calls the function and holds it to -1 to 1.

**On Core's rigid body the ball barely answers the pedal.** The tail rotor's own side force and
the sideslip it causes nearly cancel: an AH-64D at 98 kt held 0.38 of pedal away from trim with
5 deg of extra sideslip and the ball only 0.012 g off - a sliver of the display. A ball that looks
centered does not say the pedal is where it should be. Read the sideslip.

**The flight path marker shows ground track, not sideslip.** In a crosswind it sits off the nose
with no sideslip at all. `bmkhs_aero_beta_deg` and the flight log's `betaDeg` are against the air.

**The pedal moves with torque as much as with airspeed.** At 100 kt an AH-64D's trim pedal went
from 0.24 right at 54% torque to centered at 73%. Compare a flight with the rig, or with the real
aircraft's numbers, at the same weight AND power - `trim6.py --gwt <the flight's> --hold pedal=`.

**A replay is only good against the pack the flight was flown with.** `airframe.py replay` and
`loopbench.py` read the pack on disk. Refit a row and yesterday's log no longer matches.

**A number measured in the wrong regime is not a target.** A pedal position taken while holding
the nose on the ground track is not the aircraft's trim in the air. Leave it out of the targets.

**A fit that lands its target can still be wrong.** Fly it, with the collective down too, and keep every
part at a value the real part could have. Recorded misses are part of a fit; a wing at twice its
lift is not.

---

## Reference - what Core publishes

Everything below is an output a pack can read: its type and units, whether it reaches other
machines, and what it means. Inputs are the config field references
(`components.hpp`, `controls.hpp`, `engine.hpp`); this is the other half.

### How to read it

- **Where it lives.** Every variable is on the aircraft - `_heli getVariable "bmkhs_..."` - except
  the CBA settings, which are globals.
- **Where it exists.** The pack calls `bmkhs_fnc_coreUpdate`, on the machine where the aircraft
  is local (see Step 2); Core schedules every aircraft a machine does not own itself, and keeps
  it current from the packed state rather than solving it. **local** means the value is written only
  there; every other machine sees its init seed or nil. Anything another crew station displays
  must be **net**.
- **net** means Core publishes it. *On change* - sent when the value changes (through
  `bmkhs_fnc_utilUpdateNetworkGlobal` / `bmkhs_fnc_utilSetArrayVariable`). *10 Hz* - in the
  packed running state (`core/netState.hpp`) the owner sends every 0.1 s in multiplayer, unpacked
  on every machine with a player. *Every frame* -
  written with a public `setVariable` each update.
- **Per engine / per rotor** means an array with one slot each, in `Engine01`, `Engine02`... order.
- **Fractions**: 1.0 = 100%.
- **`useSystems`**: many values are only solved with `useSystems = 1`, and some only exist if the
  config declares that component, tank or control. Each row says so.
- **Latched** means it stays set until repair or reset.
- Read plainly, as "Things that will catch you" says - but a value marked *only if declared* is
  nil on an aircraft that does not declare it.
- Paths in parentheses are under `addons/helisim/functions/`.


### Engines

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_numEngines` | number | local | Engine count. Taken from the `engines` hitpoint role count, or from config `numEngines` if there are none. Set at config load (set in `engine/fn_engineVariables.sqf`). |
| `bmkhs_engines` | array of hashmaps, per engine | local | Each engine's config. Keys are the config property names (e.g. `name`, `idleNg`, `maxTgt`, `maxTgtSe`, `startTgt`, `startMinTgt`, `npFly`, `designRpm`, `maxNg`, `maxNp`, `oilPsiLimits`, `ngLimits`, `npLimits`, `tqLimits`, `tgtLimits`, `tqLimitsSe`, `tgtLimitsSe`, `ngMin`), plus the derived `refTq` (Nm, 100% torque). Read limits from here (set in `engine/fn_engineVariables.sqf`). |
| `bmkhs_engDesignRpm` | number, rpm | local | Power turbine rpm at 100% Np, from Engine01 `designRpm`. This is the shaft reference for `bmkhs_xmsnOutputRpm`. Only set if there is at least one engine (set in `engine/fn_engineVariables.sqf`). |
| `bmkhs_engState` | array of strings, per engine: `"OFF"`, `"STARTING"`, `"ON"` | net on change + 10 Hz | Engine run state. Goes `STARTING` on a start (start switch at +1 with useSystems = 1, or Arma engine-on with useSystems = 0). Goes `ON` when Ng reaches `selfSustNg`. With useSystems = 0, an engine already on at the aircraft's first frame - placed running - goes straight to `ON` (`engine/fn_engineSeedRunning.sqf`). Goes `OFF` on ignition override (-1) during a start, lever to OFF while ON, an engine failure, an overspeed trip, fuel starvation, or no bleed air (`bmkhs_pneuAvail` false) during a start (set in `engine/fn_engineUpdate.sqf`, `engine/gasTurbine/fn_gasTurbineStarter.sqf`). |
| `bmkhs_engPowerLeverState` | array of strings, per engine: `"OFF"`, `"IDLE"`, `"FLY"` | net on change | Power lever detent. With useSystems = 1 it follows `bmkhs_eng<N>PwrLvrVal` (>= 1 FLY, > 0 IDLE, else OFF). With useSystems = 0 Core moves it to IDLE on Arma engine-on, then to FLY once Ng has held idle for 1 s. Placed running, with or without systems, straight to FLY (set in `engine/fn_engineUpdate.sqf`, `engine/fn_engineSeedRunning.sqf`). |
| `bmkhs_engPctNg` | array of numbers, per engine, fraction (1.0 = 100% Ng) | 10 Hz | Gas generator speed. Clamped 0 to 1.1 (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engPctNp` | array of numbers, per engine, fraction of `designRpm` (1.0 = 100%) | 10 Hz | Power turbine speed as the gauge reads it. Governed Np shows `npFly` (e.g. 1.01 = 101%) (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engPctTq` | array of numbers, per engine, fraction (1.0 = 100%) | 10 Hz | Engine torque delivered through the freewheel, against `refTq` (torque at `powerKw` at `designRpm * npFly`). Includes clutch slip, and reads 0 while the rotor overruns the turbine - an autorotation with the engines at FLY (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engOutputTq` | array of numbers, per engine, Nm | local | Power turbine output torque, after clutch slip, whether or not the freewheel is engaged - a released turbine still makes the torque that holds its own Np. Not broadcast (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engFreewheelGrip` | array of numbers, per engine, 0 to 1 | local | Share of the last quarter second the freewheel has been engaged; `bmkhs_engPctTq` is scaled by it (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engTgt` | array of numbers, per engine, °C | 10 Hz | Turbine gas temperature as the gauge reads it (lagged). Starts at free air temperature (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engOilPsi` | array of numbers, per engine, gauge fraction (not psi) | 10 Hz | Oil pressure = Ng × 0.90 × oil health. Same units as config `oilPsiLimits[] = {min, max}` (e.g. {0.23, 1.20}) (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engFuelFlow` | array of numbers, per engine, kg/s | 10 Hz | Fuel flow = commanded fuel units × config `maxFuelFlow`. Also what the fuel pump draws from the tank (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engClutch` | array of booleans, per engine | local | True while the freewheel is engaged and the turbine is driving the rotor (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_isSingleEng` | boolean | local | True when any engine's torque is below 51% of the highest. Switches the TGT limiter to `maxTgtSe` and the TGT book limits to `tgtLimitsSe` (set in `engine/fn_engineGovernor.sqf`). |
| `bmkhs_engFuelAvail` | array of booleans, per engine | net on change | Engine has fuel. False once its selected tank (via crossfeed) has been empty for 2 s, or the engine's fire handle (`eng<N>FireHandle`) is armed with DC on. Always true if the aircraft has no fuel tanks. False forces the engine OFF (set in `engine/fn_engineFuelAvail.sqf`). |
| `bmkhs_engineOverspeed` | array of booleans, per engine | net on change | Latched. Set when Ng >= `ngOvrspdProt` (fly-weight trip - `maxNg` unless declared, none when 0) or Np >= `npOvrspdProt` (electrical trip - the older `maxNp` when not declared, none when 0). Cuts fuel and locks out the starter. Cleared only by repair (set in `engine/turboShaftEngine/fn_turboShaftEngine.sqf`). |
| `bmkhs_engChips` | array of booleans, per engine | net on change | Latched chip detector. useSystems = 1: engine hitpoint damage >= 0.50. useSystems = 0: a random engine at shared damage >= 0.25 (50% chance, else oil failure), and any healthy engine at >= 0.75. Cleared by repair (set in `engine/fn_engineDamage.sqf`). |
| `bmkhs_engFailed` | array of booleans, per engine | net on change | Latched engine failure. useSystems = 1: engine hitpoint damage reaches 1.0. useSystems = 0: one engine at shared damage >= 0.50, all at 1.0. Forces the engine OFF and blocks restarts. Cleared by repair (set in `engine/fn_engineDamage.sqf`). |
| `bmkhs_lowOilPsiFailure` | array of booleans, per engine | net on change | Latched oil system failure. useSystems = 1: oil health reaches 0 while the engine is STARTING/ON. useSystems = 0: the oil branch of the random fault. Cleared by repair (set in `engine/fn_engineDamage.sqf`). |
| `bmkhs_engOilPsiLow` | array of booleans, per engine | net on change | Latched low-oil-pressure indication. Set when the engine is ON (or failed), its lever is not OFF, and `bmkhs_engOilPsi` < `oilPsiLimits[0]`. Cleared by repair (set in `engine/fn_engineUpdate.sqf`). |
| `bmkhs_engOilHealth` | array of numbers, per engine, fraction (1.0 = full) | local | Oil remaining. useSystems = 1: drains with engine damage above 0.65, faster above 0.75, 0 at 0.85. useSystems = 0: set to 0 by the oil fault. Already folded into `bmkhs_engOilPsi`. Reset to 1.0 by repair (set in `engine/fn_engineDamage.sqf`). |
| `bmkhs_engLimitTimers` | array per engine of `[np, ng, tgt]`, seconds | 10 Hz | Exceedance countdowns against `npLimits`, `ngLimits`, `tgtLimits` (`tgtLimitsSe` when single engine). -1 = inside limits; > 0 = seconds left in the current band; 0 = time used up and damage accruing (or a zero-second band). Only counts while the engine is STARTING/ON (set in `engine/fn_engineDamage.sqf`). |
| `bmkhs_engTqTimer` | array of numbers, per engine, seconds | 10 Hz | Same convention as `bmkhs_engLimitTimers`, for the drivetrain torque limits. Seeded to -1 in `engine/fn_engineVariables.sqf`; updated in `systems/fn_systemTorque.sqf`. |
| `bmkhs_engClutchSlip` | array of numbers, per engine, fraction (1.0 = no slip) | local | Share of torque the clutch passes. Already applied to `bmkhs_engOutputTq` and `bmkhs_engPctTq`. Seeded in `engine/fn_engineVariables.sqf`; updated in `systems/fn_systemTorque.sqf`. |
| `bmkhs_engBleedAvail` | boolean | net on change | True when any power lever is at FLY. useSystems = 1 only (set in `engine/fn_engineUpdate.sqf`). |
| `bmkhs_acBusOn`, `bmkhs_dcBusOn`, `bmkhs_battBusOn` | boolean | net on change | useSystems = 0 only: all follow Arma `isEngineOn`. With useSystems = 1 these belong to the systems model (set in `engine/fn_engineUpdate.sqf`). |
| `bmkhs_priHydPsi`, `bmkhs_utilHydPsi` | number, psi | net on change | useSystems = 0 only: 3000 when Arma engine is on, 0 when off. With useSystems = 1 these belong to the systems model (set in `engine/fn_engineUpdate.sqf`). |

### Drivetrain

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_xmsnOutputRpm` | number, rpm at the engine shaft | 10 Hz | Drivetrain speed referred to the engine shaft. Rotor rpm = this / rotor `gearRatio`. Nr as a fraction = this / `bmkhs_engDesignRpm`. Rotor brake: BRAKE drags it down, LOCK holds it at 0 (below a max Nr). An aircraft placed running starts at the speed its governor holds under the load (`engine/fn_engineSeedLoad.sqf`). Computed only on the machine where the aircraft is local and the player is pilot (set in `transmission/fn_transmissionUpdate.sqf`). |
| `bmkhs_xmsnDeltaRpm` | number, rpm per frame | 10 Hz | Change in `bmkhs_xmsnOutputRpm` over the last frame. Depends on frame time (set in `transmission/fn_transmissionUpdate.sqf`). |
| `bmkhs_rtrBrkStartLatch` | number, 0 or 1 | net on change | 1 when a start was begun with the rotor brake on (useSystems = 1). Cleared to 0 only when `bmkhs_rotorBrakeVal` returns to 0. Meant to suppress the brake caution during a locked-rotor start (set in `engine/fn_engineUpdate.sqf`, cleared in `transmission/fn_transmissionUpdate.sqf`). |

### Rotor

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_numSimpleRotors` | number | local | Rotor count, from config `numSimpleRotors` (set in `simpleRotor/fn_simpleRotorVariables.sqf`). |
| `bmkhs_simpleRotors` | array of hashmaps, per rotor | local | Each simple rotor's config, keyed by config property name (`type`, `dir`, `gearRatio`, `numBlades`, `bladeRadius`, ...). `gearRatio` converts `bmkhs_xmsnOutputRpm` to rotor rpm (set in `simpleRotor/fn_simpleRotorVariables.sqf`). |
| `bmkhs_nrLimits` | array of 4 numbers, fraction | local | From config `nrLimits[]`: {normal low, normal high, high rotor, maximum} (e.g. {0.96, 1.05, 1.06, 1.10}). Core only stores it (set in `simpleRotor/fn_simpleRotorVariables.sqf`). |
| `bmkhs_drivetrainDrag` | number, fraction | local | From config `drivetrainDrag` (aircraft level, beside `nrLimits[]`; 0 when not declared): constant drivetrain drag torque - gearboxes, shafting, accessories - as a fraction of each engine's 100% torque. Added to the rotor load in `transmission/fn_transmissionUpdate.sqf`; it only resists, so a stopped drivetrain stays stopped. |
| `bmkhs_fitGrossMass` | number, kg | local | From config `fitGrossMass` (aircraft level, beside `nrLimits[]`; 0 when not declared): the gross mass the main rotor tables were fitted at - the mid gross weight of the fit. Core adjusts a lifting rotor's lift for gross weight from it, so torque moves with weight in forward flight: the collective lost to air coming down through the disc is multiplied by the square root of gross mass over this; above it lift falls by `ROTOR_WEIGHT_LIFT_LOSS` for each unit of excess and below it rises by `ROTOR_WEIGHT_LIFT_GAIN` for each unit short, brought in from the hover over `VEL_ETL`. The hover and the fitted weight are untouched. Not declared, lift takes no weight adjustment (set in `simpleRotor/fn_simpleRotorVariables.sqf`, read in `simpleRotor/fn_simpleRotor.sqf`) |
| `bmkhs_cyclicFade` | array of 3 numbers | local | From config `cyclicFade[]` (aircraft level, beside `nrLimits[]`; empty when not declared): {scale at the floor, collective at the floor, collective at full}. Core scales what each main rotor's `rollLiftCoefTable` and `pitchLiftCoefTable` give by it from `bmkhs_collectiveOutput`, linear between the two collectives and clamped. Required with `class Wheels` - a config error without it. Not declared, they do not fade (set in `simpleRotor/fn_simpleRotorVariables.sqf`, read in `simpleRotor/fn_simpleRotor.sqf`) |
| `bmkhs_reqEngTorque` | array of numbers, per rotor, Nm at the engine shaft | 10 Hz | Rotor torque demand referred to the engine shaft, filtered. Sum it for total load. Seeded as 2 slots (set in `simpleRotor/fn_simpleRotorTorque.sqf`, or `rotor/fn_rotor.sqf` with the BET model). |
| `bmkhs_rtrThrust` | array of numbers, per rotor, N | net on change with the BET rotor model (`bmkhs_rotorModel` = 1); local with the Simple model (default) | Rotor thrust (set in `simpleRotor/fn_simpleRotor.sqf`, or `rotor/fn_rotor.sqf` with the BET model). |

### Controls - named by your config

Each class under the aircraft's `Controls` gives one control. `variableName` names it, and Core adds the `bmkhs_` prefix. A control with no `Positions` is skipped. Positions are indexed 0..n-1 in the order they are declared.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_<variableName>Idx` | Number, 0-based position index | net if the control's `networked = 1`, else local to the machine that moved it | The current position, and the one value Core treats as canonical. Seeded at `rest` on every machine that runs coreConfig, with a plain local setVariable. After that it is published only when it changes. (set in `controls/fn_controlsVariables.sqf`, `controls/fn_controlPublish.sqf`) |
| `bmkhs_<variableName>Val` | Number, the position's config `value` | same as Idx | The declared `value` of the current position. (set in `controls/fn_controlPublish.sqf`) |
| `bmkhs_<variableName>_<Position>` | Bool, one per position class | same as Idx | True while the control sits in that position. How a gate, interlock or mix gate names a switch position - `bmkhs_airSource_Apu`. Seeded at `rest`, published with Idx. (set in `controls/fn_controlsVariables.sqf`, `controls/fn_controlPublish.sqf`) |
| `bmkhs_<variableName>On` | Bool, `Val != 0` | same as Idx | This is what component `gate[]` entries normally read. Example: `batt1Switch` publishes `bmkhs_batt1SwitchOn`. Code outside Core may also write it. On the owner, with `useSystems = 1`, Core then moves Idx to a position that matches. It prefers `rest`, and raises `controlMoved`. If no position matches, it leaves Idx alone. (reconciled in `controls/fn_controlsUpdate.sqf`) |

Notes:
- A move goes through `bmkhs_fnc_controlSet`. This runs on whichever machine calls it, and the default target is `vehicle player`. It respects `enabledBy[]` / `inhibitedBy[]` on the control and on the position. A control blocked by an interlock does not move. A crew member's move (a keybind, a click) goes through `bmkhs_fnc_controlCrewSet`, which checks `crew[]` and runs `controlSet` on the owner.
- A position with `springsBack = 1` stays thrown for one systems solve, then returns to `rest` (`controls/fn_controlsRelease.sqf`). The release runs only inside the systems solve, so it happens only on the owner and only with `useSystems = 1`. With `useSystems = 0`, nothing in Core returns a sprung position to rest.
- Two control names are hard-coded in Core. `apuBtn` is forced to index 0 when the APU stops or runs out of fuel (see APU). `apuFireHandle`, if declared, is read through `bmkhs_apuFireHandleOn`.

### Components - named by your config

Names are built in `systems/fn_systemsComponents.sqf`. A component with a `damageRole` gets one member for each hitpoint claiming that role (see `bmkhs_fnc_damageCount`). Members are numbered 1..n **only when there is more than one**. Example: `gen` with 2 members gives `bmkhs_gen1` and `bmkhs_gen2`, but `priHydPsi` alone gives `bmkhs_priHydPsi`. A role that no hitpoint claims gives zero members, so no variable exists. An empty `damageRole` gives one member that cannot be damaged.

Seeding: on the local machine at init, every declared variable that is still nil is seeded. The seed is broadcast if the component is `networked`. Values are solved and updated only with `useSystems = 1`, on the owner. With `useSystems = 0` the seed is final: producers/converters read `nominal`, and circuit/consumer/state flags read `true`.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_<variableName>[n]` (Producer) | Number, in the config's own unit (psi, fraction, or 1 for on/off). No `nominal`: carries the `drivenBy` circuit's value (e.g. Nr fraction) | net if `networked = 1`, else local (owner only) | Current output. It is `nominal` (or the drive value), times the `requires` level scaling. It is 0 if the component is damaged > 0.85, any gate is off, or the drive is at or below its `drivenBy` threshold. It ramps over `rampSeconds` and is rounded to `increment`. Seeded 0 with systems. (set in `systems/fn_systemProducer.sqf`) |
| `bmkhs_<variableName>[n]` (Converter) | Number, config unit | net if `networked = 1`, else local (owner only) | Output: `nominal`, or input × `ratio`. It is 0 without input above `input[]`'s threshold, when damaged > 0.85, or when a gate is off. Never ramps. Rounded to `increment`. (set in `systems/fn_systemConverter.sqf`) |
| `bmkhs_<variableName>[n]` (Storage) | Number, `charge × nominal` (charge is 0..1). E.g. psi for an accumulator, fraction for a battery | net if `networked = 1`, else local (owner only) | Stored amount. It drains at `emerDischarge` while live and not covered, and refills over `startRecharge` from `rechargedBy`. It leaks from `leakStartDmg`, and is 0 when destroyed. A `startedBy` start drops it to `stopBelow`. Seeded full. (set in `systems/fn_systemStorage.sqf`) |
| `bmkhs_<stateName>` | Bool | net (always, whatever `networked` says) | Running flag for a producer, converter or store that declares `stateName`. True when its output is at or above `stateAbove` (for storage, `charge × nominal`). Example: the H-60 APU publishes `bmkhs_apuOn`. Seeded `!useSystems` (producers/converters). (set in `systems/fn_systemProducer.sqf`, `fn_systemConverter.sqf`, `fn_systemStorage.sqf`) |
| `bmkhs_<variableName>[n]StartOk` | Bool | net (sent every time it is written, not change-gated) | Exists only for storage with `startedBy`. **Latched**: when the `startedBy` variable goes true, Core checks once whether `charge × nominal >= startAbove`. The result holds until `startedBy` goes false, which resets it to true. The H-60 gates its APU on `bmkhs_accHydPsiStartOk`. (set in `systems/fn_systemStorage.sqf`) |
| `bmkhs_<variableName>` (Circuit) | Bool | net if `networked = 1`, else local (owner only) | True while the named `circuit` is at or above `minValue`. Republished every solve. Examples: `bmkhs_acBusOn`, `bmkhs_pneuAvail`. (set in `systems/fn_systemCircuitState.sqf`) |
| `bmkhs_<variableName>` (Consumer) | Bool | net if `networked = 1`, else local (owner only) | True when supplied. By default any one `suppliedBy[]` circuit at or above its threshold is enough; with `needsAll = 1` all of them must be. Example: `bmkhs_fltCtrlsSupplied`. (set in `systems/fn_systemConsumer.sqf`) |

### Core-named system variables

Core seeds these by name, whether or not the config declares them (`systems/fn_systemsVariables.sqf`). The first block is seeded once, on the local machine. A declared component with the same name then overwrites it.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_battSwitchOn` | Bool | net | Seeded false. Core writes nothing else. A control named `battSwitch` would drive it. The H-60 uses `batt1Switch` / `batt2Switch` instead. |
| `bmkhs_battBusOn` | Bool | net | Seeded false. With `useSystems = 0`, set to `isEngineOn` (`engine/fn_engineUpdate.sqf`). With systems, it changes only if a Circuit declares this name (the H-60 does). |
| `bmkhs_acBusOn` | Bool | net | As battBusOn. |
| `bmkhs_dcBusOn` | Bool | net | As battBusOn. Core also reads it: an armed APU fire handle shuts APU fuel only while DC is up. |
| `bmkhs_apuBtnOn` | Bool | net | Seeded false. It is the `On` of a control named `apuBtn`. |
| `bmkhs_apuRpm_pct` | Number, 0..1 fraction (H-60 `nominal = 1.0`) | net | Seeded 0. Changes only if a producer declares this name (H-60: `apuRPM_pct`). Also in the packed 10 Hz running state (`core/netState.hpp`). |
| `bmkhs_apuOn` | Bool | net | Seeded false. Changes only if a component declares `stateName = "apuOn"`. |
| `bmkhs_pneuAvail` | Bool | net | Seeded `!useSystems`, so true without systems. With systems, changes only if a Circuit declares it. |
| `bmkhs_priHydPsi` | Number, psi | net | Seeded 0. With `useSystems = 0`: 3000 when `isEngineOn`, else 0. With systems, only if a producer declares it. |
| `bmkhs_utilHydPsi` | Number, psi | net | As priHydPsi. |
| `bmkhs_accHydPsi` | Number, psi | net | Seeded 3000. Changes only if a store declares it. |
| `bmkhs_emerHydOn` | Bool | net | Seeded false. It is re-seeded and broadcast on every machine that runs coreConfig. Input: a pack's emergency supply gates on it (the AH-64 and H-60 accumulators). Core never sets it true and no longer reads it: emergency hydraulics reach the flight controls only through `bmkhs_fltCtrlsSupplied`. |

### APU

Runs only with `useSystems = 1` (`systems/apu/fn_apu.sqf`). Running state and RPM come from the components above.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_apuFuelAvail` | Bool | net (on change), seeded locally true | True when the APU's tank (`fuelSource`) has fuel above ~0, and the fire handle is not closing it. The handle closes it when DC is up, an `apuFireHandle` control is declared, and `bmkhs_apuFireHandleOn` is true. It is updated only if a producer has `damageRole = "apu"` and the aircraft has fuel tanks. Otherwise it stays true. When it goes false, or the APU stops, Core forces control `apuBtn` to index 0. The APU also burns `fuelFlow` (lb/h in config, kg/s internally) from `bmkhs_<tank>Mass` while `bmkhs_apuOn`. |

### Fuel

Tanks come from `FuelTanks` / `AuxTanks` (`FuelTank01`...). `variableName` names each tank, and Core adds `bmkhs_` (`fuel/fn_fuelTankVarName.sqf`). A missing or duplicate name falls back to `bmkhs_fueltank<n>` / `bmkhs_auxtank<n>` and logs an error. Fuel update runs wherever the pack calls coreUpdate (the H-60 does this on the owner only). It needs `maxTotFuelMass > 0`. It does not depend on `useSystems`.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_<tank>Mass` | Number, kg | local (owner only) | Fuel in the tank. On init and whenever Arma `fuel` drifts > 1 %, it is set from `fuel _heli`: internal tanks are filled first, split by capacity. Each frame it is updated by transfer, leak (tank damage > 0.5), engine and APU burn. Clamped 0..Max. Not networked: remote machines keep their init value. (`fuel/fn_fuelSet.sqf`, `fuel/fn_fuelUpdate.sqf`) |
| `bmkhs_<tank>Max` | Number, kg | local (every machine that runs coreConfig) | Config `capacity`. Static. (`fuel/fn_fuelVariables.sqf`) |
| `bmkhs_<tank>Low` | Number, kg | local (every machine that runs coreConfig) | Config `lowFuelKg`. Static. Internal tanks only. Used by AUTO transfer. |
| `bmkhs_<tank>Installed` | Bool | local seed. The aircraft may write it, networked | Internal tanks only. Fixed tanks are seeded true. Removable tanks keep any value the aircraft set before coreConfig, else false. Input for the aircraft (H-60: `bmkhs_erfsTankInstalled`). An uninstalled removable tank does not leak or transfer, and its capacity is excluded. |
| `bmkhs_<tank>XferOn` | Bool | net when Core clears it | Input for `role = "xfer"` cells. The aircraft sets it true to gravity-feed the cell's `Outputs` (default: all mains). Core sets it false (broadcast) when the cell runs dry. Transfer is held off while any armed aux tank still has more than 10 kg. |
| `bmkhs_<auxTank>Mass` | Number, kg | local (owner only) | Fuel in an aux tank. Forced to 0 when no `auxTank` magazine is on that station's pylons. |
| `bmkhs_<auxTank>Max` | Number, kg | local | Config `capacity`. |
| `bmkhs_<auxTank>EmptyArmed` | Bool | local (owner only) | Re-arm flag for an "empty" advisory. Set true while the tank is absent or holds 10 kg or more. Set false while it holds less than 10 kg **and** `bmkhs_fuelPageOpen` is true. Seeded false. |
| `bmkhs_<flowingVar>` | Bool | net (on change), seeded locally false on every machine | Named by `flowingVar` on a tank `Outputs` entry or an aux tank, or by `xferFlowingVars[]` (one per main, in main order). True on any frame where fuel moved along a path with that name. Several paths may share one name. |
| `bmkhs_totFuelMass` | Number, kg | local (owner only) | Total fuel in all internal and aux tanks. Core also calls `setFuel` with total / max. |
| `bmkhs_maxTotFuelMass` | Number, kg | local | Capacity of the tanks currently fitted (internal and aux). Updated on resync. |
| `bmkhs_numFuelTanks` | Number | local | Config `numFuelTanks`. 0 means no tank model, so engines and APU are always fuelled. |
| `bmkhs_checkRunning` | Bool | net when Core clears it | Input: the aircraft sets it true to start a FUEL CHECK. Core sets it false when the check ends. |
| `bmkhs_checkDone` | Bool | net | Set true when a check completes. Core never clears it, so the aircraft must. |
| `bmkhs_checkPendingAdvisory` | Bool | net | Set true on completion if neither `bmkhs_checkActivePlt` nor `bmkhs_checkActiveCpg` is true. Core never clears it. |
| `bmkhs_checkBurnRate` | Number, lb/h | net | Average burn over the check: `(checkStartFuel - totFuelMass)` per elapsed time. Written only on completion. |
| `bmkhs_checkBurnoutZulu` | String, `"H:MML"` (e.g. `"9:05L"`, hour not padded) | net | In-game `dayTime` at which fuel runs out at that burn rate. Written on completion. |
| `bmkhs_checkVfrZulu` | String, `"H:MML"` | net | Burnout minus 20 min. |
| `bmkhs_checkIfrZulu` | String, `"H:MML"` | net | Burnout minus 30 min. |

Fuel inputs Core seeds or reads (the aircraft writes these):

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_xferMode` | String | local seed `"AUTO"` | XFER pump selection. `"AUTO"`, or one of the `xferDestinations[]` labels (upper case) to pump into that main. Anything else is off. Needs exactly two mains. AUTO also needs bleed air (`bmkhs_pneuAvail`) or a running engine. |
| `bmkhs_crossfeedMode` | String | local seed = first `CrossfeedModes` `position` | Picks which tank each engine draws from (`engSources[]`), for engines without their own selector. An entry of `"off"` is a deliberate no-fuel source and the engine starves and shuts down. Read in `engine/fn_engineFuelAvail.sqf`. |
| `bmkhs_<control>Idx` of an engine's `fuelSelector` | Number | as the control | An engine that declares `fuelSelector` and `fuelSources[]` (engine config) draws from `fuelSources[]` at that control's position instead - one lever per engine, no crossfeed table. `"off"` there is no fuel. |
| `bmkhs_<group>AuxOn` | Bool | local seed (`bmkhs_lAuxOn`, `bmkhs_rAuxOn`) | Arms the aux tanks whose `group` matches. The group name is lower-cased in the variable name. |
| `bmkhs_checkStartTime` | Number, seconds of `CBA_missionTime` | local seed 0 | When the check started. The check does nothing while this is 0 or less. |
| `bmkhs_checkStartFuel` | Number, kg | local seed 0 | `totFuelMass` at the start of the check. |
| `bmkhs_checkMinutes` | Number, minutes | local seed 15 | How long the check runs. |
| `bmkhs_checkActivePlt` / `bmkhs_checkActiveCpg` | Bool | local seed false | A crew station is viewing the check. Suppresses `checkPendingAdvisory`. |
| `bmkhs_fuelPageOpen` | Bool | not seeded | Read only. See `EmptyArmed`. |

### Damage and repair

Damage is read through `bmkhs_fnc_damageGet` (see Read functions), by role - not by hitpoint name.

`systems/repair/fn_repair.sqf` runs on the owner every frame `coreUpdate` is ticked - before the idle gate, since a shut-down aircraft is repaired with nobody aboard - and acts after a hitpoint reads lower than it did a second earlier. On a systems aircraft the `mainRotor` hitpoint doubles as the rotor lock, held at 0.9 while `bmkhs_shiftLocked` (`engine/fn_engineUpdate.sqf`); its drop counts as a repair only when the lock was not holding it at the previous read, so a no-systems aircraft's rotor repair is seen like any other. The poll holds the `tailRotor` hitpoint at `GSTRESS_REPAIR_MARK` (`gStress.hpp`), putting it back whenever it reads 0, so a repair of an otherwise undamaged aircraft is still seen; each repair seen, and whether it was full, is logged to the RPT as `[BMKHS] repair`; a full repair (every other hitpoint at or below the mark) also resets the g-stress state. It writes no new outputs. It does these things:

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| storage `bmkhs_<variableName>[n]` | as above | as above | An undamaged or role-less store is refilled (internal charge set to 1.0). The published value follows on the next solve. |
| `bmkhs_engineOverspeed`, `bmkhs_engChips`, `bmkhs_engFailed`, `bmkhs_lowOilPsiFailure`, `bmkhs_engOilPsiLow` | Array of Bool per engine (engine outputs) | net | Each repaired engine (damage 0) has its entry cleared to false. These are engine-owned outputs, documented with the engine. |
| `bmkhs_<variableName>[n]Dmg` | Number, 0..1 | local | Damage of a torque-rated part with no damage role, which Core keeps instead of a hitpoint - every useSystems = 0 drive part (`bmkhs_noseGearbox<n>Dmg`, `bmkhs_transmissionDmg`), and a declared `perEngine` gearbox. Accrued in `systems/fn_systemTorque.sqf`; set to 0 by a repair. |

G-stress (`damage/fn_damageGStress.sqf`) runs on the owner every frame and publishes:

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_gFatigue` | Number, 0..1 | 10 Hz | Airframe fatigue from positive g above 3.5. Never decreases in flight; 0 after a full repair. |
| `bmkhs_partsLost` | Array of String | 10 Hz | Tail structure gone: any of `"stabilator"`, `"verticalFin"`, `"tailboom"`. The wings they take (`GSTRESS_WINGS_*`, `gStress.hpp`) make nothing, a tail rotor stops with the fin or boom, and the CG moves forward. |
| `bmkhs_bladeState` | Array per simple rotor of Array per blade `[mode, track]` | 10 Hz | Main rotor blade failures: mode 0 ok, 1 out of track, 2 tip cap lost, 3 PC link snapped, 4 separated (`gStress.hpp`); track is the lift error of a blade out of track. A tail rotor's list is empty. |

A separated blade's centrifugal pull (`m × r × ω²`) is applied at the hub, turning with the rotor, and past `GSTRESS_MOUNT_RATING` it accrues `transmission` damage at `(F − rating) / GSTRESS_MOUNT_DIVISOR` per second, and rolls the same amount × `GSTRESS_SHED_SCALE` for another blade to let go. At 1.0 the transmission's `breaksOnFailure` takes the rotors with it, so the rotor stops: the time to that falls out of Nr², blade mass and how many blades are gone.

### State and air data

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_vel2D` | Number, m/s, clamped 0 to 180 kt | 10 Hz | Indicated-style airspeed. Forward (y) component of the air-relative model-space velocity. Never negative. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_vel3D` | Number, m/s | local (owner only) | Magnitude of the air-relative model-space velocity. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_gndSpeed` | Number, m/s | 10 Hz | Ground speed. Magnitude of model-space x and y ground velocity (no wind). Body axes, so it reads low when pitched or rolled. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velClimb` | Number, m/s | local (owner only) | Vertical speed. World z of smoothed velocity. Positive = climbing. Wind has no vertical part, so this is ground-referenced. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velModelSpace` | Array [x, y, z], m/s, model space | local (owner only) | Smoothed air-relative velocity (ground velocity minus wind and the gust on it, `bmkhs_velGustWorldSpace`). Wind and gust are rotated by heading only, not pitch or roll. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velModelSpaceNoWind` | Array [x, y, z], m/s, model space | local (owner only) | Ground-relative velocity in body axes, the engine's value for the frame - zero while the aircraft is held on its wheels (`bmkhs_suspHeldPose`), as are the other velocities and the body rates. What the aircraft flies on; a display reads `bmkhs_velModelSpaceNoWindFiltered`. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velWorldSpace` | Array [x, y, z], m/s, world space | local (owner only) | Air-relative velocity in world axes (velocity minus wind), the engine's value for the frame. A display reads `bmkhs_velWorldSpaceFiltered`. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velWorldSpaceNoWind` | Array [x, y, z], m/s, world space | local (owner only) | Ground-relative velocity in world axes, the engine's value for the frame. A display reads `bmkhs_velWorldSpaceNoWindFiltered`. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velModelSpaceNoWindFiltered`, `bmkhs_velWorldSpaceNoWindFiltered`, `bmkhs_velWorldSpaceFiltered` | Array [x, y, z], m/s | 10 Hz | The three velocities above smoothed over `VEL_SMOOTH_TIME` with `bmkhs_fnc_utilSmooth`, for display only - a velocity vector, flight path vector or vertical speed read raw flickers. Nothing in Core flies on them. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_velWindModelSpace` | Array [x, y, 0], m/s, model space | local (owner only) | Wind velocity rotated into body x/y by heading only. z is always 0. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_angVelModelSpace` | Array [x, y, z], rad/s (Arma `angularVelocityModelSpace`), model space | local (owner only) | Body angular rates, the engine's values for the frame; zero while held on the wheels. The rates are **left-handed** - Arma's documentation: rotations are clockwise; the flight log agrees: + x nose down, + y roll left, + z nose right. A point at `r` from the center of mass moves at `-(ω × r)` from the rotation, so the air it meets from the rotation is `ω × r`. `addTorque` is left-handed the same way - Arma's own documentation: it does not follow the right-hand rule. (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_angAccModelSpace` | Array [x, y, z], rad/s², model space | local (owner only) | Body angular acceleration: the change in `bmkhs_angVelModelSpace` over the frame, same signs. The flight log's `angAcc` (set in `state/fn_stateVelocities.sqf`) |
| `bmkhs_rigidBodyActive` | Boolean | 10 Hz | True while Core's rigid body is moving and turning the aircraft (`useCoreRigidBody`): in flight, a second clear of the ground and of any contact. False on the wheels, after a contact, and on an aircraft without the switch - Arma's physics has it. The flight log's `rigidBody`. (set in `rigidBody/fn_rigidBodyUpdate.sqf`) |
| `bmkhs_worldAccel` | Array [x, y, z], m/s², world space | local (owner only) | Raw kinematic acceleration: frame difference of `bmkhs_velWorldSpaceNoWind`. Gravity not included. Not smoothed. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_worldAccelFiltered` | Array [x, y, z], m/s², world space | local (owner only) | `bmkhs_worldAccel` smoothed per axis. Source for the ball terms and body accel. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_bodyAccel` | Array [right, forward, up], m/s², body axes | local (owner only) | Specific force (what an accelerometer reads): filtered world accel plus 1 g up, projected onto the body right, forward and up vectors. Level and still reads about [0, 0, +9.806]. Element 0 equals `bmkhs_ballTerms # 2`. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_loadFactor` | Array [right, forward, up], g | 10 Hz | `bmkhs_bodyAccel` / 9.806 - the load factor at the centre of mass. `# 2` is what a g-meter reads: about 1.0 level and still. The flight log's `loadFactorG` is `# 2`. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_ballTerms` | Array [kLat, gLat, sum], m/s² | local (owner only) | Lateral ball breakdown along the body right axis. `# 0` kLat = filtered kinematic acceleration toward the right. `# 1` gLat = 9.806 × (z component of the body right vector); negative when the right side is low. `# 2` = kLat + gLat = lateral specific force, positive to the right. A physical ball deflects opposite to this: sum positive = ball LEFT, sum negative = ball RIGHT (e.g. right side low in a hover gives a negative sum, ball right). Not clamped or filtered beyond the accel smoothing. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_aero_beta_g` | Number, g, clamped -1 to +1 | 10 Hz | Trim-ball value: `bmkhs_bodyAccel # 0` / 9.806, then first-order low-pass (tau 0.60 s). Positive = lateral specific force to the right, so a physical ball sits LEFT; negative = ball RIGHT. Core autopilot code relies on this raw sign; flip it only in your display. Under Arma's physics right pedal moves it negative (the tail rotor's own side force leads); on Core's rigid body the nose is free, the ball follows the sideslip and right pedal moves it positive - turn coordination and auto pedal take their pedal sense from `useCoreRigidBody`, and a display draws the physical ball at every speed. The AH-64D pack also blends the display sign with speed (`fn_avionicsSlipIndicator.sqf`). (set in `state/fn_stateAeroValues.sqf`) |
| `bmkhs_aero_beta_deg` | Number, degrees | 10 Hz | Aerodynamic sideslip: asin(x / |v|) of `bmkhs_velModelSpace`. Positive = aircraft moving right through the air (relative wind from the right). 0 when the velocity is zero. (set in `state/fn_stateAeroValues.sqf`) |
| `bmkhs_accelX` | Number, m/s², body x (right) | local (owner only) | Smoothed time derivative of `bmkhs_velModelSpaceNoWind # 0`. Gravity not included. Derivative of a body-axis velocity, so rotation terms are included as they fall. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_accelY` | Number, m/s², body y (forward) | local (owner only) | Same as above for the forward axis. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_accelZ` | Number, m/s², body z (up) | local (owner only) | Same as above for the up axis. (set in `state/fn_stateAccelerations.sqf`) |
| `bmkhs_radAlt` | Number, metres, exact | 10 Hz | Height above the ground, `getPos _heli # 2`, unrounded and unclamped. A radar altimeter's steps and range are the reader's to apply - Core publishes no display values. (set in `state/fn_stateAltitude.sqf`) |
| `bmkhs_rtrRpm` | Number, ratio (1.0 = 100 % Nr) | local (owner only) | Rotor speed: `bmkhs_xmsnOutputRpm` / `bmkhs_engDesignRpm`. Forced to 0 when main rotor damage is 1.0. (set in `state/fn_stateRtrRpm.sqf`) |
| `bmkhs_wheelCompression` | Array, metres, one per `Wheels` class | 10 Hz | Each wheel's strut compression, -1 while it is off the ground. Empty on an aircraft with no `class Wheels`. (set in `suspension/fn_suspensionWheel.sqf`) |
| `bmkhs_wheelGround` | Array, one [object, parent] per `Wheels` class | local (owner only) | What each wheel stands on: the object its ray hit and the object that one belongs to, `objNull` for the terrain. Meaningful only while that wheel's `bmkhs_wheelCompression` is 0 or more. `bmkhs_fnc_rigidBodyContact` reads it. (set in `suspension/fn_suspensionWheel.sqf` and `suspension/fn_suspensionPlace.sqf`) |
| `bmkhs_wheelCastorPinned` | Array of Bool, one per `Wheels` class | local (owner only) | Each wheel's lock pin in: a castoring wheel whose `lockControl` is on and whose swivel sits within `castorPinAngle` of centre. False for a wheel that does not castor or has no lock. Worked out each frame ahead of the parked hold, so a parked aircraft's is current. `fn_suspensionCastor.sqf` and the engine display's `TW LOCK` / `TW UNLK` read it. (set in `suspension/fn_suspensionUpdate.sqf`) |

Ground contact is not a variable. Call `[_heli] call bmkhs_fnc_stateOnGround` (`state/fn_stateOnGround.sqf`). With `class Wheels` declared, Core's or Arma's, it is weight on wheels: true while the wheel named by `weightOnWheels` (any wheel, if none is named) has a `bmkhs_wheelCompression` entry of 0 or more. Without wheels it is true when `isTouchingGround` is true or `bmkhs_radAlt` < 0.15 m. Both inputs are in the net state, so it answers on the crew's machines as well as the owner's.

### Environment

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_barAlt` | Number, feet, exact | 10 Hz | Pressure altitude - what the barometric altimeter reads, before any display rounding, which is the reader's. MSL height in feet plus the base altitude of the CBA setting `bmkhs_helisimEnvironment` (Standard Day 0, Europe 800, Middle East 1800, Central Asia 5000, Asia 3100 ft). Altimeter setting is fixed at 29.92 inHg; mission weather does not change it. (set in `environment/fn_environment.sqf`) |
| `bmkhs_fat` | Number, °C, exact | 10 Hz | Free air temperature where the aircraft is: the setting's mean lapsed 1.98 °C per 1000 ft of MSL height, with the day's swing in the air near the ground - see *How the air is solved* below. On Standard Day it is the lapse alone, 15 °C at sea level. (set in `environment/fn_environment.sqf`) |
| `bmkhs_pressure` | Number, hPa | local (owner only) | The standard atmosphere's pressure at `bmkhs_barAlt`. The engine's inlet starts from it. Init value is 1013.25. (set in `environment/fn_environment.sqf`) |
| `bmkhs_dewPoint` | Number, °C | local (owner only) | Dew point of the air there. Equal to `bmkhs_fat` where the air is saturated - in fog, or cooled to it. -273.15 in dry air, which is Standard Day. (set in `environment/fn_environment.sqf`) |
| `bmkhs_rho` | Number, kg/m³ | local (owner only) | Air density from `bmkhs_pressure`, `bmkhs_fat` and the vapour pressure e of `bmkhs_dewPoint`: (p - 0.378 e) / (287.05 × T). Init value is 1.225. (set in `environment/fn_environment.sqf`) |
| `bmkhs_rainCooling` | Number, °C | local (owner only) | What rain has taken off `bmkhs_fat` where the aircraft is. 0 with no rain, and on Standard Day. |
| `bmkhs_windSpeed` | Number, m/s | 10 Hz | The steady wind's speed: the mission's `wind` with its jumps eased over `ENV_WIND_TIME`. No gust is in it. 0 when `bmkhs_windDisabled` is set. (set in `environment/fn_environment.sqf`) |
| `bmkhs_windDirFrom` | Number, degrees true 0-359, integer | 10 Hz | The direction the wind blows FROM - the meteorological convention a pilot reads (a wind from the west is 270). It is the steady wind's, already turned round from the way Arma's `wind` blows - a readout of where the wind is from uses it as published. A wind arrow drawn pointing the way the wind BLOWS needs the opposite, `(bmkhs_windDirFrom + 180) mod 360`, converted in the pack (the UH-60's PFD / ND arrows do this). 0 with no wind, and when `bmkhs_windDisabled` is set. (set in `environment/fn_environment.sqf`) |
| `bmkhs_velWindWorldSpace` | Array [east, north, 0], m/s | local (owner only) | The steady wind's velocity vector (direction the air moves toward). [0,0,0] unless `bmkhs_rotorModel == 0`; also zero when wind is disabled. (set in `environment/fn_environment.sqf`) |
| `bmkhs_velGustWorldSpace` | Array [east, north, up], m/s | local (owner only) | The gust on the steady wind: the Dryden turbulence of MIL-F-8785C, its strength from the wind's speed and the height above ground, scaled by Arma's `gusts` (none at 0, the specification's own at 1). Zero with no wind, with wind disabled, and unless `bmkhs_rotorModel == 0`. Only `bmkhs_velModelSpace` and the airspeeds read from it carry the gust - the climb rate and the display velocities do not. (set in `environment/fn_environmentGusts.sqf`) |

#### How the air is solved

The setting is the base and the mission moves it. The setting is the server's, shared by every client, so every aircraft in a mission is in the same environment. `environment/fn_environmentWeather.sqf` holds each setting's numbers and solves, once a second and once for every aircraft the machine flies, what the mission's clock and sky make of the day; `environment/fn_environment.sqf` solves the air where each aircraft is, every frame. Core reads Arma's own values only - `dayTime`, `BIS_fnc_sunriseSunsetTime`, `overcast`, `wind`, `gusts`, `fog` - whatever mod drives them.

| `bmkhs_helisimEnvironment` | Base altitude, ft | Mean FAT, °C | Swing, °C | Dew point, °C | Average wind, m/s | Average cloud |
|---|---|---|---|---|---|---|
| 0 Standard Day | 0 | 15 | none | dry | - | - |
| 1 Europe - Summer | 800 | 18 | ±5 | 12 | 2.7 | 55 % |
| 2 Europe - Winter | 800 | -3 | ±3 | -4 | 3.6 | 79 % |
| 3 Middle East - Summer | 1800 | 31 | ±7 | 14 | 3.2 | 25 % |
| 4 Middle East - Winter | 1800 | 14 | ±5 | 6 | 2.7 | 41 % |
| 5 Central Asia - Summer | 5000 | 22 | ±7 | 8 | 2.5 | 31 % |
| 6 Central Asia - Winter | 5000 | -4 | ±5 | -10 | 2.4 | 61 % |
| 7 Asia - Summer | 3100 | 21 | ±5 | 16 | 1.9 | 63 % |
| 8 Asia - Winter | 3100 | -2 | ±5 | -7 | 2.5 | 43 % |

A region is the unweighted mean of its countries' averages: Europe - Estonia, Latvia, Lithuania, Belarus, Poland, Ukraine, Belgium, Germany, France, the Czech Republic, Slovakia, Russia; the Middle East - Iran, Iraq, Israel, Jordan, Lebanon, Saudi Arabia, Syria, Yemen, Oman, the UAE, Qatar; Central Asia - Kazakhstan, Uzbekistan, Turkmenistan, Afghanistan, Tajikistan, Kyrgyzstan; Asia - China, Mongolia, North Korea, South Korea, Taiwan, Japan. Elevation is each country's average. The rest are 1991-2020 normals, summer June to August and winter December to February: mean temperature and the swing, half the mean daily maximum less the mean daily minimum (CRU TS 4.08); dew point and wind (ERA5); cloud cover (CRU TS 4.08 country files, which have none for Taiwan).

- **Standard Day** is the standard atmosphere, dry, and nothing below moves it: the test and fitting reference.
- **Pressure** is the standard atmosphere's at the pressure altitude (U.S. Standard Atmosphere 1976). Temperature does not enter it.
- **Free air** is the setting's mean FAT at the map's sea level, lapsed 1.98 °C per 1000 ft.
- **The swing sits on the ground.** The afternoon's surface is the swing above the mean, and the air above the ground falls 3 °C per 1000 ft (the dry adiabatic rate) until it meets the free air; that profile stays aloft overnight. The night cools the surface under it, as the square root of the time since sunset, to the swing below the mean by sunrise, in a layer that thins exponentially with height above ground (Stull, *Practical Meteorology*, eq. 18.3-18.5). The morning burns that layer off from the ground up (eq. 18.2), back to the afternoon's by sunset. Height above ground is the terrain's, or the sea's, eased over `ENV_AGL_TIME`.
- **Overcast** is read as middle cloud against the region's average: more of it cools the afternoon and keeps the night milder, less does the opposite (eq. 2.35, 2.39).
- **Wind** against the region's average sets the night: more wind, a deeper and weaker cold layer and a warmer dawn; less, a shallower and colder one - no colder at the surface than the dew point, or than the average dawn where that is the colder. It is solved for no less than `ENV_NIGHT_WIND_MIN`.
- **Moisture** is the setting's dew point at its base, thinning with pressure aloft and never more than the air holds. In fog the air is saturated below `fog` × 300 ft above the ground.
- **Rain** cools the air and wets it, toward its wet-bulb temperature - where it is saturated, the heat for the evaporation having come out of the air (eq. 4.17, 4.18). The mission's `rain`, 0 to 1, is a rain rate in three even bands, smooth through their edges: light to 2.5 mm/h at one third, moderate to 7.6 mm/h at two thirds (the AMS Glossary's limits), heavy to 50 mm/h at 1. The rain water that rate holds in the air and what it evaporates into the air are the Kessler scheme's (Klemp and Wilhelmson 1978, as the WRF model's `module_mp_kessler` has them). Against it the rain-cooled air mixes back out, to within 5% in 1.5 hours (`ENV_RAIN_RECOVERY`; cold pools over the Netherlands recover in 1 to 2 hours, Kruse et al. 2022), while it rains as well as after. So light rain settles about a third of the way to saturation, moderate a little over half and heavy about four fifths, in 5 to 20 minutes: on a Middle East summer afternoon 5, 9 and 13 °C cooler. A mission that opens in rain starts settled. It is solved once for the mission, in the setting's mean air at its base altitude, and each aircraft is taken that share of the way to its own wet-bulb, whatever its height - there is no cloud base.
- **Not solved:** the air inside cloud, and the altimeter setting.

`python python/dev/engine.py env` prints each setting's FAT by hour and height on its average day, and its dawn and afternoon under other skies and winds.

### Mass and balance

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_gwt` | Number, kg | 10 Hz | Gross mass: empty mass (or matching `EmptyMassVariants` entry), occupied seats, fitted equipment, internal fuel, internal magazine rounds (every turret's, the driver's included), and wing-station stores and external fuel. Written only by the owner. When the CBA test-GWT option is on, replaced by that weight clamped between empty and `maxGrossMass`. All contributors come from config. (set in `mass/fn_massUpdate.sqf`) |
| `bmkhs_cg` | Number, metres, longitudinal only | 10 Hz | Longitudinal CG: total forward moment / mass, in the same frame as the config arms (H-60 config: arm = {right, forward, up} m; larger = further forward). Compare directly with `bmkhs_fwdCgLimit` / `bmkhs_aftCgLimit`. Not a fuselage station; convert with `bmkhs_fsDatum` if needed. In test-GWT mode it is real moments divided by the test mass. Moved forward by the tail structure in `bmkhs_partsLost` (`gStress.hpp`). Lateral CG is not published. (set in `mass/fn_massUpdate.sqf`) |
| `bmkhs_fwdCgLimit` | Number, metres, same frame as `bmkhs_cg` | local (owner only) | Forward CG limit, read from config `fwdCgLimit`. Static. (set in `mass/fn_massVariables.sqf`) |
| `bmkhs_aftCgLimit` | Number, metres, same frame as `bmkhs_cg` | local (owner only) | Aft CG limit, read from config `aftCgLimit`. Static. (set in `mass/fn_massVariables.sqf`) |
| `bmkhs_fsDatum` | Number, metres | local (owner only) | Fuselage-station 0 reference, config `fsDatum`. Empty-airframe arm = fsDatum − emptyMom/emptyMass. Static. (set in `mass/fn_massVariables.sqf`) |
| `bmkhs_emptyMass` | Number, kg | local (owner only) | Config `emptyMass`. Does not reflect `EmptyMassVariants`; the variant is only applied inside the gross-weight sum. Static. (set in `mass/fn_massVariables.sqf`) |
| `bmkhs_maxGrossMass` | Number, kg | local (owner only) | Config `maxGrossMass`. Used to bound the test weight. Static. (set in `mass/fn_massVariables.sqf`) |

### Stabilator

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_stabilatorPosition` | Number, degrees (per config `heliSimStabTable`) | local (owner only) for live value | Stabilator incidence. Moves toward the `heliSimStabTable` value (by collective and `bmkhs_vel2D`) at a lerp rate of (1/1.5) × dt. Frozen when stabilator damage ≥ `SYS_STAB_DMG_THRESH` or `bmkhs_dcBusOn` is false. Only the init 0 is broadcast; per-frame updates are not. Sign is that of the config table; the same value drives the `Hstab` animation source. Only updated for a wing named "stabilator". (set in `wing/fn_wing.sqf`, init in `wing/fn_wingVariables.sqf`) |

Fuselage and airfoil folders publish no designer-facing values.

### Flight management computer and hold modes

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_fmcPitchOn` | Bool, default true | net | FMC pitch channel on. When false, the pitch SAS and attitude hold pitch outputs are zeroed (the flight director's too, when it holds pitch), and the actuator also uses this flag for its lag model. Set with `bmkhs_fnc_fmcSetChannel [heli,"pitch",bool]`. (set in `fmc/fn_fmcVariables.sqf`, `fmc/fn_fmcSetChannel.sqf`) |
| `bmkhs_fmcRollOn` | Bool, default true | net | FMC roll channel on. Same as pitch, for the roll SAS and attitude hold roll outputs. (set in `fmc/fn_fmcVariables.sqf`, `fmc/fn_fmcSetChannel.sqf`) |
| `bmkhs_fmcYawOn` | Bool, default true | net | FMC yaw channel on. When false, the yaw SAS and heading hold outputs are zeroed (the flight director's too). (set in `fmc/fn_fmcVariables.sqf`, `fmc/fn_fmcSetChannel.sqf`) |
| `bmkhs_fmcCollOn` | Bool, default true | net | FMC collective channel on. When false, the altitude hold output is zeroed (the flight director's too). (set in `fmc/fn_fmcVariables.sqf`, `fmc/fn_fmcSetChannel.sqf`) |
| `bmkhs_fmcSasAvail`, `bmkhs_fmcAttHoldAvail`, `bmkhs_fmcAltHoldAvail`, `bmkhs_fmcHdgHoldAvail`, `bmkhs_fmcFdAvail` | Bool | net on change | The feature is declared in `class FMC` and its `gate[]` holds. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fd_<mode>` | Bool, one per declared mode | net on change | Flight director mode engaged (`ralt`, `alt`, `altp`, `ias`, `hdg`, `nav`, `hvr`). (set in `fmc/fn_fmcFdMode.sqf`) |
| `bmkhs_fdTgt_<target>` | Number, m / m/s / deg | net on change | Flight director target, clamped or wrapped and snapped to its declared step. (set in `fmc/fn_fmcFdTarget.sqf`) |
| `bmkhs_fdWptBearing`, `bmkhs_fdWptDistance` | Number, deg / m, -1 with no waypoint | net on change | To `bmkhs_fdWaypoint`. NAV flies the bearing. (set in `fmc/fn_fmcFlightDirector.sqf`) |
| `bmkhs_fdWaypoint` | Array posASL, or [] | input | The aircraft's active waypoint. The aircraft writes it; seeded [] locally if unset. |
| `bmkhs_fmcTrimOn` | Bool, default true | net | The force trim switch. Off, the trim positions are held at 0, the force trim button does nothing and beep does nothing. Back on, the trim is set to where the controls are. (set in `fmc/fn_fmcVariables.sqf`, `fmc/fn_fmcSetChannel.sqf`, read in `trim/fn_trimUpdate.sqf`) |
| `bmkhs_trimOn` | Bool | local | Force trim is working: `bmkhs_fmcTrimOn`. (set in `trim/fn_trimUpdate.sqf`) |
| `bmkhs_trimBeepDelta` | Array [pitch, roll], trim fraction | local | The beep's stick travel this frame, 0 when not beeping. An attitude hold with `trimGain[]` moves its reference by it. (set in `trim/fn_trimUpdate.sqf`, read in `fmc/fn_fmcAttitudeHold.sqf`) |
| `bmkhs_trimBeepFd` | Array [pitch, roll], trim fraction | local | The beep's travel this frame for a press made on a flight director axis - it moves that director's target, not the stick. (set in `trim/fn_trimUpdate.sqf`, read in `fmc/fn_fmcFlightDirector.sqf`) |
| `bmkhs_forceTrimInterupted` | Bool | net | True while the force-trim (trim release) button is held. While true, attitude hold does nothing and heading hold drops out. On release it goes false and new hold references are captured. Note the spelling ("Interupted"). (set in `trim/fn_trimForceHold.sqf`, `trim/fn_trimForceRelease.sqf`) |
| `bmkhs_attHoldActive` | Bool | net | Attitude/position/velocity hold engaged. Toggled by the `bmkhs_holdModeAttitude` key. Cleared by `bmkhs_holdModesOff`. This is the mode state only. It stays true even when the pitch/roll channel is off or the hold's `gate[]` is shut, and both of those zero the output. (set in `fmc/fn_fmcAttitudeHoldEnable.sqf`, `fmc/fn_fmcHoldModesDisable.sqf`) |
| `bmkhs_attHoldSubMode` | String `"pos"` / `"vel"` / `"att"` | net | Which attitude hold law applies. Chosen every frame from ground speed, even when the hold is off: `pos` at `posBelowKts` GS or less; `vel` up to `velBelowKts` accelerating, `att` above it until back below `attBelowKts` decelerating (`class FMC >> AttitudeHold`). Only sub-modes in `subModes[]`; where speed picks an undeclared one, the nearest declared applies. (set in `fmc/fn_fmcAttitudeHold.sqf`, `fmc/fn_fmcAttitudeHoldEnable.sqf`) |
| `bmkhs_attHoldDesiredPos` | Array `getPos` [x,y,z], m | net | Position hold reference. Captured on engage in `pos`, and again on force-trim release. (set in `fmc/fn_fmcAttitudeHoldEnable.sqf`, `trim/fn_trimForceRelease.sqf`) |
| `bmkhs_attHoldDesiredVel` | Array [x, y], m/s, body axes | net | Velocity hold reference. x is the NEGATED model-space lateral velocity, so + = left. y is forward velocity, + = forward. Reset to [0,0] by hold-modes-off. (set in `fmc/fn_fmcAttitudeHoldEnable.sqf`, `trim/fn_trimForceRelease.sqf`, `fmc/fn_fmcHoldModesDisable.sqf`) |
| `bmkhs_attHoldDesiredAtt` | Array [pitch, bank], deg | net | Attitude hold reference, as returned by `BIS_fnc_getPitchBank`. When turn coordination ends, heading hold sets bank to 0. (set in `fmc/fn_fmcAttitudeHoldEnable.sqf`, `trim/fn_trimForceRelease.sqf`, `fmc/fn_fmcHeadingHold.sqf`, `fmc/fn_fmcHoldModesDisable.sqf`) |
| `bmkhs_altHoldActive` | Bool | net | Altitude hold engaged. Toggled by the `bmkhs_holdModeAltitude` key, which only engages within `engageFpm` of level. It drops out on its own when collective moves more than `collBand` from `altHoldCollRef`, or when the highest engine torque (`bmkhs_engPctTq`) reaches `dropAboveTq` (`class FMC >> AltitudeHold`). (set in `fmc/fn_fmcAltitudeHold.sqf`, `fmc/fn_fmcAltitudeHoldEnable.sqf`, `fmc/fn_fmcHoldModesDisable.sqf`) |
| `bmkhs_altHoldSubMode` | String `"rad"` / `"bar"` | net | Radar or barometric altitude hold. While engaged it is `rad` below `radBelowFt` AGL and under `radBelowKts` GS, and `bar` otherwise. It is only re-evaluated while the hold is engaged. (set in `fmc/fn_fmcAltitudeHold.sqf`, `fmc/fn_fmcAltitudeHoldEnable.sqf`) |
| `bmkhs_altHoldDesiredAlt` | Number, m (AGL in `rad`, ASL in `bar`) | net | Altitude hold reference, rounded to the metre on engage. It is 0 when the hold is off. Engage chooses AGL or ASL once. The sub-mode can switch later without the reference being re-captured. (set in `fmc/fn_fmcAltitudeHoldEnable.sqf`, `fmc/fn_fmcHoldModesDisable.sqf`) |
| `bmkhs_altHoldCollRef` | Number 0..1 (collective) | net | Collective position captured when altitude hold engaged. Used for the `collBand` disengage band. (set in `fmc/fn_fmcAltitudeHoldEnable.sqf`) |
| `bmkhs_hydBoost`, `bmkhs_hydBoostGate` | Bool, array | local | `class HydraulicBoost` declared in the flight controls config, and its `gate[]`. For aircraft without an FMC: while boost is on (`bmkhs_hydBoostOn`) and the gate holds, every axis skips the `inputLagValue` lag, as SAS does. (set in `actuator/fn_actuatorVariables.sqf`, read in `actuator/fn_actuator.sqf`) |
| `bmkhs_hydBoostOn` | Bool, default true | net | The hydraulic boost switch. Off, a boosted aircraft's controls take the `inputLagValue` lag. |
| `bmkhs_hdgHoldActive` | Bool | net | Heading hold engaged. There is no button for it. It is true whenever the aircraft is off the ground, force trim is not held, and pedal input is inside the breakout (`class FMC >> HeadingHold >> breakout[]`, by the attitude hold sub-mode, `pos` / `vel` / `att`). The heading is re-captured each time it re-engages. (set in `fmc/fn_fmcHeadingHold.sqf`) |
| `bmkhs_hdgHoldSubMode` | String `"hdg"` / `"trn"` / `"yaw"` / `"aut"` | net | Heading hold law, only updated while engaged. `hdg` = hold heading, below `hdgBelowKts` GS. `trn` = turn coordination: attitude hold on and bank over 7° (drops at under 3°). `yaw` = ball-centring yaw damping. `aut` = the auto-pedal assist owns the yaw axis. (set in `fmc/fn_fmcHeadingHold.sqf`) |
| `bmkhs_hdgHoldDesiredHdg` | Number, deg 0..360 (`getDir`) | net | Heading hold reference. Captured when the hold engages, when it re-enters `hdg`, and on force-trim release. (set in `fmc/fn_fmcHeadingHold.sqf`, `trim/fn_trimForceRelease.sqf`) |
| `bmkhs_hdgHoldDesiredSideslip` | Number, lateral g | net | Sideslip (ball) reference. Core always sets it to 0. (set in `trim/fn_trimForceRelease.sqf`) |
| `bmkhs_mixPitchOut` | Number, cyclic fraction, + = forward | local (owner only) | Sum of the aircraft's `ControlMixing` mixes targeting pitch, added to the cyclic pitch at the rotor. 0 with no mixes or while a mix's gate is shut. (set in `fmc/fn_fmc.sqf`, from `fmc/fn_fmcControlMixing.sqf`) |
| `bmkhs_mixRollOut` | Number, cyclic fraction, + = left | local (owner only) | As above, for roll. |
| `bmkhs_mixYawOut` | Number, pedal fraction, + = right | local (owner only) | As above, for the pedals. |
| `bmkhs_mixCollOut` | Number, collective fraction, + = up | local (owner only) | As above, for the collective - added to the collective the rotor gets. |
| `bmkhs_fmcSasPitchOut` | Number, ±0.2 cyclic fraction | local (owner only) | Pitch SAS rate-damping command added to the cyclic pitch. Same sign as `cyclicFwdAft`. Zero if the channel is off or the SAS `gate[]` is shut. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcSasRollOut` | Number, ±0.1 cyclic fraction | local (owner only) | Roll SAS command added to the cyclic roll. Same sign as `cyclicLeftRight`. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcSasYawOut` | Number, ±0.1 pedal fraction | local (owner only) | Yaw SAS command added to the pedals. Same sign as `pedalLeftRight`. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcAttHoldCycPitchOut` | Number, ±1 cyclic fraction | local (owner only) | Attitude/position/velocity hold command added to the cyclic pitch - or the flight director's, while IAS holds pitch or HVR slows to the hover. 0 when neither is flying it, force trim is held, the channel is off, or the `gate[]` is shut. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcAttHoldCycRollOut` | Number, ±1 cyclic fraction | local (owner only) | Same as the pitch output, for cyclic roll - the flight director's while HDG or NAV holds roll, or HVR slows to the hover. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcHdgHoldPedalYawOut` | Number, ±0.1 pedal fraction | local (owner only) | Heading hold / turn coordination command added to the pedals - or the flight director's, while HDG or NAV turns by pedal below `bankAboveKts` ground speed or under HVR. Forced to 0 when the springless-pedal or auto-pedal setting is on. (set in `fmc/fn_fmc.sqf`) |
| `bmkhs_fmcAltHoldCollOut` | Number, collective fraction. Range is set by the PID config. | local (owner only) | Altitude hold command added to the collective - or the flight director's, while RALT, ALT or ALTP holds it. 0 when neither is flying it. (set in `fmc/fn_fmc.sqf`) |

### Pilot inputs

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_cyclicFwdAft` | Number -1..1, + = forward | local (pilot's machine) | Cyclic pitch position: the player's input (`bmkhs_inputPitch`) after the rate command, when the keyboard or the mouse has the axis, and the actuator lag. It is the stick displacement only: no trim, SAS or hold. It holds its last value while the controls are frozen - flight-control hydraulics lost (`bmkhs_fltCtrlsSupplied` false) on an aircraft without `class HydraulicBoost`. (set in `input/fn_inputWrite.sqf`) |
| `bmkhs_cyclicLeftRight` | Number -1..1, + = LEFT | local (pilot's machine) | Cyclic roll position, worked out the same way as pitch. Calculated as left minus right. (set in `input/fn_inputWrite.sqf`) |
| `bmkhs_pedalLeftRight` | Number -1..1, + = right pedal | local (pilot's machine) | Pedal position: the player's input (`bmkhs_inputPedal`) after the assists and the actuator lag. It is the pedal from its yaw trim (`bmkhs_fnc_inputFromTrim`), not a pedal position. With auto pedal on it is the foot's pedal (`bmkhs_autoPedalPos`) as that share. It holds its last value while the controls are frozen, and when the tail rotor is unpowered or undriven (`bmkhs_tailRtrSupplied` / `bmkhs_tailRtrDriven` false). (set in `input/fn_inputWrite.sqf`) |
| `bmkhs_collectiveOutput` | Number 0..1, 0 = full down | local (pilot's machine) | Collective lever position: the player's input (`bmkhs_inputCollective`) after actuator lag. It holds its last value while the controls are frozen, and while the game is not focused or a dialog is open. Placed running in the air, it starts at the trim's collective and holds there until the lever meets it. (set in `input/fn_inputWrite.sqf`, `trim/fn_trimSeedRunning.sqf`) |
| `bmkhs_forceTrimPosPitch` | Number -1..1, + = forward | 10 Hz | Cyclic pitch trim position: where the stick rests. Set on force-trim release, moved by beep trim while held. Zeroed by force-trim reset and held at 0 while force trim is off. Held at 0 in springless mode and on a sticky keyboard axis. On an axis the rate command has, the rate command owns it: once the aircraft has settled with the control released (`RATECMD_TRIM_RATE`, `RATECMD_TRIM_TIME`) the stick's position is moved into the trim and the stick centres, so a crew member taking the controls with a centred stick carries on from the same control position. It eases to 0 on the ground. (set in `trim/fn_trimForceSet.sqf`, `trim/fn_trimForceReset.sqf`, `input/keyboard/fn_inputRateCommand.sqf`) |
| `bmkhs_forceTrimPosRoll` | Number -1..1, + = left | 10 Hz | Cyclic roll trim position. Same rules as pitch. (set in `trim/fn_trimForceSet.sqf`, `trim/fn_trimForceReset.sqf`) |
| `bmkhs_forceTrimPosYaw` | Number -1..1, + = right | 10 Hz | Pedal trim position. Held at 0 while force trim is off. When auto pedal is on, the foot's pedal is moved into it once the aircraft has settled with the pedal released (`RATECMD_TRIM_RATE`, `RATECMD_TRIM_TIME`), so a crew member taking the controls with centred pedals carries on from the same pedal; it eases to 0 on the ground. (set in `trim/fn_trimForceSet.sqf`, `trim/fn_trimForceReset.sqf`, `input/keyboard/fn_inputAutoPedal.sqf`) |
| `bmkhs_flightControlLockOut` | Bool | local (pilot's machine) | Only used with the center-trim mode settings. It is true after a force-trim release while the controls are off centre, and pilot cyclic/pedal input is ignored until they come back within ±0.05. A pack could show a "centre controls" cue from it. (set in `input/fn_inputCenterTrimMode.sqf`, `input/fn_inputWrite.sqf`) |

The control position the rotor actually usesis not stored anywhere. `rotor/fn_rotorControl.sqf` (and `simpleRotor/fn_simpleRotorControl.sqf`) work it out each frame:
  - pitch = `inputFromTrim(cyclicFwdAft, forceTrimPosPitch) + fmcSasPitchOut + fmcAttHoldCycPitchOut + mixPitchOut`, held to the trim ± 1
  - roll = `inputFromTrim(cyclicLeftRight, forceTrimPosRoll) + fmcSasRollOut + fmcAttHoldCycRollOut + mixRollOut`, held to the trim ± 1
  - yaw = `inputFromTrim(pedalLeftRight, forceTrimPosYaw) + fmcSasYawOut + fmcHdgHoldPedalYawOut + mixYawOut`, held to the trim ± 1
  - collective = `collectiveOutput + fmcAltHoldCollOut + mixCollOut`
  
  `inputFromTrim(input, trim)` = `trim + input`, a full 1 either way. With the stick or pedal centred, the result is the trim position. To drive a control position indicator, a pack has to repeat this sum, and it can only do so on the owner/pilot machine. `ctrlVis/fn_ctrlVisUpdate.sqf` is a working example of reading these values.

### Core

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_initialised` | Bool | net | Set true once, by the local machine, in `core/fn_coreInit.sqf`. `controlSet` refuses to act until it is true. |
| `bmkhs_useSystems` | Bool | local (every machine that runs coreConfig) | Config `useSystems > 0`. With false: no component solve, no APU, no spring-back. Seeds read as "running". (`core/fn_coreConfig.sqf`) |

### CBA settings (globals)

Registered in `event/fn_eventPreInit.sqf`. These are missionNamespace globals, not vehicle variables.

| Variable | Type / units | Net | Meaning |
|---|---|---|---|
| `bmkhs_helisimEnvironment` | Number 0..8 (ISA_STD, EUROPE_SUMMER, EUROPE_WINTER, MIDDLE_EAST_SUMMER, MIDDLE_EAST_WINTER, CENTRAL_ASIA_SUMMER, CENTRAL_ASIA_WINTER, ASIA_SUMMER, ASIA_WINTER) | CBA setting, the server's for every client | Environment setting - see *How the air is solved* under Environment. |
| `bmkhs_rotorModel` | Number, 0 = Simple, 1 = BET | CBA setting | Rotor model. BET is listed as INOP; Simple is the default and the one the packs are fitted to. |
| `bmkhs_vrsWarning` | Bool | CBA setting | VRS warning on. |
| `bmkhs_sysDebug` / `bmkhs_fmDebug` / `bmkhs_engDisplay` / `bmkhs_forcesDebug` | Bool | CBA setting | Debug displays on. |
| `bmkhs_flightLog` | Bool | CBA setting | Writes the flight to the RPT at 10 Hz - `BMKHSLOG` lines under a `BMKHSLOG_HDR` header naming the columns (`debug/fn_debugFlightLog.sqf`). `python/dev/flightlog.py` reads them back. `forces` carries every force generator's force and moment that frame - `name:Fx|Fy|Fz|Mx|My|Mz`, model space, N and Nm about the CoM, `;` between generators (rotors by index: `main0`, `tail1`) - and `stabDeg` the stabilator angle; with these the rig is compared against the game force by force. In DCS (Core's DLL) the pack's "Flight Log" bind, under "HeliSim Debug", switches it at each press, off at each start; the rows go to Core's log, the mod's `HeliSim\bmkhs_core.log`, one line each, blank where Core does not keep the value yet (`docs/DLL_PORT_PLAN.md` 3.17). |
| `bmkhs_cyclicCenterTrimMode`, `bmkhs_pedalCenterTrimMode`, `bmkhs_springlessCyclic`, `bmkhs_springlessPedals`, `bmkhs_keyboardStickyPitch/Roll/Yaw`, `bmkhs_autoPedal`, `bmkhs_autoTaxi`, `bmkhs_proportionalCollective` | Bool | CBA setting | Input options. |
| `bmkhs_mouseSense` | Number 0.1..1.0 | CBA setting | Mouse sensitivity. Scales only an axis the Mouse binds have. |
| `bmkhs_testGwtEnabled` / `bmkhs_testGwtLbs` | Bool / String (lb) | global, `fn_eventPreInit` | Fixed test gross weight. Not in the options: set from the debug console. |
| `bmkhs_windDisabled` | Bool | CBA setting | Flight model ignores wind and gusts. |
| `bmkhs_ctrlVisColor` | Number 0..5 | CBA setting | Colour scheme for the control visualiser. |

### Events

Raised through `bmkhs_fnc_utilNotify`. It calls the handler registered for the aircraft's base class, as `[_heli, _event, _data]`. Events are raised only on the machine running the code. For per-frame events in the H-60, that is the owner.

| Event | Payload (`_data`) | Raised when |
|---|---|---|
| `controlMoved` | `[variableName (String, no prefix), newIdx, prevIdx, value (Number), positionClassName (String)]` | A control's index actually changes. Causes: a `controlSet`; a spring-back returning to rest (owner, `useSystems = 1`); or an external write to `bmkhs_<name>On` (owner, `useSystems = 1`). Not raised at init seeding. (`controls/fn_controlPublish.sqf`) |
| `apuStateChanged` | `[]` | `bmkhs_apuOn` differs from its value on the previous frame. Also raised on the first frame after init: the last-state memory starts at true, so if the APU is off then, the event fires. Only with `useSystems = 1`. Read `bmkhs_apuOn` for the state. (`systems/apu/fn_apu.sqf`) |
| `fuelCheckComplete` | `[]` | A running fuel check reaches `bmkhs_checkMinutes`. Raised after `checkDone`/`checkPendingAdvisory` are set, but before the burn rate and time strings are written in the same frame. (`fuel/fn_fuelMgmtUpdate.sqf`) |
| `fdModeChanged` | `[mode (String), engaged (Bool)]` | A flight director mode engages or drops, on the machine that changed it. (`fmc/fn_fmcFdMode.sqf`) |
| `holdModeDisengaged` | `[]` | Altitude hold drops because the collective moved more than `collBand` from its reference (`fmc/fn_fmcAltitudeHold.sqf`). Or altitude hold is toggled off (`fmc/fn_fmcAltitudeHoldEnable.sqf`). Or attitude hold is toggled off (`fmc/fn_fmcAttitudeHoldEnable.sqf`). Or "hold modes off" is used while either hold is active (`fmc/fn_fmcHoldModesDisable.sqf`). Not raised when altitude hold drops because torque reaches `dropAboveTq`. |

### Read functions

| Function | Params | Returns |
|---|---|---|
| `bmkhs_fnc_damageGet` | `[_heli, _role, _index = -1]` | Number 0..1. Damage on member `_index` of a role, or the worst member when -1. Returns 0 for a role nothing claims, or for a missing hitpoint (Arma's -1 is clamped). Works on any machine that has run coreConfig. |
| `bmkhs_fnc_damageCount` | `[_heli, _role]` | Number. How many hitpoints claim the role (`bmkhsRole` / `bmkhsRoleIndex`). 0 if none. If no hitpoint claims `engines`, there is one shared `hitengine` entry per `numEngines`. |
| `bmkhs_fnc_systemCircuit` | `[_heli, _circuit]` | Number. Current value of a circuit, in the config's unit; the highest feeder wins. Returns 0 for `""`, an unknown circuit, or nothing feeding it. Only meaningful on the owner with `useSystems = 1`: values are local and solved only there. `"Nr"` is fed from `bmkhs_rtrRpm`. |
| `bmkhs_fnc_controlAllowed` | `[_heli, _control, _pos]` - variableName or index, position index | Bool: may it move there - the control's and the position's `enabledBy[]` / `inhibitedBy[]`, the check Core itself makes before moving. Records the blocker in `bmkhs_<control>GateWhy`. Off the owner, returns the owner's answer. |
| `bmkhs_fnc_controlSet` (write) | `[_name, _pos, _heli = vehicle player]`. `_pos` is a Number (absolute index) or a String step (`"+1"`, `"-1"`) | Bool, true if the control moved. False if HeliSim is not initialised, the name is unknown, an interlock blocks it, or it is already there. Indices are clamped, or wrap if `wraps = 1`. |
| `bmkhs_fnc_controlCrewAllowed` | `[_heli, _name, _unit = player]` | Bool: the unit's seat is in the control's `crew[]`. True for a control without `crew[]`, false for an unknown name. |
| `bmkhs_fnc_controlCrewSet` (write) | `[_name, _pos, _heli = vehicle player, _unit = player]`, `_pos` as `controlSet` | Bool: false if HeliSim is not initialised or the seat cannot reach it. Where the aircraft is local, `controlSet`'s answer; elsewhere true, sent to the owner as the CBA event `bmkhs_controlSet`. |
| `bmkhs_fnc_utilCrewSeat` | `[_heli, _unit = player]` | String: `"pilot"` for the driver, `"copilot"` for the turret with `isCopilot = 1`, `""` for any other seat. |
| `bmkhs_fnc_inputControlHandle` (write) | `[_name, _pressed, _heli = vehicle player]` | Nothing. Core's discrete flight-control and FMC actions by name - force trim, the hold modes, the flight director's modes and target steps and syncs (`bmkhs_fd<Mode>`, `bmkhs_fd<Target>Up/Dn/Sync`), and the wheels' toggles (`bmkhs_parkingBrake`, `bmkhs_tailWheelLock`). What a keybind calls; a cockpit button calls it by the same name. Runs where called. |
| `bmkhs_fnc_inputAnalogHandler` (write) | `[_name, _value, _heli = vehicle player]` | Nothing. Core's analog actions by name - the flight controls, and the flight director's targets (`bmkhs_fd<Target>Target`, `_value` a fraction 0..1 of the target's range). What an axis calls; a dragged cockpit knob calls it by the same name. Runs where called. |
| `bmkhs_fnc_fmcSetChannel` (write) | `[_heli, _channel, _on]` - `"pitch"`, `"roll"`, `"yaw"`, `"coll"` or `"trim"` | Nothing. Switches an FMC axis channel (`bmkhs_fmc<Axis>On`). |
| `bmkhs_fnc_damageSet` (write) | `[_heli, _role, _damage 0..1, _index = -1]` | Nothing. Sets one member, or all of them when -1. Does nothing for an undeclared role. |
| `bmkhs_fnc_utilNotifyRegister` | `[_baseClass, _handler]` | Nothing. Registers `_handler` (called with `[_heli, _event, _data]`) for aircraft of that kind. Call from the pack's preInit. |
| `bmkhs_fnc_fuelTankVarName` (init helper) | `[_tankConfig, _kind, _index, _seenNames]` | String: the tank's variable prefix, e.g. `"bmkhs_no1Tank"`, or the fallback name. |

### Known gaps

Behaviour a designer will otherwise trip over. Each is a Core item, not a pack one.

- `bmkhs_engOilPsi` is a gauge fraction (Ng × 0.90 × oil health), not psi - the same units as
  `oilPsiLimits[]`.
- `bmkhs_rtrThrust` is networked only by the BET rotor model; with the default Simple model it is on the machine that flies the aircraft.
- Fuel tank masses (`bmkhs_<tank>Mass`, `bmkhs_totFuelMass`) are not networked.
- With `useSystems = 0` a spring-back position is never returned to rest.
- `apuStateChanged` fires once on the first frame after init even if nothing changed.
- `fuelCheckComplete` is raised before the burn rate and time strings are written that frame.
- `holdModeDisengaged` is not raised when altitude hold drops at `dropAboveTq` torque.
- `bmkhs_boostOn`, `bmkhs_checkStartZulu` and `bmkhs_checkElapsedSec` are seeded and never updated.
- Two control names are hard-coded: `apuBtn` (forced off when the APU stops or starves) and
  `apuFireHandle`.
- `bmkhs_prestonActive` is always false - the Preston AI is disabled.
- `bmkhs_fmcTrimOn` is stored but nothing in Core reads it.
- The control position the rotor uses is not published; a pack must rebuild it (Pilot inputs).


### Internal - do not read

Working state, solver bookkeeping, filters and debug. These change without notice.

- `bmkhs_rigidBodyPos`, `bmkhs_rigidBodyVel`, `bmkhs_rigidBodyDir`, `bmkhs_rigidBodyUp`, `bmkhs_rigidBodyAngVel` - Core's rigid body: the state it integrates and writes to the aircraft. The position is the model center (`getPosWorld`): the `getPosASL` point rides on the gear animation. Read `getPosASL`, `velocity`, `bmkhs_angVelModelSpace` instead. `bmkhs_rigidBodyForceImpulse`, `bmkhs_rigidBodyMomentImpulse` - the frame's gathered forces. `bmkhs_rigidBodyContactTime` - when it last touched.

- `bmkhs_engineInitialised` - one-shot init guard.
- `bmkhs_engNp` - raw Np state; use engPctNp.
- `bmkhs_engResidualHeat` - hot-section restart model state.
- `bmkhs_engPrevLever` - edge detect for lever.
- `bmkhs_engLeverSched` - governor fuel schedule working value.
- `bmkhs_engNpRef` - governor Np reference.
- `bmkhs_engLimFuel` - TGT/Ng limiter fuel allowance.
- `bmkhs_engMinFuel` - governor minimum-flow floor.
- `bmkhs_pid_engine` - governor PID objects.
- `bmkhs_engIdleSince` - useSystems=0 idle-to-fly timer.
- `bmkhs_engFirstFrame` - the engine switch not read yet; on at the owner's first frame is placed running.
- `bmkhs_placeEmptyDone` - net; the check for an aircraft spawned in the air with nobody aboard has been made (`core/fn_corePlaceEmpty.sqf`).
- `bmkhs_placeEmptyHeld` - while that aircraft waits for a crew: since when, and the position, attitude and velocity it spawned with.
- `bmkhs_hotStart` - net; the editor's Hot Start mark, or a mission script's. Used once, or taken off with no player aboard.
- `bmkhs_engFailureResult` - useSystems=0 picked engine index.
- `bmkhs_engStarvedSince` - fuel starvation grace timer.
- `bmkhs_engSlipT` - clutch slip clock (systems).
- `bmkhs_engSlipWait` - clutch slip wait timer (systems).
- `bmkhs_engSlipDepth` - clutch slip depth (systems).
- `bmkhs_engTimer_<np|ng|tgt><engIdx>_<band>` - per-band exceedance accumulators.
- `bmkhs_rtrAzimuth` - where each simple rotor's first blade is, for the blade failures.
- `bmkhs_rtrImbalance` - each simple rotor's imbalance force, N, from its separated blades.
- `bmkhs_damageEffectsGone` - parts counted at the last camera jolt.
- `bmkhs_shiftLocked` - stops shift spinning rotor.
- `bmkhs_lastTimePropagated` - when the packed running state was last sent (`core/fn_coreNetSend.sqf`).
- `bmkhs_netState` - the packed running state itself; `bmkhs_netStateApplied` - the last packet unpacked.
- `bmkhs_gtDiagLast<idx>`, `bmkhs_gtDiagSw<idx>` - debug logging only.
- `bmkhs_govDiagLast<idx>` - debug logging only.
- `bmkhs_hotDiagLast_<name>` (missionNamespace) - debug logging only.
- `bmkhs_xmsnDiagLast` - debug logging only.
- `bmkhs_dbgForces` - forces debug readout.
- `bmkhs_rtrMoi` - rotor inertia for transmission.
- `bmkhs_reqEngTorqueInstant` - each simple rotor's torque demand at the engine shaft before its filter, Nm: the trim solve's torque, and what `bmkhs_reqEngTorque` starts at on an aircraft placed running (`simpleRotor/fn_simpleRotorTorque.sqf`, read in `trim/fn_trimForces.sqf`).
- `bmkhs_trimSolving`, `bmkhs_trimSolveForce`, `bmkhs_trimSolveMoment` - a trim solve's run of the flight model: while it is on, `util/fn_utilAddForce.sqf` tallies the force impulse and its moment here instead of applying them (`trim/fn_trimForces.sqf`), and `wing/fn_wing.sqf` has the stabilator where its schedule puts it, not travelling there.
- `bmkhs_numRotors` - BET rotor config mirror (WIP).
- `bmkhs_rotorType`, `bmkhs_rotorDirection`, `bmkhs_rotorNumBlades`, `bmkhs_rotorNumElements`, `bmkhs_rotorMastLength`, `bmkhs_rotorGearRatioArr`, `bmkhs_rotorPivot`, `bmkhs_rotorRotation`, `bmkhs_rotorFlapTimeConst`, `bmkhs_rotorAirfoil`, `bmkhs_rotorBladeCutout`, `bmkhs_rotorBladeLength`, `bmkhs_rotorBladeChordArr`, `bmkhs_rotorBladeTwist`, `bmkhs_rotorBladeMassArr`, `bmkhs_rotorDelta3`, `bmkhs_rotorPitchMin`, `bmkhs_rotorPitchMid`, `bmkhs_rotorPitchMax`, `bmkhs_rotorRollMin`, `bmkhs_rotorRollMid`, `bmkhs_rotorRollMax`, `bmkhs_rotorCollMin`, `bmkhs_rotorCollMid`, `bmkhs_rotorCollMax`, `bmkhs_rotorAnimSource`, `bmkhs_rotorHitPoint` - BET rotor config mirrors (WIP).
- `bmkhs_rotorFlapMoment` - BET per-blade working accumulator.
- `bmkhs_rotorBladeAzimuth` - BET per-blade working state.
- `bmkhs_rotorInducedFlow` - BET inflow filter state.
- `bmkhs_rotorInducedFlowAccum` - BET inflow accumulator (local only).
- `bmkhs_rotorReactionTorque` - BET accumulator; holds power (W).
- `bmkhs_rotorThrustAccum` - BET thrust accumulator.
- `bmkhs_rotorRateDampScalar` - BET tuning constant.
- `bmkhs_betMainLiftTable`, `bmkhs_betTailLiftTable` - BET tuning tables.
- `bmkhs_rotorBeta0`, `bmkhs_rotorA1`, `bmkhs_rotorB1` - BET flap state, degrees.
- `bmkhs_rotorBeta0Target`, `bmkhs_rotorA1Target`, `bmkhs_rotorB1Target` - BET flap filter targets.
- `bmkhs_prevLagInputPitch`, `bmkhs_prevLagOutputPitch`, `bmkhs_prevLagInputRoll`, `bmkhs_prevLagOutputRoll`, `bmkhs_prevLagInputYaw`, `bmkhs_prevLagOutputYaw`, `bmkhs_prevLagInputColl`, `bmkhs_prevLagOutputColl` - actuator lag filter state.
- `bmkhs_sysProducers` / `bmkhs_sysConverters` / `bmkhs_sysStorage` / `bmkhs_sysConsumers` / `bmkhs_sysNamed` / `bmkhs_sysTorqued` - parsed component tables, solver input.
- `bmkhs_sysCircuits` - circuit map; use `bmkhs_fnc_systemCircuit`.
- `bmkhs_sysReaders` / `bmkhs_sysWatchers` / `bmkhs_sysFeeds_of` - dependency graph for the walk.
- `bmkhs_sysFeeds` / `bmkhs_sysFeedIsProducer` - per-feeder circuit contributions.
- `bmkhs_sysProducerFeed_<circuit>` - producer-only total, used by storage.
- `bmkhs_sysWalkCost` / `bmkhs_sysWalkPeak` - solver cost, debug only.
- `bmkhs_sysWatchedLast` - gate values from the previous sweep.
- `bmkhs_systemsInitialised` - one-time seed guard.
- `bmkhs_repairPending` - repair trigger flag.
- `bmkhs_<comp>GateWhy` / `bmkhs_<comp>Why` / `bmkhs_<comp>Tgt` - debug explanation of the solve.
- `bmkhs_<comp>Awake` / `bmkhs_<comp>DmgLast` - solver wake bookkeeping.
- `bmkhs_<comp>Feed_<circuit>` - per-output contribution, debug.
- `bmkhs_<store>Charge` - raw 0..1 charge; read the published value instead.
- `bmkhs_<store>Drawn` - start-draw latch, solver internal.
- `bmkhs_tqTimer_<role><i>_<tier>` - per-tier over-torque clocks.
- `bmkhs_engClutchSlip` / `bmkhs_engSlipT` / `bmkhs_engSlipWait` / `bmkhs_engSlipDepth` - clutch-slip torque jitter state.
- `bmkhs_apuOnLast` - last APU state, for change detection.
- `bmkhs_<control>Held` / `bmkhs_<control>Awake` - spring-back hold bookkeeping.
- `bmkhs_<control>GateWhy` - interlock debug text.
- `bmkhs_<control>Allowed` - per-position interlock result, published by the owner; ask `bmkhs_fnc_controlAllowed` instead.
- `bmkhs_ctrlList` / `bmkhs_ctrlIndex` - parsed control tables.
- `bmkhs_fuelTanks` / `bmkhs_auxTanks` - parsed tank tables.
- `bmkhs_fuelMains` / `bmkhs_fuelTransfers` - role-to-index lookups.
- `bmkhs_xferDestinations` / `bmkhs_xferFlowVars` / `bmkhs_fuelFlowVars` / `bmkhs_crossfeedSources` - parsed fuel config.
- `bmkhs_boostOn` - seeded, never read or written.
- `bmkhs_checkStartZulu` / `bmkhs_checkElapsedSec` - seeded, never updated by Core.
- `bmkhs_damagePoints` - role map; use damageGet/damageCount.
- `bmkhs_previousTime` - frame timing state.
- `bmkhs_frameCost` - the flight log's frame-cost tally since its last row: frames, the seconds each part of Core took in the order it runs, and the real and game time it started. Nil while the log is off (`core/fn_coreUpdate.sqf`, `debug/fn_debugFlightLog.sqf`).
- `bmkhs_packCost` - the pack's own work since the last row, seconds by name, added with `bmkhs_fnc_debugPackCostAdd`. Nil while the log is off.
- `bmkhs_keyboardCollective` / `bmkhs_keyboardCollectivePrevious` / `bmkhs_lastFrameGetIn` (global) - input path flags.
- `bmkhs_pitchScheme` / `bmkhs_rollScheme` / `bmkhs_pedalScheme` (global) - the control scheme last used on each axis. Pitch and roll: `"kb"`, `"hotasGamepad"` or `"mouse"`, set by whichever of the Keyboard / HOTAS/Gamepad / Mouse binds last fired on it, `"kb"` at get-in. The pedal's schemes are its own: `"kbGamepad"`, `"hotas"` or `"mouse"`, from the Keyboard/Gamepad / HOTAS / Mouse pedal binds, `"kbGamepad"` at get-in - a gamepad's pedal is a button, pressed or not, so it binds with the keys, where its stick is an axis and binds with the HOTAS. The axis reads that scheme's raw values only.
- `bmkhs_aero_beta_g_prev` - low-pass filter state (broadcast anyway).
- `bmkhs_deltaTime` - the time Core is working, s: the frame, capped 0.1 s, or the step of a long frame.
- `bmkhs_frameSteps`, `bmkhs_stepStart` (s into the frame): a long frame is worked in steps (`core/fn_coreUpdate.sqf`), so the controls
  correct the aircraft along the way and not once at the end of it. Worked whole at 10 fps, the rate command's roll damping took off about
  twice the roll there was, each frame, and ran the cyclic from stop to stop with no key pressed (UH-60, 2026-12-27 11:35 log).
  - Only while Core's rigid body moves the aircraft (`useCoreRigidBody`). Otherwise Arma's physics moves it once a frame, and it is one step.
  - A frame to 0.04 s is one step, the same as before. A longer one is split evenly into steps of 0.04 s or less: three at most.
  - A frame counts for 0.1 s at most, as Arma's own clock does: under 10 fps the game and the aircraft are in slow motion together.
  - On each step: the state, the trim, the FMC, the input, the engines, the drivetrain, the rotors, the airframe, the wheels and the rigid body.
    Once a frame, for all of it: the environment, fuel, mass and systems.
  - Arma gives the attitude Core wrote back in the same frame, and the position only on the next (UH-60, 2026-12-27 11:45 log). The rigid body and
    the wheels go by Core's own position; the height above the ground is the frame's start for all its steps.
  - Core's DLL works its steps from its own position and attitude, and does not need Arma's. In DCS a frame is one step: DCS moves the aircraft.
  - `bmkhs_stepStale`: the attitude was not given back. It says so in the RPT, and frames are one step again.
  - The flight log's `steps` and `stepMs`.
- `bmkhs_envWeatherT` (global) - when the environment's weather was last solved (`environment/fn_environment.sqf`). It and the two below are one for every aircraft the machine flies, declared in `event/fn_eventPreInit.sqf`.
- `bmkhs_envBaseAlt` / `bmkhs_envBaseFat` / `bmkhs_envSwing` / `bmkhs_envDewPoint` / `bmkhs_envAvgWind` (global) - the environment setting's own numbers (`environment/fn_environmentWeather.sqf`).
- `bmkhs_envCycle` / `bmkhs_envIsDay` / `bmkhs_envShare` / `bmkhs_envLayerSec` / `bmkhs_envCloudDay` / `bmkhs_envCloudNight` (global) - where the day is in its cycle, and what the overcast makes of it.
- `bmkhs_envRain` / `bmkhs_envRainRate` / `bmkhs_envRainT` (global) - the rain: how far it has taken the air to saturation (0..1), its rate (mm/h), and the mission time it was last stepped (-1 until the first solve)
- `bmkhs_envAgl` - height above the ground, eased, for the air near it.
- `bmkhs_windSteady` - the mission's wind, eased; `bmkhs_windSpeed` and `bmkhs_velWindWorldSpace` are read from it.
- `bmkhs_gustState` - the gust filters' state: m/s along the wind, across it and vertical.
- `bmkhs_velWorldSpaceNoWind_prev` - previous-frame value for differencing.
- `bmkhs_velX_prev` - previous-frame value for differencing.
- `bmkhs_velY_prev` - previous-frame value for differencing.
- `bmkhs_velZ_prev` - previous-frame value for differencing.
- `bmkhs_emptyMom` - raw config moment, frame-specific.
- `bmkhs_emptyMassVariants` - cached config table.
- `bmkhs_comCorrection` - config centre-of-mass offset.
- `bmkhs_seats` - cached config table.
- `bmkhs_stations` - cached config table.
- `bmkhs_stores` - cached config table.
- `bmkhs_magazines` - cached config table.
- `bmkhs_equipment` - cached config table.
- `bmkhs_airfoils` - cached airfoil lift/drag tables.
- `bmkhs_wings` - cached wing geometry hashmaps.
- `bmkhs_numWings` - count of cached wings.
- `bmkhs_fuselagePanels` - cached fuselage panel geometry.
- `bmkhs_fmc`: the declared FMC features, their settings and PID state - the position hold's integrator among it, in `AttitudeHold`'s `posPitch` / `posRoll` PIDs.
- `bmkhs_pid_rateCommandPitch`, `bmkhs_pid_rateCommandRoll`, `bmkhs_pid_rateCommandYaw`: rate command PIDs, from the pack's `pidRateCommandPitch[]` / `pidRateCommandRoll[]` / `pidRateCommandYaw[]` {kp, ki, kd, limit}, control per deg/s of rate error - the pack's because they are sized to the aircraft's control authority. A missing row is a config error and the rate command does nothing on that axis.
- `bmkhs_rateCommandPitchRateTap`, `bmkhs_rateCommandPitchRateHold`, and Roll's and Yaw's: the rates a key's tap and its hold ask for, deg/s: the main rotor's `pitchRate` and `rollRate` and the tail's `yawRate`, and `RATECMD_TAP_SHARE` of them. The held rate is also full mouse travel's and the most the attitude hold asks. A missing row is a config error and both are 0: the keys and mouse do nothing on that axis.
- `bmkhs_autoPedalTaxiRate`: the rate a held pedal asks for on the wheels, deg/s, from the pack's `autoPedalTaxiRate`. Wheels declared without it is a config error and the pedal does not turn the aircraft there.
- `bmkhs_autoPedalCollective`, `bmkhs_autoPedalFeed`: the pack's `autoPedalCollective[]`, {pedal per unit of collective in the hover, the forward speed it has faded out by, m/s here and kt in the pack}; and the pedal it gives now, -1..1 + right, nil until the feet have the pedals. Off the wheels, what it moved by each frame moves `bmkhs_autoPedalTrim` and the running loop's integral. Skids without the row is a config error: the foot does not move with the collective, and stays at neutral until the skids are off the ground.
- `bmkhs_autoPedalKeyTime`, `bmkhs_autoPedalTapDeg`: seconds the pedal has been held, 0 released; degrees tapped in the hover and not yet in the heading held, + right. A key down no longer than `AUTOPEDAL_TAP_TIME` in the hover moves the heading by `AUTOPEDAL_TAP_DEG` and leaves the foot to the hold. The mouse has no tap.
- `bmkhs_rateCommandPitchRate`, `bmkhs_rateCommandRollRate`: the rate being asked for, deg/s in the cyclic's sense (+ nose down, + roll left). A held key asks the tap rate for the first `RATECMD_TAP_TIME` seconds and the held rate after; the mouse has no tap and asks its travel times the held rate; travel under `RATECMD_DEADBAND` is released. Released, it is `RATECMD_HOLD_GAIN` times the error from the held attitude. The cyclic is driven from the difference between this and the measured body rate.
- `bmkhs_rateCommandYawRate`, `bmkhs_rateCommandYawOn`, `bmkhs_rateCommandYawHeld`: the pedal's rate command, inside auto pedal. A held pedal asks a rate of yaw, deg/s + right - the tap rate then the held one on a key, travel times the held rate on the mouse. The rate command takes a share and a rest: the key asks that share of its own rate and the rest of the rate the caller gives. On the wheels the pedal's share is 0 and its rest the key or travel times `bmkhs_autoPedalTaxiRate`, so a tap counts for nothing; in `bmkhs_autoPedalClimb` the share is the rolling takeoff's, as the forward key's - and the foot strokes to the pedal that gives it, from the difference between it and the measured yaw rate. On while a pedal is held. In the hover the rate asked builds at `RATECMD_EASE_YAW` as the pedal is taken (`bmkhs_fnc_inputRateCommand`'s `_ease`), from nothing, or for a key held past a tap from what it would have built to since the press (`_start`), and the foot follows it; released, the foot comes off at its pace. On the wheels its loop runs, as the wheels turn the aircraft, without its integral (`bmkhs_fnc_pidRun`'s `_integrate` false): nothing damps the yaw there, so what it gathered getting up to the rate would carry the turn past it, and the turn settles a little under the rate asked; the cyclic's, and the yaw's on skids, are held reset on the ground. `bmkhs_rateCommandYawSettled`: seconds settled with the pedal released, toward the yaw trim capture.
- `bmkhs_rateCommandPitchRef`, `bmkhs_rateCommandRollRef`: the pitch and bank held, deg - set on release to the attitude plus `RATECMD_COAST` seconds of the rate at that moment.
- `bmkhs_rateCommandPitchSettled`, `bmkhs_rateCommandRollSettled`: seconds settled with the control released, toward the trim capture.
- `bmkhs_rateCommandPitchHeld`, `bmkhs_rateCommandRollHeld`: seconds the key has been down. `bmkhs_rateCommandPitchOn`, `bmkhs_rateCommandRollOn`: the rate command has the axis - the mouse has it, or the keyboard has it with its sticky setting off. On the wheels pitch is not the rate command's but auto taxi's, keyboard or mouse. It takes pitch afresh at lift-off - from the forward key's `takeoff` hold, with that hold's loop as it stands, so the cyclic carries on.
- `bmkhs_rateCommandPitchRest`, `bmkhs_rateCommandRollRest`: the rate command is resting on that axis - the FMC has it. The FMC has a cyclic axis while the attitude hold is active (an always-on one off the ground) or a flight director mode flies it - IAS or HVR in pitch; HDG, NAV or HVR in roll - with force trim on. A cyclic key or the mouse in use is the pilot holding force trim (`bmkhs_fnc_trimForceHold`): the holds and the director stand aside and the rate command flies both axes. Released, and settled on both for `RATECMD_TRIM_TIME`, the rate command lets go of it (`bmkhs_fnc_trimForceRelease`), so the holds take what was left as their references and the director goes back to its targets; resting, the pilot's cyclic sits on its trim and `bmkhs_rateCommand<Axis>Ref` follows the aircraft.
- `bmkhs_pid_autoTaxi`: auto taxi's PID, from the pack's `pidAutoTaxi[]` {kp, ki, kd, limit}, cyclic per kt of taxi speed error (Core runs it per m/s). Wheels declared without the row is a config error and auto taxi does nothing.
- `bmkhs_autoTaxiRegime`: auto taxi (`bmkhs_fnc_inputAutoTaxi`, setting `bmkhs_autoTaxi`), the keyboard's and the mouse's pitch on the wheels - off / taxi / takeoff / climb. It has pitch while the mouse does, or the keyboard with sticky pitch off, on the wheels, and for a key held from the wheels until it is released - except the forward key through lift-off in `takeoff`, which is a rolling takeoff and becomes `climb`. In `climb` the rate command has the cyclic and the forward key asks a blend: its own rate times (height / `AUTOTAXI_BLEND_FT`) squared, and the rest the hold on the pitch floor. It lasts through releases and new presses until `AUTOTAXI_BLEND_FT` of radar altitude or touchdown; released, the rate command holds the attitude as anywhere. A takeoff with no forward key held at lift-off has no `climb`. `taxi` under `AUTOTAXI_TQ_TAKEOFF` of the highest engine torque (back to it under `AUTOTAXI_TQ_TAXI`): the forward key holds `AUTOTAXI_SPD` forward, the back key the same backward, neither brings the aircraft to a stop, with at most `AUTOTAXI_CYCLIC_MAX` of cyclic; parking brake set (`Wheels` `brakeControl`), the cyclic is neutral. `takeoff`: no key, cyclic neutral; the forward key holds the pitch floor (`bmkhs_autoTaxiPitchFloor`) on the pitch rate command's loop (`bmkhs_pid_rateCommandPitch`) at `RATECMD_HOLD_GAIN`. On all its wheels the loop runs without its integral (`bmkhs_fnc_pidRun`'s `_integrate` false), so it cannot force the nose down against the gear: the nose comes down only as the collective takes the weight off, and the aircraft stays on its wheels until the rotor lifts the tail. With a wheel off the ground - the tail up, the aircraft free to pitch on its mains - the integral runs and gives the aircraft the trim it needs to reach the floor, which a proportional hold alone stops short of (the AH-64D needs about 0.15 forward cyclic there, 2.5 deg short at its gain); a wheel back on the ground clears it. The back key is aft cyclic. Aft cyclic is never more than the squat strut's compression as a fraction of its sag.
- `bmkhs_autoTaxiSpd`, `bmkhs_autoTaxiOut`: the taxi speed held, m/s + forward, and auto taxi's cyclic, eased over `AUTOTAXI_HAND_TIME` - except the forward key's `takeoff` hold, whose loop moves it directly: an ease inside the loop is a lag that undoes its damping, and with the integral running it held the nose swinging 3 deg either side of the floor on the mains. It goes out as the primary cyclic.
- `bmkhs_autoTaxiPitchFloor`: the pack's `autoTaxiPitchFloor`, the pitch the forward key holds in `takeoff` and `climb`, deg.
- `bmkhs_pid_autoTaxiRoll`, `bmkhs_autoTaxiRollOut`: auto taxi's roll. Rolling on the wheels (`AUTOPEDAL_TAXI_SPD` and up) with the roll rate command on - keyboard or mouse - and its key or travel at rest, a PID holds the roll rate at zero - cyclic into a turn as the aircraft leans out of it, off again as it stands up - and its output, + left, is added to the roll cyclic. Otherwise it is reset and eased out over `AUTOTAXI_HAND_TIME`. Gains are the pack's `pidAutoTaxiRoll[]` {kp, ki, kd, limit}, cyclic per deg/s of roll rate, the limit the most cyclic the lean can call for. Wheels declared without the row is a config error and the roll is not held. A roll key or mouse travel on the wheels is the rate command's, as before.
- `bmkhs_pid_autoPedalHdg`, `bmkhs_pid_autoPedalNtt`, `bmkhs_pid_autoPedalAero`: auto-pedal PID state. The forward-flight row `pidAutoPedalAero[]` {kp, ki, kd, limit} is pedal per g of the ball for kp and ki; its kd is pedal per g/s of the ball's rate under Arma's physics and, with `useCoreRigidBody`, pedal per deg/s of yaw rate, damping the nose as the heading rows' kd does - resize it when turning the rigid body on.
- `bmkhs_mixes`: parsed `ControlMixing` table.
- `bmkhs_autoPedalHdg`: auto-pedal heading setpoint (networked).
- `bmkhs_autoPedalRegime`: auto-pedal regime, taxi / hdg / ntt / aero. `taxi` is in and out on the squat switch (`bmkhs_fnc_stateOnGround`, aircraft with wheels only) and runs the air's loops: under `AUTOPEDAL_NTT_SPD` forward the feet hold the heading as `hdg` does, on `bmkhs_pid_autoPedalHdg` - released, the foot eases to the pedal that stops the yaw and the heading is captured where the turn stops: the foot on that pedal and the yaw under `AUTOPEDAL_HDG_SETTLE_DPS`, or `AUTOPEDAL_TAXI_STOP_TIME` after the release if it has not stopped (the hover takes either of the first two) - with no deadband, against the torque as the collective comes up; above it, on a takeoff or landing roll, the nose is held on the direction of travel on `bmkhs_pid_autoPedalNtt`. The heading is held at every speed on the wheels, stopped included. A held pedal asks one steady rate of yaw, `bmkhs_autoPedalTaxiRate`, with no tap, whatever the collective. Held through lift-off it is a rolling takeoff, as the forward key's in `bmkhs_autoTaxiRegime`: the same share, (height / `AUTOTAXI_BLEND_FT`) squared, of the air's rate, and the rest the taxi rate. At touchdown a held pedal is the taxi rate at the squat switch, the foot's pace smoothing it as the hand does the pitch. By the squat strut's compression, from the value at static load to the air's as the wheel lifts, the foot - the loops' error, the release's ease and its pace - works `AUTOPEDAL_TAXI_FOOT_GAIN` times harder. On its wheels the UH-60's pedal turns it 37 deg/s2 per unit, 107 in the hover, and a castoring tail wheel leaves it no yaw damping (2026-12-11 flight logs): the foot supplies what the airframe does in the air, so the same rows stop a released turn as briskly as in the hover.
- `bmkhs_autoPedalPos`: the auto-pedal foot, where it has the pedal; it goes out as the primary pedal, over the yaw trim. Auto pedal is ignored while the pedal scheme is `"hotas"` (`bmkhs_pedalScheme`) - input, pedal trim, the FMC's heading hold and the log's `apOn` all read it as off - and while it is not flying, the foot follows the pedal, so it takes over from where the pedal is. The foot moves at a pilot's pace - `AUTOPEDAL_FOOT_RATE_PER` times the pedal still to go, between `AUTOPEDAL_FOOT_RATE_MIN` and `AUTOPEDAL_FOOT_RATE_MAX` per second, times `AUTOPEDAL_TAXI_FOOT_GAIN` on the wheels - toward the pedal the yaw rate command asks for while a pedal is held and the loop's pedal once released. The foot is the pedal.
- `bmkhs_autoPedalTrim`, `bmkhs_autoPedalHdgSet`, `bmkhs_autoPedalEaseTime`: the pedal that holds the heading; heading captured; seconds since the pedal was released, until it is. The trim is the foot's: in the air settled with the pedal released, as the yaw force trim; off the pedals above the hover gate; on the wheels as a press starts. On skids it is the collective's pedal, in the air it moves with that pedal, and while the feet are not flying it follows the pedal, with no heading captured. A press in the air leaves it. Turns are made from it, the release eases toward it, and in the hover the heading hold starts on it - its integral on the trim, its derivative on the yaw rate at the capture.
- `bmkhs_autoPedalRawPrev`, `bmkhs_autoPedalSprung`: pilot's raw pedal last frame; analog spring-back seen as a release.
- `bmkhs_autoPedalClimb`: a pedal held through lift-off, the pedal's rolling takeoff. Set leaving the wheels with a pedal held; like the forward key's `climb` it lasts through releases and new presses until `AUTOTAXI_BLEND_FT` of radar altitude or the wheels. A lift-off with no pedal held has none.
- `bmkhs_cyclicPitchValue`, `bmkhs_cyclicRollValue`, `bmkhs_pedalYawValue`: sticky-keyboard accumulators.
- `bmkhs_prevCyclicPitchValue`, `bmkhs_prevCyclicRollValue`, `bmkhs_prevPedalYawValue`: sticky-keyboard shadow values.
- `bmkhs_kbStickyInterupt`: sticky interrupt key held.
- `bmkhs_kbHeliCollectiveRaiseOut`, `bmkhs_kbHeliCollectiveLowerOut`: raw keyboard collective key state.
- `bmkhs_collectivePickup`: the collective held where it is until the pilot's lever meets it - while a flight director vertical mode drives it, or placed running in trim (`input/fn_inputWrite.sqf`, `trim/fn_trimSeedRunning.sqf`).
- `bmkhs_inputCollectiveKey`: the collective key held, 1 up, -1 down, 0 neither or not playing (`input/fn_inputRead.sqf`).
- `bmkhs_propCollState`: the keyboard's proportional collective (`bmkhs_fnc_inputProportionalCollective`, setting `bmkhs_proportionalCollective`, on by default). It has the lever while the keyboard has the collective. No pack setting: its loop works in vertical acceleration, over what the main rotors' `liftCoefTable[]` gives for the lever at the present weight, speed, rpm and air.
  - `climb`, `descend`: a key held in the air, 500 fpm up or down. Up never takes the lever below where it was when the key went down, and down never above it, so down held in a faster descent leaves the lever alone.
  - `level`: released, the climb eased to nothing. Over 40 kt it gives up after 5 s and leaves the lever.
  - `hold`: level under 35 kt ground speed, the height above the ground where the climb stopped is held, to 40 kt.
  - `cruise`: level and faster, the lever stays. A bank adds the lift it costs, up to a standard rate turn's bank for the airspeed, and rolling out takes it back off.
  - `ground`: the keys move the lever a quarter of its travel a second, and no height is held.
  - `lowering`, `direct`: in the air with no engine on and at FLY, the lever goes to the bottom in about a second, keys or not; there, the keys move it.
  - `standby`: the altitude hold has the collective, until a collective key. A flight director vertical mode has it the same way, state `off`.
  - Limits: the first tier of `tqLimits[]`, `tgtLimits[]` (the `Se` sets single engine) and `ngLimits[]`, on every engine driving the rotor. Inside a band of one the lever rises slower, it stops on it, and it comes down over it, key or not. An aircraft too heavy to hover inside them does not lift off.
- `bmkhs_propCollCmd` (m/s), `bmkhs_propCollRoom` (1 clear of the limits, 0 on one, under 0 over it): the climb it asks for, and its room. The flight log's `pcState`, `pcFpm` and `pcRoom`.
- `bmkhs_inputPitch`, `bmkhs_inputRoll`, `bmkhs_inputPedal`, `bmkhs_inputCollective`, `bmkhs_inputCollectiveMoved`: what the player is asking for, after scheme, sticky keys, mouse sensitivity and the not-playing gates; the collective and whether the player moved it this frame. Written by `input/fn_inputRead.sqf`, read only by `input/fn_inputWrite.sqf`, and sent to the DLL by `dll/fn_dllState.sqf`. `bmkhs_inputPedalBind` is the pedal before mouse sensitivity, read by `input/keyboard/fn_inputAutoPedal.sqf` for the press and release.
- `bmkhs_fltCtrlPitchOut`, `bmkhs_fltCtrlRollOut`, `bmkhs_fltCtrlYawOut`, `bmkhs_fltCtrlCollOut`: what the rotors get - control position and trim, SAS, the holds and mixing, summed in `input/fn_inputWrite.sqf` and read by the rotor control functions. They hold while the controls are frozen; yaw also holds when the tail rotor is unpowered or undriven.
- `bmkhs_<scheme><Bind>Out`: each bind's raw value, 0..1, pre-processing. Cyclic: scheme `kb` / `hotasGamepad` / `mouse`, bind `PitchForward`, `PitchBackward`, `RollLeft`, `RollRight` (e.g. `bmkhs_hotasGamepadPitchForwardOut`). Pedal: scheme `kbGamepad` / `hotas` / `mouse`, bind `PedalLeft`, `PedalRight` (e.g. `bmkhs_kbGamepadPedalLeftOut`). The bind is `bmkhs_<scheme><Bind>`.
- `bmkhs_heliCollectiveRaiseOut`, `bmkhs_heliCollectiveLowerOut`: raw axis halves, pre-processing.
- `bmkhs_<scheme><Axis>Rest`: where a stick, pedal, lever or mouse rested, -1..1, when another scheme last took its axis (`hotasGamepadPitch`, `hotasPedal`, `mouseRoll`, `hotasCollective`...). It takes the axis once it is `INPUT_TAKE_TRAVEL` from there (`fn_inputScheme`); a key takes it at once.
- `bmkhs_pid_prestonPitch`, `bmkhs_pid_prestonRoll`, `bmkhs_pid_prestonHoverX`, `bmkhs_pid_prestonHoverY`, `bmkhs_pid_prestonVelX`, `bmkhs_pid_prestonVelY`: Preston PIDs, AI disabled.
- `bmkhs_prestonPitchActive`, `bmkhs_prestonRollActive`: Preston internals, AI disabled.
- `bmkhs_prestonPitchTarget`, `bmkhs_prestonRollTarget`, `bmkhs_prestonVelCmdFwd`: Preston setpoints, AI disabled.
- `bmkhs_prestonPosWgt`, `bmkhs_prestonVelWgt`, `bmkhs_prestonAttWgt`: Preston regime weights, AI disabled.
- `bmkhs_prestonPrevPitch`, `bmkhs_prestonPrevRoll`, `bmkhs_prestonBreakout`: Preston filter state, AI disabled.
- `bmkhs_prestonHoverDatum`, `bmkhs_prestonHoverIntX`, `bmkhs_prestonHoverIntY`: Preston hover integrator, AI disabled.
- `bmkhs_prestonLearnedIntX`, `bmkhs_prestonLearnedIntY`: Preston learned trim, AI disabled.
- `bmkhs_dbgHovIntP`, `bmkhs_dbgHovIntR`, `bmkhs_dbgHovOutP`, `bmkhs_dbgHovOutR`: Preston debug readouts, never updated.
- `bmkhs_dbgHovSetX`, `bmkhs_dbgHovSetY`, `bmkhs_dbgHovVelX`, `bmkhs_dbgHovVelY`: Preston debug readouts, never updated.
- `bmkhs_dbgForces`: per-frame debug overlay scratch list.
- `bmkhs_ctrlvis`, `bmkhs_ctrlVisCircleW`, `bmkhs_ctrlVisColors`: uiNamespace overlay handle/cache.
- `bmkhs_engdisplay`: uiNamespace overlay display handle.
- `bmkhs_fmdebug`: uiNamespace overlay display handle.
