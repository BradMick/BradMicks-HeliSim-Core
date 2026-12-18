# Dynamic flapping and feathering

**Status: SET ASIDE 2026-12-17, branch `dynamic-flapping` (both repositories). In the rig and Core's SQF, not the DLL. Flown on the
OH-6A four times on 2026-12-17; the last two on the airfoil main rotor below. The user went back to the released Core 1.6.2 /
OH-6A 0.1.2 (`release/1.6.2`, `release/0.1.2`). What is open: "Where it was left", at the end.**

## Where it comes from

Core had this rotor on 2026-12-03 (`aa7ff41`). `e45c04f` took it out the next day, in the same commit that brought Core's rigid
body in, so it was never tried on the rigid body. The rig now has the rotor of `aa7ff41`, with what the rigid body needs added.

## How it works

| | Core's main rotor now | With flapping blades |
|---|---|---|
| Cone | Collective x `coneAngle` | The blades' lift against their spin pull |
| Disc tilt | Stick between `pitchFlap*` / `rollFlap*`, plus a flap back formula | Where each blade's lift meets its spin pull |
| Cyclic | Lift added on the side that should rise, by airspeed | Blade pitch in degrees, a quarter turn before the side that should rise |
| Downwash | One number | Heavier at the back of the disc (Padfield eq 3.143-3.145) |
| Blade lift | The same on all four, plus each one's inflow | Each blade's own airspeed and angle to the air |

- The four positions stay fixed about the mast, scaled by `numBlades`. What moves is the disc: a cone, a tilt toward the tail and a
  tilt toward the advancing side, solved every frame from the last frame's.
- The lift table still sets the average lift. The flapping only shares it between the four positions.
- One degree of blade angle is 0.1 of lift coefficient (`BLADE_LIFT_SLOPE`). The blades do not stall.
- A tail rotor does not flap.

## What was added to it

- **The aircraft's turning.** The hub and each blade meet the air at their own points. `aa7ff41` gave every blade the aircraft's velocity.
- **The torque about the mast.** Blade drag acts in the mast's plane, not the tilted disc's, as Core has had it since `e45c04f`.
- **`reacTqScalar` and `sideForceCorrection[]`**, which Core reads now.
- **The blades resist being turned.** A spinning blade carried round by the aircraft pushes back a quarter turn on (NASA TM-78575 p. 4, eq 1,
  https://ntrs.nasa.gov/api/citations/19790015806/downloads/19790015806.pdf). This is most of the rotor's pitch and roll damping.
- **The damping follows the lift**, as Core has had it since 2026-12-15 (`_dampScalar`). In a descent Core multiplies the rotor's lift. The air
  the aircraft's turning sends along each blade's lift is multiplied by the same number, never under 1. So is the turning of the spinning
  blade, which Core's rotor does not have. Without it full aft stick reached Core's 240 deg/s limit from 90 kt up in the rig.
- **What the upflow adds to the lift is the same on all four positions**, as Core's rotor has it. The rest goes by each blade's airspeed.
  Shared by airspeed too, it tilted the disc further back as the nose came up, and from 100 kt up the pitch rate rose steeply near full aft stick in the rig.
- **The disc lags the mast.** In flight it moves from the last frame's disc, and the balance is taken at the end of the frame, so a long
  frame cannot overshoot. In a trim it has settled, and the trims are the same as without these two.
- **What reaches the hub is each blade's pull at its hinge.** The share of its lift that turns the blade itself does not. With the aircraft
  steady this is the same as `aa7ff41`, which put all the lift at the blade.

## What it leaves out

- The disc's fast wobble, about twice a turn: a game frame is too long to carry it.
- The aircraft's pitch and roll acceleration acting on the blades, which eq 1 has.

## The config it needs, main rotor

- `hingeOffsetRatio` - flap hinge to mast, over the blade radius.
- `bladeMass` - taken as an even bar outboard of the hinge.
- `lonCyclicMin` / `Mid` / `Max` and `latCyclicMin` / `Mid` / `Max` - blade pitch in deg at the stick's stops and center, + forward and
  + left. One travel for every airspeed, so `ratefit.py` has no table to fit.

Not read by the rig's main rotor: `pitchLiftCoefTable`, `rollLiftCoefTable`, `coneAngle`, `pitchFlap*`, `rollFlap*`. The OH-6A
declares none of them on this branch.

## In Core's SQF, on this branch

Since 2026-12-17 `fn_simpleRotor.sqf` is this rotor, line for line with the rig's `simple_rotor`, with Core's failed blades, ground
effect and debug drawing kept. Flown on the OH-6A 2026-12-17 about 17:00, no table refitted: `fits/oh6a.txt`, "AFTER THE FLIGHT" 37.

- `fn_simpleRotorVariables.sqf` reads `hingeOffsetRatio`, `lonCyclic*` and `latCyclic*`, and no longer `pitchFlap*`, `rollFlap*`,
  `coneAngle`, the two cyclic tables or `tandemYawLiftCoef`. A main rotor without the new ones logs a config error and has no cyclic.
- The disc's flap is kept on the rotor (`flapAngles`). Its first frame, and every run of a trim solve, is settled with no lag; a trim
  solve leaves it as it found it.
- The blade's pull at its hinge goes in as a couple at the hub: two equal and opposite forces through `bmkhs_fnc_utilAddForce`.
- `fn_simpleRotorGetLiftCoefDelta.sqf` is gone: the cyclic is blade pitch.
- `cyclicFade[]` is still loaded and nothing applies it, as in the rig.
- **Every other pack has no cyclic on this branch** until it declares the new rows. The DLL (DCS) is the released rotor.

## Beside the rotor: a surface's own moment

A fuselage set is one force at the center of its area, so the lift along its length cannot turn the aircraft. With the rotor no longer
holding the nose as stiffly, that missing moment shows. On this branch a `coefTable[]` row of any surface may carry a fourth number, CM,
the moment coefficient:

    moment = CM x half the air's density x airspeed squared x the set's area x the set's length along its chord

about the chord crossed with the set's up: nose up on the fuselage top. A row of three numbers is as before. The rig reads it
(`airframe.py`, `aero_surface_add_force`) and, on this branch, Core's SQF (`fn_aeroSurfaceAddForce.sqf`, as a couple; the set's
length comes from `fn_aeroSurfaceGroup.sqf`). The DLL takes the first three numbers. The OH-6A's fuselage top has it, from
NASA TN D-1363 fig 15(c): `fits/oh6a.txt`, "AFTER THE FLIGHT" 35, with what it did to the trims. Flown 2026-12-17 (37).

## The airfoil main rotor, 2026-12-17 evening

The user: work out the downwash properly and use a real airfoil, with the lift kept at the same four points at 75% radius, no blade
elements. Vortex ring state and autorotation are to come out of the physics. A main rotor's lift and drag tables, `autoTorque` and
the descent's lift factor are gone from it. Tail rotors and propellers keep the table path. Record: `fits/oh6a.txt` 41 and 42.

- **Blade pitch.** The collective sets it linearly from `collectivePitchMin` to `collectivePitchMax`, deg at 75% radius; the cyclic adds
  `lonCyclic*` / `latCyclic*` at each position.
- **Airfoil.** Angle of attack is the blade pitch less the airflow angle, atan2(up through the blade, along it), read through the pack's
  `airfoil` (`bmkhs_fnc_airfoilGet`). The OH-6A takes NACA 0012, the user's choice; the real blade is NACA 0015 (AD0855043 App III).
- **Area.** Each position stands for its share of the blades: chord x 0.5926 R (`BLADE_SPAN_75`, rotor.hpp), whose lift at 75% radius
  is the whole blade's: (1/3) / 0.75 squared. `numBlades` / 4 scales it, so any blade count works.
- **Downwash.** Momentum theory on the blades' thrust, solved within the frame on last frame's disc (relaxation 0.5, up to 40 passes,
  from the last frame's value). Forward flight and climb, Padfield eq 3.139. Straight down, Young's line (eq 3.133-3.134) and the
  windmill brake state past it (eq 3.131). The two are blended by in-plane speed over one hover downwash: THAT BLEND IS NOT SOURCED.
  Heavier at the back of the disc by the wake angle (eq 3.143-3.145), as before.
- **Torque**, as flown at 21:11. Each blade's drag along its own airflow, blade by blade, plus the whole disc's induced torque: thrust
  before ground effect x (downwash + the hub's speed along the flapped disc's normal) / rotor speed. Air up through the disc past the
  downwash drives the rotor. The first try, at 20:47, was each blade's drag plus its lift tilted back by its airflow (L sin phi); the
  airframe's rates and the flap rate at each blade reached the engine through it.
- **What it does not do.** Young's line gives no lift loss in vortex ring state; Padfield p122 says the loss of control power there
  needs "recourse to empiricism". The user's flown model of it: onset at 4,800 fpm straight down, then about 8,900 fpm; the band 23
  to 125% of the hover downwash (Prouty, Helicopter Performance, Stability and Control; NOT OPENED).

## Where it was left

The user, after the 21:11 flight: more stable than the 20:47 build; the torque still swings with cyclic; the large drops in torque
have to go; forward pitch authority is still short. The torque was not as agreed: option (a) as first written takes the profile
drag at the collective pitch for the whole disc, not each blade's. The user went back to the released Core and OH-6A.

Open on this branch:
- The torque: the profile part as (a) said, and the drops. At 196 s of the 21:11 log, 10 kt and 2,000 fpm down with the collective
  at 0.44 to 0.50, torque read 0; the blend of Young's line into Glauert's is the first suspect, NOT TESTED.
- The rotor overspeeds in an autorotation: Nr 1.20 at 66 kt, collective 0.12 (21:11, 254.7 s).
- Forward pitch: 0.9 forward stick gave 11 to 14 deg/s at 63 kt (21:11, 124 and 239 s); the target is 80 at full stick.
- The collective range, the cyclic stops and every table are still the hover tuning or unfitted for this rotor.
- `windtunnel.py`, `rotortables.py`, `ratefit.py` and `engine.py` (its torque path still reads `autoTorque`) fail on the OH-6A's
  branch config: nothing there for a rotor with no main lift table.
- The DLL is the released rotor.
