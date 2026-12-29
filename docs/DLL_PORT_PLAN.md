# HeliSim DLL port - plan

Status: IN PROGRESS.

## 2026-12-27 session - Core 1.6.1.1 merged

- Master (`4c4769a`, 1.6.1.1) merged into this branch. Eight files conflicted; both sides are kept in each. `fn_coreUpdate` works its steps in the
  SQF's branch, and the flight log's cost columns add up over the steps.
- Ported, 1:1: `inputProportionalCollective` (3.14), and the steps of a long frame in `coreUpdate` (3.13). The DLL puts its own copy of the sim's
  aircraft where each step left it (`moveSim`), position too, so it does not wait on the sim as the SQF does. DCS moves its aircraft itself: one step.
- Arma gives the DLL the collective key held (`fn_dllState`) and the setting (`fn_dllSettings`). Going between the SQF and the DLL, or to another
  owner, the proportional collective takes the lever afresh.
- Flown 2026-12-27: the DLL in Arma, on the UH-60, and DCS, on the AH-6J before the damping change. NOT FLOWN: the merged SQF, low frame rates on either.

## 2026-12-16 session - Core 1.6.2 merged; the OH-6A 0.1.2's flight model on the AH-6J

- Core's `release/1.6.2` (`348fc00`) merged into this branch. Seven files conflicted. The keyboard
  functions, `core.hpp` and the guide take 1.6.2's side, which holds this branch's auto pedal; kept
  beside it are the trim solve's constants, `gStress.hpp`'s C++ form, `inputToRotors`, the running
  start, the simple rotor always taking the airframe's turning, and the keyboard collective. The trim
  solve puts `bmkhs_rtrThrust` back, as the simple rotor now writes it.
- Ported to the DLL, 1:1: the stick law and the stops (3.14), the pack's rate command rates, auto
  pedal's tap, skids and share of the travel (3.14), the cyclic's tables and the damping, by the fitted
  weight's lift since 2026-12-27 (3.10), every surface as one element, the true panel area and lost surfaces by the start of
  their name (3.12).
- The AH-6J flies the OH-6A's flight model whole, 0.1.2 (`f09827b`), `autoTorque` 0.0399 among it
  (user: it is flight tested and validated in Arma, and is the flight model now). Only its positions
  move, and its inertia goes in the mod's `entry.lua` (3.16). The AH-6J's own refit, as flown on
  2026-12-14, is `9da8d79`.
- Why the refit had no pitch authority: its `pitchLiftCoef` was 0, so the stick only tilted the disc,
  which does little with the collective down; and the stick moved from its trim one for one, so from
  0.750 forward full aft reached -0.25.
- The check, `python/dev/trim6.py`, 998 kg, sea level, 0 to 120 kt: the AH-6J with its centre of mass
  at the DCS model's origin and the OH-6A with its at the same station give the same pitch, bank,
  pedal, cyclic, collective and torque at all seven speeds, to the last digit printed. Release build,
  no warnings; `hemtt check` passes. The DLL itself has not been run outside DCS on these changes.
- Installed over the mod: Core's DLL, `HeliSim\` and `entry.lua`.
- Flown 2026-12-16 (07:22 log, 188 s, keyboard, 885 kg): the user's verdict, perfect. No config errors.
  - Hover: 48% torque, the heading within 0.7 deg over 10 s. Cruise, 75 to 100 kt: the ball 0.04 g out,
    steady, no swing.
  - Collective down from 73 and 76 kt, to 3,300 fpm: Nr 99.3 to 104.6%. Aft cyclic then flared it to 22
    deg nose up and under 20 kt, twice.
  - N2 under power 98.5 to 99.7%, 99.2 steady, on the OH-6A's governor limit.
  - In both flares the nose swung right with no pedal key: 113 to 161 deg, 40 deg/s at most, and 265 to
    345, 58 at most. Auto pedal was in `ntt`, its foot at 0.48 and 0.69, the way of the swing, as the
    collective came up. The second ended in a touchdown at 23 kt and 570 fpm, yawing 23 deg/s, and a
    rollover. Expected (user): the collective coming back after an autorotation takes a lot of pedal.
  - Lifting off, the nose went 30 deg left on the skids, 15 deg/s at most, before it left the ground.
- `bmkhs_core.log` holds the flight log and Core's errors only (user): the start's line, which gave the
  declarations' full path and so the Windows user's name, and `Flight log on` / `off` are gone, and a
  config error names its file, not the folder (3.4, 3.16).
- Force trim could not be bound on a joystick (user): the joystick file had none of Core's commands. It
  now has the six a button can use (3.16).
- Found with it: Core's commands, 10000-10013, had the numbers of the mod's own cockpit commands,
  `Keys` in `command_defs.lua`, which count from 10001. By the code, Force Trim was also Gun Fire, and
  Master Arm also Engines Stop. Core's are now 20000-20013 (3.15).
- The old EFM's binds, read by nothing now or replaced by Core's, are out of both input files (user;
  the list is in 3.16).
- The trim ball did not move with the slip (user). V1.4's `Avionics.lua` took it from DCS's lateral
  acceleration, full travel at 0.5 g; whether DCS gives that for an EFM is not known. It is Core's now,
  `bmkhs_aero_beta_g`, full travel at 0.15 g (3.16). On the 07:22 flight's numbers: 37% left in the
  hover, 3.3 deg left side low; 26% in the cruise; 93% at most above 45 kt.
- Flown 2026-12-16 (user) with all of these: the log, the binds with Force Trim on a joystick, and the
  trim ball. The user's verdict: it flew very well. Its log is on the computer it was flown on, not read
  here.
- The trim mode can be chosen in DCS (user): Instant, the default, or Central Position, for the cyclic and
  for the pedals, in the mod's special options - Arma's two center trim mode settings (3.16). Core had both
  modes; nothing in DCS set them.
- Flown 2026-12-16 (user): with Central Position, no key reached DCS, Escape and Force Trim among them,
  until Alt+F4. The options went to Core as commands, 20014 and 20015, by `dispatch_action` as the cockpit
  loads: 1 for Central Position, as a key pressed, and no 0 after it. That 1 was all that differed from
  Instant before a trim. Likely DCS held it as a key down; not proven, DCS's input is not readable.
- They go by name now, as the gauges' values do, through `coreSetSetting` (3.2, 3.16), and 20014 and 20015
  are gone. Flown 2026-12-16 (user): the keys work with Central Position, the fault is gone.
- "Enable Cyclic Force Feedback" stays in the special options, marked [INOP] (user): it was the old EFM's.
  The cockpit sends it no more: ticked, with DCS's own force feedback on, it was a 1 sent the same way.
- Core's `release/1.6.2` merged again, `348fc00` to `3e2d0be`, five commits; Core is 1.6.2.0. Two files
  conflicted. `fn_coreUpdate` is 1.6.2's whole; `oh6a.txt` keeps both sides' notes.
  - `rotorEffects` is back where 1.6.2 calls it, at the end of each rotor update (user: this branch is
    1.6.2). It was moved out on 2026-12-12 for the trim solve, whose runs it now skips by `bmkhs_trimSolving`.
  - The DLL follows: the stabilator's schedule with its own speeds, on its `Wing` (3.12); the simple rotor's
    drag table read once, not once a blade; the flight log's 13 new cost columns, blank (3.17). Its table
    lookup read only the columns it needs already.
  - Nothing the AH-6J flies by changed: it has no stabilator, and the lookups give the same answers. The
    OH-6A pack since `f09827b` (`c1a5a31`) changed its notes only.
  - `trim6.py` on the AH-6J, 998 kg, 0 to 120 kt, prints the same to the last digit with the tools from before
    and after the merge: torque 62.1% hovering, 30.0 at 60 kt, 58.4 at 120. That checks the rig, not the DLL.
  - Release build with no errors or warnings, `hemtt check` with no errors. Installed; not yet flown, and
    `rotorEffects`' skip not yet run in Arma.
- This branch folded into `release/1.6.2` (user): Core, the DLL and the DCS AH-6J are worked on there, and
  `feature/helisim-dll` stops here. The running start and the trim solve are to be flown in Arma before the release.

## 2026-12-14 session - first flown in DCS; keyboard flight, the start's place, the rotor hub

- Flown (user): DCS loaded the new EFM from the mod's `bin\`, and Core ran - the hot start's line and
  the three missing rate command rows in its log. Three things wrong. DCS's controls had no cyclic,
  pedal or collective to bind on the keyboard. A hot start on the skids lifted off by itself:
  altimeter 481.8, 487.6, 481.4 m in `dcs.log`, the debrief 480.2 m, 2.3 m/s, about 31 m from where it
  was placed, after 14.9 s. The rotor did not turn: `MH6_HUB: No complete EFM hub pose received after
  5 seconds`, with `ED_FM_PROPELLER_0_RPM` at 484.
- Why: the mod's keyboard file has the old EFM's keys only, and nothing binds Core's 10000-10012. On
  the first frame Core read the aircraft as flying - `radAlt` in DCS is the model origin's height,
  1.6 to 1.8 m on the skids, so `stateOnGround`'s 0.15 m never holds, and no gear had reported yet -
  so `trimSeedRunning` set the hover collective, and the keyboard collective held it. The model's
  rotor is turned by the hub's pose, `MH6_HUB_*`, which the old EFM published and nothing does now.
- Done (stage A):
  - Where a start is placed is the sim's: `Sim.placedInAir`, set by `ed_fm_hot_start_in_air`. A
    running start trims there only (3.14, 3.15).
  - Keyboard flight as in Arma: the AH-6J's `Input/keyboard/default.lua`, V1.4's with Core's 13
    commands added, Arma's names and keys (3.16).
  - The AH-6J declares the keyboard rate command rows, OH-6A 0.1.2.0's (3.16).
  - `coreGetNumber`: a value Core publishes, by its published name (3.2).
  - The EFM publishes the rotor hub's pose from Core's values, through ED's cockpit header; its
    exports are declared by ED's own header, so each signature is checked against ED's (3.16).
  - The keyboard collective is no longer rounded to steps of 0.005 - SQF and DLL, Core 1.6.2.0. At
    DCS's 0.006 s frames each frame's move, 0.0015, was under half a step and was rounded away: the
    lever moved once, onto a step, and stopped.
- The check, a driver loading a copy of `bin\` and `HeliSim\` as DCS does (3.16): passed. Installed
  over the 2026-12-13 install; the old EFM's source folder and `Saved Games\DCS\AH-6J-backup\` deleted
  (the V1.4 download, `D:\AH-6J Little Bird V1.4`, holds both). Not yet flown.
- Flown (user), stage A: the auto pedal is too aggressive, and lowering the collective in forward
  flight overspeeds the rotor.
- The overspeed: `autoTorque` 0.4064 -> 0.0279 per fpm. Measured on Core in a scratch driver, 2,200 lb,
  level, lever full down, engine stopped, the cyclic holding the speed: at 85 kt Nr 1.751 -> 1.150,
  2,874 fpm down; 1.15-1.17 from 40 to 120 kt. Engine running, 85 kt, lever at 0.10: Nr 1.214 -> 1.000.
  Nose raised 20 deg from the 85 kt glide: Nr peak 1.164. Not yet flown.
- Flown (user), the AH-6J's refit (uncommitted): no pitch authority in forward flight, and the auto
  pedal swings full left and right and spins the aircraft. `bmkhs_core.log` held only the start's
  line and `dcs.log` the altimeter every 5 s: the DLL wrote no flight state.
- Done: the flight log in the DLL (3.17) - Arma's columns and order, switched by the AH-6J's Flight
  Log bind (unbound, off at each start), the rows into `bmkhs_core.log`. The check passed (3.17);
  Release build, no warnings. Installed: Core's DLL and the keyboard file. Not yet flown.
- Flown (user), with the flight log: in the hover the heading hold's pedal moved at the foot's top
  speed, 1.02 pedal/s, and the yaw grew from ±12 to -33 to +135 deg/s. The tail rotor's moment
  followed the pedal alone, about -2,500 Nm a unit of pedal at any yaw rate: no rotor damped a rate.
- Why: the simple rotor took the airframe's turning only while Core's rigid body moved the
  aircraft, which it never does in DCS (`e45c04f`, ported 1:1 in `91cda7a`). The refit's scaled
  rate command and auto pedal gains were wrong.
- Done: the simple rotor always takes the airframe's turning - SQF and DLL, Core 1.6.2.0 (3.10). The
  AH-6J's six rate command and auto pedal rows back to their committed values.
- The check, a scratch driver on Core's sources and the AH-6J's declarations, out of ground effect, at
  the rig's trim controls: each part's moment per deg/s of rate, - resisting, against the rig's
  `airframe.py` at its trim. Hover: main rotor pitch -36.30 (rig -34.84), roll -36.22 (-34.76),
  tail rotor yaw -4.96 (-4.77). 100 kt: main rotor pitch -32.20 (-30.96), roll -32.89 (-31.63), tail
  rotor yaw -0.88 (-0.85); the stabilizer and fin as the rig's. Core's Nr held at 1.020 and 1.018,
  the rig's 1.00: Nr squared is 4.1% and 3.6% of the 4.0-4.2% over; the last 0.4% at 100 kt is not
  traced. With the condition put back, the rotors give 0.00 on every axis. The user's flight log,
  each rate against its attitude's change (rows under 10 deg/s of yaw): yaw +1.03, pitch -1.04, bank
  -1.02 - DCS's rates reach Core in Arma's sense, as the rotor and surfaces read them. Release build,
  no warnings. Installed: Core's DLL and `helisim_flightControls.hpp`. Not yet flown.
- Master merged in: HeliSim 1.6.1.0 (`48317c8`); the CHANGELOG keeps both, 1.6.2.0 above 1.6.1.0.
  1.6.1's suspension, engine display and remote aircraft handler have no DLL counterpart yet.
  `rigidBodyContact` lets by the ground under Core's wheels, so it comes with the suspension; without
  Core's wheels it counts every touch, as `rigidBodyUpdate` does - its description now says so.
- Flown (user), 17:54 log: the auto pedal slams in and out, and the hold swings after a turn. The
  log: the foot at its full pace from the first frame of every press and release; a press mid-swing
  took the trim there (-0.976 at 45.98, then +82.6 deg). Core 1.6.2.0, DLL and SQF: in the hover the
  pedal's rate eases in at `RATECMD_EASE_YAW` (30 deg/s2 then, 80 since 2026-12-27); the trim is the settled foot in the air; the
  hover's hold starts on the trim. The AH-6J's `pidAutoPedalHdg` 0.05/0.0025/0.0125 ->
  0.025/0.0025/0.02. Scratch driver, Core through DCS's entry, out of ground effect, 12 turns of 0.2-3 s
  each way: today 2-6 reversals, two spun; now 0-1, the yaw under 1 deg/s 0.3-3.3 s after release,
  past the captured heading up to 8.9 deg left and 11.2 right, ending within 0.4 deg. The log's own
  key presses replayed: each hold within 1.65 deg, at most one reversal. Easing only the foot (2-5
  pedal/s2) made the rate command overshoot to 117-191 deg/s, and putting the foot on the pedal at
  once on release was worse than its pace. Release build, no warnings. Installed: Core's DLL and
  `helisim_flightControls.hpp`. Flown (user), 19:21 log: "perfect - excellent, predictable". The SQF
  passes `hemtt check`, not run in Arma.
- Done: the cockpit's control indicator, electrics and engine and rotor displays, from Core (3.16).
  `coreGetNumber` publishes each engine's Ng, Np, torque and TGT and the DC and AC buses, Core
  1.6.2.0 (3.2). The EFM hands them out by name, each in its display's units: torque's % is the
  gauge's psi (user), 0.80 reads 80. N1 is a named parameter, `EFM_N1_RPM`, not V1.4's arg 320 (user:
  the Lua route, for what comes after). The mod's `N2_RPM` carried Nr: the hub and blade flex read
  `EFM_NR_RPM` now, and the unused RPM display reads N2 and Nr each from its own (user). The five Lua
  files are kept in `dcs/AH-6J/Cockpit/Scripts/`. Release build, no warnings. Installed: both DLLs and
  the five Lua files; DCS's Lua (`bin\luae.exe`, 5.1.5) compiles each. Flown (user): "she hovers
  great, the systems worked". `dcs.log`, two hot starts: no Lua error, the hub's pose applied, and
  `Avionics.lua`'s first reading DC 28.0 V, AC 115.0 V, N1 77.5, N2 102.9, NR 102.9 - the freewheel
  engaged, so N2 is Nr; governed Np 102.9 against `npFly` 1.00.

## 2026-12-13 session - DCS on this computer; the AH-6J V1.4; installed

- DCS World is installed on this computer: `D:\DCS World`, 2.9.33.31054.1. ED's own EFM API is in
  it, `API\include\FM\` and the template `API\ExternalFMTemplate\`. What it confirms of Core's DCS
  entry, and what it leaves open, is in 5.
- The AH-6J is now `AH-6J Little Bird V1.4`, the most current (user). Against V1.2, the folder 3.16
  was first written from, its non-asset files: 123 the same, 15 changed, 39 new - `entry.lua`, the
  cockpit's device files and `bin\` among them - and 2 only in V1.2. What the branch takes from it is
  unchanged: the EFM's name, the datums in `Aero.h`, the aircraft Lua's rotor and gear positions,
  `AH6.cpp`, the axes' binds. Its `entry.lua` puts the centre of mass at the model's origin, where
  the trim was solved. New: two values the cockpit reads of the old EFM, and a sound DLL (3.16).
- Installed in `Saved Games\DCS\Mods\aircraft\AH-6J Little Bird`, a copy of V1.4 (519 files, each
  the same as V1.4's), with `dcs/AH-6J/` over it as its README says. The old EFM's `bin\` files are
  in `Saved Games\DCS\AH-6J-backup\bin\`. The EFM check, run again on a copy of the installed
  `bin\` and `HeliSim\` under a path with spaces: passed, identical every frame, Core loaded from
  that `bin\`. Not yet flown.

## 2026-12-12 session - 1.6 merged; the flying path brought to it, 1:1

- 1.6 is finished and on `master` (`c288ec8`, 1.6.0.0). It is merged into this branch (`bf93285`),
  not rebased: the save points keep their history. The DLL built against 1.6's headers unchanged.
- The DLL is now ported from `c288ec8`. The flying path is brought to it 1:1, stage by stage, each a
  save point once it builds and its check passes.
- `utilAddForce`, the force function of record, replaces the `addForce` stand-in; `coreForces` hands
  the frame's force and moment out, `diagLog` and `coreLog` give the DLL a log (3.2, 3.11). The
  rigid body's fields are on `Heli`, so `utilAddForce` can feed it. Every caller moved over. On all
  seven packs, 3,000 drawn states each, the force and moment are those the old list summed to:
  126,000 values, identical. The exports, and the rigid body taking the forces, checked by hand.
- The fuselage and wings are on 1.6's shared path, the `aeroSurface` group (3.12): `aeroSurface`
  cuts a panel into elements, `aeroSurfaceGroup` makes a set one element, `aeroSurfaceAddForce`
  applies each element's lift and drag. Fuselage sets read their `coefTable`; wings their
  `downwashTable` and `dynPressureRatio`; the stabilator is cut again each frame at its angle.
  Against the rig's `airframe.py` (`aero_surface`, `aero_surface_group`,
  `aero_surface_add_force`), 3,000 drawn states a pack: 738,000 values on the seven packs, the
  largest difference 6.0e-13 of the part's own scale (UH-60, side panels); the stabilator's
  position identical. The five packs not yet at 1.6 make no top or side fuselage force (5).
- The simple rotor is 1.6's (3.10): the hub's and each blade's own velocity while the rigid body
  turns the aircraft, the lateral flap toward the advancing side, the blades' drag in the mast's
  plane, the side force correction, the pack's kt and fpm, and cyclic and pedal no longer clamped
  to ±1. Against the rig's `airframe.py` `simple_rotor`, with what it leaves out added from the SQF
  - the cyclic fade, the rate terms only under the rigid body, a destroyed rotor - and
  `fn_simpleRotorControl` and `fn_simpleRotorTorque` written again: 3,000 drawn states a pack,
  each rotor's controls, force, moment, torque and inertia, 588,000 values on the seven packs, the
  largest difference 3.5e-11 of the output's own scale (UH-60, main rotor force). The same check on
  the build before this stage is off by up to 3.6e+05. Out of ground effect, every blade sound, as
  the rig is: those lines are unchanged since the 2026-11-28 check. The AH-64D is read at
  `origin/Suspenion-Work-2.0` (`b1e7d8363`, its config in 1.6's units); the copy checked out is two
  commits behind it.
- The state group and the PID are 1.6's: while Core's rigid body moves the aircraft,
  `stateVelocities` reads its velocity and rates - `rigidBodyVel` turned into the aircraft's axes,
  `rigidBodyAngVel` - and it publishes `angAccModelSpace`, the rate's change over the frame.
  `pidRun` takes `integrate`, true unless a caller says; false holds the integral at 0.
  `stateOnGround` changed in its comments only. The rig has no state functions and its `pid_run`
  no `integrate`, so the reference is `fn_stateVelocities` and `fn_pidRun` written again, the PID
  checked against the rig's wherever it integrates: 50 runs of 400 frames, the rigid body, the
  wheels' hold, a frame time of 0 and the held integral each coming and going - 760,000 values,
  the largest difference 3.4e-15 of the output's own scale; the PID against the rig's, identical.
- Core's rigid body is in (3.13): `rigidBodyVariables`, `rigidBodyUpdate`, `useCoreRigidBody` read
  in `coreConfig`, the `coreRigidBody` export, and `coreUpdate`'s idle gate with the rigid body in
  1.6's two places. Against the rig's `sixdof.py` (`inertia`, `step`), with what it leaves out
  added from the SQF - the gate, the take-over, the position, the discard, the `getPosASL` offset
  and the angular velocity written: the AH-64D and the UH-60, 60 runs of 300 frames each, half of
  them pushed to the limits - 237 take-overs, 4,308 frames written, 48 discarded, the rate limit
  reached on 505 and 788 frames and the speed limit on 44 and 52 - the largest difference 2.4e-15 of
  the output's own scale; the tensor and its inverse the same. The five packs without
  `useCoreRigidBody` keep the sim's physics, no error; the OH-6A with it switched on and no inertia
  gives the config error and keeps the sim's. The idle gate and the frame's order, 15 cases by
  hand, all as the SQF.
- Every C++ file on the flying path read line by line against its 1.6 SQF, and the C++-only files
  against what they stand in for. On the paths the seven packs drive, the math is 1.6's. Ruled:
  `coreForces` puts on the frame time Core flew the frame with, held to 0.1 s as 1.6's - the sim
  feeds the time, and a fixed step under 0.1 s, as DCS and Unity step, is never held; config
  errors reach the log, each once on an aircraft; the rotation sense is 1.6's (3.8). The DLL's
  NaN and infinity checks are C++'s own, `std::isnan` and `std::isfinite`. On the AH-64D at a
  caller's 0.25, 0.1, 0.02 and 0.006 s: the plain force the frame's, the impulse it times 0.1,
  0.1, 0.02 and 0.006 s, exactly. In `coreLog` once each: an error raised twice, the mass note
  over 50 frames, a pack that cannot be read. Stage 5's idle checks again, 15 of 15.
- The pilot's controls, as far as the AH-6 needs them (3.14): `inputRead` and `inputWrite`, the
  keyboard's rate command, auto pedal, force trim, the actuator, and the part of `fmcVariables` the
  input reads. The sim gives each axis as its binds have combined it, with its scheme, through
  `coreInput`, and force trim and the sticky interrupt through `inputControlHandle`. The
  aircraft's pitch and bank are the sim's too. The rig has auto pedal's aero loop and foot only, so
  the reference is 1.6's input written again in Python, checked against the rig's
  `loopbench.Feet` where the two overlap: 2,000 frames, the largest difference 5.6e-17. The C++
  against it, ten runs on the AH-64D and two on the OH-6A - the keyboard's and the mouse's rate
  command, HOTAS with force trim and its panic, sticky and its interrupt, auto pedal's three
  regimes and the pedal springing back, springless and centre trim, frozen controls, not piloted,
  on the ground, hydraulic boost on and off, auto pedal without the rigid body - 7,028 frames,
  428,708 values, the largest difference 2.8e-17; the config errors the same. The flying path's
  checks against the build before it, on all seven packs, byte for byte the same.
- Item 4, stage 1: Core's DCS entry (3.15), `functions/dcs/`, and `coreRotorRpm`. A pack's EFM
  hands each EFM API call to its `dcs*` export. The entry gives DCS's state to `Sim` through
  `frameMotion`, the binds to `coreInput`, and Core's force and moment back in DCS's body axes. It
  sums DCS's frames into the mission clock, as `CBA_missionTime`; without that the engine never goes
  to FLY. `coreInput` is now an export over an internal call, which the entry shares. DCS is not
  installed here, so a driver checks it. 92 cases by hand: attitudes, rates, units, axes, starts,
  every command, every param. Then the OH-6A through the entry against Core given the same state as
  Arma gives it: 4,000 frames at 0.006 s, covering the skids, the keys, the HOTAS, force trim, and
  the engine stopped and started. Forces and moments, 24,000 values: the largest difference is
  6.7e-11 of their own scale. The rotors' rpm: 8.8e-16. `Sim`, 152,000 values: 5.7e-14. The inputs
  are identical; flags and schemes match on every frame. The run's motion is forced, not flown: its
  rotor reached 4.3 Nr at IDLE through both paths alike. The still and level starts below spin up to
  governed speed. The flying path's checks against the build before it are byte for byte the same on
  all seven packs. The input check, stage 5's and stage 6's give the same results as before.
- A running start, in Core's SQF and the DLL alike (3.9): without systems, an aircraft whose engine
  is already on at its first frame was placed running, and `engineSeedRunning` starts it running.
  Before this, a DCS hot start spun up from rest - FLY at 46 s, Nr 0.9915 at 60 s - and one in
  the air began with a stopped rotor. A running seed was taken out once before (AH-64D
  `7a43e4e6c`): it set the states alone, so Ng, Nr and the hydraulics read as failed. This one
  sets the chain, and only for an aircraft placed running. Measured on the OH-6A with the 1.6
  governor limit (3.0), still on the skids, collective down: Nr 0.9913 to 1.0282, 1.0002 at 10 s,
  within 0.5% of governed from 3.9 s. The same seed in the hover: Nr down to 0.937, within 0.5%
  from 4.3 s; level at 30 m/s: down to 0.960, from 4.2 s. Nr at most about 1.028 in all three; Np
  peaks at 1.028 against the first limit, 1.04; nothing latches. 13 cases by hand: DCS hot, hot in the air, cold then Engines
  Start, the idle gate, an engine turned on later, a second `coreConfig`, and a pack with systems,
  unchanged. The DCS check, the flying path's checks byte for byte, and the input, stage 5 and
  stage 6 checks as before. HEMTT 1.18.3 compiles the SQF, no new warning. Not yet run in Arma.
- Placed running in the air, the controls start in trim, in the SQF and the DLL alike (3.14).
  `trimSeedRunning`, after `engineSeedRunning`, solves the collective and the cyclic and pedal trim
  that hold the aircraft at its speed, attitude and weight, and holds the collective until the
  lever meets it (`collectivePickup`, as 1.6's flight director holds it). A trim over the
  continuous torque, the first tier of `tqLimits[]`, is flown at that torque instead, descending,
  and said; so is one the controls cannot reach. Measured on the OH-6A at its fit's CG, placed at
  200 m in sea level air:
  - 998 kg: hover collective 0.6866 (the fit record's 0.686), torque 62.6%; 30 m/s 0.3622, 34.2%;
    60 m/s 0.3663, 45.7%. Lift and moments left 0.0. Nothing said.
  - 1,157 kg hover (the fit's 76%): held at 69.9%, collective 0.7537, 747 N short of the weight,
    and said. 1,250 kg: 70.1%, 0.7552, 1,641 N short, said. 1,250 kg at 30 m/s trims, 43.9%.
  - The solve: 16 to 20 runs of the flight model where it trims, 49 and 88 where it falls back;
    0.09 to 0.41 ms in the DLL. The SQF's is not measured.
  - Held 10 s, the lever not moved: Nr down to 0.911 in the hover, 0.965 at 30 m/s, 0.949 at
    60 m/s, 0.896 at the torque limit; within 0.5% of governed from 4.1 to 4.5 s. The engine starts
    at idle Ng (3.9), so meanwhile the governor takes torque to 105% in the hover and 111% at
    the torque limit (5).
  - The lever is taken 0.028 short of the trim (within 0.03 takes it); a raise key takes it from
    the trim.
  The DLL's runs are on a copy of the aircraft. The SQF's are on the aircraft: `fn_utilAddForce`
  tallies their forces (`bmkhs_trimSolving`) and `trimForces` puts back what a run writes. For that,
  `rotorEffects` moved from the rotors' updates to `fn_coreUpdate`, after the flight model (put back
  2026-12-16, above), and
  what the rotors get moved out of `inputWrite` into `inputToRotors`; neither changed. The running
  start and DCS checks pass, the flying path's checks are byte for byte the same, and the input,
  stage 5 and stage 6 checks as before. HEMTT 1.18.3 compiles the SQF, no new warning. Not yet run
  in Arma.
- 2026-12-17, a running start settled at its load, in the SQF and the DLL alike (3.9, 3.14). It
  replaces the seed at idle Ng above, whose sag and overshoot were flown on the OH-6A in Arma:
  rotor 91%, torque 99.8%. `engineSeedRunning` now runs the whole start: it calls
  `trimSeedRunning`, which returns the torque and each rotor's demand, and hands them to
  `engineSeedLoad`. The SQF also starts an aircraft with systems; the DLL has no systems solve, no
  controls and no wheel placing yet, so that stays to build there. The DLL compiles, Release x64, v143
  (Build Tools 17.14.47), no errors or warnings. **None of its checks are run on it yet**, and the
  figures above are the old seed's. The SQF flew in Arma 2026-12-17, on the AH-64D in the air. The DLL
  flew in DCS 2026-12-17, 10:49, from a hot start on the ramp. A start in the air is not flown in DCS.
- Installing is this whole folder, `dcs/AH-6J/`, and the newest core DLL. On 2026-12-17 the core DLL went in alone, the trim
  options' fix above was left out, and the keyboard locked again. With both DLLs and the Lua in, it is gone, flown with the
  cyclic on Central Position (user).
- The AH-6J's minimum to fly in DCS, item 4's stages 2 and 3 (3.16). The contract (user, 2):
  Core replaces the AH-6J's flight model entirely, the minimum that flies it first.
  - The AH-6J that flies in DCS today is built from the mod folder `AH-6J Little Bird V1.2`. Its
    `entry.lua`, its cockpit's device files and its `bin\` are in the installed copy, on the
    computer with DCS, not in the folder. DCS on this computer is the updater and its downloads,
    not an install.
  - `dcs/AH-6J/`: a thin EFM, `bin\AH6J_LittleBird.dll`, which hands each of its 14 exports to
    Core's DCS entry; Core's DLL beside it, loaded by full path; the OH-6A pack's declarations,
    every position moved onto the DCS model and the governor's limit 3.0. Its README says how it
    goes over the installed mod, and what to report.
  - What the old EFM did beyond flying - its systems, fuel, the cockpit's values, draw args, force
    feedback - is mapped in 3.16, each where it stands. Items 5 and 6 take them.
  - Checked by a driver that loads the EFM as DCS does, against Core's entry called directly, the
    same frames to both: four starts of 1,500 frames, the forces, moments, force point and rotor
    rpm identical on every frame. Hovering, frame 1: lift 9,786.4 N against the weight, 9,786 N;
    moments 0.0. The rotor 484.2 rpm hot, 0 cold. Core loaded from the mod's `bin\`, at the first
    call. The log holds each start's line and the three missing rate command rows. Not yet run in
    DCS.
  - The declarations' rotor tables and `autoTorque` were in the OH-6A pack's units from before
    1.6, m/s, which 1.6 and the DLL read as kt and fpm. Brought to 1.6's units (3.16). Trimmed by a
    driver at the OH-6A fit's CG moved with the pivots, 998 kg, 200 m, level, sea level air:
    before, the AH-6J's declarations give the OH-6A's numbers above exactly - hover 0.6866 and
    62.6%, 30 m/s 0.3622 and 34.2%, 60 m/s 0.3663 and 45.7% - so the move onto the DCS model
    changed nothing. After: the hover the same; 30 m/s 0.2673 and 26.3%; 60 m/s 0.3539 and 33.7%.
    A forced 5 m/s descent, collective full down, 10 s: Nr 21.4 before, 1.47 after. The fit's power
    curve there is 31% and about 57%; neither is met (5). The EFM check again: identical, 30 m/s
    frame 1 {-462.2, 9,786.4, 207.3} N.

## 2026-11-27 session - skeleton and declaration reader built; committed

- Branch `feature/helisim-dll`, off `release/1.6.0` (`d4fd525`, 1.6.0.0).
- `helisim_dll/` created: `bmkhs_helisim_core.sln` / `.vcxproj` (x64, v143), `functions/core/` with
  `core.h`, `coreInit.cpp`, `coreConfig.cpp` and `coreUpdate.cpp`.
- The three exports are stubs - they build and export, and do nothing. No flight model yet.
- `fuel.hpp` and `gStress.hpp` adjusted so the C++ reads them (3.6). HEMTT check and build pass,
  185 SQF files, no new warning; a C++ compile of all nine headers reads the values back right.
- Work item 2, the declaration reader, built in `functions/config/`. Read against HEMTT's own
  parse of all seven packs - 663 classes, 13,456 values, no difference. `coreConfig` reads a pack's
  file through it; `useSystems` is the first value taken from one.
- Work item 3 begun, in `fn_coreUpdate`'s order: the frame time (`stateDeltaTime`) and the
  environment, whole - `environment`, `environmentWeather`, `environmentGusts`,
  `environmentWetBulb`, `environmentVariables` - with `utilSmooth` and `mathLinearInterp`. Against
  the rig (`python/dev/engine.py`): 19 scenarios, 7,848 values, identical to the last digit; gust
  strength within 0.3%, the scatter of two random streams.
- The state group: `stateVariables`, `stateVelocities`, `stateAccelerations`, `stateAltitude`,
  `stateOnGround`, `stateAeroValues`. `stateRtrRpm` waits for the transmission it reads. The rig has
  no state functions, so the check is the SQF written again in Python - 60 frames, 3,720 values, the
  same to 5e-16 - and 23 cases worked by hand.
- The axes, `functions/frame/`: one matrix a game, one transform, and `frameMotion` to hand a
  helicopter's motion to the model (3.8). 28 checks, Eagle Dynamics' own example among them.
- Mass, as the sim gives it: `massGiven`, for DCS, which owns the aircraft's mass (3.5). Core's own
  totalling, `fn_massUpdate`, is not ported: it reads the fuel and damage groups, and Arma's crew,
  magazines and pylons. `massUpdate` says so to a sim that does not give the mass.
- The engine, first part: `engineVariables`' load of each engine's config, and the four stages -
  `gasTurbineCompressor`, `gasTurbineCombustor`, `gasTurbineCompressorTurbine`,
  `turboShaftPowerTurbine`. Against the rig on the AH-64D's T700 and the OH-6A's T63: 78,453
  values, the same to 4e-15.
- The engine, second part: the `pid` group (`pidCreate`, `pidRun`, `pidReset`), `gasTurbineStarter`,
  `engineGovernor`, `turboShaftEngine`, and each engine's running state, seeded by `engineVariables`
  (3.9). With them `utilGateOpen`, `systemCircuit` and `linearConversion`. Against the rig on the
  same two aircraft, free running - ten runs from a cold start through idle, fly, load, limiters,
  a trip, an overrunning rotor and shutdown, 88,604 frames - and the governor, starter and PID
  alone on drawn states: 3,360,809 values, the same to 4e-14. The rig is older than the SQF in two
  lines; see 5.
- The engine, third part: `engineUpdate`, with systems and without, and the part of
  `systemsVariables` it reads. `coreUpdate` now runs the engines. The rig has the with-systems
  path only, and not all of it, so the reference is the SQF written again in Python around the
  rig's own engine frame. Beside the rig's `engine_controller` where the two cover the same
  ground: 10,987 frames, 791,064 values, identical. The C++ against it on both aircraft, nine runs
  on each - switches and levers, aborts, air lost, the brake latch, a failed engine, a dry tank,
  low oil, an engine type Core has no model for, the wake, the idle clock and going back to
  sleep - 61,066 frames, 2,870,120 values, the same to 8e-14.
- The drivetrain: `simpleRotorVariables` and `simpleRotorTorque`, `transmissionVariables` and
  `transmissionUpdate`, `stateRtrRpm`, with `mathBuildInterpGrid`, `mathLinearInterp2D` and
  `damageGet` (3.10). `coreUpdate` now runs engines, transmission and Nr. The rotors' declarations
  on all seven packs, and their lift and drag tables read at 42,000 keys in and beyond both axes:
  identical to the rig. Rotor torque and the transmission alone on drawn states, and engines,
  transmission and Nr running together on the AH-64D and the OH-6A - eight runs each, a
  locked-rotor start, the brake, an engine out, an autorotation, drivetrain drag, the main rotor
  gone - 83,790 frames. 4,628,842 values, the same to 3e-12, and 32 cases worked by hand.
- The simple rotor: `simpleRotor`, `simpleRotorControl`, `simpleRotorGetLiftCoefDelta`,
  `simpleRotorUpdate` and `coreUpdateFlightModel`, with `mathVectorRotate`,
  `mathVectorRotateAroundAxis` and `mathLinearInterpFromCenter`. The first forces: `addForce`
  keeps them on the helicopter (3.11). The rig's `airframe.py` is the force path out of ground
  effect and undamaged, summed to one force and one moment, so the reference is `fn_simpleRotor`
  written again whole in Python; beside `airframe.py` where both cover the same ground, 5,365
  cases, the same to 2e-12. The C++ against it on the AH-64D, the OH-6A and the tandem MH-47G: one
  rotor alone on 12,000 drawn states - the hover, forward flight, sideways, the descent into vortex
  ring, past VNE, in ground effect, failed and separated blades, a destroyed rotor, the LCT -
  every force and where it acts, identical; and the whole frame, engines, transmission, Nr and
  rotors on each other, 58,746 frames to 3e-12. 4,219,541 values, and 18 cases worked by hand.
- The airfoils and the fuselage: `airfoilVariables`, `airfoilGet`, `fuselageVariables`,
  `fuselageUpdate`, `fuselageFront`, `fuselageTop`, `fuselageSide`, with `mathGetArea`. On all
  seven packs: the sections and panel sets as loaded, and the panels' forces on 21,000 drawn
  states - the hover to past VNE, rolling, pitching and yawing, sea level to 16,000 ft. The rig's
  `airframe.py` has the fuselage at no rotation rate, summed, so the reference is the three
  functions written again in Python; beside `airframe.py` on the 7,252 states with no rotation,
  the same to 1e-15. 273,741 values, the same to 1e-15, and 18 cases worked by hand.
- The wings: `wingVariables`, `wingUpdate` and `wing`, the stabilator's schedule with them. On
  all seven packs: every surface as loaded, and their forces on 21,000 drawn states, the
  stabilator travelling, damaged and without its DC bus. The rig's `airframe.py` has the wings at
  no rotation rate with the stabilator settled, so the reference is `fn_wing` written again in
  Python; beside `airframe.py` on 5,054 such states, the same to 1e-15. 253,548 values, the same
  to 2e-15, and 12 cases worked by hand.
- Work items 1, 2 and 3 done: the flying path is in the DLL, from the air to the wings, and
  `coreUpdate` runs it in `fn_coreUpdate`'s order. What it waits on from the rest of Core is in 5.
  Next is item 4, the DCS entry and the AH-6J pack.

## 1. What it is

Core as one C++ library, `bmkhs_helisim_core.dll` - the same model and the same pack contract,
callable from Arma 3, DCS and Unity. The SQF in `addons/helisim/` is what it is ported from and
what it is checked against.

**Every SQF change is made in the DLL in the same change.** A Core SQF function changed means its `helisim_dll/functions` counterpart changes with it, and a pack's new rows go into `dcs/<aircraft>/HeliSim/bmkhs_config`. Then the DLL is built, installed and compared file by file. A change in one alone is not done.

## 2. Decisions (user, 2026-11-27)

- One DLL, `bmkhs_helisim_core`. It is the authoritative HeliSim DLL; no earlier DLL work is
  carried over.
- Arma 3, DCS and Unity all call it, so it has an entry for each. DCS first.
- Shared: one installed Core that every pack depends on, not a copy in each pack.
- Ported from Core 1.6.
- A port, written as efficient C++. Arma's conventions are not kept where they make no sense in
  C++ - no `fn_` prefix on the files.
- A helicopter's variables are typed fields, named as in the SQF without the `bmkhs_` prefix.
- Constants are Core's own headers (`core.hpp` and the rest), included by the C++. One copy, so the
  SQF and the DLL cannot diverge.
- The C++ is in namespace `bmkhs`.
- One C++ file per function, as the SQF has them - separated, for readability.
- One source of truth for the axes. Core's are the model's own, as they are now, and do not
  change. Every game's values are turned into them by one central matrix transform, under the hood:
  a pack never converts an axis.
- Each stage is committed as a save point once it has passed cleanly - it builds without error, or
  the user has flown and tested it - so a good change is never lost in with a bad one.
- Both rotors: the simple rotor and, since 2026-12-29, the BET rotor (`functions/rotor`), by the Rotor Model setting. With its ground effect, torque and side force corrections, the same as the rig to six figures. DCS has the simple rotor. The BET rotor flown on the DLL in Arma 2026-12-29, on the AH-64D.
- A pack declares in the existing `.hpp` structure - `class BMKHS_HeliSim`, one file per domain,
  the same field names. It does not diverge.
- Force output takes an optional delta time: with it the force is multiplied by the frame time,
  as Core does before Arma's `addForce`; without it the force is plain, for DCS and Unity. It is
  `coreForces` (3.11).
- Rigid bodies are handled differently in DCS and Unity than in Arma.
- In DCS the aircraft flies on DCS's own air. The environment module is ported whole all the same:
  Arma and Unity need it.
- The source is top-level `helisim_dll/`. Under `addons/` HEMTT (1.18.3) takes the folder for an
  addon: it stops on the missing prefix, then reads each `.cpp` as a config and stops there.
- First aircraft: the AH-6J in DCS, on the OH-6A pack's data to begin with.

Decisions (user, 2026-12-12):

- The DLL is a 1:1 port of the SQF - of 1.6 as finished, `c288ec8`. No divergence, but solid C++
  where a word-for-word port would make no sense. Work already done is redone where 1.6 changed it.
- 1.6 comes in by a merge, so no save point's history is lost.
- The flying path is brought to 1.6 whole - the rigid body included - with what 1.6 added to it.
- `utilAddForce` is the force function of record. Its forces are plain, N: the frame time goes on
  once, where it is wanted - in `rigidBodyUpdate`, and in `coreForces` for a sim that takes impulses.
- The DLL has a log: `diagLog` stands in for `diag_log`, `coreLog` hands its lines out. Config
  errors reach it, each once on an aircraft.
- The frame time stays held to 0.1 s, as 1.6's `fn_stateDeltaTime`. `coreForces` puts that time on
  for an impulse, not the caller's: a yes or no, not a time.
- 1.6 is the reference for which way a rotation turns: Core's rates are Arma's, left-handed.
- The work is only what gets the AH-6 flying. What other packs or the other entries lack is a
  note in 5, not a question now.
- An aircraft placed running in the air starts with its controls in trim, as a sim sets them; the
  collective is held until the pilot's lever meets it (3.14).
- It keeps the speed and height the sim places it at. Where it cannot trim there, Core says so -
  unable to trim at that speed and altitude - and trims to a flyable state that does not overtorque
  the engine. The continuous torque is the limit. Not taken: placing it at its max endurance speed.
  Changed for Arma 2026-12-17 (user), flown the same day: it starts level, and one too heavy to hold level there
  starts with the least forward speed that does. The DLL has neither: DCS moves the aircraft there.
  Next, the engine started at the trim's power, its TGT checked.
- The contract: Core replaces the AH-6J's existing flight model entirely. The AH-6J is the mod
  folder `AH-6J Little Bird V1.4`, the most current (2026-12-13); V1.2 before it.
- The minimum that flies the AH-6J comes first.
- This branch carries the part of the AH-6J that changes (`dcs/AH-6J/`), to go over the installed
  mod: its `entry.lua`, cockpit and binds are used as they are. The user tests from this branch, on
  the computer with DCS - since 2026-12-13 this one too, V1.4 installed in it.
- Everything done and decided is written down in this branch: this plan, and
  `dcs/AH-6J/README.md`.
- No testing in Arma during this work. The tests are DCS's.

## 3. Target design

### 3.1 The layout follows the SQF's groups

- `helisim_dll/functions/<group>/<name>.cpp` for `addons/helisim/functions/<group>/fn_<name>.sqf`.
- A function carries its CfgFunctions class name: `bmkhs_fnc_coreInit` is `coreInit`.
- Each group's declarations are in `<group>.h` beside its functions.
- The same function header block as the SQF.

### 3.2 What a pack calls

The same three calls as in Arma:

- `coreInit(heli)` then `coreConfig(heli, config)`, once per aircraft.
- `coreUpdate(heli, deltaTime)`, once per frame. It runs the whole frame.

`deltaTime` is the caller's: `fn_stateDeltaTime` reads Arma's clock, and the DLL reads no sim's.

`coreConfigErrors(heli)` hands the caller the config errors, each once. It stands in for the
on-screen line `fn_utilConfigError` writes; each error is also a `diagLog` line, once, where the SQF
writes its RPT line.

`coreForces(heli, force, moment, impulse)` hands the caller the frame's force and moment (3.11).

`coreRigidBody(heli, posASL, velocity, vectorDir, vectorUp, angularVelocity)` hands the caller what
Core's rigid body wrote to the aircraft this frame, to place it by (3.13).

`coreLog(heli)` hands the caller the lines written with `diagLog` since its last call, for its own
log. It stands in for the RPT lines the SQF writes with `diag_log`.

`inputAnalogHandler(heli, name, value)` and `inputNonAnalogHandler(heli, name, value)` take the
pilot's binds as they move, by the names Core's `CfgUserActions` gives them (3.14).

`inputControlHandle(heli, name, state)` gives a control action, pressed or released, by the name
Core's `CfgUserActions` gives it (3.14).

`coreRotorRpm(heli, rotor)` hands out a rotor's speed this frame, rpm, in the order the pack declares
its rotors; 0 for a rotor not declared (3.15).

`coreGetNumber(heli, name, index)` hands out a value Core publishes, by the name a pack reads it by in
Arma (`bmkhs_...`, AIRCRAFT_GUIDE), in the same units and senses; an array's element by index, a
single value's at 0. Names match without regard to case. A name not published here reads 0 and is
logged once per start (`Heli.unknownNames`); an index out of range reads 0. Each name is one line of
the table in `coreGetNumber.cpp`: `bmkhs_rtrRpm`, `bmkhs_rtrAzimuth` (each simple rotor's),
`bmkhs_fltCtrlPitchOut`, `RollOut`, `YawOut` and `CollOut`, `bmkhs_engPctNg`, `bmkhs_engPctNp`,
`bmkhs_engPctTq` and `bmkhs_engTgt` (each engine's), and `bmkhs_dcBusOn` and `bmkhs_acBusOn` (1 while
on) so far.

`coreSetSetting(heli, name, value)` sets one of Core's settings, by the name Arma's has
(`fn_eventPreInit`): 1 on, 0 off. Settings are the player's: they hold for every aircraft, and from one
start to the next. A name not set here is logged once per start, on `heli`'s log. Each name is one line of
the table in `coreSetSetting.cpp`: `bmkhs_cyclicCenterTrimMode`, `bmkhs_pedalCenterTrimMode` and `bmkhs_proportionalCollective` so far.

The DCS entry's exports, `dcs*`, are DCS's EFM API calls one to one: `ed_fm_<name>` is
`dcs<Name>` (3.15).

The header a pack includes is `helisim_dll/bmkhs_helisim_core.h`.

### 3.3 The DLL calls no sim

The SQF reads Arma and pushes forces itself (`addForce` and `addTorque`, in `utilAddForce`). The DLL
cannot, with three callers. Every caller passes the aircraft's state in and takes forces out; in
Arma a thin SQF layer does it.

What a caller's sim says comes in as three things, and the ported code reads them where the SQF
calls a command:

- `Sim`, one to a helicopter - its position, velocity and the like, each named for the command the
  SQF reads it with (`posASL` for `getPosASL`).
- `Mission`, one for all - the clock, sky and wind, as those commands are the same for every
  aircraft in Arma.
- `Settings` - Core's CBA settings, started at their defaults, the controls' among them.

They must be in place before `coreConfig`: `environmentVariables` solves the air once there. A
helicopter's motion comes in through `frameMotion` (3.8), never set axis by axis.

Arma's `vectorWorldToModel` is a vector's parts along the aircraft's right (forward × up), forward
and up axes, from `Sim.vectorDir` and `Sim.vectorUp`, written where it is read (`stateVelocities`,
`rigidBodyUpdate`).

Arma's events are what the sim says of the frame too: `Sim.epeContactStart` - it touched something
since the last frame - stands in for the `EpeContactStart` handler `fn_rigidBodyVariables` adds.
`Sim.crewHasPlayer` is the idle gate's `crew` and `isPlayer`; false is an empty aircraft.
`Sim.currentPilotIsPlayer` is the input's `currentPilot` and `local`: this machine's player flies
it. `Sim.pitch` and `Sim.bank` are `BIS_fnc_getPitchBank`'s, deg, + nose up and + right.

### 3.4 Declarations

- DCS and Unity hand the DLL the pack's `.hpp` files and it reads them.
- In Arma the declarations are in the game's config, so the SQF layer passes them across.

The reader is `functions/config/`. It is not a port - it stands in for what Arma does with a
config - so its functions carry the names of the commands the SQF calls: `getNumber`, `getText`,
`getArray`, `isNumber`, `isText`, `isArray`, `isClass`, and `configClass` for `>>`. A property not
declared gives 0, "" and an empty array, as the SQF relies on.

- It reads what the seven packs use: `#include` of a file beside the one that names it, `#define`
  with or without arguments, `#undef`, `#ifdef`, `#ifndef`, `#else`, `#endif`; classes, a class
  inheriting another, numbers, text, arrays inside arrays.
- It stops with the file's name, line and reason on anything else - `#if`, the `#` and `##` operators,
  `delete`, `[] +=`, an `#include` of an Arma path. No pack's declarations use them.
- Declarations are read once, in `coreConfig`. Nothing is looked up per frame.

### 3.5 Mass and centre of mass

`fn_massUpdate` totals the load from the declarations and that part is the same everywhere. Only
the last step differs:

- Core-owned (Arma; Unity if wanted): Core works out mass and centre of mass and the caller sets them.
- Host-owned (DCS): the sim reports mass and centre of mass, Core flies on those, and fuel
  burned goes back as a change in mass.

Host-owned is built: `massGiven`, with `Sim.massGiven` as the DCS entry sets it (3.15). Core-owned
waits for the fuel and damage groups it reads.

### 3.6 Constants - one copy, in Core's headers

The C++ includes `addons/helisim/functions/<group>/*.hpp` as they are. A value is changed there
and nowhere else.

- A list is written once as its values, `GSTRESS_LIMITS_VALUES`, and the header wraps it for
  whoever includes it: `[...]` for SQF, `{...}` for C++. The SQF that uses `GSTRESS_LIMITS` is
  unchanged.
- A division is written in decimals, `(20.0/60.0)`. C++ divides two whole numbers as whole
  numbers, so `(20/60)` is 0 there and 0.333 in SQF.
- The headers are included in `.cpp` files only, after the standard ones. Their names are short -
  `MAIN`, `TAIL`, `LEFT`, `RIGHT`, `TOP` - and would rename anything that followed.

### 3.7 The air

`environment` is the SQF's, whole. Where the sim has its own air, `environmentGiven` takes that
instead - `Sim.airGiven`, as the DCS entry sets it (3.15):

- Temperature, pressure and density are the sim's, unchanged. Pressure altitude is the height the
  standard atmosphere has that pressure at.
- Dry - no humidity comes with it. No gust is added and the wind is not eased: the sim's wind has
  its gusts in it.

The rig checks the port. It reads a pack's config on import - set `BMKHS_CONFIG` to an AH-64D
`bmkhs_config` folder.

### 3.8 The axes - one place

Core's axes: the aircraft's are x right, y forward, z up; the world's are x east, y north, z up.
They are the SQF's and every pack's.

`functions/frame/` is the only place an axis is converted:

- `frameMatrix` - the one table. A matrix for each game: Core's axes written in that game's.
- `frameToCore`, `frameFromCore` - apply it. Every value in from a game and every force and moment
  back out goes through them. A rotation - an angular velocity or a moment - is also multiplied by
  the matrix's determinant, so a game whose axes are the mirror image of Core's has every rotation
  reversed without anyone writing the reversal.
- `frameMotion` - hands a helicopter's motion to the model. The game gives position, velocity,
  angular velocity and its forward and up axes in its own world axes. The heading and the motion
  along and about the aircraft's axes are worked out there, one way for every game.
- `frameDeclaredPosition` - a panel position as a pack declares it, in the model frame Core flies
  in. Arma's packs declare them in Object Builder's coordinates, offset from Arma's model frame by
  the model's `boundingCenter`; the Arma entry gives it as `Frame.armaBoundingCenter`. Another
  game's pack declares its positions from its own model's origin, and they are taken as declared.

| Game | Aircraft | World | From |
|---|---|---|---|
| Arma | x right, y forward, z up | x east, y north, z up | Core's own |
| DCS | x forward, y up, z right | x north, y up, z east | EFM API header; Eagle Dynamics, scripting engine "Basic terms and types" |
| Unity | x right, y up, z forward | x east, y up, z north, as a scene is read | `Vector3.right`, `up`, `forward` |

Core's rates are Arma's, left-handed, as 1.6 has them (`fn_rigidBodyUpdate.sqf` 86, "Arma's rates
are left-handed"); the moments Core makes are right-handed (3.11). Arma's go into the transform
unturned. The DCS entry takes DCS's as right-handed, in its world axes as the EFM API header gives
them, and turns them to Arma's sense before `frameMotion` (3.15).

To check in each sim before its entry is trusted: which way DCS's and Unity's rates turn; that DCS's
EFM API world is the scripting engine's; and whether Unity's angular velocity is in world axes.

### 3.9 The engine

- `Engine` is one engine as its pack declares it, and is not written after `engineVariables`.
- `EngineRuntime` is what that engine carries frame to frame - its slot in each of the SQF's
  `bmkhs_eng*` arrays, under the same names: `engPctNg`, `engNp`, `engTgt`, `pid_engine`.
- The lever and the state are `EngPowerLeverState` (off, idle, fly) and `EngState` (off, starting,
  on), where the SQF has text.
- The cockpit's switches are levels on `EngineRuntime`: `engStartSwVal` and `engPwrLvrVal`, the
  SQF's `bmkhs_eng<n>StartSwVal` and `bmkhs_eng<n>PwrLvrVal`.
- A `gate[]` is read by `utilGateOpen`, for the starter and the governor both. A `{circuit,
  threshold}` entry reads `systemCircuit`, which is ported; nothing feeds a circuit until the
  systems are. An empty gate holds.
- `engineUpdate` decides on the states and levers as the frame found them, as the SQF does: its
  arrays are copied on every write, so a start taken this frame is not seen until the next.
- Without systems the signal is `Sim.isEngineOn`, the SQF's `isEngineOn`: the aircraft wakes, each
  engine starts at IDLE and goes to FLY once Ng has held at idle. The OH-6A pack is this path.
- Placed running. `engineUpdate` reads the engine switch once, on the aircraft's first frame
  (`engFirstFrame`, the SQF's networked `bmkhs_engFirstFrame`). On then, the aircraft was placed
  running - a mission's flying start, a sim's hot start - and `engineSeedRunning` starts it
  running: each engine ON at FLY, the freewheel gripping, the lever's fuel schedule at `fuelFly`,
  and the drivetrain at governed speed. In the air its controls start in trim (3.14). Then
  `engineSeedLoad` settles each engine at the torque the controls take:
  `turboShaftEngineSteadyState` halves between `idleNg` and the Ng limiter for the Ng that makes
  it, at the T4 where the compressor turbine matches the compressor, and gives TGT and fuel. The
  governor is worked backwards from that fuel - the collective's `ffwdGain` share, the integral to
  its limit, then the Np error the rest takes - and the turbines and drivetrain start at that Np.
  `reqEngTorque` starts at the rotors' unfiltered demand. An engine turned on after the first frame
  starts from OFF as before. An empty aircraft held by the idle gate reads the switch on its first
  full frame. With systems the SQF does the same after moving the controls that declare `running`,
  releasing the parking brake in the air, and solving the systems once; the DLL reads the first
  frame and the rest comes with the systems.
- Arma's own engine and rotor stay with the Arma entry: `engineOn`, the get-out handler that
  keeps an engine running, and the rotor lock (`shiftLocked`). The Arma entry gives `isEngineOn`
  after them.
- `Systems` holds what the engine reads and writes of the systems - the buses, bleed air,
  hydraulic pressure, the rotor brake's start latch, engine bleed and the circuits.
  `systemsVariables` seeds that much; the rest comes with the systems.

### 3.10 The rotors' declarations and the drivetrain

- `SimpleRotor` is one rotor as its pack declares it; `SimpleRotorRuntime` is what it carries
  frame to frame - `reqEngTorque`, `rtrMoi`, `rtrThrust` and the rest of the SQF's per-rotor
  arrays - as `Engine` and `EngineRuntime` are for an engine.
- A rotor's type, direction and position, and the aircraft's control scheme, are the numbers
  `rotor.hpp` gives them, read through its own names (`MAIN`, `TAIL`, `CW`).
- A lift, drag or LCT table is validated once, by `mathBuildInterpGrid`, into an `InterpGrid`. A
  malformed one is a line in the helicopter's config errors, naming the table, where the SQF
  writes to the log; it reads as 0 after that.
- `mathLinearInterp2D` reads a grid as the SQF does - the rows, then the columns, each as
  `mathLinearInterp` reads a table - but works out only the two columns either side of the key.
- A pack writes its rotors in pilot units, and `simpleRotorVariables` holds them in m/s, as
  `fn_simpleRotorVariables` does: the lift and drag tables' header row in kt, `autoTorque` per fpm
  of descent, `sideForceCorrection[]` by kt. The LCT schedule is read in kt, as its key is.
- `sideForceCorrection[]`, where a rotor declares it, is a share, by airspeed, of the rotor's torque
  on the airframe over its radius, to the retreating side, applied at the hub with no moment (`utilAddForce`'s
  `applyTorque` false).
- The hub's velocity, and each blade's for its inflow, take the aircraft's rotation, as
  `fn_simpleRotor` does: the center of mass's velocity plus the airframe's turning, whatever moves
  the aircraft. A yawing tail rotor's axial flow and a pitching or rolling main rotor's blade inflow
  resist the rate. Until 2026-12-14 both took it only while Core's rigid body moved the aircraft,
  which it never does in DCS (Core 1.6.2.0).
- The blades' turning inflow is kept apart from the flight's. On a main rotor it is
  sized by the lift that holds `fitGrossMass` level, by the air's density and the rotor's speed, whatever the collective, and
  over 1 g it grows to 1.8 times that at 3.5 g, then falls off: the dig in (`ROTOR_DAMP_G_GAIN`, `ROTOR_DAMP_G_PEAK`).
- The cyclic's lift is the stick times its table, `rollLiftCoefTable[]` and `pitchLiftCoefTable[]`,
  by collective and airspeed, each cell a pair by the side of the stick, times `cyclicFade[]`'s scale. The pairs are
  split into two grids at load. Main rotors only; a missing table is a config error and gives no cyclic lift.
- What the thrust is off the weight's, the blades make up for the stick's tilt past the trim's, `ROTOR_TILT_LOADED_SHARE` of
  it past 1 g. One main rotor only.
- A rotor's thrust is kept, `SimpleRotorRuntime.rtrThrust`: auto pedal reads it for the weight the
  rotor carries on skids (3.14).
- A blade's drag acts in the mast's plane, at its 75% point about the mast, so the rotor's torque
  reaches the airframe about the mast whatever the disc's tilt.
- `damageGet` reads a role's hitpoints from `Heli.damagePoints` and their damage from
  `Sim.hitPointDamage`, the SQF's `getHitPointDamage`. No role is declared until the damage group
  is ported, so everything reads undamaged.
- The LCT actuator's position, which the SQF keeps on the rotor's own hashmap, is
  `SimpleRotorRuntime.lctPos`.

### 3.11 Forces

- Every force goes through `utilAddForce(heli, force, point, applyTorque)`, as in the SQF: the force
  at the center of mass, and its moment about it unless `applyTorque` is false.
- While Core's rigid body moves the aircraft, the forces are gathered for it,
  `RigidBody.rigidBodyForce` and `rigidBodyMoment`. Otherwise they are gathered for the caller,
  `Heli.force` and `Heli.moment` - where the SQF calls Arma's `addForce` and `addTorque`; the DLL
  calls no sim (3.3). `coreUpdate` zeroes the caller's pair at the start of each frame.
- A force is plain, N; a moment N m; both in the aircraft's axes, right-handed. The SQF multiplies
  each force by `_deltaTime` before `utilAddForce`; the DLL does not. The frame time goes on once,
  where it is wanted: `rigidBodyUpdate` integrates with it, and `coreForces` puts it on for a sim
  that takes impulses. The rigid body's pair is named for what it holds - the SQF's
  `bmkhs_rigidBodyForceImpulse` and `bmkhs_rigidBodyMomentImpulse` hold impulses.
- `coreForces(heli, force, moment, impulse)` fills the caller's force and moment. As an impulse each
  is times the frame time Core flew the frame with - `stateDeltaTime`'s, held to 0.1 s, as the
  SQF's `_deltaTime` - N s and N m s, as Arma's `addForce` and `addTorque` take. Otherwise each is
  plain, for DCS and Unity. A fixed step under 0.1 s, as DCS and Unity step, is never held.
- The DCS entry turns them into DCS's body axes through `frameFromCore` (3.15).

### 3.12 Airfoils, the fuselage and the wings

- A section is found by its name, exactly as written, in `Heli.airfoils`. `airfoilGet` says a name
  that is not declared once, with the names that are, and hands back an empty table.
- The fuselage and the wings share one path, `functions/aeroSurface/`, as 1.6's SQF does:
  - `aeroSurface` cuts each panel into `numElements` elements along its span, by the way it faces,
    each with its point on the chord line at `chordLinePos`, its area, its chord and its normal -
    an `AeroElement`.
  - `aeroSurfaceGroup` makes a surface's elements one, its point, chord and normal weighted by area.
    Every surface goes through it, the wings as the fuselage sets (Core 1.6.2.0).
  - `aeroSurfaceAddForce` gives each element its lift and drag: the relative wind at the element,
    the aircraft's rotation and any downwash in it, less its spanwise part; the AoA from the
    normal; CL and CD from a coefficient table; lift square to the wind, drag along it. Each goes
    through `utilAddForce` at the element.
- A panel's corners are as declared, through `frameDeclaredPosition` (3.8), taken once.
- A fuselage panel set is found by its name too - `fuselageFront`, `fuselageTop`, `fuselageSide`.
  A set a pack does not declare makes no force. Each set is grouped once, in `fuselageVariables`,
  into one element, cut by the root's `numElements` and `chordLinePos`.
  - The top and side sets take their own `coefTable`.
  - The front set's drag is its `dragCoefTable` by pressure altitude, handed on as a one-row table
    - CL 0 and that CD at every AoA.
- A panel's area is half the cross product of its diagonals, exact for any flat panel (`mathGetArea`).
- A wing is every class in `Wings`, its section resolved and its panels cut and grouped once. A wing's
  `downwashTable` (kt, fpm in the pack; m/s in the DLL) puts the rotor's downwash, straight down,
  into its wind by airspeed; `dynPressureRatio` scales its density, 1 where it declares none.
- A surface named `stabilator` follows `heliSimStabTable`, by collective and airspeed, its speeds in its
  first row. `wingVariables` checks it and keeps it on the surface, as the SQF does. Its trailing edges turn about
  its leading edge by its incidence, and it is cut and grouped again each frame.
- A wing whose name starts with a lost part's goes with it: `verticalFinUpper` with the fin.
- The stabilator's position is `Heli.stabilatorPosition`. Animating it is the sim's.

### 3.13 Core's rigid body, and the frame

- A pack's `useCoreRigidBody = 1` has Core move and turn the aircraft itself in flight, as 1.6's
  SQF does; off, the sim's physics does. `rigidBodyVariables` takes its tensor from `inertia[]` and
  `inertiaProducts[]`, in `fn_coreConfig`'s order - where `massVariables` will sit, before the
  engines. Without them it is a config error, and the sim's physics moves the aircraft.
- `rigidBodyUpdate` runs once a frame, after every force of the frame: the forces over the mass
  and gravity, the moments through the tensor, the attitude turned by the rates, the position moved
  on - Padfield 3.1-3.6 and 3A.42, as `fn_rigidBodyUpdate`. The sim has the aircraft while it is
  held on its wheels, on the ground without wheels, and for `RIGID_BODY_CONTACT_TIME` after a
  contact; the frame it takes it back, Core starts from the sim's own position, velocity,
  attitude and rates.
- What the sim's commands give it: `Sim.posWorld` (`getPosWorld`, the model center), `Sim.posASL`
  (`getPosASL`, the point Arma places the aircraft by), `Sim.mass` (`getMass`), the attitude and
  rates `frameMotion` gives, and `Sim.epeContactStart`.
- What it writes - the SQF's `setVelocityTransformation` and `setAngularVelocity` - is kept for
  `coreRigidBody`: the `getPosASL` point, the velocity, forward and up, in Core's world axes, and
  the angular velocity in Arma's own sense, left-handed. On a frame it writes nothing it says so,
  and the sim's physics has the aircraft.
- A frame whose result is not a number is thrown away, the aircraft handed to the sim, and a line
  written with `diagLog`.
- `coreUpdate` has `fn_coreUpdate`'s idle gate: nobody aboard (`Sim.crewHasPlayer`), no engine but
  OFF, Nr at 0.01 or under, the APU and the battery bus off. Idle, it runs the frame clock and the
  rigid body only. `suspensionUpdate`, before the rigid body in both places, is marked where it
  goes; it is not ported.

### 3.14 The pilot's controls

Ported as far as the AH-6 needs them. `Input`, `Fmc`, `Trim` and `Actuator` on `Heli` hold the
SQF's variables of those groups, under the same names; `inputVariables`, `fmcVariables`,
`trimVariables` and `actuatorVariables` seed them, in `fn_coreConfig`'s order.

- What the sim gives, as it moves: each bind by its `CfgUserActions` name, an analog one 0..1 each way
  to `inputAnalogHandler`, a key's to `inputNonAnalogHandler`. Core keeps every scheme's binds apart
  (`ControlBinds`) and `inputRead` reads the scheme that has the axis, as the SQF. An aircraft not yet
  through `coreInit` takes nothing.
- **The hand-off is Core's, the same in both sims** (`fn_inputScheme`, `inputScheme`; the user,
  2026-12-24). The keys take an axis on a press or a release. A stick, pedal, lever or mouse takes it
  once it has moved `INPUT_TAKE_TRAVEL`, 0.01 of -1..1, from where it rested when another
  scheme last took the axis. The one that has it keeps it. Until then the entry decided it here, on any
  change at all: rudder pedals jittering by 0.004 took the pedals back from the keys and auto pedal
  within half a second (DCS flight log, 2026-12-24). Arma's binds only report a change of 0.01
  (`analogChangeThreshold`), so it did not show there.
- `inputControlHandle` takes `bmkhs_forceTrim` (pressed holds, released releases),
  `bmkhs_forceTrimPanic` (released, the trim back to centre) and `bmkhs_stickyInterrupt`, as
  `fn_inputControlHandle`. Any other name does nothing yet.
- Whether the player is at the controls is the sim's: the game's focus, its menus, dialogs, map,
  inventory and Zeus, a loadout being applied, the frame after getting in, and freelook on the
  mouse's axes. What 1.6 reads then is the entry's to give (5).
- `inputUpdate` runs in `fn_coreUpdate`'s place, after the state group and before
  `stateAeroValues`. `inputRead` takes the axes through keyboard sticky and the mouse's
  sensitivity, and moves the collective keys' lever a quarter of its travel a second.
  `inputWrite` turns them into the control positions and what the rotors get:
  - Unsupplied hydraulics freeze the controls (`fltCtrlsSupplied`); the tail rotor's freeze too
    without its own supply or drive (`tailRtrSupplied`, `tailRtrDriven`). Hydraulic boost never
    freezes. The three are written by a pack's system components by name; unwritten, the SQF reads
    them true, and the DLL holds them true on `Heli` until the systems are ported.
  - The rate command is how the keyboard and the mouse fly: an input asks for a rate, and released
    the attitude is held. Its gains are the pack's `pidRateCommandPitch[]`, `pidRateCommandRoll[]`
    and `pidRateCommandYaw[]`, and the rate a held key asks is the rotors' `pitchRate`, `rollRate`
    and `yawRate`, a tap a quarter of it; one missing is a config error, and that axis does nothing.
  - Auto pedal is the feet of a player without HOTAS pedals: the heading held in the hover, the
    ground track on the nose accelerating low, the ball centred above 50 ft. Its gains are the
    pack's `pidAutoPedalHdg[]`, `pidAutoPedalNtt[]` and `pidAutoPedalAero[]`. In the hover a key's tap
    moves the heading held 1 degree. The foot moves with the collective by the
    pack's `autoPedalCollective[]`, on the skids too, fading out with forward speed. Its taxi regime is the wheels', and does
    not run until the suspension is ported.
  - The actuator: crisp where the FMC's SAS is available and that axis's channel is on, or where
    hydraulic boost is declared, switched on and its gate holds; otherwise the mechanical lag of
    the pack's `inputLagValue`. In 1.6 the lag shows only when the FMC has failed or is turned off.
  - What the rotors get is each control over its force trim, with the FMC's and the mixes'
    outputs (`inputToRotors`), held to -1 to 1. The input is the share of the travel from the trim to the stop, on
    pitch, roll and the pedals alike (`inputFromTrim`, 2026-12-29), so full input reaches the stop from any trim.
- Placed running in the air, `trimSeedRunning` starts the controls in trim. Where it was placed is
  the sim's, `Sim.placedInAir` (3.15): Core's own ground check reads a model origin above the skids
  as flying in DCS. Arma says no such thing, so the SQF keeps `stateOnGround`.
  - `trimSolve` finds the collective, and the cyclic and pedal trim, at which the lift along the
    world's vertical meets the weight and the three moments are nil, at the aircraft's own speed,
    attitude and air. Newton's method from mid collective, each control's effect found by moving it
    `TRIM_SOLVE_DELTA`, each step held to `TRIM_SOLVE_STEP_MAX` and to the control's travel
    (`python/dev/trim6.py`'s way). `trimForces` is one run of the flight model at a trim, with the
    torque it takes: the rotors' demand before its filter (`reqEngTorqueInstant`) and the
    drivetrain's drag, over the running engines' 100% torque.
  - Over the continuous torque, the engines' lowest first tier of `tqLimits[]` (`tqLimitsSe[]`
    single engine), the collective is halved toward the torque at that limit
    (`TRIM_SOLVE_BISECTIONS`) and the cyclic and pedal trimmed there with it held. The aircraft
    descends. That, or a trim the controls cannot reach, goes to the log: `Unable to trim at <kt>
    kt, <ft> ft. Trimmed to a flyable state: ...`.
  - The collective is set there, its actuator's lag with it, and held until the pilot's lever
    meets it (`collectivePickup`): within 0.03, or a keyboard collective's first key. The force
    trim is set to the cyclic and pedal trim, and auto pedal's foot on the pedal trim. What the
    rotors get is written again, for this frame's flight.
  - A trial run has the stabilator where its schedule puts it (`Trim.trimSolving`, the SQF's
    `bmkhs_trimSolving`), and the aircraft starts with it at the trim's.
  - On the ground the controls start at rest, and one run at the collective as it stands gives the
    torque. `trimSeedRunning` returns the torque and each rotor's demand either way. The DLL's
    trial runs have no control mixing until the FMC; the SQF's take it at the trial's collective.
- Not ported, each marked where it goes: auto taxi and its roll, and the weight on the wheels in
  auto pedal's foot - with the suspension; `fn_fmc`, `trimUpdate` and beep trim, the flight
  director, the attitude hold's `alwaysOn`, the holds' references `trimForceRelease` captures and
  the control mixes - with the FMC; the other actions; the network.

### 3.15 The DCS entry

`functions/dcs/`. A pack's EFM DLL hands each of DCS's EFM API calls (`wHumanCustomPhysicsAPI.h`)
to the `dcs*` export of the same name, `ed_fm_simulate` to `dcsSimulate`. At a start it also hands
over the path of its main declarations file. The entry turns what DCS gives into what Core reads of
a sim (3.3), and Core's forces and outputs into what DCS takes. Neither the EFM nor the entry holds
any of the flight model. DCS calls an EFM without an aircraft number, so the entry flies Core's
aircraft 0, `DCS_HELI`. The AH-6J's EFM is `dcs/AH-6J/EFM/` (3.16).

A start, then one frame:

| When | DCS calls | The entry |
|---|---|---|
| A start | `ed_fm_cold_start`, `_hot_start`, `_hot_start_in_air` | `dcsStart`: a new aircraft (`Heli{}`), the binds back to the keys, as `fn_eventGetIn`. The engine is off for a cold start, on for a hot one; placed in the air for `_hot_start_in_air` only. The flight log off (3.17). `coreInit` and `coreConfig` wait for the first frame |
| Between frames | `ed_fm_set_command` | `dcsSetCommand`: a bind, the engine switch, or a flight control action (below) |
| | `ed_fm_suspension_feedback` | `dcsSuspensionFeedback`: a gear carrying force puts the aircraft on the ground for the next frame |
| Before the frame | `ed_fm_set_surface`, `_set_atmosphere`, `_set_current_mass_state`, `_set_current_state`, `_set_current_state_body_axis` | Kept, in DCS's axes and units |
| The frame | `ed_fm_simulate(dt)` | `dcsSimulate`: the mission clock on by `dt`; `dcsSim` gives what DCS gave to `Sim`; on a start's first frame, `coreInit` and `coreConfig`, then the controls DCS gave before them; `coreUpdate`; `coreForces`, plain, turned into DCS's body axes; the contact cleared |
| After the frame | `ed_fm_add_local_force`, `_add_local_moment` | The frame's force, at the center of mass DCS gave, and its moment |
| | `ed_fm_get_param` | `dcsGetParam`: each rotor's rpm and integrity, and the gear down |

- What DCS gives, turned into Core's (`dcsSim`):
  - The motion goes through `frameMotion` (3.8) as `Game::dcs`: the position, velocity and angular
    velocity in DCS's world axes. Forward and up are the body's x and y axes turned by the
    orientation quaternion (`mathQuaternionRotate`). The rates are turned to Arma's sense (3.8).
  - `terrainHeightASL` is `ed_fm_set_surface`'s `h`. `pos.z`, the height above the ground and its
    objects, is the position's height less `h_obj`.
  - `pitch` and `bank` come from `ed_fm_set_current_state_body_axis`, in deg.
  - The air (3.7): `airGiven`; the temperature, K to deg C; the pressure, Pa to hPa; the density;
    and the wind in DCS's world axes, with its turbulence in it.
  - The mass (3.5): `massGiven`, the mass, and the center of mass in DCS's body axes. The moments
    of inertia are not used: DCS's rigid body moves the aircraft, so the pack declares
    `useCoreRigidBody = 0`.
  - `isTouchingGround` is true when a gear carried force since the last frame. `epeContactStart`
    is false.
  - `crewHasPlayer` and `currentPilotIsPlayer` are true: an EFM flies the player's own aircraft.
  - `isEngineOn` (3.9) is set by the start's type, then by Core's Engines Start and Stop commands.
  - `placedInAir` (3.14) is the start's type: `ed_fm_hot_start_in_air` only.
- The mission clock. `Mission.missionTime` is `CBA_missionTime`: `engineUpdate` times IDLE to FLY
  with it, and `rigidBodyUpdate` times its contact. DCS gives none, so `dcsSimulate` sums its frames.
  Under the sim's own air, nothing else of `Mission` is read.
- Start, then configure. `coreConfig` needs the sim's state in place (3.3): `environmentVariables`
  solves the air there, and `inputVariables` takes the heading. So `coreInit` and `coreConfig` run
  on the first `ed_fm_simulate` after a start, with DCS's state in. The pack's config errors are
  `coreConfigErrors(0)`.
- The controls come through `ed_fm_set_command` (`DcsCommand`, `dcs.h`). The entry passes each to
  Core's handler by its bind's name and decides nothing (3.14). What comes between a start and its
  first frame is kept and given to Core once it is up.

| Command | Number | What it does |
|---|---|---|
| DCS's pitch axis | 2001 | + aft; Core's pitch is minus it: `bmkhs_hotasGamepadPitchBackward`, `Forward` |
| DCS's roll axis | 2002 | + right; Core's roll is minus it: `bmkhs_hotasGamepadRollRight`, `Left` |
| DCS's rudder axis | 2003 | + right pedal, as Core's: `bmkhs_hotasPedalRight`, `Left` |
| DCS's collective axis | 2004 | -1 full up; the lever is (1 - value) / 2: `bmkhs_collectiveDn`, `Up` |
| Cyclic forward, backward, left, right | 20000-20003 | A key: 1 pressed, 0 released. The keys have that axis |
| Pedal left, right | 20004, 20005 | The same, for `kbGamepad` |
| Collective up, down | 20006, 20007 | Held; the keys have the collective |
| Force trim, its panic, the sticky interrupt | 20008-20010 | `inputControlHandle`: `bmkhs_forceTrim`, `bmkhs_forceTrimPanic`, `bmkhs_stickyInterrupt` |
| Engines Start, Engines Stop | 20011, 20012 | Pressed: `isEngineOn` on, or off |
| Flight Log | 20013 | Pressed: Core's Enable Flight Log on, or off (3.17) |

  A value that is not finite, or a command not listed, is ignored.
  The senses are the old AH-6J EFM's (`FlightControls.h`). 2001-2004 are DCS's own axis commands;
  20000 and up are Core's, for the pack's input Lua to bind - the AH-6J's keyboard and joystick files do
  (3.16). Until 2026-12-16 they were 10000 and up, the numbers the AH-6J's cockpit Lua gives its own.
- What goes out to DCS:
  - `ed_fm_add_local_force` is `coreForces`' force, plain (3.11), turned into DCS's body axes by
    `frameFromCore`, at the center of mass DCS gave. `ed_fm_add_local_moment` is its moment,
    right-handed.
  - `ed_fm_get_param`: DCS's propeller n is Core's rotor n, in the order the pack declares them.
    `ED_FM_PROPELLER_n_RPM` (8 + 100 n) is `coreRotorRpm`. `ED_FM_PROPELLER_n_INTEGRITY_FACTOR`
    (11 + 100 n) is 1 less the rotor's damage, and 1 for a rotor not declared. Every gear's post
    state (2002 + 10 n, n 0 to 10) is 1, down. Anything else is 0.
- `coreRotorRpm(heli, rotor)` is a rotor's speed this frame for any sim: the transmission's speed
  over the rotor's gear ratio, 0 when destroyed, as `simpleRotor` turns it
  (`SimpleRotorRuntime.rpm`). DCS's propeller rpm is this value.

### 3.16 The AH-6J in DCS

`dcs/AH-6J/`. Core replaces the AH-6J's flight model entirely (2). This folder is the minimum that
flies it: Core's DLL, a thin EFM, the declarations, and the mod's files that change with them -
`entry.lua`, the keyboard file and the cockpit's Lua. It goes over the AH-6J as installed, and its
README says how. The mod is 3.9 GB, 3.1 GB of it textures, so it is not in this repository.

The AH-6J is the mod folder `AH-6J Little Bird V1.4` (2). Its EFM is `EFM Source Code\FlightModel\`
(`AH6.vcxproj`, target `AH6J_LittleBird`, built into the mod's `bin\`). This section was first
written from V1.2, which has no `entry.lua`, nothing in `bin\` and none of the cockpit's device
files; V1.4 has them all. Between them, what this section takes is unchanged: `AH6.cpp`, the datums
in `Aero.h` (V1.4 adds a Pitt-Peters inflow), the aircraft Lua's `rotor_pos`, `tail_pos`, gear and
`rotor_RPM`, and the axes' binds.

V1.4's `entry.lua`: it loads `binaries = {'AH6J_LittleBird'}`, and its flight model is
`AH6J_LittleBird`, the centre of mass of the empty aircraft at the model's origin, `{0,0,0}`,
moments of inertia `{446, 979, 1219, 128}` kg m², and four skid contacts from
`AH6J_EFM_Ground.lua`. Kept here since 2026-12-16 with one line changed: the moments of inertia are
the OH-6A's, `{415, 934, 1186, 127}` (roll, yaw, pitch, product), NASA CR-3144 Fig. II-3b at 998 kg,
the tensor its tables are fitted on. DCS turns the aircraft with them.

What the old EFM did (`AH6.cpp`), who reads it, and where each stands:

| The old EFM | Read by | Now |
|---|---|---|
| A blade element main and tail rotor, fuselage and tails (`Aero`), with a level speed governor, G-load resistance, retreating blade stall, command assist and vortex ring | DCS, as forces | Core's flight model, the simple rotor |
| A force for each part through `ed_fm_add_local_force_component` and `_moment_component`; `ed_fm_add_local_force` empty | DCS | One force at the centre of mass and one moment, `ed_fm_add_local_force` and `_moment` (3.15) |
| The flight controls: axes 2001-2004, its own keys (3010-3033), trim nudge, force trim release, trim reset, force feedback on and off | The mod's binds | The axes, through Core's entry. Core's keys, force trim and engine commands, 20000-20012, bound in the input files (below). The old binds are out of them |
| The engine: N1, N2, TOT, oil, torque, starter, throttle, idle cutoff | `ed_fm_get_param`'s engine values - "engine sounds, heatblur", per its comment - and the cockpit | Core's engine runs. The cockpit gets N1, N2, TOT and torque (below). Oil and draw args 4 and 5 are not set, and the engine params read 0 |
| Fuel, a main tank and the Goliath aux, their mass through `ed_fm_change_mass` (DCS gives the dry mass: `FuelSystem.h` 66-71); `ed_fm_set_internal_fuel`, `_get_internal_fuel` and the rest | DCS's mass and fuel | Not in. The aircraft flies without its fuel's mass |
| The electrics - battery, generator, inverter - `DC_POWER_AVAIL`, `DC_Bus_Voltage` and `AC_115_Bus_Voltage` | `DC_POWER_AVAIL`: the clock, radar altimeter, RPM display, torque display, RWR, external lights and weapons scripts. The volts: the J instruments, on at 20 V DC, their gyros at 100 V AC (`Avionics.lua` 143) | The EFM, from Core's buses (below). The electrics are not in |
| `PITCH_INPUT`, `ROLL_INPUT`, `PEDAL_INPUT`, `COLLECTIVE_INPUT` (`FlightControls.h` 161-164) | The control indicator (`ControlsIndicator_page.lua`) | The EFM, from `coreCtrlVis` (below) |
| `EFM_N2_RPM`, `EFM_NR_RPM`, `ENGINE_TOT`, `ENGINE_TRQ` (psi), N1 as args 320 and 321 | The N1, N2, NR, TOT and torque displays (`Avionics.lua` 212-226); N1 also the rotor's sound (`J_Rotor_Sound.lua` 65) | The EFM, from Core (below). N1 by name, `EFM_N1_RPM` |
| `N2_RPM`: the rotor's speed, whatever its name (`ModCompatibility.h` 11) | The hub's pose (`MH6_Hub.lua`), the blade flex, arg 512 (`EFM_Helper.lua`), and the RPM display, which `device_init.lua` does not draw | Gone: each reads `EFM_NR_RPM`, and the RPM display N2 and Nr each from its own (below) |
| `MH6_HUB_*` | The hub's animation (`MH6_Hub.lua`): the rotor's turn, the swashplate, blades and links | The EFM, from Core's values (below) |
| `MH6_INTERNAL_FUEL_KG`, the main tank (V1.4, `ModCompatibility.h`) | The fuel gauge (`Avionics.lua` 219) | Not set |
| `EFM_NR_RPM`, `V6_MR_TORQUE`, `V7_MR_INFLOW` | The rotor's sound (`J_Rotor_Sound.lua` 7), through V1.4's `bin\AH6J_AudioState.dll`, which the sound's Lua loads itself; it imports only `KERNEL32` | `EFM_NR_RPM` (below). The rotor's torque and inflow are not set: the load and slap read 0. The sound DLL stays as installed |
| Draw args: the stick, collective and pedals inside and out, the OAT needle | DCS | Not set |
| Stick force feedback: the trim's centre and spring | DCS | 0 |
| The head shake | DCS | Not exported |
| Damage and repair, immortal, unlimited fuel, the lighting device's commands, the rotor brake command | DCS, the cockpit | Not exported, not read |
| `ed_fm_make_balance`: false | DCS | Not exported (5) |
| `ED_FM_PROPELLER_0_RPM`, 1 for the tail - "necessary for rotor sound", to match the Lua's `rotor_RPM`, 477 - with the blade pitch and a tilt of -3 deg | DCS. Not the main rotor's turn: at 484 it did not turn (flown 2026-12-14) | `coreRotorRpm`: 484 governed. Pitch and tilt 0 |
| The gear post state, 1 for the four skid contacts | DCS | 1 for gears 0 to 10 |

Its own `lb_*` exports are called by no Lua in the mod.

The thin EFM, `EFM/AH6J_LittleBird.cpp`:

- Each `ed_fm_<name>` it exports hands its arguments to Core's `dcs<Name>` (3.15): the three
  starts, `set_surface`, `set_atmosphere`, `set_current_mass_state`, `set_current_state`,
  `set_current_state_body_axis`, `set_command`, `suspension_feedback`, `simulate`,
  `add_local_force`, `add_local_moment` and `get_param` - 14. `simulate` also publishes the
  cockpit's values and the hub (below). The rest of ED's API is not exported. DCS finds an export by its name; that it passes
  over one not exported is understood, not sourced.
- The exports are declared by ED's own header, `wHumanCustomPhysicsAPI_ImplementationDeclare.h`,
  its export macro set first, as ED's template declares its own: a signature that is not ED's does
  not build. The definitions are plain, as the template's. ED's headers are in `EFM/include/`,
  copied unchanged from DCS's `API\include\`, in its layout.
- Core's DLL is delay-loaded (`/DELAYLOAD`), and the delay-load hook loads it by its full path in
  the EFM's own folder (`LoadLibraryExW`, `LOAD_WITH_ALTERED_SEARCH_PATH`). Where Windows looks for
  an EFM's imports depends on how DCS loads the EFM, which is not sourced; a full path does not.
- The declarations are `HeliSim\bmkhs_ah6j_config.hpp` in the mod's folder, the parent of the
  EFM's, handed to Core at each start.
- Core's log: after each frame, `coreLog(0)`'s lines go to `HeliSim\bmkhs_core.log`, emptied at each
  start. It holds the flight log (3.17) and Core's errors, nothing else: no folder path, nothing
  personal, as players send it in (user, 2026-12-16). A config error names its file and line, not the
  folder (3.4). Empty, with the time of the start, is a flight with the flight log off and no errors.
- The project, `EFM/AH6J_LittleBird.vcxproj`: x64, v143, C++20, `/MD`, Unicode, `NOMINMAX` (as
  V1.4's, for `MH6HubAnimation.h`'s `std::max`). It references Core's project. Release builds into
  `dcs/AH-6J/bin/` and copies Core's DLL beside it. Its build folders are ignored (`.gitignore`).
- Core's DLL in the mod's `bin\` departs from 2's shared Core. Whether DCS loads a DLL from another
  mod's folder is open (5), and the minimum to fly needs Core found. The shared install is for
  after.
- The file name is the old EFM's, `AH6J_LittleBird`, the name V1.4's `entry.lua` loads, so it
  loads unchanged.

The rotor hub. V1.4's `MH6_Hub.lua` turns the model's rotor and moves its swashplate, blades and
links: once `MH6_HUB_FRAME` is even it reads the 209 `MH6_HUB_ARG_600..808` and `EFM_NR_RPM`, and
writes the model's args 600-808. The EFM gives them as V1.4's did (`ModCompatibility.h`
`PublishLittleBirdCockpit`), after each frame, through ED's cockpit parameters (`ccParametersAPI.h`):

- V1.4's `MH6HubAnimation.h`, unchanged, solves the pose: `animate(args, size, collective, pitch,
  roll, phase, pedal, rpm)`.
- Its inputs are Core's values, through `coreGetNumber` (3.2): the collective `bmkhs_fltCtrlCollOut`,
  pitch -`bmkhs_fltCtrlPitchOut`, roll -`bmkhs_fltCtrlRollOut`, pedal `bmkhs_fltCtrlYawOut`, phase
  -`bmkhs_rtrAzimuth`[0] / 360 turns, rpm `bmkhs_rtrRpm`. The signs turn Core's senses (+ forward,
  + left, + right) into the hub's (+ aft, + right, + right), at the call: V1.4 turned its own the
  same way (`AH6.cpp` 460-470, `FlightControls.h` 110-145, `ModCompatibility.h` 39-41). The main
  rotor is ccw, so its azimuth falls (`simpleRotor.cpp` 159) and the phase rises, as V1.4's.
- Each frame, after the cockpit's values (`EFM_NR_RPM` among them), in V1.4's order:
  `MH6_HUB_FRAME` odd, the 209 args, `MH6_HUB_VALID`, `MH6_HUB_FRAME` even.
- The handles are taken on the first frame, as V1.4's. Without `CockpitBase.dll` loaded - the check's
  driver - nothing is published.
- ED's cockpit header calls `GetModuleHandle` with a narrow string, which does not build in a Unicode
  project. The EFM points `GetModuleHandle` at `GetModuleHandleA` around its `#include` only; the
  header is unchanged.
- V1.4's other cockpit values - `AC_POWER_AVAIL`, which nothing in the mod reads,
  `MH6_INTERNAL_FUEL_KG`, draw args 4 and 5 - are not set (4, item 5).

The cockpit's values. Each frame, before the hub, `publishCockpit` hands the cockpit Core's values
through `coreGetNumber` (3.2), by name, in each display's units:

| Parameter | From Core |
|---|---|
| `PITCH_INPUT`, `ROLL_INPUT`, `PEDAL_INPUT` | `coreCtrlVis`'s pitch, -roll and pedal: the pilot's controls about their trim, as Arma's indicator reads them. + forward, + right, + right pedal |
| `HELISIM_TRIM_PITCH`, `_ROLL`, `_PEDAL`, `HELISIM_SAS_PITCH`, `_ROLL`, `_PEDAL` | `coreCtrlVis`'s trim, and the trim with what the SAS and the holds add, the same senses |
| `HELISIM_DEBUG_1` to `_15` | `dcsDebugWatch`'s lines as strings, the first the title: the debug window (`HeliSimDebug_page.lua`) |
| `COLLECTIVE_INPUT` | `coreCtrlVis`'s collective, 0..1 |
| `EFM_SLIP` | The trim ball: `bmkhs_aero_beta_g` over 0.15 g, the AH-64D's and the UH-60's full scale, held to -1..1. The model's ball, arg 905, moves 11 mm each way and goes left on + (`mh6j_cockpit_trimmed.edm`: local +y, which its node's matrix turns to DCS's -z). Core's + is acceleration right, which hangs the ball left, so the sign is Core's |
| `DC_POWER_AVAIL` | 1 while `bmkhs_dcBusOn` |
| `DC_Bus_Voltage`, `AC_115_Bus_Voltage` | 28 V while `bmkhs_dcBusOn` (V1.4's nominal, `ElectricSystem.h` 50), 115 V while `bmkhs_acBusOn`; 0 off |
| `EFM_N1_RPM`, `EFM_N2_RPM`, `EFM_NR_RPM` | `bmkhs_engPctNg`, `bmkhs_engPctNp` and `bmkhs_rtrRpm`, x 100 |
| `ENGINE_TOT` | `bmkhs_engTgt`, deg C |
| `ENGINE_TRQ` | `bmkhs_engPctTq` x 100: % torque, which the gauge reads as psi (user) |

N1 is a parameter, not V1.4's draw arg 320: ED's cockpit header has no way to set a draw arg, and the
mod's cockpit already runs by name - the EFM's parameters, `Avionics.lua`'s `J_*`, and
`mainpanel_init.lua`'s gauges onto the model's args (N1's needles 902 and 903). Args 318-321 and
411-426 were only V1.4's way to the Lua (`mainpanel_init.lua` 36). Each value to come goes the same
way (user).

The mod's Lua, changed and kept in `Cockpit/Scripts/` as the keyboard file is:

- `Systems/MH6_Hub.lua` and `Systems/EFM_Helper.lua`: the hub's pose and the blade flex read
  `EFM_NR_RPM`. V1.4's `N2_RPM` carried Nr; nothing sets it now.
- `RPM_Display/base_page.lua`: its N2 column reads `EFM_N2_RPM` and its Nr column `EFM_NR_RPM`. Not
  drawn: `device_init.lua` does not list it.
- `Systems/EFM_Helper.lua` also gives the EFM the two trim mode options, by name, as the cockpit loads
  (below). V1.4's force feedback command is out of it.
- `Systems/Avionics.lua`: the trim ball, `J_SLIP`, from `EFM_SLIP`.
- `Systems/Avionics.lua` and `Systems/J_Rotor_Sound.lua`: N1 from `EFM_N1_RPM`. With N1 and Nr the
  rotor's sound has its turbine whine, its start and its ETL transition (`J_Rotor_Sound_Logic.lua`
  12-54).

DCS's Lua (`bin\luae.exe`, 5.1.5) compiles each.

The keyboard file, `Input/keyboard/default.lua`: V1.4's, with the old EFM's binds taken out (below) and
Core's 13 flight control commands added, in "HeliSim
Flight Controls", by Arma's names (`CfgUserActions.hpp`) and keys (`CfgDefaultKeysPresets.hpp`). A
key sends 1 pressed, 0 released. Core's Flight Log is in "HeliSim Debug", unbound (user); it sends 1
pressed only, each press switching the log (3.17).

| Name | Key | Command |
|---|---|---|
| Keyboard Pitch Forward, Backward | W, S | 20000, 20001 |
| Keyboard Roll Left, Right | A, D | 20002, 20003 |
| Keyboard/Gamepad Pedal Left, Right | Q, E | 20004, 20005 |
| Keyboard Collective Up, Down | R, F | 20006, 20007 |
| Force Trim, Force Trim Reset, Sticky Control Interrupt | unbound, as Arma | 20008-20010 |
| Engines Start, Engines Stop | RShift+Home, RShift+End (DCS's own) | 20011, 20012 |
| Flight Log | unbound (user) | 20013 |

Arma's collective keys, LShift and LCtrl, are modifiers in DCS (`Config\Input\Aircrafts\modifiers.lua`),
so the collective is R and F (user). Each key was checked against the file's own entries: alone, none
of the eight is taken. DCS's Lua (`bin\luae.exe`, 5.1.5) compiles the file.

The joystick file, `Input/joystick/default.lua` (2026-12-16): V1.4's, with the same binds taken out and
Core's Force Trim, Force Trim Reset, Sticky Control Interrupt, Engines Start, Engines Stop and Flight
Log added, by the keyboard file's names and no button. DCS binds a command to a device only where that
device's file has it. The keyboard's own flight keys are not in it: a stick has the axes.

Taken out of both, "Systems" whole (user, 2026-12-16):

| V1.4's bind | Why |
|---|---|
| Starter Button, Throttle Idle Cutoff | Engines Start, Engines Stop |
| Force Trim Release, Cyclic Trim Reset | Force Trim, Force Trim Reset |
| Cyclic Trim Up, Down, Left, Right | Read by nothing: the old EFM's trim nudge |
| Throttle Up, Throttle Down, and the joystick's Throttle axis | Read by nothing: Core's governor holds the speed |
| Battery Switch, External Power Switch | They move the cockpit's switch only. Power is Core's buses. Their place is with the electrics, not in yet |

`command_defs.lua` and `EFM_Helper.lua` keep their side of them: the cockpit's clickable switches use it.

The special options, `Options/` (2026-12-16; the check box 2026-12-27): V1.4's three files, with two drop-downs and a check box
added, named as Core's settings are:

| Option | Choices | Cockpit parameter | Core's setting |
|---|---|---|---|
| Cyclic Trim Mode | Instant (0, default), Central Position (1) | `EFM_CYCLIC_CENTER_TRIM_MODE` | `bmkhs_cyclicCenterTrimMode` |
| Pedal Trim Mode | the same | `EFM_PEDAL_CENTER_TRIM_MODE` | `bmkhs_pedalCenterTrimMode` |
| Proportional Collective (keyboard) | a check box, on by default | `EFM_PROPORTIONAL_COLLECTIVE` | `bmkhs_proportionalCollective` |

- `EFM_Helper.lua` reads the options with `get_plugin_option_value` in `post_initialize` and sets the three
  parameters. The EFM reads them before each frame (`readOptions`) and gives them to Core with
  `coreSetSetting`. A change is taken the next time the cockpit loads.
- A setting never goes by `dispatch_action`: DCS's commands are its keys' (flown 2026-12-16, above).
- Central Position, as in Arma: a control past 5% at force trim's release is locked out until it is
  centered (`inputCenterTrimMode.cpp`, `inputWrite.cpp`). There is one lockout for both: it lifts when the
  cyclic and the pilot's own pedals are all within 5%, whichever of the two modes is on. The pedals are
  left out of it while auto pedal has them.
- "Remove Aiming Mark" is V1.4's. "Enable Cyclic Force Feedback" is too, marked [INOP]: nothing reads it.

Since 2026-12-24 the declarations, `HeliSim/`, are the Arma AH-6J pack's whole (`D:\bmkhs_ah6j` 0.1.0, its first fit, `fits/ah6j.txt`), in place
of the OH-6A's (user). Flown in DCS 2026-12-24 (user). Written by `dcsconfig.py`, which is on the `surface-moment` branch (`7c54e08`):

- Panels {0.000, -0.082, -0.516} m, 144 corners; pivots {+0.001, -0.814, +0.555} m, main {0.000, -0.019, 0.601}, tail {0.000, -4.900, 0.059}.
  FS 100 is y 0.082 and WL 49.6 is z 0.516 in that pack; its `boundingCenter` is {0.001, -0.732, 1.071}.
- `entry.lua`'s inertia is that pack's, {1154.1, 1592.7, 1575.2, 216.4}.
- `trim6.py`, 1,361 kg, 0 / 40 / 80 / 100 / 130 kt: the same as the Arma pack to the last digit. The DLLs are the 10:25 build, unchanged.

Fuel, 2026-12-24, flown in DCS 2026-12-25. DCS's mass has no fuel in it, and only the empty tank of a Goliath (V1.4's `FuelSystem.h`, from its own recordings), so
the aircraft flew 181 kg light, 363 with a full Goliath. `dcsSetInternalFuel` and `dcsSetExternalFuel` take what DCS loads; `dcsChangeMass` tells DCS of
it, at the pack's tanks (`fuelVariables`, `dcsFuelPlace`), and of what burns off; `dcsFuelBurn` takes the engine's flow, the Goliath's first, and
stops an engine with none; `dcsRelease` starts the next aircraft dry. The fuel file's arms move with the panels. Driven as DCS drives it: 885.3 kg dry
is 1,066.7 with 181.4 aboard and 1,248.1 with the Goliath, from the first frame, and the mass less the tanks stays 885.300 as it burns.

Ammunition, 2026-12-25, flown in DCS the same day. DCS weighs a round as its bullet: 1,230.6 kg worked out for two M134s with 2,000 rounds each and two LAU-68s,
1,230 read in DCS. `Weapons.lua` gives each gun's rounds left as `HELISIM_ROUNDS_<station>`, the EFM hands them to `dcsSetRounds`, and `dcsAmmoUpdate`
makes the rest of their weight a load `dcsChangeMass` tells DCS of, as it does fuel. `helisim_dcs.hpp` declares the guns, for DCS alone, and the height
of the model's origin on the skids, which the debug window's RALT is less. Whether DCS's `count` is a gun's rounds is to be seen in the window.
The GAU-19 is 81.6 kg, the user's, for the mod's 63 (`Weapons\AH6J_LittleBird_Weapons.lua`).

The weapons plank, 2026-12-25: 89.8 kg (`helisim_dcs.hpp` says from where). The mod shows it unless a mission takes it off, loadout or none, so its weight
goes by the draw argument, 310, not the loadout: `Weapons.lua` gives `HELISIM_PLANK`, the EFM `dcsSetEquipment`. The M134s carry 3,000 rounds for 2,000.

Ground effect is by the hub's height (CHANGELOG 1.6.2.0), so Arma's and DCS's different heights for the aircraft no longer matter to it.

What follows is how it was until then. The declarations were the OH-6A pack's flight model whole - `BradMicks-HeliSim-OH6A`
0.1.2, `f09827b`, its `bmkhs_oh6a_config.hpp` and `bmkhs_config/` (user, 2026-12-16). Its
`autoPedalLiftoff` -0.17 is `88f653b`'s, flown in DCS 2026-12-17. Its tail rows are the power curve's, neutral at 80 kt, copied and
installed 2026-12-23, flown the same day. The pack's retune of 2026-12-24, rotor tables on the user's pedal curve and
`autoPedalLiftoff` -0.58, is copied and installed; flown in Arma 2026-12-24, not logged in DCS. `autoPedalCollective[]`
{1.04, 20} replaces `autoPedalLiftoff` the same day, flown in both, not logged in DCS. The AH-6J keeps
no tuning of its own. Changed only:

- The panels and the rotors' pivots, moved onto the DCS model (below), with a line saying so.
- `useCoreRigidBody`, the OH-6A's 1, is left off: DCS moves the aircraft. `helisim_mass.hpp` keeps the
  inertia the OH-6A's, for the rig; DCS takes the same figures from `entry.lua` (above).
- The header.

Mass and fuel positions are not moved: Core takes DCS's mass, and fuel is not in.

Until 2026-12-16 they were the pack's 0.1.1.0 (`68f1164`), its speeds turned into 1.6's units, then the
AH-6J's own refit of it (`9da8d79`).

The frame. In Arma, a pack's rotor pivots are model space, and its panels Object Builder positions
less `boundingCenter` (`frameDeclaredPosition`; `python/dev/airframe.py` 19-23). In DCS they are
the DCS model's, from its origin: `armaBoundingCenter` is 0, DCS gives the centre of mass in the
model's axes (`ed_fm_set_current_mass_state`, `frameToCore`), and the force goes back about it.

- Each part goes to its own station. The DCS model's origin is the old EFM's CG datum, FS 100, WL 49.6,
  BL 0 (`Aero.h` 200-202). In the OH-6A pack, FS 100 is {y 0.740}: its station 0 is at 3.280 and 100 in
  is 2.540 m. WL 49.6 is {z 1.810}, its `comCorrection[]` (`helisim_mass.hpp`).
- So the panels take {0.000, -0.740, -1.810} m (right, forward, up): 112 fuselage corners and 12 wing
  corners.
- The pivots are measured from the OH-6A's `boundingCenter`, {0.003, -0.074, 2.365}
  (`python/dev/fits/oh6a.txt`), so they take the panels' shift plus it, {+0.003, -0.814, +0.555} m: the
  main {0.000, -0.019, 0.601}, the tail {0.000, -4.600, 0.009}. Every part keeps its place from every
  other, as the OH-6A pack has it.
- The main hub is then {0.000, 0.000, 0.958}, on the mast line and 0.11 m above the DCS model's drawn
  hub, WL 83 (0.848; `Aero.h` 206-207).
- The old EFM's tail rotor is 4.877 m aft of the mast and 0.732 m below the hub (FS 292, WL 54.17;
  `Aero.h` 253-255). The OH-6A's is 4.600 m aft and 0.949 m below.
- The centre of mass is DCS's (3.5, 3.15). V1.4's `entry.lua` puts the empty aircraft's at the model's
  origin, FS 100: inside the OH-6A's limits, FS 96.9 to 103.9. An air start's trim (3.14) is solved
  about the one DCS gives.

The checks below of 2026-12-12 to 2026-12-14 are of the declarations as they were then.

The check (2026-12-12): `efm_check`, a driver that loads `bin\AH6J_LittleBird.dll` as DCS does
(`LoadLibraryEx`, each export by name) and runs it beside Core's DCS entry compiled into the
driver, the same frames to both, on a copy of `dcs/AH-6J`:

- Core is not loaded before the first call, then is loaded from the mod's `bin\`.
- Four starts of 1,500 frames at 0.006 s, 998 kg, the centre of mass at the origin, sea level air,
  the four axes moving: hot in the air at 200 m, hovering and at 30 m/s; hot on the skids; cold on
  the skids. The force, moment, force point and rotor rpm through the EFM and through the entry:
  identical, every frame.
- Frame 1 in DCS's body axes: hovering, force {1.5, 9,786.4, 272.9} N against the weight,
  9,786 N, moment 0.0; at 30 m/s, {-462.2, 9,786.4, 207.3} N. The rotor at 9 s: 484.2, 484.1 and
  484.3 rpm hot, 0 cold.
- The log at each start: the start's line and the three missing rate command rows.

The trim, by a driver giving the declarations to Core directly, `armaBoundingCenter` 0 as in DCS:
998 kg, 200 m, level, sea level air.

| Centre of mass | Speed | Collective | Torque | Moments left |
|---|---|---|---|---|
| The OH-6A fit's, moved with the pivots, {0.054, 0.123, -0.223} | 0 | 0.6866 | 62.6% | 0.00 |
| | 30 m/s, 58 kt | 0.2673 | 26.3% | 0.14 N m at most |
| | 60 m/s, 117 kt | 0.3539 | 33.7% | 0.00 |
| The DCS model's origin | 0 | 0.6865 | 62.6% | 0.00 |
| | 30 m/s | 0.2673 | 26.3% | 0.00 |
| | 60 m/s | 0.3538 | 33.7% | 0.00 |

The hover is the fit record's, 0.686 and 62%. With the declarations as copied, before their speeds
were converted, the same driver gives the OH-6A pack's own trims exactly (session log): the move
onto the DCS model changes nothing. A forced 5 m/s descent from the hover, the collective full
down, 10 s: Nr 1.47; 21.4 with `autoTorque` as copied.

Installed on this computer (2026-12-13): `Saved Games\DCS\Mods\aircraft\AH-6J Little Bird`, V1.4
copied whole (519 files, each the same as V1.4's), then this folder over it as its README says.
The old EFM's `AH6J_LittleBird.dll`, `.pdb`, `.lib` and `.exp` are in
`Saved Games\DCS\AH-6J-backup\bin\`; `AH6J_AudioState.dll` stays in `bin\`. `efm_check` run again on
a copy of the installed `bin\` and `HeliSim\` under `...\space test\Saved Games\AH-6J Little Bird`:
passed, identical every frame, Core loaded from that `bin\`, the declarations read by their full
path.

The check (2026-12-14, stage A): a driver loading a copy of `bin\` and `HeliSim\` as DCS does, 0.006 s
frames, 998 kg (weight 9,786 N), sea level air, the aircraft held still. Run without a cockpit, and
with a stand-in `CockpitBase.dll` that records what the EFM writes. Passed:

| What | Measured |
|---|---|
| Hot start on the skids, 9 s, no input | Lift 1,490 N on frame 1, 1,575 N at most (0.16 of the weight); collective 0 |
| Hot start in the air, frame 1 | Lift 9,786 N (1.000); collective 0.6865 |
| Pitch forward, back, 1 s | Pitch moment -31,233, +29,855 N m (nose down, up) |
| Roll left, right | -16,019, +16,517 N m (left, right) |
| Pedal left, right | Yaw moment +21,906, -21,988 N m (nose left, right) |
| Collective up, down, 1.002 s | The lever +0.2505, -0.2505, against 0.25 a second |
| Main rotor azimuth | -17.78 deg a frame, ccw at Nr x 484 rpm: -17.78 |
| `coreGetNumber` | Case ignored; an index out of range, a single value's index 1 and an unknown name read 0; the unknown name logged once |
| Config errors | None |
| The hub, through the stand-in | Each frame `N2_RPM`, frame odd, 209 args, valid 1, frame even; the frame 2 a frame. Pitch out +1 as `STICK_PITCH` -1, roll +0.9966 as `STICK_ROLL` -0.9966, yaw +0.612 as `PEDAL` +0.612, `COLLECTIVE` 0.6865, `SPIN` -azimuth/360, `N2_RPM` 101.5 at Nr 1.015 |
| Without a cockpit | Nothing published; the rest as above |
| The EFM's exports | The same 14 |

Nr 1.8 s into the air start: 1.020 against `npFly` 1.00.

Installed (2026-12-14): the new `bin\` DLLs, `HeliSim\` and `Input\keyboard\default.lua` over the
2026-12-13 install. `EFM Source Code\` deleted from the installed mod and `Saved Games\DCS\AH-6J-backup\`
deleted: the V1.4 download, `D:\AH-6J Little Bird V1.4`, holds both, the same files.

### 3.17 The flight log

`functions/debug/debugFlightLog.cpp`, ported from `fn_debugFlightLog.sqf`: the flight 10 times a
second of mission time as `BMKHSLOG` rows under a `BMKHSLOG_HDR` header, written through `diagLog`,
so each sim puts them in its own log - DCS's EFM in the mod's `HeliSim\bmkhs_core.log`.
`python/dev/flightlog.py <file>` reads them as it reads an RPT.

- The switch is Core's `Settings::flightLog`, Arma's Enable Flight Log, off by default. In DCS the
  pack's Flight Log bind, `DcsCommand::flightLog` (20013), switches it at each press.
  Each start, `dcsStart`, puts it off. A header is written each
  time it comes on, as in the SQF.
- The columns are the SQF's, in its order. A column whose state Core does not keep is blank: `id`
  and `type`, Arma's; `altAv`, `hdgAv`, `fdAv` and the hold sub-modes, the FMC not ported; auto
  taxi; the flight director; `engTqTimer`; `bc`; `fps` and the frame cost (below). The flight
  director's targets, the damage roles and the systems' variables add columns as the SQF builds
  them, none until those groups are ported.
- Each scheme's own input is Core's for the axis that scheme has, blank for the others: Core is
  given the axis that has it only (3.14). `pedalInL` and `pedalInR` are Core's pedal split by its
  sense, so both keys held reads 0 and 0.
- `forces`: while the log is on, each force generator adds its rows to `Heli::dbgForces`, by the
  SQF's names - `aeroSurfaceAddForce` a row an element under its surface's label (`fuse front`,
  `fuse side`, `fuse top`, `wing N`), `simpleRotor` its blades' lift and drag, its side force and
  its imbalance (`main0`, `tail1`). `coreUpdate` empties them at the start of each frame. The trim's
  runs are on a copy of the aircraft (`trimForces`), so none of theirs reach the log.
- A row is one line. The SQF splits rows over 900 characters only because the RPT cuts long lines;
  `flightlog.py` reads either.

The check (2026-12-14): a scratch driver through the DCS entry, the AH-6J's declarations, 80 kt,
0.006 s frames, the log switched on, off, on, then a new start. The header written each time it came
on, the on and off lines, off after the new start; 36 rows, 24 and 12, two tables of 116 columns,
every row read back by `flightlog.py` against its header. Over 600 frames each frame's rows summed
to the force and moment Core hands DCS: worst difference 0.000000 N and 0.000000 N m.

### 3.18 The Arma entry - a test

`feature/arma-dll`. The flying path was flown on the AH-6J 2026-12-25 to 81 kt, switched in the hover and at 80 kt: "working great". The user's question: is the DLL faster in Arma than the SQF. So both are there, and one key switches
them in flight: Core: SQF / DLL (`bmkhs_coreToggle`, End), which flips the setting Core (`bmkhs_useDll`, Testing). `fn_coreUpdate` sees the change
at its next frame.

- **Which aircraft:** every conventional one with the Simple rotor flies whole on the DLL: systems, switches, FMC, fuel, weight, damage and wheels
  among it. A tandem stays on the SQF, and `fn_dllSwitch` says why.
- **The frame** (`fn_dllUpdate`, in the place of `fn_coreUpdate`'s from the environment to the rigid body). The SQF keeps what only it can do: reading
  the controls (`fn_inputRead`), the rays that find the ground under each wheel, placing the aircraft on its wheels once (`fn_suspensionPlace`), the
  effects and the displays. One `update` call flies the rest, and the SQF writes the answer to the aircraft: where it is, its weight, its fuel, its
  hitpoints, Arma's engine, the gear and the stabilator.
- **A pack's names** (`functions/var`). A gate, a switch and a display name a variable, `bmkhs_dcBusOn`. In the DLL that name is Core's own field
  (`BoundVar`) or a value kept by name (`Heli::vars`), one or the other, in any case of letters. What a pack names in a gate and Core does not write
  is declared too (`varSeedGates`), so the entry knows to pass it on.
- **Only what has changed crosses, both ways.** Out, the answer names each variable by its place in the aircraft's list (`armaNames`,
  `armaChanges`, `fn_dllApply`). In, `fn_dllTell` compares and sends the hitpoints, what is aboard, the limits, the waypoint, and any variable a pack
  has written over what the DLL last gave: a fire handle on the APU button is seen as the SQF's `controlsUpdate` sees it. An answer Arma has no room
  for goes on in the next.
- **The functions packs call** pass through where the aircraft is on the DLL: `controlSet`, `fuelSet`, `inputControlHandle`, the director's targets.
  `massUpdate` does nothing there. No pack changes.
- **What Arma sends is text, six figures a number.** A map position goes as its whole meters and the rest apart (`fn_dllState`). While Core's rigid
  body has the aircraft the DLL keeps its own position, so nothing is rounded frame to frame.
- **The binds stay in Arma.** `fn_inputRead` reads them and the DLL is sent the finished input, so the DLL's own binds (`pitchBinds`, `pedalBinds`...) are filled in DCS only and read 0
  in Arma. Nothing past `inputRead` may read them. Auto pedal did, and the pedal keys did nothing on the DLL in Arma until 2026-12-26: it needs the pedal before mouse sensitivity,
  so `inputPedalBind` is read once, in `inputRead` or `fn_inputRead`, and sent. A number added to what Arma sends goes in `fn_dllState` and `armaState` at the same place, with
  `STATE_COUNT` one up: a count that does not match is refused.
- **An aircraft's number is wiped before anything is told of it** (`fn_dllStart`, the call `new`). Arma keeps the DLL loaded into the next mission, where the SQF numbers its aircraft from 1
  again. `config` starts the aircraft afresh but keeps the damage, the load and the variables it was told ahead of it, so without the wipe the last mission's variables came through: its
  empty reservoirs, 2026-12-27. DCS wipes its one aircraft in `dcsStart`.
- **The declarations** come from the game's config, written out as a pack writes them (`fn_dllConfigText`), and go through the DLL's own reader.
- **The running state is one list** (`functions/net/carry.h`: each group's `Carried`, and the loops), for a switch between the SQF and the DLL. Core's
  rigid body is in it: taking the aircraft again from Arma, as it first did, lost 47 fpm a switch (flown 2026-12-25). Not carried: the director's one
  second blend, the speed hold's last pitch, and the clocks of the engine's time limits, which start again.
- **Multiplayer** (`functions/net`). Core packs the state itself, for Arma and DCS alike: `coreNetSend` fills one packet, `coreNetReceive` takes it.
  Bit by bit: a truth is a bit with one ahead of it for its kind, a choice as many as it has places for, a number as its range and step need, and one
  outside its range goes whole, so nothing is cut off. `netState` is the one list, read and written by the same lines. Each packet is whole, so a
  late or missed one is put right by the next, and carries a number made from the aircraft's lists: another pack's or Core's is not read. In Arma it
  is the text of `bmkhs_netState`, six bits a letter, ten times a second. The SQF never decodes it (the user, 2026-12-25): each machine's own DLL
  does. So SQF or DLL is one setting for the whole game, and the SQF's network code is as it was. The AH-64D's packet is about 410 bytes, the AH-6J's 260.
  How a DCS mod sends its own bytes between players is not known yet.
- **Measured by the flight log:** `core` says which flew, `coreMs` is Core's whole frame, and `dllPackMs`, `dllCallMs` and `dllUnpackMs` are the
  call's parts, all inside `enginesMs`.
- **What it is worth,** the AH-6J's flight logs of 2026-12-25 (09-23-28 and 09-32-36), means a frame, SQF against DLL: under 40 kt 7.9 to 2.9 ms and 36 to
  50 fps; at 80 kt 10.5 to 4.3 ms and 27 to 34 fps. The call is about 0.3 ms of it, 0.6 at 80 kt. The views were not the same, so the times are to be trusted before the fps.
- **Arma's side** (BI's callExtension page): the file is `bmkhs_helisim_core_x64.dll` in Core's mod folder, the answer 10,240 bytes at most, an
  extension BattlEye does not list is blocked. Core's answer is about 1,000 bytes here.
- **The flight model alone on the DLL,** a step on the way and since removed, flown on the AH-64D 2026-12-25 to 60 kt: in the air under 40 kt (log
  09-56-30) the flight model went from 3.31 to 0.26 ms a frame and Core from 10.4 to 7.4.
- **The whole port, flown on the AH-64D 2026-12-25** to 63 kt (log 10-36-36), no script errors: Core 10.7 ms a frame on the SQF and 2.3 on the
  DLL on the ground; 1.9 on the DLL in the air, against the SQF's 10.4 there in the flight before. The holds, a switch in the air and multiplayer were
  not in that flight.
- **The stick, and the keys in pitch, roll and pedals, flown on the DLL on the AH-64D 2026-12-26** (logs 11-33-50 and 12-48-45), auto pedal in the hover and nose-to-tail with them.
- **Checked outside Arma before it,** by a script calling the DLL as Arma does with the AH-64D's own declarations:
  a cold start on the battery, the APU and both engines to a hover at 94% torque; the APU button forced off from outside; the lever refused with the
  rotor brake on; a tank fitted, taken out and holed; the battery broken and repaired; a switch in flight, 0.0000 m apart five seconds on; a packet
  read back right, and the next owner carrying on from it. A frame is 0.14 ms.
- **The flying path, checked outside Arma,** called with Arma's text: starts in trim in the air at 48.8% torque and 1,361 kg; a switch in forward flight, five seconds
  on, has torque, Nr, trims and attitude the same as the aircraft that did not switch, 0.27 m apart. The DLL's own time is 0.015 ms a frame.

`bmkhs_helisim_core_x64.dll` at the repository's root is `helisim_dll`'s Release build, copied by hand after each one. The DCS AH-6J's is as flown.

## 4. Work, in order
1. DLL skeleton - the project and the three exports. DONE.
2. Declaration reader - `class BMKHS_HeliSim` from the `.hpp` files. Checked by loading the OH-6A
   pack. DONE - and against HEMTT's parse of all seven packs.
3. The flying path, in `fn_coreUpdate`'s order: environment, state, mass, engine, transmission,
   simple rotor, fuselage, wings. Each checked against the SQF before the next. Done so far: the
   frame time, the environment, the state group, the mass as a sim gives it, the engine - its
   config, PID, starter, governor, four stages, `turboShaftEngine` and `engineUpdate` - the
   drivetrain - the rotors' declarations and torque, the transmission and Nr - the simple
   rotor, with its forces, the airfoils, the fuselage and the wings - and 1.6's aero surfaces and
   Core's rigid body - and the pilot's controls as far as the AH-6 needs them. DONE, but for what
   it waits on from item 7: the rest of the controls, fuel, damage and Core's own mass.
4. AH-6J pack for DCS: its declarations and a thin EFM DLL that calls Core. Core's DCS entry and
   `coreRotorRpm` (3.15): DONE. The running start without systems (3.9), its controls in trim in
   the air (3.14): DONE. The minimum that flies it - the thin EFM, Core beside it, the OH-6A pack's
   declarations moved onto the DCS model (3.16): flown 2026-12-14 (session log). Stage A -
   keyboard flight, the start's place, the rate command rows, the rotor hub (3.16): BUILT, checked
   by a driver, installed; to fly. Next, the engine started at the trim's power, TGT checked. Then
   the running start with systems, on the same first-frame read: the systems' switches, buses, APU
   and hydraulics placed as running.
5. Its cockpit, from what Core publishes. Core hands DCS what the AH-6J's cockpit and model read of
   the old EFM (3.16), each value through `coreGetNumber` (3.2): `DC_POWER_AVAIL`, the stick,
   collective and pedal draw args, the fuel gauge's `MH6_INTERNAL_FUEL_KG`, the rotor sound's
   `EFM_NR_RPM`, `V6_MR_TORQUE` and `V7_MR_INFLOW`, the engine's values for its sound and heat blur,
   and stick force feedback - the cockpit's values through ED's cockpit parameters, as the hub's
   are. The hub's `MH6_HUB_*`, and the binds for Core's commands 10000-10012: DONE (stage A). The
   control indicator, `DC_POWER_AVAIL` and the bus volts, N1, N2, Nr, TOT and torque, each by name,
   and the mod's Lua reading Nr as `EFM_NR_RPM`: DONE (flown 2026-12-14). Next, by name the same
   way: oil temperature (not in Core) and pressure (Core's is a gauge fraction), fuel, the caution
   lamps from Core's failures, the rotor's torque and inflow for its sound. The rotor's rpm against
   the Lua's `rotor_RPM`, 477 against Core's 484, for its sound.
6. The rest of the old EFM's work, from Core: fuel - its mass through `ed_fm_change_mass`, and
   DCS's fuel calls - the electrics, lights, damage and repair, the rotor brake and the shake. The
   old flight model is out of the flight already (3.16); its source stays in the mod's folder.
7. The rest of Core - systems, FMC, damage - then the Arma and Unity entries.

## 5. Open

- `heli` is a number the caller passes, as the SQF is passed `_heli`. To confirm.
- A pack with variants picks its declarations by vehicle class in Arma - the H-60's seat macros,
  the Bo 105's `BO105_SWOOPER`. The reader takes one file, and no defines from the caller yet.
- `"true" configClasses` in the SQF: whether Arma lists the classes a class inherits. Not yet
  sourced. `fuselageVariables` takes the classes `FuselagePanels` itself declares, in the order
  written; no pack inherits one.
- `Frame.armaBoundingCenter` is Arma's. A DCS model has its own origin, so what a pack's panel and
  rotor positions are measured from in DCS is the AH-6J pack's to settle. Settled: from the DCS
  model's origin, `armaBoundingCenter` 0 (3.16).
- The rig's `get_area` holds a negative product at 0 where the SQF takes its root. No element of
  the seven packs gives one: the DLL's outputs in the stage 2 check hold no NaN.
- The rig's stabilator is taken as arrived; the check adds `fn_wing`'s travel toward it over one
  frame.
- The five packs not yet at 1.6 - AH-1G, Bo 105, EC665, MH-47G, OH-6A - declare no `coefTable` on
  their top and side fuselage sets, so those sets make no force in the DLL: an empty table reads as
  0. The SQF's result there - `[] select -1` in `fn_mathLinearInterp` - is not sourced.
- Those five packs also write their rotor tables' header row in m/s and `autoTorque` per m/s. 1.6
  reads both as kt and fpm, and the DLL with it, so their rotors are not as fitted until the packs
  are brought to 1.6's units. The AH-1G's rotors are the OH-6A's, a placeholder its pack marks.
  The OH-6A is at 1.6's units and has its `coefTable`s since 0.1.2, which the AH-6J takes (3.16).
- The rig's lift delta (`forces.py` `simple_rotor_get_lift_coef_delta`) has no cyclic fade, and
  its `simple_rotor` takes the rotation rates whether or not the rigid body is active. The stage 3
  check adds both from the SQF.
- A fuselage set with no panels has no element in the DLL; the SQF's `fn_aeroSurfaceGroup` divides
  by its area, 0. Not sourced. No pack declares one.
- A surface facing none of the six has no elements in the DLL; the SQF's `find` gives -1 and
  `select -1`. Not sourced. Every pack's facing is one of the six.
- `aeroSurfaceAddForce`'s label names the surface's rows in the flight log's `forces` (3.17). The
  elements' debug lines are not ported - the debug is Arma's drawing.
- Names are matched without regard to case, as Arma is understood to. Not yet sourced.
- The path given to `coreConfig` is read in the system's code page.
- `fn_stateVelocities` turns the wind into model space by heading alone and drops its vertical part.
  Arma's wind is level; DCS's is not. Ported as it is - to settle with the DCS entry.
- The engine count is the pack's `numEngines`. The SQF counts the engine hitpoints first, where an
  airframe has them; that comes with the damage group. Every pack declares `numEngines`.
- The OH-6A pack's governor `pid[]` ends in 0.0750 - the integral's clamp as it was before 1.6.
  Since `63528e7` the fourth value is the limit in output units, and the AH-64D's became 3.0
  (0.075 x ki 40). Read by 1.6 as it stands, the T63's integral sits on its limit and governed Np
  holds 1.1 to 1.3% low in the check's runs; at 3.0 it holds 1.0000. The AH-1G pack has the same
  value. The AH-6J had 3.0 until 2026-12-16; it takes the OH-6A's 0.0750 with the rest (3.16).
- A gate entry can also name a variable on the aircraft - `"bmkhs_ignitionOn"`, a control's
  `bmkhs_<variableName>On`. The DLL keeps typed fields and reads nothing by name yet, so such an
  entry does not hold - even one naming a variable Core sets, `bmkhs_dcBusOn` or `bmkhs_pneuAvail`,
  which holds in the SQF. Only the AH-64D and UH-60, both `useSystems = 1`, declare one. `engineVariables` says so for
  an engine that declares a gate. How a name reaches a field is to settle with the controls and
  systems.
- What is read of groups not ported yet are fields on `Heli`, started as those groups seed them:
  `rotorBrakeVal`, and the systems' `fltCtrlsSupplied`, `tailRtrSupplied` and `tailRtrDriven`,
  true. Nothing writes them yet. Each moves in with its group.
- `coreForces` hands the moment out right-handed, in Core's axes. The SQF hands Arma's `addTorque`
  the moment turned round (`fn_utilAddForce.sqf` 17: "addTorque is world space and left-handed").
  That turn, and the world axes, are the Arma entry's.
- `rotorEffects`, the rotor's sounds and shake, is the sim's and is not ported. Nor are FM
  debugging's lines and drawing, `BMKHS_FM_DEBUG`, or the forces readout window. The force rows
  `BMKHS_FORCES_DEBUG` gathers are ported, for the flight log (3.17).
- Placed running in the air, the engine starts at idle Ng with the controls in trim, so Nr droops
  (0.911 in the OH-6A's 998 kg hover) while the governor brings it up, and torque reaches 105 to
  111% doing so. The engine started at the trim's power, its TGT checked against its limits, is next (4).
- The collective is taken when the lever comes within 0.03 of it, so it can step up to 0.03 then.
- The SQF's trim solve runs the flight model 16 to 88 times on the aircraft's first frame. Its cost
  in Arma is not measured. `fn_wing` animates the stabilator in each run (`animate` is global);
  the frame's own run sets it after.
- The BET rotor's trim solve: placed running in the air, its engines idle, as in the SQF. Its azimuth is worked out, not read off the model.
  `coreUpdateFlightModel` runs the simple rotor, and `environment` takes the wind and gust as the
  SQF does for the simple rotor.
- The rig's rotor has no cyclic fade, ground effect, failed blades or LCT actuator. Those are
  checked against the SQF written again in Python.
- How DCS's own damage reaches `Sim.hitPointDamage` and the roles a pack declares is the DCS
  entry's and the damage group's to say.
- Slowing under drivetrain drag, `transmissionUpdate` can step a frame below 0 rpm before it is
  held at 0. The SQF's, ported as it is.
- The rig's transmission has no rotor brake. Those lines are checked against the SQF written again
  in Python, and by hand.
- A row key in a grid's error line is written with `%g`. How Arma's `format` writes a number is
  not sourced.
- `engineFuelAvail` and `engineDamage` wait for the fuel and damage groups; `engineUpdate` marks
  where each runs. `engFuelAvail`, `engFailed`, `engOilHealth` and `engClutchSlip` stay as seeded
  until then, so no engine starves and no fuel is drawn. The damage ladder's own state is not
  seeded.
- Without systems `engineUpdate` moves each power lever's control as it moves the lever
  (`controlSet`), so the cockpit lever travels. That waits for the controls.
- In DCS, `Sim.isEngineOn` is the start's type, then Core's Engines Start and Stop commands (3.15).
- With systems and none ported, bleed air is seeded off and no gate holds, so a pack with
  `useSystems = 1` does not start in the DLL yet.
- The temporary `GOVDIAG` and `GTDIAG` log lines are not carried over, nor `_state`, which only
  they read.
- The rig is older than the SQF in two lines: its `pid_create` keeps the fourth value as the clamp
  (the SQF divides it by ki since `63528e7`), and its torque gauge has no freewheel grip
  (`8b00be6`). The check writes both as the SQF has them before comparing. The rig itself is
  unchanged.
- `BIS_fnc_clamp` with its limits the wrong way round - a negative ki or limit - and
  `linearConversion` between two equal ends: what Arma gives is not sourced. No pack declares
  either.
- The suspension is not ported. `Suspension` holds only what the state group reads, started as an
  aircraft with no wheels.
- The DCS entry sets `Sim` and `Mission.missionTime` (3.15). Of `Settings`, a DCS player sets the flight
  log, by its bind, and the two center trim modes, by the special options (3.16). The rest, auto pedal
  among them, are at their defaults. How a DCS player sets those is open.
- `BMKHS_FM_DEBUG`, `BMKHS_FORCES_DEBUG` (`core.hpp`) and `NET_STATE_VARS` (`netState.hpp`) are SQF
  expressions, not constants. Left as they are; the C++ does not use them.
- The header changes of 3.6 are checked with HEMTT and a C++ compile. Not yet run in Arma.
- The AH-64D pack's copy of `fuel.hpp` still has `(20/60)`. Same value in SQF; it comes across at
  that pack's next refresh from Core.
- Two packs built against different Core versions: Windows gives a second load of a DLL the one
  already loaded under that name.
- Whether DCS loads a shared DLL from another mod's folder. To test in DCS. Until then the AH-6J
  carries Core in its own `bin\` (3.16).
- Arma's limits on `callExtension` - buffer size, argument count, cost per frame. Not yet sourced.
- Pack positions are measured from the Arma model's origin; a DCS model has its own. The AH-6J's
  are moved onto its DCS model (3.16).
- 1.6 requires `pidRateCommandPitch[]`, `pidRateCommandRoll[]` and `pidRateCommandYaw[]`; without
  them the keyboard and the mouse do not fly. 1.6.2 requires `pitchRate`, `rollRate` and
  `yawRate` in the rotors with them, and `autoPedalCollective[]` on skids. The AH-6J declares the OH-6A's (3.16).
- `frameMotion` gives `Sim.posWorld` and `Sim.posASL` the same point, the game's position: only
  Arma places an aircraft by a second point on the gear animation. The Arma entry gives its
  `getPosASL` apart.
- A rate that is not a number: the DLL's clamp keeps it, and the frame is thrown away. What
  Arma's `max` and `min` give for one is not sourced. The stage 5 check drew a not-a-number force,
  which both throw away.
- The angular velocity `coreRigidBody` hands out is in Arma's own sense, left-handed, as the SQF
  writes it. DCS's and Unity's are the entries' to turn.
- Messages the SQF writes about Arma's physics - the rigid body's config error and its discard
  line - name the sim's.
- `fn_coreUpdate`'s frame cost tally (`diag_tickTime`, for the flight log) is not ported: the
  flight log's `fps` and frame cost columns are blank (3.17).

The 1.6 line check (2026-12-12) - what is the sim's, the entries', or waits on a group:

- Paused and mission start are the sim's: it does not call `coreUpdate` then (`fn_coreUpdate.sqf`
  22). `fn_coreUpdate`'s and `fn_coreConfig`'s calls not ported are marked where they go.
- `fn_eventPreInit` seeds the weather every mission; the DLL once, when it loads. A game that keeps
  the DLL loaded into a second mission flies the last one's weather until it solves again. The
  entries' to settle.
- Under a sim's own air, `environmentGiven`, Standard Day takes the sim's air, and the wind's
  vertical part counts in `windSpeed`. To settle with the DCS entry.
- `massGiven`'s `cg` is the sim's center of mass along the aircraft's axis; 1.6's `bmkhs_cg` is the
  arm in the pack's datum. Nothing in the DLL reads it.
- A pack that cannot be read, or has no `class BMKHS_HeliSim`, leaves the aircraft unconfigured:
  `coreUpdate` does not run it, and the error says why. 1.6 reads every value as 0 and flies.
- Waiting on damage and repair: `partsLost` - a lost stabilator, fin or tail still makes force - and
  each blade's `failureMode` and `trackError` - no blade fails, `rtrImbalance` stays 0.
- Waiting on the systems: the drivetrain's torque limits. `fn_systemsUpdate` runs
  `fn_systemTorque` with or without systems - the transmission rated for the engines' twin
  limits and, on a twin, a nose gearbox each: overtorque damages them, a damaged drive slips
  (`engClutchSlip`), a broken one takes the rotors and overspeeds the engines. Also the systems'
  seeds nothing on the flying path reads (`battSwitchOn`, `apuBtnOn` and eight more).
- Without a mass from the sim the gross weight is 0, so a pack's rotor weight ratio over
  `fitGrossMass` is 0 (`simpleRotor`).
- Nothing sets `Frame.armaBoundingCenter` yet, and it must be in place before `coreConfig`; nothing
  hands `stabilatorPosition` out for the sim to animate (`fn_wing.sqf` 48 animates `Hstab`). Both
  the Arma entry's.
- `Sim.epeContactStart` is the caller's for the one frame: the DLL does not clear it, and left on,
  the sim keeps the aircraft.
- An `engineType` can name any addon's `bmkhs_fnc_<engineType>` in the SQF; the DLL runs
  `turboShaftEngine` only. The HOTDIAG and XMDIAG debug lines are not ported.
- A second `coreConfig` on one aircraft: a changed engine count and the transmission's 20900 rpm
  default go as the DLL's, where 1.6's own arrays disagree in length.
- Reached by no pack: a short or text table entry or a missing corner reads as 0 where 1.6 stops
  on a script error; a pack value of 0 divided by, a surface of no area, or an empty
  `airflowTable` or `oilPsiLimits` give C++'s inf, NaN or zeros. Arma's own
  answers there - `x / 0`, `[] select -1`, NaN through `min`, `max` and `BIS_fnc_clamp`, `round`
  at a half, `vectorNormalized [0,0,0]` - are not sourced, nor whether SQF numbers are single
  precision; the DLL is double throughout.
- Core's `fn_mathIsNan.sqf` tests `isEqualType "SCALAR"`, true only for a string: it never catches
  a NaN number, and the SQF catches one through `fn_mathIsInf` alone. The DLL's are C++'s own. A
  Core fix, for its next release.

The controls (2026-12-12) - what is the sim's, the entries', or waits on a group:

- `fn_fmc` is not ported, and it sets `fmcSasAvail`: the declared `Sas` with its gate holding
  (`fn_fmc.sqf` 9-18). Until it is, the DLL reads it false, so a pack that declares an SAS - the
  AH-64D, UH-60, Bo 105, EC665 and MH-47G - flies its controls through the mechanical lag, as 1.6
  does only with the FMC failed or off. The AH-64D's and UH-60's gates also name variables, which
  the DLL does not read yet (above). Both come with the FMC and the systems. The OH-6A and AH-1G
  declare hydraulic boost, which is ported.
- While the player is not at the controls, 1.6 reads the cyclic as 0, the pedal as its binds have
  it - 0 under Zeus, and on the mouse under freelook - and holds the collective where its actuator
  has it. The Arma entry gives that through the bind handlers, but for two things it cannot: under Zeus
  1.6 zeroes the controls after keyboard sticky, so a control sticky holds is 0 in 1.6 and held in
  the DLL; and under the mechanical lag, a collective given as it was goes on to that value, where
  1.6 stops it where the lag has it.
- `Sim.pitch` and `Sim.bank` are given apart from `frameMotion`, which works out the heading
  itself. Each entry gives them in Core's sense, + nose up and + right.
- A `pidAutoPedalHdg[]`, `pidAutoPedalNtt[]` or `pidAutoPedalAero[]` not declared: 1.6's
  `pidCreate` takes an empty array and its gains are nil; the DLL's loop has no gains. All seven
  packs declare the three.
- `inputLagValue` is read once, in `inputVariables`; 1.6 reads it from the config each frame in
  `inputWrite`. The DLL keeps no config after `coreConfig`.
- The `autoTaxi` setting comes with auto taxi.

The DCS entry (2026-12-12) - to verify in DCS, or still open:

- Nothing of the entry has run in DCS yet. A driver checked it, by hand and against Core given the
  same state directly (session log). DCS is installed on this computer since 2026-12-13, the AH-6J
  in it (3.16); the user flies it (2).
- Confirmed by ED's own EFM API, `D:\DCS World\API` (2.9.33):
  - The body's axes: x forward, y up, z right (`include\FM\wHumanCustomPhysicsAPI.h` 8-10).
  - Every parameter number in `dcs.h` - the propellers' rpm and integrity, the engine block and its
    stride, the gear post state and the suspension stride - is ED's enum's value: ED's header
    compiled and its values printed.
  - `ed_fm_suspension_info`'s fields and order (`wHumanCustomPhysicsAPI.h` 1187-1194).
  - The force at the centre of mass and the moment about it: ED's template returns its summed
    force at the centre of gravity `ed_fm_set_current_mass_state` gave, and the moment of each force
    about it (`ExternalFMTemplate\ED_FM_Template\ED_FM_Template.cpp` 157-161, 177-184, 297-299).
  - Commands 2001 pitch, 2002 roll and 2004 collective, the collective `0.5 * (-value + 1)`
    (`ED_FM_Template.cpp` 362-370). 2003, the pedals, is from the old AH-6J EFM.
  - ED's template exports part of the API too: not `ed_fm_suspension_feedback`, `ed_fm_release`
    or `ed_fm_make_balance`.
- Not stated by ED's header, to verify in DCS: the orientation quaternion is Hamilton's, body to
  world - the header says only "orientation quaternion components in world coordinate system"
  (`wHumanCustomPhysicsAPI.h` 212-215); the rates are right-handed, in world axes;
  `ed_fm_set_current_state_body_axis`'s pitch and roll are + nose up and + right.
- The aircraft is on the ground when a gear carried force since the last frame. Whether DCS calls
  `ed_fm_suspension_feedback` for skids, and on every frame, is to verify; so is whether it calls
  it before a start's first `ed_fm_simulate`. Where a start is placed no longer hangs on it
  (`placedInAir`, 3.14).
- `radAlt` in DCS is the model origin's height above the ground, `pos.z`: 1.6 to 1.8 m on the skids.
  `stateOnGround`'s 0.15 m therefore never holds, so on the ground only a gear's force says so. Ground
  effect (`simpleRotor.cpp` 298) and auto pedal's 50 and 45 ft (`AUTOPEDAL_AERO_IN_FT`, `_OUT_FT`)
  read that height too. Open.
- Sticky Control Interrupt acts only while a keyboard sticky setting is on (`inputRead.cpp` 63-72).
  Core's settings are at their defaults in DCS, sticky off (above), so it does nothing yet.
- The hub's senses (3.16) are V1.4's turned from Core's at the call. To see in DCS: the swashplate
  and blades lean the way the stick does, and the rotor turns the right way.
- `coreRotorRpm` stays beside `coreGetNumber` for DCS's propeller rpm. Whether it goes into
  `coreGetNumber` is a later call (user).
- Without the sim saying where an aircraft was placed, `trimSeedRunning` does not trim: the Arma
  entry gives `placedInAir` as the SQF decides it, `stateOnGround`.
- An EFM flies the player's own aircraft, so the entry gives a player aboard and at the controls.
  An AI's aircraft, or another player's in multiplayer, is not settled.
- Core's command numbers start at 20000: clear of the axes (2001-2004), the old EFM's (3010-3033), and the
  cockpit Lua's device commands (3200, 3400 and up) and `Keys` (10001-10013). Not checked against every
  DCS command. DCS hands a keyboard file's 10000s to `ed_fm_set_command` (flown 2026-12-14); that it
  hands on the 20000s is to see: the keys fly it or they do not.
- `ed_fm_get_param`'s propeller pitch and tilt are not answered and read 0. What DCS does with them
  is not sourced.
- A hot start, and a hot start in the air, start running without systems (3.9); with systems is
  next (4, item 4). In the air the controls start in trim, the collective held until the lever
  meets it (3.14). The trim is Core's own. ED's EFM header has `ed_fm_make_balance`, "for experts
  only : called after ed_fm_hot_start_in_air for balance FM at actual speed and height", which
  returns whether it balanced and hands DCS the aircraft's state (`wHumanCustomPhysicsAPI.h`
  936-939). The AH-6J's EFM does not export it (3.16), so it hands nothing back; the old EFM's
  returned false.
- Whether Arma has `isEngineOn` true at Core's first frame for an aircraft placed "Flying" or
  created with `"FLY"`, and whether `controlSet` moves the lever to FLY then: to test in Arma.
- Auto pedal's aero loop takes its sign, and what its row's kd damps, from which physics moves the
  aircraft (`inputAutoPedal.cpp` 246, 297). Under DCS's it takes the sim's sense. Flown 2026-12-14
  (19:21 log), 103 to 45 kt, no pedal key: the ball within 0.020 g and the foot between -0.203 and
  -0.171, no swing. On the OH-6A's 0.1.2 row (2026-12-16 07:22 log), 75 to 100 kt: the ball 0.04 g out, no swing.
- Not used: `ed_fm_set_surface`'s surface type and normal, and `ed_fm_set_current_state`'s
  accelerations.

The AH-6J in DCS (2026-12-12) - to verify in DCS, or still open:

- Settled (2026-12-16): forward flight is on the OH-6A fit's power curve. `trim6.py` on the AH-6J's
  declarations, 998 kg: torque 62.1% hovering, 34.2 at 40 kt, 30.0 at 60, 42.4 at 100 and 58.4 at 120,
  against the curve's 62, 35, 31, 44 and 60 (3.16).
- Settled (2026-12-13): V1.4's `entry.lua` loads `AH6J_LittleBird` and puts the empty aircraft's
  centre of mass at the model's origin (3.16). Where DCS moves it with crew, fuel and stores is not
  sourced; Core takes the one DCS gives.
- Core's log and declarations are found from the EFM's own path. That path is turned into the
  system's code page (`std::filesystem::path::string()`); a character outside it, in a user or
  folder name, can make it throw, and the EFM does not catch it.
- What the cockpit reads of the old EFM, but for the hub, the control indicator, the electrics' power
  and the N1, N2, Nr, TOT and torque displays, is not set (3.16): oil reads 0, the caution lamps are
  dark, the fuel gauge reads 0, and the rotor's sound gets 0 for the rotor's torque and inflow. Not
  seen.
- The engine params read 0: its sound and heat blur are not checked. The main rotor turns by the
  hub's pose, not by DCS's propeller rpm: at 484 it did not turn (flown 2026-12-14). What DCS does
  with the propeller rpm, 484 against the Lua's `rotor_RPM`, 477, is not seen.
- DCS gives the dry mass and the old EFM added the fuel's (`FuelSystem.h` 66-71, from its own
  recordings of DCS): the AH-6J flies without its fuel's mass - the Lua's `M_empty`, 885 kg with
  two crew, and what is loaded. What DCS shows for fuel without `ed_fm_get_internal_fuel` is not
  sourced.
- The keyboard flies it through Core's commands, bound in the keyboard file (3.16); not yet flown.
  The mouse does not: nothing gives Core the mouse's axes in DCS. A cold start's Engines Start,
  RShift+Home, is not yet tried.
- The keyboard collective under the mechanical lag (no boost, no SAS on the collective): the key's
  step is added to the lagged lever, `collectiveOutput` (`inputRead.cpp` 87, `inputWrite.cpp`
  191-192), so the lag takes almost all of it - about 0.004 a second at 60 fps, with the 0.005 steps
  or without (worked out frame by frame, not flown). SQF and DLL alike. The AH-6J is boosted.
- The trim balances lift and the three moments, not the side force: hovering wings level, 273 N to
  the right in the check, 0.27 m/s² at 998 kg.
- The tail rotor is the OH-6A pack's, 4.600 m aft of the mast and 0.949 m below the hub, against
  the old EFM's 4.877 m and 0.732 m (3.16).
- `ed_fm_release` is not exported. A start makes a new aircraft, so nothing carries into the next
  one; between, Core keeps the last aircraft's state.
