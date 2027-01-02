# Changelog

## 1.7.0.0

### The simple rotor is gone
- **Core flies one rotor, the blade element rotor, on every aircraft.** The simple rotor and the Rotor Model setting are out of the SQF and the DLL. **Every pack needs its `helisim_rotor.hpp`** as the guide's "The blade element rotor" has it; without one the aircraft has no rotors, and Core says so. Only the AH-64D has it. The rotor's own numbers are the same to the last digit. NOT FLOWN.
- **`helisim_rotor.hpp` declares what the simple rotor's file did for the whole aircraft:** `nrLimits[]` and `cyclicFade[]`, `pitchRate` and `rollRate` in the main rotor, `yawRate` in the tail, and each rotor's `damageRole`. No longer read: `numSimpleRotors`, `class SimpleRotors`, `fitGrossMass`, `controlScheme`, and `rateClass` with its turn rate line in the RPT. A tandem has no rotor model until the MH-47G is converted.
- **The proportional collective works out the lift and the torque from the blades,** in place of the simple rotor's tables: the lift the lever gives is each blade's own, by its airfoil, Mach and induced flow (`rotorBlade`), and where the torque is going from what the rotors ask of the engines. NOT FLOWN.
- **`cyclicFade[]` works on the blade element rotor** (`rotorControl`, SQF and DLL alike): the cyclic is less with the collective down, for ground taxi. It works on the ground alone, so an autorotation has the whole stick: the simple rotor's went by the collective at any height. NOT FLOWN.
- **Blade damage works on the blade element rotor** (`rotorDamageSolver`, new, SQF and DLL alike). A blade out of track or without its tip cap lifts by its own share, one without its pitch link flies at the bottom of the collective with no cyclic, and one that has separated is gone, the pull of the others shaking the hub and tearing at the transmission's mounts. A rotor is gone past 0.95 damage of its `damageRole`, in place of its `hitPoint` at 0.99 and 0.85, which is no longer read, and a tail rotor with its fin or boom. NOT FLOWN.
- **The wind and its gusts reach the blade element rotor** (`environment`, SQF and DLL alike), and the fuselage and wings with it, as they did on the simple rotor. With the blade element rotor Core had held both at zero. NOT FLOWN.
- **An aircraft placed running starts in trim on the blade element rotor** (`trimSolve`, `trimForces`, `trimSeedRunning`, SQF and DLL alike), its engines at their load and its rotors settled. The solver is the one Core had. A trial of it now lets the rotors' coning, tilt and inflow settle first, `TRIM_SETTLE_FRAMES` with the blades held where they are. The AH-64D on the DLL against the rig's own trim, hover to 130 kt: the same collective to 0.003, stick 0.006, pedal 0.006, torque 1.7 points, in 3 to 6 ms. NOT FLOWN.
- **A trial run of the flight model no longer moves the rotors** (`trimForces`, SQF): holding a pedal key runs a few, and each had carried their coning, tilt and inflow on by a frame. NOT FLOWN.
- **The main rotor's wake on a surface - `rotorWake[]`** (`rotorWakeSolver`, new, SQF, DLL and rig alike), in place of `downwashTable[]`, which is no longer read. The air it adds follows the blades' induced flow, the wake's skew and the disc's tilt, in the form of NASA CR-166309. A surface that declares none is unchanged. It has no sideways part. Flown on the DLL on the AH-64D 2026-12-31; the SQF is not flown.
- **`heliSimStabTable[]` is read from the stabilator's own class** in `class Wings`, not beside it. **A pack with a stabilator has to move it**, or its stabilator sits at 0 deg. `fm_generateAeroSurfacePoints.py` writes it there. Flown on the AH-64D 2026-12-31.
- **The flight log has the steady wind**, `windKts` and `windFrom` (the deg it blows from), after `dewC`. Flown 2026-12-31, the wind off.
- **The rotor's side force acts at the pack's `sideForceHeight`** (`rotor`, SQF, DLL and rig alike), so fuel and stores that lower the center of mass no longer leave the tail rotor's push to roll the aircraft. Without the row, as before. Flown on the AH-6J in DCS 2026-12-31: level at 90 kt on 0.08 of left cyclic.
- **The cyclic and pedals are a straight push rod from stop to stop** (`rotorControl`, SQF, DLL and rig alike): `pitchMid`, `rollMid` and `collMid` are no longer read, take them out. Zero blade angle sat at the middle of the stick, so on the AH-64D and AH-6J it bent there, twice as strong forward as aft. Padfield gives a linkage its two ends, the MD 530F's manual has its neutral a third of the way from full aft, and USAAEFA 84-10, table 2, measured the AH-64A's ends. The blades fly the same angles, the stick is where it should be. **The stick that leaves the blades level, `bmkhs_cyclicNeutral`,** is worked out from them, and the trim rests there on the ground and when it is reset. NOT FLOWN.
- **The control indicator shows the cyclic from where it is rigged neutral,** the blades level, with the stops at its edges (`inputFromNeutral`, new, SQF and DLL alike; `coreGetNumber`'s `bmkhs_cyclicShown`). A pack's cockpit stick and rotor head take the same. The flight log keeps the control itself. NOT FLOWN.
- **`class MechanicalControls { lagCyclic, lagPedals }`** (`actuator`, `inputWrite`, `trimSeedRunning`, SQF and DLL alike), for an aircraft with no hydraulics between the stick and the swashplate: the stick lags by `lagCyclic` and the pedals by `lagPedals`, s, the collective does not, and lost hydraulics never freeze them. NOT FLOWN.
- **The DCS AH-6J no longer counts its stores twice in its inertia** (`dcs/AH-6J/entry.lua`). DCS adds the fuel and stores to the figures there, and since 2026-12-28 they had been the loaded aircraft's. They are the empty airframe's again: 442.3 in roll, 961.1 in yaw, 1246.7 in pitch. Flown 2027-01-02.
- **Auto pedal and the heading hold know the nose is free in DCS** (`coreConfig`, `dcsSim`, `inputAutoPedal`, `fmcHeadingHold`, the DLL). They went by `useCoreRigidBody`, which is off in DCS, and flew the logic for Arma's own physics: the ball steered the foot the wrong way, and nothing damped the yaw over 50 kt. The sim the DLL runs in now settles it, and DCS ignores the pack's `useCoreRigidBody`. Flown on the AH-6J in DCS 2027-01-01.
- **`autoPedalCollective[]` takes a third value, the pedal at flat pitch, + right** (`inputVariables`, `inputAutoPedal`, SQF, DLL and rig alike), for a tail whose centered pedal is not its no-thrust pitch. Left out it is 0, as before. Flown on the AH-6J in DCS 2027-01-01.
- **On the skids auto pedal keeps the pedals centered** until the lever needs pedal against the torque (`inputAutoPedal`, SQF and DLL alike). Flown on the DLL in Arma and DCS 2027-01-01.
- **The AH-64D flies in DCS,** `dcs/AH-64D`, a test aircraft on DCS's own shape, their cockpit for looks and no weapons, its settings the Arma pack's unchanged. A pack can now say how its model sits against DCS's (`dcsPitch`, `dcsOrigin`, `dcsGearHeight`, `dcsBoundingCenter`), where all its fuel is (`dcsFuelArm`) and its hitpoints (`dcsHitPoints[]`), which the systems are counted by (`dcsFrame`, new, `dcsVariables`, `dcsSim`). In DCS Core's wheels give no force: DCS's gear carries the aircraft (`suspensionUpdate`). The AH-6J is the same to the last digit. NOT FLOWN.
- **DCS gives Core every control Arma does** (`dcsSetCommand`): the hold modes, beep trim, altitude beep, parking brake, tail wheel lock and the flight director, where it gave only Force Trim, its reset and Sticky Control Interrupt. The AH-64D binds them by Arma's names and its control indicator lights the holds. The mouse's axes are not in. NOT FLOWN.
- **DCS shows when the flight log is writing**: a red label, top center, with the lines gone into the file. On the AH-64D RCtrl+\ switches it. NOT FLOWN.
- **The DCS AH-6J keeps its last five logs,** `HeliSim\bmkhs_core_<date>_<time>.log`, one each start, in place of one emptied every time. Empty ones are cleared and never push out a flight. The AH-64D still has the one. Flown on the DLL on the AH-6J in DCS 2027-01-02.
- **`dcsfly.py`** flies an aircraft on the DLL as DCS calls it, from the mod's own files.
- **`dllfly.py`** flies the position, velocity and attitude holds on the DLL itself (`helisim_dll/check/flightCheck.cpp`).
- **The proportional collective holds the height it levels at, off the ground or let go of the up key, under 35 kt** (`inputProportionalCollective`, SQF and DLL alike). It took the height as the skids left the ground, or late, already sinking. On the DLL the AH-6J at 1,628 kg, the key let go at 5.7 ft, holds 7.9, where it sank to the ground. Flown in Arma and DCS 2027-01-01.
- **Auto pedal turns the hover as the proportional collective climbs** (`inputPowerRoom`, new, `inputAutoPedal`, `inputProportionalCollective`, SQF and DLL alike). A held key asks for a turn that builds and eases off at 40 deg/s2, where the foot went over in 0.2 s. It works inside the collective's own limits and transients: turning against the torque it slows down short of them. On the DLL in a 25 ft hover the AH-64D at 9,039 kg, hovering at 99.9% torque, peaks at 100.7% and keeps its height to 0.3 ft; in flight it had reached 103.2% and sunk. Taps, and the keys past the hover and on the wheels, as before. Flown on the DLL 2027-01-01, the AH-64D in Arma and the AH-6J in DCS: 98.6% at most in a turn at 9,039 kg, the height kept to 0.5 ft.
- **The mouse no longer flies the aircraft from the pilot's fullscreen camera.** It aims the camera, and the cyclic and pedals are at rest on any axis the mouse has, as in freelook (`inputMouseOnCamera`, new, for `inputRead` and `inputAnalogHandler`).
  The keys and a HOTAS still fly. Flown on 1.6.1.2 on the H-60, 2027-01-01.
- **On the ground only Hot Start starts an aircraft running** (`dllUpdate`, `engineUpdate`). Arma now and then has the engine of one just placed on at the first frame, and Core took it as placed running. In the air as before. Flown on the DLL in Arma 2027-01-01, both aircraft cold; the SQF is not flown.
- **A saved cyclic trim is where the stick is** (`inputCyclic`, new, SQF and DLL alike): the trim plus the stick, held to the stops, the same sum the rotor flies. The trim was saved by another formula, so the cyclic jumped as it was set. Instant and Central Position work as they did. NOT FLOWN.
- **A tap of a cyclic key stays where it moved the aircraft** (`inputRateCommand`, SQF and DLL alike). The attitude held after a release comes from the rate the key asked for, not the one the aircraft had reached, which in a tap is next to none. On the rig a 0.15 s tap is worth 1.7 to 2.7 deg on the AH-6J. NOT FLOWN.
- **The nose comes back after a pedal key at speed** (`inputAutoPedal`, SQF and DLL alike). With the ball steering, auto pedal starts from the pedal held before the key, not the one the key pushed in. On the rig the AH-6J sat 25 deg out of line at 70 kt for 10 s and more, and is now back in 4. The pedal remembered there is the one the nose settled on, so a quick second press starts from it too. NOT FLOWN.
- **The base blade tables are never edited.** `airfoiltable.py --edit` and `--section` will not write one: `--name` gives the tuned copy the aircraft's own name, and a tail rotor can fly a base table too. The AH-64D's and AH-6J's tuned tables are `AH-64D Main Rotor Table`, its numbers as they were, and `AH-6J Main Rotor Table`, from 2027-01-01 a NACA 0015 from `airfoilmaker.py` with drag added from 0 to 12.5 deg for the hover. The first was flown 2027-01-01 and not accepted, torque transients in a pull; the one flown at 19:33 that day was liked; the one there now flown 2027-01-02 and liked.
- **A blade is cut into elements, `numElements` in its rotor's class, as a wing is** (`rotorBladeElement`, `rotorBladeElementGroup`, `rotorBladeAddForce`, new, `rotorBlade`, `rotorInducedFlowSolver`, `rotorVariables`, SQF, DLL and rig alike). It was worked at one point, 75% radius, and stalled all at once. Each element has its own pitch, speed, Mach and induced flow, and inboard on the retreating side the air from behind. Left out it is 1, as before to the last digit, but for the first moments of a start. The DLL and the rig agree to 1e-6 N at 1 and at 4. The AH-6J's main rotor has 4. Flown on the DLL in DCS 2027-01-01, the nose much better, the torque still climbs in a pull; the SQF is not flown.
- **Every rotor has dynamic stall** (`rotorDynamicStallSolver`, new, `rotorBlade`, `rotorBladeElement`, `rotorInducedFlowSolver`, `airfoilVariables`, SQF, DLL and rig alike). A blade whose angle rises quickly stalls late, and one whose angle falls recovers late. Gormont's method, from NREL/TP-442-4822, his own report not read; the factor is the formula's own, 1.94, for a 15% section. Bousman's pitching sections fit 0.7, and Bramwell's spinning rotors (section 6.4) lift far more than that. A logged AH-6J pull from 98 kt flown free on the rig on its own stick has the torque under level flight's all through the pull, 33 to 41% for 45, and 57 as the stick comes forward, 65 at 0.7. The DLL and the rig agree to 1e-6 N on both rotors of the AH-6J and the AH-64D. **Every pack needs its rotors refitted:** level torque moves by up to a point. Flown on the DLL on the AH-6J in DCS 2027-01-01; the SQF is not flown.
- **Air running out along a blade no longer counts as air across it** (`rotorYawedFlowSolver`, new, `rotorInducedFlowSolver`, `rotorBladeElement`, `rotorBlade`, SQF, DLL and rig alike, every rotor, nothing to declare). In yawed flow a section stalls later and lifts more at its most, as NASA's UH-60 has it (CR-166309, pages 5.1-23 to 5.1-28). The DLL and the rig agree to 1e-6 N on the AH-6J and the AH-64D. Flown on the DLL on the AH-6J in DCS 2027-01-02; the SQF is not flown. **The AH-64D is not refitted for this, the induced loss or what follows: any build from this source flies it on them.**
- **The fin takes some of a tail rotor's push in the hover** (`rotorFinBlockageSolver`, new, `rotor`, `rotorBladeAddForce`, `rotorVariables`, SQF, DLL and rig alike, every tail rotor, nothing to declare): Padfield's fin blockage, equation 3.221, on the area of the surfaces named `verticalFin...`, gone by 30 kt as NASA's UH-60 has it (CR-166309, page 5.4-8). The torque is as it was for the same pedal. **Every pack's tail has less push in the hover, so its pedals, `autoPedalCollective[]` and heading hold need checking.** Flown on the DLL on the AH-6J in DCS 2027-01-02; the SQF is not flown.
- **The hover's induced loss** (`rotorInducedLossSolver`, new, SQF, DLL and rig alike, every rotor): the tips' and the wake's share the blade elements do not have, `INDUCED_LOSS` 0.21 of the induced flow in the hover, less with airspeed. **Every pack needs its rotors refitted.** Flown on the DLL on the AH-6J in DCS 2027-01-02; the SQF is not flown.
- **`drivetrainLoss`, a share of the torque going through** (`transmissionLoss`, new, `transmissionUpdate`, `inputPowerRoom`, `trimForces`, SQF, DLL and rig alike), beside the constant `drivetrainDrag`. Left out it is 0. Flown on the DLL on the AH-6J in DCS 2027-01-02; the SQF is not flown.
- **The main rotor's wake can push down on the fuselage**, `rotorWake[]` on `fuselageTop` (`rotorWakeTables`, new, `fuselageTop`, `fuselageVariables`, `wingVariables`, SQF, DLL and rig alike). Left out there is none. Flown on the DLL on the AH-6J in DCS 2027-01-02; the SQF is not flown.
- **A blade reads only the two Mach columns and the half of its airfoil table it is in** (`airfoilVariables`, `airfoilCoefs`, SQF and DLL alike): 43 ns a read in the DLL, 145 before, the numbers the same over 24 million reads. `bmkhs_airfoilSections` takes the place of `bmkhs_airfoilMachs`. NOT FLOWN.
- **`airfoilmaker.py`** makes an airfoil's lift and drag at every angle and Mach from its NACA number or its coordinates, in a page of its own (`airfoil.html`). Its most lift is 1.23 for 1.22 measured on the NACA 0012, 1.23 for 1.20 on the 0015 and 1.34 for 1.46 on the 23012. It writes to no pack.
- **`torquefit.py` works on skids:** `hubHeight` in the targets file. `loopbench.py` flies the pack's mechanical lag on the pedals.
- **`dlltrim.py`** trims the aircraft on the DLL's own flight model (`helisim_dll/check/trimCheck.cpp`), in level flight and with the collective down.
- The flight log has no `rotorModel` or `lct` column.
- **The flight log's `forces` column is filled in when the DLL flies** (`debugForces`, `bmkhs_dllForces`): every rotor, wing and fuselage set's force and moment, as with the SQF. It was blank. NOT FLOWN.
- **A blade reads its airfoil once a frame, and again only when its new inflow takes it past a row of the table** (`rotorInducedFlowSolver`, `airfoilCoefs`): 9.5 reads a frame for both rotors on a flight, 16 before. The numbers are the same: the AH-64D's 13:16 flight of 2026-12-30 replayed through both on the rig, no difference. `mathLinearInterp` hands back the slope and the two rows when asked. SQF, DLL and rig alike. NOT FLOWN.

### Core's DLL in Arma - a test
- **Core flies whole on its DLL in Arma:** the flight model, engines, systems, switches, SAS, holds and flight director, fuel, weight, damage and
  wheels. The Core: SQF / DLL key (End) or the Core setting under Testing switches it in flight. BattlEye off. Every aircraft but a tandem; no pack
  changes. Flown on the AH-64D 2026-12-25, to 63 kt: Core takes about 80% less time a frame. The holds on the DLL are not flown yet. The flight log gains `core`,
  `dllPackMs`, `dllCallMs` and `dllUnpackMs`. `docs/DLL_PORT_PLAN.md` 3.18.
- **Multiplayer on the DLL is one bit-packed packet,** about 410 bytes for the AH-64D, with every switch and mode in it. SQF or DLL is one setting for
  the whole game, the server's or an admin's to change, and on the DLL every player needs it to load. Not tested between two machines yet.
- **The keyboard, gamepad and mouse pedals turn the aircraft on the DLL in Arma.** Auto pedal looked for the press in the DLL's own binds, which Arma
  does not fill, so it held the heading through it. `fn_inputRead` publishes the pedal as the binds have it, `bmkhs_inputPedalBind`, and sends it. The keys flown on the AH-64D 2026-12-26; the mouse pedals not flown.
- **The DLL has 1.6.1.1's proportional collective and low frame rate fix.** The same loop, limits and settings as the SQF, and a long frame worked in the same steps
  (`inputProportionalCollective`, `coreUpdate`). Flown on the DLL in Arma on the UH-60 2026-12-27; low frame rates and the merged SQF are not flown.
- **A new mission starts with an undamaged aircraft on the DLL.** Arma keeps the DLL loaded from one mission to the next, and the aircraft are numbered from 1 again in
  each, so a new one got what was left of the last one's: after a crash that emptied a reservoir, every mission after it began with both hydraulic levels at 0 (the AH-64D,
  2026-12-27 19:24 log). `fn_dllStart` now has the DLL wipe the number first, as DCS does at every start. Flown on the AH-64D 2026-12-27: crashed, restarted, both levels full.
- **The proportional collective uses the time a limit allows.** It stopped at the first line of every limit, so the UH-60 hovered at 92 to 94% torque, held by a TGT that is good for 30 minutes. A limit
  that may be exceeded for 2.5 minutes or more no longer stops it; the first that allows less does, torque, TGT or Ng. The UH-60 goes to 120% under 80 kt and 100% over it. 20 s before the time runs out the lever
  eases back under the line, and the time returns as long as the aircraft stays under it. Every aircraft's own tables, no pack change. The flight director still stops at the first torque line. SQF and DLL alike
  (`inputProportionalCollective`). Flown on the UH-60 2026-12-27.
- **The proportional collective climbs and descends at 1000 fpm,** in place of 500, and no longer runs past the torque limit. The torque trails the lever by about half a second, so from a hover the lever was past 120% before the
  limit saw it: the UH-60 reached 135% for 1.5 s and its rotor 90%. The limit is met on the torque the lever is heading for, from the rotor's drag table. SQF and DLL alike. Flown on the UH-60 2026-12-28: 111% at the most and the rotor 97%; the stop at 120% itself was not reached.
- **Auto pedal turns the hover the way a pilot's feet do.** A held key puts the foot on one pedal and leaves it there, where it chased the rate from stop to stop: the pedal whose yaw moment is zero at the tail rotor's
  `yawRate`, the SAS off, with what the SAS takes out added. The turn flown on the UH-60 2026-12-27, "acts much better". Let go, the foot goes to the same pedal the other way, by the share of `yawRate` the nose still has, and eases back to the trim as it stops. Flown on the UH-60 2026-12-27.
  Taps are the same, and so are the keys past the hover and on the wheels. No pack change. `inputTurnPedal`, `inputAutoPedal`, SQF and DLL alike.
- **Auto pedal no longer takes a moving foot as the hover's trim.** In a press's first quarter second, before it is known for a tap or a turn, the foot was already on its way and was stored as the pedal that holds the heading. Flown on the UH-60 2026-12-27.
- **Auto pedal keeps the nose on the flight path through a pull or a push.** On a cyclic climb and pushover it put 10 to 14 deg of slip on an aircraft that had none: the rotor's side force goes with g, the ball moves with it, and
  the foot chased the ball. Over 50 ft and 50 kt it steers by the ball within 0.15 g of 1 g, and past 0.4 g off it not at all: it keeps the slip it had in trim, on `pidAutoPedalNtt[]`'s kp, the yaw damped. In the rig on the flown
  stick, the UH-60: 11.1 and 9.6 deg to 1.8 and 2.7, and 13.4 to 4.4 in a 47 deg bank. No pack change. `inputAutoPedal`, SQF and DLL alike. Flown on the UH-60 2026-12-27, 0.1 to 5.6 g and to 81 deg of bank: 5 deg at the most.
- **A shutdown no longer repairs the main rotor.** The lock that keeps a stopped rotor from being spun up holds its hitpoint at 0.9, and set it to 0 as it let go, so a destroyed rotor came back whole. Its own damage is kept
  through the lock and put back, and a destroyed one is never locked. With systems on, SQF and DLL alike (`engineUpdate`). A destroyed rotor through a shutdown flown on the UH-60, on the DLL, 2026-12-28; a damaged one, a repair and the SQF NOT FLOWN.
- **An aircraft can be moved by Zeus.** Core wrote its own position back every frame, so a drag snapped back to where it started. Arma's `CuratorObjectEdited` event now tells Core when Zeus moves or turns one, and it goes on from
  where it was put: parked, flying, or in the second an empty one waits in the air. It works with Zeus on another machine. The RPT says `[BMKHS] MOVED`. A mission script that moves an aircraft calls `bmkhs_fnc_rigidBodyMoved`.
  SQF and DLL alike. Parked aircraft dragged on the SQF 2026-12-28; one in flight, the DLL and another machine's Zeus not tested. An aircraft placed in the editor has to be made editable by the mission before Zeus can select it. The first version went by the position alone and took a bank past about 25 deg at low speed for a move: it stopped the AH-64D in the air, 2026-12-28.
- **The trim ball no longer swings with the roll.** The acceleration was smoothed in the world's axes and read in the aircraft's, so gravity leaked in at about 0.003 g for each deg/s of roll, 0.1 g and more in a quick roll, the wrong
  way going in and again coming out. It is read in the aircraft's axes, then smoothed. The cockpit's ball, heading hold's turn coordination, auto pedal and the g reading all take it. Every aircraft, no pack change. SQF and DLL
  alike (`stateAccelerations`). `bmkhs_ballTerms` and `bmkhs_worldAccelFiltered` are gone; nothing read them. Flown on the DLL with the AH-64D 2026-12-28.
- **Auto pedal lets go of the ball in a steep bank, and stores no pedal for the roll out.** It chased the ball through the roll in, before any g was pulled, and pushed against the turn's own yaw, so an AH-64D came out of a 65 deg bank with
  half left pedal in and 18 deg of sideslip, flown 2026-12-28. From 30 deg of bank the ball fades out, at 44 it is gone and the trimmed slip is held, and only the yaw over a level turn's is damped. On the rig, 60 deg banks at 75 and 90 kt:
  9 deg of slip off trim at the most once level, 43 before. Flown on the DLL with the AH-64D 2026-12-28, four banks of 67 to 98 deg: 3.6 to 6.1 deg of slip as it levels, 14.5 to 18.5 on the flight before. No pack change.
  SQF and DLL alike (`inputAutoPedal`).
- **The BET rotor's blades are worked at one point, 75% radius,** in place of four elements each (`rotorBlade`). Blade pitch, the blade's own velocity, induced velocity, lift and drag give its thrust and torque, applied there, through
  `bmkhs_fnc_utilAddForce`, so it flies on Core's rigid body. Induced velocity is kept per blade and takes one Newton step a frame. The engines get the blades' own torque. The maths is `fn_exampleRotor`'s, checked against the author's
  spreadsheet. `helisim_rotor.hpp` needs `rotorBladeRootAngle[]`; `rotorNumElements[]` is no longer read.
- **The BET rotor's blades cone on their hinges** (`rotorConeDynamics`): lift against their weight and spin. Stopped they rest on the droop stop, and stiffen as the rotor speeds up; the debug graphics draw them as they are. Needs `rotorHingeOffset[]` and
  `rotorDroopAngle[]`. Flown with the AH-64D 2026-12-29: "worked well". Only the AH-64D has it. SQF only. Flown with the AH-64D 2026-12-29 to 102 kt and in an autorotation: "flies extremely well", but very sensitive to the stick.
- **The BET rotor's disc flaps** (`rotorFlapDynamics`): its tilt is solved from the blades' lift, their spin and the hinge offset, and lags the mast as the aircraft turns, which is its damping. The cyclic goes in a quarter turn before the blade is to be
  highest. The aircraft gets the pull at the hinges, not the blades' lift moment. Induced velocity is its own function, `rotorInducedFlowSolver`. No longer read: `rotorFlapTimeConst[]`, `rotorBladeCutout[]`; `bmkhs_rotorRateDampScalar` is gone.
  The AH-64D's cyclic is -10 / 20 deg in pitch and -10.5 / 7 in roll. Flown with the AH-64D 2026-12-29 to 143 kt: "very comfortable to fly", pitch and roll a little slow.
- **Each BET blade has its own airspeed**: more lift and drag advancing, less lift and a higher angle of attack retreating, up to its stall. The disc's flapping takes most of it up. In a 1.8 g turn at 128 kt the torque falls to 57% on the rig, 40% before.
  Flown with the AH-64D 2026-12-29: "flies great".
- **The BET rotor's roll range reads as the aircraft is rigged** (`rotorControl`): `rotorRollMin[]` is full left, -, and `rotorRollMax[]` full right, +. They were on the wrong sides: the AH-64D's left stick got 7 deg and its right 10.5. Flown with the AH-64D 2026-12-29, 55 to 98 kt: full stick reaches 83 to 102 deg/s left and 83 to 92 right.
- **The BET rotor is in the DLL** (`helisim_dll/functions/rotor`), one function to each of the SQF's, so Core: DLL flies it. The blades' azimuth is the rotor's own turning, not the model's animation, and the blade debug lines are the SQF's only. It matches the SQF's maths on the rig to 4 Nm of torque in 80,000 and 1 N of lift in 163,000, and takes 2 microseconds a frame. Flown with the AH-64D 2026-12-29: Core takes 2 ms of the frame in place of 12, 37 and 46 fps in place of 29.
- **A pack can draw the BET rotor's blades where they are**: `bmkhs_fnc_rotorBladeAngles` gives one blade's flap angle and pitch at its azimuth, from the SQF or the DLL. `bmkhs_rotorFeather` is new. Every machine has them: the cone, tilt and feather go in the packed state (`netState`). Flown with the AH-64D 2026-12-29 in single player.
- **The BET main rotor has ground effect** (`rotorGroundEffectSolver`): the ground takes away part of the induced flow, on Cheeseman and Bennett's shape by hub height and speed. `rotorGroundEffect` is how strong. Flown with the AH-64D 2026-12-29.
- **`rotorTorqueCorrection[]`** puts the BET main rotor's torque on the aircraft's chart, by airspeed. It does nothing where the air drives the rotor. Both are optional, solved by the new `torquefit.py`. Flown with the AH-64D 2026-12-29.
- **A BET rotor's airfoil can be by Mach** (`airfoilCoefs`, SQF and DLL alike): a section with `mach[]` and a CL and a CD for each. Each blade reads it at its own Mach. A low speed section works as before. Flown on the DLL with the AH-64D 2026-12-29: "really good". The SQF is not flown.
- **The BET main rotor's cyclic adds the stick to the trim** (`rotorControl`), as the simple rotor's does, in place of the share of the travel to the stop: at 122 kt, trimmed 0.67 forward, half aft stick asked the AH-64D's blades for 15 deg against 6 in the hover, and the nose ran away. A forward trim leaves the aft stick short of its stop until it is trimmed again. Flown on the DLL with the AH-64D 2026-12-29: "really good". The SQF is not flown.
- **All the air at a BET blade counts in its torque** (`rotorBlade`): the disc's climb, the induced flow, its flapping and the aircraft's turning, for the engines and the aircraft alike. The share by collective that air up through the disc had is gone. Flown on the DLL with the AH-64D 2026-12-29: "really good". The SQF is not flown.
- **A BET blade's own momentum is in its torque** (`rotorMomentumSolver`, new, SQF and DLL alike): moving away from flat it pushes the rotor round, moving back it holds it (Bramwell, Helicopter Dynamics, section 1.3, p. 8), and the aircraft's turning carries the tilted disc round with it. Quick stick spikes the torque less. The AH-64A's 72 kt stick doublet (NASA TM 108863), change from trim: the aircraft +10.6 / -11.2%, the rig +9.5 / -15.5, before +19.3 / -16.5. Level flight does not change. Flown on the DLL with the AH-64D 2026-12-30: "this is it". The SQF is not flown.
- **`torqueCorrection[]` is on the BET blades' momentum too** (`rotorBlade`, SQF and DLL alike). It multiplied the torque the air puts into the blades' flapping and not what their momentum gives back, so the two did not cancel: a steady 80 deg/s roll in the hover read 20 points of torque too many, 3 now, on the rig. Level flight does not change. Flown on the DLL with the AH-64D 2026-12-30, together with its 8% drivetrain drag and new blade drag, and accepted. The SQF is not flown.
- **A cyclic key's rate builds up from nothing** (`inputRateCommand`, SQF and DLL alike) over 1 s (`RATECMD_EASE_CYCLIC`), as a hand moves the stick, in place of a tap's rate and then the whole of it, each in one frame. The full rates, the stop on release and the attitude held are as they were. The cyclic has no tap; the pedals keep theirs, and the mouse is as it was. Flown on the DLL with the AH-64D 2026-12-30: "the aircraft flies very well". The SQF is not flown.
- **An aircraft that starts with its engines running says why in the RPT** (`engineSayRunning`): Hot Start ticked, or Arma having its engine on at Core's first frame.
- **`helisim_rotor.hpp` declares its rotors as classes**, `class Rotors { class Rotor01 {...}; }`, as the simple rotor's, in place of an array a setting. The names are the simple rotor's where the value is: `type`, `direction`, `bladeRadius`, `pivot[]`. The arrays are no longer read: a pack with them has no BET rotor until it is converted. The DLL and the rig give the same numbers as before to the last digit. Flown on the DLL with the AH-64D 2026-12-30: "the aircraft flies very well". The SQF is not flown.
- **`NACA 0012 Mach Table` and `NACA 23012 Mach Table`** in every pack's `helisim_airfoils.hpp`: main rotor blades by Mach, from the NACA 0012 and the NACA 23012. The AH-64D flies the second, flown 2026-12-30 under another name.
- **`rotorSideForceCorrection[]`**, optional, gives the BET main rotor a side force: a share, by airspeed, of its torque over its radius, as the simple rotor's. `sidefit.py` solves it for either rotor. Flown with the AH-64D 2026-12-29.
- **The rig flies the BET rotor** (`rotor.py`, `BMKHS_ROTOR_MODEL=1`), the same to six figures as the DLL, in place of the old one in `engine.py`.
- **The tools the BET rotor was made with are in `python/dev`.** `airfoiltable.py --blade` makes the two base tables from the NACA 0012 and 23012, the same as the packs have, `--edit` sets a table's drag by row and `--draw` draws the curves. `torquefit.py` takes `torqueRows`, one factor from a speed up, and reads `flatPitch`, the torque with the collective down on the wheels. New: `torquetest.py`, the torque through the AH-64A's stick doublet, in steady turns and in the high and low g demonstration; `torquejumps.py`, the torque's quick moves in a flight log; `dllcheck.py`, the DLL's rotor against the rig's.
- **Gone:** `docs/FMC_REFACTOR_PLAN.md`, what it left open now in `TODO.md`; the session logs in `docs/DLL_PORT_PLAN.md`; `ah64_fm_extract.py`, which had done its one job.
- **Core interpolates with its own `mathLinearInterp` everywhere,** in place of Arma's `linearConversion` and the DLL's copy of it, which is gone: the governor, heading hold, the axes, auto pedal, the pilot AI, the simple rotor and the systems. The same numbers. SQF and DLL alike. Flown on the DLL with the AH-64D 2026-12-29: "really good". The SQF is not flown.
### Fitting
- **`airfoiltable.py` makes a rotor's airfoil table by Mach** from a low speed section and three corrections: the lift's rise, the maximum lift lost and the drag's rise.
- **`ratefit.py` fits the cyclic's two numbers in the hover,** `lonCyclic` and `latCyclic`, to `pitchRate` and `rollRate` one second after full stick. It prints the rotor's moment for a full input and the rate one and two seconds after it,
  every way, by airspeed, in level flight, with the collective on the floor and at 0.85.
- **The autorotation check is passed or failed again.** Full stick each way reaches its rate with the collective on the floor, or nothing is built.
- **The inertia is calculated at the fit gross mass,** the empty aircraft's with everything aboard at that weight added at its arm. The AH-64D's flown 2026-12-28, the UH-60's NOT FLOWN.
- **`loopbench.py` runs on an aircraft on skids.** A missing `helisim_wheels.hpp` stopped it.
- **The aircraft guide is how to use the tools and in what order,** "Refitting an aircraft, start to finish". Old procedures, results, flights and faults are out of it: each aircraft's are in its fit record, `python/dev/fits`.
### DCS
- **Proportional Collective, a check box in the special options,** under the trim modes, on by default. The collective keys climb or descend at 500 fpm inside
  the engine's continuous limits, and level off when released; a lever is not changed. An AH-6J too heavy to hover at 59 psi does not lift off with it on. Flown in DCS 2026-12-27.
- **The AH-6J flies its new fit and Core's new stick and pedals:** 90 deg/s in pitch, 100 in roll and 60 on the pedals against the torque, one second after full control, and no sideslip from 40 kt on, ball centered. The trim is the zero of the
  stick and pedals, a full 1 either way. The Arma pack's rows of 2026-12-28. NOT FLOWN, not installed in DCS.
- **Fuel has weight and burns.** The aircraft in DCS flew without its fuel's mass: 181 kg on the AH-6J, twice that with the Goliath tank. Core now
  adds it at the pack's own tanks, takes it off as the engine burns it, and stops the engine when it is gone. DCS reads the internal
  and total fuel (`ed_fm_get_param`), which were 0. Flown in DCS 2026-12-25.
- **The AH-6J flies its own fit,** the Arma AH-6J pack's, in place of the OH-6A's. Its fuel gauge reads.
- **A gun's rounds weigh what they should.** DCS counts their bullets alone: 72 kg short with the AH-6J's two full M134s. Core adds the rest by
  the rounds left, `class DcsGuns` in a DCS pack's declarations, and takes it off as they are fired. Flown in DCS 2026-12-25.
- **The AH-6J's weapons plank weighs 198 lb** whenever it shows, and its M134s carry 3,000 rounds. A DCS pack declares such parts in
  `class DcsEquipment`. Flown in DCS 2026-12-25.
- **A HeliSim debug window,** RCtrl+RShift+Enter, shows Core's weight, center of gravity, fuel, engine, flight and controls (`dcsDebugWatch`).
  DCS does not draw `ed_fm_debug_watch` on Ctrl+Pause, so the cockpit draws it.
- **The control indicator looks like Arma's** and is at the bottom left: the pilot's controls, force trim and what the SAS adds
  (`coreCtrlVis`).

### Flight model
- **The main rotor's blades flap, and the cyclic is their pitch. Every pack changes.** The disc's cone and its two tilts are solved every frame from the blades' lift, weight and spin, and lag the mast as the aircraft turns, which is
  its damping. A full input is `lonCyclic` / `latCyclic` degrees of blade pitch from the trim, whatever the trim, one number an axis: on the rig the rotor's moment for it is the same both ways and within 13% from the hover to 120 kt in
  level flight. A main rotor declares `hingeOffsetRatio`, `lonCyclic` and `latCyclic`, or a config error says it has no cyclic. No longer read: `pitchLiftCoefTable[]`, `rollLiftCoefTable[]`, `pitchFlap*`, `rollFlap*`, `coneAngle`,
  `tandemYawLiftCoef`. `simpleRotorGetLiftCoefDelta` is gone. SQF and DLL alike (`simpleRotor`, `simpleRotorControl`, `simpleRotorVariables`). Only the OH-6A has its rows. The rotor flown 2026-12-17; this one, from the trim, NOT FLOWN.
- **EVERY HELICOPTER WITH `sideForceCorrection[]` NEEDS ITS ROWS FITTED AGAIN,** `sidefit.py` and the rounds after it. The main rotor's side force is a share of its torque on the airframe over its radius, where it was a fraction of its
  thrust. It balances the tail rotor's push, which goes with the torque, so the sideslip holds as the power changes. By the thrust it was right at level flight's power alone: the AH-64D at 74% torque centered its ball at 17 deg of
  sideslip at 70 kt, flown 2026-12-28. The same seconds in the rig now: 4 at the most. Old rows give almost no side force on this Core. The AH-64D's, UH-60's, AH-6J's (Arma and DCS), EC665's and OH-6A's are fitted, all but the AH-64D's NOT FLOWN.
  Any other pack: `sidefit.py` and `tailfit.py` once each first, so the other tools trim on sound rows, then the guide's order. SQF and DLL alike (`simpleRotor`). Flown on the DLL with the AH-64D 2026-12-28 and accepted.
- **EVERY HELICOPTER NEEDS A NEW `gndEffValue`.** Ground effect is by the rotor hub's height, the center of the disc, over what is under the
  aircraft (the author, 2026-12-25). It was by the aircraft's own height: its wheels or skids in Arma, its model's origin in DCS. The hub never
  reaches the ground, so a pack left as it is loses ground effect. `gndEffValue` is now the thrust multiplier with the hub AT the ground, fading to
  1.0 with the hub one rotor diameter up. To keep what a pack had on its gear: new = 1 + (old - 1) / (1 - hub height on its gear / rotor diameter).
  The AH-6J's is changed, 1.225 to 1.331, its hub 2.68 m up on the skids. The AH-64D's, UH-60's, OH-6A's and EC665's are too. Still to do, each in its own update:
  every other pack. The fits do not move: the rig is out of ground effect. SQF and DLL alike (`simpleRotor`). Flown in DCS and Arma 2026-12-25.
- **A surface's table may carry a moment coefficient.** A fourth number on a `coefTable[]` row is CM, on the surface's area and its
  length along the chord, + turning the leading edge the way the surface faces. A row with three numbers has none, so no pack moves
  until it adds one. In the SQF, the rig and the DLL alike (`aeroSurface`, `aeroSurfaceGroup`, `aeroSurfaceAddForce`; the airfoil
  and fuselage tables are four numbers a row in the DLL). The OH-6A's fuselage top and side have it: the top from NASA
  TN D-1363, the side's slope from the OH-6A's yaw stiffness in NASA CR-3144 (Table II-4, 100 kt) into Padfield's Table 4B.4
  past 70 deg. Every OH-6A table is refitted on it, 2026-12-18. Flown on the OH-6A 2026-12-18 18:31; its cruise sideslip is about what
  it was, 7 deg from 70 to 110 kt. The AH-64D's top and side have it from the CAMRAD II paper's wind tunnel slopes (Table 3),
  shaped as the OH-6A's, and every AH-64D table is refitted on it, 2026-12-18. Flown on the AH-64D 2026-12-18 19:16; its pitch
  and roll too hot, the author. It is refitted since (the AH-64D pack).
- **Full stick reaches the stop from any trim.** One law for pitch, roll and the pedals, `bmkhs_fnc_inputFromTrim`: the input is the share of the travel from the trim to the stop on its side. Added to the trim, as it was on 2026-12-26, a
  forward trim left the aft stick short until it was trimmed again (the OH-6A, 2026-12-29). It takes the place of `bmkhs_fnc_inputGetInterp`, whose law it is: a pack that draws the stick or pedals calls the new one. The rotors, force trim,
  control mixing, sticky keys, auto pedal, the keyboard's rate command, the control display and the DLL all use it. Flown on the SQF and the DLL with the OH-6A 2026-12-29 and accepted.
- **A turn rate is deg/s at the fit weight, out of ground effect, the SAS off.** `pitchRate` and `rollRate` are how fast the aircraft is turning one second after full stick, the same at every airspeed, the net torque inertia x rate / time; `yawRate` is how fast the hover is turning against the torque one second after the pedal
  goes to its stop. Or the author gives the pedal left in a hover at maximum gross mass, and it is a result. `ratefit.py`, `tailfit.py` and `windtunnel.py` read them alike. The first two print the net torque.
  `rateStick`, `smallPitch` and `smallRoll` are gone from the targets files.
- **The pedals fade smoothly out of the hover.** `tailfit.py` solves every airspeed column: with `rateYaw` given, the response falls from the hover's to it in the shape of the pedal curve, there at neutral, to 1%; without it the pack's own fade is kept, as the UH-60's. Going straight to the slower one swung the AH-6J at
  20 kt, and too slow a one left it short of left pedal in a climb (both flown 2026-12-26).
- **The aircraft are fitted ball centered,** `--wings-level-from 40`, and a tail has a column every 10 kt. Fitted at no sideslip, the AH-6J's pedals were neither neutral nor
  0.25 left at the speeds they should be.
- **The cyclic's coefficients are tables of stick by airspeed, as the tail rotor's are.** A main rotor takes
  `pitchLiftCoefTable[]` and `rollLiftCoefTable[]` in place of the numbers `pitchLiftCoef` and
  `rollLiftCoef`, which Core no longer reads. The formula is the one it was: the stick times its
  coefficient, scaled by `cyclicFade[]`, added to the lift the collective has the blades making. One
  number gave each stick step the same push whatever the trim, so an aircraft trimmed off center
  pitched and rolled faster one way than the other; a table gives each side and each speed its own. The
  tandem numbers (`tandemPitchLiftCoef`, `tandemYawLiftCoef`) stay.
- **The turn rates are set in the pack's rotors, once.** `pitchRate` and `rollRate` in the main rotor, `yawRate` in the tail, deg/s, the SAS off. The tools tune to them, a held key and full mouse travel ask them, and a tap asks a quarter.
  `rateCommandPitch[]`, `rateCommandRoll[]` and `rateCommandYaw[]` are gone, and so are the targets files' rates: the tools stop on one that still has them. A pack without the rates has no keys on that axis, and Core says so. The UH-60, AH-64D, EC665, OH-6A and AH-6J have them. SQF and DLL alike (`simpleRotorVariables`, `inputVariables`). Flown on the UH-60 on the DLL 2026-12-27.
- **EVERY HELICOPTER NEEDS ITS CYCLIC CHECKED OR REFITTED: a stick gives the same rate at any collective, and a hard pull digs in.** A main rotor's pitch and roll damping is now the lift that holds `fitGrossMass` level, by the air's density and the rotor's speed. In 1.6.1 it was a
  share of the lift the rotor made, so a stick did less at high power and more pushed over. Over 1 g it grows to 1.8 times that at 3.5 g, then falls off smoothly (`ROTOR_DAMP_G_GAIN`, `ROTOR_DAMP_G_PEAK`, core.hpp): in a break turn the nose keeps coming past about 2.5 g. SQF, DLL and rig
  alike (`simpleRotor`). Flown on the DLL on the UH-60 2026-12-27, to 4.9 g, and the AH-64D 2026-12-28. The UH-60, EC665, OH-6A and AH-6J are refitted since, NOT FLOWN. The SQF is not flown.
- **`loopbench.py` flies auto pedal on an aircraft with wheels** that has no `autoPedalCollective[]`, as Core does. It stopped on it.
- **The gross weight adjustment on the rotor's lift is held as one multiplier.** `_weightLoss` in
  `fn_simpleRotor` is now `_gwtLiftScalar`; the sum is the same.
- **Swept panels have their true area.** `bmkhs_fnc_mathGetArea` was exact only for a panel whose corners lie
  on a circle and read any other too big: the OH-6A's upper fin by 12%, its lower fin by 3%, its stabilizer
  not at all. It now takes half the cross product of the diagonals, which is exact for any flat panel.
  Wings, fins and fuselage sets with swept or uneven panels make less force, so every pack's fins and
  fuselage sides need checking against their fits. A rectangle or an even taper is unchanged.
- **Every aerodynamic surface acts as one.** Wings, fins, stabilizers and the stabilator now go through
  `bmkhs_fnc_aeroSurfaceGroup` as the fuselage sets do: the strips are put together into one element, their
  summed area at their area-weighted point, chord and normal. A twisted surface flies at its average angle,
  and a surface no longer resists turning about its own middle, so a pack whose one surface spans both
  sides loses that part of its roll damping. On the OH-6A's rig the aircraft's roll damping went down by
  about 3% from 70 to 130 kt; pitch, yaw and the trims moved by no more than the last printed digit.
- **A split vertical fin is a vertical fin.** Any wing whose name starts with `verticalFin`
  (`verticalFinUpper`, `verticalFinLower`) is lost with the fin or the tail boom. Only a wing named exactly
  `verticalFin` was, so the OH-6A's two kept flying without their boom. `leftVerticalFin` and
  `rightVerticalFin` still go with the stabilator, as end plates.
- **The stabilator's schedule carries its own speeds.** `heliSimStabTable[]` takes a first row of airspeeds,
  `{"A/S", 30, 40, ...}` in kt, as the rotor tables do, and is checked as the aircraft loads
  (`bmkhs_fnc_mathBuildInterpGrid`). `fn_wing` had 14 speeds written into it and the AH-64D's rows have 15
  values, so above 57.5 kt each value was flown at the next speed up: at 80 kt, 7.5 deg trailing edge down for
  5.1. How the stabilator moves, its damage and its DC bus are unchanged. The rig (`airframe.py`) and the
  aerosurface generator follow. **Required in every pack with a `stabilator`**: without the row Core logs the
  table and the stabilator sits at 0 deg. Flown on the AH-64D 2026-12-16.
- **Every pack has to change before it flies on this release.** A main rotor without the two tables has no
  cyclic lift, only disc tilt, and Core logs each missing table by name. `ratefit.py` solves them and
  `tailfit.py` solves the tail rotor for the new pedal law. The aircraft guide's new section, "Refitting an
  aircraft, start to finish", has what to change in the pack, every part's source, the order, the
  autorotation check and how to read the flight.
- **Packs that draw the stick or pedals** have to take the new sum. The AH-64D's `fza_anim_fnc_getEffInput`
  repeats the old one (`fn_rotorAnim.sqf`, `fn_controlsAnim.sqf`): it should call
  `bmkhs_fnc_inputFromTrim` and hold it to -1 to 1.
- **A simple rotor resists the airframe's turning on every aircraft.** Its hub, and each blade
  position's inflow, took the airframe's turning only while Core's rigid body moved the aircraft.
  On an aircraft Arma's physics turns, and on the AH-64D while a wheel touched, they met the air at
  the center of mass's velocity, so a yawing tail rotor or a pitching or rolling main rotor did not
  resist the rate. They now always take the velocity at their own points: the center of mass's
  plus the airframe's turning. Steady flight is unchanged.
- **An aircraft placed with its engine on starts running.** An engine already on
  at the aircraft's first frame starts at governed speed with the rotor, where it started from rest. Placed in the
  air, the controls start in trim for its speed and height: the collective holds there until the lever, or a
  collective key, takes it, and a centered stick and pedals hold the aircraft. A trim over the engines' continuous
  torque is not flown: the aircraft descends at that torque, and Core says so. An engine started by the pilot starts
  as before. Flown in Arma on the OH-6A 2026-12-16: it starts and flies, with a torque spike, 2% at 0.3 s to 100% at
  1.2 s for the 64% the trim needs, the rotor down to 91% in between. The AH-64D, with systems, started with its engines
  off and fell. Both are changed below. Flown in Arma 2026-12-17: the airstart works. The log has the AH-64D, placed at 144 ft:
  97% torque and 101% rotor from the first row, steady for 12 s with the buses and hydraulics up. The OH-6A and a start on the
  ground are not in that log.
  - **The engines start at the trim's torque**, not at idle Ng: Ng, TGT, torque, the governor and the rotor speed all
    start where they would settle (`bmkhs_fnc_engineSeedLoad`, `bmkhs_fnc_turboShaftEngineSteadyState`).
  - **It works with systems (`useSystems = 1`).** The power levers go to FLY and the systems are solved once, so the buses
    and the hydraulics are up before the controls are trimmed. On the ground the same, with the controls left at rest.
  - **A control can declare `running`**, the position it sits at on an aircraft placed running. **Required on the battery
    switch of a pack with systems**, or its buses start dead.
  - **The parking brake is released in the air** and stays set on the ground.
  - **An aircraft with wheels knows it is on the ground on its first frame.** The wheels were sat down after the engines,
    so one placed running on the ground was trimmed as if it were flying.
  - **The stabilator starts where its schedule has it**, and is trimmed there. It started at 0 deg and travelled.
  - **It starts level in the air.** It fell freely until Core's first frame and the trim held the sink it had
    by then: 434 ft/min on the AH-64D. The vertical speed is now set to nothing before the trim
    (`bmkhs_fnc_trimSeedVelocity`).
  - **Too heavy to hold level at the speed it was placed with, it starts with forward speed.** The airspeed is
    raised along the nose 5 kt at a time, up to 80, to the first that holds it level inside the continuous torque, and Core
    says so. With no such speed it descends at that torque, as before.
  - Both flown in Arma 2026-12-17, placed at 0 kt. The AH-64D, 9,039 kg: level at 20 kt, 99.6% torque, 0 ft/min. The OH-6A,
    1,089 kg: level at 5 kt, 66.9% torque, 99.0% rotor, 0 ft/min, and no torque spike. A start on the ground: Hot Start, below.
- **Hot Start: a checkbox in the Eden editor.** Ticked, an aircraft placed on the ground with a player aboard starts with its
  engines running and the parking brake set. With nobody aboard, or only AI, it starts cold; AI crews come with the AI update.
  Off by default. A pack adds it with `BMKHS_EDEN_HOT_START`, from the new `edenAttributes.hpp`. Flown in
  Arma 2026-12-17 on the AH-64D: 101% rotor and 19% torque at the first row, 0.24 s in, held on its wheels with the brake set.
  On the OH-6A the same day: 99% rotor and 15% torque at 0.16 s.
- **An aircraft spawned in the air with nobody aboard goes on the ground, cold.** It fell. It is held where it spawned for 1 s,
  so a mission script can put a crew in, then set on the first surface under it: a roof, a deck or the terrain. Over open water it
  still falls in. An aircraft carried, slung, or emptied later is not touched. Every aircraft, no pack change. Flown 2026-12-17: it goes
  on the ground. **Known bug, to fix: it is on the ground with its engine running, not cold.**

### Flight controls
- **The keys' and the mouse's rates are the aircraft's.** They were Core's, the same for every aircraft: 15 deg/s
  for a tap, then 60 in pitch, 120 in roll and 45 on the pedals under auto pedal. An aircraft whose full stick gives
  less than that had its stick put on the stop by a held key. They are now the rotors' `pitchRate`, `rollRate` and `yawRate`,
  a tap a quarter of them. The held rate is also full mouse
  travel's, and the fastest the aircraft is brought back to the attitude it holds. **Required in every pack**: a
  missing rate is a config error, and the keys and mouse do nothing on that axis.
- **So is the rate a held pedal turns at on the wheels**, 20 deg/s before: `autoPedalTaxiRate`. **Required in every
  pack with wheels.**
- **A stick, pedal, lever or mouse has to move to take its control.** It takes an axis from the keys or auto pedal once it has moved 0.01
  of its -1 to 1 from where it rested; a key takes it at once, as before. One function decides it, the same in Arma and DCS
  (`fn_inputScheme`). In DCS any change took it, and rudder pedals jittering by 0.004 kept auto pedal off. Flown in both 2026-12-24; a real pedal taking over was not logged.
- **Auto pedal: a pedal turn in the hover eases in, and holds the heading it stops on.** An OH-6A's held key asking 45
  deg/s reached 98 on the second of two quick turns, and the nose swung after the release. This is the DLL branch's auto
  pedal, flown on the AH-6J in DCS. Every aircraft's hover changes; forward flight's keys and the wheels do not. Flown on
  the OH-6A 2026-12-16: a tap did nothing, which the next entry changes.
  - The rate a held pedal asks builds from nothing at `RATECMD_EASE_YAW`, 80 deg/s2, so it asks 80 deg/s after a second (30 until the UH-60 flew, 2026-12-27). It was all there at once, with the
    foot stroking at its full pace.
  - The yaw trim is the pedal that holds the heading: in the air the foot settled with the pedal released. It was the foot
    wherever it stood as a key went down, mid-stroke too, and the next turn and its release worked from that.
  - The heading hold starts on the trim, its derivative on the yaw rate, not on the foot mid-ease.
- **Auto pedal: a tap of a pedal key in the hover moves the heading 1 degree.** A key down no longer than
  `AUTOPEDAL_TAP_TIME`, 0.25 s, moves the heading held by `AUTOPEDAL_TAP_DEG`; three taps move it three. Held longer it is
  a turn, as before, its rate counted from the press. The tap's rate is now for the keys past the hover.
  The mouse has no tap. Flown on the OH-6A 2026-12-16.
- **Auto pedal moves with the collective.** The foot waited for the nose to move, so it was late at the pickup and slowing into the
  hover. The pack's `autoPedalCollective[]`, {pedal per unit of collective in the hover, kt}, now moves it with the lever, against
  the main rotor's torque. It fades out as the aircraft accelerates, to nothing at the row's speed, and washes back in as it slows. The
  loops carry the rest. Nothing changes on the wheels. **Required in every pack with skids**: without it Core logs a config
  error, the foot does not move with the collective, and it stays at neutral until the aircraft is off the ground. Flown on
  the OH-6A in Arma and on the AH-6J in DCS 2026-12-24; no pedal key was pressed in the Arma flight.
- **Auto pedal on skids holds no heading.** On the ground the heading hold wound the foot
  over against a nose the skids hold: the OH-6A sat four minutes, reached full right pedal, and swung right at lift-off.
  The foot is on the collective's pedal there, neutral at flat pitch, and the hold in the air starts on it. Holding no heading was
  flown on the OH-6A 2026-12-16, with a set lift-off pedal in place of the collective's.
- **Going from the HOTAS to the keys in the hover**, auto pedal takes the pedal and the heading from where they are. It kept
  the ones from before, and the first key press could swing the nose to an old heading. Not flown yet.
- `bmkhs_rtrThrust` now holds the default rotor model's thrust too, on the machine that flies the aircraft. It stayed 0.
- **The keyboard collective moves at the same speed at any frame rate.** Held, it moves a quarter
  of its travel a second. Each frame it was rounded to steps of 0.005, so its speed followed the
  frame rate - 0.225 to 0.45 a second between 30 and 90 fps - and above 100 fps a frame's move was
  under half a step, rounded away: the lever did not move. The rounding is gone, and the lever
  stops wherever it is released.

### Performance
- **A rotor or wing table is read at the four cells around the aircraft's speed and control, not worked out across its whole
  width.** `bmkhs_fnc_mathLinearInterp2D` interpolated every column of the table on each read, and the simple rotor read its
  drag table four times for one answer. The answers are the same. For two simple rotors that is 7 reads a frame where it was 13.
  On the AH-64D `physicsMs` went from 4.75 to 3.75 (medians of two flights), and the whole frame did not change. Flown 2026-12-16.

### Flight log
- **A column for each part of Core's frame cost**, after `gameMs`, ms per frame like the ones before them: `stateMs` (repair,
  environment, velocities, accelerations, altitude, g), `fuelMassMs`, `enginesMs` (engines, transmission, Nr), `systemsMs`,
  `rotorsMs`, `surfacesMs` (fuselage and wings), `wheelsMs`, `rigidBodyMs`, `effectsMs` (damage effects, network), `displaysMs`
  (control and engine displays), `logMs` (this log) and `readoutMs` (the flight model debug readouts). With `controlMs` they
  add up to `coreMs`; `rotorsMs`, `surfacesMs`, `wheelsMs` and `rigidBodyMs` add up to `physicsMs`. Flown on the AH-64D 2026-12-16.
- **`packMs`, the pack's own work each frame**, as `name:ms` separated by semicolons. A pack gives its figures with the new
  `bmkhs_fnc_debugPackCostAdd`; the column is blank for a pack that gives none. Flown on the AH-64D 2026-12-16.

### Tools
- **`trim6.py`'s march no longer hangs.** `sweep()` stepped back to any asked-for speed between `kt - 5` and `kt`; at a speed
  off whole knots `(k + 5) - 5` can round under `k`, so it trimmed that speed again for ever. It now looks back to the speed it just trimmed. Whole-knot speeds march as before.
- **`rotortables.py` prints its airspeed keys as given.** Its columns were rounded to 0.01 m/s on the way in, so 10 kt went
  out as 9.99, 30 as 29.99, 60 as 60.01 and so on, and every paste needed its keys fixed by hand. They are now held as Core
  reads the pack's knots, unrounded, through `airframe.KNOTS_TO_MPS`; its own `0.514444` is gone.
- **Every tool ships.** The release took six of `python/dev`'s scripts by name, and the shipped `airframe.py` imports
  `flightlog.py`, which was not among them: `airframe.py`, `airflow_trim.py` and `drag_trim.py` stopped on their first line.
  The release now takes every script in `python/dev`, `python/tools` and `tools` (`.hemtt/project.toml`), so each tool ships
  with what it imports.
- **One table layout, one writer.** Every config table is written the same way: the first row set in one space,
  every other opening on its comma, the braces lined up and the columns right-aligned (guide, Step 3). New
  `python/dev/hpp.py` reads the config files (`parse_hpp`, moved there from `engine.py`) and writes a table into a
  pack's file in place, the rest of the file untouched and a comment at the end of a row kept with it. Every tool prints
  its tables through it: `rotortables.py`, `ratefit.py`, `tailfit.py`, `sidefit.py`, `drag_trim.py`, `forces.py`,
  `compressor_map.py` and the aerosurface generator. `python python/dev/hpp.py <bmkhs_config>` puts a pack's tables in
  the layout and writes a file only when it reads back every value the same. The generator writes the panels' corners
  unpadded, as `hpp.py` reads them back, so neither rewrites the other's file. Every file they write is LF, whatever it
  had: GitHub Desktop's git checks files out CRLF, and a pack's mixed-line-ending hook refused the ones kept that way.
- **No tail rotor.** `trim6.py --no-tail-rotor` trims each speed again with the tail rotor out (no thrust, no power, a tail
  rotor drive failure) and the pilot's pedal held, beside the trim with it.
- **`sidefit.py` fits the sideslip the free trim flies.** It solved each speed with one fraction at every airspeed, but the
  trim reads the table at the speed in the rotor disc's plane, a little under the airspeed, so the free trim landed elsewhere:
  3.89 for 3.3 deg at 140 kt on the AH-64D. Each speed is now solved with the whole table in place and every speed again until
  no cell moves, written to five decimals: 40 to 140 kt land on their targets. 20 kt is 19.24 for 20.
- **`hpp.py`: one value written.** `get_field`, `set_field` and `write_field` read and write a single value
  (`airfoil = "NACA 4418";`), logged like a table; `get_table(..., raw=True)` gives the cells as written.
- **The fitting tools write the pack.** `rotortables.py`, `ratefit.py`, `sidefit.py`, `tailfit.py` and `drag_trim.py` write
  their tables into the pack on every run through `hpp.write_table`, and log every cell that changed, old and new, to
  `--log`. A fit with problems is written as reached, its problems listed after, exit 1; `ratefit.py` and `tailfit.py` write
  their best pass when the rates do not settle, and `ratefit.py` holds a speed that loses its trim at the lowest it trims at,
  fits the rest and writes them, the held speed listed as a problem (2026-12-22; it wrote nothing before). `--check` writes
  nothing. The UH-60's cyclic and tail, written this way, are flown 2026-12-27.
- **The targets file holds every input.** Torque is no longer a column: `curve = kt:torque% ...` is the power curve and each
  row's torque is read off it. `hover`, `peak`, and the optional `maxEndurance` and `hoverColl`, are the main rotor's.
  `rotortables.py` takes them from `--targets` in place of its command line; `--cruise-pitch` and `--cruise-kt` are gone.
  A targets file that still has a torque column is refused, and is converted when its aircraft is next fitted. The UH-60's is.
- **`drag_trim.py` fits every front drag row to the torque at max range speed.** Max range is the speed of the most distance
  per unit of fuel, given by the pack author at 0 ft (`maxRange`); its torque is the curve's there. Each row above is both
  times its share of 0 ft's (`maxRangeAlt`, `maxRangeShare`, `maxRangeTorqueShare`; the AH-64D's from `TASTable`'s RNG and
  RNGQ at 15 C). Each row, 0 ft included, is solved by a secant on its coefficient to within 0.005 of its torque. It reads the
  targets file in place of a chart file.
- **`hpp.write_table`.** Writes one table into a pack's file in place, LF, and appends to a log the time, file, class and
  table, then each changed cell by its row key and column header, old and new. An added or removed row is logged as that.
- **`tailfit.py` can fly level flight's pedal on a curve of the pack author's own.** `pedalCurve` in the targets file, kt:pedal points: a smooth
  curve from the hover's pedal through them, in place of the power curve and `pedalNeutral`. On the OH-6A the power curve put 130 kt at 0.95
  left, next to the stop, and right pedal there was far too quick. A targets file without it is fitted as before. Flown on the OH-6A 2026-12-24.
- **`rotortables.py` starts its hover from the pack's own drag.** It looked for the hover collectives on a made-up drag, about three times
  the OH-6A's, and with the pedal solved that ran the tail out of pedal: the OH-6A's fit stopped there on 2026-12-24 with nothing written.
  Targets, tolerances and method are the same; a pack's hover collectives may come out a little different.
- **`rotortables.py` trims at the solved pedal.** Its trims balanced pitch, collective and fore-aft stick with the pedal at 0,
  so the tail took zero pedal's power and the fit's torque was not the one `trim6.py` shows: the AH-64D's new tail hovered at
  94% in rotortables and 101.5% in `trim6.py`. Every trim is now `trim6.py`'s six-axis one, pedal, both cyclics and bank or
  sideslip solved. New `--wings-level-from`, as the other tools. On the AH-64D the two agree within 0.1% at the eight other speeds
  `trim6.py` prints (0, 20, 70, 90, 100, 120, 130, 140 kt, 18,000 lb); at 40 kt rotortables trims at 62.1% and `trim6.py` does not trim. The UH-60's rotor, fitted this way, is flown 2026-12-27.
- **The aerosurface generator keeps what you tuned.** `fm_generateAeroSurfacePoints.py` wrote both files in
  full every time, every value back at its default. On files that are already there it now replaces only each
  surface's `panels[]` and `facing` and the placement; airfoils, scales, tables and comments stay. A surface
  new to the model is added at the defaults, and one the file has and the model does not stops the tool. To
  start a file over, delete it first. It also takes `verticalFin` with a word after it as a surface of its
  own, and a triangle's corner order no longer depends on rounding.
- **The aerosurface generator takes a model exported as triangles.** It refused any selection with more than
  one face, so an fm.p3d whose quads had been cut in two could not be used. It now joins a selection's faces
  along the edges they share and keeps the outline, and passes over a reference line drawn as a face with no
  width. Models made of quads give the same panels as before. The OH-6A's new fm.p3d is the first.
- **Every fitting tool says what is wrong.** A speed that does not trim printed "NO" or "does not trim". `trim6.py`,
  `windtunnel.py`, `ratefit.py`, `sidefit.py`, `tailfit.py`, `rotortables.py`, `drag_trim.py`, `airframe.py` and `sixdof.py`
  now say which control is at its stop and which force or moment is left over. `ratefit.py` and `tailfit.py`
  print each pass's worst miss, and where they run out of passes every stop still off, with its rate, target, cell and the
  passes before it, then the best pass; `ratefit.py` prints that pass's rows and their check too. They printed one rate at one
  speed.  What the tools solve is the same.
- **The rig flies an aircraft with no SAS as Core does.** `sixdof.py`'s `sas_rows()` gave a pack
  with no `FMC >> Sas` class the default authority, 0.2 pitch and 0.1 roll, where Core gives it no
  SAS at all (`fn_fmcVariables`). No `Sas` class now means no gain and no authority. `sixdof.py` and `loopbench.py` are unchanged for such a pack - their SAS
  gain was already 0. A pack with a `Sas` class is unchanged.
- **`tailfit.py` fits the tail rotor from the pedals' turn rates and level flight's pedal.** It solves and writes the
  tables. Full pedal against the torque is the anchor, solved for the turn rate. Zero pedal cancels the main
  rotor's torque on the ground, the collective full down. The other stop is on the line through the two. Over the speed range level
  flight's pedal follows `pedalCurve`, or without one the power curve, neutral at `pedalNeutral`. Three rows, no `controlMap[]`, `--check` fits nothing. It is
  the procedure for every aircraft, the author's, 2026-12-23, first flown that day on the AH-64D and the UH-60 (Core 1.6.1).
- **A pedal margin is the share of the torque side's travel left to its stop.** 40% puts the hover at 0.6 against
  the torque, 0.4 from the stop. `trim6.py`'s `hover_pedal` took it of the whole travel and gave 0.2; `tailfit.py`
  printed the travel left the same way. Both fixed; the OH-6A's targets hover pedal is -0.600 (was -0.200). The AH-64D's is
  -0.600 too (was -0.33, its 33.5% margin misread), the author's choice, 2026-12-18. Flown on the AH-64D 2026-12-18 19:16.
- **The aircraft guide: a tuning pass runs to the end.** Its first rule is "I WILL NOT STOP UNTIL AN ENTIRE TUNING PASS IS
  COMPLETE", the author's own, and each place in the steps where the work had stopped to ask now says to carry on.
- **`windtunnel.py` runs a speed whose targets give no pedal**, on the pack's own trim pedal.
- **`windtunnel.py` takes a tail rotor table with any number of rows**, and prints how fast the hover turns at full stick and full pedal, each way.
- **`loopbench.py --stick` re-flies a logged upset on the pilot's own cyclic.** The bench flew the cyclic
  with its own hands, holding the logged attitude, so it could not show what the stick did. With `--stick`
  it flies the logged cyclic over the logged force trim, from the logged rates, and prints pitch and the
  three rates beside the flight's. The hands now start from the stick under 1.7.0's input law.
- **`loopbench.py --hover` flies auto pedal whole**: the heading hold in the hover, the pilot's pedal key and its rate
  command, nose-to-tail and the ball. It flew forward flight only, so the hover's rows had no tool. The key is the log's,
  or `--keys` from a trim, and rows for `pidRateCommandYaw[]` and `pidAutoPedalHdg[]` can be flown beside the pack's. For
  each press it prints the rate reached, the time to stop, how far the nose came back and how far it had moved by the next
  press. It has no ground, so it cannot show a lift-off.
- **`loopbench.py --ntt` and `--feed`** fly auto pedal whole on another `pidAutoPedalNtt[]`, and each again on another
  `autoPedalCollective[]`, `0,40` being none.
- **`windtunnel.py --fuselage-tilt`** turns the fuselage's panels about the center of mass, as a what-if.
- **`engine.py`'s `max_power()` takes a torque and a TGT to stay inside.**
- **The guide enforcer comes with Core** (`.claude/agents/guide-enforcer.md`), for every pack. It is a Claude Code agent that checks
  fit work against the aircraft guide and the author's own rules, and answers PASS or FAIL. It changes nothing. It names no one's
  folders now: run from a pack's repository, it is given the paths to Core and the pack.

## 1.6.1.1

### Low frame rates
- **The aircraft no longer oscillates at low frame rates.** On the keyboard and mouse, under about 16 fps, it rolled from side to side with the
  cyclic going stop to stop and no key pressed. Core worked a frame whole, however long, so the damping corrected once a frame, and too far.
  A frame over 0.04 s is now worked in steps, three at most, for the aircraft Core's rigid body moves (`useCoreRigidBody`): the AH-64D, UH-60,
  OH-6A, AH-6J and EC665. At 25 fps and over nothing changes. Reproduced on 1.6.1.0 with the UH-60, and flown fixed at 10, 5 and 1 fps, 2026-12-27.
- **The flight log gains `steps` and `stepMs`,** the steps the frame was worked in and how long each covered.

### Controls
- **Keyboard proportional collective,** a setting, on by default. A held collective key climbs or descends at 500 fpm, and the collective
  moves to keep it there as the aircraft pitches. Released, it levels off: under 40 kt it holds its height, faster the collective stays where
  it is, but for the lift a bank costs, up to a standard rate turn. It never goes past the engines' continuous torque, TGT or Ng, so an
  aircraft too heavy to hover inside them does not lift off. With no engine driving the rotor the collective goes down by itself, and then the
  keys move it directly. HOTAS collectives are not changed, and no pack needs a change. Flown on the UH-60 2026-12-27.
- **The flight log gains `pcState`, `pcFpm` and `pcRoom`,** the proportional collective's state, the climb it asks for and its room to a limit.

### Settings
- **Fixed Test Gross Weight and Test Gross Weight (lbs) are out of the options.** They are for testing, and are set from the debug console.

## 1.6.1.0

### Multiplayer
- **Every machine keeps every aircraft current.** Core unpacked the owner's packed running state
  only for the aircraft the player was crewing, so a player standing outside had the engine and
  rotor state of an aircraft they had never been in at its seeds, and of one they had got out of
  at the moment they left. Sounds driven from that state - the AH-64D's rotor, engine, light-off,
  engine-out and blade loading - stayed silent or froze for anyone outside. Core now unpacks it for
  every living aircraft the machine does not own (`bmkhs_remoteHandler`, which replaces
  `bmkhs_crewedRemoteHandler`), and builds that machine's copy of the config if it never had one.
  No network traffic is added: the packet already went to every machine. Each machine now spends
  the unpack on each remote aircraft.

### Tools
- **`tailfit.py` and `windtunnel.py` fit a clockwise main rotor.** Both assumed left pedal raises
  the tail rotor's lift, as it does with a counter-clockwise main rotor: `tailfit.py` dropped the
  sign of the yaw moment per unit of tail lift, and both picked the side of the tail's drag polar
  from that. On a clockwise rotor (the EC665) `tailfit.py` wrote the pedal rows reversed and
  `windtunnel.py` read the other side's drag. Both now take the side from the table. The AH-64D's
  and UH-60's output is unchanged.
- **Fit record: the EC665 Tiger's, refit on the rigid body.**
  `python/dev/fits/ec665.txt` carries the 2026-12-12 whole aircraft fit with its targets in
  `ec665_targets.txt`, each number's source named: the main rotor mast tilted 3 deg forward (the
  pack author's figure) with 129 kt trimmed at it, the centre of mass read in game, main blade
  chord 0.52 m from Eurocopter's rotor loads paper, cone 6.74 deg, the fins mirrored. Against the
  targets: torque -0.3 to +2.6 points off the power curve, 129 kt 3.32 deg nose low against 3, pedal
  within 0.000 and sideslip within 0.02 deg of the targets; the front drag above sea level (stand-ins
  rising as the AH-64D's do, no Tiger altitude chart) not fitted; the forward-flight auto pedal limit
  0.50, as the AH-64D's and UH-60's, the user's choice. After the first flight the full-stick pitch
  rate target went from 94 (the AH-64D's) to 120, the user's choice: the UH-60's starting figure,
  which no source gives. That refit was flown 2026-12-13: hover authority as wanted, pitch authority
  falling off in forward flight, measured to the horizontal stabilizer's pitch stiffness (about six
  times the AH-64D's at 138 kt). Changed after it and refit from step 1, flown 2026-12-13: the tail
  geometry from the pack author's measurements on a three-view drawing (fins toed 7 and 6 deg, the
  tail rotor canted 5 deg, the mast 1 deg right), the stabilizer in 0.4 of the free stream's dynamic
  pressure, the user's choice, and the end fins on a flat-plate section of their own ("Laminar Flat
  Plate"); the stabilizer and centre fin kept on the NACA 4418, the stabilizer the user's choice on
  the record's measurement. The refit: 129 kt 3.13 deg nose low against 3, torque -0.5 to +2.3
  points off the power curve, stable at every speed in the rig. Flown: "flies great, no major
  issues" (the user); the torque still hitched at some collective positions - a step in its
  compressor map, smoothed (`compressor_map.py`, below).
- **Aircraft guide: stand-in front drag, and step 9's rows.** Main rotor fit step 7 gives the
  stand-in front drag rows above 0 ft for an aircraft with no max range chart, the method the
  UH-60, OH-6A and EC665 Tiger use. "Fitting the whole aircraft" step 9 names the rows each axis
  scales, and says to write each gain to 4 significant figures.
- **Aircraft guide: a section of your own.** How to make an airfoil section in the pack's file,
  with the AH-64D's fin and the EC665's flat plate as examples, and where the plate's numbers come
  from (NACA TN 3221, a laminar-start flat-plate skin friction).
- **Aircraft guide: reversing a face without Object Builder.** Section 3 says where a face's corners
  sit in the .p3d and how to write them back in reverse order, with the EC665's stabilizer and
  centre fin as the example.
- **Aircraft guide: the ball on a display the pack does not own.** "Core's rigid body" says how
  to draw Core's ball on another mod's helmet display: reopen its ball bone on a user value and
  set it on each crew member's own machine, with the EC665's Tiger HMD as the example. On it the
  ball drew on the high side with BW-Mod's own ends (2026-12-13), so the guide says to check the
  side in game. With the ends swapped it reads correctly (flown 2026-12-13, both seats).
- **`compressor_map.py` prints a smooth map, and checks it at low frame rates.** A step in a
  compressor map - airflow and the turbine's share jumping across a short stretch of Ng - makes
  torque against Ng near vertical there, and below about 25 fps the governor carries Ng over the
  step and back every few frames: the torque cycles at a held collective. The EC665 had one, four
  scaled T700 rows its 1.2.1.0 rebuild kept that the generator drops, and cycled 0.10-0.83 peak to
  peak at 22-15 fps in the rig: the torque hitch its flights reported. The generator now smooths
  what it builds: from just below the lowest rating every column is a monotone cubic, a row every
  0.005, and airflow and the turbine's share are one cubic fitted to the ratings, straight on past
  the highest - so a rating lands near its row, not on it (the EC665's within 1 point of N1 and
  9 C of T45 on the airflow trim its map was fitted on; today's trim lands them lower, a drift not
  looked into). `--smooth` smooths a pack's existing map without solving the ratings again. Its
  check also holds the collective from 0.30 to 1.00 at 20 and 15 fps: every line should read
  0.000. The EC665's smoothed map flown 2026-12-13: "everything checks out".

### Wheels
- **A model's own wheels on the ground are Core's.** Core handed the aircraft to Arma's
  physics for a second after any touch (`EpeContactStart`), so a model that keeps its wheels - the
  EC665 Tiger's cannot lose them - was handed over each time they touched under Core's: on the
  ground it was Arma's, held by Core's struts and the model's wheels both, and it bounced, the tail
  wheel on and off the ground about every half second (2026-12-13: pitch rate to 3.8 deg/s with the
  rotor turning; pitch -0.95 to -1.31 deg with it starting, where 295 touches in 80 s were every one
  the terrain with a Core wheel on the ground). What one of Core's wheels on the ground stands on -
  the terrain, a roof, a deck - no longer hands it over; touches with anything else still do. A
  first version covered the terrain alone, and on a roof it still bounced: every touch was the
  building, and Core had the aircraft in 28 of 208 log rows (2026-12-13). New
  `bmkhs_fnc_rigidBodyContact` and `bmkhs_wheelGround`, and a `CONTACT` line in the flight log for
  each touch. Flown 2026-12-13: on the terrain and on a tank top every touch with what the wheels
  stood on was ignored (4,043 terrain, 880 the tank); on the tank Core had the aircraft in 317 of
  327 log rows, no bounce.
- **The engine display shows the parking brake and the tail wheel lock.** `PRK BRK` while the
  `brakeControl` is on; for each castoring wheel with a `lockControl`, `TW LOCK` while its pin is
  in and `TW UNLK` while it is out, so the lock selected with the wheel more than `castorPinAngle`
  off centre reads `TW UNLK` until it swings back. The pin is now worked out each frame ahead of the
  parked hold, so a parked aircraft's is current, and published as `bmkhs_wheelCastorPinned`.
  Shown where the engine display is: `useSystems = 0`, or the debug setting, on the aircraft's own
  machine. Flown 2026-12-13 on the EC665: "everything checks out".

### For aircraft authors
- **Nothing changes in your pack.** A value in the packed state (`core/netState.hpp`, or your
  `netStateVars[]`) is now current on every machine, not only the crew's.
- **A compressor map you made with `compressor_map.py` stays as it is until you run it again.**
  To smooth it without solving your ratings again, run it with `--smooth`.

## 1.6.0.0

### Wheels
- **Suspension in Core.** An aircraft declares its wheels in `class Wheels` - any number, each an
  axle position, radius and static sag, braked or not, castoring or not - and Core runs them: a gas
  strut and damper per wheel, tire grip that holds a steady force at rest, a castoring wheel that
  trails its motion and pins when its lock is selected, and the aircraft placed on its wheels at
  load-in and held while parked. The AH-64D's suspension, ported from its pack and made general;
  the pack's own suspension code is gone.
- **Brake and lock are controls.** The wheels name a declared control for the parking brake
  (`brakeControl`) and each castoring wheel one for its lock (`lockControl`), so they bind, animate
  and network like every other switch.
- **Parking brake and tail wheel binds in Core.** "Parking Brake - Release/Set"
  (`bmkhs_parkingBrake`) and "Tail Wheel - Unlock/Lock" (`bmkhs_tailWheelLock`) step the controls
  `brakeControl` and `lockControl` name, in the "HeliSim Flight Controls" group. The packs' own
  toggle binds are gone.
- **Tires resist a turn.** Each tire touched the ground at a point, so nothing on the wheels stopped
  a turn - the tail rotor did it all. Now each tire's contact patch has twist friction, as a physics
  engine's torsional friction: each frame the torque that stops the turn, shared by the wheels on
  the ground, up to (2/3) x friction x load x patch radius per tire. The patch is the full wheel
  radius (`SUSP_TWIST_RADIUS`), more than a real tire, so a released turn stops and stays stopped. A
  swivelling castor turns on its swivel and has none; pinned, it has it. Needs the declared
  `inertia[]` (Core's rigid body).
- **Crew seats.** A control's `crew[]` names the pilot seats that can reach it - `"pilot"`, the
  driver, and `"copilot"`, the turret Arma marks `isCopilot` - required on the controls Wheels
  names. `bmkhs_fnc_controlCrewSet` is a crew member's move: refused from a seat not named,
  otherwise `controlSet` on the owner, sent from another seat as the CBA event `bmkhs_controlSet`.
  Core's bind rows call it. `bmkhs_fnc_controlCrewAllowed` asks the seat alone;
  `bmkhs_fnc_utilCrewSeat` names the seat.
- **Weight on wheels.** On an aircraft with wheels, `bmkhs_fnc_stateOnGround` is the squat
  switch: true while the wheel `weightOnWheels` names is compressed, or any wheel if none is named.
  Aircraft without wheels keep the `isTouchingGround` / radar altitude test.
  `bmkhs_wheelCompression` rides in the net state, so the answer holds on the crew's machines.
- **Core's rigid body has the aircraft on its wheels.** With `useCoreRigidBody` it handed an
  aircraft to Arma's physics on the ground, and Arma's damping held the yaw: a taxiing UH-60 turned
  at 3.4 deg/s on full right pedal against 35 kN m, the same at 3 kt as at 6 kt (2026-12-11). On
  Core's wheels the rigid body now keeps it on the ground: the struts and tire grip go through
  `bmkhs_fnc_utilAddForce` with every other force. Arma has it while it is held on its wheels, on
  the ground without wheels, and for `RIGID_BODY_CONTACT_TIME` after a contact - collisions stay
  Arma's - and a shut-down aircraft stays on the rigid body until it is held. While the rigid body
  has it the wheels read Core's velocity, rates and position: Arma steps the aircraft once more
  after each write. The position is the model center: the `getPosASL` point Arma places an aircraft
  by rides on the gear animation (0.26 m over the UH-60's stroke), so the struts read their own
  animation back through it. `bmkhs_fnc_suspensionCastor` takes the contact point's velocity and the yaw rate.
  Arma's wheels (`hasArmaWheels`) are gone - the UH-60 was the one aircraft on them and is on Core's
  wheels now - with `bmkhs_fnc_suspensionArmaWheels`, `bmkhs_wheelGroundVel`,
  `bmkhs_wheelWeightShare` and `bmkhs_fnc_suspensionContact`, its ray back in
  `bmkhs_fnc_suspensionWheel`.
- **Struts hold roll at any frame rate.** At a low frame rate the strut's spring was eased for
  stability on every wheel alike, which took the main gear's roll stiffness below the weight's own
  tipping moment: at about 19 fps the AH-64D fell 7-8 degrees onto one main, and lower still it
  went over. Each wheel now has a roll share, from its distance to the side of the center of mass -
  0 on the centerline, 1 at the widest wheel. A wheel that holds roll is not eased and takes the
  damper limit `SUSP_ROLL_DAMP_DT_LIMIT`; a wheel on the centerline keeps the ease and
  `SUSP_DAMP_DT_LIMIT`; one in between blends. The wheel grip's frame-time limits are its own
  constants, `SUSP_WHEEL_GRIP_STIFFNESS_DT_LIMIT` and `SUSP_WHEEL_GRIP_DAMPING_DT_LIMIT`, unchanged
  in value.
- **A held aircraft stays where it is.** The hold read and wrote its position at a point that moves
  with the aircraft's tilt, so a leaning aircraft stepped sideways each time the parking brake was
  set. The held pose is the model center now (`getPosWorld` / `setPosWorld`), in the hold and in
  the placing at load-in.
- **Aircraft guide: Core's wheels match the model.** "Wheels and suspension" gives the process:
  `extended[]` and `position[]` are the Memory LOD axle swung about its strut's pivot to the gear's
  own animation angles, extended and static, and `model.cfg` runs 0 to 2 at the same rate, so Core's
  wheels and the drawn ones meet in flight and at rest. The AH-64D's and UH-60's pivots and angles
  are tabled.

### Flight controls
- **The airspeed hold captures the airspeed once it settles.** On entry above `spdAboveKts`, an
  engage, a force trim release or a beep, it took the airspeed of that moment - mid-acceleration,
  so it pitched the nose up to slow back to it (UH-60 bench, 2026-12-10: -16.3 to -8.2 deg in 2.5
  s after the 50 kt switch). It now holds the attitude until the airspeed changes by less than
  `FMC_ATT_SPD_SETTLE_KTS` (0.5 kt/s), then holds that airspeed. One rule for all four;
  `FMC_ATT_SPD_DELAY_S`, the beep's 0.1 s timeout, is gone. Flown 2026-12-10 on the UH-60.
- **The airspeed hold eases in to its pitch limit.** A capture past 10 deg from level - accelerating
  nose down through `spdAboveKts`, an engage or a force trim release - stepped the reference to 10
  deg in one frame and put the attitude hold at its full authority: a pitch jolt (UH-60, 2026-12-10:
  -13.2 and -14.3 deg captured, 4.8 and 6.2 deg/s nose up). The reference now starts at the captured
  pitch and the limit closes in at `FMC_ATT_SPD_EASE_DPS` (1 deg/s), where the attitude loop's
  derivative (UH-60 kd 0.0457 x 1) stays under its 0.1 authority. Flown 2026-12-10 on the UH-60: the
  capture still gives attP -0.087 for a frame through the speed loop, and the climb-out kick is not this.
- **The input moves the control from its trim one for one.** `bmkhs_fnc_inputGetInterp` is now
  the trim plus the input, for pitch, roll and pedal alike, held to the trim ± 1 in `fn_inputWrite`.
  It stretched each input over the travel left on its side of the trim, so at a 0.65 forward trim a
  unit of aft input moved the control 1.65 and a unit of forward 0.35. The same push now does the
  same both ways at any trim; full input from a trim off center goes past that side's stop, where
  the disc tilt and the lift tables stop and the cyclic's differential lift keeps growing
  (`fn_simpleRotorControl` no longer clamps to ±1). The trim stays within ±1. The control display
  (`fn_ctrlVisUpdate`) holds the stick at the stop. Mirrored in the rig (`airframe.py`, `forces.py`,
  `engine.py`, `loopbench.py`, `tailfit.py`).
- **Auto pedal taxis.** A fourth regime, `taxi`, in and out on the squat switch, on the air's
  loops. Under 10 kt it holds the heading on the hover's `pidAutoPedalHdg[]`, against the torque
  as the collective comes up - the heading a released pedal turn stops on, held with no dead band,
  so the aircraft rolls straight on a castoring tail wheel; above 10 kt, on a takeoff or landing
  roll, it holds the nose on the direction of travel on `pidAutoPedalNtt[]`. The heading is held
  at every speed on the wheels, stopped included; a released turn's heading is taken once the yaw
  is under 2 deg/s and the foot is on its stopping pedal, or 2 s after the release if the turn has
  not stopped (`AUTOPEDAL_TAXI_STOP_TIME`), and the loop stops it there. A held pedal asks one steady rate of yaw,
  20 deg/s with no tap (`AUTOPEDAL_TAXI_RATE`), as a pilot taxis. Held through lift-off it is a
  rolling takeoff, as the forward key's: up to 50 ft it blends from that rate into the air's by the
  square of the height, on the same share, so the pedal does not change meaning in one step; lifting
  off with no pedal held, the air's rates. By weight on wheels - the value
  at static load, the air's as the squat strut unloads - the foot works three times harder and
  faster (`AUTOPEDAL_TAXI_FOOT_GAIN`): on its wheels the pedal turns the aircraft a third as hard
  as in the hover and a castoring tail wheel leaves it no yaw damping, so the foot supplies it and
  a released turn stops as briskly as in the hover. A rolling takeoff or landing hands the foot
  across the stroke rather than at the switch. Leaving the wheels it drops into heading hold or
  nose-to-tail by speed, through the same hand-off as the other regimes.
- **Auto pedal moves like feet.** The foot's speed is set by how far it has to go - a nudge is
  brisk, a full stroke takes about a second - fitted to measured pedal work, and it stops on the
  pedal without overshooting. The pilot's pedal key rides the same foot, so a key press is a
  pedal stroke rather than a step to full pedal, in every regime. The old critically damped foot
  and its speed state are gone.
- **A set of binds per control scheme.** Cyclic and pedals are now bound separately for keyboard,
  mouse and HOTAS or gamepad - `Keyboard Pitch Forward`, `Mouse Pitch Forward`,
  `HOTAS/Gamepad Pitch Forward` and so on, for pitch and roll. The pedal's are
  `Keyboard/Gamepad Pedal Left`, `HOTAS Pedal Left` and `Mouse Pedal Left`, and their rights: a
  gamepad's pedal is a button, pressed or not, so it binds with the keys and auto pedal works it,
  where on a pedal axis bind every press is full pedal. Whichever scheme was last used on an axis has that axis, as the
  collective already works, so any mix flies. **The old Cyclic / Pedal binds are gone: rebind
  HOTAS, gamepad and mouse axes on the new binds.** The keyboard binds default to W/S/A/D and Q/E.
- **Mouse as Joystick setting removed.** Binding the Mouse binds is the switch.
  Mouse Sensitivity and the freelook cut-out act only on an axis those binds have, never
  on keyboard, HOTAS or gamepad input.
- **Input is read, then output.** `bmkhs_fnc_inputUpdate` is now two steps: `bmkhs_fnc_inputRead`
  reads the player and publishes `bmkhs_inputPitch/Roll/Pedal/Collective`, and
  `bmkhs_fnc_inputWrite` runs the assists and the actuator lag, sets the control positions and
  sums what the rotors get (`bmkhs_fltCtrlPitchOut/RollOut/YawOut/CollOut`).
- **Lost hydraulics freeze the controls.** With flight-control hydraulics unsupplied the cyclic,
  pedals and collective stay where they were, and so does what the rotors get - trim, SAS, the
  holds, mixing and auto pedal no longer move them. The cyclic used to snap to its trim position.
  An aircraft with `class HydraulicBoost` is mechanical and never freezes. The tail rotor freezes
  on its own when unpowered or undriven, auto pedal included.
- **Emergency hydraulics come through the supply.** Core no longer reads `bmkhs_emerHydOn`: the
  controls are live while `bmkhs_fltCtrlsSupplied` is, so emergency pressure lasts as long as the
  pack's emergency supply does. A pack must feed that supply into its `FlightControls` consumer.
- **Keyboard and mouse cyclic are a rate command.** A pitch or roll key, or the mouse, no longer is
  the stick. A key's tap commands a slow rate and its hold a quick one; the mouse commands a rate in
  proportion to its travel. On release the aircraft holds the pitch and bank it has.
  Core flies the cyclic from the difference between the commanded rate and the aircraft's measured
  rate, as a pilot would - through the primary control, not trim or the SAS. Gains are the aircraft's `pidRateCommandPitch[]` and `pidRateCommandRoll[]`
  {kp, ki, kd, limit}, sized to its control authority and **required in every pack**: a missing
  row is a config error and the keyboard cyclic does nothing on that axis. The rates are Core's
  (`RATECMD_*`, `core.hpp`).
- **Auto pitch and auto roll are gone**, with their settings and the pack rows only they read
  (`pidAutoAttPitch[]`, `pidAutoAttRoll[]`, `autoAttRollLimit`). The rate command replaces them.
  `autoAttLevelPitch` is now `autoTaxiPitchFloor` - only auto taxi reads it. **Rename it in the pack.**
- **The rate command trims itself.** Once the aircraft has settled with the key or mouse released,
  the cyclic the rate command is holding is moved into the force trim and its stick centres. A
  crew member taking the controls - on a stick, or on keys - starts from the same control position
  instead of a jump. The force trim switch does nothing on an axis the rate command has, and the
  trim eases to neutral on the ground.
- **The pedal is a rate command too, and the feet work the pedal.** With auto pedal on, a held
  pedal asks for a rate of yaw - a key's or gamepad button's tap 15 deg/s, its hold 45, the mouse
  in proportion to travel, on the wheels a steady 20 - and the foot strokes to the
  pedal that gives it, from the measured yaw rate. Released, the regimes carry on as before:
  heading hold in the hover, nose-to-tail, ball centred, taxi. The foot
  now moves the primary pedal, not the yaw trim; once settled its pedal is moved into the trim, as
  the cyclic's is. Gains are the aircraft's `pidRateCommandYaw[]` {kp, ki, kd, limit}, **required
  in every pack**. The setting is now "Keyboard/Gamepad & Mouse Auto Pedal". It is ignored
  while the HOTAS pedal binds have the pedals - the pedals are then the pilot's and the FMC's, as
  with it off - and it takes the pedal back from where it is when a key, a gamepad button or the
  mouse does. Selecting sticky yaw clears it, as selecting it clears sticky yaw. Sticky yaw is now
  "Keyboard/Gamepad Sticky Yaw" (`bmkhs_keyboardGamepadStickyYaw`), as it acts on those binds.
  **It is a new setting: a saved Keyboard Sticky Yaw choice returns to off - set it again.**
- **Keyboard and mouse auto taxi.** On the wheels a pitch key or the mouse was a rate of pitch the aircraft could not give
  on its gear, and it put in full cyclic and tipped the aircraft. On the wheels the forward key now
  holds 6 kt of taxi speed, the back key 6 kt backward, and released the aircraft is brought to a
  stop; parking brake set, the cyclic is neutral. Above 40% torque the aircraft is taking off (taxi
  again under 35%): no key leaves the cyclic neutral, the forward key holds the pitch floor
  (`autoTaxiPitchFloor`) on the rate command's pitch loop, and the back key is aft cyclic. On all
  its wheels the loop has no integral, so it cannot nose over or force the nose down against the
  gear; once the tail is up, a wheel off the ground, its integral gives the aircraft the trim to
  reach the floor and hold it to lift-off, where before it stopped 2 to 3 deg short. The hold's
  loop moves the cyclic itself, unsmoothed: the hand's ease inside it swung the nose 3 deg either
  side of the floor. Aft cyclic backs off as the squat strut unloads. Lifting off with the forward
  key held is a rolling takeoff: the rate command carries on with the hold's loop, and up to 50 ft
  the key blends from that hold into the rate command's nose-down rate, by the square of the
  height, so the key does not change meaning in one step. A pedal held through lift-off blends the
  same way, on the same share (auto pedal). The setting is
  "Keyboard & Mouse Auto Taxi", on by default; it and sticky pitch clear each
  other. Gains are the aircraft's `pidAutoTaxi[]` {kp, ki, kd, limit}, cyclic per m/s, **required
  in every pack with wheels**. Rolling with the roll key or mouse at rest it also holds the roll rate
  at zero, so the cyclic goes into a turn as the aircraft leans out of it: `pidAutoTaxiRoll[]`
  {kp, ki, kd, limit}, cyclic per deg/s, required the same way. A roll key on the ground is
  unchanged.
- **Keyboard and mouse hand the cyclic to the holds and the flight director.** The rate command
  held the attitude it was released at with the pilot's own cyclic, at full authority, against
  whatever the FMC was doing: the attitude hold's position, velocity and airspeed sub-modes and
  the flight director's IAS, HDG, NAV and HVR could not move the aircraft, and its cyclic read to
  them as a pilot flying through - on the H-60 the director's pitch reset about twice a second
  and the nose bobbed with it. Now a cyclic key or the mouse in use is the pilot holding force
  trim: the holds and the director stand aside and the rate command flies, as before. Released
  and settled, it lets go of force trim - the holds take the attitude, velocity, position and
  speed the aircraft was left at as their references, the director goes back to its selected
  targets - and the rate command rests on every axis the FMC has, its cyclic on its trim. With
  no hold and no director on an axis, and with force trim off, nothing changes. New:
  `bmkhs_rateCommandPitchRest`, `bmkhs_rateCommandRollRest`; flight log columns `rcPitchRest`,
  `rcRollRest`.
- **Sticky keys are the keyboard's only.** Sticky pitch, roll and yaw apply only while the keyboard
  has that axis, and each turns the rate command off on its axis. A keyboard or mouse axis takes
  no force trim.
- **A pedal mix reads the pilot's pedal.** A `ControlMixing` mix with `source = "pedal"` reads the
  pilot's pedal over its trim, auto pedal's included, before any mix - as the UH-60's mixing unit
  takes it (NASA CR-166309 figs. 5.1.6(c)-(d)); the aircraft's sum also carries the FPS and SAS
  actuator inputs (fig. 5.1.6(d)'s XPOLS and XPILS, as the report's Flight Control System Module
  description, item (e), names them on the pitch channel), which Core's leaves out. It read the
  tail rotor's command: the pedal plus what the collective mixes added. **A pack with pedal mixes
  fitted to the old reading must refit them.** The guide's "Control mixing" now says how to map a
  published mixing unit onto Core's travels. Mirrored in the rig (`airframe.py`, `forces.py`).

### Flight model
- **Core's rigid body - `useCoreRigidBody`** (optional, per aircraft, with the inertia tensor:
  `inertia[] = {pitch, roll, yaw}` and `inertiaProducts[] = {xy, xz, yz}`, kg m2). In flight Core
  integrates the airframe's six degrees of freedom itself (Padfield, *Helicopter Flight Dynamics*,
  Eqs. 3.1-3.6): the forces over the mass plus gravity into velocity, the moments through the whole
  inertia tensor with the gyroscopic coupling into body rates, then attitude and position, and
  writes all four to the aircraft. Nothing but Core's own forces moves or turns it. Arma's
  helicopter classes set an aircraft's rates toward its velocity vector on every step - about 4 kNm
  per degree of sideslip at 90 kt on the AH-64D that no logged force accounted for - and an angular
  velocity write does not hold against it. Nothing damps the rates but the aircraft's own parts, and
  Arma's rate damping no longer acts - so pitch, roll and yaw response change, and a pack that turns
  this on refits its cyclic coefficients and tail rotor rows. On the ground, and for a second after
  touching anything, Arma's physics has the aircraft. `bmkhs_fnc_utilAddForce` gathers the forces
  and moments in place of `addForce` / `addTorque` while it is active; airspeed, sideslip, SAS, the
  holds and the rate command read Core's own velocity and rates. Not with the blade element rotor.
  Flight log column `rigidBody`.
- **On Core's rigid body the pedals chase the ball the other way.** With the nose free, pedal turns
  it against the airstream and the ball follows the sideslip: right pedal moves the ball
  (`bmkhs_aero_beta_g`, + = acceleration right) positive, where under Arma's physics the tail
  rotor's own side force led and moved it negative. Heading hold's turn coordination and auto
  pedal's ball channel take the opposite pedal sense with `useCoreRigidBody`; as they were, they
  walked the pedal away from trim - an AH-64D at 89 kt went from 2.8 to 5.3 deg of sideslip in 100 s
  hands off. A pack's ball display follows: the ball sits to the low side at every speed.
- **On Core's rigid body, auto pedal in forward flight holds the nose against a swing.** With
  `useCoreRigidBody` the third value of `pidAutoPedalAero[]` is pedal per deg/s of yaw rate - what
  the third value of the hover and nose-to-tail rows already is in effect - where it is pedal per
  g/s of the ball's rate. There the ball answers the pedal late, and the wrong way first, so a
  foot that read only the ball lagged a torque change: dropping the collective at 80 kt and
  raising it again sent an AH-64D into a 100 deg/s yaw swing. With the yaw damped the row's ki can
  be raised for a quicker foot. An aircraft under Arma's physics is unchanged; **one that turns
  `useCoreRigidBody` on resizes the row's third value** (the AH-64D: 1.6 to 0.03).
- **Core's rigid body hands over in multiplayer.** Its velocity, rates and whether it is flying the
  aircraft ride in the packed running state; a machine that does not own the aircraft keeps the
  rigid body's position and attitude where it draws the aircraft, so the first frame as owner moves
  it on from there. The inertia tensor is config, built on every machine.
- **Core's rigid body writes the aircraft in one go.** Position, velocity and attitude go in
  together (`setVelocityTransformation`) in place of three writes. The attitude write on its own
  stopped the aircraft until the velocity write restarted it, and in multiplayer every other
  machine saw the aircraft stutter; with the rigid body off it was smooth.
- **Core's rigid body has limits.** Each body rate is held inside a maximum - 240 deg/s in pitch,
  roll and yaw (`RIGID_BODY_RATE_MAX_PITCH` / `_ROLL` / `_YAW`) - and the speed inside 250 kt
  (`RIGID_BODY_SPEED_MAX`). They sit above what an aircraft is fitted to reach, so normal flight
  never meets them; a runaway stops there - a held full pedal in the hover had no ceiling, and an
  upset swung an AH-64D past 100 deg/s in yaw. A frame whose result is not a number is thrown
  away, with a line in the RPT, and Arma has the aircraft as after a contact.
- **Core's rigid body leaves the aircraft to Arma while any wheel is on the ground.** It went by
  the squat switch alone, so with that one wheel unloaded and the others still down Core took the
  aircraft back - and the struts' forces, which go to Arma, were lost. At touchdown it switched
  several times a second and the aircraft rocked on its gear (32 deg of bank in one landing).
  Any wheel's compression now counts as a contact, and Core takes over once every wheel has been
  clear for `RIGID_BODY_CONTACT_TIME`.
- **Under Core's rigid body a simple rotor meets the air at its own points.** The hub reads the
  velocity at the hub, and each blade position's inflow the velocity at that position - the center
  of mass's plus the airframe's turning. A yawing tail rotor and a pitching or rolling main rotor
  then resist the rate, as the fuselage, wings, fin and stabilator already did. Steady flight is
  unchanged, and so is an aircraft Arma's physics turns.
- **Forces act at the center of mass; their moments go in through `addTorque`.** New
  `bmkhs_fnc_utilAddForce` takes a force and the point it acts at, applies the force at the center
  of mass and the moment it makes about it as a torque - Core works out every moment itself, rather
  than leaving it to Arma from the point. The simple rotor and every aero surface use it; the
  suspension still applies its own forces at the wheels. Its optional `_applyTorque` (default
  true) set false applies the force alone, with no moment.
- **One flight model.** The "Aircraft Realism Settings" selection is gone, and Casual with it.
  Every aircraft flies what Realistic was: a canted tail rotor keeps its cant, the disc flaps back
  with speed, blade inflow counts, control mixing applies, and the centre of mass is worked out
  from the load. `casualModeCom[]` is no longer read and can come out of a pack. The flight log
  loses its `realism` column.
- **Every aerodynamic surface runs the same code.** `fn_aeroSurface` cuts a surface's quads into
  elements - `numElements` strips along the span, each a point at `chordLinePos`, an area, a chord
  and a normal; `fn_aeroSurfaceAddForce` works each element's angle of attack (its chord against
  the relative wind less the spanwise part), lift across that wind and drag along it, on a speed
  capped at VEL_VNE. Surfaces that do not move are cut once at init; the stabilator every frame.
- **Rotor downwash on a horizontal tail - `downwashTable[]`, `dynPressureRatio`** (optional, per
  surface in `class Wings`). A stabilator scheduled trailing edge down at low speed is lined up
  with the rotor's downwash on the aircraft; with none in Core it lifted the tail, trimmed the
  aircraft nose low and stalled out of its stabilizing range. `downwashTable[]` is
  {airspeed m/s, downwash m/s}, added straight down to the air the surface meets;
  `dynPressureRatio` scales the dynamic pressure it works in. A surface that declares neither is
  unchanged. AIRCRAFT_GUIDE, "The stabilator's downwash"; the rig's `airframe.py` carries both.
- **Each fuselage set acts as one.** `fn_aeroSurfaceGroup` sums the set's quads into one element:
  their summed area at their area-weighted center, chord and normal. Its one angle is the one the
  quads' slope gives - on the AH-64D's top, 5 deg above the fuselage's.
- **Fuselage lift and side force are measured values.** The top and side read their own
  `coefTable[]` - {angle deg, CL, CD} on the set's area - written from Padfield's generalized
  fuselage coefficients (*Helicopter Flight Dynamics*, Table 4B.4); the side uses its vertical
  force rows, which he gives the same shape. About 0.006 CL per deg near 0, against the 0.1 per deg
  of the NACA 0012 they read before, and in line with UH-60 (GenHel) and Bo 105 wind tunnel data.
  CD is the rise over its 0 deg value: the base drag stays the front's. `fuselageAirfoil` is gone.
- **Drag opposes the motion.** Wing, fin and stabilator drag pushed along the flight path, and the
  fuselage side's pushed the way the aircraft slid.
- **The fuselage top and side read their angle of attack the wing's way.** It read 180 deg off -
  about 175 deg on the top in level flight - which put their lift backwards.
- **The air from rotation follows the left-handed rates.** An element meets `ω × r` from the
  aircraft rotating; the wing's term was reversed on all three axes, and the fuselage side's yaw
  term.
- **The front's drag acts at its set's center,** along the relative wind, not at the center of mass
  against forward speed, so it now makes a moment.
- **Pack config: `helisim_fuselage.hpp`.** `numElements = 1;` and `chordLinePos = 0.50;` at the top
  of the file - one entry for every set. A surface always has at least one element. `fuselageFront`
  is the first class. `coefTable[]` in the top's and side's classes. `fuselageAirfoil` and the top's and side's `dragCoefTable[]` are
  no longer read and come out. Quads are read in the generator's order, leading edge first; the
  generator writes the new layout, and `airframe.py` ports all three functions.
- **Every pack needs refitting** - its main rotor tables and front drag rows (AIRCRAFT_GUIDE,
  "Fitting the main rotor tables"). The force on every surface has changed.

### Rotor
- **`sideForceCorrection[]`** (optional, per simple rotor) - {in-plane airspeed m/s, fraction of the
  rotor's thrust}: a side force toward the retreating side (left for a counter-clockwise rotor). It
  is a force only, applied with no torque: it pushes the aircraft without rolling it. It carries the
  side force a four-position rotor cannot make, fitted per aircraft to its ball-centered sideslip
  and hover bank. The flight log's `forces` column shows it as its own row.
- **Coning leans the disc toward the advancing side.** A counter-clockwise rotor leans right, a
  clockwise one left (Padfield, *Helicopter Flight Dynamics* 4.2: "tilt to starboard for anticlockwise
  rotors"). It leaned the other way, and that lean carried most of the main rotor's side force.
- **A simple rotor's torque reaches the airframe about the mast.** Blade drag is applied in the
  mast's plane, at each blade's 75% point about the mast, in place of the tilted disc's. With the
  disc tilted forward at speed, part of the torque came out as roll toward the retreating side
  (4.9 kNm at 130 kt on the AH-64D), held with opposite lateral cyclic. The yaw reaction now equals
  the torque the transmission carries; thrust still follows the disc. Packs with a side force
  correction or a fitted tail rotor refit them.
- **Torque follows gross weight in forward flight.** A pack names the weight its main rotor tables
  were fitted at, `fitGrossMass` (kg), and Core adjusts a lifting rotor's lift from it: the
  collective lost to air coming down through the disc scales with the square root of gross weight
  over that weight; above it lift falls 0.40% for each 1% of excess and below it rises 0.80% for
  each 1% short, brought in from the hover over the first 24 kt. Torque still reads only collective
  and airspeed. Before, a heavier aircraft trimmed on less torque above about 100 kt. The numbers
  are set against the AH-64D's charts at 15,000 and 21,000 lb, within 5 points of torque from 75 to
  140 kt. The fitted weight and the hover at every weight are unchanged, and no table needs
  refitting. A pack that does not declare it flies as before.
- **Thin air counts as weight.** That adjustment is now by gross weight over air density, against
  the fitted weight at sea level and 15 deg C. Before, torque at a given speed fell with the air's
  density and an aircraft cruised far faster at altitude than its charts. **Every pack that
  declares `fitGrossMass` flies differently away from sea level, 15 deg C**: more torque at speed
  in thin air, less in dense. Standard Day at sea level and the hover are unchanged.
- **`rotortables.py` no longer flattens the front drag table.** With `--cruise-pitch` it solved the
  sea level front drag and wrote it into every pressure-altitude row, so a refitted aircraft lost
  its altitude rows and flew fast at altitude. It now solves the 0 ft row only.
- **New `drag_trim.py`: the front drag rows above 0 ft.** Those rows are the altitude fit. It
  solves each against the aircraft's max range chart at `fitGrossMass` - the mean across the
  chart's FATs - and never moves the 0 ft row; `check` flies the pack as declared (AIRCRAFT_GUIDE,
  "Fitting the main rotor tables", step 7).
- **Fit record: the AH-64D's, refit on the rigid body.** `python/dev/fits/ah64d.txt` carries the
  2026-12-04 fit: cyclic coefficients for about 117 deg/s at full throw in the hover (pitch and
  roll, SAS at its limits), front drag 1.528 with its altitude rows, every aerodynamic part at
  its own values, pitch stability checked - and what was tried and taken out. It also records
  the 2026-12-05 tail refit to the corrected real pedal (hover out of ground effect 0.33 left,
  90 kt 0.275 right).
- **Fit records: the OH-6A's and the UH-60's altitude rows are stand-ins.** Neither has a max
  range chart to solve against yet, so their packs' front drag rows above 0 ft are the 0 ft row
  raised as the AH-64D's fitted rows rise over its own (+20.4, +27.4, +37.5, +53.3 %). Recorded in
  `python/dev/fits/oh6a.txt` and `uh60.txt` with the speeds the rig gives.
- **Cyclic authority fades with collective.** A pack declares `cyclicFade[]` - {scale at the
  floor, collective at the floor, collective at full} - and Core scales the cyclic lift
  coefficients by it, so full authority at taxi power does not lift a wheel while an autorotation
  keeps the floor. Required with `class Wheels`, a config error without it; optional otherwise,
  and a pack that does not declare it flies as before. The AH-64D's, moved out of its pack.
- **Pack speeds in pilot units.** The rotor tables' airspeed columns and `sideForceCorrection[]` in
  kt, `autoTorque` per fpm of descent, a wing's `downwashTable[]` in kt and fpm, `pidAutoTaxi[]` per
  kt of taxi speed error. Core converts them as it reads the config and works in m/s inside. **A
  pack written in m/s reads wrong until converted**; the AH-64D's is. The rig reads and prints the
  same units (`engine.py`, `airframe.py`, `rotortables.py`, `sidefit.py`, `tailfit.py`).

### Tools
- **The whole aircraft is fitted on the rig.** Eight tools in `python/dev`, each reading the pack
  as it is written (`BMKHS_CONFIG`) and the aircraft's real numbers from a targets file
  (`fits/<pack>_targets.txt`: conditions, then pedal, sideslip, bank, torque, attitude and stick by
  airspeed). None writes to the pack; they print rows to paste.
  - `trim6.py` - six-axis level trim at every speed, the rig beside the real numbers. Marched up
    from the hover, so it needs no starting guess. The check to run after every change.
  - `windtunnel.py` - the real sideslip, bank, pedal and torque imposed at every speed, and what
    the aircraft needs to hold them; what-if on the cyclic coefficients and the front drag.
  - `ratefit.py` - `pitchLiftCoef` / `rollLiftCoef` for the full-stick rate.
  - `sidefit.py` - the `sideForceCorrection[]` rows for the real sideslip and hover bank.
  - `tailfit.py` - the tail rotor rows for the real pedal and its yaw power per inch, with its
    check: every trim against the real pedal, and the hover's yaw by pilot input each way.
  - `stability.py` - pitch and yaw stability at every speed, static and flown controls-fixed.
  - `sixdof.py` - Core's rigid body on the rig, a 1:1 port of `fn_rigidBodyUpdate` with its limits.
  - `loopbench.py` - a window of a logged flight re-flown with auto pedal's forward-flight law
    in the pilot's place, for tuning `pidAutoPedalAero[]` against real flights.
- **The rig flies the aircraft with its control mixing.** `airframe.py` applies the pack's
  `ControlMixing` as `fn_fmcControlMixing` and `fn_inputWrite` do - each mix on the collective the
  rotor gets or the pilot's pedal, each axis held to its trim ± 1, gated mixes open - so every
  tool's stick and pedal are the pilot's, the same as the real aircraft's numbers. `windtunnel.py`
  and `tailfit.py` read the tail rotor's table where it sits with the mixing, and `tailfit.py` sets
  its rows for the yaw power per inch of the pilot's pedal, the mixing's share of the tail rotor's
  travel divided out. `rotortables.py` flies the mixing in its trims and its peak-lift step. A pack
  with no `ControlMixing` gets none. Until now the UH-60's canted tail rotor flew on the rig without
  its mixing unit.
- **Aircraft guide: the whole-aircraft fit.** New sections "Fitting the whole aircraft" (every
  target at once, stability as a target, the order, reading a miss, the AH-64D worked) and
  "Tuning auto pedal from a flight"; the rigid body section says what to refit when turning it
  on; the control map and side force sections name their fits; Step 8 gains the flight model
  check; and "Things that will catch you" gains what this fit taught - pedal inches and their
  zero, the input stretched over the trim, the ball that barely answers the pedal, ground track
  against sideslip, torque moving the pedal, replays against the pack as flown.
- **The AH-64D's targets file**, `python/dev/fits/ah64d_targets.txt`, beside its fit record.
- **The UH-60's targets file and whole-aircraft fit record**, `python/dev/fits/uh60_targets.txt` and
  `uh60.txt`: flight test trim positions and ball-centered sideslip, the published yaw inertias
  beside the pack's unsourced one, what the fit stands on, its misses, and the three stabilator
  arrangements that did not hold stable. Its pedal travel and its control mixing are the published
  aircraft's (NASA CR-166309, TM-85890). The fit anchors its front drag at max range, 129 kt.

### Engine
- **Torque reads what reaches the rotor.** `bmkhs_engPctTq` is the torque passed through the
  freewheel, not the gas torque on the turbine. With the rotor overrunning the engines - an
  autorotation at FLY - it reads 0%, where it sat at the released turbine's own drag (`ptDrag`, 6%
  on the AH-64D), and it reaches 0% as the air takes the rotor over, before the collective is fully
  down. Readings with the engines driving are unchanged.

### Environment
- **Nine selections, and the numbers changed. Check your setting.** Every region now has a summer
  and a winter, in order - Standard Day, Europe, Middle East, Central Asia, Asia, summer then
  winter - so a saved Middle East, Central Asia or Asia setting may now select a different one.
  Each selection's mean temperature is its region's measured mean, where some were nearer the
  daily maximum: Europe 18 and -3 deg C, the Middle East 31 and 14, Central Asia 22 and -4,
  Asia 21 and -2. Base altitudes are unchanged. `MIDDLE_EAST` and `ASIA` are now
  `MIDDLE_EAST_SUMMER` / `MIDDLE_EAST_WINTER` and `ASIA_SUMMER` / `ASIA_WINTER`.
- **The environment is the server's.** The setting is now shared by every client, so every
  aircraft in a mission is in the same environment. A player no longer picks their own.
- **Standard Day is fixed.** Sea level and 15 deg C, dry, whatever the mission's time or weather:
  the test and fitting reference.
- **Temperature follows the time of day.** Every other selection carries its region's measured
  daily swing. The surface is warmest through the afternoon and coldest at sunrise, by the
  mission's clock and its sunrise and sunset.
- **The swing is in the air near the ground.** By day the heated air falls 3 deg C per 1,000 ft
  above the ground until it meets the free air; at night the ground cools a layer a few hundred
  feet deep under it, so at dawn it is colder on the pad than at 500 ft, and the air at altitude
  hardly changes with the clock. The free air lapses 1.98 deg C per 1,000 ft, where it was 2.
- **Overcast and wind set the size of the swing.** More overcast than the region's average cools
  the afternoon and keeps the night milder. More wind keeps the night milder too, and a calm
  night is colder - no colder than the dew point.
- **Moisture.** Each selection carries its region's dew point, and density is that of the moist
  air: up to about 1% less on a warm humid day. In fog the air is saturated below a top that
  rises with the fog, 300 ft above the ground at full fog. New: `bmkhs_dewPoint`.
- **Rain.** Rain cools the air and wets it, toward the temperature it is saturated at. The
  mission's rain setting is a rain rate - light to 2.5 mm/h at one third, moderate to 7.6 mm/h at
  two thirds, heavy to 50 mm/h at full - and the heavier it is the faster and further the air
  goes: about a third of the way to saturation in light rain, a little over half in moderate,
  four fifths in heavy, settling in 5 to 20 minutes and mixing back out over 1.5 hours once it
  stops. On a Middle East summer afternoon that is 5, 9 and 13 deg C cooler, and up to 4% more
  air density. A mission that opens in rain starts settled. New: `bmkhs_rainCooling`.
- **Pressure is the standard atmosphere's at the pressure altitude**, where it was worked from the
  temperature. On a hot day at 5,000 ft that was 1 to 2% too much density, and as much too little
  on a cold one. New: `bmkhs_pressure`, hPa, which the engine now reads.
- **Gusts.** Core generates them - the Dryden turbulence of MIL-F-8785C - on the mission's wind.
  Their strength follows the wind's speed and the height above ground, scaled by the mission's
  gusts setting, none at 0. They reach the rotors, fuselage, wings and airspeed, not the
  cockpit's wind readout. Disable Wind removes them with the wind. New:
  `bmkhs_velGustWorldSpace`.
- **The wind is eased.** A jump in the mission's wind reaches the aircraft over about 5 seconds.

### Flight log
- **Every control scheme's input.** `kbPitch` / `kbRoll` / `kbGamepadPedal`, `hotasGamepadPitch` /
  `hotasGamepadRoll` / `hotasPedal` and `mousePitch` / `mouseRoll` / `mousePedal`: each
  scheme's own cyclic and pedal, whichever scheme has the axis (+ forward, + left, + right pedal).
- **The air.** `pressHpa`, `rho`, `dewC`, `gustKts` (east|north|up), `rainMmH` and `rainC` - the rain
  rate and what it has taken off the FAT - follow `fatC`.
- **`angAcc`** - the airframe's angular acceleration that frame, deg/s² model space x|y|z, after the
  rates: what the moments in `forces` actually did. Core keeps it as `bmkhs_angAccModelSpace`.
- **`loadFactorG`** - the load factor along the airframe's up axis, g: what a g-meter reads,
  `bmkhs_loadFactor # 2`, after `angAcc`.
- **`fps`** - the logging machine's frame rate (`diag_fps`), after `rigidBody`.
- **Frame cost.** `coreMs`, `controlMs` (trim, FMC, input), `physicsMs` (flight model, wheels, rigid
  body), `frameMs` (the real clock) and `gameMs` (game time), after `fps`: ms per frame, averaged
  since the last row. Empty on the first row after the log comes on.
- **`rotorModel`** - the Rotor Model setting that frame, `Simple` or `BET`, after `type`. The setting
  can change in flight, so a log shows where it did.

### State
- **The aircraft flies on this frame's values.** The 10-frame moving average is gone. It was a
  window in frames, so its delay grew as the frame rate fell - 75 ms at 60 fps, 150 ms at 30 - and
  the flight model and every loop flew on stale data. `bmkhs_velModelSpace`, `bmkhs_velWorldSpace`,
  `bmkhs_angVelModelSpace` and what derives from them are now the engine's values for the frame.
- **Displays read smoothed copies.** `bmkhs_velModelSpaceNoWindFiltered`,
  `bmkhs_velWorldSpaceNoWindFiltered` and `bmkhs_velWorldSpaceFiltered` are the velocities smoothed
  over `VEL_SMOOTH_TIME` (0.15 s), as the trim ball's `bmkhs_worldAccelFiltered` already was.
  **A pack's velocity vector, flight path vector and vertical speed should read these**; read raw
  they flicker.
- **The other crew station has its airspeed.** `bmkhs_vel2D`, `bmkhs_gndSpeed` and the three smoothed
  display velocities ride in the packed running state. They were worked out on the owner's machine
  only, so in multiplayer the other seat's airspeed, ground speed, vertical speed, velocity vector
  and flight path vector read zero.
- **Parked is still.** While the aircraft is held on its wheels its velocities and body rates read
  zero. The engine reports the fall gravity gives it each frame before the hold takes it back out,
  which showed as a vertical speed of about -150 ft/min on the ground.
- **Smoothing is over time, not frames.** The new `bmkhs_fnc_utilSmooth` does it, the same at any
  frame rate. Accelerations use it over `ACCEL_SMOOTH_TIME` (0.20 s).
- Removed: `bmkhs_fnc_smoothAverageAdd/Get/Init`, `bmkhs_fnc_utilSmoothAverage`, the sixteen `_avg`
  buffers and `bmkhs_movingAverageSize`.
- **Body rates are left-handed.** The guide now gives `bmkhs_angVelModelSpace`'s signs - + x nose down,
  + y roll left, + z nose right - the air a point meets from the rotation, `ω × r`, and that `addTorque`
  is left-handed the same way.

## 1.5.0.0

### Damage
- **G-stress.** The airframe fatigues under positive g above 3.5, faster the harder and the
  longer it is pulled, and the damage feeds on itself. Core's rules, the same for every
  aircraft; nothing in a pack sets or switches them (`damage/gStress.hpp`).
- **Main rotor failures** roll only while fatigue is being added: a blade out of track, a
  tip cap lost, a snapped PC link (the blade flies at zero collective and ignores the stick),
  and a blade separating. Each travels round the disc with the rotor, so the crew feel the
  1/rev.
- **The tail structure lets go** - stabilator, then vertical fin, then the whole boom, which
  takes the other two and the tail rotor with it. A lost surface makes nothing and the CG
  moves forward. Core goes by wing name: `stabilator` or `horizontalStabilizer` with the
  end plates `leftVerticalFin` / `rightVerticalFin`, and `verticalFin`. No pack changes.
- **A separated blade's imbalance** is applied at the hub as the force it is, `m r ω²`. Past
  the mounts' rating it tears the transmission apart and sheds further blades, and at 1.0 the
  transmission takes the rotors with it. The time to that comes from Nr², not from a clock.
- **Showing it**: a pack declares `class DamageParts` - its function and a selection per part
  name - and Core calls it as parts go. A pack that declares none still loses the part.
  A full repair puts everything back - Core holds a marker on the tail rotor hitpoint so a
  repair is seen even when nothing else was hit.
- **A repair of a shut-down aircraft is seen as it happens.** The repair poll ran after the
  idle gate, so with nobody aboard and everything off it never ran at all; it now runs
  whenever the pack ticks the aircraft.
- **A repair is no longer seen on every engine start.** The rotor lock writes the main rotor
  hitpoint 0.9 and back, which the repair poll read as a repair; a drop while the lock held it
  is now the lock releasing, and any other drop is still a repair.

### State
- **`bmkhs_loadFactor`**, the g at the centre of mass, replaces each pack's own g-meter maths.
  Carried in the net state with the fatigue, the blade states and the lost parts.

## 1.4.4.0

### Engine
- **Ground idle holds on hot days.** Below FLY the fuel control now meters in corrected fuel
  flow on corrected Ng, with the air the engine passes (`airflowTable`). In 1.4.3.0 fuel
  followed only the inlet's pressure, so on a hot day idle Ng sagged - as low as 51% on the
  Bo 105 in the Middle East - and the start dragged. Every aircraft now idles at its corrected
  idle Ng in every environment, a little higher on a hot day as a real engine does, and a
  start takes the same time on any day. Standard day and FLY are unchanged, so power
  available is too.
- **The start fuel schedule reads corrected Ng.**

## 1.4.3.0

### Engine
- **Starts no longer overtemp off sea level.** Below FLY the fuel control meters as Wf/P3 on
  corrected Ng - fuel follows the inlet's pressure - so a start or ground idle keeps its
  fuel-air ratio in thin air. Before, the same fuel met less air at altitude, and a start in
  the Asia or Central Asia environments ran past `startTgt` and destroyed the engine. A
  standard day meters exactly as before; FLY is unchanged, so power available is too.

### Tools
- **The rig carries Core's environments** - `ENVIRONMENTS` holds each setting's base altitude
  and FAT, as fn_environment, so a test runs where the game does.

## 1.4.2.0

**Update every HeliSim aircraft with this release.** The starter's `runawayNg` is replaced by
`motoringNg`; a pack that still declares `runawayNg` has no starter power. Use the matching
pack versions.

### Engine
- **Starts come out of the physics.** The spool's torque balance takes the turbines' power
  over speed, so the turbine, the compressor, the starter and the drag all act as torques. A
  start now takes the time a real engine does; idle and every steady state are unchanged.
- **The starter.** Full torque until its power limit, then power over speed - it keeps
  pushing, ever less, until self-sustaining. `motoringNg` is where a crank with no fuel
  settles; Core solves the starter's power limit from it.
- **The rotor turns as Ng rises.** The default T700 compressor map below idle had the
  compressor turbine taking more expansion than the compressor made, so the power turbine
  turned nothing until idle.
- **Engine display**: an engine with no Np overspeed trip (`npOvrspdProt = 0`) no longer
  stops the display with a zero divisor.

### Tools
- **The rig runs the engines a pack declares** - single-engine aircraft no longer need a
  second engine to fit.
- **`compressor_map.py`**: rows below the first rating keep the compressor turbine's share
  of each row's own pressure ratio, so the power turbine turns during a start.
- **The bench's dry-crank target is 25%** (it was an unsourced 42%).

## 1.4.1.0

### Flight controls
- **Nose-to-tail auto pedal holds the flight path, not the airflow.** In wind it kept the
  nose into the air instead of on the track, crabbing the aircraft over the ground. The
  tail now follows the nose, and an aircraft that settles in meets the ground straight.

### Flight log
- **Auto pedal columns**: on, mode (hdg / ntt / aero), hover heading captured, the held
  heading and the pedal it is holding.

## 1.4.0.0

**Update every HeliSim aircraft with this release.** Packs built for 1.3 misread 1.4's
flight-control gains and rotor config; use the matching pack versions (EC665 1.2.0,
Bo 105 1.1.0).

### Flight model
- **The rotor disc tilts as one.** Cyclic tilts the whole disc, and every blade's lift
  with it.
- **Flap back from physics.** The disc blows back with speed and leans with coning from
  the rotor's own advance ratio, inflow, coning and blade pitch - no tuned value.
- **Per-blade inflow.** Each blade's lift reads the air through its own part of the
  tilted disc: the forward blade lifts more than the aft, and holding the nose takes
  forward cyclic as speed builds.
- **Inflow costs angle of attack.** Air coming down through the disc in a climb or at
  speed takes lift away the way it does on a real blade, and collective brings it back.
  The VRS behaviour in a descent is unchanged.
- **Every aircraft refit** to its torque and attitude data on the new rotor.
- **Drivetrain drag** and free-turbine torque at the actual Np; the Ng limit follows each
  engine's own maximum, with optional overspeed trips and no hunting at the limit.

### Tandem rotors
- Fore/aft stick moves lift between the rotors; pedal tilts the discs opposite ways.
- **LCT**: longitudinal cyclic on a schedule of airspeed and altitude, at the actuator's
  rate, back to GND on the ground.

### Flight controls
- **Holds rebuilt.** Attitude hold with position, velocity, attitude and airspeed modes;
  heading hold that holds heading in the hover and centres the ball at speed, giving way
  to the pilot and coming back once settled; flight director RALT / ALT / IAS / HDG / HVR
  on aircraft that have one.
- **Cyclic fly-through**: move past the breakout and the hold steps aside on that axis;
  come back inside it and it resumes.
- **Trim**: beep trim moves at a rate while held; the force trim switch is honoured.
- **Altitude beep**: new keys Altitude Beep Up / Down - a tap steps, held climbs or
  descends the altitude hold.
- **Auto pedal** works like a pilot's foot, with smooth hand-offs between regimes.
- **Barometric altitude hold** now has the same authority as radar altitude hold
  (aircraft packs).

### Fixes
- **Repairs restore systems.** Fluids, engine failures and gearbox damage now reset on
  any repair - script, Zeus or ACE.
- **Getting out of a starting or running aircraft** no longer leaves the rotor behind:
  it keeps spooling with the engines, so getting back in no longer overtorques it.
- **Aircraft without systems** keep running when everyone gets out, and Engine off from
  the action menu now actually shuts the engines down.
- The control input visualiser closes when you leave the aircraft.
- Rotor sound controllers moved to 32 / 31.
- Rotor Model setting: BET is marked INOP; Simple is the default.

### Flight log
- Every force generator's force and moment, the stabilator angle, LCT position, mass,
  centre of mass and bounding centre, aircraft type, and raw pedal inputs.

### For pack authors
- `flapBackRollMax` / `flapBackPitchMax` are gone - remove them.
- FMC and flight-control PID gains are declared per pilot unit (deg/s, kt, ft, fpm); the
  4th value is the integral limit in output units. Defaults live in `fmc.hpp`.
- `lctSchedule[]` is degrees of longitudinal cyclic, - forward, + aft.
- `rotortables.py` raises drag for any short column, skips unreachable ones, and stops
  when the cruise attitude is out of reach; `python/dev/fits/` keeps every aircraft's fit.

### Tools
- **The aerosurface generator places the model.** `fm_generateAeroSurfacePoints.py`
  takes `--turn` (180 deg about vertical) and `--forward` / `--down` / `--right`
  for an fm.p3d not built over the aircraft. The placement is written on line 2
  of both files, and `--add` adds a shift to it.
- **A triangle is a quad.** The generator takes a three-sided face as a quad with
  one corner repeated.
- **New in-game tools, in `tools/`** - paste into the debug console, LOCAL EXEC:
  - `fm_nudge.sqf` moves the aerosurfaces, each rotor hub and the centre of mass
    live, and copies the config line or generator command for each.
  - `seats.sqf` measures every seat's and pylon's arm in the model frame.
  - `dump.sqf` lists every variant of the aircraft's base class: turrets,
    weapons, pylons and animation sources.
- **New `python/dev/airflow_trim.py`**: trims an engine's `airflowTable` per FAT
  against an OGE hover chart, through the rig.

All of these were the Bo 105's own tools, now Core's for every aircraft. They ship
with the release.

## 1.3.0.0

### Multiplayer
- **Taking the controls now works.** When the other crew member took the
  controls, the engines started over from cold and the aircraft fell. The new
  pilot now carries on from exactly where the aircraft was: engines, governor,
  rotor rpm, trims and holds.
- **The other crew station shows everything.** Engine readouts, pressure
  altitude, temperature, wind, gross weight and CG, the slip ball and force-trim
  positions now reach the machine that is not flying the aircraft. That fixes
  false cautions on the deck (APU, PRI/UTIL hydraulic pressure, low rotor rpm)
  and blank pages on that station.
- **Less network traffic.** The running state goes out as one packed message
  ten times a second, instead of more than fifteen separate values. Several
  values that used to be sent every frame are not sent separately any more.
- A player who gets into an aircraft that is already running builds its
  flight model on their own machine, without changing anything for the pilot.

### Flight model
- **A destroyed rotor makes no force.** A main or tail rotor that was shot off
  still produced full lift and yaw. It now produces nothing, and with the load
  gone the engines surge into what is left.

### Flight log
- Two new columns: pressure altitude (`baroAltFt`) and free air temperature
  (`fatC`).
- Long headers and rows are split across continuation lines, so the RPT no
  longer cuts them off and every row parses.

### Tools (`python/dev`)
- New `rotortables.py`: fits a main rotor's lift and drag tables in the rig,
  from the hover and power-curve targets. Options for the aircraft's own power
  curve, max range, the cruise pitch attitude and hover collective. Reports a
  failure at once and exits with an error code. The guide's "Fitting the main
  rotor tables" section is rewritten around it.
- `rotortables.py` shapes the main rotor's drag at collective 0: idle torque in
  the hover, falling to 1/36 of it by 60 kt. Full-down collective now unloads
  the engines in forward flight, so a power-on autorotation overruns them and
  the needles split. Tail rotors keep their own rows.
- `python/dev/fits/` keeps every aircraft's rotor table fit - the AH-64D, UH-60,
  EC665 Tiger and Bo 105 - with its command and full output, so a fit can be
  rerun and its targets are never lost.
- The rig flies the stabilator, and its replay measures the stick from the
  force trim, as the rotor sees it.
- `airframe.py`, `forces.py` and `engine.py` ship with the release.

### For aircraft authors
- **Add `damageRole` to each simple rotor**, or that rotor can never be
  destroyed:
  ```cpp
  class SimpleRotor01 { damageRole = "mainRotor"; ... };
  class SimpleRotor02 { damageRole = "tailRotor"; ... };
  ```
- **New, optional: `netStateVars[]`** in `BMKHS_HeliSim`. List the variables
  your pack computes on the machine that owns the aircraft and the other crew
  station displays. Core carries them in the packed state.
- **Nothing else changes in your pack.** Do not tick, set up or unpack an
  aircraft your machine does not own. Core does that itself.
