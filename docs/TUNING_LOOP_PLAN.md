# HeliSim tuning loop - plan

Status: BUILDING, 2026-12-19. Agreed with the pack author point by point in the AH-64D session of 2026-12-19. Built, not yet
tested by the author: the table writer (`python/dev/hpp.py`, with `write_table` and its log), the diagnosis
(`python/dev/diagnose.py`), the fitting tools made to write (section 7, row 3; each run on the AH-64D pack 2026-12-19), the no tail rotor trim and the scales (section 7, row 5), the shared-axis solve (row 4), and the loop (row 6). Every piece of section 7 is built. The AH-64D pass on the loop waits for
section 8's wording and the guide enforcer (rule 27).

**Not to be run on the cyclic as it stands (2026-12-26).** `ratefit.py` now fits a small move, `smallPitch` and `smallRoll`; `diagnose.py` still judges the cyclic by full stick, `ratePitch`
and `rateRoll`, so the loop would send a good cyclic back. The AH-64D was refitted by the guide's table D, by hand. `diagnose.py` has to read the small move first.

One loop tunes every force generator on the aircraft against the targets file, writing each setting into the pack and running
the next step on what it wrote, until a full pass changes nothing. It replaces running the guide's table D by hand.

## 1. Why

- **The guide's tools tune five of the nine force generators.** The fuselage top and side, the wings, the stabilator and the fin
  are set once by hand in the guide's step B (Padfield's shapes, moments inferred and NOT FLOWN, `dynPressureRatio` from an
  AR / (AR + 2) estimate) and held there by the rules that freeze the airframe during a fit. When the aircraft will not balance,
  the tools push the parts they can move, and the shortfall in the parts nobody tunes is never found.
- **Each tool fits one table with the rest held.** The generators are coupled: change one, the others' fits are stale.
- **Nothing says what to run next.** AH-64D, 2026-12-19, start over 2 (`python/dev/fits/ah64d.txt` 27): D1's `windtunnel.py`
  had the 20 kt side force at 0.0692 needed against 0.0401 in the pack (+73%), and `trim6.py` left 3,256 N right, 1,824 N up,
  2,947 Nm nose up and 9,587 Nm nose left there. The guide's order ran `ratefit.py` next, which needs a trim at every speed, and
  it failed at 20 and 40 kt.

## 2. The force generators

Core's force sum, as the rig has it (`python/dev/airframe.py` 443-456). Nothing else acts on the aircraft but its weight.

| Generator | Axes | Scales with |
|---|---|---|
| Main rotor | vertical; fore-aft and lateral by the disc's tilt; pitch and roll by the cyclic; yaw by its torque | thrust |
| Rotor side force (`sideForceCorrection[]`) | lateral force only, no moment (`airframe.py` 263-268) | thrust |
| Tail rotor | lateral, yaw; roll by its height | pedal |
| Fuselage front | drag; pitch by its height | speed squared |
| Fuselage top | vertical, drag, pitch | speed squared |
| Fuselage side | lateral, drag, yaw; roll by its height | speed squared |
| Wings, left and right | vertical, drag; pitch by their arm | speed squared |
| Stabilator | vertical, pitch | speed squared |
| Vertical fin | lateral, yaw; roll by its height | speed squared |

The top reads only the angle of attack and the side only the sideslip (`airframe.py` 326). No fuselage set gets rotor
downwash, so in the hover they make nothing, and at 20 kt the dynamic pressure is 1/25 of 100 kt's.

## 3. What each is tuned to

Every number the aircraft has to meet has one axis. A number driven by one part is that part's. A number several parts drive
is shared, and the correction is split between them by sensitivity (section 4).

| Number | Source | Tuned | Setting |
|---|---|---|---|
| Torque at every speed | the performance chart | main rotor | `liftCoefTable`, `dragCoefTable` |
| Torque at max range speed, every altitude row, 0 ft included | max range is the speed of the most distance per unit of fuel: the pack author's at 0 ft (`maxRange`), its torque the curve's there; each row above, both times its share from the aircraft's data (`maxRangeShare`, `maxRangeTorqueShare`) | fuselage front, shared with the top's and side's drag | front `dragCoefTable[]`; the top's and side's CD |
| `smallPitch`, `smallRoll`; the autorotation check read | the targets file, from the aircraft's own flight log | cyclic | `pitchLiftCoefTable`, `rollLiftCoefTable` |
| Hover bank | the targets file | rotor side force | `sideForceCorrection[]` at 0 kt |
| Sideslip at speed | the targets file | rotor side force and fuselage side, shared | `sideForceCorrection[]`; the side's CL |
| `yawRate`, `pedalCurve` (or `pedalNeutral`) | the targets file | tail rotor | tail `liftCoefTable`, `dragCoefTable` |
| Nose attitude at speed | the targets file | fuselage top, stabilator, wings, shared | the top's CL and CM; the stabilator's and wings' lift |
| No tail rotor: the heading holds from 100 kt up, and not below | the pack author, 2026-12-19 ("in the apache, you have to stay above 100kts if you have no tail rotor or you lose directional control and violently spin"); no document on file | fin and fuselage side, shared | the fin's lift; the side's CM |

**How each setting moves:**

- **Tables by airspeed** (rotor, cyclic, side force, tail): each column at its own speed, as the tools do now.
- **The fuselage top and side**: each column of `coefTable[]` (CL, CD over its 0 deg value, CM) scaled as a whole, keeping the
  shape the pack has from its source (the guide, B6: "Scale Padfield's shape between them").
- **Lift of the fin, stabilator and wings**: a section of the pack's own in `helisim_airfoils.hpp` with its lift column scaled, the
  way "AH-64D Vertical Fin" already is. The ±90, ±135 and ±180 rows stay as they are; only the 11 rows between them change
  (the guide, "A section of your own"). The wings share one section, the stabilator gets its own. No Core field is added.
- **How far**: each scale inside the limits `limits.py` works out from published data, for any aircraft (the guide, `limits.py`):
  a section's lift slope at zero lift between Report 824's lowest rough section and 2π per rad; the whole fuselage's lift, pitch
  moment, drag change, side force and yaw moment, over q R² or q R³, inside the span of the published wind tunnel fuselages and the
  aircraft's own from its targets file. The side's CD has none published and is held.
- **Not touched**: the surfaces' geometry (`fm.p3d`), `dynPressureRatio`, the stabilator's area and its schedule
  (`heliSimStabTable[]`), and everything rule 31 of the author's rules leaves alone.
- **A setting with no airspeed in it** (the fuselage scales, the airfoil lift scales) is one value for every speed, tuned against
  all of them together: "As these parameters are supposed to be constant over the flight envelope, it's important to tune them
  at different flight speeds" (Taghizad, Tischler et al., VFS 2021, p. 13).

**What changes from the guide:** the front drag's 0 ft row was solved for the nose attitude at a cruise speed (`rotortables.py
--cruise-pitch`, the guide's B6). It is now fitted to the torque at max range speed like the rows above it (`drag_trim.py`). The nose attitude goes to
the fuselage top, stabilator and wings.

## 4. Splitting a shared axis by sensitivity

On a shared axis the loop measures, at each speed in the targets file, how far the number moves for a small change in each
setting that drives it (a fractional step, the aircraft trimmed again with every other setting in place). The miss is then split
in proportion to those sensitivities: the setting that moves the number most takes most of the correction. A setting with no
airspeed in it takes its best fit over all speeds at once; the settings by airspeed take what is left at each speed.

All the settings on an axis move together in one step. One after another they compensate for each other.

Sources:

- "The derivatives selection can be achieved either by carrying out a sensitivity calculation or through a physics-based study."
  Taghizad, Tischler et al., *Extraction of Flight Dynamics Data from Level D Qualification Flight Tests*, VFS 2021, p. 4
  (https://www.sjsu.edu/researchfoundation/docs/VFS_2021_Taghizad.pdf). Their AW139 study: "Lp, Lr and Nr bring a real
  improvement ... The other derivatives revealed to have far less or no impact" (p. 9).
- "A approach using sensitivity functions is required to develop a more systematic and rational approach to renovation." Lu,
  Padfield, White, Perfect, *Rotorcraft Simulation Renovation through System Identification*, 36th ERF, paper 052, conclusion 4
  (https://dspace-erf.nlr.nl/server/api/core/bitstreams/9caf12dd-d725-4f68-94a1-b8cf4594f4af/content). The same paper splits
  each quantity by component (figure 12) and gives the Bell 412's pitch stability as main rotor, fuselage and tailplane "roughly in
  the proportion +1, +4, −14".
- "Two of the correction factors effectively compensated for each other, hence resulting in somewhat arbitrary final values."
  Padfield, *Helicopter Flight Dynamics*, 2nd ed., pp. 321-322. He corrected each group of quantities by the one parameter that
  drives it.
- "Pushing as far as possible the physics-based model improvement before introducing artificial adjustment parameters."
  Taghizad, Tischler et al., p. 14.

## 5. The loop

The order is the guide's ("Why this order", table D), with the surfaces put where what they move is first read:

1. **Diagnosis** (section 6).
2. **Cyclic** - `ratefit.py`. The cyclic sets the trim stick, the stick the attitude.
3. **Pitch axis** - fuselage top, stabilator, wings, to the nose attitude. The attitude sets the drag.
4. **Main rotor and front drag** - `rotortables.py` to the torque, the front, top and side drag to the torque at max range speed.
   The drag sets the torque.
5. **Side axis** - rotor side force and fuselage side, to the hover bank and the sideslip. The tail's thrust depends on the
   sideslip (`tailfit.py`: "Run sidefit.py first").
6. **Yaw axis** - `tailfit.py` to `yawRate`, the torque on the ground and the power curve's pedal, neutral at `pedalNeutral`; then the fin and the side's moment, to the no tail rotor speed.

Each step solves on the pack's own files, writes its settings into the pack, logs every write (file, table, old value, new value)
and runs the diagnosis again. It ends on one of:

- **CONTINUE** - every check that passed before still passes.
- **GO BACK to step n** - a check that passed has moved past its tolerance. Named: the check, from what to what, and the step
  that owns it. The loop goes back to the earliest such step.
- **STOPPED** - a setting reached its limit and the number still misses. Named: the speed, the setting, its value and limit, and
  what is left of the miss. The miss goes in the report and the loop goes on to the next step; the step is not run again for
  it (the pack author, 2026-12-22).

**It is done** when a full pass from step 2 to step 6 goes back nowhere. The misses its STOPPED steps left are listed at its end,
and it exits 1 if there are any. **It is stuck** when the same two steps
send each other back twice: it stops and prints both, with their numbers. Neither is ever run again hoping for another result.

**Tolerances**, the guide's as they stand: a table "Nothing moves past the third decimal" (D5); a rate within 5% of the target
either way (`ratefit.py`, `tailfit.py`); a trim closes under 1e-5 of the weight with every control inside its travel (`trim6.py`);
torque within 0.005 (`rotortables.py`, `drag_trim.py`), at max range speed too. Set by the pack author, 2026-12-19: nose attitude,
hover bank and sideslip within 0.5 deg, the pedal within 0.05 of the expected pedal. (Their 5 kt on max range was for a searched
speed; max range is now given, and its torque is what is checked.)

## 6. The diagnosis and the report

The diagnosis puts the aircraft at the targets file's conditions at every speed and reads every number in section 3, each
generator's share of every force and moment (`airframe.Airframe.forces(..., parts=True)`), the rates under power and with the
collective dropped, and the no tail rotor case. It reuses `trim6.py`, `windtunnel.py`'s imposed-state solve extended to every
generator, `ratefit.py --check` and `tailfit.py --check`.

The report fits on one screen. One line per item: the speed, the part, needed against the pack, the error, and the step that
owns it. Directions in words (nose left, right), controls in -1 to 1, the proper terms. Nothing that passes is printed beyond one
line of the speeds that trim. The last line is RUN NEXT, CONTINUE, GO BACK or STOPPED, with its reason. Every number behind it
goes to a second file for the fit record.

    DIAGNOSIS  AH-64D  18,000 lb  sea level 15 C  wings level from 20 kt
    pack 3fabbac95 + held keys    targets ah64d_targets.txt

    TRIM     closes 0 40 70 90 100 120 130 140 kt     open 20 kt

    20 kt  no trim, sideslip +20 held
      left over    yaw 9,587 Nm nose left   side 3,256 N right   pitch 2,947 Nm nose up
      yaw by part  main rotor .   tail rotor .   fin .   fuselage side .   (5 others under 1%)

    MISSES, largest first           needed   pack     error   owner
      1  20 kt  rotor side force    0.0692   0.0401   +73%    side axis
      2 140 kt  tail rotor CL       0.2671   0.3575   -25%    yaw axis
      ...

    RUN NEXT  side axis
      affects  tail CL, bank, pedal: the yaw axis and the cyclic are checked after

The numbers above are D1's of 2026-12-19; a "." is a number no tool computes yet.

## 7. What gets built

All of it is the rig, in `python/dev`. No SQF, so nothing in the DLL.

| Piece | What | From |
|---|---|---|
| The table writer | One function every tool writes tables with, in the leading-comma layout, editing the pack's hpp in place. Every pack's tables reformatted to it, values checked unchanged by `parse_hpp` | Pinned 2026-12-10: `hpp_table()` beside `parse_hpp` in `engine.py`, replacing `fm_generateAeroSurfacePoints.fmt_rows` and the printers in `rotortables.py`, `tailfit.py`, `sidefit.py`, `drag_trim.py`, `forces.py`, `tools/compressor_map.py` |
| The diagnosis | Section 6 | `trim6.py`, `windtunnel.py`, `ratefit.py`, `tailfit.py`, `airframe.py` |
| Existing solvers made to write | `ratefit.py`, `rotortables.py`, `drag_trim.py`, `sidefit.py`, `tailfit.py` write their tables through `hpp.write_table` (every changed cell logged) and return their result to the loop; every input from the targets file; `drag_trim.py` fits every front drag row, 0 ft included, to the torque at max range speed. BUILT 2026-12-19 | As they are |
| Shared-axis solve | Section 4: sensitivities, the split, one step for every setting on the axis. BUILT 2026-12-19: `axisfit.py`, steps 3 to 6 | New |
| Fuselage top and side scales; airfoil lift scales; the no tail rotor trim | The settings of section 3. The no tail rotor trim is `trim6.py` with the tail rotor out (no thrust, no power), the pedal held and the sideslip free. BUILT 2026-12-19: the no tail rotor trim (`trim6.tail_off`, `trim6.no_tail`, `trim6.py --no-tail-rotor`, read by `diagnose.py` against `noTailRotorFrom`) and the scales (`scales.py`) | New, on `trim6.py` |
| The limits | Section 3, "How far". BUILT 2026-12-22: `limits.py`, read by `axisfit.py` | New |
| The loop | Section 5, with its log. BUILT 2026-12-19: `tuneloop.py`; `diagnose.py --json` for it. Its log is kept in the pack's own helisim folder, `logs/`, kept out of the build by the pack's `.hemtt/project.toml` (the pack author, 2026-12-22). Not settled: whether the tools rewrite the comments above the tables they write (they leave them as they were) | New |

## 8. What changes in the guide and the rules

Wording for the pack author's go on each, before it is written:

- **The guide, "Refitting an aircraft"**: B5 and B6 set the surfaces' and fuselage's starting values from their sources; the loop
  tunes them. B6's front drag: the 0 ft row to the max range airspeed. Table D and "Why this order" become section 5. "Have the
  work checked" takes rule 27's new wording.
- **The author's rules** (their CLAUDE.md): rule 27 changed 2026-12-19 to the run-level check. Rule 29's "surfaces" and rule 45's
  "airframe" mean the geometry, mast, mass, inertia and cone, not the surfaces' coefficients, which the loop tunes.
- **`.claude/agents/guide-enforcer.md`**: checks a run before it starts and its log and report after; checks once that the loop's
  pass conditions match the guide's wording.

Written 2026-12-22 with the pack author's go on the exact wording: the guide's "The tuning loop in place of steps 2 to 9" after
table D, and the enforcer's rule 5, its "A tuning loop run" check and its read-only line. B5, B6, table D's rewrite and the
author's rules 29 and 45 are not changed.

## 9. Shipping

Core's `release/1.6.2` is open (63 commits ahead of master on 2026-12-19). This ships with it. The AH-64D pass waits for it, on
the flown rotor file `3fabbac95` with the held keys and the targets of 2026-12-19.

## 10. Open

- **How far each setting may go.** Settled 2026-12-22: the tools work it out from published data, for any aircraft
  (`limits.py`); the pack author has no number to give and the tools are to calculate one. Still open in it: the density Padfield's
  fuselage data were taken at (sea level assumed); a published measure for the side's CD; groups whose surfaces name more than one
  section (the EC665's fins).
