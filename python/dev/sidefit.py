"""The main rotor's sideForceCorrection[] rows from the sideslip the real aircraft flies at.

A helicopter flown ball-centered and wings level carries a few degrees of sideslip, and it hovers
with one side low. Both come from the side forces having to balance: the tail rotor's thrust, the
fin, the fuselage, and the main rotor's own side force. The simple rotor's four blade positions
cannot make all of that last one, so the pack declares it: sideForceCorrection[], a share, by
airspeed, of the main rotor's torque on the airframe over its radius, applied sideways. It goes with the torque as the tail
rotor's push does, so the sideslip stays where it is fitted as the power changes. This solves the rows.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/sidefit.py --targets python/dev/fits/<pack>_targets.txt --log <file>

Every airspeed in the targets file that gives BOTH a sideslip and a bank gets a row: the hover at
no sideslip and the bank it hangs at, forward flight wings level at the sideslip the flight path
marker shows. At each, sideslip and bank are imposed and all six forces and moments are balanced
for pitch, collective, both cyclics, the pedal - and the side force share that makes it hold.
Each speed is solved with the whole table in place, the others' cells as they stand: the trim reads the table at the speed in
the rotor disc's plane, a little under the airspeed, so a speed's cell and the one below both count. Every speed is solved
again until no cell moves. Written to five decimals: at 20 kt the fourth moves the sideslip a degree.

Printed: the row for each speed beside the pack's value there now, and the pedal and lateral
cyclic the aircraft then trims at. The pedal will not be the real pedal yet: that is the tail
rotor's rows, tailfit.py, the next step. The rows are written into the main rotor's class in
helisim_simpleRotor.hpp on every run, logged cell by cell (hpp.write_table); a speed that does
not solve is written as reached, listed after, and it exits 1.

The share is about 1 in forward flight and less in the hover (the AH-64D: 0.23, then 0.80 to 1.05). A row far outside that,
or one that swings sign between speeds, means something else is carrying a side force it should
not (a fin angle, a wing, a fuselage side row): find that, do not fit around it. A speed that will
not solve prints NO. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import hpp as H  # noqa: E402


SWEEPS_MAX = 20  # every speed solved again this often at most, until no cell moves
SF_MOVE = 1e-7  # a cell moving less than this has stopped


def table(cells):
    """sideForceCorrection[] as the rig holds it, from {kt: share}."""
    return [[kt * A.KNOTS_TO_MPS, sf] for kt, sf in sorted(cells.items())]


def rows_of(af, main):
    """The rotor's rows as the rig holds them: the BET rotor's (BMKHS_ROTOR_MODEL=1) or the simple rotor's."""
    return af.bet[0].sideForceCorrection if af.bet else main.get('sideForceCorrection')


def set_rows(af, main, rows):
    if af.bet:
        af.bet[0].sideForceCorrection = rows
    else:
        main['sideForceCorrection'] = rows


def solve(af, main, kt, beta, bank, gwt, rho, pa, guess, cells):
    """Sideslip and bank imposed at kt, the whole table in place with kt's own cell the one solved: (trim dict with the side
    force share 'sf', ok). The trim reads the table at the speed in the rotor disc's plane, a little under the airspeed
    (fn_simpleRotor's _velXY), so the cell below kt counts too."""
    V = kt * A.KNOTS_TO_MPS

    def res(y):
        set_rows(af, main, table({**cells, kt: y[5]}))
        return T.residual(af, [y[0], bank, beta, y[1], y[2], y[3], y[4]], V, gwt, rho, pa)
    y0 = [guess['pitch'], guess['coll'], guess['cyc'], guess['cycLR'], guess['pedal'], cells[kt]]
    y, r0 = T.newton(res, y0, [1e-3, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5], [4.0, 0.15, 0.15, 0.15, 0.25, 0.05])
    res(y)
    ok = max(abs(v) for v in r0) < 1e-5 and 0.0 <= y[1] <= 1.0 and all(abs(v) <= 1.0 for v in y[2:5])
    _, _, tq = af.forces(T.level_state(V, y[0], bank, beta)[0], y[2], y[3], y[4], y[1], rho, pa, gwt=gwt)
    why = '' if ok else A.why_no_trim(T.controls(*y[1:5]), r0, gwt * E.GRAVITY, 1e-5)
    return dict(pitch=y[0], coll=y[1], cyc=y[2], cycLR=y[3], pedal=y[4], sf=y[5], tq=tq, why=why), ok


def fit(af, targets, gwt, rho, pa, wingsLevelFrom):
    """[(kt, m/s, share, trim, ok, the pack's share there before)] for every targets row with a sideslip and a bank.
    Each speed is solved with the others' cells in place, then every speed again until no cell moves more than SF_MOVE.
    The rig is left with the new rows set."""
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    old = rows_of(af, main) or [[0.0, 0.0], [1000.0, 0.0]]
    rows = [r for _, r in sorted(targets['rows'].items()) if r.get('sideslip') is not None and r.get('bank') is not None]
    guess = T.sweep(af, [r['kt'] for r in rows], gwt, rho, pa, wingsLevelFrom)
    was = {r['kt']: E.math_linear_interp(old, r['kt'] * A.KNOTS_TO_MPS)[1] for r in rows}
    cells = dict(was)
    for n in range(1, SWEEPS_MAX + 1):
        out, moved = [], 0.0
        for r in rows:
            kt = r['kt']
            t, ok = solve(af, main, kt, r['sideslip'], r['bank'], gwt, rho, pa, guess[kt], cells)
            moved, cells[kt] = max(moved, abs(t['sf'] - cells[kt])), t['sf']
            if ok:
                guess[kt] = t
            out.append((kt, kt * A.KNOTS_TO_MPS, t['sf'], t, ok, was[kt]))
        if moved < SF_MOVE:
            break
    else:
        out = [(kt, V, sf, dict(t, why=t['why'] or 'the cells still move after %d sweeps' % SWEEPS_MAX), False, w)
               for kt, V, sf, t, ok, w in out]
    set_rows(af, main, table(cells))
    return out


def write(af, out, log):
    """The rows into the pack, logged: rotorSideForceCorrection[] for the BET rotor, sideForceCorrection[] in the main rotor's
    class for the simple one. Cells changed."""
    if af.bet:
        return H.write_table(os.path.join(E.AH64_CONFIG, 'helisim_rotor.hpp'), 'rotorSideForceCorrection',
                             [[kt, sf] for kt, _, sf, _, _, _ in out], log, ('%g', '%.5f'))
    return H.write_table(os.path.join(E.AH64_CONFIG, 'helisim_simpleRotor.hpp'), 'sideForceCorrection',
                         [[H.Raw(A.kt_key(V)), sf] for _, V, sf, _, _, _ in out], log, ('%g', '%.5f'), where=('type', 'main'))


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--log', required=True, help='the file every write to the pack is logged to')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('sidefit needs --targets: the sideslip and bank by airspeed')
    af, targets, gwt, pa, rho = T.setup(a)
    out = fit(af, targets, gwt, rho, pa, a.wings_level_from)
    print('%.0f kg, %.0f ft. Sideslip and bank imposed; the side force share solved.' % (gwt, pa))
    print('   kt | sideslip  bank | share    (pack now) | then trims at: pedal (real)   cyc left (real)   pitch   coll   torque')
    for kt, V, sf, t, ok, was in out:
        r = targets['rows'][kt]
        print('  %3.0f |  %+5.1f   %+5.1f |  %+.4f  (%+.4f)  |                %+.3f (%s)   %+.3f (%s)   %+6.2f  %.3f  %5.1f%% %s' % (
            kt, r['sideslip'], r['bank'], sf, was, t['pedal'], T._real(r, 'pedal', '%+.3f'), t['cycLR'], T._real(r, 'cycLeft', '%+.2f'),
            t['pitch'], t['coll'], t['tq'] * 100, '' if ok else 'NO: ' + t['why']))
    n = write(af, out, a.log)
    print('\n' + ('helisim_rotor.hpp: rotorSideForceCorrection[]' if af.bet else 'helisim_simpleRotor.hpp: sideForceCorrection[] (type main)') + ' written, %d cell%s changed, logged to %s' % (
        n, '' if n == 1 else 's', a.log))
    bad = [(kt, t['why']) for kt, _, _, t, ok, _ in out if not ok]
    if bad:
        print('\n%d PROBLEM%s - written as reached:' % (len(bad), '' if len(bad) == 1 else 'S'))
        for kt, why in bad:
            print('  - %.0f kt does not solve: %s' % (kt, why))
        sys.exit(1)
