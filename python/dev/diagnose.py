"""The whole aircraft against every number in its targets file, on the pack as written: what misses, by how much, which
step of the tuning loop owns it, and which step to run next (docs/TUNING_LOOP_PLAN.md, sections 5 and 6).

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/diagnose.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from 20 --out <file>

It writes nothing to the pack. Read, at the targets file's conditions:

    trims           every targets speed (trim6.py); where one does not close, the force or moment left over and each
                    part's share of it
    torque          the trim's against the targets'                                         TORQUE_TOL
    nose attitude   the trim's against the targets' pitch                                   ANGLE_TOL
    hover bank      the hover's bank against the targets' (the hover holds no sideslip)     ANGLE_TOL
    sideslip        from --wings-level-from, the trim's against the targets'                ANGLE_TOL
    pedal           the trim's against the expected pedal (tailfit.py)                      PEDAL_TOL
    rates           ratePitch and rateRoll at rateStick each way, at every cyclic column, under power (ratefit.py).
                    With the collective dropped they are read, not judged: the autorotation check
    yaw             full pedal each way past the hover, and against the torque hot and heavy, against yawRate
                    (tailfit.py)                                                            RATE_TOL of the rate
    max range       at each maxRangeAlt, the torque level flight takes at its max range speed against the
                    target (drag_trim.py)                                                   TORQUE_TOL
    no tail rotor   from --wings-level-from, the tail rotor off and the pedal held (trim6.no_tail): the heading holds
                    where it trims and is stable in yaw. The lowest speed from which every faster one holds, against
                    noTailRotorFrom                                                         ranked in NO_TAIL_TOL
    tables          windtunnel.py with the real state imposed: the main rotor's lift factor, the side force and the
                    tail's lift coefficient it needs, against the pack's                    TABLE_TOL

Each miss is owned by one step of the loop: 2 cyclic, 3 pitch axis, 4 main rotor and front drag, 5 side axis, 6 yaw
axis. A speed that does not trim is owned by the step of the force or moment most left over there (LEFT_OWNER), or of
the control at its stop when everything balances. RUN NEXT is the earliest step that owns a speed that does not trim;
when every speed trims, the earliest step that owns a miss. Speeds past the targets' last torque are past the chart:
read and printed, never run next on.

The screen gets the report, misses largest first (the miss over its tolerance). Every number behind it goes to --out;
--json <file> gets the misses, the speeds that trim and what runs next for the tuning loop (tuneloop.py).
If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import contextlib
import faulthandler
import io
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import ratefit as R  # noqa: E402
import tailfit as TF  # noqa: E402
import windtunnel as WT  # noqa: E402
import drag_trim as DT  # noqa: E402
import stability as ST  # noqa: E402

ANGLE_TOL = 0.5  # deg: nose attitude, hover bank, sideslip - the user, 2026-12-19
PEDAL_TOL = 0.05  # -1 to 1: the trim's pedal off the expected pedal - the user, 2026-12-19
TORQUE_TOL = DT.TQ_TOL  # rotortables.py's and drag_trim.py's
TABLE_TOL = 0.0005  # nothing past the third decimal (the guide, table D step 5)
RATE_TOL = TF.RATE_TOL
NO_TAIL_TOL = 10.0  # kt, the unit a no tail rotor miss is ranked in: the targets' row spacing about 100 kt (Claude's, 2026-12-19)
STEPS = {2: 'cyclic', 3: 'pitch axis', 4: 'main rotor and front drag', 5: 'side axis', 6: 'yaw axis'}
AXIS = ('side', 'fore-aft', 'vertical', 'pitch', 'roll', 'yaw')  # airframe.LEFT_OVER's order
LEFT_OWNER = (5, 4, 4, 3, 2, 5)  # the step that owns a force or moment left over, by AXIS
CONTROL_OWNER = (4, 2, 2, 6)  # the step that owns a control at its stop, by trim6.controls()
SCREEN_MISSES = 20  # the most misses the screen lists
LB_TO_KG = 0.45359237


_START = time.time()
STALL_SECS = 60  # with no status line for this long, the code it is in is printed, and again every STALL_SECS


def say(msg):
    """A status line as the reading goes, with the time since it started. Restarts the stall watch."""
    print('  [%5.0f s] %s' % (time.time() - _START, msg), flush=True)
    faulthandler.cancel_dump_traceback_later()
    faulthandler.dump_traceback_later(STALL_SECS, repeat=True, file=sys.stdout)


# ---------------------------------------------------------------------------------------------
# Reading the aircraft
# ---------------------------------------------------------------------------------------------

def miss(where, kt, what, want, got, tol, step, fmt):
    """One number off its target by more than tol, or None. kt is the airspeed it is read at, None for none."""
    err = got - want
    if abs(err) <= tol:
        return None
    return dict(where=where, kt=kt, what=what, want=want, got=got, err=err, tol=tol, step=step, fmt=fmt, score=abs(err) / tol)


def word(i, v):
    """Which way a force or moment of AXIS i points, in words."""
    s = A.LEFT_OVER[i][1 if v > 0.0 else 2]
    return s.replace(' moment', '').replace(' force', '').replace('force ', '')


def no_trim(af, t, gwt, rho, pa):
    """A trim that does not close: the step that owns it, every force and moment left over (N, Nm), and the parts on the
    axis most left over, [(name, value)] the largest first, the weight among them on a force."""
    W = gwt * E.GRAVITY
    V = t['kt'] * A.KNOTS_TO_MPS
    left = T.residual(af, t['x'], V, gwt, rho, pa)
    i = max(range(6), key=lambda k: abs(left[k]))
    stops = [n for n, (_, v, lo, hi) in enumerate(T.controls(*t['x'][3:])) if not lo < v < hi]
    step = CONTROL_OWNER[stops[0]] if stops and abs(left[i]) < 1e-5 else LEFT_OWNER[i]
    parts = [(name, f[i] if i < 3 else m[i - 3]) for name, (f, m) in t['parts'].items()]
    if i < 3:
        parts.append(('weight', W * T.level_state(V, t['pitch'], t['bank'], t['beta'])[1][i]))
    return dict(step=step, axis=i, left=[v * W for v in left], parts=sorted(parts, key=lambda p: -abs(p[1])))


def read_trims(af, targets, gwt, rho, pa, wlf, side):
    """{kt: trim} at every targets speed, and the misses of torque, attitude, bank, sideslip and pedal."""
    say('trims at the %d targets speeds' % len(targets['rows']))
    trims = T.sweep(af, sorted(targets['rows']), gwt, rho, pa, wlf)
    say('trims done: %s kt close%s' % (' '.join('%.0f' % k for k, t in sorted(trims.items()) if t['ok']) or 'none',
                                        ', %s kt do not' % ' '.join('%.0f' % k for k, t in sorted(trims.items()) if not t['ok'])
                                        if not all(t['ok'] for t in trims.values()) else ''))
    expected = TF.expected_pedal(targets, side)
    out = []
    for kt, t in sorted(trims.items()):
        if not t['ok']:
            continue
        r, where = targets['rows'][kt], '%3.0f kt' % kt
        if r.get('torque') is not None:
            out.append(miss(where, kt, 'torque', r['torque'] / 100.0, t['tq'], TORQUE_TOL, 4, '%.3f'))
        if r.get('pitch') is not None:
            out.append(miss(where, kt, 'nose attitude, deg', r['pitch'], t['pitch'], ANGLE_TOL, 3, '%+.2f'))
        if kt < wlf and r.get('bank') is not None:
            out.append(miss(where, kt, 'hover bank, deg', r['bank'], t['bank'], ANGLE_TOL, 5, '%+.2f'))
        if kt >= wlf and r.get('sideslip') is not None:
            out.append(miss(where, kt, 'sideslip, deg', r['sideslip'], t['beta'], ANGLE_TOL, 5, '%+.2f'))
        out.append(miss(where, kt, 'pedal', E.math_linear_interp(expected, kt)[1], t['pedal'], PEDAL_TOL, 6, '%+.3f'))
    return trims, [m for m in out if m]


def read_tables(af, targets, gwt, rho, pa, wlf):
    """windtunnel.py's solve at every row that gives the whole state, and its needs against the pack."""
    say('windtunnel.py, the real state imposed')
    tunnel = WT.run(af, targets, gwt, rho, pa, wlf)
    say('windtunnel.py done: %d of %d speeds solved' % (sum(1 for p in tunnel.values() if p['ok']), len(tunnel)))
    out = []
    for kt, p in sorted(tunnel.items()):
        if not p['ok']:
            continue
        where = '%3.0f kt' % kt
        out += [miss(where, kt, 'main rotor lift factor', p['liftScale'], 1.0, TABLE_TOL, 4, '%.4f'),
                miss(where, kt, 'rotor side force', p['sf'], p['sfNow'], TABLE_TOL, 5, '%+.4f'),
                miss(where, kt, 'tail rotor CL', p['tailCL'], p['tailNow'], TABLE_TOL, 6, '%+.4f')]
    return tunnel, [m for m in out if m]


def read_rates(af, targets, gwt, rho, pa, wlf):
    """At every cyclic column: {kt: (trim, {(axis, way, dropped): deg/s})}, and the misses under power."""
    c = targets['cond']
    want, stick = (c['ratePitch'], c['rateRoll']), c['rateStick']
    kts = R.stops(R.main_rotor(af))[0]
    say('rates: %d cyclic columns, 8 flights each' % len(kts))
    trims = T.sweep(af, kts, gwt, rho, pa, wlf)
    rates, out = {}, []
    for kt in kts:
        t = trims[kt]
        got = {}
        if t['ok']:
            for ax, s in R.WAYS:
                for dropped in (False, True):
                    got[ax, s, dropped] = abs(R.flown(af, t, ax, s * stick, gwt, rho, pa, dropped))
                way = R.AXES[ax][3 if s > 0 else 4]
                out.append(miss('%3.0f kt' % kt, kt, '%s rate, %s, deg/s' % (R.AXES[ax][0], way), want[ax], got[ax, s, False],
                                RATE_TOL * want[ax], 2, '%.1f'))
            say('rates %3.0f kt under power: fwd %.0f aft %.0f left %.0f right %.0f' % ((kt,) + tuple(got[ax, s, False] for ax, s in R.WAYS)))
        else:
            say('rates %3.0f kt: does not trim' % kt)
        rates[kt] = (t, got)
    return rates, [m for m in out if m]


def read_yaw(af, targets, gwt, rho, pa, wlf):
    """Full pedal each way past the hover at every tail column and targets speed: {kt: (trim, {way: deg/s})}; the hot
    hover: dict or the reason it is not read; and the misses against yawRate."""
    want = targets['cond']['yawRate']
    tail = TF.tail_rotor(af)
    kts = sorted({round(v * A.MPS_TO_KNOTS, 1) for v in tail['liftCoefTable'][0][1:]} | set(targets['rows']))
    say('yaw: %d speeds, 2 flights each' % len(kts))
    trims = T.sweep(af, kts, gwt, rho, pa, wlf)
    yaw, out = {}, []
    for kt in kts:
        t, got = trims[kt], {}
        if t['ok'] and kt > 0.0:
            for s, way in ((-1.0, 'left'), (1.0, 'right')):
                got[way] = abs(TF.yaw_most(af, t, A.input_interp(s, t['pedal']), gwt, rho, pa))
                out.append(miss('%3.0f kt' % kt, kt, 'full pedal %s, deg/s' % way, want, got[way], RATE_TOL * want, 6, '%.1f'))
            say('yaw %3.0f kt: left %.0f right %.0f' % (kt, got['left'], got['right']))
        elif not t['ok']:
            say('yaw %3.0f kt: does not trim' % kt)
        yaw[kt] = (t, got)
    say('the heaviest hover at %.0f ft, %.0f C' % (TF.HOT_PA, TF.HOT_FAT))
    rhoHot = A.density(TF.HOT_PA, TF.HOT_FAT)
    try:
        tqMax, tgt = TF.hot_torque()
        t, w, why = TF.heaviest_hover(af, tqMax, rhoHot, TF.HOT_PA)
    except SystemExit as e:
        return yaw, str(e), [m for m in out if m]
    side = T.torque_side(af)
    t = T.solve(af, 0.0, w, rhoHot, TF.HOT_PA, {'beta': 0.0}, t['x'][:6] + [t['pedal']])
    if not t['ok']:
        return yaw, '%.0f kg does not trim there: %s' % (w, t['why']), [m for m in out if m]
    rate = abs(TF.yaw_flown(af, t, side, w, rhoHot, TF.HOT_PA)[0])
    say('hot hover: %.0f kg, full pedal against the torque %.1f deg/s' % (w, rate))
    out.append(miss('hot hover', None, 'full pedal against the torque, deg/s', want, rate, RATE_TOL * want, 6, '%.1f'))
    hot = dict(gwt=w, why=why, tqMax=tqMax, tgt=tgt, pedal=t['pedal'], rate=rate)
    return yaw, hot, [m for m in out if m]


def read_max_range(af, targets, gwt, wlf):
    """At each maxRangeAlt: the torque level flight takes at its max range speed (drag_trim.py), against the target.
    [row], misses."""
    want = DT.targets_by_alt(targets)
    fat = targets['cond'].get('fat', 15.0)
    rows, out = [], []
    if want:
        say('max range: %d altitudes' % len(want))
    for alt, kt, tq in want:
        t = DT.torque_at(af, alt, kt, gwt, fat, wlf)
        row = dict(alt=alt, kt=kt, want=tq, got=t['tq'] if t['ok'] else None, why='' if t['ok'] else t['why'])
        if t['ok']:
            out.append(miss('%5.0f ft' % alt, None, 'torque at max range %.1f kt' % kt, tq, t['tq'], TORQUE_TOL, 4, '%.3f'))
        say('max range %5.0f ft, %.1f kt: torque target %.1f%%, rig %s' % (alt, kt, tq * 100, '%.1f%%' % (t['tq'] * 100) if t['ok'] else 'no trim'))
        rows.append(row)
    return rows, [m for m in out if m]


def no_tail_at(af, kts, gwt, rho, pa, wlf):
    """With the tail rotor off and the pedal held, at each of kts: {kt: dict(trim, yawPerDeg, holds, leftYaw)}. Holds = a trim,
    and the weathercock stable there (stability.py, negative). leftYaw: the yaw moment left over, Nm, + nose left
    (airframe.LEFT_OVER); 0 on a trim, None where it does not trim with the tail either."""
    rows = {}
    for kt, (w, t) in sorted(T.no_tail(af, kts, gwt, rho, pa, wlf).items()):
        yaw, left = None, 0.0 if w['ok'] else None
        with T.tail_off(af):
            if t['ok']:
                yaw = ST.static(af, t, gwt, rho, pa)['yawPerDeg']
            elif w['ok']:
                left = T.residual(af, t['x'], kt * A.KNOTS_TO_MPS, gwt, rho, pa)[5] * gwt * E.GRAVITY
        rows[kt] = dict(trim=t, yawPerDeg=yaw, holds=t['ok'] and yaw < 0.0, leftYaw=left)
        say('no tail rotor %3.0f kt: %s' % (kt, 'holds, %+.2f kNm per deg of sideslip' % yaw if rows[kt]['holds'] else
                                             'no trim with the tail either' if left is None else
                                             'no trim, %s Nm %s left over' % (_n(left), word(5, left)) if not t['ok'] else
                                             'trims, not stable: %+.2f kNm per deg' % yaw))
    return rows


def read_no_tail(af, targets, gwt, rho, pa, wlf):
    """With the tail rotor off, at every targets speed from wlf: whether the heading holds - a trim, and the weathercock
    stable there (stability.py). {kt: dict}, and the miss: the lowest speed from which every faster one holds, against
    noTailRotorFrom."""
    c = targets['cond']
    if 'noTailRotorFrom' not in c:
        return {}, []
    kts = [kt for kt in sorted(targets['rows']) if kt >= wlf and kt > 0.0]
    say('no tail rotor: %d speeds' % len(kts))
    rows = no_tail_at(af, kts, gwt, rho, pa, wlf)
    want = next((kt for kt in kts if kt >= c['noTailRotorFrom']), None)
    held = [kt for kt in kts if all(rows[k]['holds'] for k in kts if k >= kt)]
    got = held[0] if held else None
    if want is None or got == want:
        return rows, []
    err = (got if got is not None else kts[-1] + NO_TAIL_TOL) - want
    return rows, [dict(where='no tail', kt=None, what='heading holds from, kt', want='%.0f' % want, got='%.0f' % got if got is not None else 'never',
                       err='%+.0f' % err if got is not None else '-', tol=NO_TAIL_TOL, step=6, fmt='%s', score=abs(err) / NO_TAIL_TOL)]


def diagnose(af, targets, gwt, rho, pa, wlf):
    """Everything read, every miss, and what runs next."""
    chartTop = max(TF.powered(targets))
    trims, misses = read_trims(af, targets, gwt, rho, pa, wlf, T.torque_side(af))
    tunnel, tables = read_tables(af, targets, gwt, rho, pa, wlf)
    rates, m = read_rates(af, targets, gwt, rho, pa, wlf)
    misses += m
    yaw, hot, m = read_yaw(af, targets, gwt, rho, pa, wlf)
    misses += m
    maxRange, m = read_max_range(af, targets, gwt, wlf)
    misses += m
    noTail, m = read_no_tail(af, targets, gwt, rho, pa, wlf)
    misses += m
    past = lambda kt: kt is not None and kt > chartTop + 1e-6
    open_ = {kt: no_trim(af, t, gwt, rho, pa) for kt, t in trims.items() if not t['ok']}
    held = [m for m in misses if not past(m['kt'])]
    #The tables windtunnel.py needs are what each would have to be, not misses of their own: shown in their own block, and
    #they count toward what runs next
    needs = [m for m in tables if not past(m['kt'])]
    owners = [o['step'] for kt, o in open_.items() if not past(kt)]
    if owners:
        step = min(owners)
        why = 'no trim at %s' % ', '.join('%.0f kt' % kt for kt, o in sorted(open_.items()) if o['step'] == step and not past(kt))
    elif held or needs:
        step = min(m['step'] for m in held + needs)
        mine = [m for m in held if m['step'] == step]
        table = [m for m in needs if m['step'] == step]
        if mine:
            worst = max(mine, key=lambda m: m['score'])
            why = '%d miss%s, the worst %s %s' % (len(mine), '' if len(mine) == 1 else 'es', worst['where'].strip(), worst['what'])
        else:
            why = 'its tables are off what windtunnel.py needs at %s' % ', '.join(sorted({m['where'].strip() for m in table}))
    else:
        step, why = None, ''
    return dict(chartTop=chartTop, trims=trims, open=open_, tunnel=tunnel, tables=tables, rates=rates, yaw=yaw, hot=hot, maxRange=maxRange, noTail=noTail,
                misses=sorted(held, key=lambda m: -m['score']), past=[m for m in misses if past(m['kt'])], step=step, why=why)


# ---------------------------------------------------------------------------------------------
# The report and the detail
# ---------------------------------------------------------------------------------------------

def _n(v):
    return '{:,.0f}'.format(abs(v))


def miss_line(n, m):
    f = m['fmt']
    return '  %2d %-9s %-36s %9s %9s %9s  %4.1fx  %d %s' % (n, m['where'], m['what'], f % m['want'], f % m['got'], f % m['err'], m['score'],
                                                         m['step'], STEPS[m['step']])


TABLE_ROWS = (('main rotor lift factor', 'liftScale', None, '%.4f', 4), ('rotor side force', 'sf', 'sfNow', '%+.4f', 5),
              ('tail rotor CL', 'tailCL', 'tailNow', '%+.4f', 6))


def tables_block(d):
    """What windtunnel.py needs of each table at every speed it solved, the pack's beneath; * where they differ past TABLE_TOL."""
    kts = [kt for kt, p in sorted(d['tunnel'].items()) if p['ok']]
    if not kts:
        return ['TABLES NEEDED   windtunnel.py solved no speed']
    out = ['%-34s' % 'TABLES NEEDED (windtunnel.py)' + ''.join('%9.0f' % kt for kt in kts) + ' kt   owner']
    for name, need, now, fmt, step in TABLE_ROWS:
        cells = [(d['tunnel'][kt][need], d['tunnel'][kt][now] if now else 1.0) for kt in kts]
        out.append('%-34s' % ('  %s, needed' % name) + ''.join('%8s%s' % (fmt % n, '*' if abs(n - p) > TABLE_TOL else ' ') for n, p in cells)
                   + '      %d %s' % (step, STEPS[step]))
        out.append('%-34s' % '      the pack' + ''.join('%8s ' % (fmt % p) for _, p in cells))
    out.append('  * past the third decimal. The real sideslip, bank and torque imposed; what each table would have to be there.')
    return out


def report(d, a, targets, gwt, pa):
    c = targets['cond']
    out = ['DIAGNOSIS  %s  %s kg (%.1f lb)  %.0f ft %.0f C  wings level from %.0f kt' % (
        os.path.basename(a.targets), _n(gwt), gwt / LB_TO_KG, pa, c.get('fat', 15.0), a.wings_level_from),
        'config %s' % E.AH64_CONFIG, '']
    closes = [kt for kt, t in sorted(d['trims'].items()) if t['ok']]
    out.append('TRIM     closes %s kt%s' % (' '.join('%.0f' % k for k in closes) or 'nothing',
                                           '     open %s kt' % ' '.join('%.0f' % k for k in sorted(d['open'])) if d['open'] else ''))
    for kt, o in sorted(d['open'].items()):
        t, i = d['trims'][kt], o['axis']
        out.append('')
        out.append('%3.0f kt  no trim: %s%s' % (kt, t['why'], '   (past the chart)' if kt > d['chartTop'] else ''))
        out.append('  left over    ' + '   '.join('%s %s %s %s' % (AXIS[k], _n(v), A.LEFT_OVER[k][0], word(k, v))
                                                  for k, v in sorted(enumerate(o['left']), key=lambda kv: -abs(kv[1])) if abs(v) >= 1.0))
        total = sum(abs(v) for _, v in o['parts']) or 1.0
        big = [(name, v) for name, v in o['parts'] if abs(v) >= 0.01 * total]
        small = len(o['parts']) - len(big)
        out.append('  %s by part  ' % AXIS[i] + '   '.join('%s %s %s %s' % (name, _n(v), A.LEFT_OVER[i][0], word(i, v)) for name, v in big)
                   + ('   (%d other%s under 1%%)' % (small, '' if small == 1 else 's') if small else ''))
        out.append('  owner        %d %s' % (o['step'], STEPS[o['step']]))
    out.append('')
    if d['misses']:
        out.append('MISSES, largest first  %-36s %9s %9s %9s  /tol   owner' % ('', 'want', 'got', 'error'))
        out += [miss_line(n + 1, m) for n, m in enumerate(d['misses'][:SCREEN_MISSES])]
        if len(d['misses']) > SCREEN_MISSES:
            out.append('  and %d more in %s' % (len(d['misses']) - SCREEN_MISSES, a.out))
    else:
        out.append('MISSES   none inside the chart')
    if d['past']:
        out.append('PAST THE CHART (over %.0f kt)  %d miss%s, in %s' % (d['chartTop'], len(d['past']), '' if len(d['past']) == 1 else 'es', a.out))
    out.append('')
    out += tables_block(d)
    aft = [(kt, g[0, -1.0, True]) for kt, (t, g) in sorted(d['rates'].items()) if g]
    out.append('FULL AFT, THE COLLECTIVE DROPPED   ' + '   '.join('%.0f kt %.0f' % kv for kv in aft) + ' deg/s (read, not judged)')
    if isinstance(d['hot'], str):
        out.append('HOT HOVER   not read: ' + d['hot'])
    for r in d['maxRange']:
        if r['got'] is None:
            out.append('MAX RANGE %s ft   no trim at %.1f kt: %s' % (_n(r['alt']), r['kt'], r['why']))
    out.append('')
    out.append('RUN NEXT  step %d, %s: %s' % (d['step'], STEPS[d['step']], d['why']) if d['step'] else 'NOTHING MISSES inside the chart')
    return out


def detail(d, af, targets, gwt, rho, pa, wlf, screen):
    """Every number behind the report."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print('\n'.join(screen))
        print('\n\nTRIMS, every targets speed (trim6.py)')
        T.report(d['trims'], targets)
        print('\nEACH PART AT EVERY TRIM: force N side (+ right) / fore-aft (+ forward) / vertical (+ up), moment Nm pitch (+ nose up) '
              '/ roll (+ right) / yaw (+ nose left)')
        for kt, t in sorted(d['trims'].items()):
            print('  %3.0f kt%s' % (kt, '' if t['ok'] else '  NO: ' + t['why']))
            for name, (f, m) in t['parts'].items():
                print('     %-14s %9.0f %9.0f %9.0f   %10.0f %10.0f %10.0f' % ((name,) + tuple(f) + tuple(m)))
        print('\nTABLES NEEDED, the real sideslip, bank and torque imposed (windtunnel.py)')
        print('   kt | pitch  | cyc fwd | cyc left | coll  | main lift x | side force (pack) | tail CL (pack)')
        for kt, p in sorted(d['tunnel'].items()):
            print('  %3.0f | %+6.2f | %+.3f  | %+.3f   | %.3f |    %.4f   | %+.4f (%+.4f) | %+.4f (%+.4f) %s' % (
                kt, p['pitch'], p['cyc'], p['cycLR'], p['coll'], p['liftScale'], p['sf'], p['sfNow'], p['tailCL'], p['tailNow'],
                '' if p['ok'] else 'NO: ' + p['why']))
        c = targets['cond']
        print('\nRATES at %.2f stick, the most reached in %.1f s from the trim, deg/s (ratefit.py); targets pitch %.0f, roll %.0f' % (
            c['rateStick'], TF.FLOWN_SECS, c['ratePitch'], c['rateRoll']))
        print('   kt | under power: fwd  aft  left right | collective dropped: fwd  aft  left right')
        for kt, (t, g) in sorted(d['rates'].items()):
            if not g:
                print('  %3.0f | does not trim: %s' % (kt, t['why']))
                continue
            print('  %3.0f |             %4.0f %4.0f %4.0f %4.0f  |                     %4.0f %4.0f %4.0f %4.0f' % ((kt,) + tuple(
                g[ax, s, dr] for dr in (False, True) for ax, s in R.WAYS)))
        print('\nYAW, full pedal, the most reached in %.1f s from the trim, deg/s (tailfit.py); target %.0f' % (TF.FLOWN_SECS, c['yawRate']))
        for kt, (t, g) in sorted(d['yaw'].items()):
            if kt > 0.0:
                print('  %3.0f | %s' % (kt, 'left %.1f  right %.1f' % (g['left'], g['right']) if g else 'does not trim: ' + t['why']))
        h = d['hot']
        print('  hot hover: ' + (h if isinstance(h, str) else '%.0f ft %.0f C, %s kg (%s lb), stopped by %s; torque held %.1f%%, TGT %.0f C; '
                                 'trim pedal %+.3f; full pedal against the torque 1 s after: %.1f deg/s' % (
                                     TF.HOT_PA, TF.HOT_FAT, _n(h['gwt']), _n(h['gwt'] / LB_TO_KG), h['why'], h['tqMax'] * 100, h['tgt'],
                                     h['pedal'], h['rate'])))
        print('\nMAX RANGE, level flight at %.0f C: the torque at max range speed (drag_trim.py)' % c.get('fat', 15.0))
        for r in d['maxRange']:
            print('  %5.0f ft  %5.1f kt  target %.1f%%, rig %s' % (r['alt'], r['kt'], r['want'] * 100,
                                                               '%.1f%%' % (r['got'] * 100) if r['got'] is not None else 'no trim: ' + r['why']))
        print('\nNO TAIL ROTOR, the pilot\'s pedal held (trim6.no_tail); holds = a trim, and stable in yaw (stability.py, negative)')
        for kt, r in sorted(d['noTail'].items()):
            t = r['trim']
            print('  %3.0f kt  %s' % (kt, 'sideslip %+.2f  bank %+.2f  yaw per deg %+.2f kNm  %s' % (
                t['beta'], t['bank'], r['yawPerDeg'], 'holds' if r['holds'] else 'NOT STABLE') if t['ok'] else 'no trim: ' + t['why']))
        print('\nEVERY MISS, inside the chart, past it, then the tables windtunnel.py needs')
        for n, m in enumerate(d['misses'] + d['past'] + d['tables']):
            print(miss_line(n + 1, m))
    return buf.getvalue()


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--out', required=True, help='the file every number behind the report goes to')
    ap.add_argument('--json', help='the misses, the speeds that trim and what runs next, for the tuning loop (tuneloop.py)')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('diagnose needs --targets')
    af, targets, gwt, pa, rho = T.setup(a)
    for k in ('ratePitch', 'rateRoll', 'rateStick', 'yawRate'):
        if k not in targets['cond']:
            raise SystemExit('The targets file gives no ' + k)
    say('reading %s' % os.path.basename(a.targets))
    d = diagnose(af, targets, gwt, rho, pa, a.wings_level_from)
    say('done')
    faulthandler.cancel_dump_traceback_later()
    screen = report(d, a, targets, gwt, pa)
    print('\n' + '\n'.join(screen), flush=True)
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write(detail(d, af, targets, gwt, rho, pa, a.wings_level_from, screen))
    if a.json:
        keep = ('where', 'kt', 'what', 'want', 'got', 'err', 'tol', 'step', 'fmt')
        with open(a.json, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(dict(step=d['step'], why=d['why'], chartTop=d['chartTop'],
                           trims=sorted(kt for kt, t in d['trims'].items() if t['ok']),
                           open={'%g' % kt: o['step'] for kt, o in d['open'].items()},
                           misses=[{k: m[k] for k in keep} for m in d['misses']]), f, indent=1)
