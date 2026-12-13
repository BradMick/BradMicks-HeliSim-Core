"""Compressor map generator - builds an engine's compressorMap[] from its ratings table, smooth.

Run it:  python python/tools/compressor_map.py <bmkhs_config folder> <ratings file> [--smooth]

The config folder is the aircraft's bmkhs_config/ - its helisim_engine.hpp gives the engine's
spec (pressureRatio, massFlow, maxNg, powerKw, efficiencies) and helisim_simpleRotor.hpp the
rotor the check flies. The ratings file is one rating per line, from the engine's limitations
table, all at sea level:

    #name  FAT_C  N1      T45_C  torque
    MCP    5      0.950   894    0.940
    TOP    5      0.968   928    1.006

N1 and torque are fractions (96.8 % = 0.968). Rows below the lowest rating - start, idle, flat
pitch - come from Core's T700-701C map, scaled to this engine's pressure ratio; the rating rows
are solved so each rating lands on its N1, T45 and torque; above the highest rating the map
carries on along the last two ratings. Then the map is smoothed, so it has no step and no kink:
from the row below the join (the last row under the lowest rating) every column is a monotone
cubic through the rows, a row every SMOOTH_STEP; above the join, airflow and the turbine's share
are one cubic fitted to the rating rows, straight on past the highest. The ratings land near
their rows, not on them.

--smooth solves nothing: it smooths the map already in the engine's helisim_engine.hpp, for a map
whose rating rows were solved before.

It prints the block to paste into the engine's Compressor class, then flies every rating in the
rig to show where it lands, and a collective sweep at 20 and 15 fps: a held collective's torque
must not swing. A step in a map makes the governor cycle the torque at low frame rates.
"""
import math
import os
import sys

if len(sys.argv) < 3:
    print(__doc__)
    sys.exit(1)
os.environ['BMKHS_CONFIG'] = os.path.abspath(sys.argv[1])
#The rating check flies the rig, which lives in dev/ beside this folder.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'dev'))
import engine as E

XC = (E.GT_GAMMA_COLD - 1) / E.GT_GAMMA_COLD
XH = (E.GT_GAMMA_HOT - 1) / E.GT_GAMMA_HOT
T700_PR = 17.0
#Below the lowest rating, T700 rows closer than this are dropped so the map does not step.
BLEND_GAP = 0.05
#x between the rows of the smoothed map
SMOOTH_STEP = 0.005
#The sweep: the collectives held, and the frame rates their torque must not swing at
SWEEP_COLLECTIVES = [0.30 + 0.05 * k for k in range(15)]
SWEEP_FPS = (20, 15)


def read_ratings(path):
    out = []
    for line in open(path):
        line = line.split('#')[0].split()
        if line:
            name, fat, ng, tgt, tq = line[:5]
            eff = float(line[5]) if len(line) > 5 else None
            out.append((name, float(fat), float(ng), float(tgt), float(tq), eff))
    return sorted(out, key=lambda r: r[2])


def engine_spec():
    e = E.CFG['Engines']['Engine01']
    c = e['Compressor']
    return dict(pr=c['pressureRatio'], mdot=c['massFlow'], maxNg=e['maxNg'], kw=e['powerKw'],
                etaT=e['CompressorTurbine']['turbineEfficiency'], etaPt=e['PowerTurbine']['ptEfficiency'],
                airflowTable=c['airflowTable'])


def scaled_t700_row(row, pr):
    """A T700 row in this engine's pressure ratio. The pressure ratio keeps the T700's share of its
    design ratio in log terms - 1.0 at standstill, this engine's ratio at 100%. The turbine takes
    the same share of what the compressor makes - the share held below the first fitted row, taken
    of this row's own pressure ratio. Holding the expansion instead leaves the compressor turbine
    taking more than the compressor makes at low Ng, so the power turbine turns nothing until idle."""
    base = E.COMPRESSOR_MAP
    prFrac = pr ** (math.log(T700_PR * row[1]) / math.log(T700_PR)) / pr
    _, prs, _, _, ct = E.math_linear_interp(base, max(row[0], 0.6173))
    share = math.log(T700_PR ** ct) / math.log(T700_PR * prs)
    return [row[0], prFrac, row[2], row[3], max(share * math.log(pr * prFrac) / math.log(pr), 0.0)]


def rating_x(spec, fat, ng):
    """A rating's N1 on the map's axis: corrected to its FAT, a fraction of maxNg."""
    return ng / math.sqrt((fat + E.DEG_C_TO_KELVIN) / E.GT_STD_TEMP_K) / spec['maxNg']


def solve(spec, base, fat, ng, tgt, tq, effGiven=None):
    """One rating, steady state at sea level: TGT fixes the compressor turbine expansion,
    torque fixes the airflow. PR comes from the base map, efficiency too unless the rating gives it."""
    t2 = fat + E.DEG_C_TO_KELVIN
    theta = t2 / E.GT_STD_TEMP_K
    x = rating_x(spec, fat, ng)
    _, prf, _, eff, _ = E.math_linear_interp(base, x)
    if effGiven is not None:
        eff = effGiven
    pr = spec['pr'] * prf
    t3 = t2 * (1 + (pr ** XC - 1) / eff)
    w = E.GT_CP_COLD * (t3 - t2) / E.GT_CP_HOT
    t45 = tgt + E.DEG_C_TO_KELVIN
    t4 = t45 + w
    er = (1 - w / (spec['etaT'] * t4)) ** (-1 / XH)
    if er >= pr:
        raise SystemExit('%.0f C at N1 %.3f is too cool to turn the compressor - check the rating' % (tgt, ng))
    ptPerKg = E.GT_CP_HOT * t45 * spec['etaPt'] * (1 - (er / pr) ** XH)
    airflow = E.math_linear_interp(spec['airflowTable'], fat)[1]
    mDot = tq * spec['kw'] / ptPerKg
    flow = mDot / (spec['mdot'] * airflow / math.sqrt(theta))
    return [x, prf, flow, eff, math.log(er) / math.log(spec['pr'])]


def build(spec, ratings):
    base = [scaled_t700_row(r, spec['pr']) for r in E.COMPRESSOR_MAP]
    fitted = [solve(spec, base, fat, ng, tgt, tq, eff) for _, fat, ng, tgt, tq, eff in ratings]
    rows = [r for r in base if r[0] <= fitted[0][0] - BLEND_GAP]
    rows += fitted
    if len(fitted) > 1:
        (x1, _, f1, _, c1), (x2, _, f2, _, c2) = fitted[-2], fitted[-1]
        for r in base:
            if r[0] > x2:
                t = (r[0] - x2) / (x2 - x1)
                rows.append([r[0], r[1], f2 + (f2 - f1) * t, r[3], c2 + (c2 - c1) * t])
    return rows


def existing(ratedX):
    """The map already in helisim_engine.hpp, less its rows inside BLEND_GAP below the lowest rating."""
    rows = E.CFG['Engines']['Engine01']['Compressor'].get('compressorMap')
    if not rows:
        raise SystemExit('--smooth: this engine declares no compressorMap[] of its own')
    first = min(ratedX)
    return [list(r) for r in rows if not (first - BLEND_GAP < r[0] < first - 1e-4)]


def pchip(xs, ys):
    """Monotone cubic through the points (Fritsch-Carlson). f(x) -> (value, slope)."""
    n = len(xs)
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(ys[i + 1] - ys[i]) / h[i] for i in range(n - 1)]
    m = [d[0]] + [0.0] * (n - 2) + [d[-1]]
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])

    def f(x):
        i = max([k for k in range(n - 1) if xs[k] <= x] or [0])
        t = (x - xs[i]) / h[i]
        y = ((2 * t**3 - 3 * t**2 + 1) * ys[i] + (t**3 - 2 * t**2 + t) * h[i] * m[i]
             + (-2 * t**3 + 3 * t**2) * ys[i + 1] + (t**3 - t**2) * h[i] * m[i + 1])
        s = ((6 * t**2 - 6 * t) * ys[i] + (3 * t**2 - 4 * t + 1) * h[i] * m[i]
             + (-6 * t**2 + 6 * t) * ys[i + 1] + (3 * t**2 - 2 * t) * h[i] * m[i + 1]) / h[i]
        return y, s
    return f


def rated_curve(curve, join, rated):
    """A column above the join: leaves it on the curve's value and slope as a cubic fitted by least
    squares to the rating rows' {x, value}, then straight on from the highest."""
    y0, s0 = curve(join)
    pts = [(x - join, y - y0 - s0 * (x - join)) for x, y in rated]
    if len(pts) == 1:
        (u, v), = pts
        a, b = v / (u * u), 0.0
    else:
        s22 = sum(u**4 for u, _ in pts)
        s23 = sum(u**5 for u, _ in pts)
        s33 = sum(u**6 for u, _ in pts)
        t2 = sum(u**2 * v for u, v in pts)
        t3 = sum(u**3 * v for u, v in pts)
        det = s22 * s33 - s23 * s23
        a, b = (t2 * s33 - t3 * s23) / det, (s22 * t3 - s23 * t2) / det
    ue = max(u for u, _ in pts)
    ye = y0 + s0 * ue + a * ue**2 + b * ue**3
    se = s0 + 2 * a * ue + 3 * b * ue**2

    def g(x):
        u = x - join
        return y0 + s0 * u + a * u**2 + b * u**3 if u <= ue else ye + se * (u - ue)
    return g


def smooth(rows, ratedX):
    """The map with no step and no kink. From the row below the join - the last row under the lowest
    rating - every column is a monotone cubic through the rows, a row every SMOOTH_STEP and the rows
    kept; above the join, airflow and the turbine's share leave it on that curve's slope as a cubic
    fitted to the rating rows."""
    xs = [r[0] for r in rows]
    join = max(x for x in xs if x < min(ratedX) - 1e-4)
    start = max([x for x in xs if x < join] or [join])
    curves = [pchip(xs, [r[c] for r in rows]) for c in range(1, 5)]
    steps = int(round((xs[-1] - start) / SMOOTH_STEP))
    #Off the rows by half a step at least - a short segment turns the printed rounding into a kink
    grid = [round(start + SMOOTH_STEP * k, 4) for k in range(steps + 1)]
    grid = sorted([x for x in grid if min(abs(x - k) for k in xs) >= SMOOTH_STEP / 2]
                  + [x for x in xs if x >= start])
    out = [list(r) for r in rows if r[0] < start] + [[x] + [f(x)[0] for f in curves] for x in grid]
    for c in (2, 4):
        rated = [(r[0], r[c]) for r in rows if min(abs(r[0] - x) for x in ratedX) < 1e-4]
        g = rated_curve(curves[c - 1], join, rated)
        for r in out:
            if r[0] > join:
                r[c] = g(r[0])
    return out


def use(rows):
    for e in E.CFG['Engines'].values():
        if isinstance(e, dict) and 'Compressor' in e:
            e['Compressor']['compressorMap'] = rows


def governed_at(fat, tq):
    lo, hi, a = 0.0, 1.0, None
    for _ in range(12):
        m = (lo + hi) / 2
        a = E.pulled(0, fat, False, m, secs=100.0)
        if a.tq() < tq and a.nrFrac() >= E.PERF_ON_SPEED:
            lo = m
        else:
            hi = m
    return a


def swing(coll, fps):
    """Torque peak to peak over the last 20 s of a collective held from 45 s, every engine, at this
    frame rate, 15 C at sea level."""
    dt = 1.0 / fps
    a = E.Heli()
    E.start_to(a, a.all_engines(), 'IDLE', 30.0, dt, E.JITTER)
    a.H['pwrLvr'] = [E.FLY] * len(a.all_engines())
    dts = E.dt_stream(dt, E.JITTER)
    tq = []
    while a.t < 90.0:
        a.frame(next(dts), coll=coll * E.clamp((a.t - 45.0) / E.NORMAL_PULL_SEC, 0.0, 1.0))
        if a.t >= 70.0:
            tq.append(a.tq())
    return max(tq) - min(tq)


def fuel_idle():
    e = E.CFG['Engines']['Engine01']
    idleNg = e['Compressor']['idleNg']
    lo, hi = 0.05, e['Governor']['fuelFly']
    def idle(fuel):
        E.OVERRIDES['fuelIdle'] = fuel
        a = E.Heli()
        E.start_to(a, a.all_engines(), 'IDLE', 80.0, E.ARMA_DT, E.JITTER)
        return a

    for _ in range(16):
        m = (lo + hi) / 2
        a = idle(m)
        #A trip reads Ng 0 - too rich, not too lean.
        if a.tripped() or a.ng() > idleNg:
            hi = m
        else:
            lo = m
    fuel = round((lo + hi) / 2, 3)
    a = idle(fuel)
    E.OVERRIDES.pop('fuelIdle', None)
    return fuel, a


if __name__ == '__main__':
    ratings = read_ratings(sys.argv[2])
    spec = engine_spec()
    ratedX = [rating_x(spec, fat, ng) for _, fat, ng, _, _, _ in ratings]
    rows = existing(ratedX) if '--smooth' in sys.argv else build(spec, ratings)
    rows = smooth(rows, ratedX)

    print('compressorMap[] = {')
    for i, r in enumerate(rows):
        print('     %s{%.4f, %.4f, %.4f, %.3f, %.4f}' % (' ' if i == 0 else ',', *r))
    print('};')

    use(rows)
    print('\nCheck - each rating flown in the rig, governed to its torque (target in brackets):')
    for name, fat, ng, tgt, tq, _ in ratings:
        a = governed_at(fat, tq)
        print('  %-6s %3.0f C  torque %5.1f %% (%5.1f)  N1 %.4f (%.3f)  T45 %4.0f (%4.0f)'
              % (name, fat, a.tq() * 100, tq * 100, a.ng(), ng, a.tgt(), tgt))
    print('\nCheck - a held collective, 15 C, torque swing at %s fps (every line should read 0.000):'
          % ' and '.join(str(f) for f in SWEEP_FPS))
    for c in SWEEP_COLLECTIVES:
        print('  collective %.2f   %s' % (c, '   '.join('%.3f' % swing(c, f) for f in SWEEP_FPS)))
    fuel, a = fuel_idle()
    print('\nfuelIdle that settles at idleNg: %.3f  (Ng %.4f, TGT %.0f C, torque %.1f %%)'
          % (fuel, a.ng(), a.tgt(), a.tq() * 100))
