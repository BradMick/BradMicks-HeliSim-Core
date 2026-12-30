"""How steady the torque was in a flight, out of its log, one flight beside another.

Run it:  python python/dev/torquejumps.py <rpt> [<rpt> ...] [--type fza_ah64] [--list]

Two counts, both in the air with the rotor at speed and the collective not moving, so what moves the torque is the stick, the air and the
turning:

    jumps          the torque moves JUMP points or more inside half a second. How many a minute, the middle one, and the worst
    small inputs   stretches of about half a second with the stick moved 0.2 or less: how far the torque went, by what the aircraft was doing

A flight's numbers go with how hard it was flown. Two flights compare only as far as they were flown alike.

--type takes only the aircraft whose class has that in it; left out, the one with the most rows. --list prints every jump of the last
flight and what the pilot was doing. The torque is the gauge's, the engines' mean, in points. Nothing is written.
"""
import argparse
import collections
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flightlog as FL  # noqa: E402

JUMP = 8.0  # points
WINDOW = 0.5  # s
COLL_STILL = 0.02  # as much as the collective may move in a jump
SMALL_STICK, SMALL_COLL, SMALL_TRIM = 0.2, 0.015, 0.02  # as much as each may move in a small input
SMALL_ROWS, SMALL_SECS = 6, 0.8  # the log's rows in a stretch, and as long as they may take
AIRBORNE_FT, ROTOR_AT_SPEED = 3.0, 0.95
KINDS = (('level, 0.9 to 1.1 g, turning under 5 deg/s', lambda s: 0.9 < s['g'] < 1.1 and s['turning'] < 5.0),
         ('level, turning faster', lambda s: 0.9 < s['g'] < 1.1 and s['turning'] >= 5.0),
         ('1.3 g and over', lambda s: s['g'] >= 1.3),
         ('rolling over 15 deg/s', lambda s: s['roll'] > 15.0))


def num(row, key):
    return FL.num(row, key) or 0.0


def torque(row):
    engines = [v for v in (FL.num(row, 'tq1'), FL.num(row, 'tq2')) if v is not None]
    return 100.0 * sum(engines) / max(len(engines), 1)


def moved(rows, key):
    values = [num(r, key) for r in rows]
    return max(values) - min(values)


def most(rows, key):
    return max(abs(num(r, key)) for r in rows)


def flights(path, kind):
    """The log's tables, each its rows of the one aircraft with the rotor at speed, and the aircraft's class."""
    tables = [rows for _, rows in FL.tables(path) if rows]
    if not tables:
        raise SystemExit('%s has no flight log: was Enable Flight Log on?' % path)
    if kind is None:
        kind = collections.Counter(r['type'] for rows in tables for r in rows).most_common(1)[0][0]
    return [[r for r in rows if kind.lower() in r['type'].lower() and num(r, 'nr') > ROTOR_AT_SPEED] for rows in tables], kind


def jumps(rows):
    out, i = [], 0
    while i < len(rows):
        j = i
        while j + 1 < len(rows) and num(rows[j + 1], 't') - num(rows[i], 't') <= WINDOW:
            j += 1
        w = rows[i:j + 1]
        if j > i and num(rows[i], 'radAltFt') > AIRBORNE_FT and moved(w, 'coll') < COLL_STILL:
            tq = [torque(r) for r in w]
            if max(tq) - min(tq) >= JUMP:
                out.append(dict(t=num(rows[i], 't'), points=max(tq) - min(tq), kts=num(rows[i], 'kts'), cyc=moved(w, 'cyc'), left=moved(w, 'cycLR'),
                                pedal=moved(w, 'pedal'), pitch=most(w, 'pRateDps'), roll=most(w, 'rRateDps'), g=max(num(r, 'loadFactorG') for r in w)))
                i = j
                continue
        i += 1
    return out


def small_inputs(rows):
    out, i = [], 0
    while i + SMALL_ROWS <= len(rows):
        w = rows[i:i + SMALL_ROWS]
        stick = max(moved(w, 'cyc'), moved(w, 'cycLR'))
        if (num(w[-1], 't') - num(w[0], 't') < SMALL_SECS and num(w[0], 'radAltFt') > AIRBORNE_FT and moved(w, 'coll') < SMALL_COLL
                and stick <= SMALL_STICK and max(moved(w, 'ftPitch'), moved(w, 'ftRoll')) < SMALL_TRIM):
            tq = [torque(r) for r in w]
            pitch, roll = most(w, 'pRateDps'), most(w, 'rRateDps')
            out.append(dict(points=max(tq) - min(tq), g=sum(num(r, 'loadFactorG') for r in w) / len(w), turning=max(pitch, roll), roll=roll))
            i += SMALL_ROWS
            continue
        i += 1
    return out


def part(values, share):
    """The value that share of them are under."""
    return sorted(values)[min(len(values) - 1, int(len(values) * share))]


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('rpt', nargs='+')
    ap.add_argument('--type', help='only the aircraft whose class has this in it')
    ap.add_argument('--list', action='store_true', help='every jump of the last flight')
    a = ap.parse_args()
    found = []
    for path in a.rpt:
        tables, kind = flights(path, a.type)
        secs = sum(min(num(q, 't') - num(p, 't'), 0.2) for rows in tables for p, q in zip(rows, rows[1:]) if num(p, 'radAltFt') > AIRBORNE_FT)
        cores = ' and '.join(sorted({r.get('core', '') for rows in tables for r in rows} - {''}))
        found.append((os.path.basename(path), kind, secs, cores, [j for rows in tables for j in jumps(rows)], [s for rows in tables for s in small_inputs(rows)]))
    for name, kind, secs, cores, js, small in found:
        print('%s: %s, %.0f s in the air, Core %s' % (name, kind, secs, cores or 'not logged'))
        if secs <= 0.0:
            continue
        size = [j['points'] for j in js]
        print('   jumps of %.0f points or more in %.1f s: %d, %.1f a minute%s' % (JUMP, WINDOW, len(js), len(js) / secs * 60.0,
              '. Middle %.0f, 9 in 10 under %.0f, worst %.0f' % (part(size, 0.5), part(size, 0.9), max(size)) if size else ''))
        print('   small inputs, points the torque moved      stretches  middle  9 in 10 under  %.0f or more' % JUMP)
        for label, test in KINDS:
            of = [s['points'] for s in small if test(s)]
            if of:
                print('      %-42s %4d    %4.1f       %5.1f          %3d' % (label, len(of), part(of, 0.5), part(of, 0.9), sum(v >= JUMP for v in of)))
    if a.list:
        print('\nThe jumps in %s. Moved: the stick forward and aft, left and right, the pedal' % found[-1][0])
        for j in found[-1][4]:
            print('   t %6.1f  %3.0f points | %4.0f kt %.1f g | moved %.2f %.2f %.2f | pitch %3.0f roll %3.0f deg/s' % (
                j['t'], j['points'], j['kts'], j['g'], j['cyc'], j['left'], j['pedal'], j['pitch'], j['roll']))
