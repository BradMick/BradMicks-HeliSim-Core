"""Aerosurface generator - writes an aircraft's fuselage and wing config from its fm.p3d.

Run it:  python python/tools/fm_generateAeroSurfacePoints.py <fm.p3d> <bmkhs_config folder>
             [--turn] [--pitch DEG] [--roll DEG] [--yaw DEG]
             [--forward M] [--down M] [--right M] [--add]

An fm.p3d not built over the aircraft's model is placed onto it as it is read: --turn turns it
180 deg about vertical, --pitch / --roll / --yaw rotate it about its own origin (degrees, as
Core's rotation[] - fn_mathVectorRotate), then --forward / --down / --right shift it, metres.
The placement is recorded in the header of both files and as fmPlacement[] in helisim_fuselage.hpp,
where tools/fm_nudge.sqf reads it to rotate about the placed origin. --add adds the angles and
the shift to the recorded ones and keeps the turn - tools/fm_nudge.sqf prints that command.

Model every aerosurface as quads in the fm.p3d's first LOD (0.000), one named selection per
quad: the surface's name, optionally numbered - fuselageTop01, fuselageTop02, verticalFin.
A quad an export cut into triangles is put back together. A triangle by itself is taken as a quad
with one corner repeated.
Each quad's face points the way its force acts; flip the face to flip the force.
A selection of points, or of a line drawn as a face with no width - referenceDatum, a rotor pivot
or mast - is a reference, not an aerosurface, and is passed over.

    Fuselage:  fuselageFront  fuselageTop  fuselageSide
    Wings:     leftWing  rightWing  horizontalStabilizer  stabilator
               verticalFin  leftVerticalFin  rightVerticalFin

A stabilator moves on Core's schedule; a horizontalStabilizer is fixed. Any wing but the stabilator
can be split into surfaces of its own, each with its own airfoil and scale: put a word after the
name, verticalFinUpper and verticalFinLower, horizontalStabilizerLeft. The stabilator stays one
surface: Core schedules only the one named so.

The tool writes helisim_fuselage.hpp and helisim_wings.hpp. A file that is not there yet is written
in full, every value other than the geometry and facing at its default. In one that is, only the
panels, the facings and the placement are replaced, and a surface new to it is added at the
defaults. The .p3d is only read.
"""
import argparse
import math
import os
import re
import struct
import sys

FUSELAGE = ['fuselageFront', 'fuselageTop', 'fuselageSide']
WINGS    = ['leftWing', 'rightWing', 'horizontalStabilizer', 'stabilator',
            'verticalFin', 'leftVerticalFin', 'rightVerticalFin']
SPLIT    = [w for w in WINGS if w != 'stabilator']  #take a word after the name: verticalFinUpper

FUSELAGE_NUM_ELEMENTS   = 1
FUSELAGE_CHORD_LINE_POS = 0.50
WING_AIRFOIL            = 'NACA 4418'
STAB_AIRFOIL            = 'NACA 0012'
NUM_ELEMENTS            = 4
CHORD_LINE_POS          = 0.25

FRONT_DRAG_TABLE = [(0, 0.800), (2000, 1.080), (4000, 1.200), (6000, 2.080), (8000, 3.000)]

#Top and side, {angle deg, CL, CD over its 0 deg value} - Padfield, Helicopter Flight Dynamics, Table 4B.4.
FUSELAGE_COEF_TABLE = [
    (-180,  0.000, 0.020), (-160,  0.114, 0.046), (-120,  0.620, 1.063), ( -90,  0.000, 1.220),
    ( -60, -0.620, 1.063), ( -30, -0.344, 0.199), ( -20, -0.116, 0.040), (   0,  0.000, 0.000),
    (  20,  0.117, 0.037), (  30,  0.349, 0.191), (  60,  0.624, 1.061), (  90,  0.000, 1.220),
    ( 120, -0.620, 1.063), ( 160, -0.114, 0.046), ( 180,  0.000, 0.020)]

#Stabilator incidence, deg. Header row airspeed kt, then collective rows 0..1.
STAB_TABLE = [
    ['A/S',    30,     40,     50,   57.5,     60,     80,   82.5,    100,    115,    120,    140,    150,    160,    165,    180],
    [0.00, -25.00, -15.50,  -6.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00],
    [0.25, -25.00, -17.50, -10.00,  -6.00,  -5.70,  -3.30,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00],
    [0.50, -25.00, -18.30, -11.60, -10.61, -10.28,  -7.63,  -7.30,  -4.98,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00,  -3.00],
    [0.75, -25.00, -21.73, -16.95, -16.00, -15.68, -13.15, -12.83, -10.61,  -8.71,  -8.07,  -5.54,  -4.27,  -3.00,  -3.00,  -3.00],
    [1.00, -25.00, -26.50, -28.00, -23.00, -22.66, -19.97, -19.63, -17.27, -15.24, -14.57, -11.87, -10.52,  -9.17,  -8.50,  -8.50],
]

#{right, forward, up} axis and sign of each facing.
FACINGS  = {'right': (0, 1), 'left': (0, -1), 'forward': (1, 1), 'backward': (1, -1),
            'up': (2, 1), 'down': (2, -1)}
FUSELAGE_AXES = {'fuselageTop': ('up', 'down'), 'fuselageSide': ('left', 'right'),
                 'fuselageFront': ('forward', 'backward')}
OPPOSITE = {'right': 'left', 'left': 'right', 'forward': 'backward', 'backward': 'forward',
            'up': 'down', 'down': 'up'}

PLACEMENT    = '//Placement: turn %d pitch %.3f roll %.3f yaw %.3f forward %.3f down %.3f right %.3f'
#The angles are optional, so a file placed before they existed still adds.
PLACEMENT_RE = r'//Placement: turn (\d)(?: pitch (\S+) roll (\S+) yaw (\S+))? forward (\S+) down (\S+) right (\S+)'


class BuildError(Exception):
    pass


def asciiz(b, o):
    e = b.index(b'\0', o)
    return b[o:e].decode('latin-1'), e + 1


def read_lod0(path):
    """Points, faces and named selections of the MLOD's resolution 0 LOD."""
    b = open(path, 'rb').read()
    sig, _, nlods = struct.unpack_from('<4sII', b, 0)
    if sig != b'MLOD':
        raise BuildError('%s is not an unbinarized (MLOD) .p3d' % path)
    o = 12
    for _ in range(nlods):
        _, _, _, npts, nnrm, nfac, _ = struct.unpack_from('<4sIIIIII', b, o)
        o += 28
        pts = [struct.unpack_from('<fff', b, o + i * 16) for i in range(npts)]
        o += npts * 16 + nnrm * 12
        faces = []
        for _ in range(nfac):
            nv = struct.unpack_from('<I', b, o)[0]
            faces.append([struct.unpack_from('<I', b, o + 4 + k * 16)[0] for k in range(nv)])
            o += 72
            _, o = asciiz(b, o)
            _, o = asciiz(b, o)
        o += 4
        sels = []
        while True:
            o += 1
            name, o = asciiz(b, o)
            size = struct.unpack_from('<I', b, o)[0]
            data = b[o + 4:o + 4 + size]
            o += 4 + size
            if name == '#EndOfFile#':
                break
            if not name.startswith('#'):
                sels.append((name, data))
        res = struct.unpack_from('<f', b, o)[0]
        o += 4
        if res == 0.0:
            return pts, faces, sels
    raise BuildError('%s has no 0.000 LOD' % path)


def vector_rotate(v, p, r, y):
    """fn_mathVectorRotate - {right, forward, up}, degrees."""
    sp, sy, sr = (math.sin(math.radians(a)) for a in (p, y, r))
    cp, cy, cr = (math.cos(math.radians(a)) for a in (p, y, r))
    m = [[cr * cy + sr * sp * sy, -cr * sy + sr * sp * cy, sr * cp],
         [cp * sy, cp * cy, -sp],
         [-sr * cy + cr * sp * sy, sr * sy + cr * sp * cy, cr * cp]]
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def sub(a, b):   return [p - q for p, q in zip(a, b)]
def dot(a, b):   return sum(p * q for p, q in zip(a, b))
def cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def split_of(s, w):
    """True when s is wing w with a word after it."""
    return w in SPLIT and re.fullmatch(w + '[A-Za-z]+', s) is not None


def wing_of(s):
    """The WINGS name a surface is, or is split from."""
    return next((w for w in WINGS if s == w or split_of(s, w)), None)


def surface_of(name):
    """The aerosurface a selection belongs to, its number off, or None - a reference or a wrong name."""
    s = name.rstrip('0123456789')
    return s if s in FUSELAGE or wing_of(s) else None


def has_area(face):
    """False for a line drawn as a face."""
    for p, q in zip(face[1:], face[2:]):
        n = cross(sub(p, face[0]), sub(q, face[0]))
        if dot(n, n) > 1e-12:
            return True
    return False


def outline(faces):
    """The corners around faces that join edge to edge, in the faces' order. [] when they make no one outline."""
    edges = [(a, b) for f in faces for a, b in zip(f, f[1:] + f[:1])]
    #An edge two faces share runs both ways: it is inside.
    rim   = [(a, b) for a, b in edges if (b, a) not in edges]
    if not rim:
        return []
    after = dict(rim)
    loop  = [rim[0][0]]
    for _ in rim[1:]:
        loop.append(after.get(loop[-1]))
    #One loop: every corner once, and back to the first.
    return loop if len(after) == len(rim) and set(loop) == set(after) and after[loop[-1]] == loop[0] else []


def facing_of(quad):
    n = cross(sub(quad[1], quad[0]), sub(quad[2], quad[0]))
    k = max(range(3), key=lambda i: abs(n[i]))
    sign = 1 if n[k] > 0 else -1
    return next(w for w, (ax, sg) in FACINGS.items() if ax == k and sg == sign)


def ordered(quad, facing):
    """Clockwise seen from the facing side, leading edge (furthest forward) first."""
    ax, sg = FACINGS[facing]
    n = [0.0, 0.0, 0.0]
    n[ax] = float(sg)
    u = [0.0, 0.0, 0.0]
    u[(ax + 1) % 3] = 1.0
    v = cross(n, u)
    c = [sum(p[i] for p in quad) / 4 for i in range(3)]
    quad = sorted(quad, key=lambda p: -math.atan2(dot(sub(p, c), v), dot(sub(p, c), u)))
    def along_y(i):
        d = sub(quad[(i + 1) % 4], quad[i])
        length = math.sqrt(dot(d, d))
        return abs(d[1]) / length if length else 1.0  #a triangle's repeated corner is no edge
    #Spanwise pair: the two opposite edges running most across the airflow.
    pair = (0, 2) if along_y(0) + along_y(2) <= along_y(1) + along_y(3) else (1, 3)
    mid = lambda i: (round(quad[i][1] + quad[(i + 1) % 4][1], 6), round(quad[i][2] + quad[(i + 1) % 4][2], 6))
    first = max(pair, key=mid)
    return quad[first:] + quad[:first]


def build(path, turn=False, forward=0.0, down=0.0, right=0.0, pitch=0.0, roll=0.0, yaw=0.0):
    pts, faces, sels = read_lod0(path)
    #MLOD points are (right, up, forward). Into {right, forward, up}: turn 180 deg about vertical,
    #rotate about the fm.p3d's origin, then shift.
    sign = -1.0 if turn else 1.0
    pts  = [vector_rotate([sign * x, sign * z, y], pitch, roll, yaw) for x, y, z in pts]
    pts  = [(a + right, b + forward, c - down) for a, b, c in pts]
    npts = len(pts)
    surfaces = {}
    for name, data in sels:
        surface = surface_of(name)
        drawn   = [[pts[i] for i in faces[f]] for f, w in enumerate(data[npts:]) if w]
        solid   = [f for f in drawn if has_area(f)]
        #Points, or a line drawn as a face (a datum, a pivot, a mast) - a reference, not an aerosurface.
        if not drawn or not (solid or surface):
            continue
        if not surface:
            raise BuildError("you didn't name %s correctly - it must be one of: %s, optionally numbered, or one of %s with a word after it"
                             % (name, ', '.join(FUSELAGE + WINGS), ', '.join(SPLIT)))
        corners = outline(solid)
        if len(corners) not in (3, 4) or set(corners) != {pts[i] for i, w in enumerate(data[:npts]) if w}:
            raise BuildError('%s must be one 4-sided panel, or a triangle - whole, or cut into triangles that face the same way' % name)
        quad = [list(p) for p in corners]
        #A triangle is a quad with one corner repeated.
        if len(quad) == 3:
            quad.append(list(quad[2]))
        surfaces.setdefault(surface, []).append((name[len(surface):], name, quad))

    missing = [s for s in FUSELAGE if s not in surfaces]
    if missing:
        raise BuildError('the fuselage needs all three surfaces - %s missing' % ', '.join(missing))

    report = []
    built = {}
    for surface, quads in surfaces.items():
        quads.sort(key=lambda q: (q[0] != '', int(q[0] or 0)))
        votes = {}
        for _, name, quad in quads:
            votes.setdefault(facing_of(quad), []).append(name)
        ranked = sorted(votes.items(), key=lambda kv: -len(kv[1]))
        facing = ranked[0][0]
        if len(ranked) > 1 and len(ranked[1][1]) == len(ranked[0][1]):
            raise BuildError('quad facing mismatch, please ensure all quads are facing the same direction '
                             'on surface %s' % surface)
        for other, names in ranked[1:]:
            if other != OPPOSITE[facing]:
                raise BuildError('quad facing mismatch, please ensure all quads are facing the same direction '
                                 'on surface %s' % surface)
            report += ['%s was flipped to conform to its neighbours' % n for n in names]
        if surface in FUSELAGE_AXES and facing not in FUSELAGE_AXES[surface]:
            raise BuildError('%s faces %s - it must face %s' % (surface, facing, ' or '.join(FUSELAGE_AXES[surface])))
        built[surface] = (facing, [ordered(q, facing) for _, _, q in quads])
    return built, report


def wing_names(built):
    """The model's wings in WINGS' order, a split wing's surfaces together."""
    return [s for w in WINGS for s in built if s == w or split_of(s, w)]


def fmt_quad(quad):
    return '{' + ','.join('{%6.3f,%6.3f,%6.3f}' % tuple(0.0 + round(c, 3) for c in p) for p in quad) + '}'


def fmt_rows(rows, indent):
    return '\n'.join(indent + (' ' if i == 0 else ',') + r for i, r in enumerate(rows))


BANNER  = '/' * 93
WRITTEN = '//Written by fm_generateAeroSurfacePoints.py from fm.p3d - re-running replaces the panels, facings and placement only.'


def header(title, placement, fields):
    return [BANNER, ('// %s ' % title).ljust(93, '/'), BANNER, WRITTEN, placement, '//'] + fields + ['']


def fm_placement(values):
    return '    fmPlacement[]   = {%d, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f};' % values


def fuselage_class(i, s, facing, quads):
    out = ['        class FuselagePanel%02d {' % i,
           '            name   = "%s";' % s,
           '            facing = "%s";' % facing]
    if s == 'fuselageFront':
        out += ['            dragCoefTable[] = {',
                fmt_rows(['{%4d, %.3f}' % r for r in FRONT_DRAG_TABLE], '                '),
                '            };']
    else:
        out += ['            coefTable[] = {',
                fmt_rows(['{%4d, %6.3f, %5.3f}' % r for r in FUSELAGE_COEF_TABLE], '                '),
                '            };']
    return out + ['            panels[] = {',
                  fmt_rows([fmt_quad(q) for q in quads], '                '),
                  '            };',
                  '        };']


def wing_class(i, s, facing, quads):
    return ['        class Wing%02d {' % i,
            '            name           = "%s";' % s,
            '            facing         = "%s";' % facing,
            '            numElements    = %d;' % NUM_ELEMENTS,
            '            airfoil        = "%s";' % (STAB_AIRFOIL if wing_of(s) in ('stabilator', 'horizontalStabilizer') else WING_AIRFOIL),
            '            chordLinePos   = %.2f;' % CHORD_LINE_POS,
            '            panels[] = {',
            fmt_rows([fmt_quad(q) for q in quads], '                '),
            '            };',
            '        };']


def stab_table():
    return ['    heliSimStabTable[] = {',
            fmt_rows(['{' + ','.join('%6s' % ('"%s"' % v) if isinstance(v, str) else '%6.2f' % v for v in r) + '}'
                      for r in STAB_TABLE], '        '),
            '    };',
            '']


def fuselage_hpp(built, values, placement):
    out = header('Fuselage', placement, [
        '//  fmPlacement[]   - the placement above, {turn, pitch, roll, yaw, forward, down, right}.',
        '//  numElements     - strips each quad is cut into along its span.',
        '//  chordLinePos    - chord fraction from the leading edge the force acts at.',
        '//  name            - "fuselageTop", "fuselageSide" or "fuselageFront".',
        '//  facing          - the way the force acts.',
        '//  coefTable[]     - fuselageTop, fuselageSide: {angle deg, CL, CD}, Padfield Table 4B.4.',
        '//  dragCoefTable[] - fuselageFront only, {pressure altitude ft, CD}.',
        '//  panels[]        - quads, corners {right, forward, up} m.'])
    out += [fm_placement(values),
            '    numElements     = %d;' % FUSELAGE_NUM_ELEMENTS,
            '    chordLinePos    = %.2f;' % FUSELAGE_CHORD_LINE_POS,
            '']
    out += ['    class FuselagePanels {']
    for i, s in enumerate((s for s in FUSELAGE if s in built), 1):
        out += fuselage_class(i, s, *built[s])
    out += ['    };', '']
    return '\n'.join(out)


def wings_hpp(built, placement):
    out = header('Wings', placement, [
        '//  name             - "leftWing", "rightWing", "horizontalStabilizer", "stabilator",',
        '//                     "verticalFin", "leftVerticalFin" or "rightVerticalFin"; a split surface has a',
        '//                     word after the name, "verticalFinUpper". Never the stabilator.',
        '//  facing           - the way the lift acts.',
        '//  numElements      - strips each quad is cut into along its span.',
        '//  airfoil          - section name.',
        '//  chordLinePos     - chord fraction from the leading edge the force acts at.',
        '//  panels[]         - quads, corners {right, forward, up} m.',
        '//  heliSimStabTable - stabilator incidence deg; rows collective 0..1, columns airspeed kt.'])
    out += ['    class Wings {']
    for i, s in enumerate(wing_names(built), 1):
        out += wing_class(i, s, *built[s])
    out += ['    };', '']
    if 'stabilator' in built:
        out += stab_table()
    return '\n'.join(out)


# ---------------------------------------------------------------------------------------------
# A file that is already there: only the geometry is replaced
# ---------------------------------------------------------------------------------------------

def close_of(text, i):
    """Where the } closing the { before i is, comments passed over."""
    depth = 1
    while i < len(text):
        if text.startswith('//', i):
            i = text.find('\n', i)
            if i < 0:
                break
        elif text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if not depth:
                return i
        i += 1
    raise BuildError('a { is never closed')


def with_quads(text, surface, facing, quads):
    """text with the panels and facing of the class named surface replaced."""
    name   = re.search(r'^[ \t]*name\s*=\s*"%s"\s*;' % re.escape(surface), text, re.M)
    starts = [m.start() for m in re.finditer(r'^[ \t]*class\s+\w+', text, re.M)]
    start  = max(i for i in starts if i < name.start())
    end    = min([i for i in starts if i > name.start()], default=len(text))
    block, faced = re.subn(r'^([ \t]*facing\s*=\s*")[^"]*', lambda m: m.group(1) + facing, text[start:end], count=1, flags=re.M)
    panels = re.search(r'^([ \t]*)panels\[\]\s*=\s*\{', block, re.M)
    if not faced or not panels:
        raise BuildError('the class named %s has no facing or no panels[]' % surface)
    pad  = panels.group(1)
    rows = fmt_rows([fmt_quad(q) for q in quads], pad + '    ')
    return text[:start] + block[:panels.end()] + '\n' + rows + '\n' + pad + block[close_of(block, panels.end()):] + text[end:]


def updated(text, built, names, group, make_class, placement):
    """text, a file already there, with the model's panels, facings and placement. Every other value stays."""
    have = re.findall(r'^[ \t]*name\s*=\s*"([^"]*)"\s*;', text, re.M)
    gone = [s for s in have if s not in built]
    if gone:
        raise BuildError('the config has a surface fm.p3d does not: %s - model it, or take its class out of the file' % ', '.join(gone))
    text = re.sub(r'^//Written by fm_generateAeroSurfacePoints\.py.*$', WRITTEN, text, flags=re.M)
    text, placed = re.subn(r'^//Placement:.*$', placement, text, flags=re.M)
    if not placed:
        text = placement + '\n' + text
    for s in (s for s in names if s in built):
        if s in have:
            text = with_quads(text, s, *built[s])
            continue
        opened = re.search(r'^[ \t]*class\s+%s\s*\{' % group, text, re.M)
        if not opened:
            raise BuildError('the config has no class %s' % group)
        end   = close_of(text, opened.end())
        last  = max([int(n) for n in re.findall(r'^[ \t]*class\s+(?:Wing|FuselagePanel)(\d+)', text, re.M)], default=0)
        at    = text.rfind('\n', 0, end) + 1
        text  = text[:at] + '\n'.join(make_class(last + 1, s, *built[s])) + '\n' + text[at:]
    return text


def updated_fuselage(text, built, values, placement):
    text = updated(text, built, FUSELAGE, 'FuselagePanels', fuselage_class, placement)
    text, n = re.subn(r'^[ \t]*fmPlacement\[\]\s*=\s*\{[^}]*\};', fm_placement(values), text, flags=re.M)
    if not n:
        at   = re.search(r'^[ \t]*class\s+FuselagePanels', text, re.M).start()
        text = text[:at] + fm_placement(values) + '\n' + text[at:]
    return text


def updated_wings(text, built, placement):
    text = updated(text, built, wing_names(built), 'Wings', wing_class, placement)
    if 'stabilator' in built and not re.search(r'^[ \t]*heliSimStabTable\[\]', text, re.M):
        text = text.rstrip('\n') + '\n\n' + '\n'.join(stab_table())
    return text


def read_config(path):
    """(text, its line ending), or (None, LF) when it is not there. Bytes that are not UTF-8 are kept."""
    if not os.path.isfile(path):
        return None, '\n'
    with open(path, encoding='utf-8', errors='surrogateescape', newline='') as f:
        text = f.read()
    return text.replace('\r\n', '\n'), '\r\n' if '\r\n' in text else '\n'


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    args.add_argument('p3d')
    args.add_argument('config')
    args.add_argument('--turn', action='store_true')
    args.add_argument('--pitch', type=float, default=0.0)
    args.add_argument('--roll', type=float, default=0.0)
    args.add_argument('--yaw', type=float, default=0.0)
    args.add_argument('--forward', type=float, default=0.0)
    args.add_argument('--down', type=float, default=0.0)
    args.add_argument('--right', type=float, default=0.0)
    args.add_argument('--add', action='store_true')
    args = args.parse_args()

    if args.add:
        fuselage = os.path.join(args.config, 'helisim_fuselage.hpp')
        m = re.search(PLACEMENT_RE, open(fuselage).read()) if os.path.isfile(fuselage) else None
        if not m:
            print('Nothing written: %s has no recorded placement to add to' % fuselage)
            sys.exit(1)
        args.turn     = args.turn or m.group(1) == '1'
        args.pitch   += float(m.group(2) or 0.0)
        args.roll    += float(m.group(3) or 0.0)
        args.yaw     += float(m.group(4) or 0.0)
        args.forward += float(m.group(5))
        args.down    += float(m.group(6))
        args.right   += float(m.group(7))

    values    = (args.turn, args.pitch, args.roll, args.yaw, args.forward, args.down, args.right)
    placement = PLACEMENT % values
    files     = []
    try:
        built, report = build(args.p3d, args.turn, args.forward, args.down, args.right,
                              args.pitch, args.roll, args.yaw)
        for name, new, update in (
                ('helisim_fuselage.hpp', lambda: fuselage_hpp(built, values, placement), lambda t: updated_fuselage(t, built, values, placement)),
                ('helisim_wings.hpp',    lambda: wings_hpp(built, placement),            lambda t: updated_wings(t, built, placement))):
            path     = os.path.join(args.config, name)
            old, eol = read_config(path)
            files.append((path, old is None, eol, new() if old is None else update(old)))
    except BuildError as e:
        print('Nothing written: %s' % e)
        sys.exit(1)
    for line in report:
        print(line)
    for s in FUSELAGE + wing_names(built):
        print('  %-22s %-8s %d quad%s' % (s, built[s][0], len(built[s][1]), '' if len(built[s][1]) == 1 else 's'))
    print('  ' + placement[2:] + '\n')
    for path, isNew, _, _ in files:
        print('  %-22s %s' % (os.path.basename(path), 'new: every value at its default' if isNew else
                              'panels, facings and placement replaced, everything else kept'))
    if input('\nContinue? (y/n) ').strip().strip('﻿').lower() != 'y':
        print('Nothing written.')
        sys.exit(0)
    for path, _, eol, text in files:
        with open(path, 'w', encoding='utf-8', errors='surrogateescape', newline=eol) as f:
            f.write(text)
        print('wrote %s' % path)
