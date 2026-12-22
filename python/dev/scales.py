"""The settings with no airspeed in them (docs/TUNING_LOOP_PLAN.md, section 3), each one number for every speed:

    top CL, top CD, top CM        a column of fuselageTop's coefTable[], scaled as a whole
    side CL, side CD, side CM     the same on fuselageSide's
    wings lift                    the CL of the wings' airfoil section, the rows between its +-90 anchors scaled
    stabilator lift, fin lift     the same on the stabilator's and the fin's

The groups come from how each surface faces (surfaces()): horizontal and named for a wing, the wings; any other
horizontal one, the stabilator; vertical, the fin. A group's surfaces must name one section.

A scale is a factor on the pack as it is now: 1 changes nothing. tried() puts scales on the rig's airframe and takes them
off after; write() writes one into the pack, every change logged. A surface whose section is not its own (another surface
or a rotor names it too, or its name does not end in the surface's label) first gets a copy of it, the next AirfoilNN with
numAirfoils raised and the surfaces pointed at it (AIRCRAFT_GUIDE.md, "A section of your own"). The +-90, +-135 and +-180
rows, the drag, the geometry and dynPressureRatio are never touched.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/scales.py
         every setting, where it lives in the pack and its values. Writes nothing.
"""
import contextlib
import functools
import glob
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import hpp as H  # noqa: E402

FUSELAGE_FILE = 'helisim_fuselage.hpp'
AIRFOIL_FILE = 'helisim_airfoils.hpp'
WINGS_FILE = 'helisim_wings.hpp'
ANCHOR = 90.0  # deg: a section's rows at or past it are its anchors

COLUMNS = {'CL': 1, 'CD': 2, 'CM': 3}
SETS = {'top': 'fuselageTop', 'side': 'fuselageSide'}
LABEL = {'wings': 'Wing', 'stabilator': 'Stabilator', 'fin': 'Vertical Fin'}
SETTINGS = ['top CL', 'top CD', 'top CM', 'side CL', 'side CD', 'side CM', 'wings lift', 'stabilator lift', 'fin lift']


def _path(f):
    return os.path.join(E.AH64_CONFIG, f)


@functools.lru_cache(maxsize=None)
def surfaces(group):
    """The pack's surfaces in a group, by how each faces: a horizontal one named for a wing is in the wings, any other
    horizontal one in the stabilator, a vertical one in the fin. A group may have none."""
    out = []
    for w in E.parse_hpp(_path(WINGS_FILE))['Wings'].values():
        facing, name = w['facing'].lower(), w.get('name', '')
        if facing in ('up', 'down'):
            g = 'wings' if 'wing' in name.lower() else 'stabilator'
        elif facing in ('left', 'right'):
            g = 'fin'
        else:
            continue
        if g == group:
            out.append(name)
    return tuple(out)


def _split(name):
    """('fuselage', set name, column) or ('airfoil', group, None)."""
    if name not in SETTINGS:
        raise ValueError('%s is not a setting: %s' % (name, ', '.join(SETTINGS)))
    part, what = name.split()
    return ('fuselage', SETS[part], COLUMNS[what]) if part in SETS else ('airfoil', part, None)


def scale_column(rows, j, s):
    """rows with column j times s. A row without column j (no CM: Core takes it as 0) is as it was."""
    return [r[:j] + [r[j] * s] + r[j + 1:] if len(r) > j else list(r) for r in rows]


def scale_lift(rows, s):
    """A section's rows with CL times s between its anchors."""
    return [[r[0], r[1] * s] + r[2:] if abs(r[0]) < ANCHOR else list(r) for r in rows]


# ---------------------------------------------------------------------------------------------
# On the rig
# ---------------------------------------------------------------------------------------------

def apply(af, scales):
    """scales ({setting: factor}) put on the rig's airframe. Returns what to put back for restore()."""
    keep = []
    for name, s in scales.items():
        kind, what, j = _split(name)
        if kind == 'fuselage':
            f = af.fus[what]
            keep.append((f, 'coefTable', f['coefTable']))
            f['coefTable'] = scale_column(f['coefTable'], j, s)
        else:
            for w in af.wings:
                if w['name'] in surfaces(what):
                    keep.append((w, 'airfoilTable', w['airfoilTable']))
                    w['airfoilTable'] = scale_lift(w['airfoilTable'], s)
    return keep


def restore(keep):
    for d, k, v in reversed(keep):
        d[k] = v


@contextlib.contextmanager
def tried(af, scales):
    """The rig's airframe with scales on it while inside."""
    keep = apply(af, scales)
    try:
        yield af
    finally:
        restore(keep)


# ---------------------------------------------------------------------------------------------
# In the pack
# ---------------------------------------------------------------------------------------------

def _cells(raw, new, keep):
    """Rows to write: a cell scaled (keep True) is its new number, every other one as the file has it."""
    return [[v if k else r for r, v, k in zip(a, b, c)] for a, b, c in zip(raw, new, keep)]


def section_of(group):
    """The airfoil section the group's surfaces name; they must name one."""
    if not surfaces(group):
        raise H.TableError('this aircraft has no %s' % group)
    text = H.read_text(_path(WINGS_FILE))
    names = {H.get_field(text, 'airfoil', ('name', w)) for w in surfaces(group)}
    if len(names) != 1:
        raise H.TableError('the %s name %d sections, %s: they must share one' % (group, len(names), ', '.join(sorted(names))))
    return names.pop()


def users(section):
    """How many times the pack names section outside its airfoil file: surfaces and rotors."""
    n = 0
    for p in glob.glob(_path('*.hpp')):
        if os.path.basename(p) != AIRFOIL_FILE:
            code = re.sub(r'//[^\n]*', '', H.read_text(p))
            n += code.count('"%s"' % section)
    return n


def own(group, section):
    """True when the section is the group's alone, and named for it."""
    return section.endswith(LABEL[group]) and users(section) == len(surfaces(group))


def _class_of(text, section):
    """(start of its class line, past its };, class name) of the section's AirfoilNN."""
    start, end = H.class_span(text, 'name', section)
    head = list(re.finditer(r'^[ \t]*class\s+(\w+)\s*\{', text[:start], re.M))[-1]
    semi = re.compile(r'\s*;').match(text, end + 1)
    return head.start(), semi.end() if semi else end + 1, head.group(1)


def make_own(group, log):
    """The group's section copied to the next AirfoilNN, named for the group, numAirfoils raised and the group's
    surfaces pointed at it, every write logged. Returns the new name."""
    src = section_of(group)
    name = '%s %s' % (src, LABEL[group])
    path = _path(AIRFOIL_FILE)
    text = H.read_text(path)
    if re.search(r'^[ \t]*name\s*=\s*"%s"\s*;' % re.escape(name), text, re.M):
        raise H.TableError('%s already has a section "%s", and the %s do not name it alone' % (AIRFOIL_FILE, name, group))
    n = int(H.get_field(text, 'numAirfoils')) + 1
    a, b, cls = _class_of(text, src)
    body = text[a:b]
    indent = re.match(r'[ \t]*', body).group(0)
    body = re.sub(r'class\s+%s\b' % cls, 'class Airfoil%02d' % n, body, 1)
    body = re.sub(r'(name\s*=\s*)"%s"' % re.escape(src), r'\1"%s"' % name, body, 1)
    body = re.sub(r'\{\n', '{\n%s    //%s, its lift between the +-90 rows the tuning loop\'s (scales.py, %s); every write in its log\n'
                  % (indent, src, time.strftime('%Y-%m-%d')), body, 1)
    last = _class_of(text, _last_section(text))[1]
    text = H.set_field(text[:last] + '\n' + body + text[last:], 'numAirfoils', n)
    H.write_text(path, text)
    H._log(log, path, None, 'class Airfoil%02d added', ['name "%s", copied from "%s"' % (name, src), 'numAirfoils %d -> %d' % (n - 1, n)])
    for w in surfaces(group):
        H.write_field(_path(WINGS_FILE), 'airfoil', name, log, ('name', w))
    return name


def _last_section(text):
    """The name of the last AirfoilNN in the file."""
    names = re.findall(r'^[ \t]*name\s*=\s*"([^"]*)"\s*;', re.sub(r'//[^\n]*', '', text), re.M)
    return names[-1]


def write(name, s, log):
    """One setting written into the pack at s times what it is, logged. Cells changed."""
    kind, what, j = _split(name)
    if kind == 'fuselage':
        path, where = _path(FUSELAGE_FILE), ('name', what)
        text = H.read_text(path)
        raw, rows = H.get_table(text, 'coefTable', where, raw=True), H.get_table(text, 'coefTable', where)
        new = scale_column(rows, j, s)
        keep = [[k == j for k in range(len(r))] for r in rows]
        return H.write_table(path, 'coefTable', _cells(raw, new, keep), log, ('%.4f',), where=where)
    section = section_of(what)
    if not own(what, section):
        section = make_own(what, log)
    path, where = _path(AIRFOIL_FILE), ('name', section)
    text = H.read_text(path)
    raw, rows = H.get_table(text, 'table', where, raw=True), H.get_table(text, 'table', where)
    new = scale_lift(rows, s)
    keep = [[k == 1 and abs(r[0]) < ANCHOR for k in range(len(r))] for r in rows]
    return H.write_table(path, 'table', _cells(raw, new, keep), log, ('%.5f',), where=where)


# ---------------------------------------------------------------------------------------------

def main():
    fus = H.read_text(_path(FUSELAGE_FILE))
    air = H.read_text(_path(AIRFOIL_FILE))
    for name in SETTINGS:
        kind, what, j = _split(name)
        if kind == 'fuselage':
            rows = H.get_table(fus, 'coefTable', ('name', what))
            print('%-16s %s coefTable[] column %d: %s' % (name, what, j, ' '.join('%g' % r[j] if len(r) > j else '-' for r in rows)))
        else:
            if not surfaces(what):
                print('%-16s this aircraft has no %s' % (name, what))
                continue
            section = section_of(what)
            rows = H.get_table(air, 'table', ('name', section))
            print('%-16s "%s"%s, CL between the anchors: %s' % (
                name, section, '' if own(what, section) else ' (not the %s own: a write copies it first)' % (what + ("'" if what.endswith('s') else "'s")),
                ' '.join('%g' % r[1] for r in rows if abs(r[0]) < ANCHOR)))


if __name__ == '__main__':
    main()
