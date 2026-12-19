"""A pack's config files (.hpp): read, and their tables written in the one layout every tool uses.

    name[] =
    {
     {row}
    ,{row}
    };

The braces line up: the first row is set in one space, every other opens on its comma. The columns
are right-aligned to their widest cell. A table is an array of rows; an array of plain values
(pivot[] = {0, 2.06, 0}) is not one and is left as it is.

set_table() writes one table in place: only that table changes, everything else in the file stays.
write_table() does it to a pack's file and logs every cell that changed, old and new: the fitting tools write
through it. set_field() and write_field() do the same for one value (airfoil = "NACA 4418";).
Full-line comments above a table's first row stay above it, and a comment at the end of a row stays
with that row. A comment line between rows has no row to go with, so such a table is refused.

Run it:  python python/dev/hpp.py <bmkhs_config folder or .hpp file>...
         every table in the files rewritten in the layout, nothing else changed. Each file is read
         back after and must give the same values to the last digit, or it is not written.

Importing it reads nothing: the tools in python/tools use it without a pack set.
"""
import copy
import os
import re
import sys
import time

# ---------------------------------------------------------------------------------------------
# Reading
# ---------------------------------------------------------------------------------------------

_TOK = re.compile(r'"[^"]*"|-?\d+\.\d*|-?\d*\.\d+|-?\d+|[A-Za-z_][A-Za-z0-9_]*|[{}\[\]=;:,]')


def _parse_value(toks, i):
    t = toks[i]
    if t == '{':
        arr = []
        i += 1
        while toks[i] != '}':
            v, i = _parse_value(toks, i)
            arr.append(v)
            if toks[i] == ',':
                i += 1
        return arr, i + 1
    if t.startswith('"'):
        return t[1:-1], i + 1
    try:
        return float(t), i + 1
    except ValueError:
        return t, i + 1


def _parse_body(toks, i, scope):
    while i < len(toks) and toks[i] != '}':
        if toks[i] == 'class':
            name, i = toks[i + 1], i + 2
            parent = None
            if toks[i] == ':':
                parent, i = toks[i + 1], i + 2
            body = copy.deepcopy(scope[parent]) if parent else {}
            i = _parse_body(toks, i + 1, body) + 1
            if i < len(toks) and toks[i] == ';':
                i += 1
            scope[name] = body
        else:
            key, i = toks[i], i + 1
            if toks[i] == '[':
                i += 2
            i += 1
            val, i = _parse_value(toks, i)
            if i < len(toks) and toks[i] == ';':
                i += 1
            scope[key] = val
    return i


def parse_text(text):
    scope = {}
    _parse_body(_TOK.findall(re.sub(r'//[^\n]*', '', text)), 0, scope)
    return scope


def parse_hpp(path):
    return parse_text(open(path, encoding='utf-8', errors='ignore').read())


def read_text(path):
    """The file's text with LF line ends, or None when it is not there. Bytes that are not UTF-8 are kept."""
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8', errors='surrogateescape', newline='') as f:
        return f.read().replace('\r\n', '\n')


def write_text(path, text):
    """Always LF, whatever the file had: Core and the packs store LF, and a pack's hook refuses CRLF."""
    with open(path, 'w', encoding='utf-8', errors='surrogateescape', newline='\n') as f:
        f.write(text)


# ---------------------------------------------------------------------------------------------
# The layout
# ---------------------------------------------------------------------------------------------

class TableError(Exception):
    pass


class Raw(str):
    """A cell written exactly as given - a number as the file already had it."""


def _cell(v, fmt):
    if isinstance(v, Raw):
        return str(v)
    if isinstance(v, str):
        return '"%s"' % v
    if isinstance(v, (list, tuple)):
        return '{' + ','.join(_cell(x, fmt) for x in v) + '}'
    return fmt % v


def table(rows, indent, fmts=('%g',), head='%g', legend=(), notes=()):
    """The lines of a table from its { to its };, at indent. fmts: a number format per column, the last
    one for every column past it. A row that starts with a string is a header: its numbers take head.
    legend: comment lines put above the first row. notes: a comment for the end of each row, or None."""
    cells = []
    for r in rows:
        isHead = bool(r) and isinstance(r[0], str) and not isinstance(r[0], Raw)
        cells.append([_cell(v, head if isHead else fmts[min(j, len(fmts) - 1)]) for j, v in enumerate(r)])
    width = [max(len(c[j]) for c in cells if j < len(c)) for j in range(max(len(c) for c in cells))]
    lines = [(' ' if i == 0 else ',') + '{' + ', '.join(s.rjust(width[j]) for j, s in enumerate(c)) + '}'
             for i, c in enumerate(cells)]
    longest = max(len(s) for s in lines)
    notes = list(notes) + [None] * (len(lines) - len(notes))
    out = [indent + '{'] + [indent + ' ' + s.strip() for s in legend]
    out += [indent + (s.ljust(longest) + '  ' + n if n else s) for s, n in zip(lines, notes)]
    return out + [indent + '};']


PASTE_INDENT = ' ' * 12  # a table in a class in a class: a rotor's, a fuselage set's, a section's


def paste(key, rows, fmts=('%g',), head='%g', indent=PASTE_INDENT):
    """key[] = and its table, as a tool prints it to paste."""
    return '\n'.join([indent + key + '[] ='] + table(rows, indent, fmts, head))


# ---------------------------------------------------------------------------------------------
# Writing in place
# ---------------------------------------------------------------------------------------------

def _skip(text, i):
    """Past a comment or a string starting at i, else i."""
    if text.startswith('//', i):
        j = text.find('\n', i)
        return len(text) if j < 0 else j
    if text[i] == '"':
        return text.index('"', i + 1) + 1
    return i


def close_of(text, i):
    """Where the } closing the { before i is, comments and strings passed over."""
    depth = 1
    while i < len(text):
        j = _skip(text, i)
        if j != i:
            i = j
            continue
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if not depth:
                return i
        i += 1
    raise TableError('a { is never closed')


def _depth(text, start, end):
    depth, i = 0, start
    while i < end:
        j = _skip(text, i)
        if j != i:
            i = j
            continue
        depth += {'{': 1, '}': -1}.get(text[i], 0)
        i += 1
    return depth


def _code(text, i):
    """True when i is not inside a comment."""
    line = text[text.rfind('\n', 0, i) + 1:i]
    return '//' not in line


def class_span(text, field, value):
    """(start, end) of the body of the innermost class holding field = "value";, the only one there is."""
    hits = [m for m in re.finditer(r'^[ \t]*%s\s*=\s*"%s"\s*;' % (re.escape(field), re.escape(value)), text, re.M)
            if _code(text, m.start())]
    if len(hits) != 1:
        raise TableError('%d classes have %s = "%s" - it must be one' % (len(hits), field, value))
    at, span = hits[0].start(), None
    for c in re.finditer(r'\bclass\s+\w+(?:\s*:\s*\w+)?\s*\{', text):
        if c.end() > at:
            break
        if _code(text, c.start()):
            end = close_of(text, c.end())
            if end > at:
                span = (c.end(), end)
    if not span:
        raise TableError('%s = "%s" is in no class' % (field, value))
    return span


def _value_span(text, after):
    """(the table's {, its }, past its ;) for a value starting after the =, or None when it is not braced."""
    i = after
    while i < len(text):
        if text[i] in ' \t\n':
            i += 1
        elif text.startswith('//', i):
            i = _skip(text, i)
        else:
            break
    if i >= len(text) or text[i] != '{':
        return None
    close = close_of(text, i + 1)
    semi = re.compile(r'\s*;').match(text, close + 1)
    return i, close, semi.end() if semi else close + 1


def _inside(text, opened, close):
    """(the full-line comments above the first row, each row's comment at its end or None, the comments
    anywhere else) inside a table."""
    legend, notes, other, depth = [], [], [], 0
    for line in text[opened + 1:close].split('\n'):
        code, cut, note = line.partition('//')
        for ch in code:
            if ch == '{':
                if depth == 0:
                    notes.append(None)
                depth += 1
            elif ch == '}':
                depth -= 1
        if not cut:
            continue
        if not code.strip():
            (other if notes else legend).append(line.strip())
        elif notes:
            notes[-1] = '//' + note.rstrip()
        else:
            other.append(line.strip())
    return legend, notes, other


def _write(text, m, span, key, lines):
    """text with the table at span (from _value_span) replaced by key[] = and lines, at m's indent."""
    opened, close, end = span
    return text[:m.start()] + m.group(1) + key + '[] =\n' + '\n'.join(lines) + text[end:]


def _find(text, key, where):
    """(the match of key[] =, its value's span) in the class where names, at that class's own level."""
    start, end = class_span(text, *where) if where else (0, len(text))
    for m in re.finditer(r'^([ \t]*)%s\[\]\s*=' % re.escape(key), text[start:end], re.M):
        at = start + m.start()
        if _depth(text, start, at) != 0:
            continue
        m = re.compile(r'([ \t]*)%s\[\]\s*=' % re.escape(key)).match(text, at)
        span = _value_span(text, m.end())
        if not span:
            raise TableError('%s[] is not a braced table' % key)
        return m, span
    raise TableError('no %s[]%s' % (key, ' in the class with %s = "%s"' % where if where else ''))


def get_table(text, key, where=None, raw=False):
    """key[]'s value as read, in the class where names. raw: every cell a Raw, as written."""
    _, span = _find(text, key, where)
    return (_raw_value if raw else _parse_value)(_TOK.findall(re.sub(r'//[^\n]*', '', text[span[0]:span[1] + 1])), 0)[0]


def _field(text, field, where):
    """The match of field = value; in the class where names, at that class's own level; group 2 is the value."""
    start, end = class_span(text, *where) if where else (0, len(text))
    for m in re.compile(r'^[ \t]*%s\s*=\s*("[^"]*"|[^;\n]*?)\s*;' % re.escape(field), re.M).finditer(text, start, end):
        if _depth(text, start, m.start()) == 0 and _code(text, m.start()):
            return m
    raise TableError('no %s%s' % (field, ' in the class with %s = "%s"' % where if where else ''))


def get_field(text, field, where=None):
    """field's value as read, in the class where names."""
    return _parse_value(_TOK.findall(_field(text, field, where).group(1)), 0)[0]


def set_field(text, field, value, where=None):
    """text with field's value replaced: a string quoted, a number as %g, a Raw as given."""
    m = _field(text, field, where)
    return text[:m.start(1)] + _cell(value, '%g') + text[m.end(1):]


def _log(log, path, where, what, lines):
    """One write in the log: when, file, class, what was written, then a line for each change."""
    stamp = time.strftime('%Y-%m-%d %H:%M:%S')
    with open(log, 'a', encoding='utf-8', newline='\n') as f:
        f.write('%s  %s  %s  %s\n' % (stamp, os.path.basename(path), '%s=%s' % where if where else '-', what))
        for s in lines:
            f.write('    %s\n' % s)


def write_field(path, field, value, log, where=None):
    """field written into the pack's file at path, LF, old and new logged. Returns 1 when it changed, else 0."""
    text = read_text(path)
    if text is None:
        raise TableError('%s is not there' % path)
    old = get_field(text, field, where)
    text = set_field(text, field, value, where)
    new = get_field(text, field, where)
    write_text(path, text)
    _log(log, path, where, field, ['%s -> %s' % (old, new)] if old != new else ['unchanged'])
    return int(old != new)


def set_table(text, key, rows, fmts=('%g',), head='%g', where=None):
    """text with key[]'s value replaced by rows in the layout. where: (field, value) naming the class that
    holds it (('type', 'main'), ('name', 'fuselageTop')); None for the file's top level."""
    m, span = _find(text, key, where)
    legend, notes, other = _inside(text, span[0], span[1])
    if other:
        raise TableError('%s[] holds comments between its rows a rewrite would lose: %s' % (key, ' | '.join(other)))
    if any(notes) and len(notes) != len(rows):
        raise TableError('%s[] has a comment on its rows and %d of them, the new one %d: the comments would not '
                         'fit' % (key, len(notes), len(rows)))
    return _write(text, m, span, key, table(rows, m.group(1), fmts, head, legend, notes if any(notes) else ()))


def _cells(rows):
    """{(row key, column key): value}: a row by its first cell, a column by its header cell where the table has a
    header row (first cell a string), else by its place. The header row itself is keyed by place."""
    head = rows[0] if rows and isinstance(rows[0], list) and rows[0] and isinstance(rows[0][0], str) else None
    out = {}
    for i, r in enumerate(rows):
        if not isinstance(r, list) or not r:
            out[(i, 0)] = r
            continue
        key = r[0] if r is not head else head[0]
        for j, v in enumerate(r[1:], 1):
            out[(key, j if r is head or not head or j >= len(head) else head[j])] = v
    return out


def _changes(old, new):
    """[(row, column, old, new)] for every cell that differs, rows matched by their first cell and columns by the
    header's, so a row or column added or taken away is that and nothing else. None is a cell that is not there."""
    a, b = _cells(old), _cells(new)
    label = lambda k: '%g' % k if isinstance(k, float) else k
    keys = list(b) + [k for k in a if k not in b]
    return [(label(r), label(c), a.get((r, c)), b.get((r, c))) for r, c in keys if a.get((r, c)) != b.get((r, c))]


def write_table(path, key, rows, log, fmts=('%g',), head='%g', where=None):
    """key[] written into the pack's file at path, LF, and every cell that changed appended to the log file: when,
    file, class, table, row, column, old and new as written. Returns how many cells changed."""
    text = read_text(path)
    if text is None:
        raise TableError('%s is not there' % path)
    old = get_table(text, key, where)
    text = set_table(text, key, rows, fmts, head, where)
    changed = _changes(old, get_table(text, key, where))
    write_text(path, text)
    cell = lambda v: 'none' if v is None else '%g' % v if isinstance(v, float) else v
    _log(log, path, where, '%s[]  %d cell%s changed' % (key, len(changed), '' if len(changed) == 1 else 's'),
         ['row %s, column %s: %s -> %s' % (row, col, cell(u), cell(v)) for row, col, u, v in changed])
    return len(changed)


# ---------------------------------------------------------------------------------------------
# Reformatting a file: every table in the layout, values untouched
# ---------------------------------------------------------------------------------------------

def _raw_value(toks, i):
    if toks[i] == '{':
        arr, i = [], i + 1
        while toks[i] != '}':
            v, i = _raw_value(toks, i)
            arr.append(v)
            if toks[i] == ',':
                i += 1
        return arr, i + 1
    return Raw(toks[i]), i + 1


def reformat(text):
    """(text with every table in the layout, [(key, why it was left)])."""
    left = []
    keys = [m for m in re.finditer(r'^([ \t]*)(\w+)\[\]\s*=', text, re.M)]
    for m in reversed(keys):
        span = _value_span(text, m.end())
        if not span:
            continue
        opened, close, _ = span
        rows, _ = _raw_value(_TOK.findall(re.sub(r'//[^\n]*', '', text[opened:close + 1])), 0)
        if not rows or not all(isinstance(r, list) for r in rows):
            continue
        legend, notes, other = _inside(text, opened, close)
        if other:
            left.append((m.group(2), 'comments between its rows a rewrite would lose: ' + ' | '.join(other)))
            continue
        text = _write(text, m, span, m.group(2), table(rows, m.group(1), legend=legend, notes=notes))
    return text, left


if __name__ == '__main__':
    paths = []
    for p in sys.argv[1:]:
        paths += sorted(os.path.join(p, f) for f in os.listdir(p) if f.endswith('.hpp')) if os.path.isdir(p) else [p]
    if not paths:
        raise SystemExit(__doc__)
    for path in paths:
        text = read_text(path)
        new, left = reformat(text)
        for key, why in left:
            print('  %s: %s[] left as it is - %s' % (os.path.basename(path), key, why))
        if new == text:
            print('%s: nothing to change' % os.path.basename(path))
            continue
        if parse_text(new) != parse_text(text):
            print('%s: NOT WRITTEN - the rewrite reads back different values' % os.path.basename(path))
            continue
        write_text(path, new)
        print('%s: rewritten, every value read back the same' % os.path.basename(path))
