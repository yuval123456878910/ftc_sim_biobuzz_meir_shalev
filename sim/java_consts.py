"""The constants in the team's Java code (`static final double TURN_KP = 1.5;` ...), so the simulator can try
other values WITHOUT touching the team's files.

    consts = scan(folder)                      # every numeric / boolean static final constant, by file
    set_override(c, 2.0); save_overrides()    # remembered in tuning/java_constants.json
    files = tuned_sources(folder, files)      # what javac compiles: changed files are copies in .java_tuned/

Java copies a `static final` number into every class that uses it when it compiles, so a changed value needs a
rebuild of the code (Reload). That takes ~2 s.

How a value is edited depends on how it is written:
    1.5, 600, true          the number itself
    Math.toRadians(2)       the one number in it (2)
    8.9 / 12.0              the whole thing becomes one number (0.7417)
    TICKS_PER_REV / ...     uses other constants: shown, not editable (change the ones it uses)
"""
import json
import math
import os
import re
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OVERRIDES_FILE = os.path.join(ROOT, "tuning", "java_constants.json")
TUNED_DIR = ".java_tuned"

_TYPES = ("double", "float", "int", "long", "short", "byte", "boolean")
_DECL = re.compile(r"((?:\b(?:public|private|protected|static|final)\s+)+)(" + "|".join(_TYPES) +
                   r")\s+([A-Za-z_]\w*)\s*=\s*([^;{}]+?)\s*;")
_NUMLIT = re.compile(r"(?<![\w.])(\d+\.?\d*(?:[eE][-+]?\d+)?|\.\d+(?:[eE][-+]?\d+)?)([fFdDlL]?)(?![\w.])")
_CLASS = re.compile(r"\b(?:class|interface|enum)\s+([A-Za-z_]\w*)")
_MATH = {"Math.PI": "pi", "Math.E": "e", "Math.toRadians": "radians", "Math.toDegrees": "degrees",
         "Math.sqrt": "sqrt", "Math.abs": "abs", "Math.pow": "pow", "Math.min": "min", "Math.max": "max"}
_SAFE = {"pi": math.pi, "e": math.e, "radians": math.radians, "degrees": math.degrees, "sqrt": math.sqrt,
         "abs": abs, "pow": pow, "min": min, "max": max}


def _mask_comments(src):
    """Same text with comments and strings blanked out (positions kept), so declarations in them are skipped."""
    out = list(src)
    i, n = 0, len(src)
    while i < n:
        two = src[i:i + 2]
        if two == "//":
            j = src.find("\n", i)
            j = n if j < 0 else j
        elif two == "/*":
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
        elif src[i] in "\"'":
            q, j = src[i], i + 1
            while j < n and src[j] != q and src[j] != "\n":
                j += 2 if src[j] == "\\" else 1
            j = min(n, j + 1)
            for k in range(i + 1, j - 1):
                if out[k] != "\n":
                    out[k] = " "
            i = j
            continue
        else:
            i += 1
            continue
        for k in range(i, j):
            if out[k] != "\n":
                out[k] = " "
        i = j
    return "".join(out)


def _py_expr(expr):
    e = expr
    for k, v in _MATH.items():
        e = e.replace(k, v)
    e = re.sub(r"\(\s*(?:double|float|int|long)\s*\)", "", e)          # casts
    return _NUMLIT.sub(lambda m: m.group(1), e)


def _evaluate(expr, known):
    """Value of a constant expression, using other constants of the same file (known: name -> value)."""
    e = _py_expr(expr)
    if expr.strip() in ("true", "false"):
        return expr.strip() == "true"
    names = set(re.findall(r"[A-Za-z_]\w*", e)) - set(_SAFE)
    if any(n not in known for n in names):
        return None
    if not re.fullmatch(r"[\w\s.+\-*/(),]*", e):
        return None
    try:
        v = eval(e, {"__builtins__": {}}, dict(_SAFE, **known))   # noqa: S307 - only numbers, names, + - * / ()
    except Exception:
        return None
    return v if isinstance(v, (int, float)) and not isinstance(v, bool) else None


class Const:
    __slots__ = ("file", "rel", "cls", "name", "type", "expr", "start", "end", "line", "comment", "kind",
                 "edit_start", "edit_end", "value", "uses")

    @property
    def key(self):
        return f"{self.rel}::{self.cls}.{self.name}"

    @property
    def editable(self):
        return self.kind != "derived"

    def __repr__(self):
        return f"<{self.key} = {self.expr} ({self.value})>"


def _rel(folder, path):
    return os.path.relpath(path, folder).replace("\\", "/")


def scan_file(path, folder):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            src = f.read()
    except OSError:
        return []
    masked = _mask_comments(src)
    classes = [(m.start(), m.group(1)) for m in _CLASS.finditer(masked)]
    out, known = [], {}
    for m in _DECL.finditer(masked):
        mods = m.group(1).split()
        if "static" not in mods or "final" not in mods:
            continue
        c = Const()
        c.file, c.rel = path, _rel(folder, path)
        c.cls = next((n for p, n in reversed(classes) if p < m.start()), os.path.splitext(os.path.basename(path))[0])
        c.type, c.name = m.group(2), m.group(3)
        c.start, c.end = m.start(4), m.end(4)
        c.expr = src[c.start:c.end].strip()
        c.line = src.count("\n", 0, m.start()) + 1
        eol = src.find("\n", m.end())
        rest = src[m.end():eol if eol >= 0 else len(src)]
        c.comment = rest.split("//", 1)[1].strip() if "//" in rest else ""
        expr_m = masked[c.start:c.end]
        lits = list(_NUMLIT.finditer(expr_m))
        idents = set(re.findall(r"[A-Za-z_]\w*", _py_expr(expr_m))) - set(_SAFE)
        c.uses = sorted(idents)
        if c.type == "boolean":
            c.kind = "literal" if c.expr in ("true", "false") else "derived"
            c.edit_start, c.edit_end = c.start, c.end
        elif idents:
            c.kind = "derived"
            c.edit_start, c.edit_end = c.start, c.end
        elif len(lits) == 1 and re.fullmatch(r"\s*-?\s*", expr_m[:lits[0].start()]) and not expr_m[lits[0].end():].strip():
            c.kind = "literal"
            c.edit_start, c.edit_end = c.start, c.end
        elif len(lits) == 1:
            c.kind = "inner"                                  # Math.toRadians(2): edit the 2
            c.edit_start, c.edit_end = c.start + lits[0].start(), c.start + lits[0].start() + len(lits[0].group(1))
        else:
            c.kind = "expr"                                   # 8.9 / 12.0: becomes one number when changed
            c.edit_start, c.edit_end = c.start, c.end
        c.value = _evaluate(c.expr, known)
        if c.value is not None:
            known[c.name] = c.value
        out.append(c)
    return out


def scan(folder, files=None):
    """Every numeric / boolean static final constant under `folder` (sorted by file, then line)."""
    from .java_bridge import _sources
    folder = os.path.abspath(folder)
    out = []
    for f in files or _sources(folder):
        if os.sep + TUNED_DIR + os.sep in f:
            continue
        out += scan_file(f, folder)
    return out


def edit_value(c):
    """The number the panel edits: the inner literal for Math.toRadians(2), else the constant's value."""
    if c.kind == "inner":
        with open(c.file, encoding="utf-8", errors="replace") as f:
            src = f.read()
        return float(src[c.edit_start:c.edit_end])
    return c.value


# --------------------------------------------------------------------------- overrides
_overrides = None


def overrides():
    """key -> new value (float or bool), loaded from tuning/java_constants.json."""
    global _overrides
    if _overrides is None:
        try:
            with open(OVERRIDES_FILE, encoding="utf-8") as f:
                _overrides = dict(json.load(f).get("values", {}))
        except (OSError, ValueError):
            _overrides = {}
    return _overrides


def save_overrides():
    os.makedirs(os.path.dirname(OVERRIDES_FILE), exist_ok=True)
    with open(OVERRIDES_FILE, "w", encoding="utf-8") as f:
        json.dump({"note": "Values the simulator uses instead of the ones in the Java files (the files are not "
                           "changed). Edit them in the Constants tab.", "values": overrides()}, f, indent=2)


def set_override(c, v):
    ov = overrides()
    if v is None or v == edit_value(c):
        ov.pop(c.key, None)
    else:
        ov[c.key] = v
    save_overrides()


def clear_overrides(keys=None):
    ov = overrides()
    for k in list(ov) if keys is None else keys:
        ov.pop(k, None)
    save_overrides()


def java_literal(c, v):
    if c.type == "boolean":
        return "true" if v else "false"
    if c.type in ("int", "long", "short", "byte"):
        s = str(int(round(float(v))))
        return s + ("L" if c.type == "long" else "")
    s = repr(float(v))
    if c.kind == "inner":
        return s
    return s + ("f" if c.type == "float" else "")


def tuned_sources(folder, files):
    """The files javac should compile: files with overridden constants are written as copies (with the new
    values) under <folder>/.java_tuned/, the others are used as they are. Returns (files, [applied keys])."""
    folder = os.path.abspath(folder)
    tuned_root = os.path.join(folder, TUNED_DIR)
    ov = overrides()
    if not ov:
        shutil.rmtree(tuned_root, ignore_errors=True)
        return files, []
    by_rel = {}
    for k in ov:
        rel = k.split("::", 1)[0]
        by_rel.setdefault(rel, []).append(k)
    out, applied, keep = [], [], set()
    for f in files:
        rel = _rel(folder, f)
        if rel not in by_rel:
            out.append(f)
            continue
        consts = {c.key: c for c in scan_file(f, folder)}
        with open(f, encoding="utf-8", errors="replace") as fh:
            src = fh.read()
        edits = sorted(((consts[k], ov[k]) for k in by_rel[rel] if k in consts and consts[k].editable),
                       key=lambda e: -e[0].edit_start)
        if not edits:
            out.append(f)
            continue
        for c, v in edits:
            src = src[:c.edit_start] + java_literal(c, v) + src[c.edit_end:]
            applied.append(c.key)
        dst = os.path.join(tuned_root, rel.replace("/", os.sep))
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        old = None
        if os.path.isfile(dst):
            with open(dst, encoding="utf-8", errors="replace") as fh:
                old = fh.read()
        if old != src:                                   # keep the file time when nothing changed (no rebuild)
            with open(dst, "w", encoding="utf-8") as fh:
                fh.write(src)
        keep.add(os.path.normcase(dst))
        out.append(dst)
    for dp, _, fs in os.walk(tuned_root):                 # copies no longer needed
        for n in fs:
            p = os.path.join(dp, n)
            if os.path.normcase(p) not in keep:
                os.remove(p)
    return out, applied
