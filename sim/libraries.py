"""Libraries a team's code uses (Road Runner, Pedro Pathing, ...): which ones are missing, finding them on this PC,
and adding them to java_libs/ (sim/java_bridge.py puts everything in there on the classpath).

Android Studio's Gradle already downloaded a team's libraries into the user folder (.gradle/caches). `find_on_pc` takes
the missing ones from there, with the libraries they need themselves. Nothing is downloaded."""
import functools
import glob
import io
import json
import os
import re
import shutil
import time
import zipfile

from . import java_bridge as jb
from .robot_maker import _strip_comments

# package prefix -> name people know it by
KNOWN = {"com.acmerobotics.roadrunner": "Road Runner", "com.pedropathing": "Pedro Pathing", "com.arcrobotics.ftclib": "FTCLib",
         "com.seattlesolvers.solverslib": "SolversLib", "dev.nextftc": "NextFTC", "com.rowanmcalpin.nextftc": "NextFTC",
         "dev.frozenmilk": "Dairy", "com.bylazar": "Panels", "com.kauailabs.navx": "navX", "org.openftc": "EasyOpenCV",
         "kotlin": "Kotlin", "org.apache.commons.math3": "Apache Commons Math", "com.google.gson": "Gson"}
_SDK = ("com.qualcomm.", "org.firstinspires.ftc.robotcore.", "org.firstinspires.ftc.vision.", "org.opencv.")
_NOT_LIBS = ("java.", "javax.", "jdk.", "android.", "androidx.", "dalvik.")      # Java itself / the phone's system
_SKIP_GROUPS = ("org.firstinspires.ftc", "androidx.", "com.android", "com.acmerobotics.dashboard")
_IMPORT = re.compile(r"^\s*import\s+(static\s+)?([\w.]+?)(\.\*)?\s*;", re.M)
_PACKAGE = re.compile(r"^\s*package\s+([\w.]+)\s*;", re.M)
_COORD = re.compile(r"""["']([\w.\-]+):([\w.\-]+):([\w.\-+]+)(?:@\w+)?["']""")


# --------------------------------------------------------------------------- what is inside a library
@functools.lru_cache(maxsize=512)
def _classes(path, _mtime):
    with zipfile.ZipFile(path) as z:
        if path.lower().endswith(".aar"):
            with zipfile.ZipFile(io.BytesIO(z.read("classes.jar"))) as inner:
                names = inner.namelist()
        else:
            names = z.namelist()
    return frozenset(n[:-6].replace("/", ".").replace("$", ".") for n in names
                     if n.endswith(".class") and not n.startswith("META-INF/") and "module-info" not in n)


def classes_in(path):
    """Names of the classes in a .jar / .aar (empty if it isn't a readable library)."""
    try:
        return _classes(path, os.path.getmtime(path))
    except (OSError, KeyError, zipfile.BadZipFile):
        return frozenset()


def installed():
    """The library files in java_libs/."""
    return sorted(p for e in ("*.jar", "*.aar") for p in glob.glob(os.path.join(jb.LIBS_DIR, e)))


# --------------------------------------------------------------------------- what the code needs
def _sources_and_classes(folder):
    texts, own = [], set()
    for p in jb._sources(folder):
        try:
            with open(p, encoding="utf-8", errors="replace") as f:
                t = _strip_comments(f.read())
        except OSError:
            continue
        m = _PACKAGE.search(t)
        own.add((m.group(1) + "." if m else "") + os.path.basename(p)[:-5])
        texts.append(t)
    return texts, own


@functools.lru_cache(maxsize=1)
def _sdk_classes():
    return frozenset(os.path.relpath(p, jb.RUNTIME_SRC)[:-5].replace(os.sep, ".") for p in jb._sources(jb.RUNTIME_SRC))


def _packages(classes):
    return {c.rsplit(".", 1)[0] for c in classes if "." in c}


def _has(name, star, classes, packages):
    """Is an imported name there? A.B.C can be a class, a class inside a class, or a static member of one."""
    if star and name in packages:
        return True
    parts = name.split(".")
    return any(".".join(parts[:i]) in classes for i in range(len(parts), 0, -1))


def missing_imports(folder):
    """{(imported name, is it a '.*' import)} that neither the code, the simulator's FTC SDK nor java_libs/ has."""
    texts, own = _sources_and_classes(folder)
    have = set(own) | _sdk_classes()
    for p in installed():
        have |= classes_in(p)
    pk, out = _packages(have), set()
    for t in texts:
        for _, name, star in _IMPORT.findall(t):
            if not name.startswith(_NOT_LIBS) and not _has(name, bool(star), have, pk):
                out.add((name, bool(star)))
    # a file missing from the team's own code (its package is one of the team's) is no library
    mine = _packages(own)
    return {(n, s) for n, s in out if (n if s else n.rsplit(".", 1)[0]) not in mine}


def library_name(imported):
    """Name to show for an imported class, or None for a part of the FTC SDK that the simulator doesn't have."""
    if imported.startswith(_SDK):
        return None
    for prefix, name in KNOWN.items():
        if imported == prefix or imported.startswith(prefix + "."):
            return name
    return ".".join(imported.split(".")[:3])


def missing_libraries(folder):
    """(libraries the code needs that aren't added, FTC SDK classes the simulator doesn't have): two lists of names."""
    libs, sdk = set(), set()
    for name, _ in missing_imports(folder):
        n = library_name(name)
        libs.add(n) if n else sdk.add(name.rsplit(".", 1)[-1])
    return sorted(libs), sorted(sdk)


# --------------------------------------------------------------------------- finding them on this PC
def gradle_cache():
    home = os.environ.get("GRADLE_USER_HOME") or os.path.join(os.path.expanduser("~"), ".gradle")
    return os.path.join(home, "caches", "modules-2", "files-2.1")


def _version_key(v):
    return [(1, int(x), "") if x.isdigit() else (0, 0, x) for x in re.split(r"[.\-+]", v)]


def _skip(group):
    return group.startswith(_SKIP_GROUPS)


def _cached(group, artifact, version=None):
    """(library file or None, version folder) of a Gradle library on this PC: this version, else the newest one."""
    base = os.path.join(gradle_cache(), group, artifact)
    if not os.path.isdir(base):
        return None, None
    have = sorted(os.listdir(base), key=_version_key, reverse=True)
    for v in ([version] if version in have else []) + have:
        files = [f for e in ("aar", "jar") for f in glob.glob(os.path.join(glob.escape(os.path.join(base, v)), "*", "*." + e))
                 if not f.endswith(("-sources.jar", "-javadoc.jar"))]
        if files:
            return files[0], os.path.join(base, v)
    return None, os.path.join(base, have[0]) if have else None


def _needs(version_dir):
    """Libraries that a library needs itself: [(group, artifact, version)], from the .module / .pom beside it."""
    out = set()
    for p in glob.glob(os.path.join(glob.escape(version_dir), "*", "*.module")):
        try:
            with open(p, encoding="utf-8") as f:
                variants = json.load(f).get("variants", [])
            for v in variants:
                for d in v.get("dependencies", []) if "sources" not in v.get("name", "").lower() else []:
                    ver = d.get("version") or {}
                    out.add((d["group"], d["module"], ver.get("requires") or ver.get("strictly")))
                a = v.get("available-at")                     # a library that only points to another one
                if a:
                    out.add((a["group"], a["module"], a["version"]))
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
    if out:
        return sorted(out, key=str)
    for p in glob.glob(os.path.join(glob.escape(version_dir), "*", "*.pom")):
        try:
            with open(p, encoding="utf-8", errors="replace") as f:
                t = re.sub(r"<!--.*?-->|<dependencyManagement>.*?</dependencyManagement>", "", f.read(), flags=re.S)
        except OSError:
            continue
        for d in re.findall(r"<dependency>(.*?)</dependency>", t, re.S):
            tag = dict(re.findall(r"<(groupId|artifactId|version|scope|optional)>\s*([^<]*?)\s*<", d))
            if tag.get("scope", "compile") in ("compile", "runtime") and tag.get("optional") != "true" and \
                    tag.get("groupId") and tag.get("artifactId"):
                out.add((tag["groupId"], tag["artifactId"], tag.get("version")))
    return sorted(out, key=str)


def _with_needs(start):
    """Library files for [(group, artifact, version)] and everything they need, one version of each."""
    out, seen, todo = [], set(), list(start)
    while todo:
        g, a, v = todo.pop(0)
        if (g, a) in seen or _skip(g):
            continue
        seen.add((g, a))
        path, vdir = _cached(g, a, v)
        if path:
            out.append(path)
        if vdir:
            todo += _needs(vdir)
    return out


def _coord_of(path):
    """(group, artifact, version) of a file inside the Gradle cache, or None."""
    try:
        parts = os.path.relpath(os.path.abspath(path), gradle_cache()).split(os.sep)
    except ValueError:                                        # another drive
        return None
    return tuple(parts[:3]) if len(parts) == 5 and parts[0] != ".." else None


def _project_of(folder):
    """The Android Studio project a picked folder belongs to (itself, or up to 12 folders above it)."""
    p, best = os.path.abspath(folder), None
    for _ in range(13):
        if any(os.path.isfile(os.path.join(p, f)) for f in ("settings.gradle", "settings.gradle.kts")):
            return p
        if best is None and glob.glob(os.path.join(glob.escape(p), "build.gradle*")):
            best = p
        p = os.path.dirname(p)
    return best or os.path.abspath(folder)


def find_on_pc(folder, source=None):
    """Library files on this PC that give `folder` (the code) its missing imports. `source` is the folder it was
    uploaded from: its build.gradle says which libraries, and it can have .jar files of its own."""
    missing = missing_imports(folder)
    missing = {(n, s) for n, s in missing if library_name(n)}
    if not missing:
        return []

    def helps(path):
        c = classes_in(path)
        pk = _packages(c)
        return any(_has(n, s, c, pk) for n, s in missing)
    out, wanted = [], []
    if source and os.path.isdir(source):
        project = _project_of(source)
        for d, dirs, files in os.walk(project):
            depth = os.path.relpath(d, project).count(os.sep)
            dirs[:] = [x for x in dirs if x not in ("build", "src", "node_modules", "doc") and not x.startswith(".") and depth < 3]
            for f in files:
                p = os.path.join(d, f)
                if f.endswith((".gradle", ".gradle.kts", ".versions.toml")):
                    with open(p, encoding="utf-8", errors="replace") as fh:
                        wanted += _COORD.findall(re.sub(r"(?m)^\s*//.*$", "", fh.read()))
                elif f.endswith((".jar", ".aar")) and os.path.basename(d) in ("libs", "lib") and helps(p):
                    out.append(p)
    wanted = [w for w in wanted if not _skip(w[0])]
    files = _with_needs(wanted)
    if any(helps(p) for p in files):
        out += files
    return out


# --------------------------------------------------------------------------- adding and removing
def _delete(path):
    """Delete a file. On Windows it stays locked until the Java process of a stopped OpMode has closed: wait for it."""
    for left in range(30, -1, -1):
        try:
            return os.remove(path)
        except PermissionError:
            if not left:
                raise
            time.sleep(0.1)


def add(paths):
    """Copy library files into java_libs/. A file from the Gradle cache brings the libraries it needs. An older
    version of the same library is replaced. Returns ([names added], [names replaced], [(name, why not)])."""
    todo, bad, added, replaced = [], [], [], []
    for p in paths:
        c = _coord_of(p)
        todo.append(p)
        if c:
            vdir = _cached(*c)[1]
            todo += [q for q in _with_needs(_needs(vdir) if vdir else []) if _coord_of(q)[:2] != c[:2]]
    picked = {os.path.normcase(os.path.abspath(p)) for p in paths}
    os.makedirs(jb.LIBS_DIR, exist_ok=True)
    for p in dict.fromkeys(todo):
        name = os.path.basename(p)
        if not name.lower().endswith((".jar", ".aar")):
            bad.append((name, "not a .jar or .aar file"))
            continue
        cls = classes_in(p)
        asked = os.path.normcase(os.path.abspath(p)) in picked
        if not cls:
            if asked:
                bad.append((name, "it has no compiled classes in it" + (" (it's the source code: pick the file without "
                                  "\"-sources\")" if "sources" in name else "")))
            continue
        sdk = sum(c.startswith(_SDK) or c.startswith("org.firstinspires.ftc.") for c in cls)
        if sdk > len(cls) / 2:
            bad.append((name, "it is part of the FTC SDK. The simulator has its own version of it, because the real one "
                              "only works on a Control Hub"))
            continue
        dst = os.path.join(jb.LIBS_DIR, name)
        if os.path.normcase(os.path.abspath(p)) == os.path.normcase(os.path.abspath(dst)):
            continue
        try:
            tmp = dst + ".tmp"
            shutil.copyfile(p, tmp)                           # first, so a failed copy doesn't cost the old version
            for old in installed():
                oc = classes_in(old)
                if len(cls & oc) > 0.5 * max(len(cls), len(oc)):
                    _delete(old)
                    if os.path.basename(old) != name:
                        replaced.append(os.path.basename(old))
            os.replace(tmp, dst)
            added.append(name)
        except OSError as e:
            bad.append((name, str(e)))
            if os.path.exists(dst + ".tmp"):
                os.remove(dst + ".tmp")
    return added, replaced, bad


def remove(names):
    for n in names:
        _delete(os.path.join(jb.LIBS_DIR, os.path.basename(n)))
