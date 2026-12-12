"""Import a whole robot-code folder (an FTC Android Studio project, its TeamCode folder, or any folder of
.java files) into opmodes/<name>/, and keep it in sync with the original on every Reload.

Only .java sources are copied: the team's repo is never written to, and the build output stays here.
"""
import os
import re
import shutil

LINK_FILE = ".source_link"          # opmodes/<name>/.source_link holds the original folder's path

# folders that never hold the team's robot code
_SKIP_DIRS = {"build", "node_modules", "__pycache__", "FtcRobotController"}


def find_source_root(folder):
    """Where the Java sources are: TeamCode/src/main/java in an FTC project, src/main/java in a module,
    otherwise the folder itself. Returns None if there are no .java files."""
    folder = os.path.abspath(folder)
    for sub in (("TeamCode", "src", "main", "java"), ("src", "main", "java"), ("java",)):
        p = os.path.join(folder, *sub)
        if os.path.isdir(p) and _java_files(p):
            return p
    return folder if _java_files(folder) else None


def _java_files(root):
    out = []
    for d, dirs, files in os.walk(root):
        dirs[:] = sorted(x for x in dirs if x not in _SKIP_DIRS and not x.startswith("."))
        out += [os.path.join(d, f) for f in sorted(files) if f.endswith(".java")]
    return out


def link_name(folder):
    """opmodes sub-folder name for a project: its folder name, made safe."""
    base = os.path.basename(os.path.abspath(folder).rstrip("\\/")) or "teamcode"
    if base.lower() in ("java", "main", "src") or base == "TeamCode":
        # a deep pick like .../MyProject/TeamCode/src/main/java: use the project's name
        parts = os.path.abspath(folder).replace("\\", "/").split("/")
        for p in reversed(parts):
            if p.lower() not in ("java", "main", "src", "teamcode"):
                base = p
                break
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", base).strip("._") or "teamcode"


def linked_source(dest):
    """The original folder an imported copy came from, or None."""
    p = os.path.join(dest, LINK_FILE)
    if not os.path.isfile(p):
        return None
    with open(p, encoding="utf-8") as f:
        return f.read().strip() or None


def import_folder(folder, opmodes_dir, name=None):
    """Copy every .java file under the folder's source root into opmodes/<name>/ (keeping the package
    folders) and remember where it came from. Returns (dest, number of files).
    Raises ValueError if the folder has no Java code."""
    folder = os.path.abspath(folder)
    root = find_source_root(folder)
    if root is None:
        raise ValueError(f"No .java files found in {folder}")
    opmodes_dir = os.path.abspath(opmodes_dir)
    if os.path.commonpath([folder, opmodes_dir]) == opmodes_dir or \
            os.path.commonpath([folder, opmodes_dir]) == folder:
        raise ValueError("Pick a folder outside the simulator's opmodes folder.")
    dest = os.path.join(opmodes_dir, name or link_name(folder))
    files = _java_files(root)
    tmp = dest + ".importing"
    shutil.rmtree(tmp, ignore_errors=True)
    for src in files:
        dst = os.path.join(tmp, os.path.relpath(src, root))
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(src, dst)
    with open(os.path.join(tmp, LINK_FILE), "w", encoding="utf-8") as f:
        f.write(folder)
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    os.replace(tmp, dest)
    return dest, len(files)


def _snapshot(root):
    return sorted((os.path.relpath(p, root), os.path.getmtime(p), os.path.getsize(p)) for p in _java_files(root))


def resync_linked(opmodes_dir):
    """Re-copy every linked folder whose original changed. Returns ([(name, files)] updated, [messages])."""
    updated, notes = [], []
    if not os.path.isdir(opmodes_dir):
        return updated, notes
    for name in sorted(os.listdir(opmodes_dir)):
        dest = os.path.join(opmodes_dir, name)
        src = linked_source(dest) if os.path.isdir(dest) else None
        if not src:
            continue
        if not os.path.isdir(src):
            notes.append(f"{name}: the original folder {src} is gone - using the last copy")
            continue
        root = find_source_root(src)
        if root is None:
            notes.append(f"{name}: no .java files in {src} any more - using the last copy")
            continue
        copy = [(r, m, s) for r, m, s in _snapshot(dest)]
        if copy != _snapshot(root):
            try:
                _, n = import_folder(src, opmodes_dir, name)
                updated.append((name, n))
            except (OSError, ValueError) as e:
                notes.append(f"{name}: could not update from {src}: {e}")
    return updated, notes
