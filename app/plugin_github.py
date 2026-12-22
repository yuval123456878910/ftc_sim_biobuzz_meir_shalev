"""Gets plugins from a GitHub link (used by app/plugins.py). Only public repositories; no account or git needed.
Nothing that is downloaded is run here: that waits for the user's yes in the Plugins menu."""
import hashlib
import io
import os
import re
import urllib.error
import urllib.parse
import urllib.request
import zipfile

ZIP_URL = "https://codeload.github.com/{owner}/{repo}/zip/{ref}"
MAX_ZIP, MAX_FILES, MAX_OUT = 50_000_000, 5000, 200_000_000
_NAME = re.compile(r"^[A-Za-z0-9_.\-]+$")
_SETUP = re.compile(r"^def\s+setup\s*\(", re.M)


class GitHubError(Exception):
    """A problem to show to the user as it is."""


def parse_link(link):
    """A GitHub link -> (owner, repo, [(branch, path inside the repository), ...] to try). Accepts a repository, a folder
    or a file in it, or just owner/repo."""
    s = link.strip().strip("<>\"'")
    s = re.sub(r"^git@github\.com:", "https://github.com/", s)
    if re.match(r"^[\w.\-]+/[\w.\-]+/?$", s) and not s.lower().startswith(("github.com", "www.")):
        s = "https://github.com/" + s
    if "://" not in s:
        s = "https://" + s
    u = urllib.parse.urlparse(s)
    host = (u.hostname or "").lower()
    parts = [urllib.parse.unquote(p) for p in u.path.split("/") if p]
    if host == "raw.githubusercontent.com" and len(parts) >= 4:
        rest = parts[2:]
        rest = rest[2:] if rest[:2] == ["refs", "heads"] else rest
    elif host in ("github.com", "www.github.com") and len(parts) >= 2:
        rest = parts[3:] if len(parts) > 3 and parts[2] in ("tree", "blob", "raw") else []
        rest = rest[2:] if rest[:2] == ["refs", "heads"] else rest
    else:
        raise GitHubError("That isn't a link to a GitHub repository. It looks like https://github.com/name/repository")
    owner, repo = parts[0], re.sub(r"\.git$", "", parts[1])
    if not _NAME.match(owner) or not _NAME.match(repo) or any(p in ("..", ".") for p in rest + [owner, repo]):
        raise GitHubError("That GitHub link has a mistake in it.")
    if not rest:
        return owner, repo, [("HEAD", "")]
    # a branch name can have a / in it: try the short name first
    return owner, repo, [("/".join(rest[:k]), "/".join(rest[k:])) for k in range(1, min(len(rest), 4) + 1)]


def _get(url):
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "plugin-download"}), timeout=20) as r:
            data = r.read(MAX_ZIP + 1)
    except urllib.error.HTTPError as e:
        if e.code == 404:
            return None
        raise GitHubError(f"GitHub answered with error {e.code}. Try again later.") from None
    except (urllib.error.URLError, OSError) as e:
        raise GitHubError(f"Can't reach GitHub. Is this computer on the internet? ({getattr(e, 'reason', e)})"[:200]) from None
    if len(data) > MAX_ZIP:
        raise GitHubError("That repository is too big (over 50 MB).")
    return data


def download(link, folder):
    """Unpack the repository of a link into `folder` (new and empty). Returns (its top folder, path in it, commit)."""
    owner, repo, tries = parse_link(link)
    for ref, path in tries:
        data = _get(ZIP_URL.format(owner=owner, repo=repo, ref=urllib.parse.quote(ref, safe="/")))
        if data is not None:
            break
    else:
        raise GitHubError(f"GitHub has no public repository or branch there: {owner}/{repo}. Check the link. A private repository "
                          "doesn't work.")
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            info = z.infolist()
            if len(info) > MAX_FILES or sum(i.file_size for i in info) > MAX_OUT:
                raise GitHubError("That repository is too big.")
            z.extractall(folder)
            commit = z.comment.decode("ascii", "ignore")[:40]
    except (zipfile.BadZipFile, RuntimeError):
        raise GitHubError("The download was damaged. Try again.") from None
    tops = [d for d in os.listdir(folder) if os.path.isdir(os.path.join(folder, d))]
    if len(tops) != 1:
        raise GitHubError("The download was empty.")
    return os.path.join(folder, tops[0]), path, commit


def _is_plugin(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return bool(_SETUP.search(f.read()))
    except OSError:
        return False


def find_plugins(top, path, repo):
    """The plugins in a downloaded repository: [(plugin id, path inside the repository)]. `path` is the folder or file the
    link points to ("" = all: then the top folder, its plugins/ folder and the folders one step down are searched)."""
    def pid(name):
        return re.sub(r"\W+", "_", name).strip("_") or "plugin"

    def look(rel):
        d, out = os.path.join(top, rel), []
        for f in sorted(os.listdir(d)) if os.path.isdir(d) else []:
            p, r = os.path.join(d, f), (rel + "/" + f).strip("/")
            if f.startswith((".", "_")) or f == "setup.py":
                continue
            if f.endswith(".py") and _is_plugin(p):
                out.append((pid(f[:-3]), r))
            elif _is_plugin(os.path.join(p, "__init__.py")):
                out.append((pid(f), r))
        return out
    full = os.path.join(top, path)
    if path and not os.path.exists(full):
        raise GitHubError(f"The repository has no {path}")
    if os.path.isfile(full):
        if os.path.basename(path) == "__init__.py":
            return find_plugins(top, os.path.dirname(path), repo)
        return [(pid(os.path.basename(path)[:-3]), path)] if path.endswith(".py") and _is_plugin(full) else []
    if _is_plugin(os.path.join(full, "__init__.py")):
        return [(pid(os.path.basename(path) or repo), path)]
    found = look(path) + (look((path + "/plugins").strip("/")) if os.path.basename(path) != "plugins" else [])
    if not found:
        for f in sorted(os.listdir(full)):
            if os.path.isdir(os.path.join(full, f)) and not f.startswith((".", "_")):
                found += look((path + "/" + f).strip("/"))
    return found


def fingerprint(path):
    """Tells if a plugin (a file or a folder) has the same contents as another one."""
    h = hashlib.sha1()
    if os.path.isfile(path):
        files = [("", path)]
    else:
        files = sorted((os.path.relpath(os.path.join(d, f), path).replace(os.sep, "/"), os.path.join(d, f))
                       for d, _, fs in os.walk(path) for f in fs if "__pycache__" not in d)
    for rel, p in files:
        with open(p, "rb") as f:
            h.update(rel.encode() + b"\0" + f.read() + b"\0")
    return h.hexdigest()
