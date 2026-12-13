#!/usr/bin/env sh
# BIOBUZZ simulator launcher for Linux, macOS and Git Bash / MinGW on Windows.
# First run: downloads uv (a small Python manager), a private Python 3.13 and the packages into
# this folder (.tools and .venv). Nothing is installed system-wide; delete those two folders to undo.
# Later runs start right away. Arguments go to main.py, e.g.:  ./run.sh robots/default_robot.json
set -e
cd "$(dirname "$0")"
ROOT="$(pwd)"

case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) WIN=1; EXE=".exe"; VPY="$ROOT/.venv/Scripts/python.exe" ;;
    *)                    WIN=0; EXE="";     VPY="$ROOT/.venv/bin/python" ;;
esac

export UV_PYTHON_INSTALL_DIR="$ROOT/.tools/python"   # keep the downloaded Python inside this folder
export UV_CACHE_DIR="$ROOT/.tools/cache"
export UV_PYTHON_PREFERENCE=only-managed            # same Python for everyone (it includes tkinter)

find_uv() {
    for c in "$ROOT/.tools/uv/uv$EXE" "$ROOT/.tools/uv/bin/uv$EXE"; do
        [ -x "$c" ] && { echo "$c"; return; }
    done
    command -v uv 2>/dev/null || true
}

install_uv() {
    echo "== Downloading uv (Python manager) into .tools/uv ..."
    mkdir -p "$ROOT/.tools/uv"
    if [ "$WIN" = 1 ]; then
        powershell -NoProfile -ExecutionPolicy Bypass -Command \
            "\$env:UV_INSTALL_DIR='$(cygpath -w "$ROOT/.tools/uv" 2>/dev/null || echo "$ROOT/.tools/uv")'; \$env:UV_NO_MODIFY_PATH='1'; irm https://astral.sh/uv/install.ps1 | iex"
    elif command -v curl >/dev/null 2>&1; then
        curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$ROOT/.tools/uv" UV_NO_MODIFY_PATH=1 sh
    elif command -v wget >/dev/null 2>&1; then
        wget -qO- https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$ROOT/.tools/uv" UV_NO_MODIFY_PATH=1 sh
    else
        return 1
    fi
}

setup() {
    UV="$(find_uv)"
    if [ -z "$UV" ]; then
        install_uv || true
        UV="$(find_uv)"
    fi
    if [ -n "$UV" ]; then
        echo "== Setting up Python 3.13 and the packages (first run only) ..."
        "$UV" venv --python 3.13 "$ROOT/.venv"
        "$UV" pip install --python "$VPY" -r requirements.txt
    else
        # no internet tool / uv failed: fall back to an installed Python 3.10+
        PY="$(command -v python3 || command -v python || true)"
        if [ -z "$PY" ] || ! "$PY" -c 'import sys; sys.exit(sys.version_info < (3, 10))'; then
            echo "Could not download uv, and no Python 3.10+ was found."
            echo "Install curl (or Python 3.10+) and run this again."
            exit 1
        fi
        echo "== Using $PY to make the venv ..."
        "$PY" -m venv "$ROOT/.venv"
        "$VPY" -m pip install -r requirements.txt
    fi
    cp requirements.txt "$ROOT/.venv/.installed-requirements"
}

# (re)install when the venv is missing or requirements.txt changed since the last install
if [ ! -x "$VPY" ] || ! cmp -s requirements.txt "$ROOT/.venv/.installed-requirements"; then
    setup
fi

exec "$VPY" main.py "$@"
