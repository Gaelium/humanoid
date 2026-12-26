"""Films of scored runs, and the index of the films of real trials (owner answer 9, film plan in CLAUDE.md).

This package stands on the scorer's side: a replay knows the hidden errors. No controller may import it. The closed process in which
every planner and controller runs (score/closed.py) has no ``film``, and tests/test_film.py keeps it so.

    python -m film --help

Films and everything made on the way stay in work/films, outside every worktree, and are never uploaded.
"""
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
# The folder that holds every worktree, the queue and the films. This file lies in a worktree of it, or in a commit that the queue has copied to simq/src
WORK = next((p for p in ROOT.parents if (p / "simq").is_dir() and (p / "films").is_dir()), ROOT.parent)
FILMS = Path(os.environ.get("FILM_HOME") or WORK / "films")
SIM, REAL = FILMS / "sim", FILMS / "real"
MUJOCO = "3.3.7"            # the only version that scores, so the only one that replays
MOST = 5 * 10**9            # bytes in films/sim


def safe(path):
    """The path, if this package may write there. Everything it writes passes here first. It refuses what lies in the folder of the
    real films, also when a symbolic link leads there or the file is a second name (hard link) of another one, and every folder that
    holds the real films: whoever moves or replaces that one takes them along."""
    path = Path(path)
    there = path.resolve()
    for real in (REAL, WORK / "films" / "real"):            # the owner's folder stays shut when FILM_HOME names another
        for folder in (real.resolve(), real.parent.resolve() / real.name):      # the folder, and its place when it is a link itself
            if folder in (there, *there.parents):
                raise SystemExit(f"{path} lies in {real}. The films of real trials are only read, never written")
            if there in folder.parents:
                raise SystemExit(f"{path} holds {real}. A folder with the films of real trials is never written or replaced")
    if there.is_file() and there.stat().st_nlink > 1:
        raise SystemExit(f"{path} has a second name somewhere else, so it is not written over")
    return path


def named(name):
    """A name that becomes a file name: no slash, no way up, nothing hidden."""
    if not re.fullmatch(r"\w[\w .()+-]*", str(name)):
        raise SystemExit(f"{name!r} is no name for a clip: letters, digits, spaces and . ( ) + - only, no slash")
    return str(name)


def no_real(name):
    """A name for a film that shows no real trial: it must not say real."""
    if re.search(r"(?<![a-z])real(?![a-z])", str(name).lower()):
        raise SystemExit(f"{str(name)!r}: this film shows no real trial, so its name does not say real")
    return name


def encoder():
    """imageio_ffmpeg: from work/venv if it is there, else the copy in work/tools/film, looked at last so that it hides nothing."""
    try:
        import imageio_ffmpeg
    except ModuleNotFoundError:
        sys.path.append(str(WORK / "tools" / "film"))
        import imageio_ffmpeg
    return imageio_ffmpeg
