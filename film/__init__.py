"""Films of scored runs, and the index of the films of real trials (owner answer 9, film plan in CLAUDE.md).

This package stands on the scorer's side: a replay knows the hidden errors. No controller may import it. The check that every
scored run goes through (score/replay.py) runs the controller in a folder that has no ``film``, and tests/test_film.py keeps it so.

    python -m film --help

Films and everything made on the way stay in work/films, outside every worktree, and are never uploaded.
"""
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
WORK = Path("/home/cap/Desktop/robotics/claude/work")
FILMS = Path(os.environ.get("FILM_HOME") or WORK / "films")
SIM, REAL = FILMS / "sim", FILMS / "real"
MUJOCO = "3.3.7"            # the only version that scores, so the only one that replays
MOST = 5 * 10**9            # bytes in films/sim


def encoder():
    """imageio_ffmpeg: from work/venv if it is there, else the copy in work/tools/film, looked at last so that it hides nothing."""
    try:
        import imageio_ffmpeg
    except ModuleNotFoundError:
        sys.path.append(str(WORK / "tools" / "film"))
        import imageio_ffmpeg
    return imageio_ffmpeg
