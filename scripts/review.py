"""Inspect the exact staged objects for private paths, binary and large blobs."""
import re
import subprocess
import sys


def git(*args):
    return subprocess.check_output(["git", *args])


def main():
    git("diff", "--cached", "--check")
    paths = git("diff", "--cached", "--diff-filter=ACMR", "--name-only", "-z")
    risk = re.compile(rb"-----BEGIN [A-Z ]*PRIVATE KEY|(?:gh[pousr]_|github_pat_)[a-zA-Z0-9_]{20,}|"
                      rb"AKIA[A-Z0-9]{16}|/home/[^ /]+/|https?://[^ /]+:[^ /]+@|"
                      rb"\b(?:password|api_key|access_token)\s*[=:]\s*\S+", re.I)
    total = 0
    failed = []
    names = [n.decode() for n in paths.split(b"\0") if n]
    for name in names:
        data = git("show", ":" + name)
        total += len(data)
        if (len(data) > 1_000_000 or b"\x00" in data or risk.search(data)
            or re.search(r"(^|/)(private|.local|.venv|pending|measurements|raw|draft)(/|$)", name)):
            failed.append(name)
    print(f"Reviewed {len(names)} staged blobs, {total} bytes. Flagged {failed}")
    return int(bool(failed))


if __name__ == "__main__":
    sys.exit(main())
