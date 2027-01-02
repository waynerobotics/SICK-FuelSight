"""Check that no private data is about to enter the repo (`bash tools/lint.sh` runs it; so does CI).

  python tools/check_private.py            # every tracked file
  python tools/check_private.py --staged   # only what `git commit` would record (the pre-commit hook)
  python tools/check_private.py FILE...    # these files, as they are on disk

It looks for:
  secret      tokens and keys (GitHub, AWS, Anthropic/OpenAI-style, Slack, private key blocks) and
              `token = "..."`-style assignments of long literal values
  ip          IPv4 addresses, except 127.0.0.1, 0.0.0.0, the picoScan150 factory default 192.168.0.1 and netmasks
  home-path   /home/<name>/ and /Users/<name>/ paths (write /home/<user>/ or ~ instead)
  email       email addresses, except GitHub noreply, noreply@anthropic.com and example.com/.org
  private-word  the current user name and host name (not in CI), plus any words listed one per line in
              ~/.config/fuelsight/private-words (names, machine names, anything else that must stay out).
              That file is outside the repo on purpose.

A line that contains `private-ok` is skipped; use it only for text that is meant to be public.
Findings never print the matched text itself, only the file, line, column and rule.

Stdlib only. Exit code: 0 when nothing was found, 1 otherwise.
"""

import argparse
import getpass
import os
import re
import socket
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OPT_OUT = "private-ok"
# Files that are never text we wrote (the lockfile is generated; meshes and images are binary or huge).
SKIP_SUFFIXES = {".lock", ".stl", ".dae", ".obj", ".png", ".jpg", ".jpeg", ".gif", ".pdf", ".usd", ".usda", ".usdc",
                 ".usdz", ".onnx", ".pt", ".mcap", ".db3", ".zip", ".gz"}
MAX_BYTES = 2 * 1024 * 1024
PRIVATE_WORDS_FILE = Path(os.path.expanduser("~")) / ".config" / "fuelsight" / "private-words"

SECRET_PATTERNS = [
    re.compile(r"\b(?:ghp|gho|ghu|ghs|ghr)_[A-Za-z0-9]{36,}"),
    re.compile(r"\bgithub_pat_[A-Za-z0-9_]{40,}"),
    re.compile(r"\bAKIA[0-9A-Z]{16}\b"),
    re.compile(r"\bsk-(?:ant-)?[A-Za-z0-9_-]{32,}"),
    re.compile(r"\bxox[abprs]-[A-Za-z0-9-]{10,}"),
    re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
    # token = "...", "auth_token": "...": a long quoted literal. Code like `token = read_token()` doesn't match.
    re.compile(r"(?i)\b[\w-]*(?:token|secret|password|passwd|api_?key)[\w-]*[\"']?\s*[:=]\s*[\"']"
               r"[A-Za-z0-9_\-+/=.]{16,}[\"']"),
    # KEY=value in env files and shell: an unquoted long value that isn't a variable or a placeholder.
    re.compile(r"^\s*(?:export\s+)?[A-Z_]*(?:TOKEN|SECRET|PASSWORD|API_KEY)[A-Z_]*\s*=\s*[^\s$<{\"']{16,}"),
]
IPV4 = re.compile(r"(?<![\w.])(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})(?![\w.]*\d)")
ALLOWED_IPS = {"127.0.0.1", "0.0.0.0", "192.168.0.1", "255.255.255.0", "255.255.255.255"}
HOME_PATH = re.compile(r"(?:/home/|/Users/|[A-Za-z]:\\\\?Users\\\\?)(?!<)[A-Za-z0-9_][A-Za-z0-9_.-]*")
EMAIL = re.compile(r"[A-Za-z0-9._%+-]+@([A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,})")
ALLOWED_EMAIL_DOMAINS = ("users.noreply.github.com", "example.com", "example.org")
ALLOWED_EMAILS = {"noreply@anthropic.com", "git@github.com"}


def is_version_like(octets):
    """6.2.0.0 is Isaac Sim's version, not an address: every part is a single digit."""
    return all(len(o) == 1 for o in octets)


def private_words():
    """Words that identify this machine or its people. Never stored in the repo."""
    words = set()
    if not os.environ.get("CI"):
        for word in (getpass.getuser(), socket.gethostname().split(".")[0]):
            if len(word) >= 4:
                words.add(word.lower())
    if PRIVATE_WORDS_FILE.is_file():
        for line in PRIVATE_WORDS_FILE.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line and not line.startswith("#"):
                words.add(line.lower())
    return sorted(words)


def scan_line(line, words):
    """Yield (column, rule) for each problem in one line of text."""
    if OPT_OUT in line:
        return
    for pattern in SECRET_PATTERNS:
        for m in pattern.finditer(line):
            yield m.start() + 1, "secret"
    for m in IPV4.finditer(line):
        octets = m.groups()
        if all(int(o) <= 255 for o in octets) and m.group(0) not in ALLOWED_IPS and not is_version_like(octets):
            yield m.start() + 1, "ip"
    for m in HOME_PATH.finditer(line):
        yield m.start() + 1, "home-path"
    allowed_spans = []
    for m in EMAIL.finditer(line):
        address, domain = m.group(0).lower(), m.group(1).lower()
        if address in ALLOWED_EMAILS or domain.endswith(ALLOWED_EMAIL_DOMAINS):
            allowed_spans.append(m.span())
        else:
            yield m.start() + 1, "email"
    # Blank out allowed emails first: a GitHub noreply address contains the account name on purpose.
    lowered = line.lower()
    for start, end in allowed_spans:
        lowered = lowered[:start] + " " * (end - start) + lowered[end:]
    for word in words:
        for m in re.finditer(rf"(?<![a-z0-9]){re.escape(word)}(?![a-z0-9])", lowered):
            yield m.start() + 1, "private-word"


def scan_text(text, words):
    """Yield (line number, column, rule) for a whole file, at most once per line and rule."""
    for number, line in enumerate(text.splitlines(), start=1):
        seen = set()
        for column, rule in sorted(scan_line(line, words)):
            if rule not in seen:
                seen.add(rule)
                yield number, column, rule


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True).stdout


def wanted(path):
    return Path(path).suffix.lower() not in SKIP_SUFFIXES


def decode(data):
    """Text of a file, or None for binary and huge files."""
    if len(data) > MAX_BYTES or b"\0" in data[:8192]:
        return None
    return data.decode("utf-8", errors="replace")


def tracked_files():
    for path in git("ls-files", "-z").decode().split("\0"):
        if path and wanted(path) and (ROOT / path).is_file():
            yield path, (ROOT / path).read_bytes()


def staged_files():
    names = git("diff", "--cached", "--name-only", "-z", "--diff-filter=ACMR").decode().split("\0")
    for path in names:
        if path and wanted(path):
            yield path, git("show", f":{path}")  # the staged content, not the working copy


def given_files(paths):
    for path in paths:
        if wanted(path):
            yield path, Path(path).read_bytes()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--staged", action="store_true", help="Check the staged content (pre-commit hook).")
    parser.add_argument("files", nargs="*", help="Check these files instead of the tracked ones.")
    args = parser.parse_args(argv)

    if args.files:
        files = given_files(args.files)
    elif args.staged:
        files = staged_files()
    else:
        files = tracked_files()

    words = private_words()
    findings = 0
    for path, data in files:
        text = decode(data)
        if text is None:
            continue
        for number, column, rule in scan_text(text, words):
            print(f"{path}:{number}:{column}: {rule}")
            findings += 1

    if findings:
        print(f"[check-private] {findings} finding(s). Remove them, or write a placeholder such as <lab PC IP>. "
              f"Mark a line `{OPT_OUT}` only if the text is meant to be public.", file=sys.stderr)
        return 1
    print("[check-private] OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
