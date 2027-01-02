"""Copy stdin to stdout, replacing the sim-live auth token with ***.

`tools/isaac_stream.sh` pipes Isaac Sim's output through this, because the Python Server logs its
token at startup and that output often ends up in terminals, scrollback and pasted logs.

The token is read from its 0600 file (fuelsight_sim.live.token_path()), never from the command line,
where `ps` would show it to other users. Kit creates the file after it starts, so the file is checked
again until it exists, and again whenever it changes (a rotated token).
"""

import signal
import sys

from fuelsight_sim.live import token_path

MASK = "***"


class TokenSource:
    """Every token seen so far, re-read when the file appears or changes (old ones stay masked too)."""

    def __init__(self, path):
        self.path = path
        self.tokens = set()
        self._stamp = None

    def current(self):
        try:
            stat = self.path.stat()
        except FileNotFoundError:
            return self.tokens
        stamp = (stat.st_mtime_ns, stat.st_size)
        if stamp != self._stamp:
            self._stamp = stamp
            token = self.path.read_text().strip()
            if token:
                self.tokens.add(token)
        return self.tokens


def redact(line, tokens):
    for token in tokens:
        line = line.replace(token, MASK)
    return line


def main():
    source = TokenSource(token_path())
    # errors="replace": Kit can print bytes that aren't UTF-8; a log filter must never crash the app's output.
    stdin = open(sys.stdin.fileno(), encoding="utf-8", errors="replace", closefd=False)
    # Ctrl-C reaches Kit and this filter together. Keep copying until Kit closes the pipe, so its shutdown
    # messages still show up (and are still redacted) and Kit never writes into a closed pipe.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    for line in stdin:
        sys.stdout.write(redact(line, source.current()))
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
