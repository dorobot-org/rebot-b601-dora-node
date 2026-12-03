"""Lines for the operator that can never raise.

On the exit path the node's stdout/stderr may be a broken pipe or closed (``dora run`` died): a print that raises
there would decide what the motors get. ``say`` drops the line instead.
"""

import sys


def say(text: str, err: bool = True) -> None:
    """Print one line to stderr (``err``) or stdout and flush; never raises (a lost line is dropped)."""
    try:
        print(text, file=sys.stderr if err else sys.stdout, flush=True)
    except Exception:  # noqa: BLE001 - BrokenPipeError, a closed file (ValueError), ...
        pass
