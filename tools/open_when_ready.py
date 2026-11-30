"""Wait until the local Web GUI answers, then open it in the default browser.

Used by 启动网页端.cmd so the browser no longer hits a not-yet-listening port
(the server needs a few seconds to load the det/identity models).
"""
from __future__ import annotations

import sys
import time
import urllib.request
import webbrowser

DEFAULT_URL = 'http://127.0.0.1:8088'


def wait_until_ready(url: str, timeout: float = 60.0, interval: float = 0.3) -> bool:
    probe = url.rstrip('/') + '/api/status'
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(probe, timeout=1.5):
                return True
        except Exception:
            time.sleep(interval)
    return False


def main() -> int:
    url = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_URL
    wait_until_ready(url)
    try:
        webbrowser.open(url)
    except Exception:
        pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
