#!/usr/bin/env python3
# ---------------------------------------------------------------------------
# Rally CAN Gauge - run every test of the black-box dump path
# ---------------------------------------------------------------------------
#   python3 tools/tests/run_tests.py            everything
#   python3 tools/tests/run_tests.py --no-web   skip the web page's browser tests
#
# Needs a C++17 compiler (for the virtual gauge, tools/sim) and Python 3.8+.
# The web page's tests also need Node.js with Playwright and its Chromium;
# without them that part says SKIP and the rest still counts.
# ---------------------------------------------------------------------------

import os
import shutil
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))


def main():
    failed = []

    print("== firmware console, decoder, capture parser, grab tool (Python) ==", flush=True)
    suite = unittest.defaultTestLoader.discover(HERE, pattern="test_*.py", top_level_dir=HERE)
    if not unittest.TextTestRunner(verbosity=1).run(suite).wasSuccessful():
        failed.append("python")

    web = os.path.join(HERE, "web", "run.js")
    if "--no-web" in sys.argv[1:]:
        print("\n== web page: skipped (--no-web) ==")
    elif not os.path.exists(web):
        print("\n== web page: no tests found ==")
    elif not shutil.which("node"):
        print("\n== web page: SKIP: Node.js is not installed ==")
    else:
        print("\n== web page (headless Chromium) ==", flush=True)
        if subprocess.run(["node", web], cwd=REPO).returncode != 0:
            failed.append("web")

    print("\n" + ("FAILED: " + ", ".join(failed) if failed else "ALL PASSED"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
