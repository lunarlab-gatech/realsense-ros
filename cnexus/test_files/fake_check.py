import os
import signal
import sys
import time


def main():
    """
    Stands in for the brightness check: logs its arguments, process group and process to CNEXUS_TEST_CHECK_LOG,
    then runs until SIGTERM, which stops it as it stops the real one; CNEXUS_TEST_CHECK_EARLY exits at once with
    that code, and CNEXUS_TEST_CHECK_STUCK ignores SIGTERM.
    """
    with open(os.environ["CNEXUS_TEST_CHECK_LOG"], "a") as log:
        log.write("check " + " ".join(sys.argv[1:]) + "\n")
        log.write(f"FROM_FOXY={os.environ.get('FROM_FOXY', '<unset>')}\n")
        log.write(f"group={os.getpgrp()}\n")
        log.write(f"check={os.getpid()}\n")
    if "CNEXUS_TEST_CHECK_EARLY" in os.environ:
        sys.exit(int(os.environ["CNEXUS_TEST_CHECK_EARLY"]))
    if os.environ.get("CNEXUS_TEST_CHECK_STUCK"):
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    while True:
        time.sleep(0.01)


if __name__ == "__main__":
    main()
