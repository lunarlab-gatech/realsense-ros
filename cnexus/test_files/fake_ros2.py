import os
import signal
import subprocess
import sys
import time


class Stop:
    """Whether SIGINT has asked the fake node to stop."""

    asked: bool

    def __init__(self):
        self.asked = False

    def ask(self, number: int, frame) -> None:
        """Records that SIGINT arrived."""
        self.asked = True


def node():
    """
    The fake camera node: logs the environment variables the test names in CNEXUS_TEST_SHOW and its process
    group, then runs until SIGINT, taking CNEXUS_TEST_STOP_S to stop, and exits CNEXUS_TEST_EXIT (default 0);
    CNEXUS_TEST_STUCK ignores SIGINT, and CNEXUS_TEST_EARLY exits at once with that code.
    """
    with open(os.environ["CNEXUS_TEST_LOG"], "a") as log:
        for name in filter(None, os.environ.get("CNEXUS_TEST_SHOW", "").split(",")):
            log.write(f"{name}={os.environ.get(name, '<unset>')}\n")
        log.write(f"group={os.getpgrp()}\n")
        log.write(f"node={os.getpid()}\n")
    if "CNEXUS_TEST_EARLY" in os.environ:
        sys.exit(int(os.environ["CNEXUS_TEST_EARLY"]))
    stop = Stop()
    signal.signal(signal.SIGINT, signal.SIG_IGN if os.environ.get("CNEXUS_TEST_STUCK") else stop.ask)
    while not stop.asked:
        time.sleep(0.01)
    time.sleep(float(os.environ.get("CNEXUS_TEST_STOP_S", "0")))
    sys.exit(int(os.environ.get("CNEXUS_TEST_EXIT", "0")))


def main():
    """
    Stands in for ``ros2 run`` as it behaves: logs its arguments, starts the node as a child in its own process
    group, ignores Ctrl-C itself (only the node reacts to it) and exits with the node's code.
    """
    if os.environ.get("CNEXUS_TEST_ROLE") == "node":
        node()
    with open(os.environ["CNEXUS_TEST_LOG"], "a") as log:
        log.write("ros2 " + " ".join(sys.argv[1:]) + "\n")
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    child = subprocess.Popen([sys.executable, __file__], env={**os.environ, "CNEXUS_TEST_ROLE": "node"})
    sys.exit(child.wait())


if __name__ == "__main__":
    main()
