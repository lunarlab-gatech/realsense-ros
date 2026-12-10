from typing import Dict
import os


class RosEnvironment:
    """The environment this repository's ROS 2 commands run in on a robot."""

    @staticmethod
    def without_conda() -> Dict[str, str]:
        """
        Returns this process's environment without conda, whose Python would shadow the robot's ROS, and without
        ASAN_OPTIONS, which Foxy's maliput hooks grow on every source past the environment's size limit.
        """
        environment = {name: value for name, value in os.environ.items()
                       if not name.startswith("CONDA_") and name != "ASAN_OPTIONS"}
        environment["PATH"] = ":".join(path for path in environment.get("PATH", "").split(":")
                                       if "conda" not in path and "miniforge" not in path)
        return environment
