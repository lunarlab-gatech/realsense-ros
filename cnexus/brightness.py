from typing import Any, Callable, ClassVar, List, Optional, TextIO
import argparse
import sys
import time


class BrightnessWatch:
    """
    Checks one colour frame every ``period`` seconds and reports only when the camera's state changes: OK,
    overexposed (over half its pixels blown out), or no frame arriving. A frame is judged from every
    ``stride``-th pixel of every ``stride``-th row, so a check costs a fraction of a second of one core.
    Uses only the standard library and Python 3.8, as it runs on the robot's system Python.

    Attributes:
        output: Where the watch reports.
        state: The last state reported: "ok", "overexposed" or "missing"; None before the first check.
    """

    stride: ClassVar[int] = 4
    blown: ClassVar[int] = 250  # a pixel whose three colours all reach this is blown out
    overexposed: ClassVar[float] = 0.5  # a frame with more than this share blown out is overexposed
    startup_wait: ClassVar[float] = 30.0  # the camera takes several seconds to come up after its reset
    wait: ClassVar[float] = 10.0
    period: ClassVar[float] = 10.0

    output: TextIO
    state: Optional[str]

    def __init__(self, output: TextIO):
        self.output = output
        self.state = None

    def blown_out_share(self, frame: Any) -> float:
        """Returns the share of a ``sensor_msgs/Image`` (rgb8 or bgr8) frame's looked-at pixels that are blown out."""
        data = bytes(frame.data)
        pixels = 0
        blown = 0
        for row in range(0, frame.height, self.stride):
            start = row * frame.step
            line = data[start:start + frame.width * 3]
            for first, second, third in zip(line[0::3 * self.stride], line[1::3 * self.stride],
                                            line[2::3 * self.stride]):
                pixels += 1
                if min(first, second, third) >= self.blown:
                    blown += 1
        return blown / pixels

    def judge(self, frame: Optional[Any], wait: float) -> None:
        """
        Reports the camera's state if it changed.

        Args:
            frame: The frame taken; None if none arrived.
            wait: How many seconds the frame was waited for.
        """
        if frame is None:
            state = "missing"
            text = f"WARNING: no colour frame in {wait:g} s"
        else:
            share = self.blown_out_share(frame)
            if share > self.overexposed:
                state = "overexposed"
                text = f"WARNING: colour frames are overexposed ({share:.0%} blown out); restart the camera job"
            else:
                state = "ok"
                text = (f"colour OK ({share:.0%} blown out)" if self.state is None
                        else f"colour back to normal ({share:.0%} blown out)")
        if state != self.state:
            self.output.write(text + "\n")
            self.output.flush()
            self.state = state

    def run(self, taker: "FrameTaker", sleep: Callable[[float], None]) -> None:
        """Checks a frame every ``period`` seconds, forever."""
        wait = self.startup_wait
        while True:
            self.judge(taker.take(wait), wait)
            wait = self.wait
            sleep(self.period)


class FrameTaker:
    """
    Takes one frame at a time from a topic, subscribed only while waiting for it, so the camera sends this
    process a frame only when one is checked.

    Attributes:
        node: The ROS node subscribing.
        image_type: The ``sensor_msgs/Image`` message class.
        topic: The colour topic.
        spin_once: ``rclpy.spin_once``.
        clock: Seconds on a clock that only moves forward.
    """

    node: Any
    image_type: Any
    topic: str
    spin_once: Callable[..., None]
    clock: Callable[[], float]

    def __init__(self, node: Any, image_type: Any, topic: str, spin_once: Callable[..., None],
                 clock: Callable[[], float]):
        self.node = node
        self.image_type = image_type
        self.topic = topic
        self.spin_once = spin_once
        self.clock = clock

    def take(self, wait: float) -> Optional[Any]:
        """Returns the next frame on the topic, or None if none arrives within ``wait`` seconds."""
        frames: List[Any] = []
        subscription = self.node.create_subscription(self.image_type, self.topic, frames.append, 1)
        try:
            deadline = self.clock() + wait
            while not frames and self.clock() < deadline:
                self.spin_once(self.node, timeout_sec=0.1)
        finally:
            self.node.destroy_subscription(subscription)
        return frames[0] if frames else None


def main(argv: Optional[List[str]] = None) -> int:
    """
    Watches a colour topic's brightness until stopped; ``camera.py`` runs it beside the camera, with the robot's ROS.

    Args:
        argv: Command-line arguments; None reads ``sys.argv``.
    Returns:
        int: 0 once stopped by Ctrl-C.
    """
    parser = argparse.ArgumentParser(description="Warn when a colour topic's frames are overexposed.")
    parser.add_argument("--topic", required=True, help="the colour topic, e.g. /Go2/rgb")
    args = parser.parse_args(argv)
    # Imported here: ROS exists only in the robot's ROS environment, not where the tests run
    import rclpy
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node("brightness_check")
    try:
        BrightnessWatch(sys.stdout).run(FrameTaker(node, Image, args.topic, rclpy.spin_once, time.monotonic),
                                        time.sleep)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
