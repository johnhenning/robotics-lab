"""Check that the native FIFO respects availability and reports delivery timing."""

from robotics_core import Stamp
from robotics_core.transport import Channel


def main() -> None:
    queue = Channel(
        frame="camera",
        clock="sim",
        policy="fifo",
        capacity=2,
        max_age_ns=50_000_000,
        max_payload_bytes=4096,
    )
    accepted = queue.send(0, Stamp("camera", "sim", 100, 120), b"frame")
    assert accepted
    assert queue.receive(119, "sim") is None
    message = queue.receive(150, "sim")
    assert message and message.sequence == 0
    assert queue.timing()["last_age_ns"] == 50
    assert queue.timing()["last_wait_ns"] == 30
    queue.close()
    print(queue.stats())


if __name__ == "__main__":
    main()
