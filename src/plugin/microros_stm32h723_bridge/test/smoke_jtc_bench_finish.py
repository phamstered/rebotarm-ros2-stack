#!/usr/bin/env python3
"""Run the installed physical verifier against an isolated mock, including process exit."""
# The imported fixture rejects production domains before initializing any ROS nodes.
import smoke_managed_trajectory as fixture
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy


def main():
    fixture.ROOT = "/stm32"
    rclpy.init()
    peer = fixture.Peer(full_feedback=True)
    out = Path(tempfile.mkdtemp(prefix="jtc-bench-finish-"))
    print("Bench evidence:", out, flush=True)
    owner = None
    try:
        with (out / "runner.log").open("w") as log:
            result = subprocess.run(
                [
                    "ros2",
                    "run",
                    "microros_stm32h723_bridge",
                    "verify_jtc_joint1_joint7.py",
                    "--execute",
                    "--confirmed-safe",
                    "--output",
                    str(out),
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=300,
            )
        if result.returncode:
            print((out / "runner.log").read_text())
        assert result.returncode == 0
        owner = json.loads((out / "holding-controller.json").read_text())
        events = json.loads((out / "events.json").read_text())
        assert events[-1]["finish"] == "controlled_hold"
        assert not any(e["event"] == "lease_loss_hold" for e in events)
        assert len([e for e in events if e["event"] == "arrival_hold"]) == 8
        sequence = peer.model.last_command_sequence
        stop_count = len(peer.stops)
        positions = list(peer.model.position)
        begin = time.monotonic()
        while time.monotonic() - begin < 4:
            os.kill(owner["pid"], 0)
            assert peer.model.fault_code == 0
            assert peer.model.lease_id != 0
            assert peer.model.enabled_joint_mask == 65
            assert len(peer.stops) == stop_count
            assert (
                max(abs(a - b) for a, b in zip(positions, peer.model.position)) <= 0.01
            )
            time.sleep(0.01)
        assert peer.model.last_command_sequence != sequence
        assert not peer.errors, peer.errors
        print(
            "PASS: verifier exited; fixed-target commands/lease continue, fault=0, mask=65, no DISABLE."
        )
    finally:
        # This is a domain-isolated simulator, never a live arm.
        if owner is None and (out / "holding-controller.json").exists():
            owner = json.loads((out / "holding-controller.json").read_text())
        if owner:
            try:
                peer.trigger("disable")
                fixture.wait_until(
                    lambda: peer.model.disabled_verified, label="mock stop"
                )
            finally:
                try:
                    os.killpg(owner["pid"], signal.SIGINT)
                except ProcessLookupError:
                    pass
        peer.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
