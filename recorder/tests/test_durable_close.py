"""Headless native recorder test using synthetic rings, with no robot or camera."""

from __future__ import annotations

import argparse
import json
import mmap
import os
import resource
import signal
import socket
import struct
import subprocess
import tempfile
import time
import unittest
from contextlib import ExitStack, contextmanager
from pathlib import Path


@contextmanager
def ring(path: Path, size: int):
    with path.open("w+b") as file:
        file.truncate(size)
        with mmap.mmap(file.fileno(), size) as mapping:
            yield mapping


def limit_output_size() -> None:
    # Simulate a real writer failure without filling the test machine's disk.
    signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
    resource.setrlimit(resource.RLIMIT_FSIZE, (512, 512))


class NativeCloseTest(unittest.TestCase):
    binary = Path(__file__).resolve().parents[1] / "target/release/dm_recorder"

    @classmethod
    def setUpClass(cls):
        if not cls.binary.is_file():
            raise unittest.SkipTest("build dm_recorder or supply --recorder")

    @contextmanager
    def recorder(self, *, fail_writes=False):
        with ExitStack() as stack:
            shm = Path(stack.enter_context(tempfile.TemporaryDirectory(dir="/dev/shm", prefix="rrd-test-")))
            out = Path(stack.enter_context(tempfile.TemporaryDirectory(dir="/tmp", prefix="rrd-test-")))
            state = stack.enter_context(ring(shm / "state", 64 + 256 * 40))
            struct.pack_into("<7I", state, 0, 0x444D5354, 2, 256, 1, 1, 40, 64)
            camera = stack.enter_context(ring(shm / "camera", 160))
            struct.pack_into("<9I", camera, 0, 0x4C52434D, 1, 1, 2, 2, 3, 12, 64, 96)
            struct.pack_into("<QQQ", camera, 64, 0, 10, 12)
            struct.pack_into("<Q", camera, 48, 1)

            server = str(out / "rec")
            ctl = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
            ctl.bind(str(out / "ctl"))
            ctl.settimeout(5)
            env = os.environ.copy()
            env.pop("RERUN", None)
            env.pop("_RERUN_TEST_FORCE_SAVE", None)
            proc = subprocess.Popen(
                [
                    self.binary, "--durable-close", "--state-shm", f"/{shm.name}/state",
                    "--cam", f"name=top,shm=/{shm.name}/camera", "--event-socket", server,
                    "--out", out, "--manifest", out / "session.json",
                ],
                env=env,
                preexec_fn=limit_output_size if fail_writes else None,
                stderr=subprocess.PIPE,
            )
            try:
                deadline = time.monotonic() + 5
                while True:
                    try:
                        ctl.connect(server)
                        break
                    except FileNotFoundError:
                        if proc.poll() is not None or time.monotonic() >= deadline:
                            self.fail("native recorder did not bind its socket")
                        time.sleep(0.005)  # sleep-ok: poll
                ctl.send(b"ready")
                self.assertEqual(ctl.recv(256), b"durable-close-v1")
                yield state, out, ctl, proc
            finally:
                if proc.poll() is None:
                    proc.kill()
                proc.communicate(timeout=5)

    @staticmethod
    def publish(state, start, count, episode):
        for index in range(start, start + count):
            slot = 64 + (index % 256) * 40
            struct.pack_into("<QQqffi", state, slot, index, 100 + index, episode, 0.0, 0.5, 0)
        struct.pack_into("<Q", state, 32, start + count)

    def test_first_trial_closed_without_second_trial(self):
        with self.recorder() as (state, out, ctl, proc):
            self.publish(state, 0, 3, 0)
            ctl.send(b"seal 0 0 3 1")
            self.assertEqual(ctl.recv(256), b"sealed 0 0 3")
            self.assertIsNone(proc.poll(), "session stays open after the first trial")
            path = out / "episode_000.rrd"
            data = path.read_bytes()
            self.assertEqual(data[:4], b"RRF2")
            self.assertEqual(data[-12:-4], b"RRF2FOOT")
            receipt = json.loads((out / "episode_000.closed.json").read_text())
            self.assertEqual(receipt, {
                "version": 1, "episode_index": 0, "first_write_idx": 0,
                "end_write_idx_exclusive": 3, "grade": 1, "file": path.name,
                "bytes": len(data), "start_ts_ns": 100, "end_ts_ns": 102,
            })
            manifest = json.loads((out / "session.json").read_text())
            self.assertEqual(manifest["episodes"][0]["num_frames"], 3)
            self.assertEqual(manifest["episodes"][0]["quality"], 1)
            ctl.send(b"seal 0 0 3 1")
            self.assertEqual(ctl.recv(256), b"sealed 0 0 3")
            self.assertEqual(path.read_bytes(), data)
            self.publish(state, 3, 3, 1)
            ctl.send(b"seal 1 3 6 discard")
            self.assertEqual(ctl.recv(256), b"sealed 1 3 6")
            self.assertFalse((out / "episode_001.rrd").exists())
            self.assertFalse((out / "episode_001.closed.json").exists())
            ctl.send(b"session_end")
            self.assertEqual(proc.wait(timeout=5), 0)

    def test_recorder_refuses_an_incomplete_cutoff(self):
        with self.recorder() as (state, out, ctl, proc):
            self.publish(state, 0, 3, 0)
            ctl.send(b"seal 0 0 2 1")
            self.assertNotEqual(proc.wait(timeout=5), 0)
            self.assertFalse((out / "episode_000.closed.json").exists())
            self.assertFalse((out / "episode_000.rrd").exists())

    def test_writer_failure_produces_no_receipt(self):
        with self.recorder(fail_writes=True) as (state, out, ctl, proc):
            self.publish(state, 0, 3, 0)
            ctl.send(b"seal 0 0 3 1")
            self.assertNotEqual(proc.wait(timeout=5), 0)
            self.assertFalse((out / "episode_000.closed.json").exists())
            self.assertFalse((out / "episode_000.rrd").exists())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--recorder", type=Path, default=NativeCloseTest.binary)
    args, extra = parser.parse_known_args()
    NativeCloseTest.binary = args.recorder.resolve()
    if not NativeCloseTest.binary.is_file():
        parser.error(f"recorder not found: {NativeCloseTest.binary}")
    unittest.main(argv=[__file__, *extra])
