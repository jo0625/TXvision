"""Exercise the detector entrypoint with SIGINT during an active ROS callback."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest


@pytest.mark.parametrize('active_callback', [False, True])
def test_sigint_keeps_context_alive_until_node_cleanup(tmp_path, active_callback):
    ready = tmp_path / 'callback_ready'
    cleanup_ready = tmp_path / 'cleanup_ready'
    script = tmp_path / 'shutdown_probe.py'
    script.write_text("""
from pathlib import Path
import sys
import time
from rclpy.node import Node
sys.path.insert(0, sys.argv[1])
import yolo_armor_detector_node as detector

class Probe(Node):
    def __init__(self):
        super().__init__('detector_shutdown_probe')
        if sys.argv[3] == 'True':
            self.timer = self.create_timer(0.01, self.callback)
        else:
            Path(sys.argv[2]).touch()

    def callback(self):
        self.timer.cancel()
        Path(sys.argv[2]).touch()
        time.sleep(0.25)
        assert self.context.ok(), 'ROS context was shut down during callback'
        print('callback completed with valid context', flush=True)

    def destroy_node(self):
        # Model a worker/resource release while the executor is already stopped.
        Path(sys.argv[4]).touch()
        time.sleep(0.15)
        assert self.context.ok(), 'ROS context was shut down before node cleanup'
        print('node cleanup with valid context', flush=True)
        return super().destroy_node()

detector.YoloArmorNode = Probe
detector.main()
""")
    env = dict(os.environ, ROS_DOMAIN_ID='198', ROS_LOCALHOST_ONLY='1',
               RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    process = subprocess.Popen([sys.executable, str(script), str(scripts), str(ready), str(active_callback), str(cleanup_ready)],
                               env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 10
        while not ready.exists() and process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert ready.exists(), 'detector did not start'
        time.sleep(0.05 if active_callback else 0.1)
        process.send_signal(signal.SIGINT)
        deadline = time.monotonic() + 10
        while not cleanup_ready.exists() and process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.005)
        assert cleanup_ready.exists(), 'probe did not enter cleanup'
        process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=10)
        assert process.returncode == 0, output
        if active_callback:
            assert 'callback completed with valid context' in output
        assert 'node cleanup with valid context' in output
        assert 'Traceback' not in output
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()
