"""Capability supervisor only, no task or simulator-control commands."""
import signal
import subprocess
import time

child=subprocess.Popen(['ros2','launch','/opt/navrl_app/runtime.launch.py'])
def stop(*_):
    if child.poll() is None:child.terminate()
signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
raise SystemExit(child.wait())
