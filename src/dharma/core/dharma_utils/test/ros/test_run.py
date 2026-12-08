from __future__ import annotations

import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest

from dharma_utils.ros import compat

NODE = textwrap.dedent(
    """
    import sys
    from std_msgs.msg import String
    from dharma_utils.ros import DharmaNode, run

    def make():
        node = DharmaNode('timerless')
        node.create_subscription(String, 'nothing', lambda _: None, 1)
        node.add_shutdown_hook(lambda: print('hook ran', flush=True))
        print('ready', flush=True)
        return node

    run(make, threads=int(sys.argv[1]), events=sys.argv[2] == 'events')
    """
)


@pytest.mark.parametrize(('threads', 'kind'), [(1, 'plain'), (4, 'plain'), (1, 'events')])
@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_node_without_timers_stops_on_signal(sig, threads, kind):
    env = {k: v for k, v in os.environ.items() if k != compat.EVENTS_ENV}
    proc = subprocess.Popen(
        [sys.executable, '-c', NODE, str(threads), kind],
        stdout=subprocess.PIPE,
        text=True,
        env=env,
    )
    try:
        # Foxy's Fast DDS may log shared memory port warnings to stdout first.
        assert any(line.strip() == 'ready' for line in proc.stdout)
        time.sleep(0.3)
        proc.send_signal(sig)
        out, _ = proc.communicate(timeout=5.0)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert 'hook ran' in out
    assert proc.returncode == 0
