from __future__ import annotations

import fcntl
import os
import struct
import subprocess
import sys
import termios
import threading
import time

from console_fixture import write_files

KEY_ENTER = '\r'


def run_console(args: list[str], keys: list[str], env: dict) -> tuple[int, str]:
    """Run the console in a 100 x 30 pseudo terminal, type the keys; return (code, output)."""
    master, slave = os.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 30, 100, 0, 0))
    proc = subprocess.Popen(
        [sys.executable, '-m', 'dharma_console', *args],
        stdin=slave,
        stdout=slave,
        stderr=slave,
        env={**os.environ, **env, 'TERM': 'xterm-256color', 'ESCDELAY': '25'},
        close_fds=True,
    )
    os.close(slave)
    chunks = []

    def read():
        while True:
            try:
                data = os.read(master, 65536)
            except OSError:
                return
            if not data:
                return
            chunks.append(data)

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    time.sleep(2.0)
    for key in keys:
        os.write(master, key.encode())
        time.sleep(0.4)
    try:
        code = proc.wait(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
        os.close(master)
    return code, b''.join(chunks).decode('utf-8', 'replace')


def test_menuconfig_toggles_and_saves_in_a_terminal(tmp_path):
    files = write_files(tmp_path)
    args = ['menuconfig', '--no-monitor', '--site', files['site'], '--env', files['env']]
    args += ['--env-example', files['example'], '--layer', files['stack']]
    # search, so the menu around it (installed providers) does not matter
    keys = ['/', *'extrinsic_est_en', KEY_ENTER, ' ', 's', KEY_ENTER, KEY_ENTER, 'q', 'q']
    code, output = run_console(args, keys, {})
    assert code == 0, output[-2000:]
    assert 'Search: extrinsic_est_en' in output
    with open(files['site'], encoding='utf-8') as f:
        assert 'extrinsic_est_en: true' in f.read()
    assert os.path.exists(files['site'] + '.bak')
