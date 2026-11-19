"""Opt-in real Xvfb/VNC tests; run only when the container desktop is stopped."""
import os
from pathlib import Path
import select
import shutil
import signal
import socket
import subprocess
import sys
import time
import unittest

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / '.devcontainer/desktop.sh'
ENABLED = (sys.platform == 'linux' and os.environ.get('RUN_DESKTOP_INTEGRATION') == '1'
           and all(shutil.which(name) for name in ('Xvfb','x11vnc','websockify','fluxbox')))


def connected(port):
    try:
        with socket.create_connection(('127.0.0.1',port),timeout=.3):
            return True
    except OSError:
        return False


def servers():
    result = []
    for item in Path('/proc').iterdir():
        if not item.name.isdigit():
            continue
        try:
            args = (item/'cmdline').read_bytes().split(b'\0')
        except (FileNotFoundError,PermissionError,ProcessLookupError):
            continue
        if str(SCRIPT).encode() in args and b'--serve' in args:
            result.append(int(item.name))
    return result


@unittest.skipUnless(ENABLED, 'opt-in desktop integration requires the Jazzy container')
class DesktopStartupTests(unittest.TestCase):
    def setUp(self):
        if servers() or connected(5900) or connected(6080) or Path('/tmp/.X99-lock').exists():
            self.skipTest('desktop already running; refusing to disturb it')

    def tearDown(self):
        for pid in servers():
            os.kill(pid,signal.SIGTERM)
        deadline = time.monotonic()+5
        while (servers() or connected(6080)) and time.monotonic()<deadline:
            time.sleep(.1)
        self.assertFalse(servers(), 'desktop supervisor did not clean up')
        self.assertFalse(connected(5900), 'VNC listener survived cleanup')
        self.assertFalse(connected(6080), 'web proxy survived cleanup')

    def start_from_terminal(self):
        import pty
        pid,master = pty.fork()
        if pid == 0:
            os.chdir(REPO)
            os.execlp('bash','bash',str(SCRIPT))
        output = b''
        deadline = time.monotonic()+20
        try:
            while time.monotonic()<deadline:
                if not select.select([master],[],[],.1)[0]:
                    continue
                try:
                    data = os.read(master,4096)
                except OSError:
                    break
                if not data:
                    break
                output += data
            else:
                os.kill(pid,signal.SIGTERM)
                self.fail('desktop launcher did not return within 20 seconds')
        finally:
            # Mirrors VS Code closing the postStartCommand terminal.
            os.close(master)
            _,status = os.waitpid(pid,0)
        self.assertEqual(os.waitstatus_to_exitcode(status),0,output.decode())
        time.sleep(.3)
        return output.decode()

    def test_desktop_survives_post_start_terminal_hangup(self):
        self.start_from_terminal()
        with socket.create_connection(('127.0.0.1',5900),timeout=1) as backend:
            self.assertEqual(backend.recv(12),b'RFB 003.008\n')
        subprocess.run(['python3',str(REPO/'.devcontainer/desktop_health.py')],check=True)
        # A repeat invocation must reuse the healthy desktop, not start another one.
        before = servers()
        subprocess.run(['bash',str(SCRIPT)],check=True,timeout=5)
        self.assertEqual(servers(),before)

    def test_backend_exit_stops_proxy_then_allows_fresh_start(self):
        self.start_from_terminal()
        supervisor, = servers()
        rows = subprocess.check_output(['ps','-eo','pid,ppid,comm'],text=True).splitlines()[1:]
        backend, = [int(row.split()[0]) for row in rows
                    if row.split()[1]==str(supervisor) and row.split()[2]=='x11vnc']
        os.kill(backend,signal.SIGTERM)
        deadline = time.monotonic()+5
        while connected(6080) and time.monotonic()<deadline:
            time.sleep(.1)
        self.assertFalse(connected(6080),'dead VNC backend left a misleading live web page')
        self.start_from_terminal()
        subprocess.run(['python3',str(REPO/'.devcontainer/desktop_health.py')],check=True)
