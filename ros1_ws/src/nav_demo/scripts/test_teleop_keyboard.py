"""Keyboard yields /cmd_vel to automatic publishers, including on shutdown."""
import ast
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import unittest


class TeleopOwnershipTest(unittest.TestCase):
    def run_keyboard(self, publishers, keys=None):
        sent = []
        if keys is None:
            keys = iter([[], ['\x03']])
        rospy = SimpleNamespace(
            init_node=lambda *a: None, get_name=lambda: '/teleop_keyboard',
            resolve_name=lambda name: name,
            get_master=lambda: SimpleNamespace(getSystemState=lambda: (1, '', [publishers, [], []])),
            get_param=lambda name, default: default,
            Publisher=lambda *a, **kw: SimpleNamespace(publish=sent.append),
            Rate=lambda rate: SimpleNamespace(sleep=lambda: None),
            is_shutdown=lambda: False, logwarn_throttle=lambda *a: None,
            ROSInterruptException=RuntimeError)
        path = Path(__file__).with_name('teleop_keyboard.py')
        nodes = ast.parse(path.read_text()).body
        scope = dict(rospy=rospy, HELP_TEXT='', BINDINGS={'w': (1.0, 0.0, 0.0), ' ': (0.0, 0.0, 0.0)},
                     time=SimpleNamespace(monotonic=lambda: 0.0),
                     get_keys_available=lambda **kw: next(keys),
                     flush_pending_input=lambda fd: None,
                     Twist=lambda: SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace()))
        exec(compile(ast.Module(body=[n for n in nodes if isinstance(n, ast.FunctionDef)
                                    and n.name in ('main', 'other_velocity_publisher')],
                                type_ignores=[]), str(path), 'exec'), scope)
        scope['main']()
        return sent

    def test_automatic_publisher_suppresses_idle_and_exit_zero(self):
        self.assertEqual(self.run_keyboard([('/cmd_vel', ['/path_tracker', '/teleop_keyboard'])]), [])

    def test_keyboard_alone_retains_stop_commands(self):
        self.assertEqual(len(self.run_keyboard([('/cmd_vel', ['/teleop_keyboard'])])), 2)

    def test_unrelated_publisher_does_not_disable_keyboard(self):
        self.assertEqual(len(self.run_keyboard([('/scan', ['/lidar'])])), 2)

    def test_emergency_stop_beats_queued_repeats(self):
        sent = self.run_keyboard(
            [('/scan', ['/lidar'])],
            keys=iter([['w'], ['w', ' ', 'w'], ['\x03']]))
        x = [getattr(t.linear, 'x', 0.0) for t in sent]
        self.assertEqual(x[0], 0.5)
        self.assertEqual(x[1], 0.0)


CHILD_PROBE = r"""
import ast, os, select, sys, tty
path = sys.argv[1]
nodes = ast.parse(open(path).read()).body
fn = [n for n in nodes if isinstance(n, ast.FunctionDef) and n.name == 'get_keys_available']
ns = {'sys': sys, 'select': select, 'os': os}
exec(compile(ast.Module(body=fn, type_ignores=[]), path, 'exec'), ns)
tty.setraw(sys.stdin.fileno())
got = []
for _ in range(40):
    for key in ns['get_keys_available'](timeout=0.05):
        got.append(key if key != '\x03' else '<C>')
print('RECV=' + ''.join(got), flush=True)
"""


class KeyDeliveryTest(unittest.TestCase):
    """Bursty key input (terminal key repeat / tmux send-keys) must not be swallowed."""

    def test_burst_keys_are_all_delivered(self):
        import pty

        path = Path(__file__).with_name('teleop_keyboard.py')
        master, slave = pty.openpty()
        try:
            proc = subprocess.Popen(
                [sys.executable, '-c', CHILD_PROBE, str(path)],
                stdin=slave, stdout=subprocess.PIPE, text=True)
            os.close(slave)
            slave = -1
            import time
            time.sleep(0.4)
            os.write(master, b'wwwwwwww' + b'\x03')
            out, _ = proc.communicate(timeout=10)
        finally:
            if slave != -1:
                os.close(slave)
            os.close(master)
        delivered = out.strip().split('RECV=')[-1]
        self.assertEqual(delivered, 'wwwwwwww<C>')


if __name__ == '__main__':
    unittest.main()
