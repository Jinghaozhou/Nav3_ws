"""Exercise the operator gate without ROS, an SDK or a motion publisher."""
import io
import math
import os
from pathlib import Path
import pty
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motion_confirmation import confirm_motion, validate_confirmed_pose


class ConfirmationTests(unittest.TestCase):
    def terminal(self, response, stopped=False, timeout=.1):
        master, slave = pty.openpty()
        source = os.fdopen(slave, 'r')
        sent = False
        ticks = 0
        def spin(_):
            nonlocal sent, ticks
            ticks += 1
            if not sent and response is not None:
                os.write(master, (response+'\n').encode())
                sent = True
        try:
            confirm_motion(spin, lambda: stopped, timeout, source, io.StringIO())
            return ticks
        finally:
            source.close()
            os.close(master)

    def test_explicit_terminal_confirmation_keeps_callbacks_running(self):
        self.assertGreater(self.terminal('确认执行'), 0)

    def test_enter_and_other_answers_do_not_approve(self):
        for text in ['', 'yes', '确认', '取消']:
            with self.subTest(text=text), self.assertRaises(RuntimeError):
                self.terminal(text)

    def test_pipe_is_rejected_even_with_confirmation_text(self):
        with self.assertRaises(RuntimeError):
            confirm_motion(lambda _: None, lambda: False, input_stream=io.StringIO('确认执行\n'))

    def test_timeout_does_not_approve(self):
        with self.assertRaises(RuntimeError):
            self.terminal(None, timeout=.01)

    def test_interruption_takes_precedence_over_queued_confirmation(self):
        with self.assertRaises(RuntimeError):
            self.terminal('确认执行', stopped=True)

    def test_changed_pose_or_readiness_invalidates_approval(self):
        for xyz,yaw,ready in [([.11,0,0],0,True),([0,0,0],.1,True),([0,0,0],0,False),([math.nan,0,0],0,True)]:
            with self.subTest(xyz=xyz,yaw=yaw,ready=ready), self.assertRaises(RuntimeError):
                validate_confirmed_pose([0,0,0],0,xyz,yaw,ready)

    def test_small_pose_noise_and_wrapped_yaw_are_accepted(self):
        validate_confirmed_pose([0,0,0],math.pi-.001,[.01,0,0],-math.pi+.001,True)


if __name__ == '__main__':
    unittest.main()
