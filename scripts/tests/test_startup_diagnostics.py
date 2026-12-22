"""Workflow contracts without ROS, devices, windows or real diagnostic probes."""
import io
import os
import pty
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import diagnose_startup as diagnostic
import run_nav3


class FakeProcess:
    pid = 987654
    def __init__(self, lines, code):
        self.stdout = io.StringIO(lines)
        self.returncode = code
    def poll(self):
        return self.returncode
    def wait(self):
        return self.returncode


class StartupWorkflowTests(unittest.TestCase):
    def test_checks_overlap_and_unify_all_reasons(self):
        barrier = threading.Barrier(3)
        def good(*_):
            barrier.wait(timeout=2)
            return [diagnostic.result('good', True, '正常')]
        def bad(*_):
            barrier.wait(timeout=2)
            return [diagnostic.result('bad', False, '供电断开')]
        def throws(*_):
            barrier.wait(timeout=2)
            raise RuntimeError('配置错误')
        report = diagnostic.run_checks(Path('/unused'), 1, {}, [good, bad, throws])
        self.assertFalse(report['passed'])
        self.assertEqual(len(report['checks']), 3)
        self.assertTrue(any(row['reason'] == '供电断开' for row in report['checks']))
        self.assertTrue(any('配置错误' in row['reason'] for row in report['checks']))
        self.assertFalse(report['screenshots'])
        self.assertFalse(report['fixed_observation_window'])
        self.assertFalse(report['motion_authorized'])

    def test_no_failure_never_prompts_or_runs(self):
        with patch.object(diagnostic, 'confirm_diagnostics') as confirm, patch.object(diagnostic, 'run_checks') as run:
            self.assertIsNone(diagnostic.offer_after_failure(''))
            confirm.assert_not_called(); run.assert_not_called()

    def test_decline_or_noninteractive_never_runs(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(diagnostic, 'run_checks') as run:
            stream = io.StringIO('启动诊断\n')  # pipe/EOF is not operator confirmation
            diagnostic.offer_after_failure('launch failed', root=Path(directory), input_stream=stream)
            run.assert_not_called()
            records = list((Path(directory)/'log/startup_diagnostics').glob('*.json'))
            self.assertEqual(len(records), 1)
            self.assertFalse(json.loads(records[0].read_text())['diagnosis_started'])

    def test_approval_runs_exactly_once_without_retry(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(diagnostic, 'confirm_diagnostics', return_value=True), \
                patch.object(diagnostic, 'run_checks', return_value={'passed': False, 'checks': [], 'elapsed_sec': .1}) as run:
            report = diagnostic.offer_after_failure('launch failed', root=Path(directory))
            self.assertFalse(report['passed']); run.assert_called_once()
            self.assertTrue(report['operator_confirmed'])

    def test_terminal_requires_exact_answer_and_timeout_does_not_approve(self):
        for answer, expected in [('启动诊断\n', True), ('否\n', False), ('\n', False)]:
            master, slave = pty.openpty()
            try:
                with os.fdopen(slave, 'r') as stream:
                    os.write(master, answer.encode())
                    self.assertEqual(diagnostic.confirm_diagnostics(stream=stream, output=io.StringIO(), timeout=.2), expected)
            finally:
                os.close(master)
        master, slave = pty.openpty()
        try:
            with os.fdopen(slave, 'r') as stream:
                self.assertFalse(diagnostic.confirm_diagnostics(stream=stream, output=io.StringIO(), timeout=.03))
        finally:
            os.close(master)

    def test_invalid_record_rejected_before_prompt(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(diagnostic, 'confirm_diagnostics') as confirm:
            record = Path(directory)/'bad.json';record.write_text('{"kind":"success"}')
            with self.assertRaises(ValueError):
                diagnostic.offer_after_failure('bad', root=Path(directory), record_file=record)
            confirm.assert_not_called()

    def test_success_or_operator_shutdown_never_offers_diagnosis(self):
        for code in (0, 1):
            process = FakeProcess('[Nav3] 启动完成：必要节点已加载且定位许可有效\n', code)
            with patch.object(sys, 'argv', ['run_nav3.py']), patch.object(run_nav3.subprocess, 'Popen', return_value=process), \
                    patch.object(run_nav3, 'group_exists', return_value=False), patch.object(run_nav3, 'offer_after_failure') as offer:
                self.assertEqual(run_nav3.main(), code)
                offer.assert_not_called()
        with patch.object(diagnostic, 'confirm_diagnostics') as confirm:
            self.assertIsNone(diagnostic.offer_after_failure('failed', cancelled=lambda: True))
            confirm.assert_not_called()

    def test_startup_exit_or_missing_node_offers_once(self):
        for output, code in [('', 1), ('[Nav3] 定位：节点未就绪，缺少 /localizer\n', 0)]:
            process = FakeProcess(output, code)
            with patch.object(sys, 'argv', ['run_nav3.py']), patch.object(run_nav3.subprocess, 'Popen', return_value=process), \
                    patch.object(run_nav3, 'group_exists', return_value=False), patch.object(run_nav3, 'offer_after_failure') as offer:
                self.assertEqual(run_nav3.main(), 1)
                offer.assert_called_once()

    def test_runtime_failure_is_not_startup_diagnosis(self):
        self.assertIsNone(diagnostic.failure_from_line('process has died', startup_complete=True))
        self.assertIsNotNone(diagnostic.failure_from_line('process has died'))
        self.assertIsNone(diagnostic.failure_from_line('正常定位日志'))


if __name__ == '__main__':
    unittest.main()
