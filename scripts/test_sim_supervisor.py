"""Process ownership regressions; starts only short-lived Python fixtures."""
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from sim_supervisor import owned_processes


class SupervisorTests(unittest.TestCase):
    def test_background_runner_ignored_signals_do_not_reach_launch(self):
        runner = (
            'import os, signal, sys; '
            'signal.signal(signal.SIGINT, signal.SIG_IGN); '
            'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
            'os.execv(sys.executable, [sys.executable, *sys.argv[1:]])')
        probe = (
            'import signal; '
            'assert all(signal.getsignal(s) != signal.SIG_IGN '
            'for s in (signal.SIGINT, signal.SIGTERM))')
        result = subprocess.run([
            sys.executable, '-c', runner, str(Path(__file__).with_name('sim_supervisor.py')),
            '--', sys.executable, '-c', probe,
        ], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_pid_reuse_and_unrelated_process_excluded(self):
        table = {10:(1,100,'S'), 20:(10,200,'S'), 30:(20,300,'S'),
                 40:(1,400,'S'), 50:(1,501,'S')}
        self.assertEqual(owned_processes(table,10,{50:500}), {20:200,30:300})

    def test_manager_and_planner_exit_before_launch_after_gate_and_rviz(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / 'order'
            report = root / 'shutdown.json'
            nodes = ('sim_command_gate.py', 'rviz2', 'lifecycle_manager', 'simulation_planner_server')
            for name in (*nodes, 'launch.py'):
                script = root / name
                script.write_text(
                    'from pathlib import Path\n'
                    'import signal, subprocess, sys\n'
                    'path = Path(__file__)\n'
                    'def shutdown(*_):\n'
                    '    with path.with_name("order").open("a") as stream:\n'
                    '        print(path.name, file=stream)\n'
                    '    sys.exit(0)\n'
                    'signal.signal(signal.SIGINT, shutdown)\n'
                    'if path.name == "launch.py":\n'
                    f'    for name in {nodes!r}:\n'
                    '        subprocess.Popen([sys.executable, str(path.with_name(name))])\n'
                    'path.with_suffix(".ready").touch()\n'
                    'while True:\n'
                    '    signal.pause()\n'
                )
            process = subprocess.Popen([
                sys.executable, str(Path(__file__).with_name('sim_supervisor.py')),
                '--close-rviz-first', '--close-planner-first', '--shutdown-report', str(report), '--',
                sys.executable, str(root / 'launch.py'),
            ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                ready = [(root / name).with_suffix('.ready') for name in nodes]
                deadline = time.monotonic() + 5
                while not all(path.exists() for path in ready) and process.poll() is None:
                    if time.monotonic() >= deadline:
                        break
                    time.sleep(.05)
                self.assertTrue(all(path.exists() for path in ready))
                process.send_signal(signal.SIGINT)
                self.assertEqual(process.wait(timeout=10), 130)
                self.assertEqual(trace.read_text().splitlines(), [*nodes, 'launch.py'])
                status = json.loads(report.read_text())
                self.assertTrue(status['lifecycle_manager_exited_before_launch'])
                self.assertTrue(status['planner_exited_before_launch'])
                self.assertTrue(status['shutdown_clean'])
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGTERM)
                    process.wait(timeout=40)

    def test_unresponsive_launcher_has_bounded_shutdown(self):
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory)/'shutdown.json'
            ready = Path(directory)/'ready'
            fixture = ('import signal,time,pathlib; '
                       'signal.signal(signal.SIGINT,signal.SIG_IGN); '
                       f'pathlib.Path({str(ready)!r}).write_text("ready"); time.sleep(60)')
            process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('sim_supervisor.py')),
                                        '--shutdown-report', str(report), '--', sys.executable, '-c', fixture],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                deadline=time.monotonic()+5
                while not ready.exists() and time.monotonic()<deadline:time.sleep(.05)
                self.assertTrue(ready.exists())
                process.send_signal(signal.SIGINT)
                process.wait(timeout=36)
                result=json.loads(report.read_text())
                self.assertEqual(result['remaining'],[])
                self.assertTrue(result['launch_shutdown_timeout'])
                self.assertFalse(result['shutdown_clean'])
            finally:
                if process.poll() is None:process.kill();process.wait()

    def test_forced_cleanup_never_reports_clean_shutdown(self):
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory)/'shutdown.json'
            fixture = ('import subprocess,sys,time; '
                       'subprocess.Popen([sys.executable,"-c",'
                       '"import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); time.sleep(60)"],start_new_session=True); '
                       'time.sleep(.4)')
            run = subprocess.run([sys.executable, str(Path(__file__).with_name('sim_supervisor.py')),
                                  '--shutdown-report', str(report), '--', sys.executable, '-c', fixture],
                                 capture_output=True, text=True, timeout=14)
            self.assertEqual(run.returncode,0,run.stderr)
            result = json.loads(report.read_text())
            self.assertEqual(result['remaining'],[])
            self.assertFalse(result['shutdown_clean'])
            self.assertTrue(any(row['signal']=='SIGTERM' for row in result['signals']))

    def test_separate_session_child_is_cleaned_after_parent_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory)/'shutdown.json'
            fixture = ('import subprocess,sys,time; '
                       'subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"],start_new_session=True); '
                       'time.sleep(.4)')
            run = subprocess.run([sys.executable, str(Path(__file__).with_name('sim_supervisor.py')),
                                  '--shutdown-report', str(report), '--', sys.executable, '-c', fixture],
                                 capture_output=True, text=True, timeout=12)
            self.assertEqual(run.returncode,0,run.stderr)
            result = json.loads(report.read_text())
            self.assertEqual(result['remaining'],[])
            self.assertTrue(result['signals'])
            self.assertTrue(result['shutdown_clean'])


if __name__ == '__main__':
    unittest.main()
