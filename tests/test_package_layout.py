"""Package boundaries and historical command paths, without launching ROS."""
from pathlib import Path
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def test_headless_environments_do_not_import_ros_or_torch():
    code = """
import sys
from learning.duel_env import RmulRlEnv
from learning.team_env import TeamEnv
assert len(RmulRlEnv().observations) == 2
assert TeamEnv().reset(27)[0].shape == (6, 45)
assert {'torch', 'rclpy', 'learning.ppo', 'rmul.gazebo_backend'}.isdisjoint(sys.modules)
"""
    subprocess.run([sys.executable, '-B', '-c', code], cwd=ROOT, check=True, timeout=30)


def test_old_imports_share_classes():
    from scripts.rmul_team_env import TeamEnv, TeamPolicy
    from scripts.sim_rmul_3v3 import Arena
    from learning.team_env import TeamEnv as Environment
    from rmul.arena import Arena as Simulator
    from rmul.team_policy import TeamPolicy as Policy

    assert (TeamEnv, TeamPolicy, Arena) == (Environment, Policy, Simulator)


def test_original_3v3_command_from_external_directory(tmp_path):
    output = tmp_path / 'match'
    subprocess.run([sys.executable, '-B', str(ROOT / 'scripts/sim_rmul_3v3.py'),
                    '--duration', '1', '--seed', '27', '--output', str(output)],
                   cwd=tmp_path, env={k: v for k, v in os.environ.items() if k != 'PYTHONPATH'},
                   check=True, timeout=30)
    for filename in ('match_report.json', 'frames.jsonl', 'replay.html'):
        assert (output / filename).stat().st_size > 0
