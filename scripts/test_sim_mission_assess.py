"""Full CAD scoring cannot silently replace missing measured joints with zero."""
import json
from collections import Counter
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from sim_mission_assess import assess, RESOURCES
from kinematic_math import joint_positions


class MissionAssessmentTests(unittest.TestCase):
    def fixture(self, root):
        mission=root/'mission';mission.mkdir()
        target=[2.5,-2.539287641482654,0.]
        result=dict(completed=True,disabled_confirmed=True,failure=None,route=dict(tunnel='east'),
                    stages=[dict(stage=label,exit_code=0) for label in ('approach','passage','goal')]+
                           [dict(stage=label,completed=True) for label in ('entrance','departure','relocalization','navigation_refresh')])
        (mission/'result.json').write_text(json.dumps(result))
        for stage in ('approach','entrance','departure','goal'):
            (mission/(stage+'.json')).write_text(json.dumps(dict(target=target,sim_end_ns=500_000_000)))
        (mission/'passage.json').write_text(json.dumps(dict(passes=[dict(target=target,stamp=.5)])))
        (mission/'relocalization.json').write_text(json.dumps(dict(completed=True,parameter_restored=True)))
        (mission/'navigation_refresh.json').write_text(json.dumps(dict(completed=True,commands=[3,0])))
        (root/'shutdown.json').write_text(json.dumps(dict(shutdown_clean=True,remaining=[],signals=[])))
        (root/'simulation.log').write_text('normal exit')
        cfg=json.loads((RESOURCES/'config/model.json').read_text())
        profile=json.loads((RESOURCES/'config/tunnel_profile.json').read_text())
        joints=joint_positions(cfg,0.,0.,0.,profile['aim_rad'])
        events=[]
        for i in range(21):
            stamp=i*50_000_000
            events.extend([dict(kind='truth',stamp_ns=stamp,pose=dict(position=[target[0],target[1],.18],orientation=[0.,0.,0.,1.])),
                           dict(kind='joint',stamp_ns=stamp,joints=dict(joints)),
                           dict(kind='contact_status',stamp_ns=stamp,contacts=0,complete=True),
                           dict(kind='command',stamp_ns=stamp,velocity=[0.]*6)])
        events.append(dict(kind='footer',reason='duration_reached',counts=dict(Counter(e['kind'] for e in events))))
        return events

    def score(self, root, rows):
        (root/'trajectory.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in rows))
        return assess(root)

    def test_full_measured_envelope(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            report=self.score(root,rows)
            self.assertTrue(report['passed'],report)
            self.assertEqual(report['cad_scored_samples'],21)

    def test_unscored_sensor_rows_still_verify_footer_counts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = self.fixture(root)
            rows.insert(-1, {'kind': 'sensor_imu', 'stamp_ns': 500_000_000,
                             'linear_acceleration_m_s2': [0., 0., 9.8]})
            rows[-1]['counts']['sensor_imu'] = 1
            self.assertTrue(self.score(root, rows)['passed'])
            self.assertIn('recorder_count_mismatch',
                          self.score(root, rows[:-2] + rows[-1:])['reasons'])

    def test_true_side_clearance_must_meet_passage_hard_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = self.fixture(root)
            for clearance_m, passed in ((.001958, False), (.002, True)):
                with self.subTest(clearance_m=clearance_m), patch(
                    'sim_mission_assess.clearance', return_value=clearance_m
                ):
                    report = self.score(root, rows)
                    self.assertEqual(report['minimum_side_margin_m'], clearance_m)
                    self.assertEqual(report['passed'], passed, report)
                    if not passed:
                        self.assertIn('cad_side_margin_below_passage_limit', report['reasons'])

    def test_recovered_smac_failure_cannot_pass_completed_mission(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            (root/'simulation.log').write_text(
                '[SMAC 2D] open set exhausted before goal | iterations=1\nGoal succeeded\nnormal exit')
            report=self.score(root,rows)
            self.assertFalse(report['passed'])
            self.assertEqual(report['smac_open_set_exhausted_count'],1)
            self.assertIn('smac_search_failure_during_mission',report['reasons'])

    def test_requested_extra_navigation_failure_cannot_pass_core_mission(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            (root/'run_config.json').write_text(json.dumps(dict(post_navigation_goals=15)))
            (root/'run_result.json').write_text(json.dumps(dict(mission_exit=0,post_navigation_exit=1)))
            (root/'post_navigation_result.json').write_text(json.dumps(dict(completed=False,failure='goal_failed_or_timed_out',goals=[])))
            report=self.score(root,rows)
            self.assertFalse(report['passed'])
            self.assertIn('post_navigation_not_completed',report['reasons'])

    def test_extra_navigation_requires_count_and_truth_endpoints(self):
        for mode in ('valid','missing_goal','wrong_target','bad_truth_endpoint','cleanup_error'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                root=Path(directory);rows=self.fixture(root)
                target=[2.5,-2.539287641482654,0.]
                goals=[dict(target=target,action_status=4,sim_end_ns=500_000_000)]
                if mode=='missing_goal':goals=[]
                if mode=='wrong_target':goals[0]['target']=[0.,0.,0.]
                if mode=='bad_truth_endpoint':target=[0.,0.,0.];goals[0]['target']=target
                (root/'run_config.json').write_text(json.dumps(dict(post_navigation_goals=1)))
                (root/'run_result.json').write_text(json.dumps(dict(mission_exit=0,post_navigation_exit=0)))
                (root/'post_navigation_targets.json').write_text(json.dumps([target]))
                (root/'post_navigation_result.json').write_text(json.dumps(dict(
                    completed=True,failure=None,goals=goals,final_control_status='disabled',
                    final_control_fresh=True,cleanup_errors=['missing_cancel'] if mode=='cleanup_error' else [])))
                report=self.score(root,rows)
                self.assertEqual(report['passed'],mode=='valid',report)

    def test_missing_relocalization_or_refresh_cannot_pass_endpoints(self):
        for name in ('relocalization','navigation_refresh'):
            with tempfile.TemporaryDirectory() as directory:
                root=Path(directory);rows=self.fixture(root)
                (root/'mission'/(name+'.json')).unlink()
                self.assertFalse(self.score(root,rows)['passed'])

    def test_failed_stage_or_unrestored_gicp_parameter_cannot_pass(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            (root/'mission/relocalization.json').write_text(json.dumps(dict(completed=True,parameter_restored=False)))
            self.assertFalse(self.score(root,rows)['passed'])
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            p=root/'mission/result.json';result=json.loads(p.read_text());result['stages'][0]['exit_code']=1
            p.write_text(json.dumps(result))
            self.assertFalse(self.score(root,rows)['passed'])

    def test_failed_entrance_has_a_verdict_without_passage_file(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            (root/'mission/passage.json').unlink()
            report=self.score(root,rows)
            self.assertFalse(report['passed'])
            self.assertIn('missing_passage_evidence',report['reasons'])

    def test_five_pass_requirement_cannot_be_satisfied_by_one_pass(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            (root/'trajectory.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in rows))
            report=assess(root, expected_passes=5)
            self.assertFalse(report['passed'])
            self.assertIn('required_pass_count_not_met',report['reasons'])

    def test_duplicate_direction_or_time_cannot_satisfy_five_passes(self):
        from sim_mission_assess import passage_sequence_reasons
        rows=[dict(target=[4.2 if i%2==0 else .8,-2.539,0.],stamp=float(i+1)) for i in range(5)]
        self.assertEqual(passage_sequence_reasons(rows,5,2.5),[])
        rows[1]['target'][0]=4.2
        self.assertIn('passage_direction_not_alternating',passage_sequence_reasons(rows,5,2.5))
        rows[1]['target'][0]=.8;rows[2]['stamp']=rows[1]['stamp']
        self.assertIn('passage_time_not_increasing',passage_sequence_reasons(rows,5,2.5))

    def test_missing_joint_stream_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            report=self.score(root,[e for e in rows if e['kind']!='joint'])
            self.assertIn('incomplete_cad_sample_coverage',report['reasons'])

    def test_missing_articulation_is_not_a_zero_angle(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            for row in rows:
                if row['kind']=='joint':row['joints'].pop('pitch1_drive_joint')
            self.assertIn('incomplete_cad_sample_coverage',self.score(root,rows)['reasons'])

    def test_joint_gap_fails_despite_perfect_endpoints(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);rows=self.fixture(root)
            rows=[e for e in rows if not (e['kind']=='joint' and 200_000_000 < e['stamp_ns'] < 800_000_000)]
            self.assertIn('joint:stream_gap_exceeded',self.score(root,rows)['reasons'])


if __name__=='__main__':unittest.main()
