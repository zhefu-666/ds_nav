"""Reject incomplete and corrupted run evidence without ROS or a simulator."""
import copy
from collections import Counter
import math
import unittest
from sim_evidence_gate import evaluate, shutdown_gate


def fixture():
    rows = [dict(kind=kind, stamp_ns=i*50_000_000, contacts=0, complete=True, velocity=[0.]*6,
                 pose=dict(position=[0., 0., .1], orientation=[0., 0., 0., 1.]))
            for i in range(21) for kind in ('truth', 'contact_status', 'command')]
    return rows+[dict(kind='footer',reason='duration_reached',counts=dict(Counter(row['kind'] for row in rows)))]


class EvidenceTests(unittest.TestCase):
    def score(self, rows):
        return evaluate(rows, 0, 1_000_000_000)

    def test_launch_internal_escalation_is_not_hidden_by_supervisor(self):
        report = dict(shutdown_clean=True, remaining=[], signals=[])
        self.assertEqual(shutdown_gate(report, 'normal exit'), [])
        self.assertIn('launch_escalated_shutdown', shutdown_gate(report, "escalating to 'SIGKILL'"))
        self.assertTrue(shutdown_gate({}, ''))

    def test_complete(self):
        self.assertTrue(self.score(fixture())['passed'])

    def test_missing_contacts_fail(self):
        report = self.score([e for e in fixture() if e['kind'] != 'contact_status'])
        self.assertFalse(report['passed'])
        self.assertIn('contact_status:missing_or_insufficient_samples', report['reasons'])

    def test_mid_run_dropout_cannot_pass_from_total_duration(self):
        rows = [e for e in fixture() if not (e['kind'] == 'truth' and 200_000_000 < e['stamp_ns'] < 800_000_000)]
        self.assertIn('truth:stream_gap_exceeded', self.score(rows)['reasons'])

    def test_late_start_and_early_end_fail(self):
        for rows in ([e for e in fixture() if e.get('kind') == 'footer' or e['stamp_ns'] > 200_000_000],
                     [e for e in fixture() if e.get('kind') == 'footer' or e['stamp_ns'] < 800_000_000]):
            self.assertFalse(self.score(rows)['passed'])

    def test_missing_footer_and_removed_rows_fail(self):
        self.assertIn('missing_recorder_footer',self.score(fixture()[:-1])['reasons'])
        rows=fixture();rows.pop(3)
        self.assertIn('recorder_count_mismatch',self.score(rows)['reasons'])

    def test_recorder_error_and_malformed_command_fail(self):
        rows=fixture();rows[-1]['reason']='error'
        self.assertIn('recorder_failed_or_unknown_exit',self.score(rows)['reasons'])
        rows=fixture();rows[2]['velocity']=[]
        self.assertIn('invalid_command',self.score(rows)['reasons'])

    def test_contact_fails(self):
        rows = fixture(); rows[1]['contacts'] = 1
        self.assertIn('body_contact_detected', self.score(rows)['reasons'])

    def test_incomplete_contact_components_fail(self):
        rows = fixture(); rows[1]['complete'] = False
        self.assertIn('incomplete_contact_components', self.score(rows)['reasons'])

    def test_rollback_cannot_be_hidden_by_sorting(self):
        rows = fixture(); rows.append(copy.deepcopy(rows[0]))
        self.assertIn('truth:clock_rollback', self.score(rows)['reasons'])

    def test_nonfinite_truth_and_bad_quaternion_fail(self):
        for p, q in [([math.nan, 0., 0.], [0., 0., 0., 1.]),
                     ([0., 0., 0.], [0., 0., 0., 0.])]:
            rows = fixture(); rows[0]['pose'] = dict(position=p, orientation=q)
            self.assertIn('invalid_truth_pose', self.score(rows)['reasons'])


if __name__ == '__main__':
    unittest.main()
