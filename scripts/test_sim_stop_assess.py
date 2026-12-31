"""Physical stop verdict must include continuous evidence and zero contact."""
import unittest
from collections import Counter
from sim_stop_assess import assess


def fixture():
    events=[]
    for i in range(101):
        stamp=i*50_000_000
        events.extend([dict(kind='truth',stamp_ns=stamp,pose=dict(position=[2.5,-2.46,.1],orientation=[0.,0.,0.,1.])),
                       dict(kind='contact_status',stamp_ns=stamp,contacts=0,complete=True),
                       dict(kind='command',stamp_ns=stamp,velocity=[.1 if stamp<1_000_000_000 else 0.]+[0.]*5)])
    events.append(dict(kind='footer',reason='duration_reached',counts=dict(Counter(e['kind'] for e in events))))
    mission=dict(sim_stop_request_ns=1_000_000_000,sim_cleanup_ns=1_200_000_000,
                 route=dict(tunnel='east'),disabled_confirmed=True,cancelled=True,completed=False)
    return events,mission,dict(injected_cancel_stage='passage'),dict(shutdown_clean=True,remaining=[],signals=[]),'normal exit'


class StopTests(unittest.TestCase):
    def test_complete_stop_passes(self):
        self.assertTrue(assess(*fixture())['passed'])

    def test_contact_cannot_pass_cancel(self):
        args=list(fixture());args[0][1]['contacts']=1
        self.assertIn('body_contact_detected',assess(*args)['reasons'])

    def test_gap_cannot_be_hidden_by_observation_duration(self):
        args=list(fixture());args[0]=[e for e in args[0] if not (e['kind']=='truth' and 3_500_000_000 < e['stamp_ns'] < 4_500_000_000)]
        self.assertFalse(assess(*args)['passed'])

    def test_cleanup_nan_is_rejected(self):
        args=list(fixture());args[0][-2]['velocity'][0]=float('nan')
        self.assertIn('cleanup_commands_missing_or_nonzero',assess(*args)['reasons'])

    def test_shutdown_escalation_fails(self):
        args=list(fixture());args[-1]="escalating to 'SIGKILL'"
        self.assertFalse(assess(*args)['passed'])

    def test_odometry_failure_preserves_injection_requirement(self):
        args=list(fixture());args[1].update(cancelled=False,failure='odometry_stale')
        args[2]=dict(injected_failure=dict(kind='odometry_publisher_exit'))
        self.assertTrue(assess(*args)['passed'])
        args[2]={}
        self.assertFalse(assess(*args)['passed'])


if __name__=='__main__':unittest.main()
