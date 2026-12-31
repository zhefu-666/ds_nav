"""Record measured articulation and source validity without a running ROS graph."""
import json
import io
from collections import Counter
from unittest.mock import patch
from types import SimpleNamespace
import unittest
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from sim_trajectory_recorder import Recorder


class RecorderEvidenceTests(unittest.TestCase):
    def test_capture_waits_for_every_live_stream(self):
        node=SimpleNamespace(counts=Counter(truth=2,command=2,contact_status=2,joint=2),
                             last_receipts=dict(truth=9.9,command=9.9,contact_status=9.9,joint=9.9),
                             contact_complete=True)
        self.assertTrue(Recorder.capture_ready(node,10.))
        node.counts['command']=0
        self.assertFalse(Recorder.capture_ready(node,10.))
        node.counts['command']=2;node.last_receipts['command']=9.
        self.assertFalse(Recorder.capture_ready(node,10.))
        node.last_receipts['command']=9.9;node.contact_complete=False
        self.assertFalse(Recorder.capture_ready(node,10.))

    def test_preflight_rows_are_preserved_in_separate_stream(self):
        node=SimpleNamespace(stream=io.StringIO(),counts=Counter(metadata=1,truth=1),
                             metadata=dict(kind='metadata',mode='prior'),pending=[],
                             last_receipts={},contact_complete=True,
                             flush_pending=lambda **kwargs:None)
        node.stream.write('{"kind":"metadata"}\n{"kind":"truth"}\n')
        node.write=lambda row:Recorder.write(node,row)
        preflight=node.stream;formal=io.StringIO()
        Recorder.start_capture(node,formal,'preflight.jsonl')
        old=[json.loads(x) for x in preflight.getvalue().splitlines()]
        self.assertEqual([r['kind'] for r in old],['metadata','truth','footer'])
        self.assertEqual(old[-1]['counts'],dict(metadata=1,truth=1))
        self.assertEqual(node.counts,dict(metadata=1))
        self.assertEqual(json.loads(formal.getvalue())['preflight_file'],'preflight.jsonl')

    def test_signal_finishes_inflight_callback_but_does_not_mask_errors(self):
        import signal
        import tempfile
        from pathlib import Path
        import sim_trajectory_recorder as module
        for signo in (signal.SIGINT,signal.SIGTERM):
            for bad_data in (False,True):
                with self.subTest(signal=signo,bad_data=bad_data), tempfile.TemporaryDirectory() as directory:
                    out=Path(directory)/'capture.jsonl';handlers={};completed=[]
                    def make_node(stream,*args):
                        node=SimpleNamespace(counts=Counter(),flush_pending=lambda **kwargs:None,destroy_node=lambda:None)
                        def write(row):
                            stream.write(json.dumps(row)+'\n');node.counts[row['kind']]+=1
                        node.write=write
                        return node
                    def inflight(node,**kwargs):
                        handlers[signo](signo,None)
                        # Simulate the remainder of a conversion/callback after
                        # a signal arrived. It must finish, or keep a real error.
                        if bad_data:raise ValueError('invalid_joint_payload')
                        node.write(dict(kind='joint',stamp_ns=1,joints=dict(yaw1_joint=0.)))
                        completed.append(True)
                    with patch.object(module,'Recorder',side_effect=make_node), \
                         patch.object(module.signal,'signal',side_effect=lambda sig,fn:handlers.__setitem__(sig,fn)), \
                         patch.object(module.rclpy,'init') as init, \
                         patch.object(module.rclpy,'ok',return_value=True), \
                         patch.object(module.rclpy,'spin_once',side_effect=inflight), \
                         patch.object(module.rclpy,'shutdown'), \
                         patch('sys.argv',
                                      ['recorder','--mode','prior','--duration','10','--out',str(out)]):
                        if bad_data:
                            with self.assertRaisesRegex(ValueError,'invalid_joint_payload'):module.main()
                        else:module.main()
                        init.assert_called_once_with(signal_handler_options=module.SignalHandlerOptions.NO)
                    rows=[json.loads(row) for row in out.read_text().splitlines()]
                    self.assertEqual(rows[-1]['reason'],'error' if bad_data else 'interrupted')
                    self.assertEqual(bool(completed),not bad_data)

    def test_joint_measurements_keep_missing_keys_missing(self):
        rows=[];node=SimpleNamespace(recorded_joints={'pitch1_drive_joint','pitch2_joint'},write=rows.append)
        msg=JointState();msg.header.stamp.sec=2;msg.name=['pitch1_drive_joint','roller_wheel_1_0_joint'];msg.position=[.12,9.]
        Recorder.joints(node,msg)
        self.assertEqual(rows[0]['stamp_ns'],2_000_000_000)
        self.assertEqual(rows[0]['joints'],{'pitch1_drive_joint':.12})

    def test_contact_validity_uses_source_simulation_stamp(self):
        rows=[];node=SimpleNamespace(write=rows.append)
        Recorder.contact_status(node,String(data=json.dumps(dict(stamp_ns=123,contacts=0,complete=False,sensors=13,expected_sensors=14))))
        self.assertEqual(rows,[dict(kind='contact_status',stamp_ns=123,contacts=0,complete=False,sensors=13,expected_sensors=14)])


if __name__=='__main__':unittest.main()
