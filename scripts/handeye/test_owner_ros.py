"""Isolated ROS 2 owner smoke. Never uses production ROS_DOMAIN_ID."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest


class OwnerRosTests(unittest.TestCase):
    def test_stream_move_and_disconnect_hold(self):
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'),'219')
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'),'1')
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        root=Path(os.environ['HANDEYE_WORKSPACE'])
        sys.path.insert(0,str(root/'src/plugin/microros_stm32h723_bridge/scripts'))
        sys.path.insert(0,str(Path(__file__).parent))
        from mock_motor_control_v2 import MockMotorControlV2
        from run import Owner
        rclpy.init(args=['--ros-args','-p','command_topic:=/stm32/joint_commands'])
        peer=MockMotorControlV2(); original=peer.model.status
        peer.model.status=lambda: dict(original(),protocol_version=4)
        executor=SingleThreadedExecutor();executor.add_node(peer)
        threading.Thread(target=executor.spin,daemon=True).start()
        process=None;owner=None
        with tempfile.TemporaryDirectory() as temporary:
            temp=Path(temporary);limits=temp/'limits.json';limits.write_text(json.dumps([[-2.8]*6,[2.8]*6]))
            try:
                process=subprocess.Popen([sys.executable,str(Path(__file__).with_name('posvel_owner.py')),
                    '--socket',str(temp/'owner.sock'),'--log',str(temp/'owner.jsonl'),
                    '--limits',str(limits),'--support-confirmed'],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
                end=time.monotonic()+15
                while time.monotonic()<end and not (temp/'owner.sock').exists():
                    if process.poll() is not None: self.fail(process.stderr.read().decode())
                    time.sleep(.05)
                time.sleep(1)
                owner=Owner(str(temp/'owner.sock'))
                events=[];owner.move([.05,-.05,-.05,.05,0,0],lambda k,**v:events.append(k))
                self.assertIn('arrived',events);owner.hold();status=owner.status()
                self.assertEqual(status['mode'],0)
                self.assertEqual(status['enabled'],63);self.assertLess(status['max_gap'],.075)
                before=peer.model.last_command_sequence;owner.close();owner=None
                time.sleep(1)
                self.assertEqual(peer.model.mode,0)
                self.assertEqual(peer.model.enabled_joint_mask,63)
                self.assertGreater(peer.model.last_command_sequence,before+50,(temp/'owner.jsonl').read_text()[-8000:])
                self.assertEqual(peer.model.fault_code,0)
            finally:
                if owner:owner.close()
                # SIGKILL is solely for this simulated, isolated MCU test owner.
                if process:
                    process.kill();process.wait(timeout=5);process.stderr.close()
                executor.shutdown();peer.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
