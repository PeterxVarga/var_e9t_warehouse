#!/usr/bin/env python3
"""Exercise real Fortress LiDAR and automatic closures in an isolated container.

The observer never commands the robot or calls pause/resume. In mid_edge,
Gazebo receives a physical test object while the robot is moving. World
poses are used solely for fixture timing and independent validation.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from validate_route_following import Trial, RADIUS, distance
from warehouse_planning.roadmap import Bounds, segment_intersects


CASES = ('normal', 'detour', 'unreachable', 'mid_edge', 'scan_loss', 'recovery_scan_loss')


class AutonomyTrial(Trial):
    def __init__(self, case, output, timeout):
        super().__init__(case, output, timeout)
        self.scans = 0
        self.states = []
        self.frames = set()
        self.closures = []
        self.fixture_time = 0.
        self.launch = None
        self.suspended = None
        self.node.create_subscription(LaserScan, '/warehouse/scan',
                                      self.on_scan, qos_profile_sensor_data)
        transient = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, '/warehouse/autonomy_state',
                                      lambda m: self.states.append((self.sim_time, m.data)), transient)
        self.node.create_subscription(TFMessage, '/tf_static', self.on_tf, transient)
        self.node.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.node.create_subscription(MarkerArray, '/warehouse/mission_plan_markers',
                                      self.on_markers, transient)

    def on_scan(self, msg):
        self.scans += 1
        assert msg.header.frame_id == 'warehouse_robot/base_link/lidar'
        assert len(msg.ranges) == 360

    def on_tf(self, msg):
        self.frames.update((t.header.frame_id, t.child_frame_id) for t in msg.transforms)

    def on_markers(self, msg):
        for marker in msg.markers:
            if marker.ns == 'accepted_closures':
                self.closures.append([(p.x, p.y) for p in marker.points])

    def wait_state(self, prefix, timeout=60):
        self.until(lambda: any(s.startswith(prefix) for _,s in self.states)
                   or (not prefix.startswith('FAULT:') and 'FAULT:' in self.text()),
                   timeout=timeout)
        assert any(s.startswith(prefix) for _,s in self.states), self.states

    def spawn_mid_edge(self):
        # The first pickup is already complete and return to the depot has
        # started. The physical object is not in the planner map.
        self.until(lambda: 'Pickup request 1 r1c0 simulated service completed' in self.text()
                   or 'FAULT:' in self.text(), timeout=120)
        assert 'Pickup request 1 r1c0 simulated service completed' in self.text()
        self.until(lambda: self.physical[-1][2] < -1.18 or 'FAULT:' in self.text(), timeout=30)
        assert -1.28 < self.physical[-1][2] < -1.18, self.physical[-1]
        sdf = """<sdf version='1.8'><model name='unexpected_mid_edge_box'>
          <static>true</static><pose>-4 -2 0.35 0 0 0</pose><link name='body'>
          <collision name='collision'><geometry><box><size>0.5 0.5 0.7</size></box></geometry></collision>
          <visual name='visual'><geometry><box><size>0.5 0.5 0.7</size></box></geometry></visual>
          </link></model></sdf>"""
        self.fixture_time = self.physical[-1][0]
        result = subprocess.run(['ign','service','-s','/world/warehouse/create',
                                 '--reqtype','ignition.msgs.EntityFactory',
                                 '--reptype','ignition.msgs.Boolean','--timeout','5000',
                                 '--req','sdf: '+json.dumps(sdf)],
                                env=self.env, text=True, capture_output=True, timeout=10)
        assert result.returncode == 0 and 'data: true' in result.stdout, result.stdout+result.stderr
        self.result['fixture_spawn_sim'] = self.fixture_time

    def lose_scan(self):
        self.until(lambda: self.physical[-1][1] > -3.86 or 'FAULT:' in self.text(), timeout=45)
        assert self.physical[-1][1] > -3.86
        self.suspend_scan_bridge()

    def suspend_scan_bridge(self):
        # Only the dedicated LiDAR bridge in this disposable container.
        pids = []
        for pid in Path('/proc').iterdir():
            if not pid.name.isdigit():
                continue
            try:
                args = (pid/'cmdline').read_bytes().split(b'\0')
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
            if (args and args[0].endswith(b'/parameter_bridge')
                    and b'/warehouse/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' in args):
                pids.append(int(pid.name))
        assert len(pids)==1, pids
        self.suspended = pids[0]
        self.result['scan_loss_sim'] = self.sim_time
        os.kill(self.suspended, signal.SIGSTOP)

    def check_fixture_clearance(self):
        fixtures = []
        if self.case in ('detour','unreachable','mid_edge','recovery_scan_loss'):
            fixtures.append((-4., -2.))
        if self.case == 'unreachable':
            fixtures.append((-3., -3.))
        samples = [p for p in self.physical if p[0] >= self.fixture_time]
        inflated = .25 + RADIUS
        bounds = [Bounds('unexpected_box', x-inflated,x+inflated,y-inflated,y+inflated)
                  for x,y in fixtures]
        collisions = [(a[0], b[0], box.name)
                      for a,b in zip(samples,samples[1:]) for box in bounds
                      if segment_intersects(a[1:3],b[1:3],box)]
        assert not collisions, collisions[:10]
        # Independent sampled separation from physical box surfaces.
        if fixtures:
            self.result['min_box_center_distance_m'] = min(
                distance(p[1:3], f) for p in samples for f in fixtures)
        self.result['unexpected_fixture_collision_count'] = len(collisions)

    def execute(self):
        self.result = {'case':self.case}
        fixture = self.case if self.case in ('detour','unreachable') else 'none'
        pickups = '["r0c1"]' if self.case in ('normal','scan_loss') else '["r1c0"]'
        self.launch = self.start('controller', [
            'ros2','launch','warehouse_control','warehouse_demo.launch.py',
            'headless:=true','rviz:=false','lidar:=true',
            'obstacle_case:='+fixture,'pickup_nodes:='+pickups])
        pose_proc = self.start('pose_transport',['ign','topic','-t',
            '/world/warehouse/dynamic_pose/info','-e','--json-output'],pipe=True)
        threading.Thread(target=self.poses,args=(pose_proc,),daemon=True).start()
        self.until(lambda: len(self.physical)>=10 and len(self.odom)>=5 and self.scans>=5,
                   timeout=90)
        assert distance(self.physical[0][1:3], (-4.,-3.)) < .1, self.physical[0]
        self.until(lambda: self.node.count_publishers('/warehouse/cmd_vel')==1, timeout=15)
        self.until(lambda: {('world','odom'),('odom','warehouse_robot/base_link'),
                            ('warehouse_robot/base_link','warehouse_robot/base_link/lidar')}
                   <= self.frames, timeout=20)
        if self.case in ('mid_edge', 'recovery_scan_loss'):
            self.spawn_mid_edge()
            self.wait_state('RECOVERING', 30)
            if self.case == 'recovery_scan_loss':
                # Confirm that the real controller has begun recovery motion
                # before interrupting only the isolated sensor bridge.
                recovering = next(t for t,s in self.states if s.startswith('RECOVERING'))
                self.until(lambda: any(c[0] >= recovering and c[2:] != (0.,0.)
                                       for c in self.commands), timeout=5)
                self.result['recovery_motion_confirmed'] = True
                self.suspend_scan_bridge()
            else:
                self.wait_state('REPLANNED', 60)
        elif self.case == 'scan_loss':
            self.lose_scan()
        elif self.case == 'detour':
            self.wait_state('BLOCKED: r0c0 r1c0',30)
            self.wait_state('REPLANNED',30)
        elif self.case == 'unreachable':
            self.wait_state('HOLD: Resume unavailable:',50)
        if self.case in ('scan_loss', 'recovery_scan_loss'):
            self.wait_state('FAULT: LiDAR or scan-aligned odometry stale/unavailable', 10)
            self.until(lambda: 'FAULT:' in self.text(), timeout=5)
            # Restore transport after the latched fault. Fresh scans must not
            # restart the robot; verify_stop measures continued physical rest.
            self.until(lambda: self.commands and self.commands[-1][2:] == (0.,0.), timeout=5)
            after_stop = len(self.commands)
            count = self.scans
            os.kill(self.suspended, signal.SIGCONT)
            self.suspended = None
            self.until(lambda: self.scans > count + 2, timeout=15)
            self.result['scan_restored_after_fault'] = True
            if self.case == 'recovery_scan_loss':
                self.result['post_fault_nonzero_commands'] = sum(
                    c[2:] != (0.,0.) for c in self.commands[after_stop:])
                assert self.result['post_fault_nonzero_commands'] == 0, 'recovery restarted after fault'
        elif self.case == 'unreachable':
            assert any('unreachable' in s for _,s in self.states if s.startswith('HOLD:'))
            assert 'FAULT:' not in self.text()
            assert 'AUTONOMY BLOCKED: r0c0 r1c0' in self.text()
            assert 'AUTONOMY BLOCKED: r0c0 r0c1' in self.text()
        else:
            self.until(lambda: 'REACHED:' in self.text() or 'FAULT:' in self.text(),timeout=700)
            assert 'REACHED:' in self.text() and 'FAULT:' not in self.text(), self.states
            assert 'Pickup request 1 ' in self.text() and 'simulated service completed' in self.text()
            assert len(re.findall(r'Pickup request \d+ \w+ simulated service completed',self.text()))==1
            if self.case == 'normal':
                assert not any(s.startswith('BLOCKED') for _,s in self.states)
            else:
                assert 'AUTONOMY BLOCKED: r0c0 r1c0' in self.text()
                assert self.closures and [(0.,0.),(0.,2.)] in self.closures, self.closures
        try:
            self.result['stop'] = self.verify_stop(self.sim_time)
        finally:
            # Preserve the command count even if the physical-rest check fails.
            if self.case == 'recovery_scan_loss':
                self.result['post_fault_nonzero_commands'] = sum(
                    c[2:] != (0.,0.) for c in self.commands[after_stop:])
        if self.case == 'recovery_scan_loss':
            assert self.result['post_fault_nonzero_commands'] == 0, 'recovery restarted after fault'
            assert not any(s.startswith('REPLANNED') for _,s in self.states)
        self.check_fixture_clearance()
        if self.case in ('normal','detour','mid_edge'):
            self.result['depot_error_m'] = distance(self.physical[-1][1:3],(-4.,-3.))
            assert self.result['depot_error_m'] <= .1
        if self.case == 'unreachable':
            assert not any(s.startswith('RECOVERING') for _,s in self.states)
            assert distance(self.physical[-1][1:3],(-4.,-3.)) <= .1
            assert 'simulated service completed' not in self.text()
        self.result.update(passed=True, states=self.states, scan_samples=self.scans,
                           tf_frames=sorted(self.frames), single_velocity_publisher=True)
        return self.result

    def close(self):
        if self.suspended is not None:
            try: os.kill(self.suspended, signal.SIGCONT)
            except ProcessLookupError: pass
        if self.launch is not None and self.launch.poll() is None:
            os.killpg(self.launch.pid,signal.SIGINT)
            try:self.launch.wait(timeout=20)
            except subprocess.TimeoutExpired:pass
        super().close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=CASES,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    rclpy.init()
    trial=AutonomyTrial(args.case,args.output,850)
    try:
        result=trial.execute()
    except Exception as exc:
        import traceback
        traceback.print_exc()
        result=dict(trial.result,case=args.case,passed=False,error=repr(exc),
                    states=trial.states,scan_samples=trial.scans)
    finally:
        trial.close()
        rclpy.shutdown()
    result['launch_exit']=trial.launch.returncode if trial.launch is not None else None
    result['passed']=bool(result['passed'] and result['launch_exit']==0)
    (args.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
