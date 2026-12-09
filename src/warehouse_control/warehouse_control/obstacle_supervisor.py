"""Optional LiDAR-driven closure and guarded return-to-node supervisor.

Runs inside the mission controller's mutually exclusive callback group.
It never publishes an independent velocity command or reads simulator truth.
"""
from collections import deque
from math import cos, sin
import time

from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from warehouse_control.control import goal_command
from warehouse_control.obstacle_geometry import (
    SCAN_FRAME, MAX_SCAN_AGE_NS, MAX_SCAN_WALL_AGE,
    aligned_pose, corridor_hits, project, scan_points, segment_distance,
)

ZERO = (0., 0., False)
BASE_FRAME = 'warehouse_robot/base_link'


class ObstacleSupervisor:
    """Guard the mission controller with fresh scans and persistent detected closures.

    Use the controller callback group and its sole velocity publisher. Recovery
    returns to a known graph node before atomic replanning.
    """
    def __init__(self, node):
        self.node = node
        self.history = deque(maxlen=200)
        self.scans = deque(maxlen=8)
        self.last_scan_stamp = None
        self.scan_error = None
        self.last_alignment_failure = "no scan yet"
        self.pending = None  # (edge, source node)
        self.detected = set()
        self.moving = False
        self.held = False
        self.status = None
        self.start_wall = time.monotonic()
        self.state_pub = node.create_publisher(
            String, '/warehouse/autonomy_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sub = node.create_subscription(
            LaserScan, '/warehouse/scan', self.on_scan, qos_profile_sensor_data)
        self.tf = TransformBroadcaster(node)
        self.static_tf = StaticTransformBroadcaster(node)
        tr = node.transform
        self.static_tf.sendTransform([
            self.transform('world', 'odom', tr.x, tr.y, 0., tr.yaw),
            self.transform(BASE_FRAME, SCAN_FRAME, 0., 0., 0.14, 0.),
        ])
        self.report('WAIT_SCAN')

    def transform(self, parent, child, x, y, z, yaw, stamp=None):
        """Build a planar-yaw TF message with translation in metres and the supplied stamp."""
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = stamp if stamp is not None else self.node.get_clock().now().to_msg()
        msg.transform.translation.x, msg.transform.translation.y = x, y
        msg.transform.translation.z = z
        msg.transform.rotation.z, msg.transform.rotation.w = sin(yaw/2), cos(yaw/2)
        return msg

    def observe_odom(self, msg):
        """Buffer accepted source-stamped odometry and publish the odom-to-base transform."""
        n = self.node
        self.history.append((n.stamp, n.pose))
        x, y, yaw = n.pose
        self.tf.sendTransform(self.transform('odom', BASE_FRAME, x, y, 0.16, yaw,
                                             msg.header.stamp))

    def report(self, state, detail=''):
        """Publish and log autonomy state changes without repeating unchanged status."""
        value = state + (': ' + detail if detail else '')
        if value != self.status:
            self.status = value
            self.state_pub.publish(String(data=value))
            self.node.get_logger().info('AUTONOMY ' + value)

    def on_scan(self, msg):
        """Accept advancing full-circle scans; stop on invalid input and fault once started."""
        if self.node.state in ('REACHED', 'FAULT'):
            return
        try:
            if (msg.header.frame_id != SCAN_FRAME or msg.header.stamp.sec < 0
                    or not 0 <= msg.header.stamp.nanosec < 1_000_000_000):
                raise ValueError('unexpected LiDAR frame or timestamp')
            stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
            if self.last_scan_stamp is not None and stamp <= self.last_scan_stamp:
                # Duplicate observations do not refresh the watchdog.
                if stamp < self.last_scan_stamp:
                    raise ValueError('LiDAR time moved backwards')
                return
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_max,
                                 msg.angle_increment, msg.range_min, msg.range_max)
            self.scans.append((stamp, time.monotonic(), points))
            self.last_scan_stamp = stamp
            self.scan_error = None
        except ValueError as exc:
            self.scan_error = str(exc)
            self.node.publish_stop()
            if self.node.mission.started:
                self.report('FAULT', self.scan_error)
                self.node.transition('FAULT', self.scan_error)

    def points(self):
        """Return fresh scan points projected into odom, or None if no aligned scan is usable.

        Check ROS acquisition age, wall receipt age and nearest odometry timestamp.
        """
        if self.scan_error:
            self.last_alignment_failure = self.scan_error
            return None
        now = self.node.last_clock
        wall_now = time.monotonic()
        if now is None:
            self.last_alignment_failure = 'no ROS clock'
            return None
        if not self.scans:
            self.last_alignment_failure = 'no scan received'
            return None
        # The newest sensor callback may precede its odometry callback.
        # Fall back only to a still-fresh, timestamp-aligned observation.
        for stamp, wall, points in reversed(self.scans):
            if (not -50_000_000 <= now-stamp <= MAX_SCAN_AGE_NS
                    or not 0 <= wall_now-wall <= MAX_SCAN_WALL_AGE):
                continue
            pose = aligned_pose(self.history, stamp)
            if pose is not None:
                return project(points, pose)
        stamp, wall, _ = self.scans[-1]
        skew = (min(abs(t-stamp) for t, _ in self.history)/1e6
                if self.history else float('inf'))
        self.last_alignment_failure = (
            f'latest scan ROS age={(now-stamp)/1e6:.1f} ms, '
            f'wall age={(wall_now-wall)*1000:.1f} ms, '
            f'nearest odometry skew={skew:.1f} ms, '
            f'buffered scans={len(self.scans)}')
        return None

    def cancel(self):
        # An explicit manual pause always wins, including during recovery.
        """Cancel automatic recovery for a manual pause without forgetting detected closures."""
        self.pending = None
        self.moving = False
        self.held = False
        self.report('MANUAL_PAUSE')

    def manual_resume_allowed(self):
        """Check only the pending-recovery and scan gates; other resume checks remain in the controller."""
        return self.pending is None and self.points() is not None

    def merged_closures(self, edges):
        """Return sorted, undirected closures including all previously detected edges."""
        return tuple(sorted(set(tuple(sorted(e)) for e in edges) | self.detected))

    def before_command(self, pose):
        """Return a velocity override or None to permit normal mission processing.

        Stop on invalid coverage or ambiguous hits; classify blocked graph edges
        only when the nominal corridor has at least two returns.
        """
        n = self.node
        points = self.points()
        if points is None:
            # At startup no command may move the robot before a valid scan.
            # Once moving/started, missing or invalid coverage latches FAULT.
            if n.mission.started or time.monotonic()-self.start_wall > 30:
                reason = self.scan_error or 'LiDAR or scan-aligned odometry stale/unavailable'
                n.get_logger().warning('LiDAR freshness detail: ' + self.last_alignment_failure)
                self.report('FAULT', reason)
                n.transition('FAULT', reason)
            else:
                self.report('WAIT_SCAN')
            return ZERO
        if self.pending is not None:
            return self.recover_or_replan(points, pose)
        if n.mission.state == 'PAUSED':
            return None  # legacy paused timestamp processing
        route = n.mission.route
        if route is None:
            return None
        if route.reached:
            # Service can command a corrective motion after pose drift.
            if corridor_hits(points, pose[:2], route.points[-1]):
                self.report('FAULT', 'obstruction at service node')
                n.transition('FAULT', 'obstruction at service node')
                return ZERO
            return None
        idx = route.index
        a, b = (route.points[idx-1], route.points[idx]) if idx else (pose[:2], route.points[idx])
        hits = corridor_hits(points, a, b)
        if not hits and corridor_hits(points, pose[:2], b):
            # The live center line can differ from the nominal edge when
            # correcting a pose error. Stop without inventing a graph closure.
            reason = 'obstruction outside nominal graph corridor'
            self.report('FAULT', reason)
            n.transition('FAULT', reason)
            return ZERO
        if hits:
            if idx == 0:
                # Not on an identified graph edge; never guess a closure.
                self.report('FAULT', 'obstruction at current node')
                n.transition('FAULT', 'obstruction at current node')
                return ZERO
            edge = tuple(sorted((route.nodes[idx-1], route.nodes[idx])))
            source = route.nodes[idx-1]
            # One point is enough to stop; a second return is needed to
            # classify the segment as blocked. No motion during ambiguity.
            if hits < 2:
                self.report('WAIT_CONFIRM', str(edge))
                return ZERO
            response = n.on_pause(None, Trigger.Response())
            if not response.success:
                n.transition('FAULT', response.message)
                return ZERO
            self.detected.add(edge)
            self.pending = (edge, source)
            self.report('BLOCKED', f'{edge[0]} {edge[1]}')
            return ZERO
        self.report('TRACKING')
        return None

    def recover_or_replan(self, points, pose):
        """Guard a return along the prior edge, then replan from its source node.

        Require sampled rest and clear corridors; limit forward speed to 0.10 m/s.
        Hold on invalid geometry or a rejected plan rather than guessing a route.
        """
        n = self.node
        if self.held:
            return ZERO
        edge, source = self.pending
        graph = n.mission.validated_graph
        target = n.transform.world_to_odom(graph.nodes[source])
        other = next(v for v in edge if v != source)
        other_point = n.transform.world_to_odom(graph.nodes[other])
        # Return only along the previously followed segment, not a shortcut.
        if segment_distance(pose[:2], target, other_point) > 0.15:
            self.held = True
            self.moving = False
            n.rest_samples.clear()
            n.transition('PAUSED', 'pose outside recovery corridor')
            self.report('HOLD', 'pose outside recovery corridor')
            return ZERO
        linear, angular, arrived = goal_command(*pose, *target, n.config)
        if not arrived:
            if corridor_hits(points, pose[:2], target):
                if self.moving:
                    self.moving = False
                    n.rest_samples.clear()
                    n.transition('PAUSED', 'recovery corridor obstructed')
                self.report('HOLD', 'recovery corridor obstructed')
                return ZERO
            if not self.moving:
                try:
                    n._check_rest(n.last_clock, time.monotonic())
                except ValueError:
                    return ZERO
                self.moving = True
                n.rest_samples.clear()
                n.transition('RECOVERING', 'return to prior graph node')
                self.report('RECOVERING', source)
            # Turn then drive forwards through the scan-checked corridor.
            return min(linear, 0.10), angular, False
        if self.moving:
            self.moving = False
            n.rest_samples.clear()
            n.transition('PAUSED', 'recovery node reached; verify rest')
            self.report('REPLAN_WAIT_REST', source)
            return ZERO
        # The same rest, timestamp and atomic plan gates as the manual API.
        if corridor_hits(points, pose[:2], pose[:2]):
            self.report('HOLD', 'restart footprint obstructed')
            return ZERO
        try:
            n._check_rest(n.last_clock, time.monotonic())
        except ValueError:
            return ZERO
        closures = self.merged_closures(n.accepted_closures)
        response = n._resume(source, closures, Trigger.Response())
        if response.success:
            self.pending = None
            self.report('REPLANNED', f'{source}; closures={closures}')
        elif 'strictly newer feedback and clock timestamps' not in response.message:
            # No viable route (or another failed gate): no guessed continuation.
            self.held = True
            self.report('HOLD', response.message)
        return ZERO
