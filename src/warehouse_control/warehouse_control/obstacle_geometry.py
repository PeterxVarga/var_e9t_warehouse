"""Planar, ROS-independent geometry for the opt-in LiDAR supervisor."""

from math import cos, hypot, inf, isfinite, pi, sin

# The existing sampled physical validator uses a 0.3202 m radius.
# Use a larger corridor here; this is a simulation-only low-speed guard,
# not a certified stopping-distance or hardware safety calculation.
CLEARANCE = 0.40
SCAN_FRAME = 'warehouse_robot/base_link/lidar'
MAX_SCAN_AGE_NS = 400_000_000
MAX_SCAN_WALL_AGE = 0.7
MAX_POSE_SKEW_NS = 75_000_000


def scan_points(ranges, angle_min, angle_max, increment, range_min, range_max):
    """Validate a full-circle scan and return finite planar returns.

    +inf is the standard no-return representation; NaN, -inf and
    out-of-range values are unknown, not free space, and reject the scan.
    """
    if (not all(isfinite(x) for x in
                (angle_min, angle_max, increment, range_min, range_max))
            or not 180 <= len(ranges) <= 1440
            or not 0 < increment <= 0.035
            or not 0 < range_min <= 0.1
            or not range_max >= 3.0
            or abs((angle_max - angle_min) - 2*pi) > 0.04
            or abs(angle_min + (len(ranges)-1)*increment - angle_max) > 0.02):
        raise ValueError('invalid full-circle scan geometry')
    points = []
    for i, r in enumerate(ranges):
        if r == inf:
            continue
        if not isfinite(r) or not range_min <= r <= range_max:
            raise ValueError('unknown or invalid LiDAR return')
        angle = angle_min + increment*i
        points.append((r*cos(angle), r*sin(angle)))
    if not points:
        raise ValueError('scan has no finite observations in enclosed warehouse')
    return tuple(points)


def project(points, pose):
    """Transform planar scan points (m) into odom using the aligned pose (m, m, rad).

    The simulated LiDAR has no horizontal offset or yaw relative to the base.
    """
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return tuple((x+c*a-s*b, y+s*a+c*b) for a,b in points)


def segment_distance(p, a, b):
    """Return Euclidean point-to-segment distance in metres, including a zero-length segment."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    length_sq = dx*dx + dy*dy
    t = (max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length_sq))
         if length_sq else 0.)
    return hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def corridor_hits(points, a, b, clearance=CLEARANCE):
    """Conservative capsule around the intended center-line segment."""
    return sum(segment_distance(p,a,b) <= clearance for p in points)


def aligned_pose(history, stamp):
    """Select an odometry sample close to the scan acquisition time."""
    if not history:
        return None
    t, pose = min(history, key=lambda entry: abs(entry[0]-stamp))
    return pose if abs(t-stamp) <= MAX_POSE_SKEW_NS else None
