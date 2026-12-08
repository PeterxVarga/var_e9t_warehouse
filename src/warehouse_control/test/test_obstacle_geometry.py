import math

import pytest

from warehouse_control.obstacle_geometry import (
    aligned_pose, corridor_hits, project, scan_points, segment_distance,
)


def valid(ranges):
    return scan_points(ranges, -math.pi, math.pi, 2*math.pi/359, .08, 8.)


def test_full_circle_scan_projects_finite_returns():
    r = [math.inf]*360
    r[0] = 2.
    r[-1] = 2.
    assert len(valid(r)) == 2
    assert valid(r)[0] == pytest.approx((-2., 0.))


@pytest.mark.parametrize('bad', [float('nan'), -math.inf, 0., .079, 8.01])
def test_bad_returns_fail_closed(bad):
    r = [2.]*360
    r[37] = bad
    with pytest.raises(ValueError):
        valid(r)


def test_missing_returns_or_partial_scan_rejected():
    with pytest.raises(ValueError):
        valid([math.inf]*360)
    with pytest.raises(ValueError):
        scan_points([2.]*180, -1.5, 1.5, 3/179, .08, 8.)


def test_map_shelf_clearance_and_blocking_box():
    a, b = (0.,0.), (2.,0.)
    shelf = [(x,.60) for x in (0.,.5,1.,1.5,2.)]
    box = [(1., -.20), (1.,.20)]
    assert corridor_hits(shelf,a,b) == 0
    assert corridor_hits(shelf+box,a,b) == 2
    assert corridor_hits(box,(.4,0.),a) == 0
    assert corridor_hits(box,(.7,0.),a) == 2


def test_endpoint_and_rotation_footprint_are_included():
    assert corridor_hits([(0.,.39)],(0.,0.),(2.,0.)) == 1
    assert corridor_hits([(0.,.41)],(0.,0.),(0.,0.)) == 0
    assert segment_distance((1.,1.),(0.,0.),(2.,0.)) == 1.


def test_scan_pose_rotation_and_timestamp_alignment():
    points = project(((1.,0.),(0.,1.)), (2.,3.,math.pi/2))
    assert points[0] == pytest.approx((2.,4.))
    assert points[1] == pytest.approx((1.,3.))
    h = [(100_000_000,(0.,0.,0.)),(150_000_000,(1.,0.,0.))]
    assert aligned_pose(h,142_000_000) == (1.,0.,0.)
    assert aligned_pose(h,300_000_000) is None
