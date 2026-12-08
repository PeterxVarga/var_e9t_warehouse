"""Focused supervisor guards; full transport/physics tests are separate."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
pytest.importorskip('rclpy')

from warehouse_control.control import ControlConfig
from warehouse_control.obstacle_supervisor import ObstacleSupervisor, ZERO


def supervisor(pose=(0., .20, 0.)):
    n = SimpleNamespace(state='TRACKING', mission=SimpleNamespace(
        state='TRACKING', started=True,
        route=SimpleNamespace(points=((0.,0.),(2.,0.)), nodes=('a','b'),
                              index=1, reached=False),
        validated_graph=SimpleNamespace(nodes={'a':(0.,0.),'b':(2.,0.)})),
        transform=SimpleNamespace(world_to_odom=lambda p:p), config=ControlConfig(),
        rest_samples=deque([(1,2,pose,True)]), transition=Mock(), publish_stop=Mock())
    s=ObstacleSupervisor.__new__(ObstacleSupervisor)
    s.node=n; s.pending=None; s.moving=False; s.held=False
    s.report=Mock()
    return s


def test_live_pose_corridor_fault_does_not_invent_graph_closure():
    s=supervisor()
    s.points=lambda: ((.1,.55),)
    assert s.before_command((0.,.20,0.)) == ZERO
    s.node.transition.assert_called_once_with('FAULT','obstruction outside nominal graph corridor')
    assert s.pending is None


def test_recovery_outside_prior_edge_latches_paused_and_clears_rest():
    s=supervisor()
    s.pending=(('a','b'),'a'); s.moving=True
    assert s.recover_or_replan((),(.8,.3,0.)) == ZERO
    assert s.held and not s.moving and not s.node.rest_samples
    s.node.transition.assert_called_once_with('PAUSED','pose outside recovery corridor')


@pytest.mark.parametrize('state',['FAULT','REACHED'])
def test_terminal_state_ignores_later_scan(state):
    s=supervisor(); s.node.state=state
    s.on_scan(None)
    s.node.transition.assert_not_called()
    s.node.publish_stop.assert_not_called()
