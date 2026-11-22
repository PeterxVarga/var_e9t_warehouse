#!/usr/bin/env python3
"""Interactive operator helper for an already running integrated warehouse demo.

Watch the existing mission-controller /rosout event, pause the first completed
r1c0 pickup, and require explicit human entry of the logical closure before
resuming. Reuses the existing pause/resume ROS services and their safety gates.
Never starts a second controller, changes a route or infers an obstacle.
"""

import argparse
from math import isfinite
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import Log
from std_srvs.srv import Trigger
from warehouse_interfaces.msg import ClosedEdge
from warehouse_interfaces.srv import ResumeMissionWithClosures


FIRST_COMPLETED = 'Pickup request 1 r1c0 simulated service completed'
SECOND_COMPLETED = 'Pickup request 2 r1c0 simulated service completed'
EXPECTED_CLOSURE = ('r0c0', 'r1c0')


def positive_seconds(value):
    try:
        seconds = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError('Timeout must be a positive finite number') from exc
    if not isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError('Timeout must be a positive finite number')
    return seconds


def parse_closure(raw):
    """Require manual entry of the only closure exercised by this demo."""
    parts = tuple(raw.split())
    if parts not in (EXPECTED_CLOSURE, EXPECTED_CLOSURE[::-1]):
        raise ValueError('A demóhoz pontosan ezt írd be: r0c0 r1c0')
    return EXPECTED_CLOSURE


class DemoObserver(Node):
    def __init__(self):
        super().__init__('warehouse_demo_operator')
        self.first_completed = False
        self.second_completed = False
        self.pickups_completed = set()
        self.depot = False
        self.reached = False
        self.fault = False
        self.accepted_expected_plan = False
        self.unexpected_plan = False
        self.pause = self.create_client(Trigger, '/warehouse/pause_mission')
        self.resume = self.create_client(
            ResumeMissionWithClosures, '/warehouse/resume_mission_with_closures')
        self.create_subscription(
            Log, '/rosout', self.on_log,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))

    def on_log(self, message):
        if message.name != 'mission_controller':
            return
        line = message.msg
        if FIRST_COMPLETED in line:
            self.first_completed = True
        if SECOND_COMPLETED in line:
            self.second_completed = True
        for request_id in (2, 3):
            if f'Pickup request {request_id} ' in line and 'simulated service completed' in line:
                if request_id not in self.pickups_completed:
                    print(f'[DEMO] Pickup request {request_id} completed', flush=True)
                self.pickups_completed.add(request_id)
        if 'Accepted resume plan:' in line:
            expected = ('remaining_request_ids=(2, 3)' in line
                        and "route=('r1c0', 'r1c1', 'r1c2', 'r1c3', 'r1c4', "
                        "'r0c4', 'r0c3', 'r0c2', 'r0c1', 'r0c0')" in line)
            self.accepted_expected_plan = expected
            self.unexpected_plan = not expected
        if 'Final depot r0c0 reached in odom' in line:
            self.depot = True
            print('[DEMO] Final depot r0c0 reached', flush=True)
        if 'REACHED:' in line:
            self.reached = True
        if 'FAULT:' in line:
            self.fault = True

    def until(self, predicate, timeout, stage):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.fault:
                raise RuntimeError('A küldetésvezérlő FAULT állapotba került')
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.fault:
            raise RuntimeError('A küldetésvezérlő FAULT állapotba került')
        if predicate():
            return
        raise TimeoutError(f'{stage}: nem teljesült {timeout:g} másodpercen belül')

    def service_call(self, client, request, stage):
        future = client.call_async(request)
        self.until(lambda: future.done(), 12, stage)
        response = future.result()
        if response is None:
            raise RuntimeError(f'{stage}: a szolgáltatás nem adott választ')
        return response


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--event-timeout', type=positive_seconds, default=300,
                        help='Wall seconds to observe first pickup completion.')
    parser.add_argument('--finish-timeout', type=positive_seconds, default=900,
                        help='Wall seconds to observe the depot and REACHED.')
    args = parser.parse_args()
    rclpy.init()
    node = DemoObserver()
    try:
        print('[DEMO] Várakozás a demo launchra és a két küldetésszolgáltatásra.',
              flush=True)
        node.until(lambda: node.pause.service_is_ready()
                   and node.resume.service_is_ready(),
                   90, 'Szolgáltatások')
        print('[DEMO] A demó fut. Automatikus pause az 1. r1c0 pickup végén.',
              flush=True)
        node.until(lambda: node.first_completed or node.second_completed,
                   args.event_timeout, 'Első pickup')
        if not node.first_completed or node.second_completed:
            raise RuntimeError('A második pickup már teljesült; indíts friss demót.')
        response = node.service_call(node.pause, Trigger.Request(), 'Pause')
        if not response.success:
            raise RuntimeError(f'Pause elutasítva: {response.message}')
        if node.second_completed:
            raise RuntimeError('A második pickup közben teljesült; indíts friss demót.')
        print(f'[DEMO] PAUSED: {response.message}', flush=True)
        print('[DEMO] A robotnak fizikailag meg kell állnia. '
              'A resume saját maga ellenőrzi a friss, legalább 0,5 s '
              'nyugalmi odometriát.', flush=True)
        print('[DEMO] Nézd meg a megállt robotot és a jelenlegi tervet.', flush=True)
        while True:
            entry = input('[DEMO] Kézi logikai lezárás (írd be: r0c0 r1c0): ')
            try:
                edge = parse_closure(entry)
                break
            except ValueError as exc:
                print(f'[DEMO] {exc}', flush=True)
        request = ResumeMissionWithClosures.Request(
            start_node='r1c0',
            closed_edges=[ClosedEdge(node_a=edge[0], node_b=edge[1])])
        retry_deadline = time.monotonic() + 5
        while True:
            response = node.service_call(node.resume, request, 'Resume')
            if response.success:
                break
            # The existing validator permits this exact timer/odom race only.
            if ('strictly newer feedback and clock timestamps' not in response.message
                    or time.monotonic() >= retry_deadline):
                raise RuntimeError(
                    f'Resume elutasítva: {response.message}. '
                    'A vezérlő PAUSED marad; ellenőrizd a hibát. '
                    'Ne változtasd meg a kezdőcsomópontot.')
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f'[DEMO] RESUMED: {response.message}', flush=True)
        node.until(lambda: node.accepted_expected_plan or node.unexpected_plan,
                   10, 'Elfogadott terv logja')
        if node.unexpected_plan:
            raise RuntimeError('Az elfogadott terv nem a várt (2,3) kérés/kerülő; '
                               'a futást ne mutasd késznek.')
        print('[DEMO] Elfogadott terv: r1c0 -> r1c1 -> r1c2 -> r1c3 -> r1c4 '
              '-> r0c4 -> r0c3 -> r0c2 -> r0c1 -> r0c0', flush=True)
        node.until(lambda: node.reached and node.depot
                   and {2, 3}.issubset(node.pickups_completed),
                   args.finish_timeout, 'Depóba visszatérés')
        print('[DEMO] REACHED: mindhárom eredeti pickup és a depó logja megjelent. '
              'A fizikai/útvonal-gate-eket külön a validátor ellenőrzi.',
              flush=True)
        return 0
    except (RuntimeError, TimeoutError, EOFError, KeyboardInterrupt) as exc:
        print(f'[DEMO] NEM IGAZOLT: {exc}', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
