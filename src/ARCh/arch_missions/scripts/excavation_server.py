#!/usr/bin/env python3
"""DUMMY excavation subsystem - serves rover_interfaces/action/Excavate.

    ros2 run arch_missions excavation_server.py

Stands in for the real excavation mechanism so the Task 12 mission can run end
to end: it does not move anything, it only walks through the phases of a dig
or a dump in (sim) time, with feedback, and keeps track of the regolith the
rover is "holding".

REPLACING IT: write the real mechanism driver as an action server named
`excavate` with the same action type, and launch it instead of this one
(task12_autonomy.launch.py excavation:=real ... or just do not start this node).
The mission behaviour tree does not change.

    DIG   lowering -> digging (volume rises) -> lifting      success when held >= target
    DUMP  positioning -> dumping (volume falls) -> stowed     result = volume released
    STOW  stowing                                             always succeeds
"""
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rover_interfaces.action import Excavate


class DummyExcavation(Node):
    def __init__(self):
        super().__init__('excavation_server')
        p = self.declare_parameter
        self.dig_rate = float(p('dig_rate_cm3_s', 150.0).value)     # regolith per second
        self.capacity = float(p('capacity_cm3', 4000.0).value)      # bucket / bin size
        self.default_target = float(p('default_target_cm3', 2500.0).value)
        self.move_s = float(p('move_time_s', 3.0).value)            # lower / lift / position
        self.dump_s = float(p('dump_time_s', 5.0).value)
        self.fail_every = int(p('fail_every_nth_dig', 0).value)    # >0: test recovery paths
        self.held = 0.0
        self.digs = 0
        ActionServer(self, Excavate, 'excavate', self.execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())
        self.get_logger().info('DUMMY excavation server ready on /excavate '
                               '(replace with the real mechanism driver)')

    def _wait(self, gh, seconds, fb, phase, start=None, end=None):
        """Sleep `seconds` of node time, sending feedback; False if cancelled."""
        t0 = self.get_clock().now().nanoseconds * 1e-9
        while True:
            t = self.get_clock().now().nanoseconds * 1e-9 - t0
            if gh.is_cancel_requested:
                return False
            k = min(1.0, t / max(seconds, 1e-3))
            fb.phase = phase
            if start is not None:
                self.held = start + (end - start) * k
            fb.volume_cm3 = float(self.held)
            fb.progress = float(k)
            gh.publish_feedback(fb)
            if k >= 1.0:
                return True
            time.sleep(0.1)

    def execute(self, gh):
        g = gh.request
        fb = Excavate.Feedback()
        res = Excavate.Result()
        if g.mode == Excavate.Goal.DIG:
            self.digs += 1
            target = g.target_volume_cm3 or self.default_target
            target = min(target, self.capacity)
            dig_s = max(0.0, (target - self.held) / self.dig_rate)
            self.get_logger().info(f'DIG: target {target:.0f} cm3 (~{2 * self.move_s + dig_s:.0f} s)')
            if self.fail_every and self.digs % self.fail_every == 0:
                ok = self._wait(gh, self.move_s, fb, 'lowering')
                res.success, res.volume_cm3 = False, float(self.held)
                res.message = 'simulated dig failure (fail_every_nth_dig)'
                gh.abort()
                return res
            ok = (self._wait(gh, self.move_s, fb, 'lowering')
                  and self._wait(gh, dig_s, fb, 'digging', self.held, target)
                  and self._wait(gh, self.move_s, fb, 'lifting'))
            res.volume_cm3 = float(self.held)
            res.success = ok
            res.message = 'holding regolith above the surface' if ok else 'cancelled'
        elif g.mode == Excavate.Goal.DUMP:
            had = self.held
            self.get_logger().info(f'DUMP: releasing {had:.0f} cm3')
            ok = (self._wait(gh, self.move_s, fb, 'positioning')
                  and self._wait(gh, self.dump_s, fb, 'dumping', had, 0.0)
                  and self._wait(gh, self.move_s, fb, 'stowed'))
            res.volume_cm3 = float(had - self.held)
            res.success = ok and had > 0.0
            res.message = 'dumped' if res.success else ('nothing to dump' if ok else 'cancelled')
        else:
            ok = self._wait(gh, self.move_s, fb, 'stowing')
            res.success, res.volume_cm3, res.message = ok, float(self.held), 'stowed'
        if gh.is_cancel_requested:
            gh.canceled()
        elif res.success:
            gh.succeed()
        else:
            gh.abort()
        return res


def main():
    rclpy.init()
    node = DummyExcavation()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
