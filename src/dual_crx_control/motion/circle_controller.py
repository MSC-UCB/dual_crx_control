#!/usr/bin/env python3
"""Both TCPs draw circles simultaneously with fixed initial orientations."""

from dual_crx_control.motion.cartesian_controller import DualCartesianController, main as run_controller
from dual_crx_control.motion.circular_trajectory import CircularTrajectory
from dual_crx_control.analysis.motion_recording import MotionRecording


class DualCircleController(DualCartesianController):
    CIRCLE_DEFAULTS = dict(radius=0.02, plane='xy', direction='ccw')

    def __init__(self, *, node_name='cartesian_circle',
                 motion_defaults=None, **kwargs):
        timing = {'period': 8., 'cycles': 1}
        timing.update(motion_defaults or {})
        super().__init__(node_name=node_name, motion_defaults=timing, **kwargs)
        parameters = {k: self.declare_parameter(k, v).value for k, v in self.CIRCLE_DEFAULTS.items()}
        radius, plane, direction = (parameters[k] for k in ('radius', 'plane', 'direction'))
        self.circle = CircularTrajectory(radius, self.settings['period'], plane, direction)
        self.recording = MotionRecording(self.circle.axes[0], plane=plane, arms=self.active_arms)

    def trajectory_offset(self, elapsed):
        return self.circle.offset(elapsed, self.settings['cycles'])

    def trajectory_description(self):
        c = self.circle
        return (f'Circle radius={c.radius} m, period={c.period} s/lap, '
                f'world plane={c.plane}, direction={c.direction}; '
                'shared phase, fixed orientation; start lies on the circle perimeter')


def main():
    run_controller(DualCircleController)


if __name__ == '__main__':
    main()
