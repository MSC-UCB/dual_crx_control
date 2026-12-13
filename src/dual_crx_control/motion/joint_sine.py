"""Smooth same-phase joint sine for one or both arms, from the measured joints.

The amplitude ramps up over --ramp-time and back down to 0 over the last
--ramp-time of --duration, so position, velocity and acceleration start and end
at zero and the run ends exactly at its start pose. Use joint_step.py to test
sudden starts and stops.
"""

import argparse
import math

from dual_crx_control.motion.joint_test import (
    JointTestNode, add_common_arguments, arms_label, check_common_arguments, run)
from dual_crx_control.motion.profiles import sine_offset, soft_stop_scale


class JointSine(JointTestNode):
    label = 'joint_sine'
    supports_soft_stop = True

    @property
    def soft_stop_time(self):
        return self.args.ramp_time

    def motion_duration(self):
        return math.inf if self.args.continuous else self.args.duration

    def offset(self, t):
        a = self.args
        value = sine_offset(t, math.radians(a.amplitude_deg), a.period, self.motion_duration(), a.ramp_time)
        return value * soft_stop_scale(t, self.stop_at, a.ramp_time)

    def sends_velocity(self):
        return self.args.send_velocity

    def offset_velocity(self, t):
        # The profile's exact velocity (central difference of offset() with a tiny step),
        # not a difference of the 1/rate samples: no lag and no arrival jitter.
        if not self.args.send_velocity:
            return None
        h = 1e-5
        return (self.offset(t + h) - self.offset(t - h)) / (2 * h)

    def title(self):
        a = self.args
        return f'{arms_label(a.arms)} J{a.joint} 正弦 ±{a.amplitude_deg:g}°，周期 {a.period:g} s'

    def settings(self):
        a = self.args
        return [('幅值', f'±{a.amplitude_deg:g}°'), ('周期', f'{a.period:g} s'),
                ('时长', '连续' if a.continuous else f'{a.duration:g} s（含过渡）'),
                ('过渡', f'{a.ramp_time:g} s'), ('目标频率', f'{a.rate:g} Hz'),
                ('目标速度', '随目标发送（解析值）' if a.send_velocity else '不发送（stream 模式由插值器估计）')]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    add_common_arguments(parser)
    stop = parser.add_mutually_exclusive_group()
    stop.add_argument('--duration', '--time', type=float, default=10.,
                      help='Sine duration [s], including the ramp up and the ramp down')
    stop.add_argument('--continuous', action='store_true',
                      help='Run until Ctrl+C; the first Ctrl+C ramps down over --ramp-time')
    parser.add_argument('--period', type=float, default=4., help='Sine period [s]')
    parser.add_argument('--amplitude-deg', '--amplitude', type=float, default=20., help='Sine amplitude [deg]')
    parser.add_argument('--ramp-time', type=float, default=1., help='Smootherstep amplitude ramp at each end [s]')
    parser.add_argument('--send-velocity', action='store_true',
                        help='Send the sine\'s exact velocity with each target (JointState.velocity); '
                             'used by ruckig_target_mode:=stream instead of its finite-difference estimate')
    parser.add_argument('--latency-csv', help='Optional bounded monotonic event trace CSV')
    parser.add_argument('--plot-file', help='Optional selected-joint response plot, in addition to six-joint plots')
    parser.add_argument('--show-plot', action='store_true')
    args = parser.parse_args(argv)
    check_common_arguments(parser, args)
    for name in ('duration', 'period', 'ramp_time'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and positive')
    if not math.isfinite(args.amplitude_deg) or args.amplitude_deg < 0:
        parser.error('--amplitude-deg must be finite and nonnegative')
    if not args.continuous and args.duration < 2 * args.ramp_time:
        parser.error('--duration must be at least twice --ramp-time (ramp up and ramp down)')
    return args


def main():
    run(JointSine, parse_args)
