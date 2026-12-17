"""Smooth same-phase joint sine for one or both arms, from the measured joints.

The amplitude ramps up over --ramp-time and back down to 0 over the last
--ramp-time of --duration, so position, velocity and acceleration start and end
at zero and the run ends exactly at its start pose. Use joint_step.py to test
sudden starts and stops.
"""

import argparse
import math

from dual_crx_control.motion.joint_test import (
    JointTestNode, add_common_arguments, arms_label, check_common_arguments, joints_label, run)
from dual_crx_control.motion.profiles import sine_offset, soft_stop_scale

DERIVATIVES = ('none', 'velocity', 'acceleration')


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

    def sent_derivatives(self):
        return DERIVATIVES.index(self.args.send_derivatives)

    def offset_derivative(self, t, order):
        # The profile's own derivatives (central differences of offset() with a tiny step),
        # not differences of the 1/rate samples: no lag and no arrival jitter.
        if order == 1:
            h = 1e-5
            return (self.offset(t + h) - self.offset(t - h)) / (2 * h)
        h = 1e-4
        return (self.offset(t + h) - 2 * self.offset(t) + self.offset(t - h)) / h**2

    def title(self):
        a = self.args
        return f'{arms_label(a.arms)} {joints_label(a.joints)} 正弦 ±{a.amplitude_deg:g}°，周期 {a.period:g} s'

    def settings(self):
        a = self.args
        return [('幅值', f'±{a.amplitude_deg:g}°'), ('周期', f'{a.period:g} s'),
                ('时长', '连续' if a.continuous else f'{a.duration:g} s（含过渡）'),
                ('过渡', f'{a.ramp_time:g} s'), ('目标频率', f'{a.rate:g} Hz'),
                ('随目标发送', {'none': '仅位置（每个目标停住）', 'velocity': '位置 + 速度（解析值）',
                                 'acceleration': '位置 + 速度 + 加速度（解析值）'}[a.send_derivatives])]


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
    parser.add_argument('--send-derivatives', choices=DERIVATIVES, default='none',
                        help='What each target carries besides the position: none (Ruckig comes to rest '
                             'at every target), velocity, or velocity and acceleration (the sine\'s exact '
                             'values; Ruckig passes through the targets). Only method:=ruckig uses them')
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
