"""Joint step test for one or both arms, from the measured joints.

Holds the start pose, then steps one joint by --step-deg and back, --repeats
times, holding each level for --hold seconds; it ends at the start pose. The
steps are deliberately sudden: this tests how the interpolator handles abrupt
starts and stops, and whether the inertial force trips the force limiter.
Use joint_sine.py for smooth motion.

Ctrl+C stops sending at once; the interpolator holds the last target.
"""

import argparse
import math

from dual_crx_control.motion.joint_test import (
    JointTestNode, add_common_arguments, arms_label, check_common_arguments, joints_label, run)
from dual_crx_control.motion.profiles import step_duration, step_offset

MAX_STEP_DEG = 5.


class JointStep(JointTestNode):
    label = 'joint_step'

    def motion_duration(self):
        return step_duration(self.args.hold, self.args.repeats)

    def offset(self, t):
        a = self.args
        return step_offset(t, math.radians(a.step_deg), a.hold, a.repeats)

    def title(self):
        a = self.args
        return f'{arms_label(a.arms)} {joints_label(a.joints)} 阶跃 {a.step_deg:+g}°，保持 {a.hold:g} s × {a.repeats}'

    def settings(self):
        a = self.args
        return [('阶跃', f'{a.step_deg:+g}°'), ('保持', f'{a.hold:g} s'), ('次数', str(a.repeats)),
                ('目标频率', f'{a.rate:g} Hz')]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    add_common_arguments(parser)
    parser.add_argument('--step-deg', type=float, required=True, help='Signed step size [deg]')
    parser.add_argument('--hold', type=float, default=2., help='Seconds at each level')
    parser.add_argument('--repeats', type=int, default=3, help='Number of out-and-back steps')
    parser.add_argument('--allow-large-step', action='store_true',
                        help=f'Allow |--step-deg| above {MAX_STEP_DEG:g} deg')
    args = parser.parse_args(argv)
    check_common_arguments(parser, args)
    if not math.isfinite(args.step_deg) or args.step_deg == 0:
        parser.error('--step-deg must be finite and nonzero')
    if abs(args.step_deg) > MAX_STEP_DEG and not args.allow_large_step:
        parser.error(f'|--step-deg| above {MAX_STEP_DEG:g} deg needs --allow-large-step')
    if not math.isfinite(args.hold) or args.hold <= 0:
        parser.error('--hold must be finite and positive')
    if args.repeats < 1:
        parser.error('--repeats must be at least 1')
    return args


def main():
    run(JointStep, parse_args, response_plot=False)
