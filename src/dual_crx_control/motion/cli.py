"""Translate motion CLI options to existing ROS controller parameters."""

import argparse

from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args

from dual_crx_control.robot.joint_config import INITIAL_JOINTS_DEG
from dual_crx_control.motion.cartesian_controller import DualCartesianController, main
from dual_crx_control.motion.circle_controller import DualCircleController


def parse_parameters(kind, argv=None):
    parser = argparse.ArgumentParser(
        description=f'Synchronized {kind} motion on left_/right_ joints. '
                    'CLI options map to ROS parameters; explicit CLI values take precedence.',
        epilog='Match --rate to launch input_rate_hz. Output: timestamped joints.csv, '
               'six-joint plots and additional TCP CSV/plot/JSON. Ctrl+C saves recorded data.')
    defaults = dict(DualCartesianController.DEFAULTS,
                    move_to_initial=True, save_plot=True, output_dir='', robot_description='',
                    **{f'{side}_initial_deg': angles for side, angles in INITIAL_JOINTS_DEG.items()})
    if kind != 'cartesian_sine':
        defaults.update(DualCircleController.CIRCLE_DEFAULTS)
    aliases = {'amplitude': 'amplitude-m', 'radius': 'radius-m'}
    units = {'rate': 'Target Hz; match launch input_rate_hz', 'period': 'Period [s]',
             'cycles': 'Number of cycles; 0 repeats until Ctrl+C',
             'amplitude': 'Translation amplitude [m]', 'radius': 'Circle radius [m]',
             'output_dir': 'Parent directory for the run folder (default: runs/ in the package)',
             'save_plot': 'Enable joint CSV/plots and additional TCP analysis',
             'move_to_initial': 'Approach configured initial joints before Cartesian motion'}
    choices = {'axis': ('x', 'y', 'z'), 'plane': ('xy', 'xz', 'yz'), 'direction': ('cw', 'ccw')}
    for name, value in defaults.items():
        option = '--' + aliases.get(name, name.replace('_', '-'))
        kwargs = dict(dest=name, default=argparse.SUPPRESS, help=units.get(name, f'ROS parameter: {name}'))
        if isinstance(value, bool):
            kwargs['action'] = argparse.BooleanOptionalAction
        elif isinstance(value, list):
            kwargs.update(type=float, nargs=len(value))
        else:
            kwargs['type'] = type(value)
        if name in choices:
            kwargs['choices'] = choices[name]
        parser.add_argument(option, **kwargs)
    values = vars(parser.parse_args(argv))
    return [Parameter(name, value=value) for name, value in values.items()]


def run(kind):
    overrides = parse_parameters(kind, remove_ros_args()[1:])
    controller = {'cartesian_sine': DualCartesianController,
                  'cartesian_circle': DualCircleController}[kind]
    main(controller, parameter_overrides=overrides)
