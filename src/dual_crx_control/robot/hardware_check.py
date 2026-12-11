"""Read-only health check of the physical CRX arms through a running launch.

The node only subscribes: it never publishes, calls services or sets parameters,
so it cannot move the robot. It listens for a fixed window, then evaluates:

per arm   connection_status, robot_status, robot_status_ext, joint_states, wrench
global    collision limiter state and interpolation state, when they run

evaluate() is independent of ROS so the rules can be tested offline.
"""
from dataclasses import asdict, dataclass
import json

import numpy as np

OK, INFO, WARN, FAIL = 'OK', 'INFO', 'WARN', 'FAIL'
CONTACT_STOP_MODES = {0: 'NONE', 1: 'SAFE', 2: 'STOP', 3: 'DSBL', 4: 'ESCP'}
BLOCKING_LIMITER_STATES = ('TRIPPED', 'STOP_FAILED')


@dataclass
class Options:
    arms: tuple = ('left', 'right')
    duration: float = 3.0
    expect_motion: bool = False      # motion launch: motion_possible, limiter and interpolator required
    min_rate_hz: float = 50.0        # joint_states / wrench rate below this is a WARN
    stale_sec: float = 0.5           # newest joint_states / wrench older than this is a FAIL
    force_warn_n: float = 10.0       # any |F axis| at rest above this is a WARN (limiter trips at 20 N)
    still_deg: float = 0.1           # joint travel during the window above this is a WARN


@dataclass
class Check:
    scope: str
    name: str
    level: str
    message: str


def rate(times):
    """Messages per second over the received span; 0 for fewer than two messages."""
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.
    return (len(times) - 1) / (times[-1] - times[0])


def evaluate(data, options, now):
    """Return a list of Check from collected samples.

    data[side] holds 'connection' / 'status' / 'status_ext' (latest field dict or
    None), 'joints' [(t, {name: rad})] and 'wrench' [(t, (fx, fy, fz), (tx, ty, tz))];
    data['limiter'] and data['interpolation'] are the latest state strings or None.
    Times are monotonic seconds comparable with `now`.
    """
    checks = []

    def add(scope, name, level, message):
        checks.append(Check(scope, name, level, message))

    def missing(side, topic):
        count = data.get(side, {}).get('publishers', {}).get(topic)
        return f'no {topic} received' + ('' if count is None else f' ({count} publishers)')

    for side in options.arms:
        arm = data.get(side, {})
        connection, status, ext = arm.get('connection'), arm.get('status'), arm.get('status_ext')
        if connection is None:
            add(side, 'connection', FAIL, missing(side, 'connection_status') + '; mock launch or driver not running?')
        elif not connection['is_connected']:
            add(side, 'connection', FAIL, 'is_connected=false: check network, IP and the driver log')
        else:
            add(side, 'connection', OK, 'connected')

        if status is None:
            add(side, 'robot_status', FAIL, missing(side, 'robot_status'))
        else:
            error_code = (ext or {}).get('error_code', '?')
            for field, hint in (('e_stopped', 'release the E-stop, then reset alarms'),
                                ('in_error', f'active alarm {error_code!r}: fix the cause and reset'),
                                ('tp_enabled', 'turn the teach pendant switch OFF')):
                add(side, field, FAIL if status[field] else OK,
                    f'{field}=true: {hint}' if status[field] else f'{field}=false')
            if status['motion_possible']:
                add(side, 'motion_possible', OK, 'motion_possible=true')
            elif options.expect_motion:
                add(side, 'motion_possible', FAIL,
                    'motion_possible=false: driver lacks motion control (AUTO mode, alarms reset, TP OFF?)')
            else:
                add(side, 'motion_possible', INFO, 'motion_possible=false (expected with read_only:=true)')
            mode = status['contact_stop_mode']
            add(side, 'contact_stop_mode', INFO, f'{CONTACT_STOP_MODES.get(mode, "?")} ({mode})')

        if ext is None:
            add(side, 'robot_status_ext', FAIL, missing(side, 'robot_status_ext'))
        else:
            add(side, 'drives_powered', OK if ext['drives_powered'] else FAIL,
                'drives_powered=true' if ext['drives_powered'] else
                'drives_powered=false: servo power is off; reset alarms')
            add(side, 'in_motion', WARN if ext['in_motion'] else OK,
                'in_motion=true: the controller reports motion during a status check'
                if ext['in_motion'] else 'in_motion=false')
            add(side, 'controller', INFO,
                f'error_code={ext["error_code"]!r}, gen_override={ext["gen_override"]}%, '
                f'speed_clamp_limit={ext["speed_clamp_limit"]:g}, control_mode={ext["control_mode"]!r}')

        checks.extend(_joint_checks(side, arm.get('joints', []), options, now))
        checks.extend(_wrench_checks(side, arm.get('wrench', []), options, now))

    for key, blocking in (('limiter', BLOCKING_LIMITER_STATES), ('interpolation', ('FAULT',))):
        state = data.get(key)
        if state is None:
            add('global', key, FAIL if options.expect_motion else INFO,
                'no state received' + ('' if options.expect_motion else ' (not running; expected with read_only:=true)'))
        else:
            name = state.split(':')[0]
            ready = name == ('ARMED' if key == 'limiter' else 'ACTIVE')
            add('global', key, FAIL if name in blocking else OK if ready
                else WARN if options.expect_motion else INFO, state)
    return checks


def _joint_checks(side, samples, options, now):
    if not samples:
        return [Check(side, 'joint_states', FAIL, 'no joint_states received')]
    names = [f'{side}_J{i}' for i in range(1, 7)]
    times = [t for t, _ in samples]
    latest = samples[-1][1]
    if any(name not in latest for name in names):
        return [Check(side, 'joint_states', FAIL, f'missing joints; got {sorted(latest)}')]
    q = np.array([[s[name] for name in names] for _, s in samples if all(name in s for name in names)])
    if not np.isfinite(q).all():
        return [Check(side, 'joint_states', FAIL, 'non-finite joint positions')]
    hz, age = rate(times), now - times[-1]
    level = FAIL if age > options.stale_sec else WARN if hz < options.min_rate_hz else OK
    checks = [Check(side, 'joint_states', level, f'{hz:.0f} Hz, newest {age * 1e3:.0f} ms old')]
    travel = np.degrees(q.max(axis=0) - q.min(axis=0))
    checks.append(Check(side, 'still', WARN if travel.max() > options.still_deg else OK,
                        f'max joint travel during check {travel.max():.3f} deg'))
    checks.append(Check(side, 'joints_deg', INFO,
                        'J1-J6 = ' + ', '.join(f'{v:.2f}' for v in np.degrees(q[-1]))))
    return checks


def _wrench_checks(side, samples, options, now):
    if not samples:
        return [Check(side, 'wrench', FAIL, 'no wrench received')]
    force = np.array([f for _, f, _ in samples])
    torque = np.array([t for _, _, t in samples])
    if not (np.isfinite(force).all() and np.isfinite(torque).all()):
        return [Check(side, 'wrench', FAIL, 'non-finite wrench values (mock hardware reports NaN)')]
    times = [t for t, _, _ in samples]
    hz, age = rate(times), now - times[-1]
    level = FAIL if age > options.stale_sec else WARN if hz < options.min_rate_hz else OK
    axis_max = np.abs(force).max(axis=0)          # like the limiter: each of |Fx|, |Fy|, |Fz|
    t_norm = np.linalg.norm(torque, axis=1)
    checks = [Check(side, 'wrench', level, f'{hz:.0f} Hz, newest {age * 1e3:.0f} ms old')]
    if not np.any(force) and not np.any(torque):
        checks.append(Check(side, 'force', WARN, 'all wrench values are exactly 0: sensor data may be missing'))
    else:
        checks.append(Check(side, 'force', WARN if axis_max.max() > options.force_warn_n else OK,
                            'max |Fx|,|Fy|,|Fz| = ' + ', '.join(f'{v:.2f}' for v in axis_max)
                            + f' N (warn above {options.force_warn_n:g} N; limiter trips at 20 N)'))
    checks.append(Check(side, 'torque', INFO, f'|T| mean {t_norm.mean():.2f} Nm, max {t_norm.max():.2f} Nm'))
    return checks


def summary(checks):
    counts = {level: sum(c.level == level for c in checks) for level in (OK, INFO, WARN, FAIL)}
    verdict = FAIL if counts[FAIL] else WARN if counts[WARN] else OK
    return verdict, counts


def format_report(checks, header=''):
    verdict, counts = summary(checks)
    lines = [header] if header else []
    width = max(len(f'{c.scope}/{c.name}') for c in checks)
    lines += [f'{c.level:<4}  {f"{c.scope}/{c.name}":<{width}}  {c.message}' for c in checks]
    lines.append(f'Result: {verdict} ({counts[FAIL]} FAIL, {counts[WARN]} WARN, {counts[OK]} OK)')
    return '\n'.join(lines)


def report_json(checks, options, extra=None):
    verdict, counts = summary(checks)
    return json.dumps(dict(verdict=verdict, counts=counts, options=asdict(options),
                           checks=[asdict(c) for c in checks], **(extra or {})), indent=2) + '\n'


# ---- ROS collector ---------------------------------------------------------

def collect(options):
    """Subscribe for options.duration seconds; return (data, now). Requires rclpy.init()."""
    from functools import partial
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from fanuc_msgs.msg import ConnectionStatus, RobotStatus, RobotStatusExt
    from geometry_msgs.msg import WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    from dual_crx_control.robot.joint_config import (
        INTERPOLATION_STATE_TOPIC, LIMITER_STATE_TOPIC, arm_topic)

    data = {side: {'connection': None, 'status': None, 'status_ext': None, 'joints': [], 'wrench': []}
            for side in options.arms}
    data.update(limiter=None, interpolation=None)
    node = Node('hardware_check')
    fields = {
        'connection': (ConnectionStatus, 'fanuc_gpio_controller/connection_status', ('is_connected',)),
        'status': (RobotStatus, 'fanuc_gpio_controller/robot_status',
                   ('in_error', 'tp_enabled', 'e_stopped', 'motion_possible', 'contact_stop_mode')),
        'status_ext': (RobotStatusExt, 'fanuc_gpio_controller/robot_status_ext',
                       ('error_code', 'in_motion', 'drives_powered', 'gen_override',
                        'speed_clamp_limit', 'control_mode')),
    }

    def latest(side, key, names, message):
        data[side][key] = {name: getattr(message, name) for name in names}

    def joints(side, message):
        if len(message.name) == len(message.position):
            data[side]['joints'].append((time.monotonic(), dict(zip(message.name, message.position))))

    def wrench(side, message):
        f, t = message.wrench.force, message.wrench.torque
        data[side]['wrench'].append((time.monotonic(), (f.x, f.y, f.z), (t.x, t.y, t.z)))

    def state(key, message):
        data[key] = message.data

    # Best-effort volatile subscriptions match any publisher; latched states need transient local.
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for side in options.arms:
        for key, (kind, suffix, names) in fields.items():
            node.create_subscription(kind, arm_topic(side, suffix), partial(latest, side, key, names),
                                     qos_profile_sensor_data)
        node.create_subscription(JointState, arm_topic(side, 'joint_states'), partial(joints, side),
                                 qos_profile_sensor_data)
        node.create_subscription(WrenchStamped, arm_topic(side, 'force_torque_sensor_broadcaster/wrench'),
                                 partial(wrench, side), qos_profile_sensor_data)
    node.create_subscription(String, LIMITER_STATE_TOPIC, partial(state, 'limiter'), latched)
    node.create_subscription(String, INTERPOLATION_STATE_TOPIC, partial(state, 'interpolation'), latched)
    end = time.monotonic() + options.duration
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        for side in options.arms:
            data[side]['publishers'] = {
                suffix.rsplit('/', 1)[-1]: node.count_publishers(arm_topic(side, suffix))
                for _, suffix, _ in fields.values()}
    finally:
        node.destroy_node()
    return data, time.monotonic()

