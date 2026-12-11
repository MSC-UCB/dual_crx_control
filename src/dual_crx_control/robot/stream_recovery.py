"""Optional automatic restart of Stream Motion after a pendant or e-stop interruption.

The FANUC controller ends Stream Motion when the teach pendant is enabled or an
alarm/e-stop occurs. After RESET, ``robot_status.motion_possible`` stays false
and the driver does not reconnect, so the interpolator gate stays in WAIT until
the launch restarts. With ``auto_recover:=true`` this node restarts the stream
for an arm instead:

1. The arm had motion control earlier in this launch (``motion_possible`` was true).
2. ``motion_possible`` is false while ``in_error``, ``e_stopped`` and ``tp_enabled``
   have all been false for ``SETTLE_SEC``, and ``robot_status`` is fresh.
3. The general override is 100 % (enabling the pendant lowers it).
4. The collision limiter is not TRIPPED or STOP_FAILED (its stop is latched).

Then it deactivates ``forward_position_controller``, sets the hardware component
inactive and active again (the driver's ``on_activate`` restarts Stream Motion
and holds the measured joints), and reactivates the controller. A freshly
activated ForwardCommandController drops old commands, and the interpolator
starts again from the measured joints. There is one attempt per interruption;
after a failure the arm stays in WAIT until the launch restarts.

A motion sender that keeps publishing targets will move the arm again as soon as
the gate reopens. That is why this is off by default.
"""
from functools import partial
import time

from lifecycle_msgs.msg import State

SETTLE_SEC = 2.0
STATUS_TIMEOUT_SEC = 0.5
OVERRIDE_TIMEOUT_SEC = 2.0
SERVICE_TIMEOUT_SEC = 5.0
VERIFY_TIMEOUT_SEC = 5.0
REQUIRED_OVERRIDE = 100
BLOCKING_LIMITER_STATES = ('TRIPPED', 'STOP_FAILED')

# Arm states.
INIT = 'INIT'            # motion control not seen yet in this launch: never act
RUNNING = 'RUNNING'
LOST = 'LOST'            # motion control lost; waiting for the flags to clear
RESTARTING = 'RESTARTING'
VERIFYING = 'VERIFYING'  # sequence done; waiting for motion_possible
FAILED = 'FAILED'        # gave up; launch restart required


class RestartSequence:
    """Bounded asynchronous service sequence; each stage is sent once."""

    STAGES = ('deactivate_controller', 'hardware_inactive', 'hardware_active', 'activate_controller')

    def __init__(self, clients, now):
        self.clients = clients
        self.index, self.future, self.deadline = 0, None, now + SERVICE_TIMEOUT_SEC
        self.error = None

    @property
    def stage(self):
        return self.STAGES[self.index] if self.index < len(self.STAGES) else 'done'

    def done(self):
        return self.stage == 'done' or self.error is not None

    def request(self):
        from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
        stage = self.stage
        if stage in ('deactivate_controller', 'activate_controller'):
            request = SwitchController.Request()
            if stage == 'deactivate_controller':
                request.deactivate_controllers = ['forward_position_controller']
            else:
                request.activate_controllers = ['forward_position_controller']
            request.strictness = SwitchController.Request.STRICT
            request.timeout.sec = int(SERVICE_TIMEOUT_SEC)
            return self.clients['switch'], request
        request = SetHardwareComponentState.Request()
        request.name = 'crx5ia'
        request.target_state.id = (State.PRIMARY_STATE_INACTIVE if stage == 'hardware_inactive'
                                   else State.PRIMARY_STATE_ACTIVE)
        return self.clients['hardware'], request

    def check(self, response):
        if response is None or not response.ok:
            return False
        if self.stage == 'hardware_inactive':
            return response.state.id == State.PRIMARY_STATE_INACTIVE
        if self.stage == 'hardware_active':
            return response.state.id == State.PRIMARY_STATE_ACTIVE
        return True

    def tick(self, now):
        if self.done():
            return
        if self.future is not None:
            if self.future.done():
                try:
                    ok = self.check(self.future.result())
                except Exception as exc:  # noqa: BLE001 - report any service failure
                    self.error = f'{self.stage}: {exc}'
                    return
                if not ok:
                    self.error = f'{self.stage} rejected'
                    return
                self.index, self.future = self.index + 1, None
                self.deadline = now + SERVICE_TIMEOUT_SEC
            elif now >= self.deadline:
                self.error = f'{self.stage} timed out'
                return
            else:
                return
        if self.done():
            return
        client, request = self.request()
        if not client.service_is_ready():
            if now >= self.deadline:
                self.error = f'{self.stage} service unavailable'
            return
        self.future = client.call_async(request)


class ArmRecovery:
    """Decide when to restart one arm's stream; ``start`` is called to begin the sequence."""

    def __init__(self, side):
        self.side = side
        self.state = INIT
        self.status_at = None
        self.flags = None
        self.clear_since = None
        self.override, self.override_at = None, None
        self.verify_deadline = None
        self.sequence = None
        self.blocked = None

    def robot_status(self, now, *, motion_possible, in_error, e_stopped, tp_enabled):
        self.status_at = now
        self.flags = dict(motion_possible=motion_possible, in_error=in_error,
                          e_stopped=e_stopped, tp_enabled=tp_enabled)

    def robot_status_ext(self, now, gen_override):
        self.override, self.override_at = gen_override, now

    def block_reason(self, now, limiter_state):
        if limiter_state in BLOCKING_LIMITER_STATES:
            return f'collision limiter {limiter_state}'
        if self.override_at is None or now - self.override_at > OVERRIDE_TIMEOUT_SEC:
            return 'override unknown (robot_status_ext stale)'
        if self.override != REQUIRED_OVERRIDE:
            return f'override {self.override}% (set it to {REQUIRED_OVERRIDE}%)'
        return None

    def tick(self, now, limiter_state, start):
        """Advance; ``start(now)`` returns a RestartSequence. Returns a log line on transitions."""
        fresh = self.status_at is not None and now - self.status_at <= STATUS_TIMEOUT_SEC
        if self.state == RESTARTING:
            self.sequence.tick(now)
            if self.sequence.error:
                self.state = FAILED
                return f'restart FAILED ({self.sequence.error}); restart the launch'
            if self.sequence.done():
                self.state, self.verify_deadline = VERIFYING, now + VERIFY_TIMEOUT_SEC
                return 'hardware reactivated; waiting for motion_possible'
            return None
        if self.state == VERIFYING and not (fresh and self.flags['motion_possible']):
            if now >= self.verify_deadline:
                self.state = FAILED
                return (f'motion_possible still false {VERIFY_TIMEOUT_SEC:g} s after reactivation; '
                        'restart the launch')
            return None
        if not fresh:
            return None
        flags = self.flags
        if flags['motion_possible']:
            previous, self.state, self.clear_since, self.blocked = self.state, RUNNING, None, None
            if previous == VERIFYING:
                return 'Stream Motion restored'
            return None
        if self.state in (INIT, FAILED):
            return None
        if self.state == RUNNING:
            self.state, self.clear_since = LOST, None
            return 'motion control lost; waiting for the controller to be reset'
        # LOST
        if flags['in_error'] or flags['e_stopped'] or flags['tp_enabled']:
            self.clear_since, self.blocked = None, None
            return None
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since < SETTLE_SEC:
            return None
        reason = self.block_reason(now, limiter_state)
        if reason:
            if reason != self.blocked:
                self.blocked = reason
                return f'not restarting: {reason}'
            return None
        self.state, self.sequence, self.blocked = RESTARTING, start(now), None
        return 'controller reset and idle; restarting Stream Motion'


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
    from fanuc_msgs.msg import RobotStatus, RobotStatusExt

    from dual_crx_control.robot.joint_config import LIMITER_STATE_TOPIC, arm_topic, declare_active_arms

    class StreamRecovery(Node):
        def __init__(self):
            super().__init__('stream_recovery')
            self.active_arms = declare_active_arms(self)
            self.arms = {side: ArmRecovery(side) for side in self.active_arms}
            self.clients_ = {}
            self.limiter_state = None
            for side in self.active_arms:
                root = f'/crx5ia/{side}/controller_manager'
                self.clients_[side] = {
                    'switch': self.create_client(SwitchController, root + '/switch_controller'),
                    'hardware': self.create_client(SetHardwareComponentState,
                                                   root + '/set_hardware_component_state')}
                self.create_subscription(RobotStatus, arm_topic(side, 'fanuc_gpio_controller/robot_status'),
                                         partial(self.status, side), 1)
                self.create_subscription(RobotStatusExt, arm_topic(side, 'fanuc_gpio_controller/robot_status_ext'),
                                         partial(self.status_ext, side), 1)
            self.create_subscription(String, LIMITER_STATE_TOPIC, self.limiter,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().warning(
                f'Automatic Stream Motion recovery ENABLED for {self.active_arms}: after the pendant is '
                f'disabled and the controller reset, the stream restarts after {SETTLE_SEC:g} s and any '
                'running motion sender can move the arm again.')

        def status(self, side, msg):
            self.arms[side].robot_status(time.monotonic(), motion_possible=msg.motion_possible,
                                         in_error=msg.in_error, e_stopped=msg.e_stopped,
                                         tp_enabled=msg.tp_enabled)

        def status_ext(self, side, msg):
            self.arms[side].robot_status_ext(time.monotonic(), msg.gen_override)

        def limiter(self, msg):
            self.limiter_state = msg.data

        def tick(self):
            now = time.monotonic()
            for side, arm in self.arms.items():
                line = arm.tick(now, self.limiter_state,
                                lambda t, s=side: RestartSequence(self.clients_[s], t))
                # rclpy forbids different severities from one call site.
                if line and arm.state == FAILED:
                    self.get_logger().error(f'{side}: {line}')
                elif line:
                    self.get_logger().warning(f'{side}: {line}')

    rclpy.init()
    node = None
    try:
        node = StreamRecovery()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
