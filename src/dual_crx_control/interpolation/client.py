"""Publish joint targets without owning interpolation policy."""
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from dual_crx_control.robot.joint_config import (
    INTERPOLATION_STATE_TOPIC, JOINT_NAMES, JOINT_TARGETS_TOPIC, SIDES, canonical_side)


class JointTargetClient:
    def __init__(self, node, arms=SIDES):
        selected = {canonical_side(a) for a in arms}
        if not selected:
            raise ValueError('at least one arm is required')
        self.arms = tuple(s for s in SIDES if s in selected)
        self.publisher = node.create_publisher(JointState, JOINT_TARGETS_TOPIC, 1)
        self.parts = {}
        # The interpolator rejects targets unless its motion gate is ACTIVE.
        self.interpolation_state = ''
        node.create_subscription(
            String, INTERPOLATION_STATE_TOPIC, self._state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _state(self, message):
        self.interpolation_state = message.data

    def available(self):
        """True when the interpolator subscribes and reports ACTIVE."""
        return (self.publisher.get_subscription_count() > 0
                and self.interpolation_state.split(':', 1)[0] == 'ACTIVE')

    def publish(self, commands, velocities=None):
        """Publish one joint target; optional velocities [rad/s] go in JointState.velocity.

        Only the Ruckig stream mode uses them (instead of its own estimate from
        consecutive targets); other modes ignore them.
        """
        if set(commands) != set(self.arms):
            raise ValueError('joint target must include all configured arms together')
        values = {s: np.asarray(commands[s], float) for s in self.arms}
        if any(q.shape != (6,) or not np.isfinite(q).all() for q in values.values()):
            raise ValueError('each arm requires six finite joint positions')
        message = JointState(
            name=sum((JOINT_NAMES[s] for s in self.arms), []),
            position=np.concatenate([values[s] for s in self.arms]).tolist())
        if velocities is not None:
            if set(velocities) != set(self.arms):
                raise ValueError('joint target velocities must include all configured arms together')
            speeds = {s: np.asarray(velocities[s], float) for s in self.arms}
            if any(v.shape != (6,) or not np.isfinite(v).all() for v in speeds.values()):
                raise ValueError('each arm requires six finite joint velocities')
            message.velocity = np.concatenate([speeds[s] for s in self.arms]).tolist()
        self.publisher.publish(message)

    def arm_publisher(self, namespace):
        return ArmTargetPublisher(self, canonical_side(namespace))


class ArmTargetPublisher:
    """Collect both arms from older loops before publishing one joint target."""
    def __init__(self, client, side):
        self.client, self.side = client, side

    def get_subscription_count(self):
        # Zero unless the interpolator is ACTIVE, so callers wait like for a missing subscriber.
        return self.client.publisher.get_subscription_count() if self.client.available() else 0

    def publish(self, message):
        self.client.parts[self.side] = list(message.data)
        if set(self.client.parts) == set(self.client.arms):
            commands, self.client.parts = self.client.parts, {}
            self.client.publish(commands)
