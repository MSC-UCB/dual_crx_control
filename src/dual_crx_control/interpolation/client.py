"""Publish joint targets without owning interpolation policy."""
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from dual_crx_control.robot.joint_config import (
    INTERPOLATION_STATE_TOPIC, JOINT_NAMES, JOINT_TARGETS_TOPIC, SIDES, canonical_side)


class JointTargetClient:
    def __init__(self, node, arms=SIDES):
        selected = {canonical_side(a) for a in arms}
        if not selected:
            raise ValueError('at least one arm is required')
        self.arms = tuple(s for s in SIDES if s in selected)
        self.publisher = node.create_publisher(JointTrajectory, JOINT_TARGETS_TOPIC, 1)
        self.clock = node.get_clock()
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

    def publish(self, commands, velocities=None, accelerations=None, stamp=None):
        """Publish one target state as a one-point JointTrajectory.

        Positions only: the arm comes to rest at the target. With velocities [rad/s]
        (and optionally accelerations [rad/s²]) it passes the target in that state, so
        the next target must follow within the interpolator's timeout or it brakes.
        Send derivatives of an analytic trajectory only, never differences of samples.
        Only the Ruckig method uses them. header.stamp is the send time; Ruckig plans the
        target to arrive a fixed delay after it, independent of transport jitter.
        `stamp` (builtin_interfaces/Time, this machine's ROS clock) replaces the send time,
        e.g. a sender locked to another clock stamps the time its target stands for.
        """
        if set(commands) != set(self.arms):
            raise ValueError('joint target must include all configured arms together')
        if accelerations is not None and velocities is None:
            raise ValueError('joint target accelerations require velocities')

        def stacked(values, label):
            if set(values) != set(self.arms):
                raise ValueError(f'joint target {label} must include all configured arms together')
            arrays = {s: np.asarray(values[s], float) for s in self.arms}
            if any(x.shape != (6,) or not np.isfinite(x).all() for x in arrays.values()):
                raise ValueError(f'each arm requires six finite joint {label}')
            return np.concatenate([arrays[s] for s in self.arms]).tolist()

        point = JointTrajectoryPoint(positions=stacked(commands, 'positions'))
        if velocities is not None:
            point.velocities = stacked(velocities, 'velocities')
        if accelerations is not None:
            point.accelerations = stacked(accelerations, 'accelerations')
        message = JointTrajectory(joint_names=sum((JOINT_NAMES[s] for s in self.arms), []), points=[point])
        message.header.stamp = self.clock.now().to_msg() if stamp is None else stamp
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
