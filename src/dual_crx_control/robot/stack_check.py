"""Refuse to start a second control stack on the same ROS domain.

Two stacks on one domain share every /crx5ia topic: a mock launch next to a
physical one shows the physical joints, and its scripts can command the
physical arms. Launch files call ``refuse_running_stack`` before starting any
process.
"""
import time

DISCOVERY_SEC = 1.5


def running_stack_nodes(sides, interpolation=True, discovery_sec=DISCOVERY_SEC, node_names=None):
    """Return the conflicting fully qualified node names found on this domain."""
    wanted = {f'/crx5ia/{side}/controller_manager' for side in sides}
    if interpolation:
        wanted.add('/crx5ia/joint_interpolation')
    if node_names is None:
        node_names = _discover(discovery_sec, wanted)
    return sorted(wanted & set(node_names))


def _discover(discovery_sec, wanted):
    import rclpy
    from rclpy.context import Context

    context = Context()
    rclpy.init(context=context)
    try:
        node = rclpy.create_node('dual_crx_stack_probe', context=context,
                                 start_parameter_services=False, enable_rosout=False)
        try:
            found = set()
            deadline = time.monotonic() + discovery_sec
            while time.monotonic() < deadline and not (wanted & found):
                time.sleep(0.1)
                found = {f'{ns.rstrip("/")}/{name}' for name, ns in node.get_node_names_and_namespaces()}
            return found
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def refuse_running_stack(sides, interpolation=True, **kwargs):
    found = running_stack_nodes(sides, interpolation, **kwargs)
    if found:
        raise RuntimeError(
            'Another dual_crx_control stack is running on this ROS domain '
            f'({", ".join(found)}). Stop it first, or use a different ROS_DOMAIN_ID. '
            'Two stacks on one domain share /crx5ia topics and can command each other\'s arms.')
