"""Single CRX bringup. Select prefix:=left_ or right_; mock hardware is the default.

control:=none starts only the stack; cartesian starts a sine motion, and
admittance opens the two-panel GUI with the inactive arm disabled.
The selected arm's world model preserves base calibration and TCP definitions.
"""
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from dual_crx_control.robot.description import arm_description
from dual_crx_control.robot.payload import launch_payload, require_controller_address
from dual_crx_control.robot.stack_check import refuse_running_stack


def launch_setup(context):
    side = LaunchConfiguration("prefix").perform(context).removesuffix("_")
    if side not in ("left", "right"):
        raise ValueError("prefix must be left_ or right_")
    active_arms = [side]
    control = LaunchConfiguration("control").perform(context)
    namespace = "crx5ia"
    prefix = f"/{namespace}"
    mock = LaunchConfiguration("mock").perform(context) == "true"
    read_only = LaunchConfiguration("read_only").perform(context) == "true"
    buff_target = int(LaunchConfiguration("out_cmd_interp_buff_target").perform(context))
    robot_ip = LaunchConfiguration(f"{side}_robot_ip").perform(context)
    if not mock:
        robot_ip = require_controller_address(side, robot_ip)
    # Refuse a second stack on this domain (mock or physical) before touching any controller.
    refuse_running_stack((side,), interpolation=not read_only)
    # Verify the controller's payload schedule over RMI before any driver process starts.
    payload_schedules, payload_message = launch_payload(
        [(side, robot_ip)],
        mock, LaunchConfiguration("payload_check").perform(context) == "true",
        LaunchConfiguration("payload_schedule").perform(context))
    collision_force_limit = LaunchConfiguration("collision_force_limit").perform(context) == "true"
    if read_only and control != "none":
        raise ValueError("read_only requires control:=none")
    if control == "admittance" and not collision_force_limit:
        raise ValueError("admittance requires collision_force_limit:=true")
    xacro_file = PathJoinSubstitution([
        FindPackageShare("dual_crx_control"), "urdf", "dual_crx.urdf.xacro",
    ])
    robot_description = ParameterValue(Command([
        "xacro ", xacro_file,
        " enable_left:=", str(side == "left").lower(),
        " enable_right:=", str(side == "right").lower(),
    ]), value_type=str)
    driver_xacro = PathJoinSubstitution([
        FindPackageShare("fanuc_hardware_interface"), "robot", "crx5ia.urdf.xacro",
    ]).perform(context)
    controllers = PathJoinSubstitution([
        FindPackageShare("dual_crx_control"), "config", "dual_arm_controllers.yaml",
    ])
    description = arm_description(
        driver_xacro, side, robot_ip, mock, read_only,
        buff_target, payload_schedules[side])
    if mock:
        # GenericSystem otherwise exposes NaN sensor states. A stationary mock
        # starts with zero wrench; physical sensor values are never overridden.
        root = ET.fromstring(description)
        for interface in root.findall("ros2_control/sensor[@name='ft_sensor']/state_interface"):
            initial = interface.find("param[@name='initial_value']")
            if initial is None:
                initial = ET.SubElement(interface, "param", name="initial_value")
            initial.text = "0.0"
        description = ET.tostring(root, encoding="unicode")
    driver_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace=f"{namespace}/{side}", parameters=[{"robot_description": description}],
        remappings=[("/tf", f"{prefix}/{side}/driver_tf"),
                    ("/tf_static", f"{prefix}/{side}/driver_tf_static")],
        output="screen",
    )
    controller_manager = Node(
        package="controller_manager", executable="ros2_control_node",
        namespace=f"{namespace}/{side}", parameters=[controllers],
        remappings=[("robot_description", f"{prefix}/{side}/robot_description")],
        output="screen",
        # fanuc_driver 2.5.0 replaces rclcpp's SIGINT handler without chaining it (FanucClient::
        # signalHandler only stops streaming), so this process ignores SIGINT. Send SIGTERM after
        # 1 s instead of the default 5 s; rclcpp then shuts down normally. Upstream: fanuc_driver#76.
        sigterm_timeout="1",
    )
    forward_spawners = [
        Node(
            package="controller_manager", executable="spawner", namespace=f"{namespace}/{side}",
            name="joint_controller_spawner", output="screen",
            arguments=["joint_state_broadcaster", "force_torque_sensor_broadcaster",
                       *([] if read_only else ["forward_position_controller"]),
                       "--controller-manager", f"{prefix}/{side}/controller_manager",
                       "--controller-manager-timeout", "180", "--param-file", controllers],
        )
        for side in active_arms
    ]
    # FANUC controller status (tp_enabled, in_error, e_stopped, motion_possible, ...).
    # Physical hardware only: the mock description lacks ConnectionStatus/motion_command_type.
    # A separate spawner keeps a status-controller failure from affecting the motion stack.
    status_spawners = [] if mock else [
        Node(
            package="controller_manager", executable="spawner", namespace=f"{namespace}/{side}",
            name="status_controller_spawner", output="screen",
            arguments=["fanuc_gpio_controller",
                       "--controller-manager", f"{prefix}/{side}/controller_manager",
                       "--controller-manager-timeout", "180", "--param-file", controllers],
        )
        for side in active_arms
    ]
    # Empty: the node's default of 3 input periods.
    timeout = LaunchConfiguration("ruckig_target_timeout").perform(context).strip()
    target_timeout = {"ruckig_target_timeout": float(timeout)} if timeout else {}
    interpolation = Node(
        package="dual_crx_control", executable="interpolation_node",
        namespace=namespace, output="screen", parameters=[{
            "active_arms": active_arms,
            "input_rate_hz": ParameterValue(LaunchConfiguration("input_rate_hz"), value_type=float),
            "method": LaunchConfiguration("method"),
            "gc_freeze": ParameterValue(LaunchConfiguration("gc_freeze"), value_type=bool),
            "acceleration_limit_fraction": ParameterValue(
                LaunchConfiguration("acceleration_limit_fraction"), value_type=float),
            "jerk_limit_fraction": ParameterValue(LaunchConfiguration("jerk_limit_fraction"), value_type=float),
            # Motion gate (interpolation/gate.py): physical arms also need FANUC robot_status.
            "require_robot_status": not mock,
            "require_limiter": collision_force_limit,
        }, target_timeout],
    )
    # A dead driver or interpolator must not leave a half-working stack: shut down everything.
    process_watch = [
        RegisterEventHandler(OnProcessExit(target_action=action, on_exit=[EmitEvent(event=Shutdown(
            reason=f"{label} exited; stopping control launch"))]))
        for action, label in ((controller_manager, f"{side} ros2_control_node"), (interpolation, "interpolation_node"))
        if not (read_only and action is interpolation)
    ]
    limiter_actions = []
    if collision_force_limit and not read_only:
        limiter = Node(
            package="dual_crx_control", executable="collision_force_limiter.py",
            namespace=namespace, output="screen", parameters=[{
                "active_arms": active_arms,
                "collision_force_threshold_n": ParameterValue(
                    LaunchConfiguration("collision_force_threshold_n"), value_type=float),
                "collision_force_lowpass_hz": ParameterValue(
                    LaunchConfiguration("collision_force_lowpass_hz"), value_type=float),
            }], respawn=False,
        )
        limiter_actions = [
            RegisterEventHandler(OnProcessExit(
                target_action=limiter, on_exit=[EmitEvent(event=Shutdown(
                    reason="Collision force limiter exited; stopping control launch"))])),
            limiter,
        ]
    else:
        limiter_actions = [LogInfo(msg=(
            "Collision force limiter disabled: read_only mode" if read_only else
            "Collision force limiter disabled: collision_force_limit=false"))]
    recovery_actions = []
    if LaunchConfiguration("auto_recover").perform(context) == "true":
        if mock or read_only:
            recovery_actions = [LogInfo(msg="auto_recover ignored: needs mock:=false and read_only:=false")]
        else:
            recovery_actions = [Node(
                package="dual_crx_control", executable="stream_recovery.py",
                namespace=namespace, output="screen", parameters=[{"active_arms": active_arms}], respawn=False,
            )]
    joint_state_merger = Node(
        package="joint_state_publisher", executable="joint_state_publisher",
        namespace=namespace, name="single_crx_joint_state_merger", output="screen",
        # The combined model makes joint_state_publisher pad missing joints with
        # zeros even with publish_default_positions=false. Use only the driver's
        # six joints here; the world state publisher below keeps calibrated TF.
        remappings=[("robot_description", f"{prefix}/{side}/robot_description")],
        parameters=[{"source_list": [f"{prefix}/{side}/joint_states"],
                     "rate": 100, "publish_default_positions": False}],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace=namespace, name="single_crx_robot_state_publisher", output="screen",
        parameters=[{"robot_description": robot_description}],
    )
    rviz = Node(
        package="rviz2", executable="rviz2", namespace=namespace, output="screen",
        remappings=[("/robot_description", f"{prefix}/robot_description")],
        arguments=["-d", PathJoinSubstitution([
            FindPackageShare("dual_crx_control"), "rviz", "dual_cartesian.rviz",
        ])],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    motion = []
    if control != "none":
        parameters = {"active_arms": active_arms}
        if control == "cartesian":
            parameters.update(
                rate=ParameterValue(LaunchConfiguration("input_rate_hz"), value_type=float),
                move_to_initial=ParameterValue(LaunchConfiguration("move_to_initial"), value_type=bool))
        motion.append(Node(
            package="dual_crx_control", namespace=namespace, output="screen",
            executable=("cartesian_sine.py" if control == "cartesian" else "admittance_hand_guiding.py"),
            parameters=[parameters],
        ))
    return [
        LogInfo(msg=payload_message),
        *process_watch,
        driver_state_publisher,
        controller_manager,
        *forward_spawners,
        *status_spawners,
        *([] if read_only else [interpolation]),
        *limiter_actions,
        *recovery_actions,
        joint_state_merger,
        robot_state_publisher,
        rviz,
        *motion,
    ]


def generate_launch_description():
    # Resolve mock/IP arguments before expanding driver Xacro descriptions.
    return LaunchDescription([
        DeclareLaunchArgument("prefix", default_value="left_", choices=["left_", "right_"],
                              description="Joint prefix selecting the only active arm"),
        DeclareLaunchArgument("control", default_value="none", choices=["none", "cartesian", "admittance"],
                              description="Optional Cartesian sine motion or admittance GUI"),
        DeclareLaunchArgument("move_to_initial", default_value="false", choices=["true", "false"],
                              description="Approach initial_pose.yaml before optional Cartesian motion"),
        DeclareLaunchArgument("mock", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("out_cmd_interp_buff_target", default_value="8",
                              description="FANUC driver command queue target; adds ~2 ms delay per entry"),
        DeclareLaunchArgument("payload_schedule", default_value="",
                              description="Override the payload schedule from config/payload.yaml (1-10)"),
        DeclareLaunchArgument("payload_check", default_value="true", choices=["true", "false"],
                              description="Before connecting, verify the schedule's mass/CG over RMI"),
        DeclareLaunchArgument("read_only", default_value="false", choices=["true", "false"],
                              description="Disable motion control, command controller and interpolation"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("auto_recover", default_value="false", choices=["true", "false"],
                              description="Restart Stream Motion automatically after the pendant is disabled "
                                          "and the controller reset (physical arms only; see docs/safety/safety_overview.md)"),
        DeclareLaunchArgument("collision_force_limit", default_value="true", choices=["true", "false"],
                              description="Latch a selected-arm stop on excessive force; disabled in read-only mode"),
        DeclareLaunchArgument("collision_force_threshold_n", default_value="20.0",
                              description="Stop the selected arm when any absolute force component exceeds this many N"),
        DeclareLaunchArgument("collision_force_lowpass_hz", default_value="100.0",
                              description="First-order low-pass cutoff on the limiter's force [Hz]; 100 is practically unfiltered, 0 = off"),
        DeclareLaunchArgument("right_robot_ip",
                              default_value=EnvironmentVariable("CRX_RIGHT_ROBOT_IP", default_value="")),
        DeclareLaunchArgument("left_robot_ip",
                              default_value=EnvironmentVariable("CRX_LEFT_ROBOT_IP", default_value="")),
        DeclareLaunchArgument("input_rate_hz", default_value="100.0"),
        DeclareLaunchArgument("gc_freeze", default_value="true", choices=["true", "false"],
                              description="Experimental: exclude existing objects from cyclic GC in the interpolator"),
        DeclareLaunchArgument("method", default_value="ruckig", choices=["linear", "cubic", "ruckig", "quintic"]),
        DeclareLaunchArgument("acceleration_limit_fraction", default_value="1.0",
                              description="Acceleration limit as a fraction of the controller J519 acceleration table (0 < f <= 1)"),
        DeclareLaunchArgument("jerk_limit_fraction", default_value="0.333",
                              description="Jerk limit as a fraction of the controller J519 jerk table (0 < f <= 1)"),
        DeclareLaunchArgument("ruckig_target_timeout", default_value="",
                              description="Seconds without a new target before a target in motion "
                                          "(velocity/acceleration given) brakes to rest; empty: 3 / input_rate_hz"),
        OpaqueFunction(function=launch_setup),
    ])
