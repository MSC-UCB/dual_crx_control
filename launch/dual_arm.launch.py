"""Canonical dual-arm bringup with one fixed CRX5IA joint-target interface.

Before use (in each terminal):
    cd /home/msc-crx/ws_fanuc
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash

Usage: ros2 launch dual_crx_control dual_arm.launch.py argument:=value
    # Mock hardware, no RViz, default Ruckig waypoint interpolation:
    ros2 launch dual_crx_control dual_arm.launch.py mock:=true rviz:=false
    # Real hardware, targets actually sent at 100 Hz:
    ros2 launch dual_crx_control dual_arm.launch.py mock:=false rviz:=false input_rate_hz:=100.0
    # List all arguments:
    ros2 launch dual_crx_control dual_arm.launch.py --show-args

Main arguments and defaults:
    mock:=true; rviz:=true; method:=ruckig (choices: linear / cubic / ruckig / quintic).
    Mock initial positions come from config/initial_pose.yaml. mock:=false uses
    measured hardware state; this launch does not command an initial-pose move.
    read_only:=true sets motion_control=0 and starts only state/wrench broadcasters,
    without the forward position controller or interpolation node.
    input_rate_hz:=100.0: expected target frequency; valid range: 0 < Hz <= 500.
    linear/cubic use 1/input_rate_hz as the transition time; match the actual input rate.
    method:=ruckig plans to each target state. A target with positions only ends at
    rest; one with velocities (and accelerations) is passed in that state, and if no
    further target follows within ruckig_target_timeout (default 3 input periods) the
    arm brakes to rest. Each target arrives no earlier than 1/input_rate_hz after it is
    planned, or as soon as the limits allow when that is later.
    acceleration_limit_fraction:=1.0 / jerk_limit_fraction:=0.333: acceleration and
    jerk limits for ruckig and quintic, each as a fraction (0 < f <= 1) of its own
    controller J519 table (full payload, most conservative bin). 1.0 is the Stream
    Motion alarm threshold. Latency depends mostly on the jerk limit; jerk above
    ~0.4 excites arm vibration (overshoot, force spikes, DCS contact stops).
    method:=quintic spreads a zero-terminal-velocity/acceleration transition over
    one nominal input period, extending it when derivative limits require more time.
    It preserves planned q/v/a on retarget; it ignores target velocities/accelerations.
    All methods output at 500 Hz; input_rate_hz does not change the sender's frequency.
    left_robot_ip and right_robot_ip are site settings. Defaults come from
    CRX_LEFT_ROBOT_IP and CRX_RIGHT_ROBOT_IP.

Input: /crx5ia/joint_targets (trajectory_msgs/JointTrajectory with one point: positions,
    optional velocities, optional accelerations (only with velocities); one complete arm or both arms).
Joint names: left_J1..left_J6 / right_J1..right_J6.
Wrench output: /crx5ia/{left,right}/force_torque_sensor_broadcaster/wrench
    (WrenchStamped; automatically activated for each arm).
Controller status (mock:=false only): /crx5ia/{left,right}/fanuc_gpio_controller/robot_status
    (fanuc_msgs/RobotStatus: tp_enabled, in_error, e_stopped, motion_possible, ...).
Payload (mock:=false only): before connecting, the launch checks that the controller's
    payload schedule matches config/payload.yaml and exits on mismatch
    (payload_schedule:=N to override the number, payload_check:=false to skip).
This launch starts the control stack. Run a motion script in another terminal, e.g.:
    ros2 run dual_crx_control joint_sine.py --arms left --joint 1 --amplitude-deg 1 --period 4 --duration 10 --rate 50
Joint test scripts write their recordings and an HTML report to runs/<time>_<script>/.
"""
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
    namespace = "crx5ia"
    prefix = f"/{namespace}"
    mock = LaunchConfiguration("mock").perform(context) == "true"
    read_only = LaunchConfiguration("read_only").perform(context) == "true"
    buff_target = int(LaunchConfiguration("out_cmd_interp_buff_target").perform(context))
    robot_ips = {side: LaunchConfiguration(f"{side}_robot_ip").perform(context)
                 for side in ("right", "left")}
    if not mock:
        robot_ips = {side: require_controller_address(side, ip) for side, ip in robot_ips.items()}
    # Refuse a second stack on this domain (mock or physical) before touching any controller.
    refuse_running_stack(("right", "left"), interpolation=not read_only)
    # Verify the controller's payload schedule over RMI before any driver process starts.
    payload_schedules, payload_message = launch_payload(
        list(robot_ips.items()),
        mock, LaunchConfiguration("payload_check").perform(context) == "true",
        LaunchConfiguration("payload_schedule").perform(context))
    collision_force_limit = LaunchConfiguration("collision_force_limit").perform(context) == "true"
    xacro_file = PathJoinSubstitution([
        FindPackageShare("dual_crx_control"), "urdf", "dual_crx.urdf.xacro",
    ])
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    driver_xacro = PathJoinSubstitution([
        FindPackageShare("fanuc_hardware_interface"), "robot", "crx5ia.urdf.xacro",
    ]).perform(context)
    controllers = PathJoinSubstitution([
        FindPackageShare("dual_crx_control"), "config", "dual_arm_controllers.yaml",
    ])
    right_description = arm_description(
        driver_xacro, "right", robot_ips["right"], mock, read_only,
        buff_target, payload_schedules["right"])
    left_description = arm_description(
        driver_xacro, "left", robot_ips["left"], mock, read_only,
        buff_target, payload_schedules["left"])

    # Driver descriptions own controller interfaces; the combined model owns global TF.
    right_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace=f"{namespace}/right", parameters=[{"robot_description": right_description}],
        remappings=[("/tf", f"{prefix}/right/driver_tf"),
                    ("/tf_static", f"{prefix}/right/driver_tf_static")],
        output="screen",
    )
    left_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace=f"{namespace}/left", parameters=[{"robot_description": left_description}],
        remappings=[("/tf", f"{prefix}/left/driver_tf"),
                    ("/tf_static", f"{prefix}/left/driver_tf_static")],
        output="screen",
    )
    robot1 = Node(
        package="controller_manager", executable="ros2_control_node",
        namespace=f"{namespace}/right", parameters=[controllers],
        remappings=[("robot_description", f"{prefix}/right/robot_description")],
        output="screen",
        # fanuc_driver 2.5.0 replaces rclcpp's SIGINT handler without chaining it (FanucClient::
        # signalHandler only stops streaming), so this process ignores SIGINT. Send SIGTERM after
        # 1 s instead of the default 5 s; rclcpp then shuts down normally. Upstream: fanuc_driver#76.
        sigterm_timeout="1",
    )
    robot2 = Node(
        package="controller_manager", executable="ros2_control_node",
        namespace=f"{namespace}/left", parameters=[controllers],
        remappings=[("robot_description", f"{prefix}/left/robot_description")],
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
        for side in ("right", "left")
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
        for side in ("right", "left")
    ]
    # Empty: the node's default of 3 input periods.
    timeout = LaunchConfiguration("ruckig_target_timeout").perform(context).strip()
    target_timeout = {"ruckig_target_timeout": float(timeout)} if timeout else {}
    interpolation = Node(
        package="dual_crx_control", executable="interpolation_node",
        namespace=namespace, output="screen", parameters=[{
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
        for action, label in ((robot1, "right ros2_control_node"), (robot2, "left ros2_control_node"),
                              (interpolation, "interpolation_node"))
        if not (read_only and action is interpolation)
    ]
    limiter_actions = []
    if collision_force_limit and not read_only:
        limiter = Node(
            package="dual_crx_control", executable="collision_force_limiter.py",
            namespace=namespace, output="screen", parameters=[{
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
                namespace=namespace, output="screen", respawn=False,
            )]
    joint_state_merger = Node(
        package="joint_state_publisher", executable="joint_state_publisher",
        namespace=namespace, name="dual_crx_joint_state_merger", output="screen",
        parameters=[{"robot_description": robot_description,
                     "source_list": [f"{prefix}/left/joint_states", f"{prefix}/right/joint_states"],
                     "rate": 100, "publish_default_positions": False}],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        namespace=namespace, name="dual_crx_robot_state_publisher", output="screen",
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
    return [
        LogInfo(msg=payload_message),
        *process_watch,
        right_state_publisher,
        left_state_publisher,
        robot1,
        robot2,
        *forward_spawners,
        *status_spawners,
        *([] if read_only else [interpolation]),
        *limiter_actions,
        *recovery_actions,
        joint_state_merger,
        robot_state_publisher,
        rviz,
    ]


def generate_launch_description():
    # Resolve mock/IP arguments before expanding driver Xacro descriptions.
    return LaunchDescription([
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
                              description="Latch a dual-arm stop on excessive force; disabled in read-only mode"),
        DeclareLaunchArgument("collision_force_threshold_n", default_value="20.0",
                              description="Stop both arms when any absolute force component exceeds this many N"),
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
