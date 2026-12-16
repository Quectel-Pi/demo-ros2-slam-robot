# Wire the selected localization source to route planning and the velocity output chain.
"""Online mapping or known-map localization with Nav2 and an opt-in motor bridge."""

import math
from pathlib import Path

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue

# base_link envelope: front 0.10, rear 0.13, sides 0.09, plus 1 cm margin.
MEASURED_FOOTPRINT = "[[0.11, 0.10], [0.11, -0.10], [-0.14, -0.10], [-0.14, 0.10]]"


# Fail on unexpected exits and attempt a separate zero-duty stop if the motor bridge died.
def _unexpected_exit(event, context):
    if context.is_shutdown:
        return []
    if getattr(event, "process_name", None) in ("rover_motor_bridge", "rover-motor-bridge"):
        try:
            from rover_control.motor_safety import stop_motor
            if stop_motor(LaunchConfiguration("motor_config").perform(context)):
                print("Motor safety stop sent after bridge exit", flush=True)
        except Exception as exc:
            print(f"Motor safety stop failed: {exc}", flush=True)
    raise RuntimeError(
        f"Navigation component {event.process_name} exited unexpectedly ({event.returncode})")


# Resolve the selected mode before wiring Nav2, localization, velocity topics and optional guards.
def _navigation_actions(context):
    project = Path(__file__).resolve().parent.parent
    radius = float(LaunchConfiguration("robot_radius").perform(context))
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("robot_radius must be a finite positive measured radius in meters")
    mode = LaunchConfiguration("web_mode").perform(context)
    map_yaml = LaunchConfiguration("map_yaml").perform(context)
    guard_enabled = context.launch_configurations.get(
        "start_forward_stop_guard", "false") == "true"
    offline_corridor = context.launch_configurations.get("offline_corridor", "").strip()
    precheck_corridor = context.launch_configurations.get("corridor_precheck", "").strip()
    trial_corridor = context.launch_configurations.get("corridor_trial", "").strip()
    if sum(map(bool, (offline_corridor, precheck_corridor, trial_corridor))) > 1:
        raise ValueError("Corridor modes are mutually exclusive")
    corridor_arg = offline_corridor or precheck_corridor or trial_corridor
    nav2_profile = context.launch_configurations.get("nav2_profile", "formal")
    operator = mode == "operator"
    operator_hardware = False
    if operator:
        if nav2_profile != "formal":
            raise ValueError("Operator mode requires the formal Nav2 profile")
        if LaunchConfiguration("start_motor_bridge").perform(context) == "true":
            from rover_control import DriveConfig
            operator_hardware = DriveConfig.load(
                LaunchConfiguration("motor_config").perform(context)).hardware_enabled
    if corridor_arg:
        from frontier_exploration import CorridorBounds

        corridor_mode = ("corridor_trial" if trial_corridor else
                         "corridor_precheck" if precheck_corridor else "offline_corridor")
        mapping_enabled = LaunchConfiguration("start_mapping").perform(context) == "true"
        motor_enabled = LaunchConfiguration("start_motor_bridge").perform(context) == "true"
        if (mode not in ("exploration", "operator") or map_yaml or guard_enabled
                or mapping_enabled == bool(offline_corridor) or motor_enabled != bool(trial_corridor)):
            raise ValueError(f"Invalid mapping or motion settings for {corridor_mode}")
        if nav2_profile != "formal":
            raise ValueError(f"{corridor_mode} requires the formal Nav2 profile")
        corridor = CorridorBounds.from_argument(corridor_arg)
        footprint = yaml.safe_load(context.launch_configurations.get("footprint", MEASURED_FOOTPRINT))
        footprint_radius = max((math.hypot(abs(x) + 0.01, abs(y) + 0.01)
                                for x, y in (footprint or [])), default=0.0)
        if corridor.clearance_m < max(radius, footprint_radius):
            raise ValueError(f"{corridor_mode} clearance must cover the configured footprint")
    operator_guard = operator and guard_enabled
    smoothed_topic = ("/cmd_vel_corridor_input" if corridor_arg else
                      "/cmd_vel_operator_nav_raw" if operator_guard else
                      "/cmd_vel_operator_nav" if operator else "/cmd_vel")
    guard_cmd_topic = (smoothed_topic if operator_guard else
                       "/cmd_vel_test" if mode == "test" else "/cmd_vel")
    guard_options = ""
    stamped_guard = False
    if operator_guard:
        footprint = yaml.safe_load(context.launch_configurations.get("footprint", MEASURED_FOOTPRINT))
        guard_radius = max(radius, max((math.hypot(abs(x) + 0.01, abs(y) + 0.01)
                                       for x, y in (footprint or [])), default=0.0))
        stamped_guard = LaunchConfiguration("stamped_operator_guard").perform(context) == "true"
        output_topic = "/cmd_vel_operator_nav_stamped" if stamped_guard else "/cmd_vel_operator_nav"
        guard_options = (f" --safe-command-topic {output_topic} --require-fresh-scan"
                         + (" --stamped-output" if stamped_guard else "")
                         + f" --detour-radius {guard_radius}")
    hold_resume = (operator_guard and
                   EnvironmentVariable("ROVER_OPERATOR_NAV_HOLD_RESUME", default_value="false").perform(context) == "true")
    pose_tree = "navigate_hold_resume.xml" if hold_resume else "navigate_to_pose.xml"
    motor_cmd_topic = ("/cmd_vel_corridor_checked" if trial_corridor else
                       "/cmd_vel_operator" if operator else
                       "/cmd_vel_safe" if guard_enabled else guard_cmd_topic)
    localization = []
    if map_yaml:
        if LaunchConfiguration("start_mapping").perform(context) == "true":
            raise ValueError("map_yaml requires start_mapping:=false to avoid duplicate map transforms")
        map_path = Path(map_yaml).expanduser().resolve()
        if not map_path.is_file():
            raise ValueError(f"Map YAML file not found: {map_path}")
        localization = [
            Node(package="nav2_map_server", executable="map_server", name="map_server",
                 parameters=[{"yaml_filename": ParameterValue(str(map_path), value_type=str)}],
                 output="screen"),
            Node(package="nav2_amcl", executable="amcl", name="amcl",
                 parameters=[str(project / "config" / "rover_amcl.yaml")], output="screen"),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_localization",
                 parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
                 output="screen"),
        ]
    goal_tolerance = 0.2 if mode == "exploration" else 0.1
    parameters = ParameterFile(str(project / "config" / "rover_nav2.yaml"), allow_substs=True)
    planner_overrides = {"GridBased.tolerance": goal_tolerance if operator or mode == "exploration" else 0.0}
    if operator and map_yaml:
        # Dijkstra extracts paths from the recorded costmap where NavFn's A* intermittently failed.
        planner_overrides["GridBased.use_astar"] = False
    planner_parameters = [parameters, planner_overrides]
    controller_overrides = {
        "general_goal_checker.xy_goal_tolerance": goal_tolerance,
        "FollowPath.xy_goal_tolerance": 0.05 if corridor_arg or mode == "exploration" else goal_tolerance,
    }
    if operator and not corridor_arg:
        # Humble publishes zero velocity while waiting for a DWB controller exception to recover.
        controller_overrides["failure_tolerance"] = 0.5
    if operator and not map_yaml and not corridor_arg:
        # The live SLAM transform lagged the DWB pose stamp by up to 0.284 s on M2.
        controller_overrides["FollowPath.transform_tolerance"] = 0.30
        controller_overrides.update({
            "goal_checker_plugins": ["general_goal_checker", "frontier_goal_checker"],
            "frontier_goal_checker.plugin": "nav2_controller::SimpleGoalChecker",
            "frontier_goal_checker.xy_goal_tolerance": goal_tolerance,
            "frontier_goal_checker.yaw_goal_tolerance": math.pi,
            "frontier_goal_checker.stateful": True,
        })
    if corridor_arg or mode == "exploration":
        # Exploration goals only need a position; a final heading requirement can
        # stop DWB before the goal checker accepts the pose.
        controller_overrides["general_goal_checker.yaw_goal_tolerance"] = math.pi
    if mode == "test" and nav2_profile == "test":
        planner_overrides["GridBased.allow_unknown"] = True
        controller_overrides.update({"FollowPath.max_vel_x": 0.10,
                                     "FollowPath.max_speed_xy": 0.10,
                                     "FollowPath.Oscillation.scale": 5.0})
    if corridor_arg:
        planner_overrides["GridBased.tolerance"] = 0.0
        controller_overrides["FollowPath.publish_local_plan"] = True
        planner_parameters.append(str(project / "config" / "rover_corridor_costmap.yaml"))
    smoother_overrides = {}
    if trial_corridor:
        from rover_control.corridor_gate import TRIAL_LINEAR_MPS, TRIAL_YAW_RADPS

        controller_overrides.update({
            "FollowPath.max_vel_x": TRIAL_LINEAR_MPS,
            "FollowPath.min_vel_x": -TRIAL_LINEAR_MPS,
            "FollowPath.max_vel_y": TRIAL_LINEAR_MPS,
            "FollowPath.min_vel_y": -TRIAL_LINEAR_MPS,
            "FollowPath.max_speed_xy": TRIAL_LINEAR_MPS,
            "FollowPath.max_vel_theta": TRIAL_YAW_RADPS,
        })
        limits = [TRIAL_LINEAR_MPS, TRIAL_LINEAR_MPS, TRIAL_YAW_RADPS]
        smoother_overrides = {"max_velocity": limits, "min_velocity": [-limit for limit in limits]}
    servers = ["planner_server", "controller_server", "bt_navigator", "velocity_smoother"]
    web_executable = {"read_only": "rover-web-ros-state",
                      "test": "rover-web-test"}.get(mode, "rover-web-ros-nav")
    operator_sensors = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(project / "launch" / "rover_sensors_web.launch.py")),
        launch_arguments={**{name: LaunchConfiguration(name)
                             for name in ("laser_x", "laser_y", "laser_z", "laser_yaw")},
                          "start_web": "false", "start_camera": LaunchConfiguration("start_camera")}.items(),
    )] if operator and map_yaml else []
    return [
        SetLaunchConfiguration("inflation_radius", str(max(0.20, radius + 0.04))),
        SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            EnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE",
                                default_value=str(project / "config" / "rover_fastdds.xml"))),
        RegisterEventHandler(OnProcessExit(on_exit=_unexpected_exit)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(project / "launch" / "rover_mapping.launch.py")),
            condition=IfCondition(LaunchConfiguration("start_mapping")),
            launch_arguments={
                **{name: LaunchConfiguration(name)
                   for name in ("laser_x", "laser_y", "laser_z", "laser_yaw")},
                "start_web": "false",
                "start_camera": "false" if corridor_arg else LaunchConfiguration("start_camera"),
            }.items(),
        ),
        *operator_sensors,
        *localization,
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=planner_parameters, output="screen"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[parameters, controller_overrides],
             remappings=[("cmd_vel", "/cmd_vel_nav")], output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[parameters, {
                 "default_nav_to_pose_bt_xml": str(project / "config" / pose_tree),
                 "default_nav_through_poses_bt_xml": str(
                     project / "config" / "navigate_through_poses.xml"),
             }], output="screen"),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother",
             name="velocity_smoother", parameters=[parameters, smoother_overrides],
             remappings=[("cmd_vel", "/cmd_vel_nav"), ("cmd_vel_smoothed", smoothed_topic)],
             output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[{"use_sim_time": False, "autostart": not map_yaml, "node_names": servers}],
             output="screen"),
        ExecuteProcess(
            cmd=[web_executable],
            condition=IfCondition(LaunchConfiguration("start_web")),
            additional_env={"ROVER_ENABLE_EXPLORATION": (
                                "true" if mode == "exploration" or (operator and not map_yaml) else "false"),
                            "ROVER_OPERATOR": str(operator).lower(),
                            "ROVER_OPERATOR_HARDWARE": str(operator_hardware).lower(),
                            "ROVER_OPERATOR_KNOWN_MAP": str(operator and bool(map_yaml)).lower(),
                            "ROVER_STAMPED_OPERATOR_GUARD": str(stamped_guard).lower(),
                            "ROVER_OPERATOR_MAP_YAML": map_yaml if operator else "",
                            "ROVER_OPERATOR_SLAM": str(operator and LaunchConfiguration(
                                "start_mapping").perform(context) == "true").lower(),
                            "ROVER_NAV2_PROFILE": nav2_profile,
                            "ROVER_OFFLINE_CORRIDOR": offline_corridor,
                            "ROVER_CORRIDOR_PRECHECK": precheck_corridor,
                            "ROVER_CORRIDOR_TRIAL": trial_corridor},
            output="screen",
        ),
        ExecuteProcess(
            cmd=["bash", "-lc",
                 f"export PYTHONPATH={project / 'src'}"
                 "${PYTHONPATH:+:$PYTHONPATH}; "
                 f"exec python3 -m rover_control.forward_stop_guard "
                 f"--config {project / 'forward_stop_guard.json'} --command-topic {guard_cmd_topic}"
                 f"{guard_options}"],
            condition=IfCondition(LaunchConfiguration("start_forward_stop_guard")),
            output="screen",
        ),
        ExecuteProcess(
            cmd=["rover-motor-bridge", "--config", LaunchConfiguration("motor_config"),
                 "--require-navigation-sensors", "--cmd-topic", motor_cmd_topic],
            name="rover_motor_bridge",
            condition=IfCondition(LaunchConfiguration("start_motor_bridge")),
            output="screen",
        ),
    ]


# Declare runtime options and defer node construction until launch arguments are available.
def generate_launch_description():
    project = Path(__file__).resolve().parent.parent
    return LaunchDescription([
        *[DeclareLaunchArgument(name) for name in ("laser_x", "laser_y", "laser_z", "laser_yaw")],
        DeclareLaunchArgument("robot_radius",
                              description="Measured circumscribed radius including attachments (m)"),
        DeclareLaunchArgument("footprint", default_value=MEASURED_FOOTPRINT,
                              description="Measured rectangular footprint in base_link (m); "
                                          "empty keeps the robot_radius circle"),
        DeclareLaunchArgument("start_mapping", default_value="true", choices=["true", "false"],
                              description="Start the existing sensor/mapping stack"),
        DeclareLaunchArgument("map_yaml", default_value="",
                              description="Static map YAML; requires start_mapping:=false. "
                                          "Activate navigation after setting the initial pose."),
        DeclareLaunchArgument("web_mode", default_value="read_only",
                              choices=["read_only", "navigation", "exploration", "operator", "test"]),
        DeclareLaunchArgument("nav2_profile", default_value="formal",
                              choices=["formal", "test"],
                              description="Formal config keeps allow_unknown=false; test profile "
                                          "enables unknown-space goals and 0.10 m/s"),
        DeclareLaunchArgument("offline_corridor", default_value="",
                              description="Simulation only: start_x start_y end_x end_y width "
                                          "clearance in the map frame (m)"),
        DeclareLaunchArgument("corridor_precheck", default_value="",
                              description="Live mapping, motion disabled: start_x start_y end_x end_y "
                                          "width clearance in the map frame (m)"),
        DeclareLaunchArgument("corridor_trial", default_value="",
                              description="Supervised live trial: start_x start_y end_x end_y "
                                          "width clearance in the map frame (m)"),
        DeclareLaunchArgument("start_motor_bridge", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("start_web", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("start_camera", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("stamped_operator_guard", default_value="false",
                              description="Timestamp operator navigation commands at the forward guard"),
        DeclareLaunchArgument("start_forward_stop_guard", default_value="false",
                              choices=["true", "false"],
                              description="Hold for 30 s, resume when clear, or check a Nav2 detour"),
        DeclareLaunchArgument("motor_config", default_value=str(project / "config.json")),
        OpaqueFunction(function=_navigation_actions),
    ])
