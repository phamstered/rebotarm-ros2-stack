import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def validate_trajectory_drive(context):
    drive = LaunchConfiguration('trajectory_drive_mode').perform(context)
    position = LaunchConfiguration('position_controller').perform(context)
    gravity = LaunchConfiguration('enable_gravity_controller').perform(context).lower() == 'true'
    calibration = LaunchConfiguration('enable_joint4_calibration').perform(context).lower() == 'true'
    profile = LaunchConfiguration('trajectory_profile', default='custom').perform(context)
    expected = {'trajectory_mit': ('MIT', True), 'trajectory_pos_vel': ('POS_VEL', False)}
    if profile != 'custom' and (profile not in expected or
            (drive, gravity) != expected[profile] or position != 'trajectory' or calibration):
        raise ValueError('Trajectory profile conflicts with drive/gravity/controller configuration')
    preset = LaunchConfiguration('identification', default='none').perform(context)
    presets = {'gravity': 'trajectory_mit', 'friction': 'trajectory_mit',
               'gravity_pos_vel': 'trajectory_pos_vel'}
    if preset != 'none' and (
            profile != presets.get(preset) or LaunchConfiguration('state_only').perform(context) != 'false'
            or (preset != 'friction' and LaunchConfiguration('enable_gripper').perform(context) != 'true')):
        raise ValueError('identification requires its matching profile and gravity requires gripper')
    speed = float(LaunchConfiguration('pos_vel_velocity_limit').perform(context))
    rate = LaunchConfiguration('control_rate_hz', default='100').perform(context)
    if rate not in ('100', '200', '250') or (rate != '100' and (drive == 'legacy' or calibration)):
        raise ValueError('control_rate_hz requires managed MIT or POS_VEL for 200/250 Hz')
    if drive not in ('legacy', 'MIT', 'POS_VEL'):
        raise ValueError('Unknown trajectory_drive_mode')
    if drive != 'legacy' and position != 'trajectory':
        raise ValueError('Managed drive selection requires position_controller=trajectory')
    if drive == 'POS_VEL' and (gravity or calibration):
        raise ValueError('POS_VEL cannot run gravity/effort or joint4 calibration controllers')
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('POS_VEL speed limit must be finite and positive (motor rad/s)')
    return []


def controller_files(context, base):
    # ROS loads these files in order, including for controllers spawned later.
    preset = LaunchConfiguration('identification', default='none').perform(context)
    if preset in ('gravity', 'gravity_pos_vel'):
        # No general-purpose position or effort controller in this profile.
        dedicated = base.with_name('arm_gravity_id.yaml')
        if not dedicated.is_file():
            raise FileNotFoundError(f'Missing identification parameters: {dedicated}')
        if preset == 'gravity_pos_vel':
            reader = base.with_name('arm_gravity_id_pos_vel.yaml')
            if not reader.is_file():
                raise FileNotFoundError(f'Missing POS_VEL identification parameters: {reader}')
            return [dedicated, reader]
        return [dedicated]
    if LaunchConfiguration('trajectory_drive_mode').perform(context) != 'MIT':
        return [base]
    overlay = base.with_name('arm_trajectory_mit.yaml')
    if not overlay.is_file():
        raise FileNotFoundError(f'Missing MIT trajectory parameters: {overlay}')
    return [base, overlay]


def generate_launch_description():
    package_share = FindPackageShare('microros_stm32h723_bridge')
    xacro_file = PathJoinSubstitution(
        [package_share, 'urdf', 'rebotarm.arm.micro_ros.xacro'])
    controllers_file = PathJoinSubstitution(
        [package_share, 'config', 'arm_controllers.yaml'])
    default_gains_file = PathJoinSubstitution(
        [package_share, 'config', 'arm_mit_gains.yaml'])
    gains_file = LaunchConfiguration('gains_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    state_only = LaunchConfiguration('state_only')
    position_controller = LaunchConfiguration('position_controller')
    enable_gravity_controller = LaunchConfiguration('enable_gravity_controller')
    enable_joint4_calibration = LaunchConfiguration('enable_joint4_calibration')
    enable_gripper = LaunchConfiguration('enable_gripper')
    gravity_tuning = IfCondition(PythonExpression([
        "'", position_controller, "' == 'none' and ('",
        enable_gravity_controller, "'.lower() == 'true' or '",
        enable_joint4_calibration, "'.lower() == 'true') and '",
        state_only, "' == 'false'",
    ]))
    normal_control = IfCondition(PythonExpression([
        "not ('", position_controller, "' == 'none' and ('",
        enable_gravity_controller, "'.lower() == 'true' or '",
        enable_joint4_calibration, "'.lower() == 'true')) and '",
        state_only, "' == 'false'",
    ]))
    teleop_active = IfCondition(PythonExpression([
        "'", position_controller, "' == 'teleop' and '", state_only, "' == 'false'",
    ]))
    teleop_inactive = IfCondition(PythonExpression([
        "'", position_controller, "' == 'trajectory' and '", state_only, "' == 'false'",
    ]))
    trajectory_active = IfCondition(PythonExpression([
        "'", position_controller, "' == 'trajectory' and '", state_only, "' == 'false'",
    ]))
    trajectory_inactive = IfCondition(PythonExpression([
        "'", position_controller, "' == 'teleop' and '", state_only, "' == 'false'",
    ]))
    gravity_active = IfCondition(PythonExpression([
        "'", enable_gravity_controller, "'.lower() == 'true' and '",
        enable_joint4_calibration, "'.lower() != 'true' and '",
        position_controller, "' != 'none' and '",
        state_only, "' == 'false'",
    ]))
    gravity_inactive = IfCondition(PythonExpression([
        "('", enable_gravity_controller, "'.lower() != 'true' or '",
        position_controller, "' == 'none' or '",
        enable_joint4_calibration, "'.lower() == 'true') and '",
        state_only, "' == 'false'",
    ]))
    calibration_inactive = IfCondition(PythonExpression([
        "'", state_only, "' == 'false'",
    ]))
    gripper_teleop_active = IfCondition(PythonExpression([
        "'", enable_gripper, "'.lower() == 'true' and '",
        position_controller, "' == 'teleop' and '",
        state_only, "' == 'false'",
    ]))
    gripper_trajectory_active = IfCondition(PythonExpression([
        "'", enable_gripper, "'.lower() == 'true' and '",
        position_controller, "' == 'trajectory' and '",
        state_only, "' == 'false'",
    ]))

    robot_description = {
        'robot_description': ParameterValue(Command([
            FindExecutable(name='xacro'), ' ', xacro_file,
            ' gains_file:=', gains_file,
            ' enable_gripper:=', enable_gripper,
            ' identification:=', LaunchConfiguration('identification'),
            ' trajectory_drive_mode:=', LaunchConfiguration('trajectory_drive_mode'),
            ' pos_vel_velocity_limit:=', LaunchConfiguration('pos_vel_velocity_limit'),
            ' require_motor_control_status:=', LaunchConfiguration('require_motor_control_status'),
            ' drag_teaching:=', PythonExpression(["'true' if '", position_controller, "' == 'teaching' else 'false'"]),
        ]), value_type=str)
    }

    legacy_active_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=normal_control,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gripper_trajectory_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=gripper_trajectory_active,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'arm_trajectory_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=trajectory_active,
        ),
    ]

    def normal_manager(context):
        base = Path(controllers_file.perform(context))
        drive = LaunchConfiguration('trajectory_drive_mode').perform(context)
        settings = {'use_sim_time': use_sim_time}
        files = controller_files(context, base)
        if drive != 'legacy':
            # A wildcard settings dictionary does not override the named
            # controller_manager entry from arm_controllers.yaml on Humble.
            rate = LaunchConfiguration('control_rate_hz').perform(context)
            if rate != '100':
                override = base.with_name(f'arm_rate_{rate}.yaml')
                if not override.is_file():
                    raise FileNotFoundError(f'Missing manager rate parameters: {override}')
                files.append(override)
            settings['hardware_components_initial_state'] = {'inactive': ['Stm32H723ArmSystem']}
        manager = Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                robot_description,
                *files,
                settings,
            ],
            output='screen',
        )
        if drive == 'legacy':
            return [manager, *legacy_active_spawners]

        # Load and configure before taking a lease. After the first hold ACK
        # the same process performs a single STRICT group switch, no spawners.
        def after_start(event, context):
            if context.is_shutdown:
                return []
            gravity = (enable_gravity_controller.perform(context).lower() == 'true'
                       and enable_joint4_calibration.perform(context).lower() != 'true')
            return [Node(
                package='microros_stm32h723_bridge', executable='activate_pos_vel.py',
                arguments=[str(event.pid), drive, str(gravity).lower(),
                           enable_gripper.perform(context).lower(),
                           '--identification', LaunchConfiguration('identification')], output='screen')]

        return [RegisterEventHandler(OnProcessStart(target_action=manager, on_start=after_start)), manager]

    actions = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('identification', default_value='none', choices=['none', 'gravity', 'gravity_pos_vel', 'friction']),
        DeclareLaunchArgument('trajectory_profile', default_value='custom',
                              choices=['custom', 'trajectory_mit', 'trajectory_pos_vel']),
        DeclareLaunchArgument(
            'require_motor_control_status', default_value='false', choices=['true', 'false'],
            description='Require fresh V2 MIT readback even before discovering a V2 endpoint.'),
        DeclareLaunchArgument(
            'gains_file',
            default_value=default_gains_file,
            description='MIT gain profile loaded by MicroRosSystem.',
        ),
        DeclareLaunchArgument(
            'position_controller',
            default_value='teleop',
            description='Active position controller: teleop, trajectory, or none.',
            choices=['teleop', 'trajectory', 'teaching', 'none'],
        ),
        DeclareLaunchArgument(
            'enable_gravity_controller',
            default_value='false',
            description='Activate the independent effort-only gravity controller.',
        ),
        DeclareLaunchArgument(
            'enable_joint4_calibration',
            default_value='false',
            description=(
                'Load joint4 calibration mode for explicit activation by the '
                'guarded startup helper.'),
        ),
        DeclareLaunchArgument(
            'enable_gripper',
            default_value='false',
            description=(
                'Export and activate the calibrated gripper position path.'),
        ),
        DeclareLaunchArgument(
            'state_only',
            default_value='false',
            description=(
                'Publish STM32 feedback and robot description without '
                'starting ros2_control or command controllers.'),
        ),
        DeclareLaunchArgument(
            'control_rate_hz', default_value='100', choices=['100', '200', '250'],
            description='Managed trajectory manager rate. Opt in to 200 or 250 Hz after validation.'),
        DeclareLaunchArgument(
            'trajectory_drive_mode', default_value='legacy', choices=['legacy', 'MIT', 'POS_VEL'],
            description='Explicit managed trajectory drive; requires prior verified DISABLE.'),
        DeclareLaunchArgument(
            'pos_vel_velocity_limit', default_value='0.2',
            description='Positive motor-side POS_VEL speed cap in rad/s, including gripper motor.'),
        OpaqueFunction(function=validate_trajectory_drive),
        OpaqueFunction(function=normal_manager, condition=normal_control),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                robot_description,
                controllers_file,
                {
                    'use_sim_time': use_sim_time,
                    'hardware_components_initial_state': {
                        'inactive': ['Stm32H723ArmSystem'],
                    },
                },
            ],
            output='screen',
            condition=gravity_tuning,
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                robot_description,
                {'use_sim_time': use_sim_time, 'ignore_timestamp': True},
            ],
            # Guarded TF feedback is limited at 20 Hz using monotonic time.
            # ignore_timestamp bypasses RSP's old-epoch throttle, not our guard.
            # The ros2_control broadcaster can keep publishing its last joint
            # positions after the hardware component becomes unconfigured.
            # TF must follow the same live feedback used by Robot View.
            remappings=[('/joint_states', '/robot_feedback/tf_joint_states')],
            output='screen',
        ),
        Node(
            package='microros_stm32h723_bridge',
            executable='stm32_state_republisher.py',
            name='stm32_state_republisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'include_gripper': enable_gripper,
                'gripper_position_scale': -0.008612826752,
                'gripper_position_offset': 0.004282757541,
            }],
            output='screen',
            condition=IfCondition(state_only),
        ),
        Node(
            package='microros_stm32h723_bridge',
            executable='stm32_state_republisher.py',
            name='robot_feedback_republisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'include_gripper': enable_gripper,
                'output_topic': '/robot_feedback/joint_states',
                'publish_tf_feedback': True,
                'gripper_position_scale': -0.008612826752,
                'gripper_position_offset': 0.004282757541,
            }],
            output='screen',
        ),
    ]
    legacy_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gripper_teleop_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=gripper_teleop_active,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=gravity_tuning,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gravity_compensation_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=gravity_active,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'gravity_compensation_controller', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=gravity_inactive,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint4_calibration_controller', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=calibration_inactive,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'arm_trajectory_controller', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=trajectory_inactive,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'arm_teleop_controller',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=teleop_active,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'arm_teleop_controller', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=teleop_inactive,
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'vla_position_controller', '--inactive',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
            condition=normal_control,
        ),
    ]

    def extra_spawners(context):
        return legacy_spawners if LaunchConfiguration('trajectory_drive_mode').perform(context) == 'legacy' else []

    actions.append(OpaqueFunction(function=extra_spawners))
    return LaunchDescription(actions)
