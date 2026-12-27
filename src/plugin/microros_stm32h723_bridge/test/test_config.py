import ast
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).parents[1]
ARM_EFFORT_LIMITS = [27.0 * 0.9] * 3 + [7.0 * 0.9] * 3


def test_all_gain_groups_have_seven_finite_nonnegative_values():
    config = yaml.safe_load((PACKAGE_ROOT / 'config' / 'mit_gains.yaml').read_text())
    for group_name in ('return', 'hold', 'track', 'idle'):
        for field in ('kp', 'kd'):
            values = config[group_name][field]
            assert len(values) == 7
            assert all(isinstance(value, (int, float)) and value >= 0 for value in values)
    assert len(config['effort_limits']) == 7
    assert config['effort_limits'] == ARM_EFFORT_LIMITS + [6.3]
    assert config['track']['kp'][6] == 100.0
    assert config['track']['kd'][6] == 3.0


def test_joint_command_uses_only_fixed_size_control_arrays():
    definition = (PACKAGE_ROOT / 'msg' / 'JointCommand.msg').read_text()
    for field in ('position', 'velocity', 'kp', 'kd', 'effort'):
        assert f'float32[7] {field}' in definition
    assert 'string[]' not in definition
    assert 'float64[]' not in definition


def test_hardware_status_exposes_active_mask_and_ack_sequence():
    definition = (PACKAGE_ROOT / 'msg' / 'HardwareStatus.msg').read_text()
    assert 'uint32 last_command_sequence' in definition
    assert 'uint32 active_joint_mask' in definition
    assert 'uint16 fault_code' in definition


def test_state_only_launch_uses_read_only_republisher():
    launch_source = (
        PACKAGE_ROOT / 'launch' / 'stm32h723_arm.launch.py'
    ).read_text()
    assert "'state_only'" in launch_source
    assert "default_value='false'" in launch_source
    assert "executable='stm32_state_republisher.py'" in launch_source
    assert 'condition=IfCondition(state_only)' in launch_source
    assert launch_source.count('condition=normal_control') == 3
    assert "'position_controller'" in launch_source
    assert "'enable_gravity_controller'" in launch_source
    assert "'enable_joint4_calibration'" in launch_source
    assert "'enable_gripper'" in launch_source
    assert "choices=['teleop', 'trajectory', 'teaching', 'none']" in launch_source
    assert 'condition=teleop_active' in launch_source
    assert 'condition=trajectory_active' in launch_source
    assert 'condition=gravity_active' in launch_source
    assert 'condition=gravity_tuning' in launch_source
    assert "'hardware_components_initial_state'" in launch_source
    assert "'inactive': ['Stm32H723ArmSystem']" in launch_source
    assert 'gravity_compensation_controller' in launch_source
    assert 'joint4_calibration_controller' in launch_source
    assert "'vla_position_controller', '--inactive'" in launch_source

    cmake_source = (PACKAGE_ROOT / 'CMakeLists.txt').read_text()
    assert 'scripts/stm32_state_republisher.py' in cmake_source


def test_robot_state_publisher_uses_live_stm32_joint_feedback():
    launch_source = (
        PACKAGE_ROOT / 'launch' / 'stm32h723_arm.launch.py'
    ).read_text()
    nodes = (
        node for node in ast.walk(ast.parse(launch_source))
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == 'Node'
        and any(
            keyword.arg == 'executable'
            and isinstance(keyword.value, ast.Constant)
            and keyword.value.value == 'robot_state_publisher'
            for keyword in node.keywords
        )
    )
    publisher = next(nodes)
    remappings = next(
        keyword.value for keyword in publisher.keywords
        if keyword.arg == 'remappings'
    )
    assert ast.literal_eval(remappings) == [
        ('/joint_states', '/robot_feedback/tf_joint_states')
    ]


def test_bringup_profile_exports_separate_position_and_effort_interfaces():
    xacro_path = (
        PACKAGE_ROOT / 'urdf' / 'rebotarm.arm.micro_ros.xacro')
    root = ET.parse(xacro_path).getroot()
    ros2_control = root.find('ros2_control')
    assert ros2_control is not None
    expected_joints = [f'joint{i}' for i in range(1, 7)]
    assert [joint.attrib['name'] for joint in ros2_control.findall('joint')] == (
        expected_joints)
    parameters = {
        item.attrib['name']: (item.text or '').strip()
        for item in ros2_control.findall('./hardware/param')
    }
    xacro_source = xacro_path.read_text()
    assert '<param name="required_joint_mask">0x3F</param>' in xacro_source
    assert '<param name="required_joint_mask">0x7F</param>' in xacro_source
    assert parameters['gripper_position_scale'] == '-0.008612826752'
    assert parameters['gripper_position_offset'] == '0.004282757541'
    assert 'enable_gravity_compensation' not in parameters
    assert 'model_urdf_path' not in parameters
    assert 'joint4_gravity_scale' not in parameters
    assert int(parameters['state_timeout_ms']) >= 500
    for joint in ros2_control.findall('joint'):
        assert [interface.attrib['name'] for interface in
                joint.findall('command_interface')] == ['position', 'effort', 'velocity']


def test_arm_arrival_baseline_preserves_deadline_and_gripper_units():
    config = yaml.safe_load((PACKAGE_ROOT / 'config/arm_controllers.yaml').read_text())
    arm = config['arm_trajectory_controller']['ros__parameters']
    assert arm['constraints']['stopped_velocity_tolerance'] == 0.1
    assert arm['constraints']['goal_time'] == 2.0
    assert arm['allow_nonzero_velocity_at_trajectory_end'] is False
    for name in arm['joints']:
        assert arm['constraints'][name]['goal'] == 0.05
    gripper = config['gripper_trajectory_controller']['ros__parameters']
    assert gripper['constraints']['stopped_velocity_tolerance'] == 0.001
    assert gripper['constraints']['gripper_finger_left_joint']['goal'] == 0.001


def test_mit_overlay_only_changes_the_six_arm_position_goals(tmp_path):
    import importlib.util
    import pytest
    from launch import LaunchContext

    path = PACKAGE_ROOT / 'launch/stm32h723_arm.launch.py'
    spec = importlib.util.spec_from_file_location('arm_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    base = PACKAGE_ROOT / 'config/arm_controllers.yaml'
    for drive in ('legacy', 'POS_VEL'):
        context.launch_configurations['trajectory_drive_mode'] = drive
        assert module.controller_files(context, base) == [base]

    context.launch_configurations['trajectory_drive_mode'] = 'MIT'
    files = module.controller_files(context, base)
    assert files == [base, base.with_name('arm_trajectory_mit.yaml')]
    assert yaml.safe_load(files[1].read_text()) == {
        'arm_trajectory_controller': {'ros__parameters': {'constraints': {
            f'joint{i}': {'goal': 0.1} for i in range(1, 7)
        }}}
    }
    with pytest.raises(FileNotFoundError, match='arm_trajectory_mit.yaml'):
        module.controller_files(context, tmp_path / base.name)


def test_bringup_controllers_claim_joints_1_to_6():
    config = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'arm_controllers.yaml').read_text())
    expected_joints = [f'joint{i}' for i in range(1, 7)]
    assert config['arm_trajectory_controller']['ros__parameters'][
        'joints'] == expected_joints
    assert config['arm_trajectory_controller']['ros__parameters'][
        'command_interfaces'] == ['position', 'velocity']
    gripper = ET.parse(PACKAGE_ROOT / 'urdf' / 'rebotarm.arm.micro_ros.xacro').getroot().find('.//joint[@name="gripper_finger_left_joint"]')
    assert [item.attrib['name'] for item in gripper.findall('command_interface')] == ['position', 'effort', 'velocity']
    assert config['arm_trajectory_controller']['ros__parameters'][
        'allow_partial_joints_goal'] is True
    manager = config['controller_manager']['ros__parameters']
    assert manager['arm_trajectory_controller']['type'] == (
        'joint_trajectory_controller/JointTrajectoryController')
    assert manager['arm_teleop_controller']['type'] == (
        'position_controllers/JointGroupPositionController')
    assert manager['gripper_teleop_controller']['type'] == (
        'position_controllers/JointGroupPositionController')
    assert manager['gravity_compensation_controller']['type'] == (
        'microros_stm32h723_bridge/GravityCompensationController')
    assert manager['joint4_calibration_controller']['type'] == (
        'microros_stm32h723_bridge/Joint4CalibrationController')
    assert manager['vla_position_controller']['type'] == (
        'microros_stm32h723_bridge/VlaPositionController')
    assert config['arm_teleop_controller']['ros__parameters']['joints'] == (
        expected_joints)
    assert config['gripper_teleop_controller']['ros__parameters']['joints'] == [
        'gripper_finger_left_joint']
    broadcaster = config['joint_state_broadcaster']['ros__parameters']
    assert 'joints' not in broadcaster
    assert broadcaster['interfaces'] == ['position', 'velocity', 'effort']
    gravity = config['gravity_compensation_controller']['ros__parameters']
    assert gravity['joints'] == expected_joints
    assert gravity['gravity_scales'] == [1.0] * 6
    assert gravity['effort_limits'] == ARM_EFFORT_LIMITS
    calibration = config['joint4_calibration_controller']['ros__parameters']
    assert calibration['joints'] == expected_joints
    assert calibration['effort_limits'] == [10.0] * 3 + [6.3] * 3
    assert calibration['calibration_joint'] == 'joint4'
    assert calibration['payload_frame'] == 'camera_link'
    assert calibration['nominal_payload_mass'] == 0.075
    assert 0.0 < calibration['max_correction_effort'] <= 1.5
    assert 0.0 < calibration['max_position_error'] <= 0.12
    assert 0.0 < calibration['max_calibration_velocity'] <= 0.20
    assert calibration['capture_velocity_threshold'] <= 0.01
    vla = config['vla_position_controller']['ros__parameters']
    assert vla['joints'] == expected_joints
    assert vla['chunk_topic'] == '/vla/joint_chunk'
    assert vla['command_timeout_sec'] == 0.2
    assert vla['max_delta_per_sec'] == 1.0


def test_realsense_camera_contributes_mass_to_gravity_model():
    urdf_path = PACKAGE_ROOT.parents[1] / 'rebotarm_gazebo' / 'urdf' / 'rebotarm.urdf'
    root = ET.parse(urdf_path).getroot()
    camera_link = root.find("./link[@name='camera_link']")
    assert camera_link is not None
    inertial = camera_link.find('inertial')
    assert inertial is not None
    assert float(inertial.find('mass').attrib['value']) == 0.075
    inertia = inertial.find('inertia').attrib
    assert float(inertia['ixx']) > 0.0
    assert float(inertia['iyy']) > 0.0
    assert float(inertia['izz']) > 0.0


def test_gravity_is_computed_only_by_the_effort_controller():
    hardware_source = (PACKAGE_ROOT / 'src' / 'micro_ros_system.cpp').read_text()
    controller_source = (
        PACKAGE_ROOT / 'src' / 'gravity_compensation_controller.cpp').read_text()
    cmake_source = (PACKAGE_ROOT / 'CMakeLists.txt').read_text()

    assert 'enable_gravity_compensation' not in hardware_source
    assert 'joint4_gravity_scale' not in hardware_source
    assert 'gravity_.compute' not in hardware_source
    assert 'gravity_.compute' in controller_source
    assert 'HW_IF_EFFORT' in controller_source
    assert 'HW_IF_POSITION' in controller_source
    assert (
        'target_link_libraries(${HARDWARE_LIBRARY} yaml-cpp)'
        in cmake_source)


def test_joint4_calibration_controller_is_guarded_and_regresses_multiple_poses():
    source = (
        PACKAGE_ROOT / 'src' / 'joint4_calibration_controller.cpp').read_text()
    plugin = ET.parse(
        PACKAGE_ROOT / 'gravity_compensation_controller.xml').getroot()
    plugin_names = {item.attrib['name'] for item in plugin.findall('class')}
    start_script = (PACKAGE_ROOT.parents[2] / 'scripts' /
                    'start_arm_teleop.sh').read_text()

    assert 'microros_stm32h723_bridge/Joint4CalibrationController' in plugin_names
    assert 'compute_point_mass_gravity_sensitivity' in source
    assert 'max_correction_effort_' in source
    assert 'max_position_error_' in source
    assert 'max_calibration_velocity_' in source
    assert 'stable_duration_' in source
    assert 'samples.size() < 4' in source
    for service in ('~/begin_pose', '~/release_pose', '~/capture_pose',
                    '~/fit', '~/reset'):
        assert service in source
    release_body = source.split(
        'void Joint4CalibrationController::release_pose(', 1)[1].split(
            'void Joint4CalibrationController::capture_pose(', 1)[0]
    assert 'pose_active_ = false' in release_body
    assert 'pose_faulted_ = false' in release_body
    assert 'pose_captured_ = false' in release_body
    assert 'pose fault cleared' in release_body
    assert '--joint4-calibration=true|false' in start_script
    assert 'gravity and joint4 calibration controllers claim the same' in start_script


def test_hardware_waits_for_fresh_feedback_before_activation():
    hardware_source = (PACKAGE_ROOT / 'src' / 'micro_ros_system.cpp').read_text()
    activate_source = hardware_source.split(
        'hardware_interface::CallbackReturn MicroRosSystem::on_activate', 1)[1].split(
        'hardware_interface::CallbackReturn MicroRosSystem::on_deactivate', 1)[0]
    read_source = hardware_source.split(
        'hardware_interface::return_type MicroRosSystem::read', 1)[1].split(
        'hardware_interface::return_type MicroRosSystem::write', 1)[0]
    write_source = hardware_source.split(
        'hardware_interface::return_type MicroRosSystem::write', 1)[1].split(
        'void MicroRosSystem::joint_state_callback', 1)[0]
    # Activation blocks until fresh JointState + required joint mask arrive.
    assert 'feedback_cv_.wait_for' in activate_source
    assert 'feedback_.valid && required_joints_active_.load()' in activate_source
    # read() rejects stale / missing feedback via state_timeout_.
    assert 'snapshot.valid' in read_source
    assert 'snapshot.received_at > state_timeout_' in read_source
    # Commands are gated on the active_ flag (not read()).
    assert 'if (!active_.load())' in write_source
    assert 'message.sequence = ++sequence_' in hardware_source


def test_bringup_gains_match_configured_profiles_for_joints_1_to_6():
    config = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'arm_mit_gains.yaml').read_text())
    expected_gains = {
        'return': ([30.0] * 3 + [45.0] + [15.0] * 2, [3.0] * 3 + [2.0] * 3),
        'hold': ([20.0] * 3 + [10.0] * 3, [2.0] * 3 + [1.5] * 3),
        'track': ([40.0] * 3 + [15.0] * 3, [3.0] * 3 + [1.5] * 3),
        'idle': ([0.0] * 6, [1.0] * 6),
    }
    for group_name, (expected_kp, expected_kd) in expected_gains.items():
        assert config[group_name]['kp'][:6] == expected_kp
        assert config[group_name]['kd'][:6] == expected_kd
    assert config['effort_limits'][:6] == ARM_EFFORT_LIMITS
    for group_name in ('return', 'hold', 'track', 'idle'):
        assert config[group_name]['kp'][6] == 0.0
        assert config[group_name]['kd'][6] == 0.0
    assert config['effort_limits'][6] == 0.0


def test_gravity_mode_uses_zero_position_stiffness():
    config = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'gravity_mit_gains.yaml').read_text())
    assert config['return']['kp'] == [0.0] * 7
    assert config['hold']['kp'] == [0.0] * 7
    assert config['track']['kp'] == [0.0] * 7
    for group_name in ('return', 'hold', 'track', 'idle'):
        assert config[group_name]['kd'] == [1.0] * 6 + [0.0]
    assert config['idle']['kp'] == [0.0] * 7
    assert config['idle']['kd'] == [1.0] * 6 + [0.0]
    assert config['effort_limits'] == ARM_EFFORT_LIMITS + [0.0]


def test_hardware_supports_calibrated_gripper_position_conversion():
    source = (PACKAGE_ROOT / 'src' / 'micro_ros_system.cpp').read_text()
    assert '"gripper_position_scale"' in source
    assert '"gripper_position_offset"' in source
    assert '(targets[i] - position_offsets_[i]) / position_scales_[i]' in source
    assert 'const auto index = feedback_indices_[i]' in source
    assert 'message->position[index] * position_scales_[protocol_index]' in source
    assert 'position_offsets_[protocol_index]' in source


def test_gripper_gain_profile_never_returns_to_closed_position():
    config = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'arm_gripper_mit_gains.yaml').read_text())
    assert config['track']['kp'][3:6] == [15.0] * 3
    assert config['track']['kd'][3:6] == [1.5] * 3
    assert config['return']['kp'][6] == 0.0
    assert config['return']['kd'][6] == 1.0
    assert config['hold']['kp'][6] == 2.0
    assert config['track']['kp'][6] == 100.0
    assert config['track']['kd'][6] == 3.0
    assert config['effort_limits'] == ARM_EFFORT_LIMITS + [6.3]

    hardware_source = (PACKAGE_ROOT / 'src' / 'micro_ros_system.cpp').read_text()
    assert 'std::abs(return_gains_.kp[index]) <= 1e-9' in hardware_source


def test_return_tolerance_is_consistent_across_hardware_profiles():
    for filename in ('rebotarm.arm.micro_ros.xacro', 'rebotarm.micro_ros.xacro'):
        hardware = ET.parse(PACKAGE_ROOT / 'urdf' / filename).find('ros2_control/hardware')
        params = {p.get('name'): p.text for p in hardware.findall('param')}
        assert float(params['zero_tolerance']) == 0.05, filename
        assert int(params['return_duration_ms']) == 3000, filename


def test_return_covers_observed_joint4_static_residual_inside_original_tolerance():
    # Field regression: Kp=15 settled at -0.0494 rad; Kp=30 at -0.0349
    # rad without obstruction/faults (~1.05 N*m maximum observed residual). This static budget is not a dynamic model;
    # real RETURN -> DISABLE validation is still required on the arm.
    for filename in ('arm_mit_gains.yaml', 'arm_gripper_mit_gains.yaml'):
        config = yaml.safe_load((PACKAGE_ROOT / 'config' / filename).read_text())
        # Preserve the original static margin even with the wider RETURN gate.
        assert 1.1 / config['return']['kp'][3] < 0.03
        assert config['return']['kd'][3] == 2.0
        assert config['effort_limits'][3] == 6.3
        assert config['track']['kp'][3] == 15.0
        assert config['hold']['kp'][3] == 10.0

def test_vla_joint_chunk_message_is_simple():
    definition = (PACKAGE_ROOT / 'msg' / 'VlaJointChunk.msg').read_text()
    assert 'std_msgs/Header header' in definition
    assert 'float32[] positions' in definition
    assert 'float32 timeout_sec' in definition


def test_vla_position_controller_is_registered_and_position_only():
    source = (PACKAGE_ROOT / 'src' / 'vla_position_controller.cpp').read_text()
    header = (
        PACKAGE_ROOT / 'include' / 'microros_stm32h723_bridge' /
        'vla_position_controller.hpp').read_text()
    plugin = ET.parse(
        PACKAGE_ROOT / 'gravity_compensation_controller.xml').getroot()
    plugin_names = {item.attrib['name'] for item in plugin.findall('class')}
    cmake_source = (PACKAGE_ROOT / 'CMakeLists.txt').read_text()
    yaml_text = (PACKAGE_ROOT / 'config' / 'arm_controllers.yaml').read_text()

    assert 'microros_stm32h723_bridge/VlaPositionController' in plugin_names
    assert 'HW_IF_POSITION' in source
    assert 'HW_IF_EFFORT' not in source
    assert 'chunk_topic' in source
    assert 'command_timeout_sec' in source
    assert 'max_delta_per_sec' in source
    assert 'holding last positions' in source
    assert 'VlaPositionController' in header
    assert 'src/vla_position_controller.cpp' in cmake_source
    assert 'msg/VlaJointChunk.msg' in cmake_source
    assert 'scripts/mock_vla_chunk_publisher.py' in cmake_source
    assert 'Mutually exclusive with arm_teleop_controller' in yaml_text
    assert '/stm32/joint_commands' in yaml_text


def test_mock_vla_chunk_publisher_targets_default_topic():
    script = (PACKAGE_ROOT / 'scripts' / 'mock_vla_chunk_publisher.py').read_text()
    assert "declare_parameter('topic', '/vla/joint_chunk')" in script
    assert 'VlaJointChunk' in script



def test_gravity_identification_action_contract():
    definition = (PACKAGE_ROOT / 'action' / 'GravityIdentification.action').read_text()
    assert 'uint8 MODE_FULL_ARM_GRAVITY=0' in definition
    assert 'uint8 MODE_PAYLOAD_SUBMODE=1' in definition
    assert 'uint8 MODE_URDF_90=2' in definition
    assert 'uint8 MODE_EXTENDED_EFFORT=3' in definition
    assert 'uint32 DEFAULT_JOINT_MASK=63' in definition
    assert 'uint8 PHASE_FAILED=10' in definition
    assert 'float32[] gravity_scales' in definition
    assert 'float32[] torque_biases_nm' in definition
    assert 'float32[] residual_nm' in definition


def test_gravity_identification_orchestrator_is_wired():
    cmake_source = (PACKAGE_ROOT / 'CMakeLists.txt').read_text()
    package_xml = (PACKAGE_ROOT / 'package.xml').read_text()
    constants = (
        PACKAGE_ROOT / 'include' / 'microros_stm32h723_bridge' /
        'gravity_identification_constants.hpp').read_text()
    node_source = (PACKAGE_ROOT / 'src' / 'gravity_identification_node.cpp').read_text()
    launch_source = (PACKAGE_ROOT / 'launch' / 'gravity_identification.launch.py').read_text()
    params = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'gravity_identification.yaml').read_text())
    controllers = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'arm_controllers.yaml').read_text())

    assert 'gravity_identification_node' in cmake_source
    assert 'src/gravity_identification_node.cpp' in cmake_source
    assert 'test_gravity_identification_fit' in cmake_source
    assert '<depend>rclcpp_action</depend>' in package_xml
    assert '<depend>controller_manager_msgs</depend>' in package_xml
    assert 'ACTION_SERVER_NAME = "/StartGravityID"' in constants
    assert 'MODE_PAYLOAD_SUBMODE' in node_source
    assert 'abort_to_hold' in node_source
    assert 'MODE_TRACK' in node_source
    assert 'stop_controllers' in node_source
    assert '/stm32/joint_commands' in node_source
    assert '/stm32/joint_states' in node_source
    assert 'gravity_identification_node' in launch_source
    node_params = params['gravity_identification']['ros__parameters']
    assert node_params['command_topic'] == '/stm32/joint_commands'
    assert node_params['state_topic'] == '/stm32/joint_states'
    assert node_params['effort_limits'] == [28.0] * 3 + [10.0] * 3
    assert len(node_params['pose_amplitudes']) == 6
    assert node_params['pose_amplitudes'][0] != node_params['pose_amplitudes'][3]
    gc = controllers['gravity_compensation_controller']['ros__parameters']
    assert 'torque_biases' in gc
    assert len(gc['torque_biases']) == 6


def test_gravity_compensation_supports_biases_and_hot_reload():
    source = (PACKAGE_ROOT / 'src' / 'gravity_compensation_controller.cpp').read_text()
    assert 'torque_biases' in source
    assert 'on_parameters_set' in source
    assert 'add_on_set_parameters_callback' in source


def test_hardware_description_has_no_integral_compensation_parameter():
    import xacro
    path = PACKAGE_ROOT / 'urdf/rebotarm.arm.micro_ros.xacro'
    robot = ET.fromstring(xacro.process_file(str(path)).toxml())
    assert robot.find('.//hardware/param[@name="trajectory_integral_config"]') is None
    source = (PACKAGE_ROOT / 'src/micro_ros_system.cpp').read_text()
    assert 'trajectory_integral' not in source


def test_both_hardware_profiles_can_require_confirmed_motor_modes():
    import xacro
    for name in ('rebotarm.arm.micro_ros.xacro', 'rebotarm.micro_ros.xacro'):
        path = PACKAGE_ROOT / 'urdf' / name
        for required in ('true', 'false'):
            robot = ET.fromstring(xacro.process_file(
                str(path), mappings={'require_motor_control_status': required}).toxml())
            parameter = robot.find('.//hardware/param[@name="require_motor_control_status"]')
            assert parameter is not None and parameter.text == required


def test_real_jtc_state_publication_targets_match_the_100_hz_control_loop():
    workspace = PACKAGE_ROOT.parents[2]
    profiles = [
        (PACKAGE_ROOT / 'config/arm_controllers.yaml',
         ('arm_trajectory_controller', 'gripper_trajectory_controller')),
        (PACKAGE_ROOT / 'config/ros2_controllers.yaml',
         ('arm_controller', 'gripper_controller')),
        (workspace / 'src/rebotarm_moveit_config/config/ros2_controllers.yaml',
         ('arm_controller',)),
    ]
    for path, controllers in profiles:
        config = yaml.safe_load(path.read_text())
        assert config['controller_manager']['ros__parameters']['update_rate'] == 100
        for name in controllers:
            params = config[name]['ros__parameters']
            assert params['state_publish_rate'] == 100.0, (path, name)
            # The legacy gripper profile keeps the upstream action monitor default.
            if name != 'gripper_controller':
                assert params['action_monitor_rate'] == 20.0, (path, name)


def test_gazebo_keeps_its_independent_controller_and_publication_rates():
    workspace = PACKAGE_ROOT.parents[2]
    config = yaml.safe_load((workspace / 'src/rebotarm_gazebo/config/ros2_controllers.yaml').read_text())
    assert config['controller_manager']['ros__parameters']['update_rate'] == 500
    for name in ('arm_controller', 'gripper_controller'):
        params = config[name]['ros__parameters']
        assert params['state_publish_rate'] == 200.0
        assert params['action_monitor_rate'] == 50.0


def test_managed_trajectory_launch_rejects_incompatible_controllers():
    # Exercise the same validation called before launching any process.
    import importlib.util
    from launch import LaunchContext
    path = PACKAGE_ROOT / 'launch' / 'stm32h723_arm.launch.py'
    spec = importlib.util.spec_from_file_location('trajectory_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def validate(**changes):
        context = LaunchContext()
        context.launch_configurations.update({
            'trajectory_drive_mode': 'POS_VEL',
            'position_controller': 'trajectory',
            'enable_gravity_controller': 'false',
            'enable_joint4_calibration': 'false',
            'pos_vel_velocity_limit': '0.2',
            **changes,
        })
        return module.validate_trajectory_drive(context)

    import pytest
    assert validate() == []
    assert validate(trajectory_drive_mode='MIT', enable_gravity_controller='true') == []
    for changes in (
        {'enable_gravity_controller': 'true'},
        {'enable_joint4_calibration': 'true'},
        {'position_controller': 'teleop'},
        {'position_controller': 'teaching'},
        {'trajectory_drive_mode': 'invalid'},
        {'pos_vel_velocity_limit': 'nan'},
        {'pos_vel_velocity_limit': '-0.1'},
        {'pos_vel_velocity_limit': '0'},
    ):
        with pytest.raises(ValueError):
            validate(**changes)


def test_xacro_passes_selected_drive_and_motor_speed_to_hardware():
    import xacro
    for filename in ('rebotarm.arm.micro_ros.xacro', 'rebotarm.micro_ros.xacro'):
        for mode in ('legacy', 'MIT', 'POS_VEL'):
            xml = xacro.process_file(str(PACKAGE_ROOT / 'urdf' / filename), mappings={
                'trajectory_drive_mode': mode,
                'pos_vel_velocity_limit': '0.17',
            }).toxml()
            root = ET.fromstring(xml)
            hardware = root.find('./ros2_control/hardware')
            values = {item.attrib['name']: item.text for item in hardware.findall('param')}
            assert values['trajectory_drive_mode'] == mode
            assert float(values['pos_vel_velocity_limit']) == 0.17


def test_robot_description_substitutions_are_explicit_strings():
    import ast
    from pathlib import Path
    launch_dir = Path(__file__).resolve().parents[1] / 'launch'
    for filename in ('stm32h723_arm.launch.py', 'stm32h723_bridge.launch.py'):
        tree = ast.parse((launch_dir / filename).read_text())
        values = [value for node in ast.walk(tree) if isinstance(node, ast.Dict)
                  for key, value in zip(node.keys, node.values)
                  if isinstance(key, ast.Constant) and key.value == 'robot_description']
        assert len(values) == 1
        call = values[0]
        assert isinstance(call, ast.Call) and call.func.id == 'ParameterValue'
        assert any(k.arg == 'value_type' and isinstance(k.value, ast.Name) and k.value.id == 'str' for k in call.keywords)


def test_fixed_trajectory_profiles_and_conflicting_overrides():
    import pytest
    import importlib.util
    from launch import LaunchContext
    spec = importlib.util.spec_from_file_location('arm_profiles', PACKAGE_ROOT / 'launch/stm32h723_arm.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for profile, drive, gravity in [('trajectory_mit', 'MIT', 'true'), ('trajectory_pos_vel', 'POS_VEL', 'false')]:
        spec = importlib.util.spec_from_file_location(profile, PACKAGE_ROOT / 'launch' / (profile + '.launch.py'))
        wrapper = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(wrapper)
        include = wrapper.generate_launch_description().entities[0]
        values = dict(include.launch_arguments)
        assert values['trajectory_profile'] == profile
        assert values['trajectory_drive_mode'] == drive
        assert values['enable_gravity_controller'] == gravity
        context = LaunchContext()
        context.launch_configurations.update({**values, 'pos_vel_velocity_limit': '.2'})
        assert module.validate_trajectory_drive(context) == []
        for rate in ('100', '200', '250'):
            context.launch_configurations['control_rate_hz'] = rate
            assert module.validate_trajectory_drive(context) == []
        for bad_rate in ('0', '100.0', '-1', '500', 'not_a_rate'):
            context.launch_configurations['control_rate_hz'] = bad_rate
            with pytest.raises(ValueError):
                module.validate_trajectory_drive(context)
        context.launch_configurations['control_rate_hz'] = '100'
        legacy = LaunchContext()
        legacy.launch_configurations.update({**context.launch_configurations, 'trajectory_profile': 'custom',
                                             'trajectory_drive_mode': 'legacy', 'control_rate_hz': '250'})
        with pytest.raises(ValueError):
            module.validate_trajectory_drive(legacy)
        for field, bad in [('trajectory_drive_mode', 'POS_VEL' if drive == 'MIT' else 'MIT'),
                           ('enable_gravity_controller', 'false' if gravity == 'true' else 'true'),
                           ('position_controller', 'teleop'), ('enable_joint4_calibration', 'true')]:
            context.launch_configurations[field] = bad
            with pytest.raises(ValueError):
                module.validate_trajectory_drive(context)
            context.launch_configurations[field] = values[field]


def test_controller_rate_overrides_are_manager_only():
    for rate in (200, 250):
        overlay = PACKAGE_ROOT / 'config' / f'arm_rate_{rate}.yaml'
        assert yaml.safe_load(overlay.read_text()) == {
            'controller_manager': {'ros__parameters': {'update_rate': rate}}}


def test_gravity_identification_has_dedicated_jtcs_and_unchanged_mit_constraints():
    profile = yaml.safe_load((PACKAGE_ROOT / 'config/arm_gravity_id.yaml').read_text())
    normal = yaml.safe_load((PACKAGE_ROOT / 'config/arm_controllers.yaml').read_text())
    mit = yaml.safe_load((PACKAGE_ROOT / 'config/arm_trajectory_mit.yaml').read_text())
    expected = normal['arm_trajectory_controller']['ros__parameters']
    expected['constraints'].update(mit['arm_trajectory_controller']['ros__parameters']['constraints'])
    expected['allow_partial_joints_goal'] = False
    assert profile['gravity_id_arm_controller']['ros__parameters'] == expected
    assert profile['gravity_id_gripper_controller'] == normal['gripper_trajectory_controller']
    assert set(profile['controller_manager']['ros__parameters']) == {
        'update_rate', 'joint_state_broadcaster', 'gravity_identification_controller',
        'gravity_id_arm_controller', 'gravity_id_gripper_controller'}
    assert 'gravity_compensation_controller' not in profile


def test_managed_gravity_home_matches_arm_reference_without_running_move_group():
    srdf = PACKAGE_ROOT.parents[1] / 'rebotarm_moveit_config/config/rebotarm.srdf'
    home = ET.parse(srdf).find("group_state[@name='home'][@group='arm']")
    reference = {j.get('name'): float(j.get('value')) for j in home}
    header = (PACKAGE_ROOT / 'include/microros_stm32h723_bridge/managed_gravity.hpp').read_text()
    values = header.split('kManagedHome{', 1)[1].split('}', 1)[0]
    assert [float(x) for x in values.split(',')] == [reference[f'joint{j}'] for j in range(1, 7)]
