# Fixed protocol order: joint1..joint6, gripper_finger_left_joint.
# Motor-side units and epoch stamp match /stm32/joint_states. Zero stamp = unsynchronized.
uint8 FORMAT_VERSION=1
builtin_interfaces/Time stamp
uint64 boot_id
uint32 control_epoch
uint32 sequence
uint32 last_command_sequence
uint32 clock_generation
uint8 format_version
uint8 valid_joint_mask
# ISR reception to snapshot. 65535 indicates unknown or saturated age.
uint16[7] age_ms
float32[7] position
float32[7] velocity
float32[7] effort
