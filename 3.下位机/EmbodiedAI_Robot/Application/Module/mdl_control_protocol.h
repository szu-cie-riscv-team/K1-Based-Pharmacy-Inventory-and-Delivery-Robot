#ifndef _MDL_CONTROL_PROTOCOL_H_
#define _MDL_CONTROL_PROTOCOL_H_

#include <stdint.h>

#define CTRL_FRAME_SOF1 (0xA5U)
#define CTRL_FRAME_SOF2 (0x5AU)
#define CTRL_PROTOCOL_MAX_PAYLOAD (64U)

typedef enum {
    CTRL_SRC_NONE = 0x00,
    CTRL_SRC_BT = 0x01,
    CTRL_SRC_HOST = 0x02,
    CTRL_SRC_MCU = 0x10,
} control_source_e;

typedef enum {
    CTRL_TARGET_CHASSIS = 0x01,
    CTRL_TARGET_ARM = 0x02,
    CTRL_TARGET_LIFT = 0x03,
    CTRL_TARGET_POWER = 0x04,
} ctrl_target_e;

typedef enum {
    CTRL_RESULT_NONE = 0x00,
    CTRL_RESULT_ACCEPTED = 0x01,
    CTRL_RESULT_REJECTED = 0x02,
    CTRL_RESULT_COMPLETED = 0x03,
    CTRL_RESULT_ABORTED = 0x04,
    CTRL_RESULT_FAILED = 0x05,
    CTRL_RESULT_SUPERSEDED = 0x06,
} ctrl_result_e;

typedef enum {
    CTRL_CHS_CMD_STOP = 0x00,
    CTRL_CHS_CMD_MOV = 0x01,
    CTRL_CHS_CMD_ODOM = 0x02,
    CTRL_CHS_RPT_STATUS = 0x80,
} ctrl_chassis_cmd_e;

typedef enum {
    CTRL_CHS_STATE_IDLE = 0x00,
    CTRL_CHS_STATE_MOVING = 0x01,
    CTRL_CHS_STATE_TIMEOUT = 0x02,
    CTRL_CHS_STATE_FAULT = 0x03,
} ctrl_chassis_state_e;

typedef enum {
    CTRL_ARM_CMD_STOP = 0x00,
    CTRL_ARM_CMD_HOME = 0x01,
    CTRL_ARM_CMD_MOVE_XYZ = 0x02,
    CTRL_ARM_CMD_MOVE_POSE = 0x03,
    CTRL_ARM_CMD_GRIPPER = 0x04,
    CTRL_ARM_CMD_CLEAR_FAULT = 0x05,
    CTRL_ARM_CMD_DISABLE_TORQUE = 0x06,
    CTRL_ARM_CMD_GRIP = 0x07,
    CTRL_ARM_CMD_MOVE_LINEAR = 0x08,
    CTRL_ARM_CMD_MOVE_JOINTS = 0x09,
    CTRL_ARM_CMD_MOVE_J1 = 0x0A,
    CTRL_ARM_CMD_TOP_PICK_HOLD = 0x0B,
    CTRL_ARM_CMD_TOP_PICK_PLACE_LEFT = 0x0C,
    CTRL_ARM_CMD_TOP_PICK_PLACE_RIGHT = 0x0D,
    CTRL_ARM_CMD_PLACE_LEFT = 0x0E,
    CTRL_ARM_CMD_PLACE_RIGHT = 0x0F,
    CTRL_ARM_CMD_TOP_PLACE_FROM_HOLD = 0x10,
    CTRL_ARM_CMD_TOP_PLACE_FROM_LEFT = 0x11,
    CTRL_ARM_CMD_TOP_PLACE_FROM_RIGHT = 0x12,
    CTRL_ARM_CMD_FRONT_PLACE_FROM_HOLD = 0x13,
    CTRL_ARM_CMD_FRONT_PLACE_FROM_LEFT = 0x14,
    CTRL_ARM_CMD_FRONT_PLACE_FROM_RIGHT = 0x15,
    CTRL_ARM_CMD_FRONT_PICK_HOLD = 0x16,
    CTRL_ARM_CMD_FRONT_PICK_PLACE_LEFT = 0x17,
    CTRL_ARM_CMD_FRONT_PICK_PLACE_RIGHT = 0x18,
    CTRL_ARM_CMD_CARRY = 0x19,
    CTRL_ARM_RPT_STATUS = 0x80,
    CTRL_ARM_RPT_RESULT = 0x81,
    CTRL_ARM_RPT_MOTION = 0x82,
    CTRL_ARM_RPT_DEMO = 0x83,
    CTRL_ARM_RPT_SERVO = 0x84,
} ctrl_arm_cmd_e;

typedef enum {
    CTRL_ARM_REASON_NONE = 0x00,
    CTRL_ARM_REASON_BUSY = 0x01,
    CTRL_ARM_REASON_OWNER = 0x02,
    CTRL_ARM_REASON_IN_FAULT = 0x03,
    CTRL_ARM_REASON_TORQUE_DISABLED = 0x04,
    CTRL_ARM_REASON_PARAM = 0x05,
    CTRL_ARM_REASON_TARGET_OUT_OF_RANGE = 0x06,
    CTRL_ARM_REASON_IK_UNREACHABLE = 0x07,
    CTRL_ARM_REASON_UNKNOWN_CMD = 0x08,
    CTRL_ARM_REASON_GRIP_EMPTY = 0x09,
    CTRL_ARM_REASON_GRIP_TIMEOUT = 0x0A,
    CTRL_ARM_REASON_GRIP_FEEDBACK = 0x0B,
    CTRL_ARM_REASON_GOAL_TOLERANCE = 0x0C,
    CTRL_ARM_REASON_PATH_TRACKING = 0x0D,
    CTRL_ARM_REASON_FEEDBACK_STALE = 0x0E,
    CTRL_ARM_REASON_MOTION_LIMIT = 0x0F,
    CTRL_ARM_REASON_PRECONDITION = 0x10,
} ctrl_arm_result_reason_e;

typedef enum {
    CTRL_ARM_DEMO_IDLE = 0,
    CTRL_ARM_DEMO_RUNNING = 1,
    CTRL_ARM_DEMO_COMPLETED = 2,
    CTRL_ARM_DEMO_FAILED = 3,
    CTRL_ARM_DEMO_ABORTED = 4,
} ctrl_arm_demo_state_e;

typedef enum {
    CTRL_ARM_HOLDING_UNKNOWN = 0,
    CTRL_ARM_HOLDING_EMPTY = 1,
    CTRL_ARM_HOLDING_CONFIRMED = 2,
    CTRL_ARM_HOLDING_RELEASED = 3,
} ctrl_arm_holding_e;

typedef enum {
    CTRL_ARM_POSTURE_UNKNOWN = 0,
    CTRL_ARM_POSTURE_CARRY = 1,
    CTRL_ARM_POSTURE_OTHER = 2,
} ctrl_arm_posture_e;

typedef enum {
    CTRL_ARM_EVENT_GRIP_STARTED = 0x01,
    CTRL_ARM_EVENT_GRIP_CONFIRMED = 0x02,
    CTRL_ARM_EVENT_RELEASE_STARTED = 0x04,
    CTRL_ARM_EVENT_RELEASE_COMPLETED = 0x08,
} ctrl_arm_event_e;

typedef enum {
    CTRL_LIFT_CMD_STOP = 0x00,
    CTRL_LIFT_CMD_HOME = 0x01,
    CTRL_LIFT_CMD_MOVE_Z = 0x02,
    CTRL_LIFT_CMD_CLEAR_FAULT = 0x03,
    CTRL_LIFT_RPT_STATUS = 0x80,
    CTRL_LIFT_RPT_RESULT = 0x81,
} ctrl_lift_cmd_e;

typedef enum {
    CTRL_LIFT_FAULT_NONE = 0x00,
    CTRL_LIFT_FAULT_HOME_SENSOR_NOT_INIT = 0x01,
    CTRL_LIFT_FAULT_HOME_TIMEOUT = 0x02,
    CTRL_LIFT_FAULT_MOTOR_BLOCKED = 0x03,
    CTRL_LIFT_FAULT_CONTROL_TIMEOUT = 0x04,
    CTRL_LIFT_FAULT_SENSOR_POSITION_MISMATCH = 0x05,
} ctrl_lift_fault_reason_e;

typedef enum {
    CTRL_LIFT_REJECT_NONE = 0x00,
    CTRL_LIFT_REJECT_NOT_HOMED = 0x01,
    CTRL_LIFT_REJECT_BUSY = 0x02,
    CTRL_LIFT_REJECT_TARGET_OUT_OF_RANGE = 0x03,
    CTRL_LIFT_REJECT_IN_FAULT = 0x04,
    CTRL_LIFT_REJECT_UNKNOWN_CMD = 0x05,
} ctrl_lift_reject_reason_e;

typedef enum {
    CTRL_POWER_RPT_STATUS = 0x80,
} ctrl_power_cmd_e;

typedef enum {
    CTRL_POWER_NORMAL = 0x00,
    CTRL_POWER_LOW = 0x01,
    CTRL_POWER_CRITICAL = 0x02,
    CTRL_POWER_FAULT = 0x03,
} ctrl_power_state_e;

typedef enum {
    CTRL_CHS_MOVE_LCS = 0x00,
    CTRL_CHS_MOVE_WCS = 0x01,
} ctrl_chassis_move_cs_e;

#pragma pack(push, 1)
typedef struct {
    /* Pick TCP for 0x0B..0x0D and 0x16..0x18; external release TCP for 0x10..0x15. */
    float x;
    float y;
    float z;
    float expected_lift_z;
} ctrl_arm_demo_payload_t;

typedef struct {
    float expected_lift_z;
} ctrl_arm_place_payload_t;

typedef struct {
    uint32_t tick_ms;
    uint8_t request_seq;
    uint8_t request_cmd;
    uint8_t request_source;
    uint8_t state; /* ctrl_arm_demo_state_e */
    uint8_t step;  /* zero-based action index; see generated demo profile */
    uint8_t step_count;
    uint8_t holding; /* ctrl_arm_holding_e; release is not external placement verification */
    uint8_t reason;  /* ctrl_arm_result_reason_e */
    float progress;  /* completed action count / step_count */
    uint8_t events;
} ctrl_arm_demo_status_payload_t;

typedef struct {
    uint8_t id;
    uint8_t temperature_c;
    uint8_t voltage_dv;
    uint8_t fault_flags;
    uint16_t current_raw;
    uint16_t load_raw;
    uint8_t feedback_age_10ms;
    uint8_t feedback_gap_count;
} ctrl_arm_servo_sample_t;

typedef struct {
    uint32_t tick_ms;
    ctrl_arm_servo_sample_t servo[6];
} ctrl_arm_servo_payload_t;

typedef struct {
    uint8_t move_cs;
    float direction;
    float v;
    float omega;
} ctrl_chassis_mov_payload_t;

typedef struct {
    float direction;
    float x;
    float y;
} ctrl_chassis_odom_payload_t;

typedef struct {
    uint32_t tick_ms;

    uint8_t state;
    uint8_t move_cs;
    uint8_t motor_block_flags; /* bit0 LF, bit1 RF, bit2 RB, bit3 LB */
    uint8_t reserved[1];

    float WCS_vx;
    float WCS_vy;
    float omega;

    float WCS_x;
    float WCS_y;
    float WCS_direction;
} ctrl_chassis_status_payload_t;

typedef struct {
    float x;
    float y;
    float z;
} ctrl_arm_move_xyz_payload_t;

typedef struct {
    float x;
    float y;
    float z;
    float roll;
    float pitch;
} ctrl_arm_move_pose_payload_t;

/* Explicit motion commands use one speed scale for the complete trajectory. */
typedef struct {
    float x;
    float y;
    float z;
    float roll;
    float pitch;
    float speed_scale;
} ctrl_arm_move_linear_payload_t;

typedef struct {
    float joint_rad[5];
    float speed_scale;
} ctrl_arm_move_joints_payload_t;

typedef struct {
    float joint_rad;
    float speed_scale;
} ctrl_arm_move_j1_payload_t;

/* Joint and trajectory status used to validate motion commands. */
typedef struct {
    uint32_t tick_ms;
    uint8_t mode;
    uint8_t state;
    uint8_t request_seq;
    uint8_t feedback_valid_mask;
    float current_joint_rad[5];
    float target_joint_rad[5];
    float current_roll;
    float current_pitch;
    float progress;
    float position_error_m;
} ctrl_arm_motion_payload_t;

typedef struct {
    float gripper_rad;
} ctrl_arm_gripper_payload_t;

typedef struct {
    uint32_t tick_ms;

    uint8_t state;
    uint8_t status;
    uint8_t is_busy;
    uint8_t has_fault;

    uint8_t active_cmd;
    uint8_t active_source;
    uint8_t active_seq;
    uint8_t diag_code;

    float current_x;
    float current_y;
    float current_z;

    float target_x;
    float target_y;
    float target_z;

    float current_gripper_rad;
    float target_gripper_rad;

    uint32_t fault_flags;
    uint8_t posture;
    uint8_t holding;
} ctrl_arm_status_payload_t;

typedef struct {
    uint32_t tick_ms;

    uint8_t request_seq;
    uint8_t request_cmd;
    uint8_t request_source;
    uint8_t result; /* ctrl_result_e */

    uint8_t reject_reason; /* ctrl_arm_result_reason_e */
    uint8_t fault_source;
    uint8_t state_after;
    uint8_t diag_code;

    float requested_x;
    float requested_y;
    float requested_z;
    float requested_gripper_rad;

    float accepted_x;
    float accepted_y;
    float accepted_z;
    float accepted_gripper_rad;

    float current_x;
    float current_y;
    float current_z;
    float current_gripper_rad;
} ctrl_arm_result_payload_t;

typedef struct {
    float z;
} ctrl_lift_z_payload_t;

typedef struct {
    uint8_t is_homed;
    uint8_t is_busy;
    uint8_t has_fault;
    uint8_t fault_reason;
    float current_z;
    float target_z;
} ctrl_lift_status_payload_t;

typedef struct {
    uint8_t request_seq;
    uint8_t request_cmd;
    uint8_t request_source;
    uint8_t result;
    uint8_t reject_reason;
    uint8_t fault_reason;
} ctrl_lift_result_payload_t;

typedef struct {
    uint32_t tick_ms;
    uint8_t voltage_valid;
    uint8_t power_state;
    uint16_t power_mv;
} ctrl_power_status_payload_t;
#pragma pack(pop)

typedef struct {
    uint8_t src;
    uint8_t target;
    uint8_t cmd;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[CTRL_PROTOCOL_MAX_PAYLOAD];
} ctrl_frame_t;

typedef char ctrl_arm_linear_payload_size_check[(sizeof(ctrl_arm_move_linear_payload_t) == 24U) ? 1 : -1];
typedef char ctrl_arm_demo_payload_size_check[(sizeof(ctrl_arm_demo_payload_t) == 16U) ? 1 : -1];
typedef char ctrl_arm_place_payload_size_check[(sizeof(ctrl_arm_place_payload_t) == 4U) ? 1 : -1];
typedef char ctrl_arm_demo_status_size_check[(sizeof(ctrl_arm_demo_status_payload_t) == 17U) ? 1 : -1];
typedef char ctrl_arm_joints_payload_size_check[(sizeof(ctrl_arm_move_joints_payload_t) == 24U) ? 1 : -1];
typedef char ctrl_arm_j1_payload_size_check[(sizeof(ctrl_arm_move_j1_payload_t) == 8U) ? 1 : -1];
typedef char ctrl_arm_motion_payload_size_check[(sizeof(ctrl_arm_motion_payload_t) == 64U) ? 1 : -1];
typedef char ctrl_arm_servo_size_check[(sizeof(ctrl_arm_servo_payload_t) == 64U) ? 1 : -1];
typedef char ctrl_arm_status_payload_size_check[(sizeof(ctrl_arm_status_payload_t) == 50U) ? 1 : -1];
typedef char ctrl_arm_result_payload_size_check[(sizeof(ctrl_arm_result_payload_t) == 60U) ? 1 : -1];
typedef char ctrl_lift_status_payload_size_check[(sizeof(ctrl_lift_status_payload_t) == 12U) ? 1 : -1];
typedef char ctrl_lift_result_payload_size_check[(sizeof(ctrl_lift_result_payload_t) == 6U) ? 1 : -1];
typedef char ctrl_power_status_payload_size_check[(sizeof(ctrl_power_status_payload_t) == 8U) ? 1 : -1];
typedef enum {
    CONTROL_PROTOCOL_WAIT_SOF1 = 0,
    CONTROL_PROTOCOL_WAIT_SOF2,
    CONTROL_PROTOCOL_READ_HEADER,
    CONTROL_PROTOCOL_READ_PAYLOAD,
    CONTROL_PROTOCOL_READ_CRC,
} control_protocol_state_e;

typedef struct {
    control_protocol_state_e state;
    ctrl_frame_t frame;
    uint8_t header_buf[5];
    uint8_t header_index;
    uint8_t payload_index;
} control_protocol_t;

void control_protocol_init(control_protocol_t *protocol);
uint8_t control_protocol_input_byte(control_protocol_t *protocol, uint8_t byte,
                                    ctrl_frame_t *frame);
uint8_t control_protocol_input_buffer(control_protocol_t *protocol,
                                      const uint8_t *data, uint16_t len,
                                      ctrl_frame_t *frame);
uint16_t control_protocol_encode_frame(uint8_t src,
                                       uint8_t target,
                                       uint8_t cmd,
                                       uint8_t seq,
                                       const uint8_t *payload,
                                       uint8_t len,
                                       uint8_t *out_buf,
                                       uint16_t out_size);

#endif /* _MDL_CONTROL_PROTOCOL_H_ */
