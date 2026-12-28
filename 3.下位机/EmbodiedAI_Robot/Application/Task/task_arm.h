#ifndef TASK_ARM_H
#define TASK_ARM_H

#include "cmsis_os.h"
#include "mdl_control_protocol.h"
#include <stdint.h>

typedef enum {
    ARM_TASK_INIT = 0,
    ARM_TASK_ENABLE_TORQUE,
    ARM_TASK_HOME,
    ARM_TASK_IDLE,
    ARM_TASK_EXECUTE,
    ARM_TASK_WAIT_TARGET,
    ARM_TASK_REACHED,
    ARM_TASK_FAULT,
    ARM_TASK_TORQUE_DISABLED,
} arm_task_state_t;

typedef enum {
    ARM_TASK_OK = 0,
    ARM_TASK_BUSY,
    ARM_TASK_ERR_BUS,
    ARM_TASK_ERR_FAULT,
    ARM_TASK_ERR_IK,
    ARM_TASK_ERR_TIMEOUT,
    ARM_TASK_ERR_PARAM,
} arm_task_status_t;

typedef enum {
    ARM_RESULT_NONE = 0,
    ARM_RESULT_ACCEPTED,
    ARM_RESULT_REJECTED,
    ARM_RESULT_COMPLETED,
    ARM_RESULT_ABORTED,
    ARM_RESULT_FAILED,
    ARM_RESULT_SUPERSEDED,
} arm_result_t;

typedef enum {
    ARM_REJECT_NONE = CTRL_ARM_REASON_NONE,
    ARM_REJECT_BUSY = CTRL_ARM_REASON_BUSY,
    ARM_REJECT_OWNER = CTRL_ARM_REASON_OWNER,
    ARM_REJECT_IN_FAULT = CTRL_ARM_REASON_IN_FAULT,
    ARM_REJECT_TORQUE_DISABLED = CTRL_ARM_REASON_TORQUE_DISABLED,
    ARM_REJECT_PARAM = CTRL_ARM_REASON_PARAM,
    ARM_REJECT_TARGET_OUT_OF_RANGE = CTRL_ARM_REASON_TARGET_OUT_OF_RANGE,
    ARM_REJECT_IK_UNREACHABLE = CTRL_ARM_REASON_IK_UNREACHABLE,
    ARM_REJECT_UNKNOWN_CMD = CTRL_ARM_REASON_UNKNOWN_CMD,
    ARM_REJECT_GRIP_EMPTY = CTRL_ARM_REASON_GRIP_EMPTY,
    ARM_REJECT_GRIP_TIMEOUT = CTRL_ARM_REASON_GRIP_TIMEOUT,
    ARM_REJECT_GRIP_FEEDBACK = CTRL_ARM_REASON_GRIP_FEEDBACK,
    ARM_REJECT_GOAL_TOLERANCE = CTRL_ARM_REASON_GOAL_TOLERANCE,
    ARM_REJECT_PATH_TRACKING = CTRL_ARM_REASON_PATH_TRACKING,
    ARM_REJECT_FEEDBACK_STALE = CTRL_ARM_REASON_FEEDBACK_STALE,
    ARM_REJECT_MOTION_LIMIT = CTRL_ARM_REASON_MOTION_LIMIT,
    ARM_REJECT_PRECONDITION = CTRL_ARM_REASON_PRECONDITION,
} arm_reject_reason_t;

typedef enum {
    ARM_FAULT_SRC_NONE = 0,
    ARM_FAULT_SRC_TASK = 1,
    ARM_FAULT_SRC_MDL = 2,
    ARM_FAULT_SRC_SERVO_BUS = 3,
    ARM_FAULT_SRC_SERVO = 4,
    ARM_FAULT_SRC_IK = 5,
    ARM_FAULT_SRC_TIMEOUT = 6,
} arm_fault_source_t;

typedef enum {
    ARM_DIAG_OK = 0,
    ARM_DIAG_BUSY = 1,
    ARM_DIAG_PARAM_ERROR = 2,
    ARM_DIAG_IK_UNREACHABLE = 3,
    ARM_DIAG_SERVO_FAULT = 4,
    ARM_DIAG_SERVO_BUS_TIMEOUT = 5,
    ARM_DIAG_MDL_FAULT = 6,
    ARM_DIAG_TASK_TIMEOUT = 7,
    ARM_DIAG_GRIP_EMPTY = 8,
    ARM_DIAG_GRIP_TIMEOUT = 9,
    ARM_DIAG_GRIP_FEEDBACK = 10,
    ARM_DIAG_HOME_REQUIRED = 11,
} arm_diag_code_t;

typedef struct {
    uint32_t tick_ms;
    arm_task_state_t task_state;
    arm_task_status_t task_status;
    float current_xyz[3];
    float target_xyz[3];
    float gripper_rad;
    uint8_t is_reached;
    uint8_t is_busy;
    uint8_t has_fault;
    uint8_t bus_online;
    uint8_t last_cmd_seq;
    uint8_t last_cmd_type;
    uint8_t last_cmd_source;
    uint8_t last_cmd_result;
} arm_runtime_state_t;

typedef enum {
    ARM_CMD_STOP = 0x00,
    ARM_CMD_HOME = 0x01,
    ARM_CMD_MOVE_XYZ = 0x02,
    ARM_CMD_MOVE_POSE = 0x03,
    ARM_CMD_GRIPPER = 0x04,
    ARM_CMD_CLEAR_FAULT = 0x05,
    ARM_CMD_DISABLE_TORQUE = 0x06,
    ARM_CMD_GRIP = 0x07,
    ARM_CMD_MOVE_LINEAR = 0x08,
    ARM_CMD_MOVE_JOINTS = 0x09,
    ARM_CMD_MOVE_J1 = 0x0A,
    ARM_CMD_TOP_PICK_HOLD = CTRL_ARM_CMD_TOP_PICK_HOLD,
    ARM_CMD_TOP_PICK_PLACE_LEFT = CTRL_ARM_CMD_TOP_PICK_PLACE_LEFT,
    ARM_CMD_TOP_PICK_PLACE_RIGHT = CTRL_ARM_CMD_TOP_PICK_PLACE_RIGHT,
    ARM_CMD_PLACE_LEFT = CTRL_ARM_CMD_PLACE_LEFT,
    ARM_CMD_PLACE_RIGHT = CTRL_ARM_CMD_PLACE_RIGHT,
    ARM_CMD_TOP_PLACE_FROM_HOLD = CTRL_ARM_CMD_TOP_PLACE_FROM_HOLD,
    ARM_CMD_TOP_PLACE_FROM_LEFT = CTRL_ARM_CMD_TOP_PLACE_FROM_LEFT,
    ARM_CMD_TOP_PLACE_FROM_RIGHT = CTRL_ARM_CMD_TOP_PLACE_FROM_RIGHT,
    ARM_CMD_FRONT_PLACE_FROM_HOLD = CTRL_ARM_CMD_FRONT_PLACE_FROM_HOLD,
    ARM_CMD_FRONT_PLACE_FROM_LEFT = CTRL_ARM_CMD_FRONT_PLACE_FROM_LEFT,
    ARM_CMD_FRONT_PLACE_FROM_RIGHT = CTRL_ARM_CMD_FRONT_PLACE_FROM_RIGHT,
    ARM_CMD_CARRY = CTRL_ARM_CMD_CARRY,
    ARM_CMD_FRONT_PICK_HOLD = CTRL_ARM_CMD_FRONT_PICK_HOLD,
    ARM_CMD_FRONT_PICK_PLACE_LEFT = CTRL_ARM_CMD_FRONT_PICK_PLACE_LEFT,
    ARM_CMD_FRONT_PICK_PLACE_RIGHT = CTRL_ARM_CMD_FRONT_PICK_PLACE_RIGHT,
} arm_cmd_type_e;

typedef struct {
    uint8_t type;
    uint8_t source;
    uint8_t seq;
    uint8_t reserved;
    union {
        struct {
            float x;
            float y;
            float z;
            float roll;
            float pitch;
        } pose;
        float joint_rad[5];
    } target;
    union {
        float gripper_rad;
        float speed_scale;
        float expected_lift_z;
    } parameter;
    uint32_t tick;
} arm_cmd_msg_t;

typedef char arm_cmd_msg_size_check[(sizeof(arm_cmd_msg_t) == 32U) ? 1 : -1];

extern osMessageQueueId_t ArmCmdQueueHandle;

void arm_task_set_reset_flags(uint32_t flags);
void arm_task_get_runtime_state(arm_runtime_state_t *state);
uint8_t arm_task_platform_locked(void);

#endif /* TASK_ARM_H */
