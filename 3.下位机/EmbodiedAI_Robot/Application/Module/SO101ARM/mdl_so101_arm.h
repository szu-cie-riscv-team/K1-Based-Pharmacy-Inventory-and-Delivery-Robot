#ifndef _MDL_SO101_ARM_H_
#define _MDL_SO101_ARM_H_

#include <stdint.h>

#include "dev_sts_servo.h"
#include "dev_uart.h"
#include "so101_algorithm.h"

typedef enum {
    SO101_ARM_OK = 0,
    SO101_ARM_ERR_NULL = -1,
    SO101_ARM_ERR_PARAM = -2,
    SO101_ARM_ERR_IK = -3,
    SO101_ARM_ERR_FAULT = -4,
    SO101_ARM_ERR_GOAL = -5,
    SO101_ARM_ERR_TRACKING = -6,
    SO101_ARM_ERR_FEEDBACK = -7,
} so101_arm_status_t;

typedef enum {
    SO101_ARM_TARGET_JOINT = 0,
    SO101_ARM_TARGET_HOME,
    SO101_ARM_TARGET_GRIPPER,
    SO101_ARM_TARGET_MOTION,
    SO101_ARM_TARGET_HOLD,
} so101_arm_target_t;

/* Mode/state values are also carried by the motion status frame. */
typedef enum {
    SO101_ARM_MOTION_NONE = 0,
    SO101_ARM_MOTION_JOINT,
    SO101_ARM_MOTION_LINEAR,
    SO101_ARM_MOTION_J1,
} so101_arm_motion_mode_t;

typedef enum {
    SO101_ARM_MOTION_IDLE = 0,
    SO101_ARM_MOTION_RUNNING,
    SO101_ARM_MOTION_SETTLING,
    SO101_ARM_MOTION_COMPLETED,
    SO101_ARM_MOTION_FAILED,
} so101_arm_motion_state_t;

typedef enum {
    SO101_ARM_FAULT_SRC_NONE = 0,
    SO101_ARM_FAULT_SRC_SERVO,
    SO101_ARM_FAULT_SRC_SERVO_BUS,
} so101_arm_fault_source_t;

typedef struct {
    float x;
    float y;
    float z;
} so101_arm_position_t;

typedef struct {
    float x;
    float y;
    float z;
    float roll;
    float pitch;
} so101_arm_pose_t;

typedef struct {
    so101_arm_motion_mode_t mode;
    so101_arm_motion_state_t state;
    so101_arm_pose_t start_pose;
    so101_arm_pose_t target_pose;
    float start_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float final_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float previous_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float elapsed_s;
    float duration_s;
    float progress;
    float stable_s;
    float settle_s;
    float tracking_error_s;
    uint32_t settle_feedback_ms;
    so101_pose_branch_t solution_branch;
} so101_arm_motion_t;

/* Non-moving target validation used before accepting a command. */
typedef enum {
    SO101_ARM_REACH_OK = 0,
    SO101_ARM_REACH_ERR_NULL,
    SO101_ARM_REACH_ERR_XYZ_RANGE,
    SO101_ARM_REACH_ERR_Z_LOW,
    SO101_ARM_REACH_ERR_Z_HIGH,
    SO101_ARM_REACH_ERR_IK,
    SO101_ARM_REACH_ERR_LIMIT_MARGIN,
    SO101_ARM_REACH_ERR_MOTION_LIMIT,
} so101_arm_reach_status_t;

typedef struct so101_arm_joint_class {
    void *ctx;
    void (*init)(void *ctx);
    void (*set_angle_rad)(void *ctx, float angle_rad);
    float (*get_angle_rad)(void *ctx);
    void (*enable_torque)(void *ctx, uint8_t enable);
    void (*update)(void *ctx);
    uint32_t (*get_faults)(void *ctx);
} so101_arm_joint_t;

typedef struct so101_arm_joint_group_class {
    void *ctx;
    void (*init)(void *ctx);
    void (*update)(void *ctx);
    void (*enable_torque)(void *ctx, uint8_t enable);
} so101_arm_joint_group_t;

typedef struct so101_arm_gripper_class {
    void *ctx;
    void (*init)(void *ctx);
    void (*set_angle_rad)(void *ctx, float angle_rad);
    float (*get_angle_rad)(void *ctx);
    void (*enable_torque)(void *ctx, uint8_t enable);
    uint32_t (*get_faults)(void *ctx);
} so101_arm_gripper_t;

typedef struct {
    sts_servo_bus_t *bus;
    sts_servo_t *servos;
    uint8_t servo_count;
    const uart_driver_t *uart;
    uint32_t timeout_ms;
    uint32_t consecutive_timeout_count;
} so101_arm_servo_group_t;

typedef struct so101_arm_class {
    so101_arm_target_t target_type;
    uint8_t is_initialized;

    so101_arm_position_t current_position;
    so101_arm_position_t target_position;
    so101_arm_pose_t last_pose_target;
    uint8_t last_pose_target_valid;
    float target_gripper_rad;

    float current_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float target_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float command_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float command_joint_velocity_rad_s[SO101_ACTIVE_JOINT_COUNT];

    float reached_angle_eps_rad;

    uint32_t fault_flags;
    uint32_t fatal_fault_flags;
    uint32_t nonfatal_joint_fault_mask;
    uint32_t over_temp_start_ms;
    uint32_t voltage_fault_start_ms;
    uint32_t bus_timeout_start_ms;
    uint32_t status_error_start_ms;
    so101_arm_fault_source_t fault_source;
    so101_arm_reach_status_t last_reach_status;
    robot_ik_options_t ik_options;
    so101_arm_motion_t motion;
    float feedback_joint_velocity_rad_s[SO101_ACTIVE_JOINT_COUNT];
    float previous_feedback_joint_rad[SO101_ACTIVE_JOINT_COUNT];
    uint32_t previous_feedback_ms[SO101_ACTIVE_JOINT_COUNT];

    so101_arm_joint_t joint[SO101_ACTIVE_JOINT_COUNT];
    so101_arm_joint_group_t joint_group;
    so101_arm_gripper_t gripper;
} so101_arm_t;

void so101_arm_init(so101_arm_t *arm);
void so101_arm_servo_group_init(void *ctx);
void so101_arm_servo_group_update(void *ctx);
void so101_arm_servo_group_enable_torque(void *ctx, uint8_t enable);
/* Target setters validate and prepare a command; hardware I/O remains in update. */
so101_arm_status_t so101_arm_set_position(so101_arm_t *arm,
                                          const so101_arm_position_t *position);
so101_arm_status_t so101_arm_set_pose(so101_arm_t *arm,
                                      const so101_arm_pose_t *pose);
/* Explicit trajectories validate the complete path before changing targets. */
so101_arm_status_t so101_arm_set_linear_pose(so101_arm_t *arm,
                                             const so101_arm_pose_t *pose,
                                             float speed_scale);
so101_arm_status_t so101_arm_set_joint_target(so101_arm_t *arm,
                                              const float joint_rad[SO101_ACTIVE_JOINT_COUNT],
                                              float speed_scale);
so101_arm_status_t so101_arm_set_j1_target(so101_arm_t *arm,
                                           float joint_rad, float speed_scale);
uint8_t so101_arm_motion_feedback_mask(const so101_arm_t *arm, uint32_t now_ms);
uint32_t so101_arm_motion_timeout_ms(const so101_arm_t *arm);
so101_arm_status_t so101_arm_set_home(so101_arm_t *arm);
so101_arm_status_t so101_arm_set_gripper_target(so101_arm_t *arm,
                                                float gripper_rad);
so101_arm_status_t so101_arm_hold_position(so101_arm_t *arm);
void so101_arm_enable_torque(so101_arm_t *arm, uint8_t enable);
float so101_arm_get_gripper_angle(const so101_arm_t *arm);
float so101_arm_get_gripper_target(const so101_arm_t *arm);
so101_arm_status_t so101_arm_update(so101_arm_t *arm, float dt);
uint8_t so101_arm_is_reached(const so101_arm_t *arm);
uint8_t so101_arm_is_target_reached(const so101_arm_t *arm);
uint8_t so101_arm_command_is_reached(const so101_arm_t *arm);
void so101_arm_clear_feedback(so101_arm_t *arm);
void so101_arm_clear_joint_feedback(so101_arm_t *arm);
uint8_t so101_arm_feedback_is_ready(const so101_arm_t *arm);
uint8_t so101_arm_target_is_committed(const so101_arm_t *arm);
uint8_t so101_arm_has_fatal_fault(so101_arm_t *arm, uint32_t now_ms);
void so101_arm_clear_fault(so101_arm_t *arm);

#endif /* _MDL_SO101_ARM_H_ */
