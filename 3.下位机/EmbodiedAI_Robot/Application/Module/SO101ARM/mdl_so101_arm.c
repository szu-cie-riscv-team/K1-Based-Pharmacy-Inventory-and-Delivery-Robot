#include "mdl_so101_arm.h"
#include "mdl_so101_arm_config.h"

#include <math.h>
#include <string.h>

static const float so101_arm_joint_min[SO101_ACTIVE_JOINT_COUNT] = {
    SO101_ARM_JOINT_1_MIN_RAD,
    SO101_ARM_JOINT_2_MIN_RAD,
    SO101_ARM_JOINT_3_MIN_RAD,
    SO101_ARM_JOINT_4_MIN_RAD,
    SO101_ARM_JOINT_5_MIN_RAD,
};

static const float so101_arm_joint_max[SO101_ACTIVE_JOINT_COUNT] = {
    SO101_ARM_JOINT_1_MAX_RAD,
    SO101_ARM_JOINT_2_MAX_RAD,
    SO101_ARM_JOINT_3_MAX_RAD,
    SO101_ARM_JOINT_4_MAX_RAD,
    SO101_ARM_JOINT_5_MAX_RAD,
};

static uint8_t so101_arm_gripper_target_is_valid(float gripper_rad);
static void so101_arm_set_gripper_angle(so101_arm_t *arm, float gripper_rad);
static so101_arm_reach_status_t so101_arm_check_reachable(
    so101_arm_t *arm,
    const so101_arm_position_t *target,
    float joint_rad[SO101_ACTIVE_JOINT_COUNT]);
static void so101_arm_cancel_motion(so101_arm_t *arm);
static so101_arm_status_t so101_arm_prepare_joint_motion(
    so101_arm_t *arm, const float joint_rad[SO101_ACTIVE_JOINT_COUNT],
    float speed_scale, so101_arm_motion_mode_t mode);

static float so101_arm_clampf(float value, float min, float max)
{
    if (value > max) {
        return max;
    }
    if (value < min) {
        return min;
    }
    return value;
}

static float so101_arm_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

/* Fixed fallback seed used only for target validation. */
static const float so101_arm_home_seed[SO101_ACTIVE_JOINT_COUNT] = {
    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,
};

static float so101_arm_joint_limit_margin(const float joint_rad[SO101_ACTIVE_JOINT_COUNT])
{
    float min_margin = 1000.0f;

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        float lower_margin = joint_rad[i] - so101_arm_joint_min[i];
        float upper_margin = so101_arm_joint_max[i] - joint_rad[i];
        float margin = (lower_margin < upper_margin) ? lower_margin : upper_margin;

        if (margin < min_margin) {
            min_margin = margin;
        }
    }

    return min_margin;
}

static so101_arm_reach_status_t so101_arm_check_workspace_bounds(const so101_arm_position_t *target)
{
    float r;

    if (target == 0) {
        return SO101_ARM_REACH_ERR_NULL;
    }

    if (target->z < SO101_ARM_WORKSPACE_Z_MIN_M) {
        return SO101_ARM_REACH_ERR_Z_LOW;
    }
    if (target->z > SO101_ARM_WORKSPACE_Z_MAX_M) {
        return SO101_ARM_REACH_ERR_Z_HIGH;
    }
    if ((target->x < SO101_ARM_WORKSPACE_X_MIN_M) ||
        (target->x > SO101_ARM_WORKSPACE_X_MAX_M) ||
        (target->y < SO101_ARM_WORKSPACE_Y_MIN_M) ||
        (target->y > SO101_ARM_WORKSPACE_Y_MAX_M)) {
        return SO101_ARM_REACH_ERR_XYZ_RANGE;
    }

    r = sqrtf((target->x * target->x) + (target->y * target->y));
    if ((r < SO101_ARM_WORKSPACE_R_MIN_M) ||
        (r > SO101_ARM_WORKSPACE_R_MAX_M)) {
        return SO101_ARM_REACH_ERR_XYZ_RANGE;
    }

    return SO101_ARM_REACH_OK;
}

void so101_arm_servo_group_init(void *ctx)
{
    so101_arm_servo_group_t *group = (so101_arm_servo_group_t *)ctx;

    if ((group == 0) || (group->bus == 0) || (group->servos == 0)) {
        return;
    }

    sts_servo_bus_init(group->bus, group->uart);
    group->bus->timeout_ms = group->timeout_ms;
    group->consecutive_timeout_count = 0UL;

    for (uint8_t i = 0U; i < group->servo_count; i++) {
        sts_servo_reset_runtime(&group->servos[i], group->bus);
    }
}

static uint8_t so101_arm_value_is_invalid(float value)
{
    return isfinite(value) ? 0U : 1U;
}

static so101_arm_servo_group_t *so101_arm_get_servo_group(const so101_arm_t *arm)
{
    if ((arm == 0) || (arm->joint_group.ctx == 0)) {
        return 0;
    }

    return (so101_arm_servo_group_t *)arm->joint_group.ctx;
}

void so101_arm_servo_group_update(void *ctx)
{
    so101_arm_servo_group_t *group = (so101_arm_servo_group_t *)ctx;
    sts_servo_status_t status;

    if ((group == 0) || (group->bus == 0) || (group->servos == 0)) {
        return;
    }

    status = sts_servo_update_sync(group->bus,
                                   group->servos,
                                   group->servo_count);
    if (status == STS_SERVO_ERR_TIMEOUT) {
        group->consecutive_timeout_count++;
    } else if (status == STS_SERVO_OK) {
        group->consecutive_timeout_count = 0UL;
    }
}

void so101_arm_servo_group_enable_torque(void *ctx, uint8_t enable)
{
    so101_arm_servo_group_t *group = (so101_arm_servo_group_t *)ctx;
    uint8_t value;

    if ((group == 0) || (group->bus == 0) || (group->servos == 0)) {
        return;
    }

    value = (enable == 0U) ? STS_SERVO_TORQUE_DISABLE : STS_SERVO_TORQUE_ENABLE;

    if (sts_servo_write_mem(group->bus,
                            STS_SERVO_BROADCAST_ID,
                            STS_SERVO_ADDR_TORQUE_ENABLE,
                            &value,
                            1U) == STS_SERVO_OK) {
        for (uint8_t i = 0U; i < group->servo_count; i++) {
            group->servos[i].torque_enabled = (enable == 0U) ? 0U : 1U;
        }
    }
}

static void so101_arm_limit_joints(float joint_rad[SO101_ACTIVE_JOINT_COUNT])
{
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        joint_rad[i] = so101_arm_clampf(joint_rad[i], so101_arm_joint_min[i], so101_arm_joint_max[i]);
    }
}

static void so101_arm_read_joints(so101_arm_t *arm)
{
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (arm->joint[i].get_angle_rad != 0) {
            arm->current_joint_rad[i] = arm->joint[i].get_angle_rad(arm->joint[i].ctx);
        }
    }
}

static void so101_arm_update_current_position(so101_arm_t *arm)
{
    mat4f_t tip_t;

    if (so101_fk_compute(arm->current_joint_rad, &tip_t) == ROBOT_OK) {
        arm->current_position.x = tip_t.m[0][3];
        arm->current_position.y = tip_t.m[1][3];
        arm->current_position.z = tip_t.m[2][3];
    }
}

static void so101_arm_collect_faults(so101_arm_t *arm)
{
    uint32_t faults = 0UL;

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (arm->joint[i].get_faults != 0) {
            faults |= arm->joint[i].get_faults(arm->joint[i].ctx);
        }
    }
    if (arm->gripper.get_faults != 0) {
        faults |= arm->gripper.get_faults(arm->gripper.ctx);
    }

    arm->fault_flags = faults;
}

static uint8_t so101_arm_fault_is_confirmed(uint8_t active,
                                            uint32_t *start_ms,
                                            uint32_t now_ms,
                                            uint32_t confirm_ms)
{
    if (active == 0U) {
        *start_ms = 0UL;
        return 0U;
    }
    if (*start_ms == 0UL) {
        *start_ms = now_ms;
        return 0U;
    }

    return ((uint32_t)(now_ms - *start_ms) >= confirm_ms) ? 1U : 0U;
}

static void so101_arm_reset_command_velocity(so101_arm_t *arm)
{
    memset(arm->command_joint_velocity_rad_s,
           0,
           sizeof(arm->command_joint_velocity_rad_s));
}

static so101_arm_status_t so101_arm_write_command_joints(so101_arm_t *arm)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (((arm->target_type == SO101_ARM_TARGET_HOME) ||
             (arm->target_type == SO101_ARM_TARGET_HOLD)) &&
            (group != 0) && (group->servos != 0) && (i < group->servo_count)) {
            if (sts_servo_set_recovery_angle_rad(&group->servos[i], arm->command_joint_rad[i]) != STS_SERVO_OK) {
                return SO101_ARM_ERR_FEEDBACK;
            }
        } else if (arm->joint[i].set_angle_rad != 0) {
            arm->joint[i].set_angle_rad(arm->joint[i].ctx, arm->command_joint_rad[i]);
        }
    }
    return SO101_ARM_OK;
}

static void so101_arm_update_joint_io(so101_arm_t *arm)
{
    if (arm->joint_group.update != 0) {
        arm->joint_group.update(arm->joint_group.ctx);
        return;
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (arm->joint[i].update != 0) {
            arm->joint[i].update(arm->joint[i].ctx);
        }
    }
}

static uint8_t so101_arm_joint_target_reached(const so101_arm_t *arm)
{
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if ((!isfinite(arm->current_joint_rad[i])) ||
            (!isfinite(arm->target_joint_rad[i])) ||
            (so101_arm_absf(arm->target_joint_rad[i] - arm->current_joint_rad[i]) >
             arm->reached_angle_eps_rad)) {
            return 0U;
        }
    }
    return 1U;
}

void so101_arm_init(so101_arm_t *arm)
{
    if (arm == 0) {
        return;
    }

    if (arm->reached_angle_eps_rad == 0.0f) {
        arm->reached_angle_eps_rad = SO101_ARM_REACHED_ANGLE_EPS_RAD;
    }
    if (arm->nonfatal_joint_fault_mask == 0UL) {
        arm->nonfatal_joint_fault_mask = STS_SERVO_FAULT_POSITION_ERROR |
                                         STS_SERVO_FAULT_OVER_LOAD |
                                         STS_SERVO_FAULT_OVER_CURRENT;
    }
    so101_ik_default_options(&arm->ik_options);

    if (arm->joint_group.init != 0) {
        arm->joint_group.init(arm->joint_group.ctx);
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (arm->joint[i].init != 0) {
            arm->joint[i].init(arm->joint[i].ctx);
        }
    }
    if (arm->gripper.init != 0) {
        arm->gripper.init(arm->gripper.ctx);
    }

    so101_arm_read_joints(arm);
    so101_arm_limit_joints(arm->current_joint_rad);
    memcpy(arm->target_joint_rad, arm->current_joint_rad, sizeof(arm->target_joint_rad));
    memcpy(arm->command_joint_rad, arm->current_joint_rad, sizeof(arm->command_joint_rad));
    so101_arm_reset_command_velocity(arm);
    so101_arm_update_current_position(arm);
    arm->target_position = arm->current_position;
    arm->last_pose_target_valid = 0U;
    arm->target_gripper_rad = so101_arm_get_gripper_angle(arm);
    arm->target_type = SO101_ARM_TARGET_JOINT;
    so101_arm_cancel_motion(arm);
    memset(arm->feedback_joint_velocity_rad_s, 0, sizeof(arm->feedback_joint_velocity_rad_s));
    memset(arm->previous_feedback_ms, 0, sizeof(arm->previous_feedback_ms));
    memcpy(arm->previous_feedback_joint_rad, arm->current_joint_rad, sizeof(arm->previous_feedback_joint_rad));
    arm->fault_flags = 0UL;
    arm->fatal_fault_flags = 0UL;
    arm->fault_source = SO101_ARM_FAULT_SRC_NONE;
    arm->over_temp_start_ms = 0UL;
    arm->voltage_fault_start_ms = 0UL;
    arm->bus_timeout_start_ms = 0UL;
    arm->status_error_start_ms = 0UL;
    arm->is_initialized = 1U;
    arm->last_reach_status = SO101_ARM_REACH_OK;
}

static so101_arm_status_t so101_arm_set_joint_angles(
    so101_arm_t *arm, const float joint_rad[SO101_ACTIVE_JOINT_COUNT])
{
    return so101_arm_prepare_joint_motion(arm, joint_rad, 1.0f, SO101_ARM_MOTION_JOINT);
}

so101_arm_status_t so101_arm_set_position(so101_arm_t *arm,
                                          const so101_arm_position_t *position)
{
    so101_arm_reach_status_t reach_status;
    float joint_rad[SO101_ACTIVE_JOINT_COUNT];

    if ((arm == 0) || (position == 0)) {
        return SO101_ARM_ERR_NULL;
    }
    if ((so101_arm_value_is_invalid(position->x) != 0U) ||
        (so101_arm_value_is_invalid(position->y) != 0U) ||
        (so101_arm_value_is_invalid(position->z) != 0U)) {
        return SO101_ARM_ERR_PARAM;
    }

    reach_status = so101_arm_check_reachable(arm, position, joint_rad);
    arm->last_reach_status = reach_status;
    if (reach_status != SO101_ARM_REACH_OK) {
        return SO101_ARM_ERR_IK;
    }

    if (so101_arm_set_joint_angles(arm, joint_rad) != SO101_ARM_OK) {
        return SO101_ARM_ERR_PARAM;
    }
    arm->target_position = *position;
    return SO101_ARM_OK;
}

static so101_arm_reach_status_t so101_arm_solve_pose(
    so101_arm_t *arm,
    const so101_arm_pose_t *pose,
    const float seed_joint_rad[SO101_ACTIVE_JOINT_COUNT],
    so101_pose_branch_t required_branch,
    float joint_rad[SO101_ACTIVE_JOINT_COUNT],
    robot_ik_info_t *result_info)
{
    robot_pose_target_t pose_target;
    robot_ik_info_t ik_info = {0};
    float limit_margin;
    robot_status_t robot_status;

    pose_target.position.x = pose->x;
    pose_target.position.y = pose->y;
    pose_target.position.z = pose->z;
    pose_target.roll_rad = pose->roll;
    pose_target.pitch_rad = pose->pitch;
    robot_status = so101_pose_ik_branch(&pose_target,
                                        seed_joint_rad,
                                        &arm->ik_options,
                                        required_branch,
                                        joint_rad,
                                        &ik_info);
    if ((robot_status != ROBOT_OK) ||
        (ik_info.position_error_m > SO101_ARM_REACH_IK_TOLERANCE_M)) {
        return SO101_ARM_REACH_ERR_IK;
    }

    limit_margin = so101_arm_joint_limit_margin(joint_rad);
    if (limit_margin < SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD) {
        return SO101_ARM_REACH_ERR_LIMIT_MARGIN;
    }

    if (result_info != 0) {
        *result_info = ik_info;
    }

    return SO101_ARM_REACH_OK;
}

static void so101_arm_set_position_stream(so101_arm_t *arm, uint8_t enable)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    if ((group == 0) || (group->servos == 0) ||
        (group->servo_count < SO101_ACTIVE_JOINT_COUNT)) {
        return;
    }
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        sts_servo_set_position_stream(&group->servos[i], enable);
    }
}

static void so101_arm_cancel_motion(so101_arm_t *arm)
{
    so101_arm_set_position_stream(arm, 0U);
    memset(&arm->motion, 0, sizeof(arm->motion));
}

uint8_t so101_arm_motion_feedback_mask(const so101_arm_t *arm, uint32_t now_ms)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);
    uint8_t mask = 0U;

    if ((group == 0) || (group->servos == 0) ||
        (group->servo_count < SO101_ACTIVE_JOINT_COUNT)) {
        return 0U;
    }
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if ((group->servos[i].feedback_dirty != 0U) &&
            isfinite(group->servos[i].current_angle_rad) &&
            isfinite(arm->current_joint_rad[i]) &&
            ((uint32_t)(now_ms - group->servos[i].last_feedback_ms) <=
             SO101_ARM_MOTION_FEEDBACK_MAX_AGE_MS)) {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static uint8_t so101_arm_speed_scale_is_valid(float speed_scale)
{
    return ((isfinite(speed_scale) != 0) &&
            (speed_scale >= SO101_ARM_MOTION_MIN_SPEED_SCALE) &&
            (speed_scale <= 1.0f))
               ? 1U
               : 0U;
}

static void so101_arm_pose_from_feedback(const so101_arm_t *arm, so101_arm_pose_t *pose)
{
    pose->x = arm->current_position.x;
    pose->y = arm->current_position.y;
    pose->z = arm->current_position.z;
    /* These are the SO101 tool-angle conventions, not world Euler angles. */
    pose->roll = arm->current_joint_rad[SO101_JOINT_WRIST_ROLL];
    pose->pitch = arm->current_joint_rad[SO101_JOINT_SHOULDER_LIFT] +
                  arm->current_joint_rad[SO101_JOINT_ELBOW_FLEX] +
                  arm->current_joint_rad[SO101_JOINT_WRIST_FLEX];
}

static void so101_arm_interpolate_pose(const so101_arm_pose_t *start,
                                       const so101_arm_pose_t *target,
                                       float ratio, so101_arm_pose_t *pose)
{
    pose->x = start->x + ((target->x - start->x) * ratio);
    pose->y = start->y + ((target->y - start->y) * ratio);
    pose->z = start->z + ((target->z - start->z) * ratio);
    /* All five joints have bounded travel: do not wrap through a hard stop. */
    pose->roll = start->roll + ((target->roll - start->roll) * ratio);
    pose->pitch = start->pitch + ((target->pitch - start->pitch) * ratio);
}

static float so101_arm_motion_joint_duration(float max_dq, float max_d2q)
{
    float speed_duration = (1.875f * max_dq) / SO101_ARM_MOTION_JOINT_SPEED_RAD_S;
    float accel_duration = sqrtf(((3.515625f * max_d2q) + (5.773503f * max_dq)) /
                                 SO101_ARM_MOTION_JOINT_ACCEL_RAD_S2);

    return (speed_duration > accel_duration) ? speed_duration : accel_duration;
}

static so101_arm_status_t so101_arm_commit_motion(so101_arm_t *arm,
                                                  so101_arm_motion_t *motion,
                                                  float speed_scale)
{
    motion->duration_s /= speed_scale;
    if (motion->duration_s < SO101_ARM_MOTION_MIN_DURATION_S) {
        motion->duration_s = SO101_ARM_MOTION_MIN_DURATION_S;
    }
    if ((!isfinite(motion->duration_s)) ||
        (motion->duration_s > SO101_ARM_MOTION_MAX_DURATION_S)) {
        arm->last_reach_status = SO101_ARM_REACH_ERR_MOTION_LIMIT;
        return SO101_ARM_ERR_PARAM;
    }
    motion->state = SO101_ARM_MOTION_RUNNING;
    arm->motion = *motion;
    memcpy(arm->target_joint_rad, motion->final_joint_rad, sizeof(arm->target_joint_rad));
    memcpy(arm->command_joint_rad, motion->start_joint_rad, sizeof(arm->command_joint_rad));
    so101_arm_reset_command_velocity(arm);
    so101_arm_set_position_stream(arm, 1U);
    arm->target_type = SO101_ARM_TARGET_MOTION;
    arm->last_pose_target_valid = 0U;
    arm->last_reach_status = SO101_ARM_REACH_OK;
    return SO101_ARM_OK;
}

static so101_arm_status_t so101_arm_prepare_joint_motion(
    so101_arm_t *arm, const float joint_rad[SO101_ACTIVE_JOINT_COUNT],
    float speed_scale, so101_arm_motion_mode_t mode)
{
    so101_arm_motion_t motion = {0};
    mat4f_t tip_t;
    float max_dq = 0.0f;

    if ((arm == 0) || (joint_rad == 0)) {
        return SO101_ARM_ERR_NULL;
    }
    if (so101_arm_speed_scale_is_valid(speed_scale) == 0U) {
        return SO101_ARM_ERR_PARAM;
    }
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        float delta;

        if ((!isfinite(joint_rad[i])) ||
            (joint_rad[i] < (so101_arm_joint_min[i] + SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD)) ||
            (joint_rad[i] > (so101_arm_joint_max[i] - SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD))) {
            arm->last_reach_status = SO101_ARM_REACH_ERR_LIMIT_MARGIN;
            return SO101_ARM_ERR_IK;
        }
        if (!isfinite(arm->current_joint_rad[i])) {
            return SO101_ARM_ERR_FEEDBACK;
        }
        motion.start_joint_rad[i] = arm->current_joint_rad[i];
        motion.previous_joint_rad[i] = arm->current_joint_rad[i];
        motion.final_joint_rad[i] = joint_rad[i];
        delta = so101_arm_absf(joint_rad[i] - arm->current_joint_rad[i]);
        if (delta > max_dq) {
            max_dq = delta;
        }
    }
    if (so101_fk_compute(joint_rad, &tip_t) != ROBOT_OK) {
        return SO101_ARM_ERR_IK;
    }
    motion.mode = mode;
    motion.duration_s = so101_arm_motion_joint_duration(max_dq, 0.0f);
    if (so101_arm_commit_motion(arm, &motion, speed_scale) != SO101_ARM_OK) {
        return SO101_ARM_ERR_PARAM;
    }
    arm->target_position.x = tip_t.m[0][3];
    arm->target_position.y = tip_t.m[1][3];
    arm->target_position.z = tip_t.m[2][3];
    return SO101_ARM_OK;
}

so101_arm_status_t so101_arm_set_joint_target(so101_arm_t *arm,
                                              const float joint_rad[SO101_ACTIVE_JOINT_COUNT],
                                              float speed_scale)
{
    return so101_arm_prepare_joint_motion(arm, joint_rad, speed_scale, SO101_ARM_MOTION_JOINT);
}

so101_arm_status_t so101_arm_set_j1_target(so101_arm_t *arm, float joint_rad, float speed_scale)
{
    float target[SO101_ACTIVE_JOINT_COUNT];

    if (arm == 0) {
        return SO101_ARM_ERR_NULL;
    }
    memcpy(target, arm->current_joint_rad, sizeof(target));
    target[SO101_JOINT_SHOULDER_PAN] = joint_rad;
    return so101_arm_prepare_joint_motion(arm, target, speed_scale, SO101_ARM_MOTION_J1);
}

static so101_arm_reach_status_t so101_arm_linear_start_branch(
    so101_arm_t *arm, const so101_arm_pose_t *pose, so101_pose_branch_t *branch)
{
    float best_distance = 1000.0f;
    so101_arm_reach_status_t result = SO101_ARM_REACH_ERR_IK;

    for (uint8_t b = SO101_POSE_BRANCH_ELBOW_POS; b <= SO101_POSE_BRANCH_ELBOW_NEG; b++) {
        float q[SO101_ACTIVE_JOINT_COUNT];
        float distance = 0.0f;
        so101_arm_reach_status_t status = so101_arm_solve_pose(
            arm, pose, arm->current_joint_rad, (so101_pose_branch_t)b, q, 0);

        if (status != SO101_ARM_REACH_OK) {
            continue;
        }
        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            float delta = q[i] - arm->current_joint_rad[i];
            distance += delta * delta;
        }
        if (distance < best_distance) {
            best_distance = distance;
            *branch = (so101_pose_branch_t)b;
            result = SO101_ARM_REACH_OK;
        }
    }
    /* Starting a Cartesian path must not select a different physical posture. */
    if (best_distance > (SO101_ARM_REACHED_ANGLE_EPS_RAD * SO101_ARM_REACHED_ANGLE_EPS_RAD)) {
        return SO101_ARM_REACH_ERR_IK;
    }
    return result;
}

so101_arm_status_t so101_arm_set_linear_pose(so101_arm_t *arm,
                                             const so101_arm_pose_t *pose, float speed_scale)
{
    so101_arm_motion_t motion = {0};
    so101_arm_reach_status_t reach_status;
    float distance_m;
    float orientation_distance;
    uint16_t samples;

    if ((arm == 0) || (pose == 0)) {
        return SO101_ARM_ERR_NULL;
    }
    if ((!isfinite(pose->x)) || (!isfinite(pose->y)) || (!isfinite(pose->z)) ||
        (!isfinite(pose->roll)) || (!isfinite(pose->pitch)) ||
        (so101_arm_speed_scale_is_valid(speed_scale) == 0U)) {
        return SO101_ARM_ERR_PARAM;
    }
    {
        so101_arm_position_t position = {pose->x, pose->y, pose->z};
        reach_status = so101_arm_check_workspace_bounds(&position);
        if (reach_status != SO101_ARM_REACH_OK) {
            arm->last_reach_status = reach_status;
            return SO101_ARM_ERR_IK;
        }
    }
    motion.mode = SO101_ARM_MOTION_LINEAR;
    so101_arm_pose_from_feedback(arm, &motion.start_pose);
    motion.target_pose = *pose;
    memcpy(motion.start_joint_rad, arm->current_joint_rad, sizeof(motion.start_joint_rad));
    memcpy(motion.previous_joint_rad, arm->current_joint_rad, sizeof(motion.previous_joint_rad));
    reach_status = so101_arm_linear_start_branch(arm, &motion.start_pose, &motion.solution_branch);
    if (reach_status != SO101_ARM_REACH_OK) {
        arm->last_reach_status = reach_status;
        return SO101_ARM_ERR_IK;
    }
    distance_m = sqrtf((pose->x - motion.start_pose.x) * (pose->x - motion.start_pose.x) +
                       (pose->y - motion.start_pose.y) * (pose->y - motion.start_pose.y) +
                       (pose->z - motion.start_pose.z) * (pose->z - motion.start_pose.z));
    orientation_distance = so101_arm_absf(pose->roll - motion.start_pose.roll) +
                           so101_arm_absf(pose->pitch - motion.start_pose.pitch);
    {
        float count = ceilf(distance_m / SO101_ARM_MOTION_PREFLIGHT_STEP_M);
        float angle_count = ceilf(orientation_distance / SO101_ARM_MOTION_PREFLIGHT_ANGLE_RAD);
        if (angle_count > count) {
            count = angle_count;
        }
        if ((!isfinite(count)) || (count > (float)SO101_ARM_MOTION_PREFLIGHT_MAX_SAMPLES)) {
            arm->last_reach_status = SO101_ARM_REACH_ERR_MOTION_LIMIT;
            return SO101_ARM_ERR_PARAM;
        }
        samples = (uint16_t)count;
        if (samples < SO101_ARM_MOTION_PREFLIGHT_MIN_SAMPLES) {
            samples = SO101_ARM_MOTION_PREFLIGHT_MIN_SAMPLES;
        }
    }
    for (;;) {
        float previous[SO101_ACTIVE_JOINT_COUNT];
        float previous_previous[SO101_ACTIVE_JOINT_COUNT];
        float max_dq = 0.0f;
        float max_d2q = 0.0f;
        uint8_t refine = 0U;

        memcpy(previous, arm->current_joint_rad, sizeof(previous));
        memcpy(previous_previous, previous, sizeof(previous_previous));
        for (uint16_t n = 0U; n <= samples; n++) {
            so101_arm_pose_t sample_pose;
            so101_arm_position_t position;
            float q[SO101_ACTIVE_JOINT_COUNT];

            so101_arm_interpolate_pose(&motion.start_pose, pose, (float)n / (float)samples, &sample_pose);
            position.x = sample_pose.x;
            position.y = sample_pose.y;
            position.z = sample_pose.z;
            reach_status = so101_arm_check_workspace_bounds(&position);
            if (reach_status == SO101_ARM_REACH_OK) {
                reach_status = so101_arm_solve_pose(arm, &sample_pose, previous,
                                                    motion.solution_branch, q, 0);
            }
            if (reach_status != SO101_ARM_REACH_OK) {
                arm->last_reach_status = reach_status;
                return SO101_ARM_ERR_IK;
            }
            if (n > 0U) {
                for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
                    float delta = so101_arm_absf(q[i] - previous[i]);
                    float derivative = delta * (float)samples;
                    if (delta > SO101_ARM_MOTION_SAMPLE_JOINT_STEP_RAD) {
                        refine = 1U;
                    }
                    if (derivative > max_dq) {
                        max_dq = derivative;
                    }
                    if (n > 1U) {
                        float curvature = so101_arm_absf(q[i] - (2.0f * previous[i]) +
                                                         previous_previous[i]) *
                                          (float)samples * (float)samples;
                        if (curvature > max_d2q) {
                            max_d2q = curvature;
                        }
                    }
                }
            }
            memcpy(previous_previous, previous, sizeof(previous_previous));
            memcpy(previous, q, sizeof(previous));
        }
        if (refine != 0U) {
            if (samples > (SO101_ARM_MOTION_PREFLIGHT_MAX_SAMPLES / 2U)) {
                arm->last_reach_status = SO101_ARM_REACH_ERR_MOTION_LIMIT;
                return SO101_ARM_ERR_IK;
            }
            samples = (uint16_t)(samples * 2U);
            continue;
        }
        memcpy(motion.final_joint_rad, previous, sizeof(previous));
        motion.duration_s = so101_arm_motion_joint_duration(max_dq, max_d2q) *
                            SO101_ARM_MOTION_LINEAR_JOINT_MARGIN;
        {
            float speed_duration = (1.875f * distance_m) / SO101_ARM_MOTION_LINEAR_SPEED_M_S;
            float accel_duration = sqrtf((5.773503f * distance_m) / SO101_ARM_MOTION_LINEAR_ACCEL_M_S2);
            if (speed_duration > motion.duration_s) {
                motion.duration_s = speed_duration;
            }
            if (accel_duration > motion.duration_s) {
                motion.duration_s = accel_duration;
            }
        }
        break;
    }
    if (so101_arm_commit_motion(arm, &motion, speed_scale) != SO101_ARM_OK) {
        return SO101_ARM_ERR_PARAM;
    }
    arm->target_position.x = pose->x;
    arm->target_position.y = pose->y;
    arm->target_position.z = pose->z;
    arm->last_pose_target = *pose;
    arm->last_pose_target_valid = 1U;
    return SO101_ARM_OK;
}

/* Compatibility selection only; explicit MOVEL has no direction/length heuristic. */
static uint8_t so101_arm_pose_uses_horizontal_cartesian(
    const so101_arm_t *arm, const so101_arm_pose_t *pose, float *distance_m)
{
    float dx = pose->x - arm->current_position.x;
    float dy = pose->y - arm->current_position.y;
    float dz = pose->z - arm->current_position.z;
    float horizontal_m = sqrtf(dx * dx + dy * dy);

    *distance_m = sqrtf(horizontal_m * horizontal_m + dz * dz);
    return ((arm->last_pose_target_valid != 0U) &&
            (so101_arm_joint_target_reached(arm) != 0U) &&
            (horizontal_m >= SO101_ARM_HORIZONTAL_MIN_DISTANCE_M) &&
            (*distance_m <= SO101_ARM_HORIZONTAL_MAX_DISTANCE_M) &&
            (so101_arm_absf(dz) <= horizontal_m * SO101_ARM_HORIZONTAL_MAX_VERTICAL_RATIO) &&
            (so101_arm_absf(pose->roll - arm->last_pose_target.roll) <= SO101_ARM_HORIZONTAL_ORIENTATION_EPS_RAD) &&
            (so101_arm_absf(pose->pitch - arm->last_pose_target.pitch) <= SO101_ARM_HORIZONTAL_ORIENTATION_EPS_RAD))
               ? 1U
               : 0U;
}

static so101_arm_status_t so101_arm_motion_fail(so101_arm_t *arm, so101_arm_status_t status)
{
    arm->motion.state = SO101_ARM_MOTION_FAILED;
    memcpy(arm->target_joint_rad, arm->current_joint_rad, sizeof(arm->target_joint_rad));
    memcpy(arm->command_joint_rad, arm->current_joint_rad, sizeof(arm->command_joint_rad));
    so101_arm_reset_command_velocity(arm);
    so101_arm_set_position_stream(arm, 0U);
    return status;
}

static float so101_arm_quintic_ratio(float progress)
{
    /* Reflect the second half to avoid cancellation and reversal near s = 1. */
    float t = (progress <= 0.5f) ? progress : 1.0f - progress;
    float ratio = t * t * t * (10.0f + t * (-15.0f + 6.0f * t));

    return (progress <= 0.5f) ? ratio : 1.0f - ratio;
}

static so101_arm_status_t so101_arm_advance_motion(so101_arm_t *arm, float dt)
{
    so101_arm_motion_t *motion = &arm->motion;
    uint32_t now_ms = sts_servo_platform_get_tick_ms();
    uint8_t reached;

    if ((motion->state != SO101_ARM_MOTION_RUNNING) &&
        (motion->state != SO101_ARM_MOTION_SETTLING)) {
        return SO101_ARM_OK;
    }
    if ((!isfinite(dt)) || (dt <= 0.0f) || (dt > SO101_ARM_MOTION_MAX_UPDATE_S)) {
        return so101_arm_motion_fail(arm, SO101_ARM_ERR_TRACKING);
    }
    if (so101_arm_motion_feedback_mask(arm, now_ms) != ((1U << SO101_ACTIVE_JOINT_COUNT) - 1U)) {
        return so101_arm_motion_fail(arm, SO101_ARM_ERR_FEEDBACK);
    }
    if (motion->state == SO101_ARM_MOTION_RUNNING) {
        float ratio;
        float q[SO101_ACTIVE_JOINT_COUNT];
#if (SO101_ARM_MOTION_FINAL_ERROR_ONLY == 0U)
        uint8_t tracking_error = 0U;

        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            if (so101_arm_absf(arm->command_joint_rad[i] - arm->current_joint_rad[i]) >
                SO101_ARM_MOTION_TRACKING_ERROR_RAD) {
                tracking_error = 1U;
            }
        }
        motion->tracking_error_s = (tracking_error != 0U) ? motion->tracking_error_s + dt : 0.0f;
        if (motion->tracking_error_s >= SO101_ARM_MOTION_TRACKING_CONFIRM_S) {
            return so101_arm_motion_fail(arm, SO101_ARM_ERR_TRACKING);
        }
#endif
        motion->elapsed_s += dt;
        motion->progress = so101_arm_clampf(motion->elapsed_s / motion->duration_s, 0.0f, 1.0f);
        ratio = so101_arm_quintic_ratio(motion->progress);
        if (motion->progress >= 1.0f) {
            memcpy(q, motion->final_joint_rad, sizeof(q));
        } else if (motion->mode == SO101_ARM_MOTION_LINEAR) {
            so101_arm_pose_t pose;
            so101_arm_reach_status_t reach_status;

            so101_arm_interpolate_pose(&motion->start_pose, &motion->target_pose, ratio, &pose);
            reach_status = so101_arm_solve_pose(arm, &pose, motion->previous_joint_rad,
                                                motion->solution_branch, q, 0);
            if (reach_status != SO101_ARM_REACH_OK) {
                arm->last_reach_status = reach_status;
                return so101_arm_motion_fail(arm, SO101_ARM_ERR_IK);
            }
        } else {
            for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
                q[i] = motion->start_joint_rad[i] +
                       (motion->final_joint_rad[i] - motion->start_joint_rad[i]) * ratio;
            }
        }
        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            arm->command_joint_velocity_rad_s[i] = (q[i] - arm->command_joint_rad[i]) / dt;
            arm->command_joint_rad[i] = q[i];
        }
        memcpy(motion->previous_joint_rad, q, sizeof(q));
        if (motion->progress >= 1.0f) {
            so101_arm_reset_command_velocity(arm);
            motion->state = SO101_ARM_MOTION_SETTLING;
            motion->settle_feedback_ms = now_ms;
        }
        return SO101_ARM_OK;
    }
    motion->settle_s += dt;
    {
        so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);
        uint32_t max_age_ms = 0UL;
        uint32_t feedback_ms;

        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            uint32_t age = now_ms - group->servos[i].last_feedback_ms;
            if (age > max_age_ms) {
                max_age_ms = age;
            }
        }
        feedback_ms = now_ms - max_age_ms;
        /* Require a new complete feedback set after the path ends. */
        if ((int32_t)(feedback_ms - motion->settle_feedback_ms) <= 0) {
            if (motion->settle_s >= SO101_ARM_MOTION_SETTLE_TIMEOUT_S) {
                return so101_arm_motion_fail(arm, SO101_ARM_ERR_GOAL);
            }
            return SO101_ARM_OK;
        }
#if (SO101_ARM_MOTION_FINAL_ERROR_ONLY == 0U)
        dt = (float)(feedback_ms - motion->settle_feedback_ms) * 0.001f;
#endif
        motion->settle_feedback_ms = feedback_ms;
    }
    reached = so101_arm_joint_target_reached(arm);
#if (SO101_ARM_MOTION_FINAL_ERROR_ONLY == 0U)
    if (reached != 0U) {
        uint8_t stopped = 1U;
        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            if (so101_arm_absf(arm->feedback_joint_velocity_rad_s[i]) >
                SO101_ARM_MOTION_STOPPED_SPEED_RAD_S) {
                stopped = 0U;
            }
        }
        motion->stable_s = (stopped != 0U) ? motion->stable_s + dt : 0.0f;
    } else {
        motion->stable_s = 0.0f;
    }
    reached = (motion->stable_s >= SO101_ARM_MOTION_SETTLE_TIME_S) ? 1U : 0U;
#endif
    if (reached != 0U) {
        motion->state = SO101_ARM_MOTION_COMPLETED;
        so101_arm_set_position_stream(arm, 0U);
    } else if (motion->settle_s >= SO101_ARM_MOTION_SETTLE_TIMEOUT_S) {
        return so101_arm_motion_fail(arm, SO101_ARM_ERR_GOAL);
    }
    return SO101_ARM_OK;
}

uint32_t so101_arm_motion_timeout_ms(const so101_arm_t *arm)
{
    if (arm == 0) {
        return 0UL;
    }
    return (uint32_t)ceilf((arm->motion.duration_s + SO101_ARM_MOTION_SETTLE_TIMEOUT_S) * 1000.0f) +
           SO101_ARM_MOTION_TIMEOUT_MARGIN_MS;
}

so101_arm_status_t so101_arm_set_pose(so101_arm_t *arm,
                                      const so101_arm_pose_t *pose)
{
    so101_arm_position_t position;
    so101_arm_reach_status_t reach_status;
    float joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float distance_m;

    if ((arm == 0) || (pose == 0)) {
        return SO101_ARM_ERR_NULL;
    }
    if ((so101_arm_value_is_invalid(pose->x) != 0U) ||
        (so101_arm_value_is_invalid(pose->y) != 0U) ||
        (so101_arm_value_is_invalid(pose->z) != 0U) ||
        (so101_arm_value_is_invalid(pose->roll) != 0U) ||
        (so101_arm_value_is_invalid(pose->pitch) != 0U)) {
        return SO101_ARM_ERR_PARAM;
    }

    position.x = pose->x;
    position.y = pose->y;
    position.z = pose->z;
    reach_status = so101_arm_check_workspace_bounds(&position);
    if (reach_status != SO101_ARM_REACH_OK) {
        arm->last_reach_status = reach_status;
        return SO101_ARM_ERR_IK;
    }

    if (so101_arm_pose_uses_horizontal_cartesian(arm,
                                                 pose,
                                                 &distance_m) != 0U) {
        return so101_arm_set_linear_pose(arm, pose, 1.0f);
    }

    reach_status = so101_arm_solve_pose(arm,
                                        pose,
                                        arm->current_joint_rad,
                                        SO101_POSE_BRANCH_ANY,
                                        joint_rad,
                                        0);
    if (reach_status != SO101_ARM_REACH_OK) {
        arm->last_reach_status = reach_status;
        return SO101_ARM_ERR_IK;
    }

    if (so101_arm_set_joint_angles(arm, joint_rad) != SO101_ARM_OK) {
        return SO101_ARM_ERR_PARAM;
    }
    arm->target_position.x = pose->x;
    arm->target_position.y = pose->y;
    arm->target_position.z = pose->z;
    arm->last_pose_target = *pose;
    arm->last_pose_target_valid = 1U;
    arm->last_reach_status = SO101_ARM_REACH_OK;
    return SO101_ARM_OK;
}

so101_arm_status_t so101_arm_set_home(so101_arm_t *arm)
{
    float joint_rad[SO101_ACTIVE_JOINT_COUNT] = {
        SO101_ARM_HOME_JOINT_1_RAD,
        SO101_ARM_HOME_JOINT_2_RAD,
        SO101_ARM_HOME_JOINT_3_RAD,
        SO101_ARM_HOME_JOINT_4_RAD,
        SO101_ARM_HOME_JOINT_5_RAD,
    };
    mat4f_t tip_t;

    if (arm == 0) {
        return SO101_ARM_ERR_NULL;
    }

    if (so101_arm_set_joint_angles(arm, joint_rad) != SO101_ARM_OK) {
        return SO101_ARM_ERR_PARAM;
    }
    if (so101_fk_compute(joint_rad, &tip_t) == ROBOT_OK) {
        arm->target_position.x = tip_t.m[0][3];
        arm->target_position.y = tip_t.m[1][3];
        arm->target_position.z = tip_t.m[2][3];
    }
    (void)so101_arm_set_gripper_target(arm, SO101_ARM_HOME_GRIPPER_RAD);
    arm->target_type = SO101_ARM_TARGET_HOME;
    return SO101_ARM_OK;
}

so101_arm_status_t so101_arm_set_gripper_target(so101_arm_t *arm,
                                                float gripper_rad)
{
    if (arm == 0) {
        return SO101_ARM_ERR_NULL;
    }
    if (so101_arm_gripper_target_is_valid(gripper_rad) == 0U) {
        return SO101_ARM_ERR_PARAM;
    }

    so101_arm_set_gripper_angle(arm, gripper_rad);
    arm->target_gripper_rad = gripper_rad;
    if ((arm->motion.state != SO101_ARM_MOTION_RUNNING) &&
        (arm->motion.state != SO101_ARM_MOTION_SETTLING)) {
        arm->target_type = SO101_ARM_TARGET_GRIPPER;
    }
    return SO101_ARM_OK;
}

static uint8_t so101_arm_gripper_target_is_valid(float gripper_rad)
{
    return ((so101_arm_value_is_invalid(gripper_rad) == 0U) &&
            (gripper_rad >= SO101_ARM_GRIPPER_MIN_RAD) &&
            (gripper_rad <= SO101_ARM_GRIPPER_MAX_RAD))
               ? 1U
               : 0U;
}

so101_arm_status_t so101_arm_hold_position(so101_arm_t *arm)
{
    float joint_rad[SO101_ACTIVE_JOINT_COUNT];
    float gripper_rad;
    so101_arm_servo_group_t *group;

    if (arm == 0) {
        return SO101_ARM_ERR_NULL;
    }

    so101_arm_read_joints(arm);
    so101_arm_update_current_position(arm);
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        joint_rad[i] = arm->current_joint_rad[i];
        if (!isfinite(joint_rad[i])) {
            return SO101_ARM_ERR_FEEDBACK;
        }
    }
    gripper_rad = so101_arm_get_gripper_angle(arm);
    if (!isfinite(gripper_rad)) {
        return SO101_ARM_ERR_FEEDBACK;
    }

    so101_arm_cancel_motion(arm);
    memcpy(arm->target_joint_rad, joint_rad, sizeof(arm->target_joint_rad));
    memcpy(arm->command_joint_rad, joint_rad, sizeof(arm->command_joint_rad));
    so101_arm_reset_command_velocity(arm);
    arm->target_position = arm->current_position;
    arm->target_gripper_rad = gripper_rad;
    arm->target_type = SO101_ARM_TARGET_HOLD;
    group = so101_arm_get_servo_group(arm);
    if ((group != 0) && (group->servos != 0) &&
        (group->servo_count > SO101_ARM_GRIPPER_INDEX)) {
        if (sts_servo_set_recovery_angle_rad(&group->servos[SO101_ARM_GRIPPER_INDEX], gripper_rad) != STS_SERVO_OK) {
            return SO101_ARM_ERR_FEEDBACK;
        }
    } else if (arm->gripper.set_angle_rad != 0) {
        arm->gripper.set_angle_rad(arm->gripper.ctx, gripper_rad);
    }
    /* Startup polls the servo group directly before enabling torque. */
    return so101_arm_write_command_joints(arm);
}

void so101_arm_enable_torque(so101_arm_t *arm, uint8_t enable)
{
    if (arm == 0) {
        return;
    }

    so101_arm_reset_command_velocity(arm);

    if (arm->joint_group.enable_torque != 0) {
        arm->joint_group.enable_torque(arm->joint_group.ctx, enable);
    } else {
        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            if (arm->joint[i].enable_torque != 0) {
                arm->joint[i].enable_torque(arm->joint[i].ctx, enable);
            }
        }
        if (arm->gripper.enable_torque != 0) {
            arm->gripper.enable_torque(arm->gripper.ctx, enable);
        }
    }

    if (enable != 0U) {
        arm->fault_flags = 0UL;
        arm->fatal_fault_flags = 0UL;
    }
}

static void so101_arm_set_gripper_angle(so101_arm_t *arm, float gripper_rad)
{
    if ((arm == 0) || (arm->gripper.set_angle_rad == 0)) {
        return;
    }

    arm->gripper.set_angle_rad(arm->gripper.ctx, gripper_rad);
}

float so101_arm_get_gripper_angle(const so101_arm_t *arm)
{
    if ((arm == 0) || (arm->gripper.get_angle_rad == 0)) {
        return 0.0f;
    }

    return arm->gripper.get_angle_rad(arm->gripper.ctx);
}

float so101_arm_get_gripper_target(const so101_arm_t *arm)
{
    return (arm != 0) ? arm->target_gripper_rad : 0.0f;
}

so101_arm_status_t so101_arm_update(so101_arm_t *arm, float dt)
{
    so101_arm_status_t motion_status;
    so101_arm_servo_group_t *group;

    if (arm == 0) {
        return SO101_ARM_ERR_NULL;
    }
    so101_arm_read_joints(arm);
    group = so101_arm_get_servo_group(arm);
    if ((group != 0) && (group->servos != 0) &&
        (group->servo_count >= SO101_ACTIVE_JOINT_COUNT)) {
        for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
            uint32_t stamp = group->servos[i].last_feedback_ms;
            uint32_t elapsed = stamp - arm->previous_feedback_ms[i];

            if ((group->servos[i].feedback_dirty != 0U) && (elapsed != 0UL)) {
                if ((arm->previous_feedback_ms[i] != 0UL) &&
                    (elapsed <= SO101_ARM_MOTION_FEEDBACK_MAX_AGE_MS)) {
                    float seconds = (float)elapsed * 0.001f;
                    float velocity = (arm->current_joint_rad[i] - arm->previous_feedback_joint_rad[i]) / seconds;
                    float gain = seconds / (SO101_ARM_MOTION_VELOCITY_FILTER_S + seconds);
                    arm->feedback_joint_velocity_rad_s[i] +=
                        gain * (velocity - arm->feedback_joint_velocity_rad_s[i]);
                } else {
                    arm->feedback_joint_velocity_rad_s[i] = 0.0f;
                }
                arm->previous_feedback_ms[i] = stamp;
                arm->previous_feedback_joint_rad[i] = arm->current_joint_rad[i];
            }
        }
    }
    so101_arm_update_current_position(arm);
    so101_arm_collect_faults(arm);
    if (arm->fatal_fault_flags != 0UL) {
        so101_arm_cancel_motion(arm);
        so101_arm_update_joint_io(arm);
        return SO101_ARM_ERR_FAULT;
    }
    motion_status = so101_arm_advance_motion(arm, dt);
    if (so101_arm_write_command_joints(arm) != SO101_ARM_OK) {
        motion_status = so101_arm_motion_fail(arm, SO101_ARM_ERR_FEEDBACK);
    }
    so101_arm_update_joint_io(arm);
    return motion_status;
}

uint8_t so101_arm_is_reached(const so101_arm_t *arm)
{
    if (arm == 0) {
        return 0U;
    }
    return so101_arm_joint_target_reached(arm);
}

uint8_t so101_arm_is_target_reached(const so101_arm_t *arm)
{
    if (arm == 0) {
        return 0U;
    }

    if ((arm->motion.state == SO101_ARM_MOTION_RUNNING) ||
        (arm->motion.state == SO101_ARM_MOTION_SETTLING) ||
        (arm->motion.state == SO101_ARM_MOTION_FAILED)) {
        return 0U;
    }
    if (arm->target_type == SO101_ARM_TARGET_GRIPPER) {
        return (so101_arm_absf(arm->target_gripper_rad -
                               so101_arm_get_gripper_angle(arm)) <=
                SO101_ARM_GRIPPER_REACHED_EPS_RAD)
                   ? 1U
                   : 0U;
    }
    if (arm->target_type == SO101_ARM_TARGET_HOME) {
        return ((so101_arm_is_reached(arm) != 0U) &&
                (so101_arm_absf(arm->target_gripper_rad -
                                so101_arm_get_gripper_angle(arm)) <=
                 SO101_ARM_GRIPPER_REACHED_EPS_RAD))
                   ? 1U
                   : 0U;
    }

    return so101_arm_is_reached(arm);
}

uint8_t so101_arm_command_is_reached(const so101_arm_t *arm)
{
    if (arm == 0) {
        return 0U;
    }

    if ((arm->motion.state == SO101_ARM_MOTION_RUNNING) ||
        (arm->motion.state == SO101_ARM_MOTION_SETTLING) ||
        (arm->motion.state == SO101_ARM_MOTION_FAILED)) {
        return 0U;
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (so101_arm_absf(arm->target_joint_rad[i] -
                           arm->command_joint_rad[i]) >
            arm->reached_angle_eps_rad) {
            return 0U;
        }
    }
    return 1U;
}

void so101_arm_clear_feedback(so101_arm_t *arm)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    if ((group == 0) || (group->servos == 0)) {
        return;
    }

    for (uint8_t i = 0U; i < group->servo_count; i++) {
        group->servos[i].feedback_dirty = 0U;
        group->servos[i].target_dirty = 0U;
    }
}

void so101_arm_clear_joint_feedback(so101_arm_t *arm)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    if ((group == 0) || (group->servos == 0) ||
        (group->servo_count < SO101_ACTIVE_JOINT_COUNT)) {
        return;
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        group->servos[i].feedback_dirty = 0U;
    }
}

uint8_t so101_arm_feedback_is_ready(const so101_arm_t *arm)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    if ((group == 0) || (group->servos == 0) ||
        (group->servo_count < SO101_ACTIVE_JOINT_COUNT)) {
        return 0U;
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (group->servos[i].feedback_dirty == 0U) {
            return 0U;
        }
    }
    return 1U;
}

uint8_t so101_arm_target_is_committed(const so101_arm_t *arm)
{
    so101_arm_servo_group_t *group = so101_arm_get_servo_group(arm);

    if ((group == 0) || (group->servos == 0) ||
        (group->servo_count < SO101_ACTIVE_JOINT_COUNT)) {
        return 0U;
    }

    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        if (group->servos[i].target_dirty != 0U) {
            return 0U;
        }
    }
    return 1U;
}

uint8_t so101_arm_has_fatal_fault(so101_arm_t *arm, uint32_t now_ms)
{
    so101_arm_servo_group_t *group;
    uint32_t faults;
    uint32_t fatal_faults;
    const uint32_t voltage_fault_mask = STS_SERVO_FAULT_UNDER_VOLTAGE |
                                        STS_SERVO_FAULT_OVER_VOLTAGE;

    if (arm == 0) {
        return 0U;
    }

    so101_arm_collect_faults(arm);
    faults = arm->fault_flags;
    fatal_faults = faults & ~arm->nonfatal_joint_fault_mask;

    if (so101_arm_fault_is_confirmed(
            (faults & STS_SERVO_FAULT_OVER_TEMP) != 0UL,
            &arm->over_temp_start_ms,
            now_ms,
            SO101_ARM_OVER_TEMP_CONFIRM_MS) != 0U) {
        arm->fatal_fault_flags = fatal_faults;
        arm->fault_source = SO101_ARM_FAULT_SRC_SERVO;
        return 1U;
    }
    if (so101_arm_fault_is_confirmed(
            (faults & voltage_fault_mask) != 0UL,
            &arm->voltage_fault_start_ms,
            now_ms,
            SO101_ARM_VOLTAGE_CONFIRM_MS) != 0U) {
        arm->fatal_fault_flags = fatal_faults;
        arm->fault_source = SO101_ARM_FAULT_SRC_SERVO;
        return 1U;
    }
    if (so101_arm_fault_is_confirmed(
            (faults & STS_SERVO_FAULT_BUS_TIMEOUT) != 0UL,
            &arm->bus_timeout_start_ms,
            now_ms,
            SO101_ARM_BUS_TIMEOUT_CONFIRM_MS) != 0U) {
        arm->fatal_fault_flags = fatal_faults;
        arm->fault_source = SO101_ARM_FAULT_SRC_SERVO_BUS;
        return 1U;
    }
    if (so101_arm_fault_is_confirmed(
            (faults & STS_SERVO_FAULT_STATUS_ERROR) != 0UL,
            &arm->status_error_start_ms,
            now_ms,
            SO101_ARM_STATUS_ERROR_CONFIRM_MS) != 0U) {
        arm->fatal_fault_flags = fatal_faults;
        arm->fault_source = SO101_ARM_FAULT_SRC_SERVO;
        return 1U;
    }

    group = so101_arm_get_servo_group(arm);
    if ((group != 0) &&
        (group->consecutive_timeout_count > SO101_ARM_FATAL_TIMEOUT_COUNT)) {
        arm->fatal_fault_flags = fatal_faults;
        arm->fault_source = SO101_ARM_FAULT_SRC_SERVO_BUS;
        return 1U;
    }

    arm->fatal_fault_flags = 0UL;
    arm->fault_source = SO101_ARM_FAULT_SRC_NONE;
    return 0U;
}

void so101_arm_clear_fault(so101_arm_t *arm)
{
    so101_arm_servo_group_t *group;

    if (arm == 0) {
        return;
    }

    arm->fault_flags = 0UL;
    arm->fatal_fault_flags = 0UL;
    arm->fault_source = SO101_ARM_FAULT_SRC_NONE;
    arm->over_temp_start_ms = 0UL;
    arm->voltage_fault_start_ms = 0UL;
    arm->bus_timeout_start_ms = 0UL;
    arm->status_error_start_ms = 0UL;

    group = so101_arm_get_servo_group(arm);
    if (group != 0) {
        group->consecutive_timeout_count = 0UL;
    }
}

static so101_arm_reach_status_t so101_arm_check_reachable(
    so101_arm_t *arm,
    const so101_arm_position_t *target,
    float joint_rad[SO101_ACTIVE_JOINT_COUNT])
{
    const float *seed_list[2];
    vec3f_t target_xyz;
    so101_arm_reach_status_t bounds_status;
    so101_arm_reach_status_t best_status = SO101_ARM_REACH_ERR_IK;
    float best_joint_rad[SO101_ACTIVE_JOINT_COUNT] = {0.0f};
    robot_ik_info_t best_info = {0};
    float best_margin = -1000.0f;

    best_info.status = ROBOT_ERR_NO_CONVERGE;
    best_info.position_error_m = 1000.0f;

    if ((arm == 0) || (target == 0) || (joint_rad == 0)) {
        return SO101_ARM_REACH_ERR_NULL;
    }

    bounds_status = so101_arm_check_workspace_bounds(target);
    if (bounds_status != SO101_ARM_REACH_OK) {
        return bounds_status;
    }

    target_xyz.x = target->x;
    target_xyz.y = target->y;
    target_xyz.z = target->z;
    seed_list[0] = arm->current_joint_rad;
    seed_list[1] = so101_arm_home_seed;

    for (uint8_t i = 0U; i < 2U; i++) {
        float candidate_joint_rad[SO101_ACTIVE_JOINT_COUNT];
        robot_ik_info_t ik_info = {0};
        robot_status_t robot_status;
        float limit_margin;
        so101_arm_reach_status_t candidate_status;
        uint8_t candidate_is_better = 0U;

        ik_info.status = ROBOT_ERR_NO_CONVERGE;
        ik_info.position_error_m = 1000.0f;
        memcpy(candidate_joint_rad, seed_list[i], sizeof(candidate_joint_rad));
        robot_status = so101_position_ik(&target_xyz, seed_list[i], &arm->ik_options,
                                         candidate_joint_rad, &ik_info);
        if ((robot_status != ROBOT_OK) ||
            (ik_info.position_error_m > SO101_ARM_REACH_IK_TOLERANCE_M)) {
            candidate_status = SO101_ARM_REACH_ERR_IK;
        } else {
            limit_margin = so101_arm_joint_limit_margin(candidate_joint_rad);
            if (limit_margin < SO101_ARM_REACH_HARD_LIMIT_MARGIN_RAD) {
                candidate_status = SO101_ARM_REACH_ERR_LIMIT_MARGIN;
            } else {
                candidate_status = SO101_ARM_REACH_OK;
            }
        }

        limit_margin = so101_arm_joint_limit_margin(candidate_joint_rad);
        if (best_status != SO101_ARM_REACH_OK) {
            candidate_is_better = (candidate_status == SO101_ARM_REACH_OK) ? 1U : 0U;
        } else if ((candidate_status == SO101_ARM_REACH_OK) &&
                   (limit_margin > best_margin)) {
            candidate_is_better = 1U;
        }

        if ((candidate_is_better != 0U) ||
            ((best_status == SO101_ARM_REACH_ERR_IK) &&
             (ik_info.position_error_m < best_info.position_error_m))) {
            best_status = candidate_status;
            memcpy(best_joint_rad, candidate_joint_rad, sizeof(best_joint_rad));
            best_info = ik_info;
            best_margin = limit_margin;
        }
    }

    if (best_status == SO101_ARM_REACH_OK) {
        memcpy(joint_rad, best_joint_rad, sizeof(best_joint_rad));
    }
    return best_status;
}
