#include "task_arm.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "dev_sts_servo.h"
#include "drv_uart.h"
#include "main.h"
#include "mdl_control_arbitration.h"
#include "mdl_so101_arm.h"
#include "mdl_so101_arm_config.h"
#include "mdl_arm_carry_config.h"
#include "mdl_lift_config.h"
#include "task_chassis.h"
#include "task_lift.h"
#include "task.h"
#include "task_telemetry.h"
#include <math.h>
#include <string.h>

#define ARM_TASK_PERIOD_MS (10U)
#define ARM_STATUS_PERIOD_MS (50UL)
#define ARM_STATUS_PHASE_MS (20UL)
#define ARM_MOTION_STATUS_PERIOD_MS (100UL)
#define ARM_TASK_DT_S (0.01f)
#define ARM_TASK_HOME_TIMEOUT_MS (10000UL)
#define ARM_TASK_ENABLE_TIMEOUT_MS SO101_ARM_ENABLE_TIMEOUT_MS
#define ARM_CONTROL_TIMEOUT_MS (10000UL)
#define ARM_BUS_ONLINE_TIMEOUT_COUNT (5UL)

typedef struct {
    uint8_t valid;
    uint8_t seq;
    uint8_t cmd;
    uint8_t source;
    float requested_x;
    float requested_y;
    float requested_z;
    float requested_gripper_rad;
    float accepted_x;
    float accepted_y;
    float accepted_z;
    float accepted_gripper_rad;
} arm_active_cmd_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd;
    uint8_t source;
    uint8_t result;
} arm_last_result_t;

typedef enum {
    ARM_GRIP_IDLE = 0,
    ARM_GRIP_CLOSING,
    ARM_GRIP_HOLDING,
    ARM_GRIP_SUCCESS,
    ARM_GRIP_EMPTY,
    ARM_GRIP_TIMEOUT,
    ARM_GRIP_FEEDBACK_ERROR,
} arm_grip_state_t;

typedef struct {
    arm_grip_state_t state;
    uint32_t start_ms;
    uint32_t last_motion_ms;
    uint32_t contact_signal_start_ms;
    uint32_t hold_start_ms;
    uint32_t last_torque_step_ms;
    uint32_t last_feedback_seq;
    float motion_reference_rad;
    float hold_rad;
    uint16_t current_baseline;
    uint16_t load_baseline;
    uint16_t hold_torque_limit;
} arm_grip_context_t;

typedef enum {
    ARM_ENABLE_CAPTURE = 0,
    ARM_ENABLE_COMMIT,
    ARM_ENABLE_VERIFY,
} arm_enable_stage_t;

typedef struct {
    arm_task_state_t state;
    arm_task_status_t status;
    uint32_t state_start_ms;
    arm_fault_source_t fault_source;
    module_control_arbitration_t arbitration;
    arm_active_cmd_t active_cmd;
    uint32_t status_next_ms;
    uint32_t motion_status_next_ms;
    uint32_t model_update_ms;
    uint8_t home_started;
    uint8_t home_pending;
    uint8_t home_required;
    uint8_t holding;
    arm_reject_reason_t home_failure_reason;
    uint8_t enable_feedback_started;
    arm_enable_stage_t enable_stage;
    uint32_t enable_feedback_seq[SO101_ARM_SERVO_COUNT];
    arm_grip_context_t grip;
} arm_task_context_t;

static sts_servo_bus_t s_servo_bus;

static const sts_servo_config_t s_servo_config[SO101_ARM_SERVO_COUNT] = {
    [SO101_JOINT_SHOULDER_PAN] = {
        .id = SO101_ARM_SERVO_1_ID,
        .position_min = SO101_ARM_SERVO_1_POSITION_MIN,
        .position_max = SO101_ARM_SERVO_1_POSITION_MAX,
        .position_zero = SO101_ARM_SERVO_1_POSITION_ZERO,
        .position_per_rad = SO101_ARM_SERVO_POSITION_PER_RAD,
        .direction = SO101_ARM_SERVO_1_DIRECTION,
        .angle_min_rad = SO101_ARM_JOINT_1_MIN_RAD,
        .angle_max_rad = SO101_ARM_JOINT_1_MAX_RAD,
        .default_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .command_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_SERVO_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
    [SO101_JOINT_SHOULDER_LIFT] = {
        .id = SO101_ARM_SERVO_2_ID,
        .position_min = SO101_ARM_SERVO_2_POSITION_MIN,
        .position_max = SO101_ARM_SERVO_2_POSITION_MAX,
        .position_zero = SO101_ARM_SERVO_2_POSITION_ZERO,
        .position_per_rad = SO101_ARM_SERVO_POSITION_PER_RAD,
        .direction = SO101_ARM_SERVO_2_DIRECTION,
        .angle_min_rad = SO101_ARM_JOINT_2_MIN_RAD,
        .angle_max_rad = SO101_ARM_JOINT_2_MAX_RAD,
        .default_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .command_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_SERVO_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
    [SO101_JOINT_ELBOW_FLEX] = {
        .id = SO101_ARM_SERVO_3_ID,
        .position_min = SO101_ARM_SERVO_3_POSITION_MIN,
        .position_max = SO101_ARM_SERVO_3_POSITION_MAX,
        .position_zero = SO101_ARM_SERVO_3_POSITION_ZERO,
        .position_per_rad = SO101_ARM_SERVO_POSITION_PER_RAD,
        .direction = SO101_ARM_SERVO_3_DIRECTION,
        .angle_min_rad = SO101_ARM_JOINT_3_MIN_RAD,
        .angle_max_rad = SO101_ARM_JOINT_3_MAX_RAD,
        .default_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .command_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_SERVO_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
    [SO101_JOINT_WRIST_FLEX] = {
        .id = SO101_ARM_SERVO_4_ID,
        .position_min = SO101_ARM_SERVO_4_POSITION_MIN,
        .position_max = SO101_ARM_SERVO_4_POSITION_MAX,
        .position_zero = SO101_ARM_SERVO_4_POSITION_ZERO,
        .position_per_rad = SO101_ARM_SERVO_POSITION_PER_RAD,
        .direction = SO101_ARM_SERVO_4_DIRECTION,
        .angle_min_rad = SO101_ARM_JOINT_4_MIN_RAD,
        .angle_max_rad = SO101_ARM_JOINT_4_MAX_RAD,
        .default_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .command_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_SERVO_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
    [SO101_JOINT_WRIST_ROLL] = {
        .id = SO101_ARM_SERVO_5_ID,
        .position_min = SO101_ARM_SERVO_5_POSITION_MIN,
        .position_max = SO101_ARM_SERVO_5_POSITION_MAX,
        .position_zero = SO101_ARM_SERVO_5_POSITION_ZERO,
        .position_per_rad = SO101_ARM_SERVO_POSITION_PER_RAD,
        .direction = SO101_ARM_SERVO_5_DIRECTION,
        .angle_min_rad = SO101_ARM_JOINT_5_MIN_RAD,
        .angle_max_rad = SO101_ARM_JOINT_5_MAX_RAD,
        .default_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .command_speed = SO101_ARM_SERVO_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_SERVO_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
    [SO101_ARM_GRIPPER_INDEX] = {
        .id = SO101_ARM_GRIPPER_SERVO_ID,
        .position_min = SO101_ARM_GRIPPER_POSITION_MIN,
        .position_max = SO101_ARM_GRIPPER_POSITION_MAX,
        .position_zero = STS_SERVO_POSITION_ZERO_DEFAULT,
        .position_per_rad = STS_SERVO_POSITION_PER_RAD_DEFAULT,
        .direction = SO101_ARM_GRIPPER_DIRECTION,
        .angle_min_rad = SO101_ARM_GRIPPER_MIN_RAD,
        .angle_max_rad = SO101_ARM_GRIPPER_MAX_RAD,
        .default_speed = SO101_ARM_GRIPPER_DEFAULT_SPEED,
        .command_speed = SO101_ARM_GRIPPER_DEFAULT_SPEED,
        .default_torque_limit = SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT,
        .default_acc = SO101_ARM_GRIPPER_DEFAULT_ACC,
        .timeout_ms = SO101_ARM_SERVO_TIMEOUT_MS,
        .command_time = 0U,
        .protection_enabled = 0U,
        .max_temperature = SO101_ARM_SERVO_DEFAULT_MAX_TEMPERATURE,
        .min_voltage = STS_SERVO_MIN_VOLTAGE_DEFAULT,
        .max_voltage = SO101_ARM_SERVO_DEFAULT_MAX_VOLTAGE,
        .max_load = 0U,
        .max_current = 0U,
        .max_position_error = SO101_ARM_SERVO_DEFAULT_POSITION_ERROR,
    },
};

static sts_servo_t s_servo[SO101_ARM_SERVO_COUNT];

static so101_arm_servo_group_t s_servo_group = {
    .bus = &s_servo_bus,
    .servos = s_servo,
    .servo_count = SO101_ARM_SERVO_COUNT,
    .uart = &uart1_driver,
    .timeout_ms = SO101_ARM_BUS_TIMEOUT_MS,
};

static so101_arm_t s_arm;
static arm_task_context_t s_arm_task = {
    .state = ARM_TASK_INIT,
    .home_required = 1U,
    .status = ARM_TASK_BUSY,
    .fault_source = ARM_FAULT_SRC_NONE,
};
static arm_runtime_state_t s_arm_runtime_state;
static uint8_t s_platform_ready;
static arm_last_result_t s_arm_last_result;

typedef struct {
    const arm_demo_route_t *route;
    uint8_t active;
    uint8_t step_cmd;
    uint8_t step_releases_object;
    uint32_t gripper_seq;
    uint32_t step_start_ms;
    uint32_t step_timeout_ms;
    uint32_t status_next_ms;
    float target_xyz[3];
    float expected_lift_z;
    ctrl_arm_demo_status_payload_t report;
} arm_demo_context_t;

static arm_demo_context_t s_arm_demo;
/* Static scratch avoids placing a complete model plus IK scratch on the RTOS stack. */
static so101_arm_t s_arm_demo_preview;

void arm_task_set_reset_flags(uint32_t flags)
{
    /* J-Link uses SYSRESETREQ after download. Abnormal flags take priority. */
    const uint32_t auto_home = RCC_CSR_BORRSTF | RCC_CSR_PINRSTF | RCC_CSR_SFTRSTF;
    const uint32_t abnormal = RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF |
                              RCC_CSR_LPWRRSTF | RCC_CSR_OBLRSTF;
    s_arm_task.home_pending = ((flags & abnormal) == 0U) && ((flags & auto_home) != 0U);
}

uint8_t arm_task_platform_locked(void)
{
    uint8_t locked;
    uint32_t tick_ms;

    taskENTER_CRITICAL();
    locked = !s_platform_ready || s_arm_demo.active || s_arm_task.home_required ||
             (s_arm_task.status != ARM_TASK_OK);
    tick_ms = s_arm_runtime_state.tick_ms;
    taskEXIT_CRITICAL();
    return locked || ((uint32_t)(sts_servo_platform_get_tick_ms() - tick_ms) > ARM_DEMO_STATE_MAX_AGE_MS);
}

static const arm_demo_route_t *task_arm_demo_route(uint8_t cmd)
{
    for (size_t i = 0U; i < sizeof(s_arm_routes) / sizeof(s_arm_routes[0]); i++) {
        if (s_arm_routes[i].cmd == cmd) {
            return &s_arm_routes[i];
        }
    }
    return NULL;
}

static void task_arm_demo_send_status(uint32_t now, uint8_t reliable)
{
    if ((!reliable && !s_arm_demo.active) || (s_arm_demo.report.request_cmd == 0U)) {
        return;
    }
    if ((reliable == 0U) && ((int32_t)(now - s_arm_demo.status_next_ms) < 0)) {
        return;
    }
    s_arm_demo.status_next_ms = now + ARM_DEMO_STATUS_PERIOD_MS;
    s_arm_demo.report.tick_ms = now;
    if (reliable != 0U) {
        (void)telemetry_submit_result(CTRL_TARGET_ARM, CTRL_ARM_RPT_DEMO,
                                      (const uint8_t *)&s_arm_demo.report, sizeof(s_arm_demo.report));
    } else {
        (void)telemetry_submit_status(CTRL_TARGET_ARM, CTRL_ARM_RPT_DEMO,
                                      (const uint8_t *)&s_arm_demo.report, sizeof(s_arm_demo.report));
    }
}

static float task_arm_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static sts_servo_t *task_arm_gripper_servo(void)
{
    return &s_servo[SO101_ARM_GRIPPER_INDEX];
}

static void task_arm_set_gripper_normal_profile(void)
{
    sts_servo_set_motion_profile(task_arm_gripper_servo(),
                                 SO101_ARM_GRIPPER_DEFAULT_SPEED,
                                 SO101_ARM_GRIPPER_DEFAULT_ACC,
                                 SO101_ARM_SERVO_DEFAULT_TORQUE_LIMIT);
}

static void task_arm_set_gripper_search_profile(uint16_t torque_limit)
{
    sts_servo_set_motion_profile(task_arm_gripper_servo(),
                                 SO101_ARM_GRIPPER_CLOSE_SPEED,
                                 SO101_ARM_GRIPPER_CLOSE_ACC,
                                 torque_limit);
}

static void task_arm_reset_grip(void)
{
    memset(&s_arm_task.grip, 0, sizeof(s_arm_task.grip));
    s_arm_task.grip.state = ARM_GRIP_IDLE;
}

static void task_arm_cancel_grip(void)
{
    task_arm_reset_grip();
    task_arm_set_gripper_normal_profile();
}

static void task_arm_abort_grip_motion(void)
{
    if ((s_arm_task.grip.state == ARM_GRIP_CLOSING) ||
        (s_arm_task.grip.state == ARM_GRIP_HOLDING)) {
        (void)so101_arm_set_gripper_target(
            &s_arm, so101_arm_get_gripper_angle(&s_arm));
        task_arm_cancel_grip();
    }
}

static void task_arm_restore_grip_after_hold(void)
{
    if (s_arm_task.grip.state == ARM_GRIP_SUCCESS) {
        task_arm_set_gripper_search_profile(
            SO101_ARM_GRIPPER_HOLD_TORQUE_LIMIT);
        (void)so101_arm_set_gripper_target(&s_arm, s_arm_task.grip.hold_rad);
    } else {
        task_arm_cancel_grip();
    }
}

static uint8_t task_arm_grip_signal_is_above(const arm_grip_context_t *grip,
                                             const sts_servo_t *servo,
                                             uint16_t current_delta,
                                             uint16_t load_delta)
{
    uint32_t current_threshold;
    uint32_t load_threshold;

    if ((grip == 0) || (servo == 0)) {
        return 0U;
    }

    current_threshold = (uint32_t)grip->current_baseline + current_delta;
    load_threshold = (uint32_t)grip->load_baseline + load_delta;

    return (((uint32_t)servo->current_current >= current_threshold) ||
            ((uint32_t)sts_servo_get_load_magnitude(servo) >= load_threshold))
               ? 1U
               : 0U;
}

static uint8_t task_arm_grip_signal_is_high(const arm_grip_context_t *grip,
                                            const sts_servo_t *servo)
{
    return task_arm_grip_signal_is_above(
        grip, servo, SO101_ARM_GRIPPER_CONTACT_CURRENT_DELTA,
        SO101_ARM_GRIPPER_CONTACT_LOAD_DELTA);
}

static uint8_t task_arm_grip_feedback_is_fresh(const sts_servo_t *servo,
                                               uint32_t now)
{
    if ((servo == 0) || (servo->is_online == 0U) ||
        (servo->last_feedback_ms == 0UL)) {
        return 0U;
    }

    return ((uint32_t)(now - servo->last_feedback_ms) <=
            SO101_ARM_GRIPPER_FEEDBACK_TIMEOUT_MS)
               ? 1U
               : 0U;
}

static so101_arm_status_t task_arm_start_grip(uint32_t now)
{
    arm_grip_context_t *grip = &s_arm_task.grip;
    sts_servo_t *servo = task_arm_gripper_servo();
    so101_arm_status_t status;

    task_arm_reset_grip();
    grip->state = ARM_GRIP_CLOSING;
    grip->start_ms = now;
    grip->last_motion_ms = now;
    grip->last_feedback_seq = servo->feedback_seq;
    grip->motion_reference_rad = servo->current_angle_rad;
    grip->current_baseline = servo->current_current;
    grip->load_baseline = sts_servo_get_load_magnitude(servo);
    grip->hold_torque_limit = SO101_ARM_GRIPPER_SEARCH_TORQUE_LIMIT;

    task_arm_set_gripper_search_profile(SO101_ARM_GRIPPER_SEARCH_TORQUE_LIMIT);
    status = so101_arm_set_gripper_target(&s_arm, SO101_ARM_GRIPPER_CLOSE_RAD);
    if (status != SO101_ARM_OK) {
        task_arm_cancel_grip();
    }
    return status;
}

static void task_arm_begin_grip_hold(uint32_t now)
{
    arm_grip_context_t *grip = &s_arm_task.grip;

    grip->state = ARM_GRIP_HOLDING;
    grip->start_ms = now;
    grip->hold_rad = so101_arm_get_gripper_angle(&s_arm);
    grip->motion_reference_rad = grip->hold_rad;
    grip->last_motion_ms = now;
    grip->hold_start_ms = 0UL;
    grip->last_torque_step_ms = now;
    grip->hold_torque_limit = SO101_ARM_GRIPPER_SEARCH_TORQUE_LIMIT;
    task_arm_set_gripper_search_profile(grip->hold_torque_limit);
    (void)so101_arm_set_gripper_target(&s_arm, grip->hold_rad);
}

static void task_arm_ramp_grip_torque(uint32_t now)
{
    arm_grip_context_t *grip = &s_arm_task.grip;
    uint32_t next_torque;

    if ((grip->hold_torque_limit >= SO101_ARM_GRIPPER_HOLD_TORQUE_LIMIT) ||
        ((uint32_t)(now - grip->last_torque_step_ms) <
         SO101_ARM_GRIPPER_HOLD_TORQUE_STEP_MS)) {
        return;
    }

    next_torque = (uint32_t)grip->hold_torque_limit +
                  SO101_ARM_GRIPPER_HOLD_TORQUE_STEP;
    if (next_torque > SO101_ARM_GRIPPER_HOLD_TORQUE_LIMIT) {
        next_torque = SO101_ARM_GRIPPER_HOLD_TORQUE_LIMIT;
    }

    grip->hold_torque_limit = (uint16_t)next_torque;
    grip->last_torque_step_ms = now;
    task_arm_set_gripper_search_profile(grip->hold_torque_limit);
    if (grip->hold_torque_limit >= SO101_ARM_GRIPPER_HOLD_TORQUE_LIMIT) {
        grip->hold_start_ms = now;
    }
}

static void task_arm_update_grip(uint32_t now)
{
    arm_grip_context_t *grip = &s_arm_task.grip;
    sts_servo_t *servo = task_arm_gripper_servo();
    float gripper_rad;

    if ((grip->state != ARM_GRIP_CLOSING) &&
        (grip->state != ARM_GRIP_HOLDING)) {
        return;
    }

    if (task_arm_grip_feedback_is_fresh(servo, now) == 0U) {
        if ((uint32_t)(now - grip->start_ms) >
            SO101_ARM_GRIPPER_FEEDBACK_TIMEOUT_MS) {
            grip->state = ARM_GRIP_FEEDBACK_ERROR;
        }
        return;
    }
    if ((uint32_t)(now - grip->start_ms) > SO101_ARM_GRIPPER_TIMEOUT_MS) {
        grip->state = ARM_GRIP_TIMEOUT;
        return;
    }
    if (servo->feedback_seq == grip->last_feedback_seq) {
        if (grip->state == ARM_GRIP_HOLDING) {
            task_arm_ramp_grip_torque(now);
        }
        return;
    }

    grip->last_feedback_seq = servo->feedback_seq;
    gripper_rad = servo->current_angle_rad;

    if (grip->state == ARM_GRIP_CLOSING) {
        if (task_arm_absf(gripper_rad - SO101_ARM_GRIPPER_CLOSE_RAD) <=
            SO101_ARM_GRIPPER_CLOSE_EPS_RAD) {
            if ((uint32_t)(now - grip->start_ms) >=
                SO101_ARM_GRIPPER_CONTACT_BLANKING_MS) {
                grip->state = ARM_GRIP_EMPTY;
                s_arm_task.holding = CTRL_ARM_HOLDING_EMPTY;
            }
            return;
        }

        if (task_arm_absf(gripper_rad - grip->motion_reference_rad) >
            SO101_ARM_GRIPPER_CONTACT_MOTION_RAD) {
            grip->motion_reference_rad = gripper_rad;
            grip->last_motion_ms = now;
        }

        if (((uint32_t)(now - grip->start_ms) >=
             SO101_ARM_GRIPPER_CONTACT_BLANKING_MS) &&
            (task_arm_grip_signal_is_high(grip, servo) != 0U)) {
            if (grip->contact_signal_start_ms == 0UL) {
                grip->contact_signal_start_ms = now;
            }
        } else {
            grip->contact_signal_start_ms = 0UL;
        }

        if (((uint32_t)(now - grip->start_ms) >=
             SO101_ARM_GRIPPER_CONTACT_BLANKING_MS) &&
            ((uint32_t)(now - grip->last_motion_ms) >=
             SO101_ARM_GRIPPER_CONTACT_CONFIRM_MS) &&
            (grip->contact_signal_start_ms != 0UL) &&
            ((uint32_t)(now - grip->contact_signal_start_ms) >=
             SO101_ARM_GRIPPER_CONTACT_CONFIRM_MS) &&
            (sts_servo_get_speed_magnitude(servo) <=
             SO101_ARM_GRIPPER_CONTACT_SPEED_MAX)) {
            task_arm_begin_grip_hold(now);
        }
        return;
    }

    task_arm_ramp_grip_torque(now);
    /* Position-mode current/load may fall after contact is locked even while the
     * object remains held. Contact is latched in CLOSING; HOLDING confirms
     * restored torque and position stability instead of requiring static load.
     */
    if (task_arm_absf(gripper_rad - grip->motion_reference_rad) >
        SO101_ARM_GRIPPER_CONTACT_MOTION_RAD) {
        grip->motion_reference_rad = gripper_rad;
        grip->last_motion_ms = now;
    }
    if (task_arm_absf(gripper_rad - SO101_ARM_GRIPPER_CLOSE_RAD) <=
        SO101_ARM_GRIPPER_CLOSE_EPS_RAD) {
        grip->state = ARM_GRIP_EMPTY;
        s_arm_task.holding = CTRL_ARM_HOLDING_EMPTY;
    } else if ((grip->hold_start_ms != 0UL) &&
               ((uint32_t)(now - grip->hold_start_ms) >=
                SO101_ARM_GRIPPER_HOLD_CONFIRM_MS) &&
               ((uint32_t)(now - grip->last_motion_ms) >=
                SO101_ARM_GRIPPER_HOLD_CONFIRM_MS)) {
        grip->state = ARM_GRIP_SUCCESS;
        s_arm_task.holding = CTRL_ARM_HOLDING_CONFIRMED;
    }
}

static uint8_t task_arm_grip_has_failed(void)
{
    arm_grip_state_t state = s_arm_task.grip.state;

    return ((state == ARM_GRIP_EMPTY) || (state == ARM_GRIP_TIMEOUT) ||
            (state == ARM_GRIP_FEEDBACK_ERROR))
               ? 1U
               : 0U;
}

static arm_reject_reason_t task_arm_grip_failure_reason(void)
{
    switch (s_arm_task.grip.state) {
    case ARM_GRIP_EMPTY:
        return ARM_REJECT_GRIP_EMPTY;
    case ARM_GRIP_TIMEOUT:
        return ARM_REJECT_GRIP_TIMEOUT;
    case ARM_GRIP_FEEDBACK_ERROR:
        return ARM_REJECT_GRIP_FEEDBACK;
    default:
        return ARM_REJECT_NONE;
    }
}

static uint8_t task_arm_can_accept_motion_command(void)
{
    return ((s_arm_task.state == ARM_TASK_IDLE) ||
            (s_arm_task.state == ARM_TASK_EXECUTE) ||
            (s_arm_task.state == ARM_TASK_WAIT_TARGET) ||
            (s_arm_task.state == ARM_TASK_REACHED))
               ? 1U
               : 0U;
}

void arm_task_get_runtime_state(arm_runtime_state_t *state)
{
    if (state == 0) {
        return;
    }

    taskENTER_CRITICAL();
    *state = s_arm_runtime_state;
    taskEXIT_CRITICAL();
}

uint32_t sts_servo_platform_get_tick_ms(void)
{
    uint32_t tick_freq = osKernelGetTickFreq();

    if (tick_freq == 0U) {
        return 0U;
    }

    return (uint32_t)(((uint64_t)osKernelGetTickCount() * 1000ULL) / tick_freq);
}

static void task_arm_change_state(arm_task_state_t state, uint32_t now)
{
    s_arm_task.state = state;
    s_arm_task.state_start_ms = now;
}

static void task_arm_bind_joint(so101_arm_joint_t *joint,
                                sts_servo_t *servo)
{
    if ((joint == 0) || (servo == 0)) {
        return;
    }

    joint->ctx = servo;
    joint->set_angle_rad = sts_servo_set_angle_rad;
    joint->get_angle_rad = sts_servo_get_angle_rad;
    joint->enable_torque = sts_servo_enable_torque;
    joint->get_faults = sts_servo_get_faults;
}

static void task_arm_hardware_init(void)
{
    memset(&s_arm, 0, sizeof(s_arm));

    for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
        sts_servo_configure(&s_servo[i], &s_servo_config[i]);
    }
    for (uint8_t i = 0U; i < SO101_ACTIVE_JOINT_COUNT; i++) {
        task_arm_bind_joint(&s_arm.joint[i], &s_servo[i]);
    }

    s_arm.joint_group.ctx = &s_servo_group;
    s_arm.joint_group.init = so101_arm_servo_group_init;
    s_arm.joint_group.update = so101_arm_servo_group_update;
    s_arm.joint_group.enable_torque = so101_arm_servo_group_enable_torque;

    s_arm.gripper.ctx = &s_servo[SO101_ARM_GRIPPER_INDEX];
    s_arm.gripper.set_angle_rad = sts_servo_set_angle_rad;
    s_arm.gripper.get_angle_rad = sts_servo_get_angle_rad;
    s_arm.gripper.enable_torque = sts_servo_enable_torque;
    s_arm.gripper.get_faults = sts_servo_get_faults;

    so101_arm_init(&s_arm);
}

static void task_arm_enter_fault(arm_task_status_t status)
{
    if (s_arm_task.fault_source == ARM_FAULT_SRC_NONE) {
        s_arm_task.fault_source = (status == ARM_TASK_ERR_TIMEOUT) ? ARM_FAULT_SRC_TIMEOUT : ARM_FAULT_SRC_TASK;
    }
    s_arm_task.status = status;
    s_arm_task.state = ARM_TASK_FAULT;
    s_arm_task.home_required = 1U;
    s_arm_task.holding = CTRL_ARM_HOLDING_UNKNOWN;
    s_arm_task.home_pending = 0U;
    s_arm_task.home_started = 0U;
    so101_arm_enable_torque(&s_arm, 0U);
    control_arbitration_release(&s_arm_task.arbitration);
}

static uint8_t task_arm_fault_detected(so101_arm_status_t mdl_status,
                                       uint32_t now)
{
    if (so101_arm_has_fatal_fault(&s_arm, now) != 0U) {
        s_arm_task.fault_source =
            (s_arm.fault_source == SO101_ARM_FAULT_SRC_SERVO_BUS)
                ? ARM_FAULT_SRC_SERVO_BUS
                : ARM_FAULT_SRC_SERVO;
        return 1U;
    }

    if (mdl_status == SO101_ARM_ERR_FAULT) {
        if (s_arm_task.fault_source == ARM_FAULT_SRC_NONE) {
            s_arm_task.fault_source = ARM_FAULT_SRC_MDL;
        }
        return 1U;
    }

    return 0U;
}

static so101_arm_status_t task_arm_feedback_status(uint32_t now, uint8_t allow_timeout)
{
    for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
        const sts_servo_t *servo = &s_servo[i];

        if ((servo->feedback_dirty == 0U) || (servo->is_online == 0U) ||
            ((servo->last_status != STS_SERVO_OK) &&
             (!allow_timeout || (servo->last_status != STS_SERVO_ERR_TIMEOUT))) ||
            ((uint32_t)(now - servo->last_feedback_ms) > SO101_ARM_MOTION_FEEDBACK_MAX_AGE_MS)) {
            return SO101_ARM_ERR_FEEDBACK;
        }
        /* Soft-limit overrun is recoverable. Invalid encoder data is not. */
        if ((!isfinite(servo->current_angle_rad)) ||
            (servo->current_position < STS_SERVO_POSITION_MIN_DEFAULT) ||
            (servo->current_position > STS_SERVO_POSITION_MAX_DEFAULT)) {
            return SO101_ARM_ERR_PARAM;
        }
        if (servo->protection_active != 0U) {
            return SO101_ARM_ERR_FAULT;
        }
    }
    return SO101_ARM_OK;
}

static void task_arm_enable_from_feedback(void)
{
    so101_arm_status_t status;
    uint32_t now;

    if (s_arm_task.enable_feedback_started == 0U) {
        so101_arm_clear_feedback(&s_arm);
        s_arm_task.enable_feedback_started = 1U;
        s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
    }

    so101_arm_servo_group_update(&s_servo_group);
    now = sts_servo_platform_get_tick_ms();
    status = task_arm_feedback_status(now, 0U);
    if (status == SO101_ARM_ERR_FAULT) {
        s_arm_task.fault_source = ARM_FAULT_SRC_SERVO;
        task_arm_enter_fault(ARM_TASK_ERR_FAULT);
        return;
    }
    if (status == SO101_ARM_ERR_PARAM) {
        s_arm_task.home_failure_reason = ARM_REJECT_PARAM;
        s_arm_task.fault_source = ARM_FAULT_SRC_MDL;
        task_arm_enter_fault(ARM_TASK_ERR_PARAM);
        return;
    }
    if ((uint32_t)(now - s_arm_task.state_start_ms) > ARM_TASK_ENABLE_TIMEOUT_MS) {
        s_arm_task.home_failure_reason = ARM_REJECT_FEEDBACK_STALE;
        s_arm_task.fault_source = ARM_FAULT_SRC_SERVO_BUS;
        task_arm_enter_fault(ARM_TASK_ERR_TIMEOUT);
        return;
    }
    if (status != SO101_ARM_OK) {
        return;
    }

    if (s_arm_task.enable_stage == ARM_ENABLE_CAPTURE) {
        task_arm_set_gripper_normal_profile();
        if (so101_arm_hold_position(&s_arm) != SO101_ARM_OK) {
            s_arm_task.home_failure_reason = ARM_REJECT_FEEDBACK_STALE;
            s_arm_task.fault_source = ARM_FAULT_SRC_SERVO_BUS;
            task_arm_enter_fault(ARM_TASK_ERR_BUS);
            return;
        }
        /* After MCU reset the physical goal registers are unknown, even when
         * a measured position equals the driver's reset target (2048).
         */
        for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
            s_servo[i].target_dirty = 1U;
        }
        s_arm_task.enable_stage = ARM_ENABLE_COMMIT;
        return;
    }
    if (s_arm_task.enable_stage == ARM_ENABLE_COMMIT) {
        if (so101_arm_target_is_committed(&s_arm) == 0U) {
            return;
        }
        for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
            s_arm_task.enable_feedback_seq[i] = s_servo[i].feedback_seq;
        }
        s_arm_task.enable_stage = ARM_ENABLE_VERIFY;
        return;
    }

    /* target_dirty clears when writes are queued, before they reach the wire.
     * Require a new complete feedback round after that queue barrier.
     */
    for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
        if (s_servo[i].feedback_seq == s_arm_task.enable_feedback_seq[i]) {
            return;
        }
        if (task_arm_absf(s_servo[i].current_angle_rad - s_servo[i].target_angle_rad) >
            SO101_ARM_REACHED_ANGLE_EPS_RAD) {
            s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
            return;
        }
    }

    so101_arm_enable_torque(&s_arm, 1U);
    for (uint8_t i = 0U; i < SO101_ARM_SERVO_COUNT; i++) {
        if (s_servo[i].torque_enabled == 0U) {
            s_arm_task.fault_source = ARM_FAULT_SRC_SERVO_BUS;
            task_arm_enter_fault(ARM_TASK_ERR_BUS);
            return;
        }
    }
    s_servo_group.consecutive_timeout_count = 0UL;
    s_arm.bus_timeout_start_ms = 0UL;
    s_arm_task.enable_feedback_started = 0U;
    s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
    s_arm_task.model_update_ms = now;
    if (s_arm_task.home_pending != 0U) {
        s_arm_task.home_pending = 0U;
        s_arm_task.home_started = 0U;
        s_arm_task.status = ARM_TASK_BUSY;
        task_arm_change_state(ARM_TASK_HOME, now);
    } else {
        /* Fault recovery keeps the measured hold target. */
        s_arm_task.status = ARM_TASK_OK;
        task_arm_change_state(ARM_TASK_IDLE, now);
    }
}

static uint8_t task_arm_home_reached(uint32_t now)
{
    if (task_arm_feedback_status(now, 0U) != SO101_ARM_OK) {
        return 0U;
    }
    if (so101_arm_command_is_reached(&s_arm) == 0U) {
        return 0U;
    }
    return so101_arm_is_target_reached(&s_arm);
}

static uint8_t task_arm_active_reached(void)
{
    if (s_arm_demo.active != 0U) {
        return 0U;
    }
    if (s_arm_task.active_cmd.valid == 0U) {
        return 0U;
    }
    if ((s_arm_task.state == ARM_TASK_INIT) ||
        (s_arm_task.state == ARM_TASK_ENABLE_TORQUE) ||
        (s_arm_task.state == ARM_TASK_FAULT) ||
        (s_arm_task.state == ARM_TASK_TORQUE_DISABLED)) {
        return 0U;
    }
    if (s_arm_task.active_cmd.cmd == ARM_CMD_HOME) {
        if ((s_arm_task.state == ARM_TASK_HOME) && (s_arm_task.home_started == 0U)) {
            return 0U;
        }
        return task_arm_home_reached(sts_servo_platform_get_tick_ms());
    }
    if (s_arm_task.active_cmd.cmd == ARM_CMD_GRIP) {
        return (s_arm_task.grip.state == ARM_GRIP_SUCCESS) ? 1U : 0U;
    }
    return so101_arm_is_target_reached(&s_arm);
}

static uint8_t task_arm_runtime_reached(void)
{
    if ((s_arm_task.state == ARM_TASK_REACHED) &&
        (s_arm_task.status == ARM_TASK_OK)) {
        return 1U;
    }
    if (s_arm_task.active_cmd.valid != 0U) {
        return task_arm_active_reached();
    }
    return so101_arm_is_reached(&s_arm);
}

static arm_diag_code_t task_arm_result_diag(arm_result_t result,
                                            arm_reject_reason_t reject_reason,
                                            arm_fault_source_t fault_source)
{
    if (fault_source == ARM_FAULT_SRC_SERVO) {
        return ARM_DIAG_SERVO_FAULT;
    }
    if (fault_source == ARM_FAULT_SRC_SERVO_BUS) {
        return ARM_DIAG_SERVO_BUS_TIMEOUT;
    }
    if (fault_source == ARM_FAULT_SRC_TIMEOUT) {
        return ARM_DIAG_TASK_TIMEOUT;
    }
    if (reject_reason == ARM_REJECT_GRIP_EMPTY) {
        return ARM_DIAG_GRIP_EMPTY;
    }
    if (reject_reason == ARM_REJECT_GRIP_TIMEOUT) {
        return ARM_DIAG_GRIP_TIMEOUT;
    }
    if (reject_reason == ARM_REJECT_GRIP_FEEDBACK) {
        return ARM_DIAG_GRIP_FEEDBACK;
    }
    if (reject_reason == ARM_REJECT_IK_UNREACHABLE) {
        return ARM_DIAG_IK_UNREACHABLE;
    }
    if ((reject_reason == ARM_REJECT_PARAM) ||
        (reject_reason == ARM_REJECT_TARGET_OUT_OF_RANGE)) {
        return ARM_DIAG_PARAM_ERROR;
    }
    if ((result == ARM_RESULT_REJECTED) ||
        (reject_reason == ARM_REJECT_BUSY) ||
        (reject_reason == ARM_REJECT_OWNER)) {
        return ARM_DIAG_BUSY;
    }
    return ARM_DIAG_OK;
}

static void task_arm_send_result(const arm_active_cmd_t *cmd,
                                 arm_result_t result,
                                 arm_reject_reason_t reject_reason,
                                 arm_fault_source_t fault_source,
                                 uint32_t now)
{
    ctrl_arm_result_payload_t payload = {0};

    if (cmd == 0) {
        return;
    }

    payload.tick_ms = now;
    payload.request_seq = cmd->seq;
    payload.request_cmd = cmd->cmd;
    payload.request_source = cmd->source;
    payload.result = (uint8_t)result;
    payload.reject_reason = (uint8_t)reject_reason;
    payload.fault_source = (uint8_t)fault_source;
    payload.state_after = (uint8_t)s_arm_task.state;
    payload.diag_code = (uint8_t)task_arm_result_diag(result, reject_reason,
                                                      fault_source);
    payload.requested_x = cmd->requested_x;
    payload.requested_y = cmd->requested_y;
    payload.requested_z = cmd->requested_z;
    payload.requested_gripper_rad = cmd->requested_gripper_rad;
    payload.accepted_x = cmd->accepted_x;
    payload.accepted_y = cmd->accepted_y;
    payload.accepted_z = cmd->accepted_z;
    payload.accepted_gripper_rad = cmd->accepted_gripper_rad;
    payload.current_x = s_arm.current_position.x;
    payload.current_y = s_arm.current_position.y;
    payload.current_z = s_arm.current_position.z;
    payload.current_gripper_rad = so101_arm_get_gripper_angle(&s_arm);

    s_arm_last_result.seq = cmd->seq;
    s_arm_last_result.cmd = cmd->cmd;
    s_arm_last_result.source = cmd->source;
    s_arm_last_result.result = (uint8_t)result;

    (void)telemetry_submit_result(CTRL_TARGET_ARM, CTRL_ARM_RPT_RESULT,
                                  (const uint8_t *)&payload, (uint8_t)sizeof(payload));
}

static void task_arm_send_msg_result(const arm_cmd_msg_t *msg,
                                     arm_result_t result,
                                     arm_reject_reason_t reject_reason,
                                     arm_fault_source_t fault_source,
                                     uint32_t now)
{
    arm_active_cmd_t cmd = {0};

    if (msg == 0) {
        return;
    }

    cmd.seq = msg->seq;
    cmd.cmd = msg->type;
    cmd.source = msg->source;
    if ((msg->type == ARM_CMD_MOVE_XYZ) || (msg->type == ARM_CMD_MOVE_POSE) ||
        (msg->type == ARM_CMD_MOVE_LINEAR) || (task_arm_demo_route(msg->type) != NULL)) {
        cmd.requested_x = msg->target.pose.x;
        cmd.requested_y = msg->target.pose.y;
        cmd.requested_z = msg->target.pose.z;
    }
    if (msg->type == ARM_CMD_GRIPPER) {
        cmd.requested_gripper_rad = msg->parameter.gripper_rad;
    }
    cmd.accepted_x = s_arm.target_position.x;
    cmd.accepted_y = s_arm.target_position.y;
    cmd.accepted_z = s_arm.target_position.z;
    cmd.accepted_gripper_rad = so101_arm_get_gripper_target(&s_arm);

    task_arm_send_result(&cmd, result, reject_reason, fault_source, now);
}

static void task_arm_clear_active_cmd(void)
{
    memset(&s_arm_task.active_cmd, 0, sizeof(s_arm_task.active_cmd));
}

static void task_arm_set_active_cmd(const arm_cmd_msg_t *msg,
                                    float accepted_x,
                                    float accepted_y,
                                    float accepted_z,
                                    float accepted_gripper_rad)
{
    if (msg == 0) {
        return;
    }

    s_arm_task.active_cmd.valid = 1U;
    s_arm_task.active_cmd.seq = msg->seq;
    s_arm_task.active_cmd.cmd = msg->type;
    s_arm_task.active_cmd.source = msg->source;
    if ((msg->type == ARM_CMD_MOVE_XYZ) || (msg->type == ARM_CMD_MOVE_POSE) ||
        (msg->type == ARM_CMD_MOVE_LINEAR) || (task_arm_demo_route(msg->type) != NULL)) {
        s_arm_task.active_cmd.requested_x = msg->target.pose.x;
        s_arm_task.active_cmd.requested_y = msg->target.pose.y;
        s_arm_task.active_cmd.requested_z = msg->target.pose.z;
    }
    if (msg->type == ARM_CMD_GRIPPER) {
        s_arm_task.active_cmd.requested_gripper_rad = msg->parameter.gripper_rad;
    }
    s_arm_task.active_cmd.accepted_x = accepted_x;
    s_arm_task.active_cmd.accepted_y = accepted_y;
    s_arm_task.active_cmd.accepted_z = accepted_z;
    s_arm_task.active_cmd.accepted_gripper_rad = accepted_gripper_rad;
}

static void task_arm_send_active_result(arm_result_t result,
                                        arm_reject_reason_t reject_reason,
                                        arm_fault_source_t fault_source,
                                        uint32_t now)
{
    if (s_arm_task.active_cmd.valid == 0U) {
        return;
    }

    if ((s_arm_demo.active != 0U) && (result != ARM_RESULT_ACCEPTED)) {
        s_arm_demo.report.state = (result == ARM_RESULT_COMPLETED) ? CTRL_ARM_DEMO_COMPLETED : ((result == ARM_RESULT_ABORTED) || (result == ARM_RESULT_SUPERSEDED)) ? CTRL_ARM_DEMO_ABORTED
                                                                                                                                                                     : CTRL_ARM_DEMO_FAILED;
        s_arm_demo.report.reason = (uint8_t)reject_reason;
        if (s_arm_task.state == ARM_TASK_FAULT) {
            s_arm_demo.report.holding = CTRL_ARM_HOLDING_UNKNOWN;
        }
        s_arm_demo.active = 0U;
        /* FIFO terminal detail precedes RESULT, so the host can attach holding/step. */
        task_arm_demo_send_status(now, 1U);
    }

    task_arm_send_result(&s_arm_task.active_cmd,
                         result,
                         reject_reason,
                         fault_source,
                         now);

    if (result != ARM_RESULT_ACCEPTED) {
        task_arm_clear_active_cmd();
    }
}

static void task_arm_hold(arm_task_state_t state, uint32_t now)
{
    s_arm_task.home_pending = 0U;
    s_arm_task.home_started = 0U;
    (void)so101_arm_hold_position(&s_arm);
    s_arm_task.status = ARM_TASK_OK;
    task_arm_change_state(state, now);
}

static arm_reject_reason_t task_arm_reach_status_to_reject(so101_arm_reach_status_t status)
{
    switch (status) {
    case SO101_ARM_REACH_OK:
        return ARM_REJECT_NONE;
    case SO101_ARM_REACH_ERR_XYZ_RANGE:
    case SO101_ARM_REACH_ERR_Z_LOW:
    case SO101_ARM_REACH_ERR_Z_HIGH:
    case SO101_ARM_REACH_ERR_LIMIT_MARGIN:
        return ARM_REJECT_TARGET_OUT_OF_RANGE;
    case SO101_ARM_REACH_ERR_MOTION_LIMIT:
        return ARM_REJECT_MOTION_LIMIT;
    case SO101_ARM_REACH_ERR_NULL:
        return ARM_REJECT_PARAM;
    case SO101_ARM_REACH_ERR_IK:
    default:
        return ARM_REJECT_IK_UNREACHABLE;
    }
}

static void task_arm_clear_fault_direct(uint32_t now)
{
    if ((s_arm_task.state == ARM_TASK_FAULT) ||
        (s_arm_task.state == ARM_TASK_TORQUE_DISABLED)) {
        s_arm_task.status = ARM_TASK_BUSY;
        so101_arm_clear_fault(&s_arm);
        s_arm_task.fault_source = ARM_FAULT_SRC_NONE;
        s_arm_task.home_pending = 0U;
        s_arm_task.enable_feedback_started = 0U;
        s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
        task_arm_change_state(ARM_TASK_ENABLE_TORQUE, now);
    }
}

static void task_arm_reject_msg(const arm_cmd_msg_t *msg,
                                arm_reject_reason_t reason,
                                uint32_t now)
{
    if (msg == 0) {
        return;
    }

    task_arm_send_msg_result(msg, ARM_RESULT_REJECTED, reason,
                             ARM_FAULT_SRC_NONE, now);
}

static void task_arm_start_home_recovery(const arm_cmd_msg_t *msg, uint32_t now)
{
    if ((s_arm_task.state == ARM_TASK_INIT) || (s_arm.is_initialized == 0U)) {
        task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
        return;
    }

    lift_runtime_state_t lift;
    chassis_runtime_state_t chassis;
    lift_task_get_runtime_state(&lift);
    chassis_task_get_runtime_state(&chassis);
    if (lift.is_busy || (chassis.state != CTRL_CHS_STATE_IDLE) ||
        ((uint32_t)(sts_servo_platform_get_tick_ms() - chassis.tick_ms) > ARM_DEMO_STATE_MAX_AGE_MS)) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }

    /* HOME is an explicit recovery request, including from FAULT or torque-off.
     * Retire the old request before taking ownership of the recovery chain.
     */
    task_arm_send_active_result((s_arm_task.state == ARM_TASK_FAULT) ? ARM_RESULT_FAILED : ARM_RESULT_SUPERSEDED,
                                ARM_REJECT_NONE, s_arm_task.fault_source, now);
    so101_arm_enable_torque(&s_arm, 0U);
    so101_arm_clear_fault(&s_arm);
    task_arm_reset_grip();
    s_arm_task.fault_source = ARM_FAULT_SRC_NONE;
    s_arm_task.home_failure_reason = ARM_REJECT_NONE;
    s_arm_task.home_required = 1U;
    s_arm_task.holding = CTRL_ARM_HOLDING_UNKNOWN;
    s_arm_task.home_pending = 1U;
    s_arm_task.home_started = 0U;
    s_arm_task.enable_feedback_started = 0U;
    s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
    s_arm_task.status = ARM_TASK_BUSY;
    task_arm_change_state(ARM_TASK_ENABLE_TORQUE, now);
    task_arm_set_active_cmd(msg, s_arm.current_position.x, s_arm.current_position.y,
                            s_arm.current_position.z, SO101_ARM_HOME_GRIPPER_RAD);
    control_arbitration_release(&s_arm_task.arbitration);
    control_arbitration_accept(&s_arm_task.arbitration, (control_source_e)msg->source, now);
    task_arm_send_active_result(ARM_RESULT_ACCEPTED, ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
}

static arm_reject_reason_t task_arm_apply_target(const arm_cmd_msg_t *msg,
                                                 uint32_t now)
{
    so101_arm_status_t status;

    if (msg == 0) {
        return ARM_REJECT_PARAM;
    }

    switch (msg->type) {
    case ARM_CMD_MOVE_XYZ: {
        so101_arm_position_t position = {
            .x = msg->target.pose.x,
            .y = msg->target.pose.y,
            .z = msg->target.pose.z,
        };

        status = so101_arm_set_position(&s_arm, &position);
        if (status == SO101_ARM_ERR_PARAM) {
            return (s_arm.last_reach_status == SO101_ARM_REACH_ERR_MOTION_LIMIT) ? ARM_REJECT_MOTION_LIMIT : ARM_REJECT_PARAM;
        }
        return (status == SO101_ARM_OK)
                   ? ARM_REJECT_NONE
                   : task_arm_reach_status_to_reject(s_arm.last_reach_status);
    }

    case ARM_CMD_MOVE_POSE: {
        so101_arm_pose_t pose = {
            .x = msg->target.pose.x,
            .y = msg->target.pose.y,
            .z = msg->target.pose.z,
            .roll = msg->target.pose.roll,
            .pitch = msg->target.pose.pitch,
        };

        status = so101_arm_set_pose(&s_arm, &pose);
        if (status == SO101_ARM_ERR_PARAM) {
            return (s_arm.last_reach_status == SO101_ARM_REACH_ERR_MOTION_LIMIT) ? ARM_REJECT_MOTION_LIMIT : ARM_REJECT_PARAM;
        }
        return (status == SO101_ARM_OK)
                   ? ARM_REJECT_NONE
                   : task_arm_reach_status_to_reject(s_arm.last_reach_status);
    }

    case ARM_CMD_MOVE_LINEAR: {
        so101_arm_pose_t pose = {
            .x = msg->target.pose.x,
            .y = msg->target.pose.y,
            .z = msg->target.pose.z,
            .roll = msg->target.pose.roll,
            .pitch = msg->target.pose.pitch,
        };

        status = so101_arm_set_linear_pose(&s_arm, &pose, msg->parameter.speed_scale);
        break;
    }

    case ARM_CMD_MOVE_JOINTS:
        status = so101_arm_set_joint_target(&s_arm, msg->target.joint_rad,
                                            msg->parameter.speed_scale);
        break;

    case ARM_CMD_MOVE_J1:
        status = so101_arm_set_j1_target(&s_arm, msg->target.joint_rad[0],
                                         msg->parameter.speed_scale);
        break;

    case ARM_CMD_GRIPPER:
        /* A host wake gesture starts empty and uses position control only. */
        if (s_arm_demo.active || msg->source != CTRL_SRC_HOST ||
            s_arm_task.holding != CTRL_ARM_HOLDING_EMPTY) {
            s_arm_task.holding = CTRL_ARM_HOLDING_UNKNOWN;
        }
        task_arm_hold(ARM_TASK_EXECUTE, now);
        task_arm_cancel_grip();
        status = so101_arm_set_gripper_target(&s_arm, msg->parameter.gripper_rad);
        return (status == SO101_ARM_OK) ? ARM_REJECT_NONE : ARM_REJECT_PARAM;

    case ARM_CMD_GRIP:
        s_arm_task.holding = CTRL_ARM_HOLDING_UNKNOWN;
        task_arm_hold(ARM_TASK_EXECUTE, now);
        status = task_arm_start_grip(now);
        return (status == SO101_ARM_OK) ? ARM_REJECT_NONE : ARM_REJECT_PARAM;

    default:
        return ARM_REJECT_UNKNOWN_CMD;
    }
    if (status == SO101_ARM_OK) {
        return ARM_REJECT_NONE;
    }
    if (s_arm.last_reach_status == SO101_ARM_REACH_ERR_MOTION_LIMIT) {
        return ARM_REJECT_MOTION_LIMIT;
    }
    return (status == SO101_ARM_ERR_PARAM) ? ARM_REJECT_PARAM : task_arm_reach_status_to_reject(s_arm.last_reach_status);
}

static const arm_demo_action_t *task_arm_demo_action(uint8_t index)
{
    return &s_actions[s_arm_demo.route->steps[index]];
}

static void task_arm_demo_make_msg(const arm_demo_action_t *action, arm_cmd_msg_t *msg)
{
    memset(msg, 0, sizeof(*msg));
    msg->type = action->cmd;
    memcpy(&msg->target.pose, action->value, sizeof(msg->target.pose));
    if (action->relative_to_target != 0U) {
        msg->target.pose.x += s_arm_demo.target_xyz[0];
        msg->target.pose.y += s_arm_demo.target_xyz[1];
        msg->target.pose.z += s_arm_demo.target_xyz[2];
    }
    msg->parameter.speed_scale = action->speed_scale;
    if (action->cmd == ARM_CMD_GRIPPER) {
        msg->parameter.gripper_rad = action->value[0];
    }
}

static uint8_t task_arm_demo_platform_ready(float expected_z)
{
    chassis_runtime_state_t chassis;
    lift_runtime_state_t lift;
    uint32_t now;

    chassis_task_get_runtime_state(&chassis);
    lift_task_get_runtime_state(&lift);
    /* Sample time after the snapshots so a newer chassis update cannot underflow age. */
    now = sts_servo_platform_get_tick_ms();
    return (isfinite(expected_z) && (expected_z >= LIFT_Z_MIN_M) && (expected_z <= LIFT_Z_MAX_M) &&
            lift.is_homed && !lift.is_busy && !lift.has_fault && isfinite(lift.current_z) &&
            (task_arm_absf(lift.current_z - expected_z) <= LIFT_REACHED_EPS_M) &&
            (chassis.state == CTRL_CHS_STATE_IDLE) && (chassis.motor_block_flags == 0U) &&
            ((uint32_t)(now - chassis.tick_ms) <= ARM_DEMO_STATE_MAX_AGE_MS))
               ? 1U
               : 0U;
}

static const float s_home_joints[SO101_ACTIVE_JOINT_COUNT] = {
    SO101_ARM_HOME_JOINT_1_RAD, SO101_ARM_HOME_JOINT_2_RAD, SO101_ARM_HOME_JOINT_3_RAD,
    SO101_ARM_HOME_JOINT_4_RAD, SO101_ARM_HOME_JOINT_5_RAD};

static uint8_t task_arm_at_joints(const float *joints, uint8_t require_stopped)
{
    if (joints == NULL) {
        return 0U;
    }
    for (uint8_t i = 0; i < SO101_ACTIVE_JOINT_COUNT; ++i) {
        if (!(task_arm_absf(s_arm.current_joint_rad[i] - joints[i]) <= SO101_ARM_REACHED_ANGLE_EPS_RAD) ||
            (require_stopped &&
             !(task_arm_absf(s_arm.feedback_joint_velocity_rad_s[i]) <= SO101_ARM_MOTION_STOPPED_SPEED_RAD_S))) {
            return 0U;
        }
    }
    return 1U;
}

/* One reference branch, also for routes ending with a J1-only turn. */
static const float *task_arm_carry_joints(void)
{
    static float joints[SO101_ACTIVE_JOINT_COUNT];
    static uint8_t valid;
    const float *p = ARM_CARRY_ACTION->value;

    if (!valid) {
        robot_pose_target_t target = {.position = {p[0], p[1], p[2]}, .roll_rad = p[3], .pitch_rad = p[4]};
        robot_ik_info_t info = {0};
        valid = (so101_pose_ik_branch(&target, s_home_joints, &s_arm.ik_options,
                                      SO101_POSE_BRANCH_ANY, joints, &info) == ROBOT_OK) &&
                (info.position_error_m <= SO101_ARM_REACH_IK_TOLERANCE_M);
    }
    return valid ? joints : NULL;
}

static uint8_t task_arm_at_carry(uint32_t now)
{
    const float *p = ARM_CARRY_ACTION->value;
    const float *q = s_arm.current_joint_rad;

    return (so101_arm_motion_feedback_mask(&s_arm, now) == 0x1FU) &&
           task_arm_grip_feedback_is_fresh(task_arm_gripper_servo(), now) &&
           task_arm_at_joints(task_arm_carry_joints(), 1U) &&
           (task_arm_absf(s_arm.current_position.x - p[0]) <= 0.005f) &&
           (task_arm_absf(s_arm.current_position.y - p[1]) <= 0.005f) &&
           (task_arm_absf(s_arm.current_position.z - p[2]) <= 0.005f) &&
           (task_arm_absf(q[4] - p[3]) <= SO101_ARM_REACHED_ANGLE_EPS_RAD) &&
           (task_arm_absf(q[1] + q[2] + q[3] - p[4]) <= SO101_ARM_REACHED_ANGLE_EPS_RAD);
}

static arm_reject_reason_t task_arm_demo_preflight(void)
{
    so101_arm_t *preview = &s_arm_demo_preview;

    *preview = s_arm;
    /* Disconnect every hardware callback before using the production planners. */
    memset(&preview->joint_group, 0, sizeof(preview->joint_group));
    memset(preview->joint, 0, sizeof(preview->joint));
    memset(&preview->gripper, 0, sizeof(preview->gripper));
    for (uint8_t index = 0U; index < s_arm_demo.report.step_count; index++) {
        arm_cmd_msg_t msg;
        so101_arm_status_t status;
        mat4f_t tip;

        task_arm_demo_make_msg(task_arm_demo_action(index), &msg);
        preview->last_reach_status = SO101_ARM_REACH_OK;
        if ((msg.type == ARM_CMD_MOVE_POSE) || (msg.type == ARM_CMD_MOVE_LINEAR)) {
            so101_arm_pose_t pose = {msg.target.pose.x, msg.target.pose.y, msg.target.pose.z,
                                     msg.target.pose.roll, msg.target.pose.pitch};
            status = (msg.type == ARM_CMD_MOVE_LINEAR) ? so101_arm_set_linear_pose(preview, &pose, msg.parameter.speed_scale) : so101_arm_set_pose(preview, &pose);
        } else if (msg.type == ARM_CMD_MOVE_J1) {
            status = so101_arm_set_j1_target(preview, msg.target.joint_rad[0], msg.parameter.speed_scale);
        } else {
            continue;
        }
        if (status != SO101_ARM_OK) {
            arm_reject_reason_t reason = task_arm_reach_status_to_reject(preview->last_reach_status);
            s_arm_demo.report.step = index;
            return (reason == ARM_REJECT_NONE) ? ARM_REJECT_PARAM : reason;
        }
        /* Advance only this disconnected model to the exact planned endpoint. */
        memcpy(preview->current_joint_rad, preview->target_joint_rad, sizeof(preview->current_joint_rad));
        if (so101_fk_compute(preview->current_joint_rad, &tip) != ROBOT_OK) {
            s_arm_demo.report.step = index;
            return ARM_REJECT_IK_UNREACHABLE;
        }
        preview->current_position.x = tip.m[0][3];
        preview->current_position.y = tip.m[1][3];
        preview->current_position.z = tip.m[2][3];
        preview->motion.state = SO101_ARM_MOTION_COMPLETED;
    }
    return ARM_REJECT_NONE;
}

static arm_reject_reason_t task_arm_demo_start_step(uint32_t now)
{
    const arm_demo_action_t *action = task_arm_demo_action(s_arm_demo.report.step);
    arm_cmd_msg_t msg;
    arm_reject_reason_t reason = ARM_REJECT_NONE;

    task_arm_demo_make_msg(action, &msg);
    s_arm_demo.step_cmd = msg.type;
    s_arm_demo.step_releases_object = ((msg.type == ARM_CMD_GRIPPER) && (s_arm_demo.report.holding == CTRL_ARM_HOLDING_CONFIRMED)) ? 1U : 0U;
    if (msg.type != 0xFFU) {
        reason = task_arm_apply_target(&msg, now);
    }
    if (reason != ARM_REJECT_NONE) {
        return reason;
    }
    if (msg.type == ARM_CMD_GRIP) {
        s_arm_demo.report.events |= CTRL_ARM_EVENT_GRIP_STARTED;
    } else if (msg.type == ARM_CMD_GRIPPER) {
        s_arm_demo.gripper_seq = task_arm_gripper_servo()->feedback_seq;
        if (s_arm_demo.step_releases_object) {
            s_arm_demo.report.events |= CTRL_ARM_EVENT_RELEASE_STARTED;
        }
    }
    s_arm_demo.report.holding = s_arm_task.holding;
    now = sts_servo_platform_get_tick_ms();
    s_arm_demo.step_start_ms = now;
    s_arm_demo.step_timeout_ms = so101_arm_motion_timeout_ms(&s_arm);
    if (s_arm_demo.step_timeout_ms < ARM_DEMO_STEP_TIMEOUT_MS) {
        s_arm_demo.step_timeout_ms = ARM_DEMO_STEP_TIMEOUT_MS;
    }
    s_arm_task.status = ARM_TASK_BUSY;
    s_arm_task.model_update_ms = now;
    task_arm_change_state(ARM_TASK_EXECUTE, now);
    control_arbitration_accept(&s_arm_task.arbitration, (control_source_e)s_arm_task.active_cmd.source, now);
    s_arm_demo.status_next_ms = now;
    return ARM_REJECT_NONE;
}

static void task_arm_demo_fail(arm_reject_reason_t reason, uint32_t now)
{
    task_arm_hold(ARM_TASK_WAIT_TARGET, now);
    task_arm_restore_grip_after_hold();
    task_arm_send_active_result(ARM_RESULT_FAILED, reason, ARM_FAULT_SRC_NONE, now);
    control_arbitration_release(&s_arm_task.arbitration);
}

static void task_arm_demo_start(const arm_cmd_msg_t *msg, uint32_t now)
{
    arm_reject_reason_t reason;
    const arm_demo_route_t *route = task_arm_demo_route(msg->type);
    uint8_t requires_holding;
    uint8_t place_only;

    if ((route == NULL) || !route->count) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }
    requires_holding = route->requires_holding;
    place_only = (msg->type == ARM_CMD_CARRY) || (msg->type == ARM_CMD_PLACE_LEFT) ||
                 (msg->type == ARM_CMD_PLACE_RIGHT);

    if (s_arm_task.state == ARM_TASK_FAULT) {
        task_arm_reject_msg(msg, ARM_REJECT_IN_FAULT, now);
        return;
    }
    if (s_arm_task.state == ARM_TASK_TORQUE_DISABLED) {
        task_arm_reject_msg(msg, ARM_REJECT_TORQUE_DISABLED, now);
        return;
    }
    if (!task_arm_can_accept_motion_command() || s_arm_task.active_cmd.valid ||
        (s_arm_task.status != ARM_TASK_OK)) {
        task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
        return;
    }
    if ((msg->type != ARM_CMD_CARRY) &&
        (s_arm_task.holding != (requires_holding ? CTRL_ARM_HOLDING_CONFIRMED : CTRL_ARM_HOLDING_EMPTY))) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }
    if (!control_arbitration_can_accept(&s_arm_task.arbitration, (control_source_e)msg->source)) {
        task_arm_reject_msg(msg, ARM_REJECT_OWNER, now);
        return;
    }
    if (!isfinite(msg->target.pose.x) || !isfinite(msg->target.pose.y) || !isfinite(msg->target.pose.z)) {
        task_arm_reject_msg(msg, ARM_REJECT_PARAM, now);
        return;
    }
    if ((msg->type >= ARM_CMD_FRONT_PLACE_FROM_HOLD) && (msg->type <= ARM_CMD_FRONT_PICK_PLACE_RIGHT) &&
        ((msg->target.pose.x < s_front_pick_min[0]) || (msg->target.pose.x > s_front_pick_max[0]) ||
         (msg->target.pose.y < s_front_pick_min[1]) || (msg->target.pose.y > s_front_pick_max[1]) ||
         (msg->target.pose.z < s_front_pick_min[2]) || (msg->target.pose.z > s_front_pick_max[2]))) {
        task_arm_reject_msg(msg, ARM_REJECT_PARAM, now);
        return;
    }
    if (!task_arm_demo_platform_ready(msg->parameter.expected_lift_z)) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }
    if ((so101_arm_motion_feedback_mask(&s_arm, now) != 0x1FU) ||
        !task_arm_grip_feedback_is_fresh(task_arm_gripper_servo(), now)) {
        task_arm_reject_msg(msg, ARM_REJECT_FEEDBACK_STALE, now);
        return;
    }
    if (task_arm_feedback_status(now, 0U) != SO101_ARM_OK ||
        (!task_arm_at_carry(now) && !task_arm_at_joints(s_home_joints, 1U))) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }
    memset(&s_arm_demo, 0, sizeof(s_arm_demo));
    s_arm_demo.target_xyz[0] = msg->target.pose.x;
    s_arm_demo.target_xyz[1] = msg->target.pose.y;
    s_arm_demo.target_xyz[2] = msg->target.pose.z;
    s_arm_demo.expected_lift_z = msg->parameter.expected_lift_z;
    s_arm_demo.report.request_seq = msg->seq;
    s_arm_demo.report.request_cmd = msg->type;
    s_arm_demo.report.request_source = msg->source;
    s_arm_demo.route = route;
    s_arm_demo.report.step_count = route->count;
    s_arm_demo.report.holding = s_arm_task.holding;
    /* Reserve the platform while potentially expensive full-chain IK runs. */
    s_arm_demo.active = 1U;
    reason = task_arm_demo_preflight();
    now = sts_servo_platform_get_tick_ms();
    if ((reason == ARM_REJECT_NONE) && !task_arm_demo_platform_ready(s_arm_demo.expected_lift_z)) {
        reason = ARM_REJECT_PRECONDITION;
    }
    if (reason != ARM_REJECT_NONE) {
        s_arm_demo.active = 0U;
        s_arm_demo.report.state = CTRL_ARM_DEMO_FAILED;
        s_arm_demo.report.reason = (uint8_t)reason;
        task_arm_demo_send_status(now, 1U);
        task_arm_reject_msg(msg, reason, now);
        return;
    }
    s_arm_demo.active = 1U;
    s_arm_demo.report.state = CTRL_ARM_DEMO_RUNNING;
    s_arm_demo.report.step = 0U;
    task_arm_set_active_cmd(msg, place_only ? s_arm.current_position.x : msg->target.pose.x,
                            place_only ? s_arm.current_position.y : msg->target.pose.y,
                            place_only ? s_arm.current_position.z : msg->target.pose.z,
                            so101_arm_get_gripper_target(&s_arm));
    task_arm_send_active_result(ARM_RESULT_ACCEPTED, ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
    if (task_arm_at_carry(now)) {
        if (route->count == 1U) {
            s_arm_demo.report.progress = 1.0f;
            task_arm_send_active_result(ARM_RESULT_COMPLETED, ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
            return;
        }
        s_arm_demo.report.step = 1U;
    }
    reason = task_arm_demo_start_step(now);
    if (reason != ARM_REJECT_NONE) {
        task_arm_demo_fail(reason, now);
    }
}

static void task_arm_demo_update(uint32_t now)
{
    arm_reject_reason_t reason;
    const arm_demo_action_t *action = task_arm_demo_action(s_arm_demo.report.step);

    if (!task_arm_demo_platform_ready(s_arm_demo.expected_lift_z)) {
        task_arm_demo_fail(ARM_REJECT_PRECONDITION, now);
        return;
    }
    if ((uint32_t)(now - s_arm_demo.step_start_ms) > s_arm_demo.step_timeout_ms) {
        task_arm_demo_fail(ARM_REJECT_GOAL_TOLERANCE, now);
        return;
    }
    if (s_arm_demo.step_cmd == ARM_CMD_GRIP) {
        if (task_arm_grip_has_failed()) {
            reason = task_arm_grip_failure_reason();
            if (reason == ARM_REJECT_GRIP_EMPTY) {
                s_arm_demo.report.holding = CTRL_ARM_HOLDING_EMPTY;
            }
            task_arm_demo_fail(reason, now);
            return;
        }
        if (s_arm_task.grip.state != ARM_GRIP_SUCCESS) {
            return;
        }
        s_arm_demo.report.events |= CTRL_ARM_EVENT_GRIP_CONFIRMED;
        s_arm_demo.report.holding = CTRL_ARM_HOLDING_CONFIRMED;
    } else if (s_arm_demo.step_cmd == 0xFFU) {
        if ((uint32_t)(now - s_arm_demo.step_start_ms) < action->wait_ms) {
            return;
        }
    } else if (!so101_arm_is_target_reached(&s_arm)) {
        return;
    } else if (s_arm_demo.step_cmd == ARM_CMD_GRIPPER) {
        const sts_servo_t *servo = task_arm_gripper_servo();
        if ((servo->feedback_seq == s_arm_demo.gripper_seq) ||
            !task_arm_grip_feedback_is_fresh(servo, now) ||
            !(task_arm_absf(servo->current_angle_rad - action->value[0]) <= SO101_ARM_GRIPPER_REACHED_EPS_RAD)) {
            return;
        }
        s_arm_task.holding = CTRL_ARM_HOLDING_EMPTY;
        if (s_arm_demo.step_releases_object) {
            s_arm_demo.report.events |= CTRL_ARM_EVENT_RELEASE_COMPLETED;
        }
        s_arm_demo.report.holding = s_arm_demo.step_releases_object ? CTRL_ARM_HOLDING_RELEASED : CTRL_ARM_HOLDING_EMPTY;
    }
    if (((s_arm_demo.report.step + 1U) == s_arm_demo.report.step_count) && !task_arm_at_carry(now)) {
        return;
    }
    s_arm_demo.report.progress = (float)(s_arm_demo.report.step + 1U) / (float)s_arm_demo.report.step_count;
    if ((s_arm_demo.report.step + 1U) == s_arm_demo.report.step_count) {
        s_arm_task.status = ARM_TASK_OK;
        task_arm_change_state(ARM_TASK_REACHED, now);
        task_arm_send_active_result(ARM_RESULT_COMPLETED, ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
        control_arbitration_release(&s_arm_task.arbitration);
        return;
    }
    s_arm_demo.report.step++;
    reason = task_arm_demo_start_step(now);
    if (reason != ARM_REJECT_NONE) {
        task_arm_demo_fail(reason, now);
    }
}

static void task_arm_accept_latest_target(const arm_cmd_msg_t *msg, uint32_t now)
{
    arm_reject_reason_t reject_reason = ARM_REJECT_NONE;
    float accepted_x;
    float accepted_y;
    float accepted_z;
    float accepted_gripper_rad;

    if (msg == 0) {
        return;
    }

    if (s_arm_task.state == ARM_TASK_FAULT) {
        task_arm_reject_msg(msg, ARM_REJECT_IN_FAULT, now);
        return;
    }
    if (s_arm_task.state == ARM_TASK_TORQUE_DISABLED) {
        task_arm_reject_msg(msg, ARM_REJECT_TORQUE_DISABLED, now);
        return;
    }
    if (task_arm_can_accept_motion_command() == 0U) {
        task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
        return;
    }
    if (control_arbitration_can_accept(
            &s_arm_task.arbitration,
            (control_source_e)msg->source) == 0U) {
        task_arm_reject_msg(msg, ARM_REJECT_OWNER, now);
        return;
    }

    if (((msg->type == ARM_CMD_MOVE_LINEAR) || (msg->type == ARM_CMD_MOVE_JOINTS) ||
         (msg->type == ARM_CMD_MOVE_J1)) &&
        ((s_arm_task.active_cmd.valid != 0U) ||
         (s_arm.motion.state == SO101_ARM_MOTION_RUNNING) ||
         (s_arm.motion.state == SO101_ARM_MOTION_SETTLING))) {
        task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
        return;
    }
    if (((msg->type == ARM_CMD_MOVE_LINEAR) || (msg->type == ARM_CMD_MOVE_JOINTS) ||
         (msg->type == ARM_CMD_MOVE_J1)) &&
        (so101_arm_motion_feedback_mask(&s_arm, now) != 0x1FU)) {
        task_arm_reject_msg(msg, ARM_REJECT_FEEDBACK_STALE, now);
        return;
    }
    s_arm.last_reach_status = SO101_ARM_REACH_OK;
    task_arm_send_active_result(ARM_RESULT_SUPERSEDED,
                                ARM_REJECT_NONE,
                                ARM_FAULT_SRC_NONE,
                                now);
    if (msg->type != ARM_CMD_GRIP) {
        task_arm_abort_grip_motion();
    }
    s_arm_task.fault_source = ARM_FAULT_SRC_NONE;
    reject_reason = task_arm_apply_target(msg, now);

    if (reject_reason != ARM_REJECT_NONE) {
        if (reject_reason == ARM_REJECT_IK_UNREACHABLE) {
            s_arm_task.fault_source = ARM_FAULT_SRC_IK;
        }
        task_arm_hold(ARM_TASK_WAIT_TARGET, now);
        task_arm_restore_grip_after_hold();
        task_arm_reject_msg(msg, reject_reason, now);
        control_arbitration_release(&s_arm_task.arbitration);
        return;
    }

    now = sts_servo_platform_get_tick_ms();
    s_arm_task.status = ARM_TASK_BUSY;
    s_arm_task.model_update_ms = now;
    task_arm_change_state(ARM_TASK_EXECUTE, now);

    accepted_x = s_arm.target_position.x;
    accepted_y = s_arm.target_position.y;
    accepted_z = s_arm.target_position.z;
    accepted_gripper_rad = so101_arm_get_gripper_target(&s_arm);
    task_arm_set_active_cmd(msg, accepted_x, accepted_y, accepted_z,
                            accepted_gripper_rad);
    task_arm_send_active_result(ARM_RESULT_ACCEPTED,
                                ARM_REJECT_NONE,
                                ARM_FAULT_SRC_NONE,
                                now);
    control_arbitration_accept(&s_arm_task.arbitration,
                               (control_source_e)msg->source,
                               now);
}

static void task_arm_handle_msg(const arm_cmd_msg_t *msg, uint32_t now)
{
    if (msg == 0) {
        return;
    }

    if (s_arm_task.home_required && (msg->type != ARM_CMD_STOP) && (msg->type != ARM_CMD_HOME) &&
        (msg->type != ARM_CMD_CLEAR_FAULT) && (msg->type != ARM_CMD_DISABLE_TORQUE)) {
        task_arm_reject_msg(msg, ARM_REJECT_PRECONDITION, now);
        return;
    }
    if (s_arm_demo.active && (msg->source == s_arm_task.active_cmd.source) &&
        (msg->seq == s_arm_task.active_cmd.seq) && (msg->type == s_arm_task.active_cmd.cmd)) {
        /* A repeated request identity must not restart or reject the running job. */
        task_arm_demo_send_status(now, 1U);
        return;
    }

    if (s_arm_demo.active && (msg->type != ARM_CMD_STOP) &&
        (msg->type != ARM_CMD_HOME) && (msg->type != ARM_CMD_DISABLE_TORQUE)) {
        task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
        return;
    }

    switch (msg->type) {
    case ARM_CMD_STOP:
        /* STOP is always accepted and clears module ownership. */
        if (s_arm_task.state != ARM_TASK_FAULT) {
            task_arm_hold((s_arm_task.state == ARM_TASK_ENABLE_TORQUE) ? ARM_TASK_TORQUE_DISABLED : ARM_TASK_REACHED, now);
            task_arm_restore_grip_after_hold();
        }
        task_arm_send_active_result((s_arm_task.state == ARM_TASK_FAULT) ? ARM_RESULT_FAILED : ARM_RESULT_ABORTED,
                                    ARM_REJECT_NONE,
                                    s_arm_task.fault_source,
                                    now);
        control_arbitration_release(&s_arm_task.arbitration);
        task_arm_send_msg_result(msg, ARM_RESULT_COMPLETED,
                                 ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
        break;

    case ARM_CMD_HOME:
        if (s_arm_demo.active || s_arm_task.active_cmd.valid ||
            (s_arm_task.holding == CTRL_ARM_HOLDING_CONFIRMED) ||
            (s_arm_task.state == ARM_TASK_ENABLE_TORQUE) || (s_arm_task.state == ARM_TASK_HOME)) {
            task_arm_reject_msg(msg, ARM_REJECT_BUSY, now);
            return;
        }
        task_arm_start_home_recovery(msg, now);
        break;

    case ARM_CMD_CARRY:
    case ARM_CMD_TOP_PICK_HOLD:
    case ARM_CMD_TOP_PICK_PLACE_LEFT:
    case ARM_CMD_TOP_PICK_PLACE_RIGHT:
    case ARM_CMD_PLACE_LEFT:
    case ARM_CMD_PLACE_RIGHT:
    case ARM_CMD_TOP_PLACE_FROM_HOLD:
    case ARM_CMD_TOP_PLACE_FROM_LEFT:
    case ARM_CMD_TOP_PLACE_FROM_RIGHT:
    case ARM_CMD_FRONT_PLACE_FROM_HOLD:
    case ARM_CMD_FRONT_PLACE_FROM_LEFT:
    case ARM_CMD_FRONT_PLACE_FROM_RIGHT:
    case ARM_CMD_FRONT_PICK_HOLD:
    case ARM_CMD_FRONT_PICK_PLACE_LEFT:
    case ARM_CMD_FRONT_PICK_PLACE_RIGHT:
        task_arm_demo_start(msg, now);
        break;

    case ARM_CMD_MOVE_XYZ:
    case ARM_CMD_MOVE_POSE:
    case ARM_CMD_MOVE_LINEAR:
    case ARM_CMD_MOVE_JOINTS:
    case ARM_CMD_MOVE_J1:
    case ARM_CMD_GRIPPER:
    case ARM_CMD_GRIP:
        task_arm_accept_latest_target(msg, now);
        break;

    case ARM_CMD_CLEAR_FAULT:
        /* Fault recovery does not take ownership from the active motion source. */
        task_arm_send_active_result((s_arm_task.state == ARM_TASK_FAULT) ? ARM_RESULT_FAILED : ARM_RESULT_ABORTED,
                                    ARM_REJECT_NONE,
                                    s_arm_task.fault_source,
                                    now);
        if (s_arm_task.state == ARM_TASK_ENABLE_TORQUE) {
            task_arm_hold(ARM_TASK_TORQUE_DISABLED, now);
        } else if (s_arm_task.state == ARM_TASK_HOME) {
            task_arm_hold(ARM_TASK_REACHED, now);
        }
        task_arm_clear_fault_direct(now);
        if (s_arm_task.holding != CTRL_ARM_HOLDING_CONFIRMED) {
            task_arm_cancel_grip();
        }
        task_arm_send_msg_result(msg, ARM_RESULT_COMPLETED,
                                 ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
        break;

    case ARM_CMD_DISABLE_TORQUE:
        s_arm_task.home_required = 1U;
        s_arm_task.holding = CTRL_ARM_HOLDING_UNKNOWN;
        /* DISABLE_TORQUE is always accepted as a safety command. */
        if (s_arm_demo.active) {
            s_arm_demo.report.holding = CTRL_ARM_HOLDING_UNKNOWN;
        }
        task_arm_send_active_result(ARM_RESULT_ABORTED,
                                    ARM_REJECT_NONE,
                                    ARM_FAULT_SRC_NONE,
                                    now);
        so101_arm_enable_torque(&s_arm, 0U);
        s_arm_task.home_pending = 0U;
        s_arm_task.home_started = 0U;
        task_arm_reset_grip();
        s_arm_task.status = ARM_TASK_OK;
        task_arm_change_state(ARM_TASK_TORQUE_DISABLED, now);
        control_arbitration_release(&s_arm_task.arbitration);
        task_arm_send_msg_result(msg, ARM_RESULT_COMPLETED,
                                 ARM_REJECT_NONE, ARM_FAULT_SRC_NONE, now);
        break;

    default:
        task_arm_reject_msg(msg, ARM_REJECT_UNKNOWN_CMD, now);
        break;
    }
}

static void task_arm_drain_queue(void)
{
    arm_cmd_msg_t msg;

    /* Drain all queued commands so stale target packets do not lag behind. */
    while (osMessageQueueGet(ArmCmdQueueHandle, &msg, 0U, 0U) == osOK) {
        task_arm_handle_msg(&msg, sts_servo_platform_get_tick_ms());
    }
}

static void task_arm_update_arbitration(uint32_t now)
{
    uint32_t timeout_ms = ARM_CONTROL_TIMEOUT_MS;
    uint32_t motion_timeout_ms = so101_arm_motion_timeout_ms(&s_arm);

    /* Accepted slow trajectories receive a bounded, planned execution budget. */
    if ((s_arm_task.active_cmd.valid != 0U) && (motion_timeout_ms > timeout_ms)) {
        timeout_ms = motion_timeout_ms;
    }
    if (control_arbitration_is_timeout(&s_arm_task.arbitration, now, timeout_ms) != 0U) {
        /* Fail safe: hold the current pose if the active controller disappears. */
        s_arm_task.fault_source = ARM_FAULT_SRC_TIMEOUT;
        task_arm_hold(ARM_TASK_REACHED, now);
        task_arm_restore_grip_after_hold();
        task_arm_send_active_result(ARM_RESULT_FAILED,
                                    ARM_REJECT_NONE,
                                    ARM_FAULT_SRC_TIMEOUT,
                                    now);
        control_arbitration_release(&s_arm_task.arbitration);
    }

    if ((s_arm_task.state != ARM_TASK_TORQUE_DISABLED) &&
        (s_arm_task.status == ARM_TASK_OK) &&
        ((s_arm_task.state == ARM_TASK_IDLE) ||
         (s_arm_task.state == ARM_TASK_REACHED))) {
        control_arbitration_release(&s_arm_task.arbitration);
    }
}

static void task_arm_update_active_result(uint32_t now)
{
    arm_reject_reason_t grip_failure;

    if (s_arm_task.active_cmd.valid == 0U) {
        return;
    }

    if (s_arm_task.state == ARM_TASK_FAULT) {
        task_arm_send_active_result(ARM_RESULT_FAILED,
                                    (s_arm_task.active_cmd.cmd == ARM_CMD_HOME) ? s_arm_task.home_failure_reason : ARM_REJECT_NONE,
                                    s_arm_task.fault_source,
                                    now);
    } else if ((s_arm_task.active_cmd.cmd == ARM_CMD_GRIP) &&
               (task_arm_grip_has_failed() != 0U)) {
        grip_failure = task_arm_grip_failure_reason();
        task_arm_send_active_result(ARM_RESULT_FAILED,
                                    grip_failure,
                                    ARM_FAULT_SRC_NONE,
                                    now);
    } else if (task_arm_active_reached() != 0U) {
        task_arm_send_active_result(ARM_RESULT_COMPLETED,
                                    ARM_REJECT_NONE,
                                    ARM_FAULT_SRC_NONE,
                                    now);
    }
}

static arm_diag_code_t task_arm_status_diag(void)
{
    if (s_arm_task.fault_source == ARM_FAULT_SRC_SERVO) {
        return ARM_DIAG_SERVO_FAULT;
    }
    if (s_arm_task.fault_source == ARM_FAULT_SRC_SERVO_BUS) {
        return ARM_DIAG_SERVO_BUS_TIMEOUT;
    }
    if ((s_arm_task.status == ARM_TASK_ERR_TIMEOUT) ||
        (s_arm_task.fault_source == ARM_FAULT_SRC_TIMEOUT)) {
        return ARM_DIAG_TASK_TIMEOUT;
    }
    if ((s_arm_task.fault_source == ARM_FAULT_SRC_IK) ||
        (s_arm_task.status == ARM_TASK_ERR_IK)) {
        return ARM_DIAG_IK_UNREACHABLE;
    }
    if ((s_arm_task.fault_source == ARM_FAULT_SRC_MDL) ||
        (s_arm_task.status == ARM_TASK_ERR_FAULT)) {
        return ARM_DIAG_MDL_FAULT;
    }
    if (s_arm_task.status == ARM_TASK_ERR_PARAM) {
        return ARM_DIAG_PARAM_ERROR;
    }
    if (s_arm_task.grip.state == ARM_GRIP_EMPTY) {
        return ARM_DIAG_GRIP_EMPTY;
    }
    if (s_arm_task.grip.state == ARM_GRIP_TIMEOUT) {
        return ARM_DIAG_GRIP_TIMEOUT;
    }
    if (s_arm_task.grip.state == ARM_GRIP_FEEDBACK_ERROR) {
        return ARM_DIAG_GRIP_FEEDBACK;
    }
    if (s_arm_task.status == ARM_TASK_BUSY) {
        return ARM_DIAG_BUSY;
    }
    return s_arm_task.home_required ? ARM_DIAG_HOME_REQUIRED : ARM_DIAG_OK;
}

static void task_arm_runtime_state_update(uint32_t now)
{
    arm_runtime_state_t state = {0};
    uint8_t platform_ready;

    state.tick_ms = now;
    state.task_state = s_arm_task.state;
    state.task_status = s_arm_task.status;
    state.current_xyz[0] = s_arm.current_position.x;
    state.current_xyz[1] = s_arm.current_position.y;
    state.current_xyz[2] = s_arm.current_position.z;
    state.target_xyz[0] = s_arm.target_position.x;
    state.target_xyz[1] = s_arm.target_position.y;
    state.target_xyz[2] = s_arm.target_position.z;
    state.gripper_rad = so101_arm_get_gripper_angle(&s_arm);
    state.is_reached = task_arm_runtime_reached();
    state.is_busy = (s_arm_task.status == ARM_TASK_BUSY) ? 1U : 0U;
    state.has_fault = ((s_arm_task.state == ARM_TASK_FAULT) ||
                       (s_arm_task.status >= ARM_TASK_ERR_BUS))
                          ? 1U
                          : 0U;
    state.bus_online = ((now != 0UL) &&
                        (s_servo_group.consecutive_timeout_count <
                         ARM_BUS_ONLINE_TIMEOUT_COUNT) &&
                        (s_servo_bus.last_status != STS_SERVO_ERR_TIMEOUT))
                           ? 1U
                           : 0U;
    state.last_cmd_seq = s_arm_last_result.seq;
    state.last_cmd_type = s_arm_last_result.cmd;
    state.last_cmd_source = s_arm_last_result.source;
    state.last_cmd_result = s_arm_last_result.result;

    /* Require a settled HOME/Carry to unlock. Once clear, tolerate vibration
     * and isolated timeouts while the measured joints stay in range. */
    platform_ready = !s_arm_task.home_required && !s_arm_demo.active && !s_arm_task.active_cmd.valid &&
                     (s_arm_task.status == ARM_TASK_OK) &&
                     (s_servo_group.consecutive_timeout_count < ARM_BUS_ONLINE_TIMEOUT_COUNT) &&
                     (task_arm_feedback_status(now, s_platform_ready) == SO101_ARM_OK);
    if (platform_ready) {
        platform_ready = s_platform_ready
                             ? (task_arm_at_joints(s_home_joints, 0U) ||
                                task_arm_at_joints(task_arm_carry_joints(), 0U))
                             : (task_arm_at_joints(s_home_joints, 1U) || task_arm_at_carry(now));
    }
    taskENTER_CRITICAL();
    s_arm_runtime_state = state;
    s_platform_ready = platform_ready;
    taskEXIT_CRITICAL();
}

static void task_arm_servo_telemetry(uint32_t now)
{
    static uint32_t next_ms;
    static uint8_t fresh[SO101_ARM_SERVO_COUNT];
    static ctrl_arm_servo_payload_t payload;
    uint8_t due = (int32_t)(now - next_ms) >= 0;
    for (uint8_t i = 0; i < SO101_ARM_SERVO_COUNT; ++i) {
        const sts_servo_t *servo = &s_servo[i];
        ctrl_arm_servo_sample_t *sample = &payload.servo[i];
        uint32_t age = now - servo->last_feedback_ms;
        uint8_t online = servo->is_online && servo->feedback_seq &&
                         (age <= SO101_ARM_MOTION_FEEDBACK_MAX_AGE_MS);
        if (fresh[i] && !online && (sample->feedback_gap_count < UINT8_MAX)) {
            ++sample->feedback_gap_count;
        }
        fresh[i] = online;
        if (due) {
            sample->id = servo->id;
            sample->temperature_c = servo->current_temperature;
            sample->voltage_dv = servo->current_voltage;
            sample->fault_flags = (uint8_t)servo->fault_flags;
            sample->current_raw = servo->current_current;
            sample->load_raw = servo->current_load;
            sample->feedback_age_10ms = (!servo->feedback_seq || (age >= 2550U)) ? UINT8_MAX : (uint8_t)(age / 10U);
        }
    }
    if (due) {
        next_ms = now + 500U;
        payload.tick_ms = now;
        (void)telemetry_submit_status(CTRL_TARGET_ARM, CTRL_ARM_RPT_SERVO,
                                      (const uint8_t *)&payload, sizeof(payload));
    }
}

static void task_arm_send_status(uint32_t now)
{
    ctrl_arm_status_payload_t payload = {0};

    if ((int32_t)(now - s_arm_task.status_next_ms) < 0) {
        return;
    }
    s_arm_task.status_next_ms = now + ARM_STATUS_PERIOD_MS;

    payload.tick_ms = now;
    payload.state = (uint8_t)s_arm_task.state;
    payload.status = (uint8_t)s_arm_task.status;
    payload.is_busy = (s_arm_task.status == ARM_TASK_BUSY) ? 1U : 0U;
    payload.has_fault = ((s_arm_task.state == ARM_TASK_FAULT) ||
                         (s_arm_task.status >= ARM_TASK_ERR_BUS))
                            ? 1U
                            : 0U;
    payload.active_cmd = (s_arm_task.active_cmd.valid != 0U) ? s_arm_task.active_cmd.cmd : ARM_CMD_STOP;
    payload.active_source = (s_arm_task.active_cmd.valid != 0U) ? s_arm_task.active_cmd.source : CTRL_SRC_NONE;
    payload.active_seq = (s_arm_task.active_cmd.valid != 0U) ? s_arm_task.active_cmd.seq : 0U;
    payload.diag_code = (uint8_t)task_arm_status_diag();
    payload.current_x = s_arm.current_position.x;
    payload.current_y = s_arm.current_position.y;
    payload.current_z = s_arm.current_position.z;
    payload.target_x = s_arm.target_position.x;
    payload.target_y = s_arm.target_position.y;
    payload.target_z = s_arm.target_position.z;
    payload.current_gripper_rad = so101_arm_get_gripper_angle(&s_arm);
    payload.target_gripper_rad = so101_arm_get_gripper_target(&s_arm);
    payload.fault_flags = s_arm.fault_flags;
    if (!s_arm_task.home_required && !payload.has_fault &&
        task_arm_grip_feedback_is_fresh(task_arm_gripper_servo(), now)) {
        payload.holding = s_arm_task.holding;
        if (!payload.is_busy && !s_arm_task.active_cmd.valid &&
            (so101_arm_motion_feedback_mask(&s_arm, now) == 0x1FU)) {
            payload.posture = task_arm_at_carry(now) ? CTRL_ARM_POSTURE_CARRY : CTRL_ARM_POSTURE_OTHER;
        }
    }

    (void)telemetry_submit_status(CTRL_TARGET_ARM, CTRL_ARM_RPT_STATUS,
                                  (const uint8_t *)&payload, (uint8_t)sizeof(payload));
}

static void task_arm_send_motion_status(uint32_t now)
{
    ctrl_arm_motion_payload_t payload = {0};
    float dx;
    float dy;
    float dz;

    if ((int32_t)(now - s_arm_task.motion_status_next_ms) < 0) {
        return;
    }
    s_arm_task.motion_status_next_ms = now + ARM_MOTION_STATUS_PERIOD_MS;
    payload.tick_ms = now;
    payload.mode = (uint8_t)s_arm.motion.mode;
    payload.state = (uint8_t)s_arm.motion.state;
    payload.request_seq = (s_arm_task.active_cmd.valid != 0U) ? s_arm_task.active_cmd.seq : s_arm_last_result.seq;
    payload.feedback_valid_mask = so101_arm_motion_feedback_mask(&s_arm, now);
    memcpy(payload.current_joint_rad, s_arm.current_joint_rad, sizeof(payload.current_joint_rad));
    memcpy(payload.target_joint_rad, s_arm.target_joint_rad, sizeof(payload.target_joint_rad));
    payload.current_roll = s_arm.current_joint_rad[SO101_JOINT_WRIST_ROLL];
    payload.current_pitch = s_arm.current_joint_rad[SO101_JOINT_SHOULDER_LIFT] +
                            s_arm.current_joint_rad[SO101_JOINT_ELBOW_FLEX] +
                            s_arm.current_joint_rad[SO101_JOINT_WRIST_FLEX];
    payload.progress = s_arm.motion.progress;
    dx = s_arm.current_position.x - s_arm.target_position.x;
    dy = s_arm.current_position.y - s_arm.target_position.y;
    dz = s_arm.current_position.z - s_arm.target_position.z;
    payload.position_error_m = sqrtf(dx * dx + dy * dy + dz * dz);
    (void)telemetry_submit_status(CTRL_TARGET_ARM, CTRL_ARM_RPT_MOTION,
                                  (const uint8_t *)&payload, (uint8_t)sizeof(payload));
}

static so101_arm_status_t task_arm_update_model(uint32_t now)
{
    uint32_t elapsed_ms = now - s_arm_task.model_update_ms;
    float dt = (s_arm_task.model_update_ms == 0UL || elapsed_ms == 0UL) ? ARM_TASK_DT_S : (float)elapsed_ms * 0.001f;

    s_arm_task.model_update_ms = now;
    return so101_arm_update(&s_arm, dt);
}

static void task_arm_fail_motion(so101_arm_status_t status, uint32_t now)
{
    arm_reject_reason_t reason = ARM_REJECT_IK_UNREACHABLE;
    arm_fault_source_t source = ARM_FAULT_SRC_NONE;

    if (status == SO101_ARM_ERR_GOAL) {
        reason = ARM_REJECT_GOAL_TOLERANCE;
    } else if (status == SO101_ARM_ERR_TRACKING) {
        reason = ARM_REJECT_PATH_TRACKING;
    } else if (status == SO101_ARM_ERR_FEEDBACK) {
        reason = ARM_REJECT_FEEDBACK_STALE;
        source = ARM_FAULT_SRC_SERVO_BUS;
    } else {
        source = ARM_FAULT_SRC_IK;
    }
    task_arm_hold(ARM_TASK_WAIT_TARGET, now);
    task_arm_restore_grip_after_hold();
    task_arm_send_active_result(ARM_RESULT_FAILED, reason, source, now);
    control_arbitration_release(&s_arm_task.arbitration);
}

void StartArmTask(void *argument)
{
    uint32_t now;
    so101_arm_status_t mdl_status = SO101_ARM_OK;

    (void)argument;

    control_arbitration_init(&s_arm_task.arbitration);

    for (;;) {
        now = sts_servo_platform_get_tick_ms();

        if (s_arm_task.state != ARM_TASK_INIT) {
            task_arm_drain_queue();
        }
        now = sts_servo_platform_get_tick_ms();

        switch (s_arm_task.state) {
        case ARM_TASK_INIT:
            task_arm_hardware_init();
            so101_arm_enable_torque(&s_arm, 0U);
            s_arm_task.status_next_ms = now + ARM_STATUS_PHASE_MS;
            s_arm_task.status = ARM_TASK_BUSY;
            s_servo_group.consecutive_timeout_count = 0UL;
            s_arm_task.fault_source = ARM_FAULT_SRC_NONE;
            task_arm_clear_active_cmd();
            task_arm_reset_grip();
            s_arm_task.home_started = 0U;
            /* Only the boot decision or an explicit HOME can queue homing. */
            s_arm_task.home_required = 1U;
            s_arm_task.home_failure_reason = ARM_REJECT_NONE;
            s_arm_task.enable_feedback_started = 0U;
            s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
            task_arm_change_state(ARM_TASK_ENABLE_TORQUE, now);
            break;

        case ARM_TASK_ENABLE_TORQUE:
            task_arm_enable_from_feedback();
            break;

        case ARM_TASK_HOME:
            if (s_arm_task.home_started == 0U) {
                if (so101_arm_set_home(&s_arm) != SO101_ARM_OK) {
                    s_arm_task.home_failure_reason = task_arm_reach_status_to_reject(s_arm.last_reach_status);
                    if (s_arm_task.home_failure_reason == ARM_REJECT_NONE) {
                        s_arm_task.home_failure_reason = ARM_REJECT_PARAM;
                    }
                    s_arm_task.fault_source = ARM_FAULT_SRC_TASK;
                    task_arm_enter_fault(ARM_TASK_ERR_PARAM);
                    break;
                }
                /* Trajectory completion already requires post-end feedback. */
                now = sts_servo_platform_get_tick_ms();
                s_arm_task.model_update_ms = now;
                s_arm_task.home_started = 1U;
                if ((s_arm_task.active_cmd.valid != 0U) &&
                    (s_arm_task.active_cmd.cmd == ARM_CMD_HOME)) {
                    s_arm_task.active_cmd.accepted_x = s_arm.target_position.x;
                    s_arm_task.active_cmd.accepted_y = s_arm.target_position.y;
                    s_arm_task.active_cmd.accepted_z = s_arm.target_position.z;
                    control_arbitration_accept(&s_arm_task.arbitration,
                                               (control_source_e)s_arm_task.active_cmd.source, now);
                }
            }

            mdl_status = task_arm_feedback_status(now, 0U);
            if (mdl_status == SO101_ARM_OK) {
                mdl_status = task_arm_update_model(now);
                now = sts_servo_platform_get_tick_ms();
            } else if (mdl_status == SO101_ARM_ERR_FAULT) {
                s_arm_task.fault_source = ARM_FAULT_SRC_SERVO;
            }
            if (task_arm_fault_detected(mdl_status, now) != 0U) {
                task_arm_enter_fault(ARM_TASK_ERR_FAULT);
            } else if (mdl_status != SO101_ARM_OK) {
                arm_task_status_t failure_status = ARM_TASK_ERR_BUS;

                if (mdl_status == SO101_ARM_ERR_FEEDBACK) {
                    s_arm_task.home_failure_reason = ARM_REJECT_FEEDBACK_STALE;
                    s_arm_task.fault_source = ARM_FAULT_SRC_SERVO_BUS;
                } else if (mdl_status == SO101_ARM_ERR_TRACKING) {
                    s_arm_task.home_failure_reason = ARM_REJECT_PATH_TRACKING;
                    s_arm_task.fault_source = ARM_FAULT_SRC_TASK;
                } else if (mdl_status == SO101_ARM_ERR_PARAM) {
                    s_arm_task.home_failure_reason = ARM_REJECT_PARAM;
                    s_arm_task.fault_source = ARM_FAULT_SRC_MDL;
                    failure_status = ARM_TASK_ERR_PARAM;
                } else {
                    s_arm_task.home_failure_reason = ARM_REJECT_GOAL_TOLERANCE;
                    s_arm_task.fault_source = ARM_FAULT_SRC_TIMEOUT;
                    failure_status = ARM_TASK_ERR_TIMEOUT;
                }
                task_arm_enter_fault(failure_status);
            } else if (task_arm_home_reached(now) != 0U) {
                s_arm_task.home_required = 0U;
                s_arm_task.holding = CTRL_ARM_HOLDING_EMPTY;
                s_arm_task.status = ARM_TASK_OK;
                s_arm_task.home_started = 0U;
                s_arm_task.enable_feedback_started = 0U;
                s_arm_task.enable_stage = ARM_ENABLE_CAPTURE;
                task_arm_change_state(ARM_TASK_IDLE, now);
            } else if ((uint32_t)(now - s_arm_task.state_start_ms) >
                       ((so101_arm_motion_timeout_ms(&s_arm) > ARM_TASK_HOME_TIMEOUT_MS) ? so101_arm_motion_timeout_ms(&s_arm) : ARM_TASK_HOME_TIMEOUT_MS)) {
                s_arm_task.home_failure_reason = ARM_REJECT_GOAL_TOLERANCE;
                task_arm_enter_fault(ARM_TASK_ERR_TIMEOUT);
            }
            break;

        case ARM_TASK_EXECUTE:
            mdl_status = task_arm_update_model(now);
            now = sts_servo_platform_get_tick_ms();
            task_arm_update_grip(now);
            if (task_arm_fault_detected(mdl_status, now) != 0U) {
                task_arm_enter_fault(ARM_TASK_ERR_FAULT);
            } else if (mdl_status != SO101_ARM_OK) {
                task_arm_fail_motion(mdl_status, now);
            } else if (s_arm_demo.active != 0U) {
                task_arm_demo_update(now);
            } else if ((s_arm_task.active_cmd.valid != 0U) &&
                       (s_arm_task.active_cmd.cmd == ARM_CMD_GRIP) &&
                       (task_arm_grip_has_failed() != 0U)) {
                (void)so101_arm_set_gripper_target(
                    &s_arm, so101_arm_get_gripper_angle(&s_arm));
                task_arm_set_gripper_normal_profile();
                s_arm_task.status = ARM_TASK_OK;
                task_arm_change_state(ARM_TASK_REACHED, now);
            } else if (task_arm_active_reached() != 0U) {
                s_arm_task.status = ARM_TASK_OK;
                task_arm_change_state(ARM_TASK_REACHED, now);
            }
            break;

        case ARM_TASK_WAIT_TARGET:
        case ARM_TASK_IDLE:
        case ARM_TASK_REACHED:
            mdl_status = task_arm_update_model(now);
            if (task_arm_fault_detected(mdl_status, now) != 0U) {
                task_arm_enter_fault(ARM_TASK_ERR_FAULT);
            }
            break;

        case ARM_TASK_TORQUE_DISABLED:
        case ARM_TASK_FAULT:
        default:
            so101_arm_servo_group_update(&s_servo_group);
            break;
        }

        now = sts_servo_platform_get_tick_ms();
        task_arm_update_arbitration(now);
        task_arm_update_active_result(now);
        task_arm_runtime_state_update(now);
        task_arm_servo_telemetry(now);
        task_arm_send_status(now);
        task_arm_send_motion_status(now);
        task_arm_demo_send_status(now, 0U);

        osDelay(ARM_TASK_PERIOD_MS);
    }
}
