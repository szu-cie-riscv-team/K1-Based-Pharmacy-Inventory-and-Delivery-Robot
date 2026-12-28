#include "task_lift.h"

#include "dev_brush_motor.h"
#include "dev_lift_home_sensor.h"
#include "drv_brush_motor.h"
#include "drv_lift_home_sensor.h"
#include "mdl_control_arbitration.h"
#include "task_arm.h"
#include "mdl_lift.h"
#include "mdl_lift_config.h"
#include "task_telemetry.h"

#define LIFT_TASK_PERIOD_MS (10U)
#define LIFT_STATUS_PERIOD_MS (50U)
#define LIFT_STATUS_PHASE_MS (40U)
#define LIFT_TASK_DT (0.01f)
#define LIFT_CONTROL_TIMEOUT_MS (10000U)
#define LIFT_STARTUP_SENSOR_STABLE_SAMPLES (3U)
#define LIFT_STARTUP_SENSOR_TIMEOUT_MS (500UL)

typedef struct {
    uint8_t valid;
    uint8_t seq;
    uint8_t cmd;
    uint8_t source;
} lift_active_cmd_t;

typedef struct {
    uint8_t seq;
    uint8_t cmd;
    uint8_t source;
    ctrl_result_e result;
    ctrl_lift_reject_reason_e reject_reason;
    ctrl_lift_fault_reason_e fault_reason;
} lift_result_report_t;

typedef struct {
    module_control_arbitration_t arbitration;
    lift_active_cmd_t active_cmd;
    lift_runtime_state_t runtime_state;
    uint32_t home_start_tick;
    uint32_t status_phase_start_ms;
    uint32_t status_last_ms;
    ctrl_lift_fault_reason_e fault_reason;
    uint8_t status_phase_ready;
    uint8_t startup_home_pending;
    uint8_t startup_sensor_stable_count;
    uint32_t startup_start_tick;
    lift_result_report_t last_result;
} lift_task_context_t;

static brush_motor_t s_lift_motor = {
    /* Motor speed loop tuning. */
    .pid = {
        .kp = 0.5f,
        .ki = 0.1f,
        .kd = 0.0f,
        .out_min = -100.0f,
        .out_max = 100.0f,
    },
    .max_rpm = 330.0f,
    .block_max_cnt = 50U,
    .one_round_encoder_count = LIFT_ENCODER_COUNT_PER_ROUND,
    .driver = &lift_motor_driver,
};

static lift_home_sensor_device_t s_lift_bottom_sensor = {
    .driver = &lift_bottom_sensor_driver,
};

static lift_home_sensor_device_t s_lift_middle_sensor = {
    .driver = &lift_middle_sensor_driver,
};

static lift_home_sensor_device_t s_lift_top_sensor = {
    .driver = &lift_top_sensor_driver,
};

static lift_t s_lift = {
    .z_min = LIFT_Z_MIN_M,
    .z_max = LIFT_Z_MAX_M,
    .max_v = LIFT_MAX_V_MPS,
    .reached_eps = LIFT_REACHED_EPS_M,
    /* Lift position loop tuning. Output limits are derived from max_v. */
    .position_pid = {
        .kp = 7.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .integral_min = -0.10f,
        .integral_max = 0.10f,
    },
    .motor = {
        .ctx = &s_lift_motor,
        .init = brush_motor_init,
        .set_rpm = brush_motor_set_rpm,
        .get_total_encoder_count = brush_motor_get_total_encoder_count,
        .reset_total_encoder_count = brush_motor_reset_total_encoder_count,
        .is_blocked = brush_motor_is_blocked,
        .clear_blocked = brush_motor_clear_blocked,
        .update = brush_motor_update,
    },
    .home_sensor = {
        .ctx = &s_lift_middle_sensor,
        .init = lift_home_sensor_init,
        .get_level = lift_home_sensor_get_level,
        .get_rising_edge = lift_home_sensor_get_rising_edge,
        .get_falling_edge = lift_home_sensor_get_falling_edge,
        .is_initialized = lift_home_sensor_is_initialized,
    },
};

static lift_task_context_t s_lift_task = {
    .fault_reason = CTRL_LIFT_FAULT_NONE,
};

static uint32_t task_lift_tick_to_ms(uint32_t tick)
{
    uint32_t tick_freq = osKernelGetTickFreq();

    if (tick_freq == 0U) {
        return tick;
    }
    return (uint32_t)(((uint64_t)tick * 1000ULL) / tick_freq);
}

static void task_lift_enter_fault(ctrl_lift_fault_reason_e reason)
{
    lift_enter_fault(&s_lift);
    s_lift_task.fault_reason = reason;
    control_arbitration_release(&s_lift_task.arbitration);
}

static void task_lift_enter_home_fault(ctrl_lift_fault_reason_e reason)
{
    lift_enter_home_fault(&s_lift);
    s_lift_task.fault_reason = reason;
    control_arbitration_release(&s_lift_task.arbitration);
}

static void task_lift_init_reference_sensors(void)
{
    lift_home_sensor_init(&s_lift_bottom_sensor);
    lift_home_sensor_init(&s_lift_top_sensor);
}

static void task_lift_update_reference_sensors(void)
{
    lift_home_sensor_update(&s_lift_bottom_sensor);
    lift_home_sensor_update(&s_lift_middle_sensor);
    lift_home_sensor_update(&s_lift_top_sensor);
}

static void task_lift_send_result(const lift_result_report_t *report)
{
    ctrl_lift_result_payload_t payload = {0};

    if (report == 0) {
        return;
    }

    payload.request_seq = report->seq;
    payload.request_cmd = report->cmd;
    payload.request_source = report->source;
    payload.result = (uint8_t)report->result;
    payload.reject_reason = (uint8_t)report->reject_reason;
    payload.fault_reason = (uint8_t)report->fault_reason;

    s_lift_task.last_result = *report;

    (void)telemetry_submit_result(CTRL_TARGET_LIFT, CTRL_LIFT_RPT_RESULT,
                                  (const uint8_t *)&payload, (uint8_t)sizeof(payload));
}

static lift_result_report_t task_lift_make_result_report(const lift_cmd_msg_t *msg)
{
    lift_result_report_t report = {0};

    if (msg != 0) {
        report.seq = msg->seq;
        report.cmd = msg->type;
        report.source = msg->source;
    }
    report.reject_reason = CTRL_LIFT_REJECT_NONE;
    report.fault_reason = CTRL_LIFT_FAULT_NONE;

    return report;
}

static void task_lift_set_active_cmd(const lift_cmd_msg_t *msg)
{
    if (msg == 0) {
        return;
    }

    s_lift_task.active_cmd.valid = 1U;
    s_lift_task.active_cmd.seq = msg->seq;
    s_lift_task.active_cmd.cmd = msg->type;
    s_lift_task.active_cmd.source = msg->source;
}

static void task_lift_clear_active_cmd(void)
{
    s_lift_task.active_cmd = (lift_active_cmd_t){0};
}

static void task_lift_send_active_result(ctrl_result_e result,
                                         ctrl_lift_fault_reason_e fault_reason)
{
    lift_result_report_t report;

    if (s_lift_task.active_cmd.valid == 0U) {
        return;
    }

    report.seq = s_lift_task.active_cmd.seq;
    report.cmd = s_lift_task.active_cmd.cmd;
    report.source = s_lift_task.active_cmd.source;
    report.result = result;
    report.reject_reason = CTRL_LIFT_REJECT_NONE;
    report.fault_reason = fault_reason;
    task_lift_send_result(&report);

    if (result != CTRL_RESULT_ACCEPTED) {
        task_lift_clear_active_cmd();
    }
}

static void task_lift_reject_msg(const lift_cmd_msg_t *msg,
                                 ctrl_lift_reject_reason_e reason)
{
    lift_result_report_t report;

    if (msg == 0) {
        return;
    }

    report = task_lift_make_result_report(msg);
    report.result = CTRL_RESULT_REJECTED;
    report.reject_reason = reason;
    task_lift_send_result(&report);
}

static void task_lift_process_reference_event(lift_ref_sensor_e sensor,
                                              lift_ref_edge_e edge,
                                              uint32_t now_ms)
{
    (void)lift_process_reference_event(&s_lift, sensor, edge, now_ms);
}

static void task_lift_process_reference_sensors(uint32_t now_ms)
{
    if (s_lift_middle_sensor.rising_edge != 0U) {
        task_lift_process_reference_event(LIFT_REF_SENSOR_MIDDLE,
                                          LIFT_REF_EDGE_RISING,
                                          now_ms);
    }
    if (s_lift_middle_sensor.falling_edge != 0U) {
        task_lift_process_reference_event(LIFT_REF_SENSOR_MIDDLE,
                                          LIFT_REF_EDGE_FALLING,
                                          now_ms);
    }
    if (s_lift_top_sensor.rising_edge != 0U) {
        task_lift_process_reference_event(LIFT_REF_SENSOR_TOP,
                                          LIFT_REF_EDGE_RISING,
                                          now_ms);
    }
    if (s_lift_top_sensor.falling_edge != 0U) {
        task_lift_process_reference_event(LIFT_REF_SENSOR_TOP,
                                          LIFT_REF_EDGE_FALLING,
                                          now_ms);
    }
}

static void task_lift_runtime_state_update(void)
{
    lift_runtime_state_t state = {0};

    state.current_z = s_lift.current_z;
    state.target_z = s_lift.target_z;
    state.is_homed = s_lift.is_homed;
    state.is_busy = (((s_lift_task.startup_home_pending != 0U) && !arm_task_platform_locked()) ||
                     (s_lift.state == LIFT_STATE_HOMING) ||
                     (s_lift.state == LIFT_STATE_MOVING))
                        ? 1U
                        : 0U;
    state.has_fault = (s_lift.state == LIFT_STATE_FAULT) ? 1U : 0U;
    state.last_cmd_seq = s_lift_task.last_result.seq;
    state.last_cmd_type = s_lift_task.last_result.cmd;
    state.last_cmd_source = s_lift_task.last_result.source;
    state.last_cmd_result = (uint8_t)s_lift_task.last_result.result;

    taskENTER_CRITICAL();
    s_lift_task.runtime_state = state;
    taskEXIT_CRITICAL();
}

void lift_task_get_runtime_state(lift_runtime_state_t *state)
{
    if (state == 0) {
        return;
    }

    taskENTER_CRITICAL();
    *state = s_lift_task.runtime_state;
    taskEXIT_CRITICAL();
}

static void task_lift_send_status(uint32_t now_ms)
{
    ctrl_lift_status_payload_t payload = {0};

    if (s_lift_task.status_phase_ready == 0U) {
        if (s_lift_task.status_phase_start_ms == 0U) {
            s_lift_task.status_phase_start_ms = now_ms;
        }
        if ((uint32_t)(now_ms - s_lift_task.status_phase_start_ms) <
            LIFT_STATUS_PHASE_MS) {
            return;
        }
        s_lift_task.status_phase_ready = 1U;
        s_lift_task.status_last_ms = now_ms - LIFT_STATUS_PERIOD_MS;
    }

    if ((uint32_t)(now_ms - s_lift_task.status_last_ms) < LIFT_STATUS_PERIOD_MS) {
        return;
    }
    s_lift_task.status_last_ms = now_ms;

    payload.is_homed = s_lift.is_homed;
    payload.is_busy = (((s_lift_task.startup_home_pending != 0U) && !arm_task_platform_locked()) ||
                       (s_lift.state == LIFT_STATE_HOMING) ||
                       (s_lift.state == LIFT_STATE_MOVING))
                          ? 1U
                          : 0U;
    payload.has_fault = (s_lift.state == LIFT_STATE_FAULT) ? 1U : 0U;
    payload.fault_reason = (uint8_t)s_lift_task.fault_reason;
    payload.current_z = s_lift.current_z;
    payload.target_z = s_lift.target_z;

    (void)telemetry_submit_status(CTRL_TARGET_LIFT, CTRL_LIFT_RPT_STATUS,
                                  (const uint8_t *)&payload, (uint8_t)sizeof(payload));
}

static void task_lift_clear_fault_state(void)
{
    task_lift_clear_active_cmd();
    lift_clear_fault(&s_lift);
    s_lift_task.fault_reason = CTRL_LIFT_FAULT_NONE;
}

static uint8_t task_lift_can_move_z(void)
{
    if (s_lift.state == LIFT_STATE_FAULT) {
        return 0U;
    }

    return lift_is_homed(&s_lift);
}

static void task_lift_start_home(uint32_t now_tick)
{
    s_lift_task.startup_home_pending = 0U;
    if ((s_lift_bottom_sensor.is_initialized == 0U) ||
        (s_lift_middle_sensor.is_initialized == 0U) ||
        (s_lift_top_sensor.is_initialized == 0U)) {
        task_lift_enter_home_fault(CTRL_LIFT_FAULT_HOME_SENSOR_NOT_INIT);
        return;
    }
    lift_start_home(&s_lift,
                    s_lift_bottom_sensor.level,
                    s_lift_top_sensor.level);
    if (s_lift.state == LIFT_STATE_HOMING) {
        s_lift_task.fault_reason = CTRL_LIFT_FAULT_NONE;
        s_lift_task.home_start_tick = now_tick;
    } else if (s_lift.state == LIFT_STATE_FAULT) {
        s_lift_task.fault_reason = CTRL_LIFT_FAULT_HOME_SENSOR_NOT_INIT;
    }
}

static uint8_t task_lift_reference_sensors_are_stable(void)
{
    return ((s_lift_bottom_sensor.raw_level == s_lift_bottom_sensor.level) &&
            (s_lift_middle_sensor.raw_level == s_lift_middle_sensor.level) &&
            (s_lift_top_sensor.raw_level == s_lift_top_sensor.level) &&
            (s_lift_bottom_sensor.debounce_count == 0U) &&
            (s_lift_middle_sensor.debounce_count == 0U) &&
            (s_lift_top_sensor.debounce_count == 0U))
               ? 1U
               : 0U;
}

static void task_lift_update_startup_home(uint32_t now_tick)
{
    if (s_lift_task.startup_home_pending == 0U) {
        return;
    }
    /* A reset can leave the arm extended into a shelf. Only start the original
     * sensor debounce and lift search after confirmed ARM HOME. STOP cancels it. */
    if (arm_task_platform_locked()) {
        s_lift_task.startup_start_tick = now_tick;
        s_lift_task.startup_sensor_stable_count = 0U;
        return;
    }
    if ((s_lift_bottom_sensor.is_initialized == 0U) ||
        (s_lift_middle_sensor.is_initialized == 0U) ||
        (s_lift_top_sensor.is_initialized == 0U) ||
        (task_lift_tick_to_ms(now_tick - s_lift_task.startup_start_tick) >
         LIFT_STARTUP_SENSOR_TIMEOUT_MS)) {
        s_lift_task.startup_home_pending = 0U;
        task_lift_enter_home_fault(CTRL_LIFT_FAULT_HOME_SENSOR_NOT_INIT);
        return;
    }
    if (task_lift_reference_sensors_are_stable() == 0U) {
        s_lift_task.startup_sensor_stable_count = 0U;
        return;
    }
    if (++s_lift_task.startup_sensor_stable_count < LIFT_STARTUP_SENSOR_STABLE_SAMPLES) {
        return;
    }
    task_lift_start_home(now_tick);
}

static void task_lift_abort_motion(void)
{
    s_lift_task.startup_home_pending = 0U;
    lift_abort_motion(&s_lift);
    control_arbitration_release(&s_lift_task.arbitration);

    if (s_lift.state == LIFT_STATE_FAULT) {
        task_lift_send_active_result(CTRL_RESULT_FAILED,
                                     s_lift_task.fault_reason);
    } else {
        task_lift_send_active_result(CTRL_RESULT_ABORTED,
                                     CTRL_LIFT_FAULT_NONE);
    }
}

static void task_lift_handle_stop(const lift_cmd_msg_t *msg)
{
    lift_result_report_t report = task_lift_make_result_report(msg);

    task_lift_abort_motion();
    report.result = CTRL_RESULT_COMPLETED;
    task_lift_send_result(&report);
}

static void task_lift_handle_home(const lift_cmd_msg_t *msg, uint32_t now_tick)
{
    lift_result_report_t report;

    if ((s_lift_task.startup_home_pending != 0U) ||
        (task_lift_reference_sensors_are_stable() == 0U) ||
        (s_lift.state == LIFT_STATE_HOMING) ||
        (s_lift.state == LIFT_STATE_MOVING)) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_BUSY);
        return;
    }
    if (control_arbitration_can_accept(&s_lift_task.arbitration,
                                       (control_source_e)msg->source) == 0U) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_BUSY);
        return;
    }

    task_lift_start_home(now_tick);
    if (s_lift.state == LIFT_STATE_HOMING) {
        task_lift_set_active_cmd(msg);
        task_lift_send_active_result(CTRL_RESULT_ACCEPTED,
                                     CTRL_LIFT_FAULT_NONE);
        control_arbitration_accept(&s_lift_task.arbitration,
                                   (control_source_e)msg->source,
                                   now_tick);
        return;
    }

    report = task_lift_make_result_report(msg);
    report.result = CTRL_RESULT_FAILED;
    report.fault_reason = s_lift_task.fault_reason;
    task_lift_send_result(&report);
}

static void task_lift_handle_move_z(const lift_cmd_msg_t *msg, uint32_t now_tick)
{
    uint8_t was_moving;

    if (s_lift.state == LIFT_STATE_FAULT) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_IN_FAULT);
        return;
    }
    if (s_lift.state == LIFT_STATE_HOMING) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_BUSY);
        return;
    }
    if (task_lift_can_move_z() == 0U) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_NOT_HOMED);
        return;
    }
    if (lift_target_z_is_valid(&s_lift, msg->z) == 0U) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_TARGET_OUT_OF_RANGE);
        return;
    }
    if (control_arbitration_can_accept(&s_lift_task.arbitration,
                                       (control_source_e)msg->source) == 0U) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_BUSY);
        return;
    }

    was_moving = (s_lift.state == LIFT_STATE_MOVING) ? 1U : 0U;
    if (lift_set_target_z(&s_lift, msg->z) == 0U) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_TARGET_OUT_OF_RANGE);
        return;
    }

    if (was_moving != 0U) {
        task_lift_send_active_result(CTRL_RESULT_SUPERSEDED,
                                     CTRL_LIFT_FAULT_NONE);
    }
    task_lift_set_active_cmd(msg);
    s_lift_task.fault_reason = CTRL_LIFT_FAULT_NONE;
    task_lift_send_active_result(CTRL_RESULT_ACCEPTED,
                                 CTRL_LIFT_FAULT_NONE);
    control_arbitration_accept(&s_lift_task.arbitration,
                               (control_source_e)msg->source,
                               now_tick);
}

static void task_lift_handle_clear_fault(const lift_cmd_msg_t *msg)
{
    lift_result_report_t report;

    s_lift_task.startup_home_pending = 0U;
    if (s_lift.state == LIFT_STATE_FAULT) {
        task_lift_send_active_result(CTRL_RESULT_FAILED,
                                     s_lift_task.fault_reason);
    } else {
        task_lift_send_active_result(CTRL_RESULT_ABORTED,
                                     CTRL_LIFT_FAULT_NONE);
    }

    task_lift_clear_fault_state();
    control_arbitration_release(&s_lift_task.arbitration);
    report = task_lift_make_result_report(msg);
    report.result = CTRL_RESULT_COMPLETED;
    task_lift_send_result(&report);
}

static void task_lift_handle_msg(const lift_cmd_msg_t *msg, uint32_t now_tick)
{
    if ((msg != 0) && arm_task_platform_locked() &&
        ((msg->type == LIFT_CMD_HOME) || (msg->type == LIFT_CMD_MOVE_Z))) {
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_BUSY);
        return;
    }
    if (msg == 0) {
        return;
    }

    switch (msg->type) {
    case LIFT_CMD_STOP:
        task_lift_handle_stop(msg);
        break;
    case LIFT_CMD_HOME:
        task_lift_handle_home(msg, now_tick);
        break;
    case LIFT_CMD_MOVE_Z:
        task_lift_handle_move_z(msg, now_tick);
        break;
    case LIFT_CMD_CLEAR_FAULT:
        task_lift_handle_clear_fault(msg);
        break;
    default:
        task_lift_reject_msg(msg, CTRL_LIFT_REJECT_UNKNOWN_CMD);
        break;
    }
}

static void task_lift_drain_queue(uint32_t now_tick)
{
    lift_cmd_msg_t msg;

    while (osMessageQueueGet(LiftCmdQueueHandle, &msg, 0U, 0U) == osOK) {
        task_lift_handle_msg(&msg, now_tick);
    }
}

static void task_lift_update_arbitration(uint32_t now_tick)
{
    if (control_arbitration_is_timeout(&s_lift_task.arbitration, now_tick,
                                       LIFT_CONTROL_TIMEOUT_MS) != 0U) {
        task_lift_enter_fault(CTRL_LIFT_FAULT_CONTROL_TIMEOUT);
    }

    if (lift_is_reached(&s_lift) != 0U) {
        control_arbitration_release(&s_lift_task.arbitration);
    }
}

static void task_lift_update_active_result(void)
{
    if (s_lift_task.active_cmd.valid == 0U) {
        return;
    }

    if (s_lift.state == LIFT_STATE_FAULT) {
        task_lift_send_active_result(CTRL_RESULT_FAILED,
                                     s_lift_task.fault_reason);
    } else if (lift_is_reached(&s_lift) != 0U) {
        task_lift_send_active_result(CTRL_RESULT_COMPLETED,
                                     CTRL_LIFT_FAULT_NONE);
    }
}

static void task_lift_update_home_timeout(uint32_t now_tick)
{
    if ((s_lift.state == LIFT_STATE_HOMING) &&
        ((uint32_t)(now_tick - s_lift_task.home_start_tick) > LIFT_HOME_TIMEOUT_MS)) {
        task_lift_enter_home_fault(CTRL_LIFT_FAULT_HOME_TIMEOUT);
    }
}

void StartLiftTask(void *argument)
{
    uint32_t now_tick;
    uint32_t now_ms;

    (void)argument;

    s_lift_task = (lift_task_context_t){.fault_reason = CTRL_LIFT_FAULT_NONE};
    control_arbitration_init(&s_lift_task.arbitration);
    lift_init(&s_lift);
    task_lift_init_reference_sensors();
    s_lift_task.startup_home_pending = 1U;
    s_lift_task.startup_start_tick = osKernelGetTickCount();

    for (;;) {
        now_tick = osKernelGetTickCount();
        now_ms = task_lift_tick_to_ms(now_tick);

        task_lift_drain_queue(now_tick);
        if (((s_lift.state == LIFT_STATE_HOMING) || (s_lift.state == LIFT_STATE_MOVING)) &&
            arm_task_platform_locked()) {
            task_lift_abort_motion();
        }
        task_lift_update_reference_sensors();
        task_lift_update_startup_home(now_tick);
        lift_update_home_search_limits(&s_lift,
                                       s_lift_bottom_sensor.level,
                                       s_lift_bottom_sensor.falling_edge,
                                       s_lift_top_sensor.level,
                                       s_lift_top_sensor.falling_edge);

        if (lift_is_motor_blocked(&s_lift) != 0U) {
            task_lift_enter_fault(CTRL_LIFT_FAULT_MOTOR_BLOCKED);
        } else {
            lift_update(&s_lift, LIFT_TASK_DT);
        }

        task_lift_process_reference_sensors(now_ms);
        task_lift_update_home_timeout(now_tick);
        task_lift_update_arbitration(now_tick);
        task_lift_update_active_result();
        task_lift_runtime_state_update();
        task_lift_send_status(now_ms);

        osDelayUntil(now_tick + LIFT_TASK_PERIOD_MS);
    }
}
