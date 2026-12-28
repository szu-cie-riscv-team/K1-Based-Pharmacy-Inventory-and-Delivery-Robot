#include "mdl_lift.h"

#include "mdl_lift_config.h"

static void lift_set_velocity(lift_t *lift, float v);
static void lift_clear_reference_state(lift_t *lift);
static uint8_t lift_get_home_sensor_level(const lift_t *lift);
static void lift_prepare_home_search(lift_t *lift, uint8_t middle_level);
static void lift_reset_home_limit_latch(lift_home_limit_latch_t *latch,
                                        uint8_t sensor_level);
static uint8_t lift_home_limit_position_is_valid(const lift_t *lift,
                                                 float ref_z,
                                                 uint8_t initial_blocked,
                                                 uint8_t upper_limit);

static float lift_constrain(float value, float min, float max)
{
    if (value > max) {
        return max;
    }
    if (value < min) {
        return min;
    }
    return value;
}

static float lift_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

typedef enum {
    LIFT_CALIB_POINT_HOME_RISING = 0,
    LIFT_CALIB_POINT_HOME_FALLING,
} lift_calib_point_e;

static int32_t lift_z_to_encoder_count(float z)
{
    float count = z / (LIFT_M_PER_COUNT * LIFT_ENCODER_TO_Z_SIGN);

    return (count >= 0.0f) ? (int32_t)(count + 0.5f) : (int32_t)(count - 0.5f);
}

static int32_t lift_get_encoder_count(const lift_t *lift)
{
    if ((lift == 0) || (lift->motor.get_total_encoder_count == 0)) {
        return 0;
    }

    return lift->motor.get_total_encoder_count(lift->motor.ctx);
}

static float lift_get_calib_z(lift_calib_point_e point, float v)
{
    switch (point) {
    case LIFT_CALIB_POINT_HOME_RISING:
        if (v > 0.0f) {
            return LIFT_HOME_UP_RISING_Z_M;
        }
        if (v < 0.0f) {
            return LIFT_HOME_DOWN_RISING_Z_M;
        }
        return LIFT_HOME_UP_RISING_Z_M;

    case LIFT_CALIB_POINT_HOME_FALLING:
        if (v > 0.0f) {
            return LIFT_HOME_UP_FALLING_Z_M;
        }
        if (v < 0.0f) {
            return LIFT_HOME_DOWN_FALLING_Z_M;
        }
        return LIFT_HOME_UP_FALLING_Z_M;

    default:
        return LIFT_Z_UNHOMED_DEFAULT_M;
    }
}

static float lift_get_home_zone_width(float v)
{
    float rising_z = lift_get_calib_z(LIFT_CALIB_POINT_HOME_RISING, v);
    float falling_z = lift_get_calib_z(LIFT_CALIB_POINT_HOME_FALLING, v);

    return lift_absf(rising_z - falling_z);
}

static uint8_t lift_position_reference_is_near(const lift_t *lift, float ref_z)
{
    if (lift == 0) {
        return 0U;
    }

    return (lift_absf(lift->current_z - ref_z) <=
            LIFT_SENSOR_REF_MAX_ERROR_M)
               ? 1U
               : 0U;
}

static uint8_t lift_home_reference_is_near(const lift_t *lift,
                                           lift_calib_point_e point,
                                           float v)
{
    return lift_position_reference_is_near(lift, lift_get_calib_z(point, v));
}

static uint8_t lift_home_zone_width_is_valid(const lift_t *lift, float v)
{
    float measured_width;
    float expected_width;
    int32_t encoder_delta;

    if (lift == 0) {
        return 0U;
    }

    encoder_delta = lift_get_encoder_count(lift) - lift->home_entry_encoder_count;
    measured_width = lift_absf((float)encoder_delta * LIFT_M_PER_COUNT);
    expected_width = lift_get_home_zone_width(v);

    return (lift_absf(measured_width - expected_width) <=
            LIFT_HOME_SENSOR_ZONE_WIDTH_TOLERANCE_M)
               ? 1U
               : 0U;
}

static uint8_t lift_get_reference_z(const lift_t *lift,
                                    lift_ref_sensor_e sensor,
                                    lift_ref_edge_e edge,
                                    float *ref_z)
{
    if ((lift == 0) || (ref_z == 0)) {
        return 0U;
    }

    if (lift->target_v > 0.0f) {
        if ((sensor == LIFT_REF_SENSOR_MIDDLE) &&
            (edge == LIFT_REF_EDGE_RISING)) {
            *ref_z = LIFT_MIDDLE_UP_RISING_Z_M;
            return 1U;
        }
        if ((sensor == LIFT_REF_SENSOR_MIDDLE) &&
            (edge == LIFT_REF_EDGE_FALLING)) {
            *ref_z = LIFT_MIDDLE_UP_FALLING_Z_M;
            return 1U;
        }
        if ((sensor == LIFT_REF_SENSOR_TOP) &&
            (edge == LIFT_REF_EDGE_FALLING)) {
            *ref_z = LIFT_TOP_UP_FALLING_Z_M;
            return 1U;
        }
    } else if (lift->target_v < 0.0f) {
        if ((sensor == LIFT_REF_SENSOR_MIDDLE) &&
            (edge == LIFT_REF_EDGE_RISING)) {
            *ref_z = LIFT_MIDDLE_DOWN_RISING_Z_M;
            return 1U;
        }
        if ((sensor == LIFT_REF_SENSOR_MIDDLE) &&
            (edge == LIFT_REF_EDGE_FALLING)) {
            *ref_z = LIFT_MIDDLE_DOWN_FALLING_Z_M;
            return 1U;
        }
        if ((sensor == LIFT_REF_SENSOR_TOP) &&
            (edge == LIFT_REF_EDGE_RISING)) {
            *ref_z = LIFT_TOP_DOWN_RISING_Z_M;
            return 1U;
        }
    }

    return 0U;
}

static uint8_t lift_reference_edge_can_accept(lift_t *lift,
                                              lift_ref_sensor_e sensor,
                                              uint32_t now_ms)
{
    uint32_t *last_ms;

    if (sensor == LIFT_REF_SENSOR_MIDDLE) {
        last_ms = &lift->middle_last_ref_ms;
    } else if (sensor == LIFT_REF_SENSOR_TOP) {
        last_ms = &lift->top_last_ref_ms;
    } else {
        return 1U;
    }

    if ((*last_ms != 0U) &&
        ((uint32_t)(now_ms - *last_ms) < LIFT_REF_EDGE_LOCKOUT_MS)) {
        return 0U;
    }

    *last_ms = now_ms;
    return 1U;
}

static void lift_apply_defaults(lift_t *lift)
{
    if (lift->z_max == 0.0f) {
        lift->z_max = LIFT_Z_MAX_M;
    }
    lift->z_min = LIFT_Z_MIN_M;

    if (lift->max_v <= 0.0f) {
        lift->max_v = LIFT_MAX_V_MPS;
    }
    if (lift->reached_eps <= 0.0f) {
        lift->reached_eps = LIFT_REACHED_EPS_M;
    }

    /* PID gains and integral limits are provided by the application. */
    lift->position_pid.out_min = -lift->max_v;
    lift->position_pid.out_max = lift->max_v;
}

void lift_init(lift_t *lift)
{
    if (lift == 0) {
        return;
    }

    lift_apply_defaults(lift);

    if (lift->motor.init != 0) {
        lift->motor.init(lift->motor.ctx);
    }
    if (lift->motor.reset_total_encoder_count != 0) {
        lift->motor.reset_total_encoder_count(lift->motor.ctx, 0);
    }
    if (lift->home_sensor.init != 0) {
        lift->home_sensor.init(lift->home_sensor.ctx);
    }

    lift->current_z = LIFT_Z_UNHOMED_DEFAULT_M;
    lift->target_z = LIFT_Z_UNHOMED_DEFAULT_M;
    lift->target_v = 0.0f;
    lift->state = LIFT_STATE_IDLE;
    lift->is_homed = 0U;
    lift->position_reference_valid = 0U;
    lift->home_use_absolute_reference = 0U;
    lift->home_state = LIFT_HOME_STATE_IDLE;
    lift->home_entry_encoder_count = 0;
    lift->bottom_home_limit = (lift_home_limit_latch_t){0};
    lift->top_home_limit = (lift_home_limit_latch_t){0};
    lift_clear_reference_state(lift);
    lift_stop(lift);
}

uint8_t lift_target_z_is_valid(const lift_t *lift, float z)
{
    if (lift == 0) {
        return 0U;
    }

    return ((z >= lift->z_min) && (z <= lift->z_max)) ? 1U : 0U;
}

uint8_t lift_set_target_z(lift_t *lift, float z)
{
    if ((lift == 0) || (lift_target_z_is_valid(lift, z) == 0U)) {
        return 0U;
    }

    lift->target_z = z;
    position_pid_clear_out(&lift->position_pid);
    lift->state = LIFT_STATE_MOVING;
    return 1U;
}

void lift_start_home(lift_t *lift,
                     uint8_t bottom_sensor_level,
                     uint8_t top_sensor_level)
{
    uint8_t level;

    if (lift == 0) {
        return;
    }

    if ((lift->home_sensor.is_initialized == 0) ||
        (lift->home_sensor.is_initialized(lift->home_sensor.ctx) == 0U) ||
        (lift->home_sensor.get_level == 0) ||
        ((bottom_sensor_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL) &&
         (top_sensor_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL))) {
        lift_stop(lift);
        lift->home_state = LIFT_HOME_STATE_FAULT;
        lift->state = LIFT_STATE_FAULT;
        return;
    }

    lift_clear_reference_state(lift);
    level = lift->home_sensor.get_level(lift->home_sensor.ctx);
    lift->home_use_absolute_reference = lift->position_reference_valid;
    lift->is_homed = 0U;
    lift->home_entry_encoder_count = 0;
    lift_reset_home_limit_latch(&lift->bottom_home_limit, bottom_sensor_level);
    lift_reset_home_limit_latch(&lift->top_home_limit, top_sensor_level);
    position_pid_clear_out(&lift->position_pid);
    lift->state = LIFT_STATE_HOMING;
    if ((bottom_sensor_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL) &&
        (lift_home_limit_position_is_valid(lift, LIFT_BOTTOM_DOWN_FALLING_Z_M,
                                           1U, 0U) != 0U)) {
        /* A confirmed lower endpoint must not receive an initial down pulse. */
        lift_set_velocity(lift, LIFT_HOME_V_MPS);
    } else {
        lift_set_velocity(lift, -LIFT_HOME_V_MPS);
    }
    lift_prepare_home_search(lift, level);
}

static void lift_set_velocity(lift_t *lift, float v)
{
    float rpm;

    if (lift == 0) {
        return;
    }

    lift->target_v = lift_constrain(v, -lift->max_v, lift->max_v);
    rpm = lift->target_v * LIFT_RPM_PER_MPS * LIFT_V_TO_RPM_SIGN;

    if (lift->motor.set_rpm != 0) {
        lift->motor.set_rpm(lift->motor.ctx, rpm);
    }
}

void lift_stop(lift_t *lift)
{
    if (lift == 0) {
        return;
    }

    lift->target_v = 0.0f;
    position_pid_clear_out(&lift->position_pid);
    if (lift->motor.set_rpm != 0) {
        lift->motor.set_rpm(lift->motor.ctx, 0.0f);
    }
}

void lift_abort_motion(lift_t *lift)
{
    if (lift == 0) {
        return;
    }

    lift_stop(lift);
    if (lift->state != LIFT_STATE_FAULT) {
        lift->state = LIFT_STATE_IDLE;
    }
    if (lift->is_homed == 0U) {
        lift->home_state = LIFT_HOME_STATE_IDLE;
    }
}

static void lift_set_fault_state(lift_t *lift, uint8_t home_fault)
{
    if (lift == 0) {
        return;
    }

    lift_stop(lift);
    if (home_fault != 0U) {
        lift->home_state = LIFT_HOME_STATE_FAULT;
    }
    lift->state = LIFT_STATE_FAULT;
}

void lift_enter_fault(lift_t *lift)
{
    lift_set_fault_state(lift, 0U);
}

void lift_enter_home_fault(lift_t *lift)
{
    lift_set_fault_state(lift, 1U);
}

void lift_clear_fault(lift_t *lift)
{
    if (lift == 0) {
        return;
    }

    lift_stop(lift);
    if (lift->motor.clear_blocked != 0) {
        lift->motor.clear_blocked(lift->motor.ctx);
    }
    lift->is_homed = 0U;
    lift->position_reference_valid = 0U;
    lift->home_use_absolute_reference = 0U;
    lift->state = LIFT_STATE_IDLE;
    lift->home_state = LIFT_HOME_STATE_IDLE;
    lift->home_entry_encoder_count = 0;
    lift->bottom_home_limit = (lift_home_limit_latch_t){0};
    lift->top_home_limit = (lift_home_limit_latch_t){0};
    lift_clear_reference_state(lift);
}

static void lift_prepare_home_search(lift_t *lift, uint8_t middle_level)
{
    if (lift == 0) {
        return;
    }

    lift->home_entry_encoder_count = 0;
    if (lift->home_use_absolute_reference != 0U) {
        lift->home_state =
            (middle_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL)
                ? LIFT_HOME_STATE_WAIT_RISING_EDGE
                : LIFT_HOME_STATE_WAIT_FALLING_EDGE;
    } else {
        lift->home_state =
            (middle_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL)
                ? LIFT_HOME_STATE_CLEAR_MIDDLE
                : LIFT_HOME_STATE_WAIT_FALLING_EDGE;
    }
}

static void lift_reset_home_limit_latch(lift_home_limit_latch_t *latch,
                                        uint8_t sensor_level)
{
    if (latch == 0) {
        return;
    }

    latch->armed =
        (sensor_level == LIFT_HOME_SENSOR_CLEAR_LEVEL) ? 1U : 0U;
    latch->initial_blocked_pending =
        (sensor_level == LIFT_HOME_SENSOR_BLOCKED_LEVEL) ? 1U : 0U;
    latch->initial_blocked_count = 0U;
}

static uint8_t lift_take_home_limit_event(lift_home_limit_latch_t *latch,
                                          uint8_t sensor_level,
                                          uint8_t falling_edge,
                                          uint8_t direction_matches)
{
    uint8_t event_armed;

    if (latch == 0) {
        return 0U;
    }

    if (sensor_level == LIFT_HOME_SENSOR_CLEAR_LEVEL) {
        latch->armed = 1U;
        latch->initial_blocked_pending = 0U;
        latch->initial_blocked_count = 0U;
        return 0U;
    }

    if (falling_edge != 0U) {
        event_armed = latch->armed;
        latch->armed = 0U;
        latch->initial_blocked_pending = 0U;
        latch->initial_blocked_count = 0U;
        return ((direction_matches != 0U) && (event_armed != 0U)) ? 1U : 0U;
    }

    if ((direction_matches == 0U) ||
        (latch->initial_blocked_pending == 0U)) {
        return 0U;
    }

    if (latch->initial_blocked_count <
        LIFT_HOME_LIMIT_INITIAL_CONFIRM_SAMPLES) {
        latch->initial_blocked_count++;
    }
    if (latch->initial_blocked_count <
        LIFT_HOME_LIMIT_INITIAL_CONFIRM_SAMPLES) {
        return 0U;
    }

    latch->armed = 0U;
    latch->initial_blocked_pending = 0U;
    latch->initial_blocked_count = 0U;
    return 1U;
}

static uint8_t lift_home_limit_position_is_valid(const lift_t *lift,
                                                 float ref_z,
                                                 uint8_t initial_blocked,
                                                 uint8_t upper_limit)
{
    if (lift == 0) {
        return 0U;
    }
    if (lift->home_use_absolute_reference == 0U) {
        return 1U;
    }

    /* At startup a blocked endpoint can be beyond its entry edge, including
     * the normal lower work position. New edges still use a symmetric window. */
    if (initial_blocked != 0U) {
        return (upper_limit != 0U)
                   ? ((lift->current_z >= (ref_z - LIFT_SENSOR_REF_MAX_ERROR_M)) ? 1U : 0U)
                   : ((lift->current_z <= (ref_z + LIFT_SENSOR_REF_MAX_ERROR_M)) ? 1U : 0U);
    }
    return lift_position_reference_is_near(lift, ref_z);
}

void lift_update_home_search_limits(lift_t *lift,
                                    uint8_t bottom_sensor_level,
                                    uint8_t bottom_falling_edge,
                                    uint8_t top_sensor_level,
                                    uint8_t top_falling_edge)
{
    uint8_t moving_up;
    uint8_t moving_down;
    uint8_t bottom_event;
    uint8_t top_event;
    uint8_t bottom_initial_blocked;
    uint8_t top_initial_blocked;

    if ((lift == 0) || (lift->state != LIFT_STATE_HOMING)) {
        return;
    }

    moving_up = (lift->target_v > 0.0f) ? 1U : 0U;
    moving_down = (lift->target_v < 0.0f) ? 1U : 0U;
    bottom_initial_blocked = lift->bottom_home_limit.initial_blocked_pending;
    top_initial_blocked = lift->top_home_limit.initial_blocked_pending;
    bottom_event = lift_take_home_limit_event(&lift->bottom_home_limit,
                                              bottom_sensor_level,
                                              bottom_falling_edge,
                                              moving_down);
    top_event = lift_take_home_limit_event(&lift->top_home_limit,
                                           top_sensor_level,
                                           top_falling_edge,
                                           moving_up);

    if ((top_event != 0U) &&
        (lift_home_limit_position_is_valid(lift,
                                           LIFT_TOP_UP_FALLING_Z_M,
                                           top_initial_blocked, 1U) != 0U)) {
        lift_set_velocity(lift, -LIFT_HOME_V_MPS);
        lift_prepare_home_search(lift, lift_get_home_sensor_level(lift));
    } else if ((bottom_event != 0U) &&
               (lift_home_limit_position_is_valid(
                    lift, LIFT_BOTTOM_DOWN_FALLING_Z_M,
                    bottom_initial_blocked, 0U) != 0U)) {
        lift_set_velocity(lift, LIFT_HOME_V_MPS);
        lift_prepare_home_search(lift, lift_get_home_sensor_level(lift));
    }
}

static void lift_calibrate_position(lift_t *lift, float z)
{
    if (lift == 0) {
        return;
    }

    /* A measured position is independent of the allowed MOVE_Z target range. */
    if (lift->motor.reset_total_encoder_count != 0) {
        lift->motor.reset_total_encoder_count(lift->motor.ctx,
                                              lift_z_to_encoder_count(z));
    }

    lift->current_z = z;
    position_pid_clear_out(&lift->position_pid);
    lift->position_reference_valid = 1U;
}

static void lift_clear_reference_state(lift_t *lift)
{
    if (lift == 0) {
        return;
    }

    lift->middle_last_ref_ms = 0U;
    lift->top_last_ref_ms = 0U;
}

lift_ref_result_e lift_process_reference_event(lift_t *lift,
                                               lift_ref_sensor_e sensor,
                                               lift_ref_edge_e edge,
                                               uint32_t now_ms)
{
    float ref_z = 0.0f;
    float error;

    if (lift == 0) {
        return LIFT_REF_RESULT_IGNORED;
    }
    if ((lift->is_homed == 0U) || (lift->state != LIFT_STATE_MOVING)) {
        return LIFT_REF_RESULT_IGNORED;
    }
    if (lift_get_reference_z(lift, sensor, edge, &ref_z) == 0U) {
        return LIFT_REF_RESULT_IGNORED;
    }
    error = lift->current_z - ref_z;
    if (lift_absf(error) > LIFT_SENSOR_REF_MAX_ERROR_M) {
        return LIFT_REF_RESULT_OUT_OF_WINDOW;
    }
    if (lift_reference_edge_can_accept(lift, sensor, now_ms) == 0U) {
        return LIFT_REF_RESULT_IGNORED;
    }

    lift_calibrate_position(lift, ref_z);
    return LIFT_REF_RESULT_APPLIED;
}

static void lift_update_feedback(lift_t *lift)
{
    int32_t encoder_count = 0;

    if (lift->motor.get_total_encoder_count != 0) {
        encoder_count = lift->motor.get_total_encoder_count(lift->motor.ctx);
    }

    lift->current_z = (float)encoder_count * LIFT_M_PER_COUNT * LIFT_ENCODER_TO_Z_SIGN;
}

static void lift_apply_calib_point(lift_t *lift, lift_calib_point_e point,
                                   float v, uint8_t reset_target)
{
    float z = lift_get_calib_z(point, v);

    if (lift->motor.reset_total_encoder_count != 0) {
        lift->motor.reset_total_encoder_count(lift->motor.ctx,
                                              lift_z_to_encoder_count(z));
    }

    lift->current_z = z;
    if (reset_target != 0U) {
        lift->target_z = z;
    }
    position_pid_clear_out(&lift->position_pid);
    lift->is_homed = 1U;
    lift->position_reference_valid = 1U;
}

static void lift_finish_home(lift_t *lift, lift_calib_point_e point)
{
    float home_v = lift->target_v;

    lift_stop(lift);
    lift_apply_calib_point(lift, point, home_v, 1U);
    lift->target_v = 0.0f;
    lift->home_state = LIFT_HOME_STATE_DONE;
    lift->state = LIFT_STATE_REACHED;
}

static void lift_update_home(lift_t *lift)
{
    uint8_t rising_edge = 0U;
    uint8_t falling_edge = 0U;
    float home_v;

    if (lift->home_sensor.get_rising_edge != 0) {
        rising_edge = lift->home_sensor.get_rising_edge(lift->home_sensor.ctx);
    }
    if (lift->home_sensor.get_falling_edge != 0) {
        falling_edge = lift->home_sensor.get_falling_edge(lift->home_sensor.ctx);
    }

    home_v = lift->target_v;
    switch (lift->home_state) {
    case LIFT_HOME_STATE_CLEAR_MIDDLE:
        if (rising_edge != 0U) {
            lift_set_velocity(lift, -home_v);
            lift->home_state = LIFT_HOME_STATE_WAIT_FALLING_EDGE;
        }
        break;

    case LIFT_HOME_STATE_WAIT_FALLING_EDGE:
        if (falling_edge == 0U) {
            break;
        }
        if (lift->home_use_absolute_reference != 0U) {
            if (lift_home_reference_is_near(
                    lift, LIFT_CALIB_POINT_HOME_FALLING, home_v) != 0U) {
                lift_finish_home(lift, LIFT_CALIB_POINT_HOME_FALLING);
            }
        } else {
            lift->home_entry_encoder_count = lift_get_encoder_count(lift);
            lift->home_state = LIFT_HOME_STATE_WAIT_RISING_EDGE;
        }
        break;

    case LIFT_HOME_STATE_WAIT_RISING_EDGE:
        if (rising_edge == 0U) {
            break;
        }
        if (lift->home_use_absolute_reference != 0U) {
            if (lift_home_reference_is_near(
                    lift, LIFT_CALIB_POINT_HOME_RISING, home_v) != 0U) {
                lift_finish_home(lift, LIFT_CALIB_POINT_HOME_RISING);
            }
        } else if (lift_home_zone_width_is_valid(lift, home_v) != 0U) {
            lift_finish_home(lift, LIFT_CALIB_POINT_HOME_RISING);
        } else {
            lift->home_entry_encoder_count = 0;
            lift->home_state = LIFT_HOME_STATE_WAIT_FALLING_EDGE;
        }
        break;

    case LIFT_HOME_STATE_DONE:
    case LIFT_HOME_STATE_IDLE:
    case LIFT_HOME_STATE_FAULT:
    default:
        break;
    }
}

void lift_update(lift_t *lift, float dt)
{
    float error;
    float target_v;

    if (lift == 0) {
        return;
    }

    if (lift->motor.update != 0) {
        lift->motor.update(lift->motor.ctx, dt);
    }

    lift_update_feedback(lift);

    if (lift->state == LIFT_STATE_HOMING) {
        lift_update_home(lift);
        return;
    }

    if (lift->state != LIFT_STATE_MOVING) {
        return;
    }

    error = lift->target_z - lift->current_z;
    if (lift_absf(error) <= lift->reached_eps) {
        lift_stop(lift);
        lift->state = LIFT_STATE_REACHED;
        return;
    }

    lift->position_pid.target = lift->target_z;
    lift->position_pid.measure = lift->current_z;
    position_pid_ctrl(&lift->position_pid);
    target_v = lift_constrain(lift->position_pid.out, -lift->max_v, lift->max_v);
    if ((lift_absf(target_v) < LIFT_MIN_V_MPS) &&
        (lift_absf(error) > lift->reached_eps)) {
        target_v = (error > 0.0f) ? LIFT_MIN_V_MPS : -LIFT_MIN_V_MPS;
    }

    lift_set_velocity(lift, target_v);
}

uint8_t lift_is_reached(const lift_t *lift)
{
    return ((lift != 0) && (lift->state == LIFT_STATE_REACHED)) ? 1U : 0U;
}

uint8_t lift_is_homed(const lift_t *lift)
{
    return ((lift != 0) && (lift->is_homed != 0U)) ? 1U : 0U;
}

uint8_t lift_is_motor_blocked(const lift_t *lift)
{
    if ((lift == 0) || (lift->motor.is_blocked == 0)) {
        return 0U;
    }

    return lift->motor.is_blocked(lift->motor.ctx);
}

static uint8_t lift_get_home_sensor_level(const lift_t *lift)
{
    if ((lift == 0) || (lift->home_sensor.get_level == 0)) {
        return 0U;
    }

    return lift->home_sensor.get_level(lift->home_sensor.ctx);
}
