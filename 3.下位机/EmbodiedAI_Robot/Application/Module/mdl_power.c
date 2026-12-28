#include "mdl_power.h"

#include "mdl_power_config.h"

static power_state_e power_measure_state(uint8_t valid, uint16_t power_mv)
{
    if ((valid == 0U) || (power_mv < POWER_FAULT_THRESHOLD_MV)) {
        return POWER_STATE_FAULT;
    }
    if (power_mv < POWER_CRITICAL_THRESHOLD_MV) {
        return POWER_STATE_CRITICAL;
    }
    if (power_mv < POWER_LOW_THRESHOLD_MV) {
        return POWER_STATE_LOW;
    }
    return POWER_STATE_NORMAL;
}

void power_init(power_t *power)
{
    if (power == 0) {
        return;
    }

    power->state = (power_state_t){.power_state = POWER_STATE_NORMAL};
    power->pending_state = POWER_STATE_NORMAL;
    power->pending_elapsed_ms = 0U;
    if (power->voltage.init != 0) {
        power->voltage.init(power->voltage.ctx);
    }
}

void power_update(power_t *power, uint32_t dt_ms)
{
    power_state_e measured_state;

    if (power == 0) {
        return;
    }
    if (power->voltage.update != 0) {
        power->voltage.update(power->voltage.ctx);
    }
    power->state.voltage_valid = (power->voltage.is_valid != 0)
                                     ? power->voltage.is_valid(power->voltage.ctx)
                                     : 0U;
    power->state.power_mv = (power->voltage.get_power_mv != 0)
                                 ? power->voltage.get_power_mv(power->voltage.ctx)
                                 : 0U;
    measured_state = power_measure_state(power->state.voltage_valid,
                                        power->state.power_mv);

    if (measured_state == POWER_STATE_NORMAL) {
        power->state.power_state = POWER_STATE_NORMAL;
        power->pending_state = POWER_STATE_NORMAL;
        power->pending_elapsed_ms = 0U;
        return;
    }
    if (measured_state != power->pending_state) {
        power->pending_state = measured_state;
        power->pending_elapsed_ms = 0U;
    } else if (power->pending_elapsed_ms < POWER_STATE_CONFIRM_MS) {
        power->pending_elapsed_ms += dt_ms;
        if (power->pending_elapsed_ms > POWER_STATE_CONFIRM_MS) {
            power->pending_elapsed_ms = POWER_STATE_CONFIRM_MS;
        }
    }
    if (power->pending_elapsed_ms >= POWER_STATE_CONFIRM_MS) {
        power->state.power_state = measured_state;
    }
}

const power_state_t *power_get_state(const power_t *power)
{
    return (power != 0) ? &power->state : 0;
}
