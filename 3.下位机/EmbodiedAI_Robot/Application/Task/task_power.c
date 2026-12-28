#include "task_power.h"

#include "cmsis_os.h"
#include "dev_power_voltage.h"
#include "drv_power_voltage.h"
#include "mdl_control_protocol.h"
#include "mdl_power_config.h"
#include "task_telemetry.h"

static power_voltage_device_t s_power_voltage = {
    .adc_ref_mv = POWER_ADC_REF_MV,
    .adc_max_raw = POWER_ADC_MAX_RAW,
    .adc_sample_count = POWER_ADC_SAMPLE_COUNT,
    .voltage_scale_num = POWER_VOLTAGE_SCALE_NUM,
    .voltage_scale_den = POWER_VOLTAGE_SCALE_DEN,
    .voltage_cal_num = POWER_VOLTAGE_CAL_NUM,
    .voltage_cal_den = POWER_VOLTAGE_CAL_DEN,
    .filter_shift = POWER_VOLTAGE_FILTER_SHIFT,
    .driver = &power_voltage_driver,
};

static power_t s_power = {
    .voltage = {
        .ctx = &s_power_voltage,
        .init = power_voltage_init,
        .update = power_voltage_update,
        .is_valid = power_voltage_is_valid,
        .get_power_mv = power_voltage_get_power_mv,
    },
};

static uint32_t s_status_last_tick;
volatile power_state_snapshot_t g_power_state;

static uint32_t task_power_tick_to_ms(uint32_t tick)
{
    uint32_t frequency = osKernelGetTickFreq();
    return (frequency == 0U) ? tick
                             : (uint32_t)(((uint64_t)tick * 1000ULL) / frequency);
}

static void task_power_send_status(uint32_t now_tick)
{
    ctrl_power_status_payload_t payload = {0};
    const power_state_t *state = power_get_state(&s_power);

    if ((uint32_t)(now_tick - s_status_last_tick) < POWER_STATUS_PERIOD_MS) {
        return;
    }
    s_status_last_tick = now_tick;
    payload.tick_ms = task_power_tick_to_ms(now_tick);
    payload.voltage_valid = state->voltage_valid;
    payload.power_state = (uint8_t)state->power_state;
    payload.power_mv = state->power_mv;
    (void)telemetry_submit_status(CTRL_TARGET_POWER, CTRL_POWER_RPT_STATUS,
                                  (const uint8_t *)&payload,
                                  (uint8_t)sizeof(payload));
}

void StartPowerTask(void *argument)
{
    uint32_t now_tick;

    (void)argument;
    power_init(&s_power);
    s_status_last_tick = osKernelGetTickCount() -
                         (POWER_STATUS_PERIOD_MS - POWER_STATUS_PHASE_MS);

    for (;;) {
        now_tick = osKernelGetTickCount();
        power_update(&s_power, POWER_TASK_PERIOD_MS);
        g_power_state.tick_ms = task_power_tick_to_ms(now_tick);
        g_power_state.runtime = *power_get_state(&s_power);
        task_power_send_status(now_tick);
        osDelayUntil(now_tick + POWER_TASK_PERIOD_MS);
    }
}
