#ifndef _MDL_POWER_H_
#define _MDL_POWER_H_

#include <stdint.h>

typedef enum {
    POWER_STATE_NORMAL = 0,
    POWER_STATE_LOW,
    POWER_STATE_CRITICAL,
    POWER_STATE_FAULT,
} power_state_e;

typedef struct {
    void *ctx;
    void (*init)(void *ctx);
    void (*update)(void *ctx);
    uint8_t (*is_valid)(void *ctx);
    uint16_t (*get_power_mv)(void *ctx);
} power_voltage_t;

typedef struct {
    uint8_t voltage_valid;
    power_state_e power_state;
    uint16_t power_mv;
} power_state_t;

typedef struct {
    power_voltage_t voltage;
    power_state_t state;
    power_state_e pending_state;
    uint32_t pending_elapsed_ms;
} power_t;

void power_init(power_t *power);
void power_update(power_t *power, uint32_t dt_ms);
const power_state_t *power_get_state(const power_t *power);

#endif /* _MDL_POWER_H_ */
