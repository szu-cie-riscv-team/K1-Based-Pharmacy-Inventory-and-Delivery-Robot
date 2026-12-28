#ifndef _TASK_POWER_H_
#define _TASK_POWER_H_

#include "mdl_power.h"

typedef struct {
    uint32_t tick_ms;
    power_state_t runtime;
} power_state_snapshot_t;

extern volatile power_state_snapshot_t g_power_state;

void StartPowerTask(void *argument);

#endif /* _TASK_POWER_H_ */
