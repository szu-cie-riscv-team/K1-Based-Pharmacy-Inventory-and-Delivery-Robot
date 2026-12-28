#ifndef _TASK_LIFT_H_
#define _TASK_LIFT_H_

#include "cmsis_os.h"
#include <stdint.h>

typedef enum {
    LIFT_CMD_STOP = 0x00,
    LIFT_CMD_HOME = 0x01,
    LIFT_CMD_MOVE_Z = 0x02,
    LIFT_CMD_CLEAR_FAULT = 0x03,
} lift_cmd_type_e;

typedef struct {
    uint8_t type;
    uint8_t source;
    uint8_t seq;
    uint8_t reserved;
    float z;
    uint32_t tick;
} lift_cmd_msg_t;

typedef char lift_cmd_msg_size_check[(sizeof(lift_cmd_msg_t) == 12U) ? 1 : -1];

typedef struct {
    float current_z;
    float target_z;
    uint8_t is_homed;
    uint8_t is_busy;
    uint8_t has_fault;
    uint8_t last_cmd_seq;
    uint8_t last_cmd_type;
    uint8_t last_cmd_source;
    uint8_t last_cmd_result;
} lift_runtime_state_t;

extern osMessageQueueId_t LiftCmdQueueHandle;

void lift_task_get_runtime_state(lift_runtime_state_t *state);
void StartLiftTask(void *argument);

#endif /* _TASK_LIFT_H_ */
