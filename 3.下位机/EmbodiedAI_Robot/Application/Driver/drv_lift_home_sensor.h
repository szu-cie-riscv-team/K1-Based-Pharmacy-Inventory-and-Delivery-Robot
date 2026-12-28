#ifndef _DRV_LIFT_HOME_SENSOR_H_
#define _DRV_LIFT_HOME_SENSOR_H_

#include <stdint.h>

typedef struct {
    const void *ctx;
    uint8_t (*init)(const void *ctx);
    uint8_t (*get_level)(const void *ctx);
} lift_home_sensor_driver_t;

extern const lift_home_sensor_driver_t lift_bottom_sensor_driver;
extern const lift_home_sensor_driver_t lift_middle_sensor_driver;
extern const lift_home_sensor_driver_t lift_top_sensor_driver;

#endif /* _DRV_LIFT_HOME_SENSOR_H_ */
