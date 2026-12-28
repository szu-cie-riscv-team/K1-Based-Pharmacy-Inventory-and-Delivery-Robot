#ifndef _MDL_LIFT_CONFIG_H_
#define _MDL_LIFT_CONFIG_H_

#include <stdint.h>

/* Mechanical constants: measured or mechanically defined. */
/*
 * Default z used before homing has established a calibrated position.
 * This is not the final HOME position. HOME completion calibrates the lift
 * to the middle sensor edge position depending on the detected sensor edge.
 */
#define LIFT_Z_UNHOMED_DEFAULT_M (0.0f)
/* The fixed reference plane is 0.222 m above the chassis origin. The measured
 * lower platform position, 0.074 m above that plane, defines lift travel z = 0.
 * current_z / target_z and all sensor *_Z_M constants use this travel frame. */
#define LIFT_REFERENCE_BASE_Z_M (0.222f)
#define LIFT_ZERO_HEIGHT_M (0.074f)
#define LIFT_ZERO_BASE_Z_M (LIFT_REFERENCE_BASE_Z_M + LIFT_ZERO_HEIGHT_M)
/* Lower target leaves 5 mm above zero. Upper target is provisional for testing;
 * clearance to the mechanical top has not been measured. */
#define LIFT_Z_MIN_M (0.005f)
#define LIFT_Z_MAX_M (0.495f)

#define LIFT_TRAVEL_PER_ROUND_M (0.04f)
#define LIFT_TRAVEL_CALIBRATION_SCALE (1.0f)
#define LIFT_EFFECTIVE_TRAVEL_PER_ROUND_M \
    (LIFT_TRAVEL_PER_ROUND_M * LIFT_TRAVEL_CALIBRATION_SCALE)
#define LIFT_ENCODER_COUNT_PER_ROUND (1584U)

#define LIFT_M_PER_COUNT \
    (LIFT_EFFECTIVE_TRAVEL_PER_ROUND_M / (float)LIFT_ENCODER_COUNT_PER_ROUND)
#define LIFT_RPM_PER_MPS (60.0f / LIFT_EFFECTIVE_TRAVEL_PER_ROUND_M)

/* Positive motor rpm and encoder count both move the lift downward. */
#define LIFT_ENCODER_TO_Z_SIGN (-1.0f)
#define LIFT_V_TO_RPM_SIGN (-1.0f)

/* Control parameters: conservative initial values, tune by test. */
#define LIFT_MAX_V_MPS (0.08f)
#define LIFT_MIN_V_MPS (0.003f)
#define LIFT_REACHED_EPS_M (0.002f)

#define LIFT_HOME_V_MPS (LIFT_MAX_V_MPS)
#define LIFT_HOME_MAX_TRAVEL_M (0.45f)
#define LIFT_HOME_TIMEOUT_MARGIN_MS (5000U)
#define LIFT_HOME_TIMEOUT_MS                                            \
    ((uint32_t)((LIFT_HOME_MAX_TRAVEL_M / LIFT_HOME_V_MPS) * 1000.0f) + \
     LIFT_HOME_TIMEOUT_MARGIN_MS)
#define LIFT_HOME_SENSOR_BLOCKED_LEVEL (0U)
#define LIFT_HOME_SENSOR_CLEAR_LEVEL (1U)

/*
 * HOME uses the middle sensor edge as the calibrated position. These values
 * are lift travel: measured platform height minus LIFT_ZERO_HEIGHT_M.
 * After HOME succeeds, current_z and target_z are set to one of these values,
 * not to LIFT_Z_UNHOMED_DEFAULT_M.
 */
#define LIFT_HOME_UP_RISING_Z_M (LIFT_MIDDLE_UP_RISING_Z_M)
#define LIFT_HOME_UP_FALLING_Z_M (LIFT_MIDDLE_UP_FALLING_Z_M)
#define LIFT_HOME_DOWN_RISING_Z_M (LIFT_MIDDLE_DOWN_RISING_Z_M)
#define LIFT_HOME_DOWN_FALLING_Z_M (LIFT_MIDDLE_DOWN_FALLING_Z_M)

/* Reference points from 0.开发文档/下位机/spec/lift_calibration.md, in lift travel z.
 * HOME derives its direction-specific zone width from the middle edge pair. */
#define LIFT_SENSOR_REF_MAX_ERROR_M (0.030f)
#define LIFT_HOME_SENSOR_ZONE_WIDTH_TOLERANCE_M (0.015f)
#define LIFT_HOME_LIMIT_INITIAL_CONFIRM_SAMPLES (3U)
#define LIFT_REF_EDGE_LOCKOUT_MS (300U)

#define LIFT_BOTTOM_DOWN_FALLING_Z_M (0.081f)
#define LIFT_BOTTOM_UP_RISING_Z_M (0.086f)
#define LIFT_MIDDLE_UP_RISING_Z_M (0.333f)
#define LIFT_MIDDLE_UP_FALLING_Z_M (0.249f)
#define LIFT_MIDDLE_DOWN_RISING_Z_M (0.242f)
#define LIFT_MIDDLE_DOWN_FALLING_Z_M (0.328f)

/* Top sensor reference points are physical calibration values, independent of
 * the normal MOVE_Z software limit. */
#define LIFT_TOP_UP_FALLING_Z_M (0.493f)
#define LIFT_TOP_DOWN_RISING_Z_M (0.486f)

#endif /* _MDL_LIFT_CONFIG_H_ */
