/*
 * Gravity-referenced pointing.
 *
 * A complementary filter tracks the "up" direction in the sensor frame
 * (gyro for fast changes, accelerometer to remove drift). Rotation is then
 * measured around two world-aligned axes instead of the sensor's own axes:
 *
 *   yaw   = rotation around "up"                 -> cursor left/right
 *   pitch = rotation around the horizontal axis  -> cursor up/down
 *           perpendicular to where you point
 *
 * So rolling the wrist/forearm doesn't turn horizontal moves into diagonal
 * ones, which is what happens when raw gyro axes are mapped to X/Y.
 */
#pragma once

#include <stdbool.h>

typedef struct {
    float up[3];       /* unit "up" vector in the sensor frame          */
    float forward[3];  /* sensor axis that points along the fingers     */
    float right[3];    /* last valid horizontal right axis              */
    bool  initialised;
} aim_fusion_t;

void fusion_init(aim_fusion_t *f, const float forward[3]);

/*
 * acc  : accelerometer in g
 * gyro : bias-corrected gyro in deg/s
 * dt   : seconds since last update
 * yaw_dps / pitch_dps : outputs, deg/s (positive = turning left / nose up)
 */
void fusion_update(aim_fusion_t *f, const float acc[3], const float gyro[3],
                   float dt, float *yaw_dps, float *pitch_dps);
