#include "fusion.h"

#include <math.h>
#include "aim_config.h"

#define DEG2RAD 0.017453292519943295f

static inline float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void cross3(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline float norm3(const float v[3])
{
    return sqrtf(dot3(v, v));
}

static bool normalise3(float v[3])
{
    float n = norm3(v);
    if (n < 1e-6f) {
        return false;
    }
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
    return true;
}

void fusion_init(aim_fusion_t *f, const float forward[3])
{
    f->forward[0] = forward[0];
    f->forward[1] = forward[1];
    f->forward[2] = forward[2];
    if (!normalise3(f->forward)) {
        f->forward[0] = 1.0f;
        f->forward[1] = f->forward[2] = 0.0f;
    }
    f->up[0] = f->up[1] = 0.0f;
    f->up[2] = 1.0f;
    f->right[0] = f->right[2] = 0.0f;
    f->right[1] = -1.0f;
    f->initialised = false;
}

void fusion_update(aim_fusion_t *f, const float acc[3], const float gyro[3],
                   float dt, float *yaw_dps, float *pitch_dps)
{
    float acc_n = norm3(acc);

    /* First sample: take "up" straight from the accelerometer. */
    if (!f->initialised) {
        if (acc_n > 0.5f) {
            f->up[0] = acc[0] / acc_n;
            f->up[1] = acc[1] / acc_n;
            f->up[2] = acc[2] / acc_n;
            f->initialised = true;
        }
        *yaw_dps = 0.0f;
        *pitch_dps = 0.0f;
        return;
    }

    /* Predict: a world-fixed vector seen from a rotating body turns the
     * other way: d(up)/dt = up x omega. */
    float w[3] = { gyro[0] * DEG2RAD, gyro[1] * DEG2RAD, gyro[2] * DEG2RAD };
    float d[3];
    cross3(f->up, w, d);
    f->up[0] += d[0] * dt;
    f->up[1] += d[1] * dt;
    f->up[2] += d[2] * dt;

    /* Correct towards the accelerometer, but only when it is measuring
     * mostly gravity (not while the hand is being swung around). */
    if (fabsf(acc_n - 1.0f) < 0.15f) {
        float k = AIM_FUSION_GAIN;
        for (int i = 0; i < 3; i++) {
            f->up[i] += k * (acc[i] / acc_n - f->up[i]);
        }
    }
    normalise3(f->up);

    /* Horizontal part of the pointing direction. If the hand points almost
     * straight up/down it is undefined, so keep the previous right axis. */
    float fh[3];
    float fu = dot3(f->forward, f->up);
    for (int i = 0; i < 3; i++) {
        fh[i] = f->forward[i] - fu * f->up[i];
    }
    if (norm3(fh) > 0.3f && normalise3(fh)) {
        cross3(fh, f->up, f->right); /* forward x up = right */
        normalise3(f->right);
    }

    *yaw_dps = dot3(gyro, f->up);      /* + = turning left */
    *pitch_dps = dot3(gyro, f->right); /* + = nose up      */
}
