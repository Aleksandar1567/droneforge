#ifndef FILTER_H
#define FILTER_H

#include "vec3.h"

/* ---- 1st order low-pass ---- */
typedef struct { float alpha, y; int init; } Lpf;
void  lpf_init(Lpf *f, float cutoff_hz, float sample_hz);
float lpf_update(Lpf *f, float x);

/*
 * Gravity direction measured in the body frame -> roll/pitch (radians).
 * Convention: body x forward, y left, z up; positive pitch = nose down.
 * For a static craft the accel vector is [-sin(pitch), cos(pitch)sin(roll), cos(pitch)cos(roll)].
 */
void accel_to_roll_pitch(Vec3 accel, float *roll, float *pitch);

/* ---- complementary filter: gyro for the short term, accel for the long term ---- */
typedef struct { float k, roll, pitch; int init; } CompFilter;
void comp_init(CompFilter *c, float k);
void comp_update(CompFilter *c, Vec3 gyro, Vec3 accel, float dt);

#endif
