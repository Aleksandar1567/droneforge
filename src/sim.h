#ifndef SIM_H
#define SIM_H

#include <stdint.h>
#include "vec3.h"

/*
 * Simplified quadrotor simulator.
 *  World: x, y horizontal, z UP. Body: x forward, y left, z up.
 *  Attitude = Euler angles (roll about x, pitch about y, yaw about z), rotation R = Rz*Ry*Rx.
 *  Positive roll  = right side down (flies to the right).
 *  Positive pitch = nose down       (flies forward).
 *  Simplifications: small-angle (body rates == Euler rates), no gyroscopic coupling,
 *  first-order motor lag, linear drag. Good enough for control work; see TASKS.md for upgrades.
 */
typedef struct {
    float mass;          /* kg */
    float max_thrust;    /* N per motor */
    float arm;           /* m, motor offset along each axis (motors sit at (+-arm, +-arm)) */
    float ixx, iyy, izz; /* kg m^2 */
    float yaw_coeff;     /* N m of yaw torque per N of thrust */
    float drag;          /* N s / m (linear) */
    float motor_tau;     /* s, motor response time constant */
} QuadParams;

typedef struct {
    Vec3  pos, vel;      /* world frame */
    Vec3  att;           /* roll, pitch, yaw (rad) */
    Vec3  rates;         /* body rates p, q, r (rad/s) */
    float motor[4];      /* actual motor output 0..1 (after lag) */
    int   on_ground;
} QuadState;

typedef struct {
    QuadParams p;
    QuadState  s;
    Vec3       ext_force;   /* constant external force in world frame, e.g. wind (N) */
    Vec3       gyro_bias;   /* rad/s */
    float      gyro_noise;  /* rad/s, sigma */
    float      accel_noise; /* g, sigma */
    uint32_t   rng;
} Sim;

void  sim_init(Sim *sim, uint32_t seed);
void  sim_step(Sim *sim, const float cmd[4], float dt);
void  sim_imu(Sim *sim, Vec3 *gyro, Vec3 *accel);   /* noisy gyro (rad/s) + gravity dir (g) in body frame */
float sim_hover_throttle(const QuadParams *p);
float sim_randn(Sim *sim);                          /* ~N(0,1) */

#endif
