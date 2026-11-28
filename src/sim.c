#include "sim.h"

#include <string.h>

static float randu(Sim *sim) {           /* xorshift32 -> uniform [0,1) */
    uint32_t x = sim->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sim->rng = x;
    return (float)(x >> 8) / 16777216.0f;
}

float sim_randn(Sim *sim) {              /* sum of 12 uniforms - 6 ~ N(0,1) */
    float s = 0.0f;
    for (int i = 0; i < 12; i++) s += randu(sim);
    return s - 6.0f;
}

void sim_init(Sim *sim, uint32_t seed) {
    memset(sim, 0, sizeof *sim);
    sim->p.mass = 1.0f;
    sim->p.max_thrust = 6.0f;
    sim->p.arm = 0.10f;
    sim->p.ixx = sim->p.iyy = 0.010f;
    sim->p.izz = 0.020f;
    sim->p.yaw_coeff = 0.02f;
    sim->p.drag = 0.10f;
    sim->p.motor_tau = 0.03f;
    sim->s.on_ground = 1;
    sim->rng = seed ? seed : 1u;
}

float sim_hover_throttle(const QuadParams *p) {
    return p->mass * GRAVITY / (4.0f * p->max_thrust);
}

void sim_step(Sim *sim, const float cmd[4], float dt) {
    const QuadParams *p = &sim->p;
    QuadState *s = &sim->s;

    /* motors: first-order lag, thrust per motor */
    float F[4], ftot = 0.0f;
    float k = dt / p->motor_tau;
    if (k > 1.0f) k = 1.0f;
    for (int i = 0; i < 4; i++) {
        s->motor[i] += (clampf(cmd[i], 0.0f, 1.0f) - s->motor[i]) * k;
        F[i] = p->max_thrust * s->motor[i];
        ftot += F[i];
    }

    /* torques: M0(+d,-d) M1(-d,-d) M2(-d,+d) M3(+d,+d) */
    float d = p->arm;
    float tx = d * (-F[0] - F[1] + F[2] + F[3]);
    float ty = d * (-F[0] + F[1] + F[2] - F[3]);
    float tz = p->yaw_coeff * (-F[0] + F[1] - F[2] + F[3]);

    s->rates.x += tx / p->ixx * dt;
    s->rates.y += ty / p->iyy * dt;
    s->rates.z += tz / p->izz * dt;
    s->att = v3_add(s->att, v3_scale(s->rates, dt));

    /* thrust direction in the world = third column of R = Rz*Ry*Rx */
    float cr = cosf(s->att.x), sr = sinf(s->att.x);
    float cp = cosf(s->att.y), sp = sinf(s->att.y);
    float cy = cosf(s->att.z), sy = sinf(s->att.z);
    Vec3 up = v3(cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr);

    Vec3 force = v3_scale(up, ftot);
    force = v3_add(force, sim->ext_force);
    force = v3_sub(force, v3_scale(s->vel, p->drag));
    Vec3 acc = v3_scale(force, 1.0f / p->mass);
    acc.z -= GRAVITY;

    s->vel = v3_add(s->vel, v3_scale(acc, dt));      /* semi-implicit Euler */
    s->pos = v3_add(s->pos, v3_scale(s->vel, dt));

    /* ground contact */
    s->on_ground = 0;
    if (s->pos.z <= 0.0f) {
        s->pos.z = 0.0f;
        if (s->vel.z < 0.0f) s->vel.z = 0.0f;
        if (acc.z <= 0.0f) {                         /* not lifting off: sit still */
            s->on_ground = 1;
            s->vel = v3(0, 0, 0);
            s->rates = v3(0, 0, 0);
            s->att.x = s->att.y = 0.0f;
        }
    }
}

void sim_imu(Sim *sim, Vec3 *gyro, Vec3 *accel) {
    const QuadState *s = &sim->s;
    *gyro = v3(s->rates.x + sim->gyro_bias.x + sim->gyro_noise * sim_randn(sim),
               s->rates.y + sim->gyro_bias.y + sim->gyro_noise * sim_randn(sim),
               s->rates.z + sim->gyro_bias.z + sim->gyro_noise * sim_randn(sim));

    /* Idealised accelerometer: pure gravity direction (R^T * e_z). A real one also feels
     * linear acceleration - that is why people use Mahony/Madgwick/EKF. (TASKS.md B-section) */
    float cr = cosf(s->att.x), sr = sinf(s->att.x);
    float cp = cosf(s->att.y), sp = sinf(s->att.y);
    *accel = v3(-sp + sim->accel_noise * sim_randn(sim),
                cp * sr + sim->accel_noise * sim_randn(sim),
                cp * cr + sim->accel_noise * sim_randn(sim));
}
