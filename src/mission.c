#include "mission.h"

const Waypoint demo_mission[] = {
    { 0, 0, 5, 0.0f, 4 },    /* take off */
    { 6, 0, 5, 0.0f, 3 },
    { 6, 6, 8, 0.0f, 3 },
    { 0, 6, 8, 1.0f, 3 },    /* also turns the nose */
    { 0, 0, 5, 0.0f, 3 },
    { 0, 0, 0, 0.0f, 3 },    /* land */
};
const int demo_mission_len = (int)(sizeof demo_mission / sizeof demo_mission[0]);

/* maximum speed at which the setpoint moves */
#define SP_SPEED_XY   2.0f   /* m/s   */
#define SP_SPEED_Z    1.5f   /* m/s   */
#define SP_SPEED_YAW  0.5f   /* rad/s */

/* move cur towards target by at most max_step */
static float approach(float cur, float target, float max_step) {
    float d = target - cur;
    return d > max_step ? cur + max_step : (d < -max_step ? cur - max_step : target);
}

void mission_init(Mission *m, const Waypoint *wp, int n) {
    m->wp = wp;
    m->n = n;
    m->idx = 0;
    m->hold_t = 0.0f;
}

int mission_update(Mission *m, Setpoint *sp, float dt) {
    const Waypoint *w = &m->wp[m->idx];
    sp->x   = approach(sp->x,   w->x,   SP_SPEED_XY  * dt);
    sp->y   = approach(sp->y,   w->y,   SP_SPEED_XY  * dt);
    sp->z   = approach(sp->z,   w->z,   SP_SPEED_Z   * dt);
    sp->yaw = approach(sp->yaw, w->yaw, SP_SPEED_YAW * dt);

    if (sp->x == w->x && sp->y == w->y && sp->z == w->z && sp->yaw == w->yaw) {
        m->hold_t += dt;
        if (m->hold_t >= w->hold_s) {
            if (m->idx == m->n - 1) return 1;
            m->idx++;
            m->hold_t = 0.0f;
        }
    }
    return 0;
}
