#ifndef MISSION_H
#define MISSION_H

#include "ctrl.h"

/* One waypoint: position (m, world frame), yaw (rad) and how long to hold it once reached (s). */
typedef struct { float x, y, z, yaw, hold_s; } Waypoint;

/*
 * Walks through a list of waypoints. The setpoint does not jump to the next waypoint:
 * it is moved towards it at a limited speed (a crude trajectory generator, see T024),
 * and once it is there the waypoint is held for hold_s seconds.
 */
typedef struct {
    const Waypoint *wp;
    int   n;
    int   idx;        /* current waypoint */
    float hold_t;     /* time spent holding the current waypoint (s) */
} Mission;

/* take-off -> square with a climb and a yaw turn -> back -> landing (used by main.c and the viewer) */
extern const Waypoint demo_mission[];
extern const int      demo_mission_len;

void mission_init(Mission *m, const Waypoint *wp, int n);

/* Advance by dt: moves *sp towards the current waypoint.
 * Returns 1 once the last waypoint has been reached and held, 0 otherwise. */
int  mission_update(Mission *m, Setpoint *sp, float dt);

#endif
