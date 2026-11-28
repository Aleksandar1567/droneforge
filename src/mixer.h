#ifndef MIXER_H
#define MIXER_H

/*
 * Quad-X mixer. Top view, x forward, y left:
 *
 *        front
 *    M3(CCW?)  M0
 *        \  /
 *        /  \
 *    M2        M1        (M0 front-right, M1 rear-right, M2 rear-left, M3 front-left)
 *        rear
 *
 * Inputs : thr in [0,1]; roll/pitch/yaw are normalized torque commands (about [-1,1]).
 *   +roll  -> more thrust on the LEFT  motors (M2,M3)   -> right side goes down
 *   +pitch -> more thrust on the REAR  motors (M1,M2)   -> nose goes down
 *   +yaw   -> more thrust on M1,M3 (the other pair spins the opposite way)
 * Outputs: 4 motor commands in [0,1]. If the demand does not fit, the roll/pitch/yaw
 * authority is scaled down first and then the whole set is shifted (throttle gives way).
 */
void mixer_quad_x(float thr, float roll, float pitch, float yaw, float out[4]);

#endif
