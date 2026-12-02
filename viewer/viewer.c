/*
 * droneforge 3D viewer: runs the same sim.c + ctrl.c as main.c, but in real time,
 * draws the quad with raylib and lets you move the setpoint with the keyboard.
 *
 *   ./build/viewer                          interactive window (press H for the keys)
 *   ./build/viewer --shot out.png [sec]     fly the demo mission for <sec> s, save one frame, exit
 *   ./build/viewer --frames dir [sec]       same, but save a frame every 0.1 s (for tools/make_gif.sh)
 *
 * Coordinates: the simulator uses x forward, y left, z UP; raylib uses y UP.
 * Every point goes through to_rl() right before it is drawn.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raylib.h"

#include "ctrl.h"
#include "mission.h"
#include "sim.h"

#define DT            0.001f   /* physics + controller step (s), same as main.c */
#define VIS_SCALE     2.5f     /* the quad is drawn 2.5x larger than the physical model so it stays visible */
#define PROP_R        (0.085f * VIS_SCALE)
#define TRAIL_LEN     4000     /* trail points, one every TRAIL_EVERY steps -> 40 s of trail */
#define TRAIL_EVERY   10

/* how fast the keys move the setpoint */
#define KEY_SPEED_XY  2.0f     /* m/s   */
#define KEY_SPEED_Z   1.0f     /* m/s   */
#define KEY_SPEED_YAW 1.0f     /* rad/s */

typedef enum { MODE_MANUAL, MODE_MISSION } Mode;

typedef struct {
    Sim        sim;
    Controller ctrl;
    Setpoint   sp;
    Mission    mission;
    Mode       mode;
    float      motors[4];      /* last motor commands from the controller */
    double     t;              /* simulated time (s) */
    float      backlog;        /* real time that still has to be simulated (s) */
    float      time_scale;
    int        paused, wind, motor_dead, show_help;
    long       steps;

    Vec3       trail[TRAIL_LEN];   /* ring buffer of past positions */
    int        trail_n, trail_head;

    /* the camera orbits the quad; in chase mode the orbit also turns with the quad's yaw */
    Camera3D   cam;
    int        chase;
    float      cam_yaw, cam_az, cam_el, cam_dist;
    Vec3       cam_target;
} App;

/* ------------------------------------------------------------------ helpers */

/* simulator frame (z up) -> raylib frame (y up). It is a pure rotation, so nothing gets mirrored. */
static Vector3 to_rl(Vec3 v) { return (Vector3){ v.x, v.z, -v.y }; }

/* body frame -> world frame with R = Rz(yaw) * Ry(pitch) * Rx(roll), like sim.c (T004 turns this into a Mat3) */
static Vec3 body_to_world(Vec3 att, Vec3 b) {
    float cr = cosf(att.x), sr = sinf(att.x);
    float cp = cosf(att.y), sp = sinf(att.y);
    float cy = cosf(att.z), sy = sinf(att.z);
    return v3(cy * cp * b.x + (cy * sp * sr - sy * cr) * b.y + (cy * sp * cr + sy * sr) * b.z,
              sy * cp * b.x + (sy * sp * sr + cy * cr) * b.y + (sy * sp * cr - cy * sr) * b.z,
              -sp * b.x     + cp * sr * b.y                  + cp * cr * b.z);
}

/* angle -> (-pi, pi]  (T002 adds a proper wrap_pi() to the library) */
static float wrap_angle(float a) {
    a = fmodf(a + PI_F, 2.0f * PI_F);
    if (a <= 0.0f) a += 2.0f * PI_F;
    return a - PI_F;
}

static int key_axis(int plus, int minus) { return (int)IsKeyDown(plus) - (int)IsKeyDown(minus); }

/* --------------------------------------------------------------- simulation */

static void app_reset(App *a) {
    sim_init(&a->sim, 12345u);                     /* same sensors as main.c */
    a->sim.gyro_noise  = 0.01f;
    a->sim.accel_noise = 0.005f;
    a->sim.gyro_bias   = v3(0.01f, -0.01f, 0.005f);
    ctrl_init(&a->ctrl, &a->sim.p);
    a->sp = (Setpoint){ 0, 0, 0, 0 };
    a->mode = MODE_MANUAL;
    memset(a->motors, 0, sizeof a->motors);
    a->t = 0.0;
    a->backlog = 0.0f;
    a->steps = 0;
    a->wind = a->motor_dead = 0;
    a->trail_n = a->trail_head = 0;
}

static void app_init(App *a) {
    memset(a, 0, sizeof *a);
    app_reset(a);
    a->time_scale = 1.0f;
    a->show_help = 1;
    a->chase = 1;
    a->cam_el = 0.35f;
    a->cam_dist = 5.0f;
    a->cam.up = (Vector3){ 0, 1, 0 };
    a->cam.fovy = 50.0f;
    a->cam.projection = CAMERA_PERSPECTIVE;
}

/* one 1 ms step: setpoint -> IMU -> controller -> motors -> physics (the same loop as main.c) */
static void sim_tick(App *a) {
    if (a->mode == MODE_MISSION) mission_update(&a->mission, &a->sp, DT);

    Vec3 gyro, accel;
    sim_imu(&a->sim, &gyro, &accel);
    ctrl_update(&a->ctrl, &a->sp, a->sim.s.pos, a->sim.s.vel, gyro, accel, DT, a->motors);
    if (a->motor_dead) a->motors[0] = 0.0f;       /* failed motor; the controller does not know (T038) */
    sim_step(&a->sim, a->motors, DT);

    a->t += DT;
    if (++a->steps % TRAIL_EVERY == 0) {
        a->trail[a->trail_head] = a->sim.s.pos;
        a->trail_head = (a->trail_head + 1) % TRAIL_LEN;
        if (a->trail_n < TRAIL_LEN) a->trail_n++;
    }
}

/* -------------------------------------------------------------------- input */

static void handle_input(App *a, float frame_dt) {
    if (IsKeyPressed(KEY_SPACE))     a->paused = !a->paused;
    if (IsKeyPressed(KEY_BACKSPACE)) app_reset(a);
    if (IsKeyPressed(KEY_H))         a->show_help = !a->show_help;
    if (IsKeyPressed(KEY_C))         a->chase = !a->chase;
    if (IsKeyPressed(KEY_K))         a->motor_dead = !a->motor_dead;
    if (IsKeyPressed(KEY_G)) {
        a->wind = !a->wind;
        a->sim.ext_force = a->wind ? v3(1.0f, 0.5f, 0.0f) : v3(0, 0, 0);    /* ~11 % of the weight */
    }
    if (IsKeyPressed(KEY_B)) {                     /* kick: random spin that the rate loop has to catch */
        Vec3 kick = v3(3.0f * sim_randn(&a->sim), 3.0f * sim_randn(&a->sim), 1.0f * sim_randn(&a->sim));
        a->sim.s.rates = v3_add(a->sim.s.rates, kick);
    }
    if (IsKeyPressed(KEY_MINUS) || IsKeyPressed(KEY_KP_SUBTRACT)) a->time_scale = fmaxf(a->time_scale * 0.5f, 0.125f);
    if (IsKeyPressed(KEY_EQUAL) || IsKeyPressed(KEY_KP_ADD))      a->time_scale = fminf(a->time_scale * 2.0f, 8.0f);
    if (IsKeyPressed(KEY_M)) {
        if (a->mode == MODE_MISSION) {
            a->mode = MODE_MANUAL;
        } else {
            a->mode = MODE_MISSION;
            mission_init(&a->mission, demo_mission, demo_mission_len);
        }
    }

    int fwd  = key_axis(KEY_W, KEY_S);
    int left = key_axis(KEY_A, KEY_D);
    int up   = key_axis(KEY_R, KEY_F);
    int turn = key_axis(KEY_Q, KEY_E);
    int take_off = IsKeyPressed(KEY_T), land = IsKeyPressed(KEY_L);

    /* touching the "sticks" during a mission takes over, like on a real autopilot */
    if (fwd || left || up || turn || take_off || land) a->mode = MODE_MANUAL;
    if (a->mode != MODE_MANUAL) return;

    /* manual mode: the keys only move the setpoint, the controller does the flying */
    float dt = a->paused ? 0.0f : frame_dt * a->time_scale;
    float c = cosf(a->sp.yaw), s = sinf(a->sp.yaw);       /* W/A/S/D are relative to the nose */
    a->sp.x = clampf(a->sp.x + (c * (float)fwd - s * (float)left) * KEY_SPEED_XY * dt, -40.0f, 40.0f);
    a->sp.y = clampf(a->sp.y + (s * (float)fwd + c * (float)left) * KEY_SPEED_XY * dt, -40.0f, 40.0f);
    a->sp.z = clampf(a->sp.z + (float)up * KEY_SPEED_Z * dt, 0.0f, 30.0f);
    a->sp.yaw += (float)turn * KEY_SPEED_YAW * dt;
    if (take_off && a->sp.z < 2.0f) a->sp.z = 2.0f;
    if (land) a->sp.z = 0.0f;
}

/* ------------------------------------------------------------------- camera */

static void camera_input(App *a, float frame_dt) {
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        Vector2 d = GetMouseDelta();
        a->cam_az -= d.x * 0.005f;
        a->cam_el += d.y * 0.005f;
    }
    a->cam_az  -= (float)key_axis(KEY_RIGHT, KEY_LEFT) * 1.5f * frame_dt;
    a->cam_el  += (float)key_axis(KEY_UP, KEY_DOWN) * 1.0f * frame_dt;
    a->cam_el   = clampf(a->cam_el, 0.05f, 1.5f);
    a->cam_dist = clampf(a->cam_dist * (1.0f - 0.1f * GetMouseWheelMove()), 1.0f, 60.0f);
}

/* put the eye on a sphere around cam_target (azimuth, elevation, distance) */
static void camera_place(App *a) {
    float az = a->cam_yaw + a->cam_az, el = a->cam_el;
    Vec3 dir = v3(-cosf(el) * cosf(az), -cosf(el) * sinf(az), sinf(el));   /* from the target to the eye */
    Vec3 eye = v3_add(a->cam_target, v3_scale(dir, a->cam_dist));
    if (eye.z < 0.2f) eye.z = 0.2f;                                     /* stay above the ground */
    a->cam.position = to_rl(eye);
    a->cam.target   = to_rl(a->cam_target);
}

/* follow the quad, smoothly */
static void camera_update(App *a, float frame_dt) {
    float k = 1.0f - expf(-5.0f * frame_dt);                            /* exponential smoothing */
    a->cam_target = v3_add(a->cam_target, v3_scale(v3_sub(a->sim.s.pos, a->cam_target), k));
    if (a->chase) a->cam_yaw += wrap_angle(a->sim.s.att.z - a->cam_yaw) * k;
    camera_place(a);
}

/* ------------------------------------------------------------------ drawing */

static const Color SKY      = { 205, 225, 242, 255 };
static const Color GROUND   = { 176, 196, 160, 255 };
static const Color TRAIL    = {  30,  70, 170, 255 };
static const Color PATH     = { 140,  70, 200, 255 };
static const Color SETPOINT = {   0, 150,  60, 255 };
static const Color PANEL    = {  20,  24,  32, 200 };

static void draw_world(void) {
    DrawPlane((Vector3){ 0, -0.01f, 0 }, (Vector2){ 120, 120 }, GROUND);
    DrawGrid(120, 1.0f);
    /* world axes at the origin (simulator frame): x red, y green, z blue */
    Vec3 o = v3(0, 0, 0);
    DrawCylinderEx(to_rl(o), to_rl(v3(2, 0, 0)), 0.02f, 0.02f, 6, RED);
    DrawCylinderEx(to_rl(o), to_rl(v3(0, 2, 0)), 0.02f, 0.02f, 6, DARKGREEN);
    DrawCylinderEx(to_rl(o), to_rl(v3(0, 0, 2)), 0.02f, 0.02f, 6, BLUE);
}

static void draw_trail(const App *a) {
    const int stride = 4;                                           /* thin tubes between every 4th point */
    for (int i = stride; i < a->trail_n; i += stride) {
        int i0 = (a->trail_head - a->trail_n + i - stride + 2 * TRAIL_LEN) % TRAIL_LEN;
        int i1 = (i0 + stride) % TRAIL_LEN;
        float age = (float)i / (float)a->trail_n;                     /* 0 = oldest, 1 = newest */
        DrawCylinderEx(to_rl(a->trail[i0]), to_rl(a->trail[i1]), 0.025f, 0.025f, 5,
                       Fade(TRAIL, 0.15f + 0.85f * age));
    }
}

static void draw_mission(const App *a) {
    if (a->mode != MODE_MISSION) return;
    const Mission *m = &a->mission;
    for (int i = 0; i < m->n; i++) {
        Vec3 p = v3(m->wp[i].x, m->wp[i].y, m->wp[i].z);
        DrawCubeWires(to_rl(p), 0.25f, 0.25f, 0.25f, i == m->idx ? ORANGE : PATH);
        if (i > 0) DrawLine3D(to_rl(v3(m->wp[i - 1].x, m->wp[i - 1].y, m->wp[i - 1].z)), to_rl(p), Fade(PATH, 0.6f));
    }
}

static void draw_setpoint(const App *a) {
    Vec3 sp = v3(a->sp.x, a->sp.y, a->sp.z);
    Vec3 nose = v3_add(sp, v3(0.5f * cosf(a->sp.yaw), 0.5f * sinf(a->sp.yaw), 0));
    DrawSphereWires(to_rl(sp), 0.12f, 6, 8, SETPOINT);
    DrawLine3D(to_rl(sp), to_rl(nose), SETPOINT);                          /* desired heading */
    DrawLine3D(to_rl(sp), to_rl(v3(sp.x, sp.y, 0)), Fade(SETPOINT, 0.35f)); /* pole down to the ground */
    DrawLine3D(to_rl(a->sim.s.pos), to_rl(sp), Fade(SETPOINT, 0.6f));      /* where the controller pulls */
}

static Color motor_color(float u) {    /* grey (off) -> orange (full power) */
    return ColorLerp((Color){ 150, 150, 150, 255 }, (Color){ 255, 120, 0, 255 }, clampf(u, 0.0f, 1.0f));
}

static void draw_quad(const App *a) {
    const QuadState *s = &a->sim.s;
    const float d = a->sim.p.arm * VIS_SCALE;
    /* motor positions in the body frame (x forward, y left), same order as sim.c and mixer.h */
    const Vec3 motor_body[4] = { v3(d, -d, 0), v3(-d, -d, 0), v3(-d, d, 0), v3(d, d, 0) };
    const Vec3 up = body_to_world(s->att, v3(0, 0, 1));
    /* the frame is drawn a little above the simulated point so the quad sits on the ground, not in it */
    const Vec3 c = v3_add(s->pos, v3_scale(up, 0.05f * VIS_SCALE));
    Vec3 m[4];
    for (int i = 0; i < 4; i++) m[i] = v3_add(c, body_to_world(s->att, motor_body[i]));

    /* shadow straight below, fading with height */
    DrawCylinder(to_rl(v3(s->pos.x, s->pos.y, 0.005f)), 0.4f, 0.4f, 0.002f, 24,
                 Fade(BLACK, 0.35f / (1.0f + 0.2f * s->pos.z)));

    for (int i = 0; i < 4; i++) {
        Color arm = (i == 0 || i == 3) ? (Color){ 210, 40, 40, 255 } : DARKGRAY;   /* front arms are red */
        DrawCylinderEx(to_rl(c), to_rl(m[i]), 0.03f, 0.02f, 8, arm);
        DrawCylinderEx(to_rl(v3_sub(m[i], v3_scale(up, 0.04f))), to_rl(v3_add(m[i], v3_scale(up, 0.03f))),
                       0.035f, 0.035f, 10, BLACK);                                  /* motor */
    }
    DrawSphere(to_rl(c), 0.08f, (Color){ 60, 60, 70, 255 });

    /* thrust vector: 0.6 m long at hover thrust */
    float thrust = 0.0f;
    for (int i = 0; i < 4; i++) thrust += s->motor[i] * a->sim.p.max_thrust;
    float rel = thrust / (a->sim.p.mass * GRAVITY);
    if (rel > 0.01f) DrawCylinderEx(to_rl(c), to_rl(v3_add(c, v3_scale(up, 0.6f * rel))), 0.012f, 0.012f, 6, GOLD);

    /* wind arrow, pointing the way the wind pushes */
    if (a->wind) {
        Vec3 w = v3_scale(a->sim.ext_force, 1.0f / v3_len(a->sim.ext_force));
        Vec3 tail = v3_sub(c, v3_scale(w, 1.4f)), head = v3_sub(c, v3_scale(w, 0.7f));
        DrawCylinderEx(to_rl(tail), to_rl(head), 0.02f, 0.02f, 6, SKYBLUE);
        DrawCylinderEx(to_rl(head), to_rl(v3_add(head, v3_scale(w, 0.15f))), 0.06f, 0.0f, 8, SKYBLUE);
    }

    /* rotor discs last, they are transparent; colour = actual motor output */
    for (int i = 0; i < 4; i++) {
        Color prop = (i == 0 && a->motor_dead) ? RED : motor_color(s->motor[i]);
        DrawCylinderEx(to_rl(v3_add(m[i], v3_scale(up, 0.03f))), to_rl(v3_add(m[i], v3_scale(up, 0.045f))),
                       PROP_R, PROP_R, 24, Fade(prop, 0.7f));
    }
}

/* text next to a 3D point (skipped when the point is behind the camera) */
static void label3d(const App *a, Vec3 p, const char *text, Color col) {
    Vector3 w = to_rl(p), e = a->cam.position, t = a->cam.target;
    float ahead = (w.x - e.x) * (t.x - e.x) + (w.y - e.y) * (t.y - e.y) + (w.z - e.z) * (t.z - e.z);
    if (ahead <= 0.0f) return;
    Vector2 px = GetWorldToScreen(w, a->cam);
    DrawText(text, (int)px.x + 4, (int)px.y - 10, 20, col);
}

/* right-aligned number, so the columns line up with a proportional font */
static void num(float v, const char *fmt, int x_right, int y, Color col) {
    const char *txt = TextFormat(fmt, v);
    DrawText(txt, x_right - MeasureText(txt, 20), y, 20, col);
}

static void hud_row(int x, int y, const char *label, Vec3 v, const char *fmt, const char *unit, Color col) {
    DrawText(label, x, y, 20, LIGHTGRAY);
    num(v.x, fmt, x + 160, y, col);
    num(v.y, fmt, x + 240, y, col);
    num(v.z, fmt, x + 320, y, col);
    DrawText(unit, x + 332, y, 20, LIGHTGRAY);
}

static void hud_header(int x, int y, const char *c0, const char *c1, const char *c2) {
    const Color col = { 150, 155, 170, 255 };
    DrawText(c0, x + 160 - MeasureText(c0, 20), y, 20, col);
    DrawText(c1, x + 240 - MeasureText(c1, 20), y, 20, col);
    DrawText(c2, x + 320 - MeasureText(c2, 20), y, 20, col);
}

static void draw_hud(const App *a) {
    const QuadState *s = &a->sim.s;
    const Estimator *e = &a->ctrl.est;
    const int x = 18, lh = 24, sw = GetScreenWidth(), sh = GetScreenHeight();
    int y = 16;

    /* ---- state panel (top left) ---- */
    DrawRectangle(8, 8, 420, 10 * lh + 16, PANEL);
    if (a->mode == MODE_MISSION)
        DrawText(TextFormat("MISSION  wp %d/%d", a->mission.idx + 1, a->mission.n), x, y, 20, ORANGE);
    else
        DrawText("MANUAL", x, y, 20, ORANGE);
    num((float)a->t, "t = %.1f s", x + 395, y, RAYWHITE);
    y += lh + 4;

    hud_header(x, y, "x", "y", "z");                                         y += lh;
    hud_row(x, y, "position", s->pos, "%.2f", "m", RAYWHITE);                 y += lh;
    hud_row(x, y, "velocity", s->vel, "%.2f", "m/s", RAYWHITE);               y += lh;
    hud_row(x, y, "setpoint", v3(a->sp.x, a->sp.y, a->sp.z), "%.2f", "m", (Color){ 120, 230, 140, 255 });
    y += lh + 4;

    hud_header(x, y, "roll", "pitch", "yaw");                                y += lh;
    hud_row(x, y, "true", v3(s->att.x * RAD2DEG, s->att.y * RAD2DEG, wrap_angle(s->att.z) * RAD2DEG),
            "%.1f", "deg", RAYWHITE);                                         y += lh;
    hud_row(x, y, "estimated", v3(e->cf.roll * RAD2DEG, e->cf.pitch * RAD2DEG, wrap_angle(e->yaw) * RAD2DEG),
            "%.1f", "deg", (Color){ 140, 200, 255, 255 });                    y += lh + 4;

    /* status flags */
    char flags[128] = "";
    if (s->on_ground)     strcat(flags, "ON GROUND  ");
    if (a->wind)          strcat(flags, "WIND  ");
    if (a->motor_dead)    strcat(flags, "M0 FAILED  ");
    if (a->paused)        strcat(flags, "PAUSED  ");
    if (a->time_scale != 1.0f) strcat(flags, TextFormat("SPEED x%g", a->time_scale));
    DrawText(flags, x, y, 20, (Color){ 255, 190, 80, 255 });

    /* ---- motor bars (bottom left): actual motor output, the line is hover throttle ---- */
    const int bw = 30, bh = 110, gap = 14, bx = 22, by = sh - bh - 44;
    DrawRectangle(8, by - 36, 4 * (bw + gap) + 22, bh + 72, PANEL);
    DrawText("motors", bx, by - 28, 20, LIGHTGRAY);
    float hover = sim_hover_throttle(&a->sim.p);
    for (int i = 0; i < 4; i++) {
        int px = bx + i * (bw + gap);
        int fill = (int)(clampf(s->motor[i], 0.0f, 1.0f) * bh);
        DrawRectangle(px, by + bh - fill, bw, fill, (i == 0 && a->motor_dead) ? RED : motor_color(s->motor[i]));
        DrawRectangleLines(px, by, bw, bh, GRAY);
        DrawText(TextFormat("M%d", i), px + 2, by + bh + 6, 20, LIGHTGRAY);
    }
    int hy = by + bh - (int)(hover * bh);
    DrawLine(bx - 4, hy, bx + 4 * (bw + gap) - gap + 4, hy, RAYWHITE);

    /* ---- help (top right) ---- */
    if (a->show_help) {
        static const char *keys[][2] = {
            { "T / L",      "take off / land" },
            { "W A S D",    "move the setpoint" },
            { "R / F",      "setpoint up / down" },
            { "Q / E",      "yaw left / right" },
            { "M",          "demo mission on / off" },
            { "G",          "wind on / off" },
            { "K",          "kill motor M0" },
            { "B",          "kick (disturbance)" },
            { "Space",      "pause" },
            { "- / +",      "simulation speed" },
            { "Backspace",  "reset" },
            { "C",          "chase / free camera" },
            { "right drag", "orbit (or arrow keys)" },
            { "wheel",      "zoom" },
            { "H",          "hide this help" },
        };
        const int n = (int)(sizeof keys / sizeof keys[0]), pw = 360, px = sw - pw - 8;
        DrawRectangle(px, 8, pw, n * lh + 16, PANEL);
        for (int i = 0; i < n; i++) {
            DrawText(keys[i][0], px + 12, 16 + i * lh, 20, (Color){ 255, 200, 90, 255 });
            DrawText(keys[i][1], px + 140, 16 + i * lh, 20, RAYWHITE);
        }
    }

    /* first-time hint */
    if (a->mode == MODE_MANUAL && s->on_ground && a->sp.z <= 0.0f) {
        const char *hint = "press T to take off, or M to fly the demo mission";
        int w = MeasureText(hint, 24);
        DrawRectangle(sw / 2 - w / 2 - 12, sh - 60, w + 24, 40, PANEL);
        DrawText(hint, sw / 2 - w / 2, sh - 52, 24, RAYWHITE);
    }
}

static void draw_frame(const App *a) {
    ClearBackground(SKY);
    BeginMode3D(a->cam);
    draw_world();
    draw_mission(a);
    draw_trail(a);
    draw_setpoint(a);
    draw_quad(a);
    EndMode3D();

    label3d(a, v3(2.1f, 0, 0), "x", RED);
    label3d(a, v3(0, 2.1f, 0), "y", DARKGREEN);
    label3d(a, v3(0, 0, 2.1f), "z", BLUE);
    draw_hud(a);
}

/* ------------------------------------------- offline modes (--shot, --frames) */

/* draw the current state into an image instead of the window */
static Image render_image(const App *a, RenderTexture2D rt) {
    BeginTextureMode(rt);
    draw_frame(a);
    EndTextureMode();
    Image img = LoadImageFromTexture(rt.texture);
    ImageFlipVertical(&img);                            /* OpenGL textures are stored upside down */
    ImageFormat(&img, PIXELFORMAT_UNCOMPRESSED_R8G8B8); /* drop alpha, the panels are translucent */
    return img;
}

/* demo mission + fixed camera north-east of the mission square, looking back over the whole path */
static void offline_setup(App *a) {
    a->mode = MODE_MISSION;
    mission_init(&a->mission, demo_mission, demo_mission_len);
    a->show_help = 0;
    a->chase = 0;
    a->cam_yaw = 0.0f;
    a->cam_az = -2.27f;
    a->cam_el = 0.55f;
    a->cam_dist = 9.5f;
    a->cam_target = v3(3.0f, 3.0f, 4.5f);              /* the middle of the mission square */
    camera_place(a);
}

/* --shot: fly the demo mission for `seconds` and save the last frame as an image */
static int save_shot(App *a, RenderTexture2D rt, const char *path, float seconds) {
    offline_setup(a);
    for (long i = 0, n = (long)(seconds / DT); i < n; i++) sim_tick(a);

    Image img = render_image(a, rt);
    int ok = ExportImage(img, path);
    UnloadImage(img);
    if (!ok) { fprintf(stderr, "viewer: could not write %s\n", path); return 1; }
    printf("saved %s (t = %.1f s)\n", path, a->t);
    return 0;
}

/* --frames: fly the demo mission and save one frame every 0.1 s of simulated time as
 * DIR/0000.png, DIR/0001.png, ... (tools/make_gif.sh turns them into docs/viewer.gif) */
static int save_frames(App *a, RenderTexture2D rt, const char *dir, float seconds) {
    offline_setup(a);          /* the camera stays fixed, so a GIF only has to store what moves */
    if (!DirectoryExists(dir) && MakeDirectory(dir) != 0) {
        fprintf(stderr, "viewer: could not create %s\n", dir);
        return 1;
    }
    int n = (int)(seconds * 10.0f);
    for (int f = 0; f < n; f++) {
        for (int i = 0; i < 100; i++) sim_tick(a);
        Image img = render_image(a, rt);
        int ok = ExportImage(img, TextFormat("%s/%04d.png", dir, f));
        UnloadImage(img);
        if (!ok) { fprintf(stderr, "viewer: could not write frames to %s\n", dir); return 1; }
    }
    printf("saved %d frames to %s/\n", n, dir);
    return 0;
}

int main(int argc, char **argv) {
    const char *mode = argc > 1 ? argv[1] : NULL;
    const char *out  = argc > 2 ? argv[2] : NULL;
    float seconds    = argc > 3 ? (float)atof(argv[3]) : 0.0f;
    int shot = mode && out && strcmp(mode, "--shot") == 0;
    int frames = mode && out && strcmp(mode, "--frames") == 0;
    if (argc > 1 && !shot && !frames) {
        fprintf(stderr, "usage: %s                            interactive window\n"
                        "       %s --shot out.png [seconds]    one frame of the demo mission\n"
                        "       %s --frames dir [seconds]      10 frames per second of the demo mission\n",
                argv[0], argv[0], argv[0]);
        return 2;
    }

    SetTraceLogLevel(LOG_WARNING);
    SetConfigFlags((shot || frames) ? FLAG_WINDOW_HIDDEN : (FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT));
    InitWindow(1280, 720, "droneforge");
    if (!IsWindowReady()) {
        fprintf(stderr, "viewer: could not open a window (no display? on WSL2 this needs WSLg)\n");
        return 1;
    }

    static App app;          /* static because the trail makes it ~50 kB */
    app_init(&app);

    if (shot || frames) {
        RenderTexture2D rt = LoadRenderTexture(GetScreenWidth(), GetScreenHeight());
        int rc = shot ? save_shot(&app, rt, out, seconds > 0.0f ? seconds : 21.0f)
                      : save_frames(&app, rt, out, seconds > 0.0f ? seconds : 40.0f);
        UnloadRenderTexture(rt);
        CloseWindow();
        return rc;
    }

    SetTargetFPS(60);
    while (!WindowShouldClose()) {                  /* Esc or the window's close button */
        float frame_dt = GetFrameTime();
        handle_input(&app, frame_dt);
        camera_input(&app, frame_dt);

        /* run as many fixed 1 ms steps as real time (x time_scale) has passed since the last frame */
        if (!app.paused) {
            app.backlog += fminf(frame_dt, 0.1f) * app.time_scale;
            while (app.backlog >= DT) {
                sim_tick(&app);
                app.backlog -= DT;
            }
        }
        camera_update(&app, frame_dt);

        BeginDrawing();
        draw_frame(&app);
        DrawFPS(GetScreenWidth() - 100, GetScreenHeight() - 30);
        EndDrawing();
    }
    CloseWindow();
    return 0;
}
