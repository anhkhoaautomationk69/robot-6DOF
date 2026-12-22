/**
 * axis.c - Bo tao chuyen dong muot cho mot truc (xem axis.h)
 */
#include "axis.h"
#include <math.h>

#define T_MIN_GOTO   0.12f      /* s: thoi gian toi thieu mot lan di toi dich    */
#define T_MIN_RAMP   0.05f      /* s: thoi gian toi thieu mot doan doi toc / dung */
#define QV           1.875f     /* max ds/dtau cua quintic chuan                 */
#define QA           5.7735f    /* max d2s/dtau2 cua quintic chuan               */

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void axis_quintic_coef(float q0, float v0, float a0, float q1, float T, float c[6])
{
    float h = q1 - q0, T2 = T * T, T3 = T2 * T;
    c[0] = q0;
    c[1] = v0;
    c[2] = 0.5f * a0;
    c[3] = (20.f * h - 12.f * v0 * T - 3.f * a0 * T2) / (2.f * T3);
    c[4] = (-30.f * h + 16.f * v0 * T + 3.f * a0 * T2) / (2.f * T3 * T);
    c[5] = (12.f * h - 6.f * v0 * T - a0 * T2) / (2.f * T3 * T2);
}

void axis_quintic_eval(const float c[6], float t, float *q, float *qd, float *qdd)
{
    *q   = c[0] + t*(c[1] + t*(c[2] + t*(c[3] + t*(c[4] + t*c[5]))));
    *qd  = c[1] + t*(2.f*c[2] + t*(3.f*c[3] + t*(4.f*c[4] + t*5.f*c[5])));
    *qdd = 2.f*c[2] + t*(6.f*c[3] + t*(12.f*c[4] + t*20.f*c[5]));
}

void axis_init(axis_t *ax, float p, float vmax, float amax, float pmin, float pmax)
{
    ax->vmax = vmax; ax->amax = amax;
    ax->pmin = pmin; ax->pmax = pmax;
    axis_set(ax, p);
}

void axis_set(axis_t *ax, float p)
{
    ax->p = ax->goal = clampf(p, ax->pmin, ax->pmax);
    ax->v = ax->a = 0.f;
    ax->t = ax->T = 0.f;
    ax->vcmd = 0.f;
    ax->pend = false;
    ax->mode = AXIS_IDLE;
}

float axis_target(const axis_t *ax) { return ax->mode == AXIS_GOTO ? ax->goal : ax->p; }

/* Kiem tra quintic (p, v, a) -> goal trong T: |v| <= vlim, |a| <= alim (lay mau 24 diem) */
static bool quintic_ok(const float c[6], float T, float vlim, float alim)
{
    for (int k = 1; k <= 24; k++) {
        float q, qd, qdd;
        axis_quintic_eval(c, T * k / 24.f, &q, &qd, &qdd);
        if (fabsf(qd) > vlim || fabsf(qdd) > alim) return false;
    }
    return true;
}

static void start_quintic(axis_t *ax, float goal, float T)
{
    axis_quintic_coef(ax->p, ax->v, ax->a, goal, T, ax->c);
    ax->goal = goal;
    ax->t = 0.f; ax->T = T;
    ax->mode = AXIS_GOTO;
}

/* Van toc dung em la Hermite bac 3 tu (v, a) ve (0, 0) trong T; gia toc chuan hoa theo v/T:
 *   m(tau) = 6tau^2 - 6tau + x (3tau^2 - 4tau + 1),  x = a T / v.
 * Lap diem bat dong de |min m| * v / T = amax. */
float axis_stop_time(float v, float a, float amax)
{
    float T = fmaxf(T_MIN_RAMP, 1.5f * v / amax);
    for (int i = 0; i < 5; i++) {
        float x = a * T / v, m = x;                           /* tau = 0 */
        float den = 12.f + 6.f * x;
        if (fabsf(den) > 1e-6f) {
            float tau = (6.f + 4.f * x) / den;
            if (tau > 0.f && tau < 1.f) {
                float mt = 6.f*tau*tau - 6.f*tau + x * (3.f*tau*tau - 4.f*tau + 1.f);
                if (mt < m) m = mt;
            }
        }
        float Tn = (m < 0.f ? -m : 0.f) * v / amax;
        T = fmaxf(T_MIN_RAMP, fmaxf(Tn, 0.5f * (T + Tn)));     /* tien dan toi, khong dao dong */
    }
    return T;
}

/* Thoi gian T de dung em dung tai khoang cach dist: v T / 2 + a T^2 / 12 = dist */
static float land_time(float v, float a, float dist)
{
    if (fabsf(a) > 1e-6f) {
        float disc = 0.25f * v * v + a * dist / 3.f;
        if (disc >= 0.f) {
            float T = (-0.5f * v + sqrtf(disc)) * 6.f / a;
            if (T > 0.f) return T;
        }
    }
    return 2.f * dist / v;
}

void axis_goto(axis_t *ax, float goal, float speed)
{
    speed = clampf(speed, 0.05f, 1.f);
    goal  = clampf(goal, ax->pmin, ax->pmax);
    float vm = ax->vmax * speed, am = ax->amax * speed * speed;
    float h = fabsf(goal - ax->p), v = fabsf(ax->v), a = fabsf(ax->a);
    if (h < 1e-6f && v < 1e-6f && a < 1e-6f) { axis_set(ax, goal); return; }

    float T = fmaxf(T_MIN_GOTO, QV * h / vm);
    T = fmaxf(T, sqrtf(QA * h / am));
    T = fmaxf(T, 2.f * v / am);                         /* du thoi gian ham van toc dang co */
    float vlim = 1.03f * fmaxf(vm, v), alim = 1.03f * fmaxf(am, a);
    float c[6];
    for (int it = 0; it < 16; it++) {
        axis_quintic_coef(ax->p, ax->v, ax->a, goal, T, c);
        if (quintic_ok(c, T, vlim, alim)) break;
        T *= 1.15f;
    }

    /* Dang chay: quintic co vot qua doan [p, goal] xa hon quang duong phanh khong? */
    if (v > 1e-4f * ax->vmax) {
        float lo = fminf(ax->p, goal), hi = fmaxf(ax->p, goal), over = 0.f;
        for (int k = 1; k <= 24; k++) {
            float q, qd, qdd;
            axis_quintic_eval(c, T * k / 24.f, &q, &qd, &qdd);
            over = fmaxf(over, fmaxf(q - hi, lo - q));
        }
        float stop = 0.5f * v * v / ax->amax;
        if (over > stop + 1e-3f * (ax->pmax - ax->pmin) || ax->p + over > ax->pmax || ax->p - over < ax->pmin) {
            axis_halt(ax);                              /* dung em truoc ...           */
            ax->pend = true;                            /* ... roi moi di toi dich     */
            ax->pend_goal = goal;
            ax->pend_speed = speed;
            return;
        }
    }
    start_quintic(ax, goal, T);
}

/* Dung em: quintic co he so bac 5 = 0  <=>  van toc la Hermite bac 3 di tu (v, a) ve (0, 0),
 * quang duong h = v T / 2 + a T^2 / 12, gia toc lon nhat ~ 1.5 v / T. */
void axis_halt(axis_t *ax)
{
    ax->pend = false;
    if (ax->mode == AXIS_IDLE) return;
    float v = ax->v, a = ax->a;
    if (fabsf(v) < 1e-6f && fabsf(a) < 1e-6f) { axis_set(ax, ax->p); return; }
    float T = fabsf(v) > 1e-6f ? axis_stop_time(fabsf(v), v > 0.f ? a : -a, ax->amax) : T_MIN_RAMP;
    float alim = 1.03f * fmaxf(ax->amax, fabsf(a));
    float c[6], goal = ax->p;
    for (int it = 0; it < 16; it++) {
        goal = clampf(ax->p + 0.5f * v * T + a * T * T / 12.f, ax->pmin, ax->pmax);
        axis_quintic_coef(ax->p, v, a, goal, T, c);
        if (quintic_ok(c, T, 1e9f, alim)) break;
        T *= 1.15f;
    }
    start_quintic(ax, goal, T);
}

/* Doan doi toc: v(tau) Hermite bac 3 tu (v0, a0) toi (vcmd, 0) trong T */
static void start_ramp(axis_t *ax, float vcmd)
{
    float dv = fabsf(vcmd - ax->v);
    ax->v0 = ax->v; ax->a0 = ax->a; ax->vcmd = vcmd;
    ax->pend = false;
    ax->T = fmaxf(T_MIN_RAMP, 1.5f * dv / ax->amax + fabsf(ax->a) / ax->amax);
    ax->t = 0.f;
    ax->mode = AXIS_VEL;
}

void axis_vel(axis_t *ax, float vcmd)
{
    vcmd = clampf(vcmd, -ax->vmax, ax->vmax);
    if (vcmd == 0.f) { axis_halt(ax); return; }
    /* Dang o sat gioi han ma van muon di tiep ra ngoai: bo qua */
    if ((vcmd > 0.f && ax->p >= ax->pmax - 1e-5f) || (vcmd < 0.f && ax->p <= ax->pmin + 1e-5f)) {
        if (ax->mode != AXIS_IDLE) axis_halt(ax);
        return;
    }
    if (ax->mode == AXIS_VEL && ax->vcmd == vcmd) return;
    start_ramp(ax, vcmd);
}

void axis_tick(axis_t *ax, float dt)
{
    switch (ax->mode) {
    case AXIS_GOTO:
        ax->t += dt;
        if (ax->t >= ax->T) {
            bool pend = ax->pend;
            float g = ax->pend_goal, s = ax->pend_speed;
            axis_set(ax, ax->goal);
            if (pend) axis_goto(ax, g, s);              /* lenh cho sau khi dung em */
            break;
        }
        axis_quintic_eval(ax->c, ax->t, &ax->p, &ax->v, &ax->a);
        break;

    case AXIS_VEL: {
        float vprev = ax->v;
        ax->t += dt;
        if (ax->t < ax->T) {
            float s = ax->t / ax->T, s2 = s * s, s3 = s2 * s, T = ax->T;
            float h00 = 2.f*s3 - 3.f*s2 + 1.f, h10 = s3 - 2.f*s2 + s, h01 = -2.f*s3 + 3.f*s2;
            float d00 = 6.f*s2 - 6.f*s,        d10 = 3.f*s2 - 4.f*s + 1.f, d01 = -d00;
            ax->v = h00 * ax->v0 + h10 * T * ax->a0 + h01 * ax->vcmd;
            ax->a = (d00 * ax->v0 + d10 * T * ax->a0 + d01 * ax->vcmd) / T;
        } else {
            ax->v = ax->vcmd; ax->a = 0.f;
        }
        ax->p += 0.5f * (vprev + ax->v) * dt;

        /* Phanh em truoc gioi han: khi quang duong con lai ~ quang duong dung em */
        float v = fabsf(ax->v);
        if (v > 1e-6f) {
            float sg   = ax->v > 0.f ? 1.f : -1.f, as = sg * ax->a;
            float lim  = sg > 0.f ? ax->pmax : ax->pmin;
            float dist = fabsf(lim - ax->p);
            float Ts   = axis_stop_time(v, as, ax->amax);
            float ds   = 0.5f * v * Ts + as * Ts * Ts / 12.f;
            if (dist <= 1.05f * ds + 2.f * v * dt) {
                if (dist < 1e-5f) { axis_set(ax, lim); break; }
                start_quintic(ax, lim, fmaxf(T_MIN_RAMP, land_time(v, as, dist)));
            }
        }
        if (ax->p > ax->pmax) axis_set(ax, ax->pmax);
        if (ax->p < ax->pmin) axis_set(ax, ax->pmin);
        break;
    }

    default:
        break;
    }
}
