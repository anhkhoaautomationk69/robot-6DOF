/**
 * traj.c - Bo tao quy dao (xem traj.h)
 */
#include "traj.h"
#include <math.h>
#include <string.h>
#include "axis.h"

/* ---- Khoa ngat TIM6 khi doi trang thai tu vong lap chinh ---- */
#if defined(STM32F407xx)
  #include "main.h"
  #define LOCK()    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn)
  #define UNLOCK()  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn)
#else
  #define LOCK()
  #define UNLOCK()
#endif

/* ---- Thong so ---- */
#define CLIK_K          10.0f    /* 1/s: he so keo ve quy dao                       */
#define PATH_TOL_MM     1.0f     /* sai lech quy dao toi da khi mo phong truoc       */
#define PATH_TOL_RAD    0.0175f  /* 1 do                                             */
#define SETTLE_TICKS    15       /* so chu ky giu dich sau khi het quy dao Descartes (0.15 s) */
#define T_MIN           0.20f    /* s: thoi gian toi thieu moi chuyen dong          */
#define QUINTIC_VPEAK   1.875f   /* max ds/dtau cua quintic                          */
#define QUINTIC_APEAK   5.7735f  /* max d2s/dtau2 cua quintic                        */

traj_limits_t traj_lim = {
    /* J2, J3 (MG996R ganh tai nang): toc do vua phai; gia toc du lon de vua cham nut la quay
     * ngay (HOME / MoveJ cham van chi dung mot phan nho gia toc nay: ti le speed^2). */
    /* Ca 6 khop MG996R (~0.17 s/60 do khong tai = 6.2 rad/s): J4, J5 tai nhe -> nhanh hon J1-J3
     * nhung chi ~1/2 toc do toi da cua servo de servo theo kip lenh (khong tre, khong giat). */
    /* J1 quay CA canh tay (quan tinh lon nhat): toc do / gia toc thap hon de khong rung, vot lo */
    .qd_max   = { 1.0f, 0.8f, 1.0f, 2.5f, 3.0f },   /* rad/s   (~57, 46, 57, 143, 172 do/s) */
    .qdd_max  = { 2.0f, 3.0f, 4.0f, 8.0f, 10.0f },  /* rad/s^2 (J2, J3 du lon de khoi dong ngay) */
    .v_max    = 120.0f,                             /* mm/s (12/2026: 80 -> 120)           */
    .acc_max  = 300.0f,                             /* mm/s^2                               */
    .w_max    = 1.5f,                               /* rad/s                                */
    .grip_speed = 120.0f,                           /* do/s (MG996R)                        */
    .grip_acc   = 600.0f,                           /* do/s^2                               */
    .grip_min = 85.6f, .grip_max = 170.0f,          /* dong / mo (theo mate SolidWorks)     */
};

/* ------------------------------------------------------------------------ */
/* Trang thai                                                               */
/* ------------------------------------------------------------------------ */
static volatile traj_mode_t s_mode = TRAJ_IDLE;
static float s_q[KIN_NJ], s_qd[KIN_NJ], s_qdd[KIN_NJ];   /* lenh hien tai          */
static float s_t, s_T;                                    /* thoi gian / tong       */
static int   s_settle;

/* MoveJ: he so quintic tung khop */
static float s_c[KIN_NJ][6];
static float s_goal[KIN_NJ];

/* Duong Descartes (thang / cung) */
typedef struct {
    traj_mode_t kind;
    float p0[3], p1[3];                       /* thang                    */
    float c[3], e1[3], e2[3], R, Theta;       /* cung tron                */
    float a0[3], a1[3], phi;                  /* slerp huong kep          */
} cpath_t;
static cpath_t s_path;

/* Spline khop */
static float s_sp_y[TRAJ_SPLINE_MAX + 1][KIN_NJ];
static float s_sp_M[TRAJ_SPLINE_MAX + 1][KIN_NJ];
static float s_sp_h[TRAJ_SPLINE_MAX];
static int   s_sp_n;                           /* so diem (ke ca diem dau)     */
static float s_sp_U;                           /* tong tham so (s)             */

/* Kep [do]: truc goc rieng, chay song song voi canh tay */
static axis_t s_gax;

/* Jog lien tuc (giu nut) cho mot khop */
static axis_t s_jax;
static int    s_jj;

/* ROS 2: bam setpoint (noi suy tuyen tinh giua 2 setpoint lien tiep) */
#define STREAM_VEL_MARGIN 1.2f
static float s_st_q0[KIN_NJ], s_st_q1[KIN_NJ], s_st_g0, s_st_g1, s_st_t, s_st_T;
static volatile bool s_st_limited;

/* MoveJ cho: dang chay nhanh ma doi dich -> dung em truoc roi moi di */
static bool  s_pend;
static float s_pend_q[KIN_NJ], s_pend_speed;

/* ------------------------------------------------------------------------ */
/* Tien ich                                                                 */
/* ------------------------------------------------------------------------ */
static inline float dot3(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static inline void cross3(const float a[3], const float b[3], float c[3])
{ c[0] = a[1]*b[2] - a[2]*b[1]; c[1] = a[2]*b[0] - a[0]*b[2]; c[2] = a[0]*b[1] - a[1]*b[0]; }
static inline float norm3(const float a[3]) { return sqrtf(dot3(a, a)); }
static inline void scale3(float a[3], float k) { a[0] *= k; a[1] *= k; a[2] *= k; }
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

/* s(tau) quintic chuan va dao ham theo tau */
static void quintic_s(float tau, float *s, float *ds, float *dds)
{
    tau = clampf(tau, 0.f, 1.f);
    float t2 = tau * tau, t3 = t2 * tau;
    *s   = t3 * (10.f - 15.f * tau + 6.f * t2);
    *ds  = 30.f * t2 * (1.f - 2.f * tau + t2);
    *dds = 60.f * tau * (1.f - 3.f * tau + 2.f * t2);
}

/* ------------------------------------------------------------------------ */
/* Truy cap                                                                 */
/* ------------------------------------------------------------------------ */
void traj_init(const float q0[KIN_NJ], float grip_deg)
{
    LOCK();
    memcpy(s_q, q0, sizeof s_q);
    memcpy(s_goal, q0, sizeof s_goal);
    memset(s_qd, 0, sizeof s_qd);
    memset(s_qdd, 0, sizeof s_qdd);
    axis_init(&s_gax, grip_deg, traj_lim.grip_speed, traj_lim.grip_acc,
              fminf(traj_lim.grip_min, grip_deg), fmaxf(traj_lim.grip_max, grip_deg));
    s_pend = false;
    s_mode = TRAJ_IDLE;
    UNLOCK();
}

bool        traj_busy(void) { return s_mode != TRAJ_IDLE; }
traj_mode_t traj_mode(void) { return s_mode; }

float traj_progress(void)
{
    if (s_mode == TRAJ_IDLE || s_T <= 0.f) return s_mode == TRAJ_IDLE ? 1.f : 0.f;
    return clampf(s_t / s_T, 0.f, 1.f);
}

void traj_get_q(float q[KIN_NJ])  { LOCK(); memcpy(q, s_q, sizeof s_q); UNLOCK(); }
void traj_get_goal(float q[KIN_NJ]) { LOCK(); memcpy(q, s_goal, sizeof s_goal); UNLOCK(); }
float traj_get_grip(void) { return s_gax.p; }
float traj_get_grip_goal(void) { return axis_target(&s_gax); }
bool  traj_grip_busy(void) { return axis_busy(&s_gax); }

void traj_stop(void)
{
    LOCK();
    s_mode = TRAJ_IDLE;
    memcpy(s_goal, s_q, sizeof s_goal);
    memset(s_qd, 0, sizeof s_qd);
    memset(s_qdd, 0, sizeof s_qdd);
    axis_set(&s_gax, s_gax.p);
    s_pend = false;
    UNLOCK();
}

const char *traj_err_str(traj_err_t e)
{
    switch (e) {
    case TRAJ_OK:            return "OK";
    case TRAJ_E_BUSY:        return "Robot is moving";
    case TRAJ_E_UNREACHABLE: return "Out of reach";
    case TRAJ_E_SINGULAR:    return "Path crosses a singularity";
    case TRAJ_E_LIMIT:       return "Joint limit exceeded";
    default:                 return "Invalid input";
    }
}

__attribute__((weak)) void traj_on_output(const float q[KIN_NJ], float grip_deg)
{
    (void)q; (void)grip_deg;
}

static bool within_limits(const float q[KIN_NJ])
{
    for (int j = 0; j < KIN_NJ; j++)
        if (q[j] < kin_qmin[j] - 1e-4f || q[j] > kin_qmax[j] + 1e-4f) return false;
    return true;
}

/* ------------------------------------------------------------------------ */
/* MoveJ: quintic tong quat (q0, v0, a0) -> (q1, 0, 0) tung khop            */
/* ------------------------------------------------------------------------ */
#define quintic_coef  axis_quintic_coef     /* quintic tong quat: axis.c */
#define quintic_eval  axis_quintic_eval

/* Lap quintic tu (q0, v0, a0) toi q_goal. Tra ve false neu khop nao phai vot qua dich xa hon
 * quang duong phanh cua no (dang chay nhanh ma doi dich voi toc do thap, vd bam HOME luc dang
 * chay) -> khi do phai dung em truoc roi moi di. */
static bool movej_plan(const float q0[KIN_NJ], const float v0[KIN_NJ], const float a0[KIN_NJ],
                       const float q_goal[KIN_NJ], float speed, float c[KIN_NJ][6], float *Tout)
{
    /* Thoi gian: dam bao |qd| <= qd_max, |qdd| <= qdd_max cho moi khop */
    float T = T_MIN;
    for (int j = 0; j < KIN_NJ; j++) {
        float h = fabsf(q_goal[j] - q0[j]);
        float vm = traj_lim.qd_max[j] * speed, am = traj_lim.qdd_max[j] * speed;   /* gia toc ~ speed (khong ~ speed^2) */
        T = fmaxf(T, QUINTIC_VPEAK * h / vm);
        T = fmaxf(T, sqrtf(QUINTIC_APEAK * h / am));
        T = fmaxf(T, 2.0f * fabsf(v0[j]) / am);  /* du thoi gian de ham van toc dang co */
    }
    for (int iter = 0; iter < 12; iter++) {     /* kiem tra lai bang lay mau (co v0, a0) */
        bool ok = true;
        for (int j = 0; j < KIN_NJ; j++) quintic_coef(q0[j], v0[j], a0[j], q_goal[j], T, c[j]);
        for (int k = 1; k <= 20 && ok; k++) {
            float t = T * k / 20.f, q, qd, qdd;
            for (int j = 0; j < KIN_NJ; j++) {
                quintic_eval(c[j], t, &q, &qd, &qdd);
                if (fabsf(qd) > 1.05f * fmaxf(traj_lim.qd_max[j] * speed, fabsf(v0[j]))) { ok = false; break; }
            }
        }
        if (ok) break;
        T *= 1.2f;
    }
    *Tout = T;

    for (int j = 0; j < KIN_NJ; j++) {          /* co vot qua dich khong */
        float v = fabsf(v0[j]);
        if (v < 1e-3f) continue;
        float lo = fminf(q0[j], q_goal[j]), hi = fmaxf(q0[j], q_goal[j]), over = 0.f;
        for (int k = 1; k <= 24; k++) {
            float q, qd, qdd;
            quintic_eval(c[j], T * k / 24.f, &q, &qd, &qdd);
            over = fmaxf(over, fmaxf(q - hi, lo - q));
        }
        if (over > 0.5f * v * v / traj_lim.qdd_max[j] + 1e-3f) return false;
    }
    return true;
}

/* Dung em moi khop cung luc (goi khi da khoa ngat / trong ngat): van toc tung khop la Hermite
 * bac 3 ve 0 (gia toc lien tuc), chung mot thoi gian T du de |gia toc| <= qdd_max tung khop. */
static void halt_commit(void)
{
    float T = 0.05f;
    for (int j = 0; j < KIN_NJ; j++) {
        float v = fabsf(s_qd[j]);
        if (v > 1e-6f)
            T = fmaxf(T, axis_stop_time(v, s_qd[j] > 0.f ? s_qdd[j] : -s_qdd[j], traj_lim.qdd_max[j]));
    }
    for (int j = 0; j < KIN_NJ; j++) {
        float g = s_q[j] + 0.5f * s_qd[j] * T + s_qdd[j] * T * T / 12.f;
        s_goal[j] = clampf(g, kin_qmin[j], kin_qmax[j]);
        quintic_coef(s_q[j], s_qd[j], s_qdd[j], s_goal[j], T, s_c[j]);
    }
    s_t = 0.f; s_T = T;
    s_mode = TRAJ_JOINT;
}

static void movej_commit(const float c[KIN_NJ][6], const float q_goal[KIN_NJ], float T)
{
    memcpy(s_c, c, sizeof s_c);
    memcpy(s_goal, q_goal, sizeof s_goal);
    s_t = 0.f; s_T = T;
    s_mode = TRAJ_JOINT;
}

traj_err_t traj_movej(const float q_goal[KIN_NJ], float speed)
{
    if (s_mode != TRAJ_IDLE && s_mode != TRAJ_JOINT && s_mode != TRAJ_JOG) return TRAJ_E_BUSY;
    if (!within_limits(q_goal)) return TRAJ_E_LIMIT;
    speed = clampf(speed, 0.05f, 1.f);

    float c[KIN_NJ][6], T;
    LOCK();                                     /* lap ke hoach tu dung trang thai dang chay */
    if (movej_plan(s_q, s_qd, s_qdd, q_goal, speed, c, &T)) {
        movej_commit(c, q_goal, T);             /* doi dich truc tiep, muot */
        s_pend = false;
    } else {
        halt_commit();                          /* dung em truoc ...                */
        memcpy(s_pend_q, q_goal, sizeof s_pend_q);
        s_pend_speed = speed;
        s_pend = true;                          /* ... roi tu di toi dich (traj_tick) */
    }
    UNLOCK();
    return TRAJ_OK;
}

void traj_halt(void)
{
    LOCK();
    s_pend = false;
    axis_halt(&s_gax);
    if (s_mode == TRAJ_JOG)       axis_halt(&s_jax);
    else if (s_mode != TRAJ_IDLE) halt_commit();
    UNLOCK();
}

traj_err_t traj_jog_vel(int j, float v)
{
    if (j < 0 || j >= KIN_NJ) return TRAJ_E_ARG;
    LOCK();
    if (s_mode == TRAJ_JOG && s_jj == j) {      /* dang jog khop nay: doi toc / dung em */
        axis_vel(&s_jax, v);
        UNLOCK();
        return TRAJ_OK;
    }
    if (v == 0.f) { UNLOCK(); return TRAJ_OK; }
    bool ok = (s_mode == TRAJ_IDLE);
    if (s_mode == TRAJ_JOINT || s_mode == TRAJ_JOG) {   /* chi khi cac khop khac dang dung yen */
        ok = true;
        for (int k = 0; k < KIN_NJ; k++)
            if (k != j && (fabsf(s_qd[k]) > 1e-3f || fabsf(s_qdd[k]) > 1e-2f)) ok = false;
    }
    if (!ok) { UNLOCK(); return TRAJ_E_BUSY; }

    axis_init(&s_jax, s_q[j], traj_lim.qd_max[j], traj_lim.qdd_max[j], kin_qmin[j], kin_qmax[j]);
    s_jax.v = s_qd[j];                          /* noi tiep van toc / gia toc dang co */
    s_jax.a = s_qdd[j];
    for (int k = 0; k < KIN_NJ; k++) if (k != j) { s_qd[k] = 0.f; s_qdd[k] = 0.f; }
    s_pend = false;
    s_jj = j;
    s_t = 0.f; s_T = 0.f;
    s_mode = TRAJ_JOG;
    axis_vel(&s_jax, v);
    if (!axis_busy(&s_jax)) {                   /* vd dang o sat gioi han */
        memcpy(s_goal, s_q, sizeof s_goal);
        s_qd[j] = s_qdd[j] = 0.f;
        s_mode = TRAJ_IDLE;
    }
    UNLOCK();
    return TRAJ_OK;
}

/* ------------------------------------------------------------------------ */
/* Duong Descartes: vi tri P(s), huong A(s) va dao ham theo s               */
/* ------------------------------------------------------------------------ */
static void path_eval(const cpath_t *P, float s, float p[3], float dp[3], float a[3], float da[3])
{
    if (P->kind == TRAJ_LINE) {
        for (int i = 0; i < 3; i++) { p[i] = P->p0[i] + s * (P->p1[i] - P->p0[i]); dp[i] = P->p1[i] - P->p0[i]; }
    } else {
        float th = s * P->Theta, c = cosf(th), sn = sinf(th);
        for (int i = 0; i < 3; i++) {
            p[i]  = P->c[i] + P->R * (c * P->e1[i] + sn * P->e2[i]);
            dp[i] = P->R * P->Theta * (-sn * P->e1[i] + c * P->e2[i]);
        }
    }
    if (P->phi < 1e-4f) {                       /* huong gan nhu khong doi */
        for (int i = 0; i < 3; i++) { a[i] = P->a0[i] + s * (P->a1[i] - P->a0[i]); da[i] = P->a1[i] - P->a0[i]; }
        float n = norm3(a); scale3(a, 1.f / n); scale3(da, 1.f / n);
    } else {                                    /* slerp */
        float sp = sinf(P->phi);
        float k0 = sinf((1.f - s) * P->phi) / sp, k1 = sinf(s * P->phi) / sp;
        float d0 = -P->phi * cosf((1.f - s) * P->phi) / sp, d1 = P->phi * cosf(s * P->phi) / sp;
        for (int i = 0; i < 3; i++) { a[i] = k0 * P->a0[i] + k1 * P->a1[i]; da[i] = d0 * P->a0[i] + d1 * P->a1[i]; }
    }
}

static float path_length(const cpath_t *P)
{
    if (P->kind == TRAJ_LINE) {
        float d[3] = { P->p1[0] - P->p0[0], P->p1[1] - P->p0[1], P->p1[2] - P->p0[2] };
        return norm3(d);
    }
    return P->R * fabsf(P->Theta);
}

/* Mot buoc CLIK tren duong Descartes (dung chung cho mo phong truoc va chay that).
 * settle > 0: da het thoi gian T, giu dich va giam dan qdot ve 0 trong SETTLE_TICKS chu ky
 * de khop dung lai em (gan ky di DLS de lai sai so nho, khong de khop dung dot ngot). */
static void cart_step(const cpath_t *P, float T, float t, int settle,
                      float q[KIN_NJ], float qdot[KIN_NJ], kin_info_t *inf)
{
    float s, ds, dds, p[3], dp[3], a[3], da[3];
    quintic_s(t / T, &s, &ds, &dds);
    path_eval(P, s, p, dp, a, da);
    float sd = ds / T;
    kin_target_t x;
    memcpy(x.p, p, sizeof x.p);
    memcpy(x.a, a, sizeof x.a);
    float xd[6] = { dp[0]*sd, dp[1]*sd, dp[2]*sd, da[0]*sd, da[1]*sd, da[2]*sd };
    if (t >= T) memset(xd, 0, sizeof xd);
    kin_clik_qdot(q, &x, xd, CLIK_K, qdot, inf);
    if (settle > 0) {
        float f = 1.f - (float)settle / SETTLE_TICKS;
        if (f < 0.f) f = 0.f;
        for (int j = 0; j < KIN_NJ; j++) qdot[j] *= f;
    }
    for (int j = 0; j < KIN_NJ; j++) q[j] += qdot[j] * TRAJ_DT;
}

/* Mo phong toan bo quy dao truoc khi chay. Tra ve TRAJ_OK hoac ma loi.
 * *vratio > 1 neu toc do khop vuot gioi han (can keo dai T). */
static traj_err_t cart_precheck(const cpath_t *P, float T, const float q0[KIN_NJ], float *vratio)
{
    float q[KIN_NJ], qd[KIN_NJ];
    kin_info_t inf;
    memcpy(q, q0, sizeof q);
    *vratio = 0.f;
    int n = (int)ceilf(T / TRAJ_DT);
    for (int k = 1; k <= n + SETTLE_TICKS; k++) {
        float t = fminf(k * TRAJ_DT, T);
        cart_step(P, T, t, k > n ? k - n : 0, q, qd, &inf);
        /* Gan ky di DLS giu qdot huu han nhung TCP lech khoi duong: tu choi neu lech qua nguong */
        if (inf.err_pos > PATH_TOL_MM || inf.err_ang > PATH_TOL_RAD) return TRAJ_E_SINGULAR;
        if (!within_limits(q))                                      return TRAJ_E_LIMIT;
        for (int j = 0; j < KIN_NJ; j++)
            *vratio = fmaxf(*vratio, fabsf(qd[j]) / traj_lim.qd_max[j]);
    }
    return TRAJ_OK;
}

static traj_err_t cart_start(cpath_t *P, float speed)
{
    if (s_mode != TRAJ_IDLE) return TRAJ_E_BUSY;
    speed = clampf(speed, 0.05f, 1.f);

    /* Diem dich co toi duoc khong */
    float q0[KIN_NJ], qe[KIN_NJ];
    traj_get_q(q0);
    kin_target_t goal;
    memcpy(goal.p, P->kind == TRAJ_LINE ? P->p1 : P->p0, sizeof goal.p);   /* tam, sua duoi */
    if (P->kind == TRAJ_ARC) {
        float p[3], dp[3], a[3], da[3];
        path_eval(P, 1.f, p, dp, a, da);
        memcpy(goal.p, p, sizeof goal.p);
    }
    memcpy(goal.a, P->a1, sizeof goal.a);
    if (!kin_ik_multi(q0, &goal, qe, NULL)) return TRAJ_E_UNREACHABLE;

    /* Thoi gian theo toc do / gia toc TCP va toc do xoay */
    float L = path_length(P);
    float vm = traj_lim.v_max * speed, am = traj_lim.acc_max * speed, wm = traj_lim.w_max * speed;   /* gia toc ~ speed */
    float T = T_MIN;
    T = fmaxf(T, QUINTIC_VPEAK * L / vm);
    T = fmaxf(T, sqrtf(QUINTIC_APEAK * L / am));
    T = fmaxf(T, QUINTIC_VPEAK * P->phi / wm);

    /* Mo phong truoc; neu khop qua nhanh thi keo dai T va thu lai */
    for (int iter = 0; iter < 6; iter++) {
        float vr;
        traj_err_t e = cart_precheck(P, T, q0, &vr);
        if (e != TRAJ_OK) return e;
        if (vr <= 1.0f) {
            LOCK();
            s_path = *P;
            s_t = 0.f; s_T = T; s_settle = 0;
            memset(s_qd, 0, sizeof s_qd);
            memset(s_qdd, 0, sizeof s_qdd);
            s_mode = P->kind;
            UNLOCK();
            return TRAJ_OK;
        }
        T *= fmaxf(1.1f, vr * 1.05f);
    }
    return TRAJ_E_LIMIT;
}

static void current_pose(float p[3], float a[3])
{
    float q[KIN_NJ];
    kin_pose_t tcp;
    traj_get_q(q);
    kin_fk(q, &tcp);
    memcpy(p, tcp.p, sizeof tcp.p);
    a[0] = tcp.R[0][2]; a[1] = tcp.R[1][2]; a[2] = tcp.R[2][2];
}

static void set_orient(cpath_t *P, const float a1_in[3])
{
    float a1[3] = { a1_in[0], a1_in[1], a1_in[2] };
    scale3(a1, 1.f / norm3(a1));
    memcpy(P->a1, a1, sizeof P->a1);
    P->phi = acosf(clampf(dot3(P->a0, P->a1), -1.f, 1.f));
}

traj_err_t traj_movel(const kin_target_t *goal, float speed)
{
    if (s_mode != TRAJ_IDLE) return TRAJ_E_BUSY;
    cpath_t P;
    memset(&P, 0, sizeof P);
    P.kind = TRAJ_LINE;
    current_pose(P.p0, P.a0);
    memcpy(P.p1, goal->p, sizeof P.p1);
    set_orient(&P, goal->a);
    if (P.phi > 3.1f) return TRAJ_E_ARG;               /* quay 180 do: slerp khong xac dinh */
    return cart_start(&P, speed);
}

traj_err_t traj_movec(const kin_target_t *via, const kin_target_t *goal, float speed)
{
    if (s_mode != TRAJ_IDLE) return TRAJ_E_BUSY;
    cpath_t P;
    memset(&P, 0, sizeof P);
    P.kind = TRAJ_ARC;
    float p0[3];
    current_pose(p0, P.a0);
    memcpy(P.p0, p0, sizeof P.p0);
    set_orient(&P, goal->a);
    if (P.phi > 3.1f) return TRAJ_E_ARG;

    /* Tam duong tron ngoai tiep tam giac (p0, via, goal) */
    float u[3], w[3], n[3];
    for (int i = 0; i < 3; i++) { u[i] = via->p[i] - p0[i]; w[i] = goal->p[i] - p0[i]; }
    cross3(u, w, n);
    float n2 = dot3(n, n);
    if (n2 < 1e-2f * dot3(u, u) * dot3(w, w) * 1e-4f || n2 < 1e-6f) return TRAJ_E_ARG;   /* thang hang */
    float wn[3], nu[3];
    cross3(w, n, wn);
    cross3(n, u, nu);
    float uu = dot3(u, u), ww = dot3(w, w);
    for (int i = 0; i < 3; i++) P.c[i] = p0[i] + (uu * wn[i] + ww * nu[i]) / (2.f * n2);

    float r0[3] = { p0[0] - P.c[0], p0[1] - P.c[1], p0[2] - P.c[2] };
    P.R = norm3(r0);
    for (int i = 0; i < 3; i++) P.e1[i] = r0[i] / P.R;
    float nh[3] = { n[0], n[1], n[2] };
    scale3(nh, 1.f / sqrtf(n2));
    cross3(nh, P.e1, P.e2);

    /* Goc cua diem via va diem dich (0..2pi), di theo chieu qua diem via */
    float rv[3], rg[3];
    for (int i = 0; i < 3; i++) { rv[i] = via->p[i] - P.c[i]; rg[i] = goal->p[i] - P.c[i]; }
    float thv = atan2f(dot3(rv, P.e2), dot3(rv, P.e1));
    float thg = atan2f(dot3(rg, P.e2), dot3(rg, P.e1));
    if (thv < 0.f) thv += 6.2831853f;
    if (thg < 0.f) thg += 6.2831853f;
    if (thv > thg) {                                   /* di nguoc chieu */
        scale3(P.e2, -1.f);
        thg = 6.2831853f - thg;
    }
    P.Theta = thg;
    return cart_start(&P, speed);
}

/* ------------------------------------------------------------------------ */
/* Spline C2 qua nhieu diem khop, voi time-warp quintic tren toan duong     */
/*   (van toc va gia toc = 0 o dau va cuoi, lien tuc o moi diem giua)       */
/* ------------------------------------------------------------------------ */
static void spline_solve(void)
{
    /* Spline tu nhien (M0 = Mn = 0) cho tung khop: giai he 3 duong cheo */
    int n = s_sp_n;
    for (int j = 0; j < KIN_NJ; j++) {
        float cp[TRAJ_SPLINE_MAX + 1], dp[TRAJ_SPLINE_MAX + 1];
        s_sp_M[0][j] = s_sp_M[n - 1][j] = 0.f;
        if (n < 3) continue;
        /* hang i (1..n-2): h_{i-1} M_{i-1} + 2(h_{i-1}+h_i) M_i + h_i M_{i+1} = r_i */
        for (int i = 1; i <= n - 2; i++) {
            float a = s_sp_h[i - 1], b = 2.f * (s_sp_h[i - 1] + s_sp_h[i]), c = s_sp_h[i];
            float r = 6.f * ((s_sp_y[i + 1][j] - s_sp_y[i][j]) / s_sp_h[i]
                           - (s_sp_y[i][j] - s_sp_y[i - 1][j]) / s_sp_h[i - 1]);
            if (i == 1) { cp[i] = c / b; dp[i] = r / b; }
            else {
                float m = b - a * cp[i - 1];
                cp[i] = c / m;
                dp[i] = (r - a * dp[i - 1]) / m;
            }
        }
        s_sp_M[n - 2][j] = dp[n - 2];
        for (int i = n - 3; i >= 1; i--) s_sp_M[i][j] = dp[i] - cp[i] * s_sp_M[i + 1][j];
    }
}

/* Gia tri spline theo tham so u (0..U): q, dq/du, d2q/du2 */
static void spline_eval(float u, float q[KIN_NJ], float dq[KIN_NJ], float ddq[KIN_NJ])
{
    int k = 0;
    while (k < s_sp_n - 2 && u > s_sp_h[k]) { u -= s_sp_h[k]; k++; }
    float h = s_sp_h[k], t = clampf(u, 0.f, h), r = h - t;
    for (int j = 0; j < KIN_NJ; j++) {
        float M0 = s_sp_M[k][j], M1 = s_sp_M[k + 1][j];
        float A = s_sp_y[k][j] / h - M0 * h / 6.f;
        float B = s_sp_y[k + 1][j] / h - M1 * h / 6.f;
        q[j]   = M0 * r * r * r / (6.f * h) + M1 * t * t * t / (6.f * h) + A * r + B * t;
        dq[j]  = -M0 * r * r / (2.f * h) + M1 * t * t / (2.f * h) - A + B;
        ddq[j] = M0 * r / h + M1 * t / h;
    }
}

/* q(t) = spline(U * s(t/T)) -> qd = dq * U * s'/T, qdd = ddq*(U s'/T)^2 + dq * U s''/T^2 */
static void spline_time_eval(float t, float T, float q[KIN_NJ], float qd[KIN_NJ], float qdd[KIN_NJ])
{
    float s, ds, dds, dq[KIN_NJ], ddq[KIN_NJ];
    quintic_s(t / T, &s, &ds, &dds);
    spline_eval(s * s_sp_U, q, dq, ddq);
    float ud = s_sp_U * ds / T, udd = s_sp_U * dds / (T * T);
    for (int j = 0; j < KIN_NJ; j++) {
        qd[j]  = dq[j] * ud;
        qdd[j] = ddq[j] * ud * ud + dq[j] * udd;
    }
}

traj_err_t traj_spline(const float q_pts[][KIN_NJ], int n, float speed)
{
    if (s_mode != TRAJ_IDLE) return TRAJ_E_BUSY;
    if (n < 1 || n > TRAJ_SPLINE_MAX) return TRAJ_E_ARG;
    speed = clampf(speed, 0.05f, 1.f);
    for (int i = 0; i < n; i++) if (!within_limits(q_pts[i])) return TRAJ_E_LIMIT;

    /* Diem 0 = vi tri hien tai; bo cac diem trung nhau */
    traj_get_q(s_sp_y[0]);
    int m = 1;
    for (int i = 0; i < n; i++) {
        float d = 0.f;
        for (int j = 0; j < KIN_NJ; j++) d = fmaxf(d, fabsf(q_pts[i][j] - s_sp_y[m - 1][j]));
        if (d > 1e-3f) { memcpy(s_sp_y[m], q_pts[i], sizeof s_sp_y[m]); m++; }
    }
    if (m < 2) return TRAJ_OK;
    s_sp_n = m;

    /* Tham so u: do dai mien khop (chuan hoa theo toc do tung khop) */
    s_sp_U = 0.f;
    for (int k = 0; k < m - 1; k++) {
        float h = 0.f;
        for (int j = 0; j < KIN_NJ; j++)
            h = fmaxf(h, fabsf(s_sp_y[k + 1][j] - s_sp_y[k][j]) / traj_lim.qd_max[j]);
        s_sp_h[k] = fmaxf(h, 0.05f);
        s_sp_U += s_sp_h[k];
    }
    spline_solve();

    /* Thoi gian: lay mau de dam bao gioi han van toc / gia toc va gioi han khop */
    float T = fmaxf(T_MIN, QUINTIC_VPEAK * s_sp_U / speed);
    for (int iter = 0; iter < 10; iter++) {
        float vr = 0.f, ar = 0.f;
        float q[KIN_NJ], qd[KIN_NJ], qdd[KIN_NJ];
        int N = 40 * m;
        for (int k = 0; k <= N; k++) {
            spline_time_eval(T * k / N, T, q, qd, qdd);
            if (!within_limits(q)) return TRAJ_E_LIMIT;
            for (int j = 0; j < KIN_NJ; j++) {
                vr = fmaxf(vr, fabsf(qd[j])  / (traj_lim.qd_max[j]  * speed));
                ar = fmaxf(ar, fabsf(qdd[j]) / (traj_lim.qdd_max[j] * speed));
            }
        }
        float k = fmaxf(vr, sqrtf(ar));
        if (k <= 1.0f) break;
        T *= k * 1.02f;
    }

    LOCK();
    s_t = 0.f; s_T = T;
    s_mode = TRAJ_SPLINE;
    UNLOCK();
    return TRAJ_OK;
}

/* ------------------------------------------------------------------------ */
/* Kep                                                                      */
/* ------------------------------------------------------------------------ */
static void grip_sync_limits(void)
{
    s_gax.pmin = traj_lim.grip_min;
    s_gax.pmax = traj_lim.grip_max;
    s_gax.vmax = traj_lim.grip_speed;
    s_gax.amax = traj_lim.grip_acc;
}

traj_err_t traj_grip_speed(float deg, float speed)
{
    LOCK();
    grip_sync_limits();
    axis_goto(&s_gax, deg, speed);              /* quintic, doi dich muot khi dang chay */
    UNLOCK();
    return TRAJ_OK;
}

traj_err_t traj_grip_vel(float deg_s)
{
    LOCK();
    grip_sync_limits();
    axis_vel(&s_gax, deg_s);
    UNLOCK();
    return TRAJ_OK;
}

/* Dong bo tu xung (servo.c, trong ngat TIM6): khop / kep dung yen tai goc cho truoc,
 * ke hoach MoveJ cua khop do cung bi thay bang hang so -> khong nhay khi traj chay tiep. */
void traj_set_joint(int j, float q)
{
    if (j < 0 || j >= KIN_NJ) return;
    s_q[j] = q; s_qd[j] = 0.f; s_qdd[j] = 0.f; s_goal[j] = q;
    s_c[j][0] = q;
    for (int k = 1; k < 6; k++) s_c[j][k] = 0.f;
}

void traj_set_grip(float deg)
{
    grip_sync_limits();
    axis_set(&s_gax, deg);
}

/* ------------------------------------------------------------------------ */
/* ROS 2: bam setpoint                                                      */
/* ------------------------------------------------------------------------ */
traj_err_t traj_stream_begin(void)
{
    LOCK();
    if (s_mode != TRAJ_IDLE) { UNLOCK(); return TRAJ_E_BUSY; }
    grip_sync_limits();
    memcpy(s_st_q0, s_q, sizeof s_st_q0);
    memcpy(s_st_q1, s_q, sizeof s_st_q1);
    s_st_g0 = s_st_g1 = s_gax.p;
    s_st_t = s_st_T = 0.f;
    s_st_limited = false;
    memset(s_qd, 0, sizeof s_qd);
    memset(s_qdd, 0, sizeof s_qdd);
    s_pend = false;
    s_t = s_T = 0.f;
    s_mode = TRAJ_STREAM;
    UNLOCK();
    return TRAJ_OK;
}

void traj_stream_set(const float q[KIN_NJ], float grip_deg, float T)
{
    LOCK();
    if (s_mode == TRAJ_STREAM) {
        memcpy(s_st_q0, s_q, sizeof s_st_q0);         /* tu vi tri lenh hien tai -> khong nhay */
        memcpy(s_st_q1, q, sizeof s_st_q1);
        s_st_g0 = s_gax.p;
        s_st_g1 = clampf(grip_deg, traj_lim.grip_min, traj_lim.grip_max);
        s_st_t = 0.f;
        s_st_T = clampf(T, TRAJ_DT, 0.1f);
    }
    UNLOCK();
}

void traj_stream_end(void)
{
    LOCK();
    if (s_mode == TRAJ_STREAM) halt_commit();           /* dung em tu van toc dang co */
    UNLOCK();
}

bool traj_stream_limited(void)
{
    bool r = s_st_limited;
    s_st_limited = false;
    return r;
}

traj_err_t traj_grip(float deg) { return traj_grip_speed(deg, 1.0f); }

/* ------------------------------------------------------------------------ */
/* Chu ky 10 ms                                                             */
/* ------------------------------------------------------------------------ */
void traj_tick(void)
{
    switch (s_mode) {
    case TRAJ_JOINT:
        s_t += TRAJ_DT;
        if (s_t >= s_T) s_t = s_T;
        for (int j = 0; j < KIN_NJ; j++) quintic_eval(s_c[j], s_t, &s_q[j], &s_qd[j], &s_qdd[j]);
        if (s_t >= s_T) {
            memcpy(s_q, s_goal, sizeof s_q);
            memset(s_qd, 0, sizeof s_qd); memset(s_qdd, 0, sizeof s_qdd);
            s_mode = TRAJ_IDLE;
            if (s_pend) {                       /* MoveJ cho: bat dau tu trang thai dung yen */
                float c[KIN_NJ][6], T;
                s_pend = false;
                movej_plan(s_q, s_qd, s_qdd, s_pend_q, s_pend_speed, c, &T);
                movej_commit(c, s_pend_q, T);
            }
        }
        break;

    case TRAJ_JOG:
        axis_tick(&s_jax, TRAJ_DT);
        s_q[s_jj] = s_jax.p; s_qd[s_jj] = s_jax.v; s_qdd[s_jj] = s_jax.a;
        if (!axis_busy(&s_jax)) {
            memcpy(s_goal, s_q, sizeof s_goal);
            memset(s_qd, 0, sizeof s_qd); memset(s_qdd, 0, sizeof s_qdd);
            s_mode = TRAJ_IDLE;
        }
        break;

    case TRAJ_STREAM: {                               /* ROS 2: noi suy giua 2 setpoint */
        s_st_t += TRAJ_DT;
        float f = (s_st_T > 0.f) ? clampf(s_st_t / s_st_T, 0.f, 1.f) : 1.f;
        for (int j = 0; j < KIN_NJ; j++) {
            float d = s_st_q0[j] + f * (s_st_q1[j] - s_st_q0[j]) - s_q[j];
            float dmax = traj_lim.qd_max[j] * STREAM_VEL_MARGIN * TRAJ_DT;
            if (d >  dmax) { d =  dmax; s_st_limited = true; }
            if (d < -dmax) { d = -dmax; s_st_limited = true; }
            float qn = clampf(s_q[j] + d, kin_qmin[j], kin_qmax[j]);
            s_qd[j]  = (qn - s_q[j]) / TRAJ_DT;
            s_qdd[j] = 0.f;
            s_q[j]   = qn;
        }
        float gmax = traj_lim.grip_speed * STREAM_VEL_MARGIN * TRAJ_DT;
        float dg = clampf(s_st_g0 + f * (s_st_g1 - s_st_g0) - s_gax.p, -gmax, gmax);
        axis_set(&s_gax, s_gax.p + dg);
        break;
    }

    case TRAJ_LINE:
    case TRAJ_ARC: {
        kin_info_t inf;
        float qdot[KIN_NJ];
        s_t += TRAJ_DT;
        if (s_t >= s_T) { s_t = s_T; s_settle++; }
        cart_step(&s_path, s_T, s_t, s_settle, s_q, qdot, &inf);
        for (int j = 0; j < KIN_NJ; j++) {
            s_q[j] = clampf(s_q[j], kin_qmin[j], kin_qmax[j]);
            s_qd[j] = qdot[j];
        }
        if (s_settle >= SETTLE_TICKS) {
            memcpy(s_goal, s_q, sizeof s_goal);
            memset(s_qd, 0, sizeof s_qd);
            s_mode = TRAJ_IDLE;
        }
        break;
    }

    case TRAJ_SPLINE:
        s_t += TRAJ_DT;
        if (s_t >= s_T) s_t = s_T;
        spline_time_eval(s_t, s_T, s_q, s_qd, s_qdd);
        if (s_t >= s_T) {
            memcpy(s_q, s_sp_y[s_sp_n - 1], sizeof s_q);
            memcpy(s_goal, s_q, sizeof s_goal);
            memset(s_qd, 0, sizeof s_qd); memset(s_qdd, 0, sizeof s_qdd);
            s_mode = TRAJ_IDLE;
        }
        break;

    default:
        break;
    }

    axis_tick(&s_gax, TRAJ_DT);                         /* kep: chay song song */

    traj_on_output(s_q, s_gax.p);
}
