/**
 * kinematics.c - FK (ma tran DH), Jacobian 6x5, Jacobian tac vu 5x5,
 *                CLIK + DLS lambda thich nghi, IK so.  Dung float32 (FPU STM32F4).
 */
#include "kinematics.h"
#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------------ */
/* Bang DH                                                                  */
/* ------------------------------------------------------------------------ */
#define PI_2f 1.57079632679f

typedef struct { float th0, d, a, alpha; } dh_row_t;

/* Ban 6 servo MG996R (12/2026) - DO TU MO HINH SOLIDWORKS (robot_arm_6dof.SLDASM, da mate khop).
 * q = 0 <=> tu the dang ve trong SolidWorks (cac bien "q1".."q5" = 0 trong Equations).
 * Truc khop lay tu truc spline servo / lo truc tren tung part; khop FK voi CAD < 0.01 mm.
 *   J2 -> J3            = 200 mm (a2)
 *   J3 -> J5 doc cang tay = 180 mm (d4), J5 lech truc J4 8.871 mm (a4)
 *   J5 -> giua 2 ngon kep doc truc J5 = 30.074 mm (d5), lech 18.438 mm (a5)
 *   TCP = tam goc kep (mep truoc de kep, giua 2 ngon) cach truc J5 78.75 mm theo huong kep
 *   (robot that do duoc 80-90 mm: neu can, sua so 78.75 o dong TCP).
 * (Ban truoc: xem backup_truoc_dh_cad.) */
static const dh_row_t DH[KIN_NJ + 1] = {
    {  0.000000f,  40.2765f,  13.9185f,  PI_2f },
    {  1.394111f,   0.0000f, 200.0000f,  0.0f  },
    { -0.127714f, -15.1750f,   6.3740f, -PI_2f },
    { -3.141593f, 180.0000f,  -8.8710f, -PI_2f },
    {  0.000000f,  30.0740f,  18.4380f,  PI_2f },
    {  0.000000f,  78.7500f,   0.0000f,  0.0f  },   /* TCP: khong co khop */
};

float kin_qmin[KIN_NJ] = { -1.5708f, -1.5708f, -1.5708f, -1.5708f, -1.5708f };
float kin_qmax[KIN_NJ] = {  1.5708f,  1.5708f,  1.5708f,  1.5708f,  1.5708f };

/* ---- Thong so dieu khien (da thu tren mo phong) ---- */
#define TASK_L        100.0f   /* mm: quy doi hang huong -> cung don vi voi hang vi tri */
#define DLS_EPS       8.0f     /* nguong sigma_min bat dau tat dan                     */
#define DLS_LAMBDA    12.0f    /* lambda lon nhat (khi sigma_min = 0)                  */
#define IK_MAX_ITER   150
#define IK_TOL_MM     0.05f
#define IK_TOL_RAD    0.0010f  /* ~0.06 do */
#define IK_MAX_STEP   0.15f    /* rad: buoc toi da moi vong lap IK                    */

/* ------------------------------------------------------------------------ */
/* Tien ich vector 3                                                        */
/* ------------------------------------------------------------------------ */
static inline float dot3(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static inline void cross3(const float a[3], const float b[3], float c[3])
{
    c[0] = a[1]*b[2] - a[2]*b[1];
    c[1] = a[2]*b[0] - a[0]*b[2];
    c[2] = a[0]*b[1] - a[1]*b[0];
}
static inline float norm3(const float a[3]) { return sqrtf(dot3(a, a)); }
static inline void normalize3(float a[3])
{
    float n = norm3(a);
    if (n > 1e-9f) { a[0] /= n; a[1] /= n; a[2] /= n; }
}

/* ------------------------------------------------------------------------ */
/* Dong hoc thuan                                                           */
/* A_i = Rz(theta) Tz(d) Tx(a) Rx(alpha)                                     */
/* ------------------------------------------------------------------------ */
static void compose(const kin_pose_t *T, const dh_row_t *r, float theta, kin_pose_t *out)
{
    float ct = cosf(theta), st = sinf(theta);
    float ca = cosf(r->alpha), sa = sinf(r->alpha);
    const float A[3][4] = {
        { ct, -st * ca,  st * sa, r->a * ct },
        { st,  ct * ca, -ct * sa, r->a * st },
        { 0.f,      sa,       ca, r->d      },
    };
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++)
            out->R[i][j] = T->R[i][0]*A[0][j] + T->R[i][1]*A[1][j] + T->R[i][2]*A[2][j];
        out->p[i] = T->R[i][0]*A[0][3] + T->R[i][1]*A[1][3] + T->R[i][2]*A[2][3] + T->p[i];
    }
}

void kin_fk_frames(const float q[KIN_NJ], kin_pose_t T[KIN_NJ + 2])
{
    memset(&T[0], 0, sizeof T[0]);
    T[0].R[0][0] = T[0].R[1][1] = T[0].R[2][2] = 1.0f;
    for (int i = 0; i <= KIN_NJ; i++) {
        float theta = DH[i].th0 + (i < KIN_NJ ? q[i] : 0.0f);
        compose(&T[i], &DH[i], theta, &T[i + 1]);
    }
}

void kin_fk(const float q[KIN_NJ], kin_pose_t *tcp)
{
    kin_pose_t T[KIN_NJ + 2];
    kin_fk_frames(q, T);
    *tcp = T[KIN_NJ + 1];
}

/* ------------------------------------------------------------------------ */
/* Jacobian hinh hoc: cot i = [ z_{i-1} x (p_e - p_{i-1}) ; z_{i-1} ]       */
/* ------------------------------------------------------------------------ */
static void jacobian_from_frames(const kin_pose_t T[KIN_NJ + 2], float J[6][KIN_NJ])
{
    const float *pe = T[KIN_NJ + 1].p;
    for (int i = 0; i < KIN_NJ; i++) {
        float z[3] = { T[i].R[0][2], T[i].R[1][2], T[i].R[2][2] };
        float r[3] = { pe[0] - T[i].p[0], pe[1] - T[i].p[1], pe[2] - T[i].p[2] };
        float v[3];
        cross3(z, r, v);
        J[0][i] = v[0]; J[1][i] = v[1]; J[2][i] = v[2];
        J[3][i] = z[0]; J[4][i] = z[1]; J[5][i] = z[2];
    }
}

void kin_jacobian(const float q[KIN_NJ], float J[6][KIN_NJ])
{
    kin_pose_t T[KIN_NJ + 2];
    kin_fk_frames(q, T);
    jacobian_from_frames(T, J);
}

/* ------------------------------------------------------------------------ */
/* Pitch / Yaw                                                              */
/* ------------------------------------------------------------------------ */
void kin_dir_from_pitch_yaw(float pitch, float yaw, float a[3])
{
    a[0] = cosf(pitch) * cosf(yaw);
    a[1] = cosf(pitch) * sinf(yaw);
    a[2] = sinf(pitch);
}

void kin_pitch_yaw_from_dir(const float a[3], float *pitch, float *yaw)
{
    float az = a[2] > 1.f ? 1.f : (a[2] < -1.f ? -1.f : a[2]);
    *pitch = asinf(az);
    *yaw   = atan2f(a[1], a[0]);
}

/* ------------------------------------------------------------------------ */
/* Dai so tuyen tinh 5x5 (doi xung xac dinh duong)                           */
/* ------------------------------------------------------------------------ */
static bool chol5(const float A[5][5], float L[5][5])
{
    memset(L, 0, sizeof(float) * 25);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j <= i; j++) {
            float s = A[i][j];
            for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
            if (i == j) {
                if (s <= 1e-12f) return false;
                L[i][i] = sqrtf(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    return true;
}

static void chol5_solve(const float L[5][5], const float b[5], float x[5])
{
    float y[5];
    for (int i = 0; i < 5; i++) {
        float s = b[i];
        for (int k = 0; k < i; k++) s -= L[i][k] * y[k];
        y[i] = s / L[i][i];
    }
    for (int i = 4; i >= 0; i--) {
        float s = y[i];
        for (int k = i + 1; k < 5; k++) s -= L[k][i] * x[k];
        x[i] = s / L[i][i];
    }
}

/* Uoc luong sigma_min(J) = sqrt(lambda_min(J J^T)) bang lap luy thua nguoc */
static float sigma_min_est(const float M[5][5])
{
    float L[5][5];
    float Mr[5][5];
    memcpy(Mr, M, sizeof Mr);
    for (int i = 0; i < 5; i++) Mr[i][i] += 1e-6f;            /* tranh suy bien tuyet doi */
    if (!chol5(Mr, L)) return 0.0f;
    float x[5] = { 1.f, 0.7f, -0.5f, 0.3f, 0.9f }, y[5];
    for (int it = 0; it < 12; it++) {
        chol5_solve(L, x, y);
        float n = 0.f;
        for (int i = 0; i < 5; i++) n += y[i] * y[i];
        n = sqrtf(n);
        if (n < 1e-20f) return 0.0f;
        for (int i = 0; i < 5; i++) x[i] = y[i] / n;
    }
    float r = 0.f;                                            /* Rayleigh: x^T M x */
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++) r += x[i] * M[i][j] * x[j];
    return r > 0.f ? sqrtf(r) : 0.0f;
}

/* ------------------------------------------------------------------------ */
/* Jacobian tac vu 5x5 + sai so 5D                                           */
/*   hang 0..2 : J_v                                                         */
/*   hang 3,4  : L * b_k^T J_w   (b1, b2 vuong goc voi truc kep a)           */
/* Xoay quanh chinh a khong doi huong a -> chi giu 2 thanh phan vuong goc.   */
/* ------------------------------------------------------------------------ */
static void task_basis(const float a[3], float b1[3], float b2[3])
{
    float h[3] = { 0.f, 0.f, 1.f };
    if (fabsf(a[2]) > 0.9f) { h[0] = 1.f; h[2] = 0.f; }
    cross3(h, a, b1);
    normalize3(b1);
    cross3(a, b1, b2);
}

/* Truc*goc dua huong a toi ad (vector xoay, do lon = goc) */
static void dir_error(const float a[3], const float ad[3], float w[3])
{
    float c[3];
    cross3(a, ad, c);
    float s = norm3(c), co = dot3(a, ad);
    float ang = atan2f(s, co);
    if (s < 1e-7f) {                          /* trung huong (hoac nguoc han) */
        w[0] = w[1] = w[2] = 0.f;
        if (co < 0.f) {                       /* nguoc 180 do: chon 1 truc vuong goc bat ky */
            float b1[3], b2[3];
            task_basis(a, b1, b2);
            w[0] = b1[0] * ang; w[1] = b1[1] * ang; w[2] = b1[2] * ang;
        }
        return;
    }
    float k = ang / s;
    w[0] = c[0] * k; w[1] = c[1] * k; w[2] = c[2] * k;
}

static void dls_step(const kin_pose_t T[KIN_NJ + 2], const kin_target_t *xd,
                     const float xd_dot[6], float K, float qdot[KIN_NJ], kin_info_t *info)
{
    float J[6][KIN_NJ];
    jacobian_from_frames(T, J);

    const kin_pose_t *tcp = &T[KIN_NJ + 1];
    float a[3] = { tcp->R[0][2], tcp->R[1][2], tcp->R[2][2] };
    float b1[3], b2[3];
    task_basis(a, b1, b2);

    /* Jacobian tac vu Jt (5x5) */
    float Jt[5][KIN_NJ];
    for (int j = 0; j < KIN_NJ; j++) {
        Jt[0][j] = J[0][j];  Jt[1][j] = J[1][j];  Jt[2][j] = J[2][j];
        Jt[3][j] = TASK_L * (b1[0]*J[3][j] + b1[1]*J[4][j] + b1[2]*J[5][j]);
        Jt[4][j] = TASK_L * (b2[0]*J[3][j] + b2[1]*J[4][j] + b2[2]*J[5][j]);
    }

    /* Sai so 5D */
    float ep[3] = { xd->p[0] - tcp->p[0], xd->p[1] - tcp->p[1], xd->p[2] - tcp->p[2] };
    float ew[3];
    dir_error(a, xd->a, ew);

    /* Van toc mong muon (feed-forward): v_d, w_d = a_d x adot_d */
    float vff[3] = { 0, 0, 0 }, wff[3] = { 0, 0, 0 };
    if (xd_dot) {
        vff[0] = xd_dot[0]; vff[1] = xd_dot[1]; vff[2] = xd_dot[2];
        cross3(xd->a, &xd_dot[3], wff);
    }

    float rhs[5];
    rhs[0] = vff[0] + K * ep[0];
    rhs[1] = vff[1] + K * ep[1];
    rhs[2] = vff[2] + K * ep[2];
    rhs[3] = TASK_L * (dot3(b1, wff) + K * dot3(b1, ew));
    rhs[4] = TASK_L * (dot3(b2, wff) + K * dot3(b2, ew));

    /* M = Jt Jt^T */
    float M[5][5];
    for (int i = 0; i < 5; i++)
        for (int k = 0; k <= i; k++) {
            float s = 0.f;
            for (int j = 0; j < KIN_NJ; j++) s += Jt[i][j] * Jt[k][j];
            M[i][k] = M[k][i] = s;
        }

    /* lambda thich nghi theo sigma_min */
    float smin = sigma_min_est(M);
    float lam = 0.f;
    if (smin < DLS_EPS) {
        float r = smin / DLS_EPS;
        lam = DLS_LAMBDA * sqrtf(1.f - r * r);
    }

    float A[5][5], L[5][5], y[5];
    memcpy(A, M, sizeof A);
    for (int i = 0; i < 5; i++) A[i][i] += lam * lam + 1e-6f;
    if (chol5(A, L)) {
        chol5_solve(L, rhs, y);
        for (int j = 0; j < KIN_NJ; j++) {
            float s = 0.f;
            for (int i = 0; i < 5; i++) s += Jt[i][j] * y[i];   /* qdot = Jt^T y */
            qdot[j] = s;
        }
    } else {
        for (int j = 0; j < KIN_NJ; j++) qdot[j] = 0.f;
    }

    if (info) {
        info->sigma_min = smin;
        info->lambda    = lam;
        info->err_pos   = norm3(ep);
        info->err_ang   = norm3(ew);
    }
}

void kin_clik_qdot(const float q[KIN_NJ], const kin_target_t *xd, const float xd_dot[6],
                   float K, float qdot[KIN_NJ], kin_info_t *info)
{
    kin_pose_t T[KIN_NJ + 2];
    kin_fk_frames(q, T);
    dls_step(T, xd, xd_dot, K, qdot, info);
}

/* ------------------------------------------------------------------------ */
/* IK so: q <- q + DLS(e), K = 1 moi vong lap (Gauss-Newton tat dan),       */
/* gioi han buoc va kep gioi han khop.                                       */
/* ------------------------------------------------------------------------ */
bool kin_ik(const float q_seed[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
            kin_info_t *info)
{
    float q[KIN_NJ], dq[KIN_NJ];
    kin_info_t inf = { 0 };
    kin_target_t t = *xd;
    normalize3(t.a);
    memcpy(q, q_seed, sizeof q);

    for (int it = 0; it < IK_MAX_ITER; it++) {
        kin_pose_t T[KIN_NJ + 2];
        kin_fk_frames(q, T);
        dls_step(T, &t, NULL, 1.0f, dq, &inf);
        if (inf.err_pos < IK_TOL_MM && inf.err_ang < IK_TOL_RAD) {
            memcpy(q_out, q, sizeof q);
            if (info) *info = inf;
            return true;
        }
        float m = 0.f;
        for (int j = 0; j < KIN_NJ; j++) m = fmaxf(m, fabsf(dq[j]));
        float s = (m > IK_MAX_STEP) ? IK_MAX_STEP / m : 1.0f;
        for (int j = 0; j < KIN_NJ; j++) {
            q[j] += s * dq[j];
            if (q[j] < kin_qmin[j]) q[j] = kin_qmin[j];
            if (q[j] > kin_qmax[j]) q[j] = kin_qmax[j];
        }
    }
    memcpy(q_out, q, sizeof q);
    if (info) *info = inf;
    return false;
}

/* ------------------------------------------------------------------------ */
/* IK HINH HOC (atan2) - tao nghiem khoi dau cho tung nhanh, roi CLIK tinh   */
/*                                                                          */
/* Canh tay (q1..q3): diem W = o3 + d4*z3 nam tren truc J4.                  */
/*   o1 = a1*x1 + d1*Z ;  trong mat phang (x1, y1=Z):                         */
/*   W  = o1 + a2*u(t2) + R4*u(t2+t3+g) + d3*z1 ,  u(b) = cos(b)x1 + sin(b)y1   */
/*   R4 = sqrt(a3^2 + d4^2),  g = atan2(d4, a3)                               */
/*   -> q1 = atan2(Wy,Wx) + atan2(d3, A),  A = +-sqrt(Wx^2+Wy^2-d3^2)          */
/*   -> tam giac vai-khuyu: cos(delta) = (D^2 - a2^2 - R4^2) / (2 a2 R4)      */
/*      t2 = atan2(h, r) - atan2(R4 sin(delta), a2 + R4 cos(delta))           */
/*      t3 = delta - g                                                        */
/* Co tay (q4, q5): tu bang DH  a = z5 = sin(t5)*x4 + cos(t5)*z3              */
/*   -> t5 = +-atan2(|a - (a.z3)z3|, a.z3),  x4 = huong hinh chieu cua a      */
/*   -> t4 = atan2(x4.y3, x4.x3)                                              */
/* Co tay lech tam (a4, d5, a5) nen W phu thuoc q4, q5: lap diem co dinh      */
/*   W <- W + 0.5*(p - FK(q).p)  (toi da 20 vong) roi tinh chinh bang CLIK/DLS */
/* 8 nhanh: (+-A) x (khuyu len/xuong) x (+-t5). Chon nghiem gan q hien tai.   */
/* ------------------------------------------------------------------------ */
static float wrap_pi(float x)
{
    while (x >  3.14159265f) x -= 6.28318531f;
    while (x < -3.14159265f) x += 6.28318531f;
    return x;
}

/* q1..q3 tu diem W cho nhanh (sA: dau cua A, sE: khuyu) */
static bool geo_arm(const float W[3], float sA, float sE, float q[KIN_NJ])
{
    const float a1 = DH[0].a, d1 = DH[0].d, a2 = DH[1].a;
    const float d3 = DH[2].d, a3 = DH[2].a, d4 = DH[3].d;
    const float R4 = sqrtf(a3 * a3 + d4 * d4), g = atan2f(d4, a3);

    float rxy2 = W[0] * W[0] + W[1] * W[1] - d3 * d3;
    if (rxy2 < 0.f) return false;
    float A = sA * sqrtf(rxy2);
    float t1 = atan2f(W[1], W[0]) + atan2f(d3, A);

    float r = A - a1, h = W[2] - d1;
    float D2 = r * r + h * h;
    float cd = (D2 - a2 * a2 - R4 * R4) / (2.f * a2 * R4);
    if (cd > 1.05f || cd < -1.05f) return false;      /* ngoai tam voi cua canh tay */
    if (cd > 1.f) cd = 1.f;                           /* sat bien: lay nghiem duoi thang, */
    if (cd < -1.f) cd = -1.f;                         /* CLIK se tinh chinh sau          */
    float delta = sE * acosf(cd);
    float t2 = atan2f(h, r) - atan2f(R4 * sinf(delta), a2 + R4 * cosf(delta));
    float t3 = delta - g;

    q[0] = wrap_pi(t1 - DH[0].th0);
    q[1] = wrap_pi(t2 - DH[1].th0);
    q[2] = wrap_pi(t3 - DH[2].th0);
    return true;
}

/* q4, q5 tu huong truc kep a, khi da biet q1..q3 (chinh xac, khong xap xi) */
static void geo_wrist(float q[KIN_NJ], const float a[3], float sW)
{
    kin_pose_t T[KIN_NJ + 2];
    q[3] = q[4] = 0.f;
    kin_fk_frames(q, T);
    const kin_pose_t *F3 = &T[3];
    float x3[3] = { F3->R[0][0], F3->R[1][0], F3->R[2][0] };
    float y3[3] = { F3->R[0][1], F3->R[1][1], F3->R[2][1] };
    float z3[3] = { F3->R[0][2], F3->R[1][2], F3->R[2][2] };

    float c5 = dot3(a, z3);
    float pr[3] = { a[0] - c5 * z3[0], a[1] - c5 * z3[1], a[2] - c5 * z3[2] };
    float s5 = norm3(pr);
    float t5 = sW * atan2f(s5, c5);
    float t4 = 0.f;                                    /* co tay thang: t4 tuy y */
    if (s5 > 1e-6f) {
        float x4[3] = { sW * pr[0] / s5, sW * pr[1] / s5, sW * pr[2] / s5 };
        t4 = atan2f(dot3(x4, y3), dot3(x4, x3));
    }
    q[3] = wrap_pi(t4 - DH[3].th0);
    q[4] = wrap_pi(t5 - DH[4].th0);
}

static bool in_limits(const float q[KIN_NJ])
{
    for (int j = 0; j < KIN_NJ; j++)
        if (q[j] < kin_qmin[j] - 1e-4f || q[j] > kin_qmax[j] + 1e-4f) return false;
    return true;
}

int kin_ik_geometric_seeds(const kin_target_t *xd, float seeds[8][KIN_NJ])
{
    const float d6 = DH[5].d;
    float a[3] = { xd->a[0], xd->a[1], xd->a[2] };
    normalize3(a);
    int n = 0;
    for (int b = 0; b < 8; b++) {
        float sA = (b & 1) ? -1.f : 1.f;
        float sE = (b & 2) ? -1.f : 1.f;
        float sW = (b & 4) ? -1.f : 1.f;
        float W[3] = { xd->p[0] - d6 * a[0], xd->p[1] - d6 * a[1], xd->p[2] - d6 * a[2] };
        float q[KIN_NJ], qt[KIN_NJ];
        bool ok = false;
        for (int it = 0; it < 20; it++) {
            if (!geo_arm(W, sA, sE, qt)) break;       /* giu nghiem cua vong truoc (neu co) */
            geo_wrist(qt, a, sW);
            memcpy(q, qt, sizeof q);
            ok = true;
            kin_pose_t tcp;
            kin_fk(q, &tcp);
            float e[3] = { xd->p[0] - tcp.p[0], xd->p[1] - tcp.p[1], xd->p[2] - tcp.p[2] };
            if (norm3(e) < 0.01f) break;
            /* buoc tat dan 0.5: on dinh hon khi co tay gan thang (x4 doi huong nhanh) */
            W[0] += 0.5f * e[0]; W[1] += 0.5f * e[1]; W[2] += 0.5f * e[2];
        }
        if (ok) { memcpy(seeds[n], q, sizeof q); n++; }
    }
    return n;
}

bool kin_ik_geometric(const float q_now[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
                      kin_info_t *info)
{
    float seeds[9][KIN_NJ], q[KIN_NJ], best_d = 1e30f;
    kin_info_t inf;
    bool found = false;
    int n = kin_ik_geometric_seeds(xd, seeds);
    if (q_now) { memcpy(seeds[n], q_now, sizeof seeds[n]); n++; }   /* + nghiem lan can (CLIK tu q hien tai) */
    for (int k = 0; k < n; k++) {
        if (!in_limits(seeds[k])) {
            /* nhanh nam ngoai gioi han ro rang (> 15 do) thi bo, con lai van thu */
            bool far = false;
            for (int j = 0; j < KIN_NJ; j++)
                if (seeds[k][j] < kin_qmin[j] - 0.26f || seeds[k][j] > kin_qmax[j] + 0.26f) far = true;
            if (far) continue;
        }
        if (!kin_ik(seeds[k], xd, q, &inf)) continue;   /* CLIK/DLS tinh chinh + kep gioi han */
        if (!in_limits(q)) continue;
        /* khoang cach = goc lon nhat ma 1 khop phai quay (tieu chi an toan: it quay nhat) */
        float d = 0.f;
        for (int j = 0; j < KIN_NJ; j++) {
            float dj = fabsf(q_now ? q[j] - q_now[j] : q[j]);
            if (dj > d) d = dj;
        }
        if (d < best_d) {
            best_d = d;
            memcpy(q_out, q, sizeof q);
            if (info) *info = inf;
            found = true;
        }
    }
    return found;
}

bool kin_ik_multi(const float q_now[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
                  kin_info_t *info)
{
    static const float seeds[][KIN_NJ] = {
        { 0.f,  0.0f,  0.0f,  0.0f,  0.0f },     /* home */
        { 0.f, -0.6f,  0.6f,  0.0f,  0.0f },
        { 0.f,  0.6f, -0.6f,  0.0f,  0.0f },
        { 1.f,  0.0f,  0.0f,  0.0f,  0.0f },
        { 0.f,  0.0f,  0.0f,  1.2f,  0.0f },
        { 0.f,  0.0f,  0.0f, -1.2f,  0.0f },
        {-1.f,  0.0f,  0.0f,  0.0f,  0.0f },
        { 0.f,  0.5f,  0.5f,  0.0f,  0.8f },
        { 0.f, -0.5f, -0.5f,  0.0f, -0.8f },
    };
    /* 1) IK hinh hoc atan2: tat ca nhanh hop le -> chon nghiem gan q hien tai nhat */
    if (kin_ik_geometric(q_now, xd, q_out, info)) return true;
    /* 2) Du phong: lap tu q hien tai, roi cac tu the mau */
    if (q_now && kin_ik(q_now, xd, q_out, info)) return true;
    for (unsigned k = 0; k < sizeof seeds / sizeof seeds[0]; k++)
        if (kin_ik(seeds[k], xd, q_out, info)) return true;
    return false;
}
