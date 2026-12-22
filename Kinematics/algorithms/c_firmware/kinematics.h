/**
 * kinematics.h - Dong hoc canh tay robot 5 khop + kep (robot_arm_6dof)
 *
 * Bang DH chuan (Standard DH, don vi mm / rad), tu the home trong SolidWorks la q = 0:
 *
 *   i |  theta_i              |   d_i    |   a_i    | alpha_i
 *   --+-----------------------+----------+----------+--------
 *   1 |  q1                   |  40.2765 |  13.9185 |  +pi/2
 *   2 |  q2 + 1.394111        |   0      | 200.000  |   0
 *   3 |  q3 - 0.127714        | -15.175  |   6.374  |  -pi/2
 *   4 |  q4 - 3.141593        | 180.000  |  -8.871  |  -pi/2
 *   5 |  q5                   |  30.074  |  18.438  |  +pi/2
 *   6 |  0  (TCP)             |  78.750  |   0      |   0
 *
 * Kiem tra: FK(q = 0) -> TCP = (-198.74, -14.90, 311.67) mm (do tu SolidWorks, 12/2026).
 *
 * Tac vu 5D: robot 5 khop nen dieu khien vi tri p (3) + HUONG TRUC KEP a = z6 (2 bac).
 * Goc xoay quanh chinh truc kep khong dieu khien (khong du bac tu do).
 */
#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdint.h>
#include <stdbool.h>

#define KIN_NJ  5                       /* so khop chuyen dong (khong tinh kep) */

typedef struct {
    float R[3][3];                      /* huong khung TCP trong khung de */
    float p[3];                         /* vi tri TCP [mm]                */
} kin_pose_t;

typedef struct {
    float p[3];                         /* vi tri mong muon [mm]               */
    float a[3];                         /* huong truc kep mong muon (don vi)   */
} kin_target_t;

typedef struct {
    float sigma_min;                    /* gia tri ky di nho nhat cua J tac vu  */
    float lambda;                       /* he so tat dan DLS dang dung          */
    float err_pos;                      /* sai so vi tri [mm]                   */
    float err_ang;                      /* sai so huong truc kep [rad]          */
} kin_info_t;

/* Gioi han khop [rad] - TAM THOI, se hieu chinh khi lam driver servo */
extern float kin_qmin[KIN_NJ];
extern float kin_qmax[KIN_NJ];

/* ---- Dong hoc thuan ---- */
void  kin_fk(const float q[KIN_NJ], kin_pose_t *tcp);
void  kin_fk_frames(const float q[KIN_NJ], kin_pose_t T[KIN_NJ + 2]);   /* T0..T6 */

/* ---- Jacobian hinh hoc 6x5: [v; w] = J * qdot ---- */
void  kin_jacobian(const float q[KIN_NJ], float J[6][KIN_NJ]);

/* ---- Pitch/Yaw <-> huong truc kep (pitch: goc ngang len/xuong, yaw: goc quanh Z) ---- */
void  kin_dir_from_pitch_yaw(float pitch, float yaw, float a[3]);
void  kin_pitch_yaw_from_dir(const float a[3], float *pitch, float *yaw);

/* ---- Dong hoc vi phan CLIK + DLS lambda thich nghi ----
 * xd, xd_dot: diem va van toc mong muon (v [mm/s], adot [1/s]); xd_dot = NULL neu dung yen.
 * K: he so phan hoi sai so [1/s]. Ket qua: qdot [rad/s]. */
void  kin_clik_qdot(const float q[KIN_NJ], const kin_target_t *xd, const float xd_dot[6],
                    float K, float qdot[KIN_NJ], kin_info_t *info);

/* ---- Dong hoc nguoc so (lap CLIK/DLS). Tra ve true neu hoi tu. ---- */
bool  kin_ik(const float q_seed[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
             kin_info_t *info);

/* ---- IK hinh hoc (atan2): tinh toi da 8 nhanh (+-A, khuyu len/xuong, +-t5), tinh chinh
 *      tung nhanh bang CLIK/DLS, bo nhanh vuot gioi han, chon nghiem GAN q_now NHAT. ---- */
int   kin_ik_geometric_seeds(const kin_target_t *xd, float seeds[8][KIN_NJ]);
bool  kin_ik_geometric(const float q_now[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
                       kin_info_t *info);

/* ---- IK day du: hinh hoc truoc; neu that bai thi lap tu q hien tai, home, 7 tu the mau. ---- */
bool  kin_ik_multi(const float q_now[KIN_NJ], const kin_target_t *xd, float q_out[KIN_NJ],
                   kin_info_t *info);

#endif
