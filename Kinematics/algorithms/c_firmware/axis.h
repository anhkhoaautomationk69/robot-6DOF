/**
 * axis.h - Bo tao chuyen dong muot cho MOT truc (1 khop / 1 servo), don vi tuy y (rad, do)
 *
 *   axis_goto : quintic tu trang thai hien tai (p, v, a) toi dich, v = a = 0 tai dich.
 *               Goi lai khi dang chay -> doi dich muot (vi tri, van toc, gia toc lien tuc).
 *   axis_vel  : jog lien tuc khi GIU nut: van toc doi theo duong cong Hermite bac 3
 *               (gia toc lien tuc, = 0 o hai dau doan doi toc) -> bat dau / dung khong giat.
 *               Tu phanh em truoc gioi han vi tri.  axis_vel(ax, 0) = axis_halt(ax).
 *   axis_halt : dung em trong thoi gian ngan nhat ma |gia toc| <= amax, khong vot nguoc.
 *
 * Doi dich khi dang chay nhanh voi toc do thap (vd bam HOME luc dang jog): neu quintic truc
 * tiep phai vot qua dich xa hon quang duong phanh -> tu dong dung em truoc (gia toc day du)
 * roi moi di toi dich -> khong bao gio vot ra xa / vuot gioi han.
 *
 * Moi ham deu giu lien tuc trang thai (p, v, a) -> khong bao gio co buoc nhay lenh.
 */
#ifndef AXIS_H
#define AXIS_H

#include <stdbool.h>

typedef enum { AXIS_IDLE = 0, AXIS_GOTO, AXIS_VEL } axis_mode_t;

typedef struct {
    float p, v, a;              /* lenh hien tai: vi tri, van toc, gia toc   */
    float vmax, amax;           /* gioi han [don vi/s], [don vi/s^2]         */
    float pmin, pmax;           /* gioi han vi tri                           */
    axis_mode_t mode;
    float t, T;                 /* thoi gian trong doan hien tai             */
    float c[6], goal;           /* AXIS_GOTO: he so quintic, dich            */
    float v0, a0, vcmd;         /* AXIS_VEL : doan doi toc v0 -> vcmd         */
    bool  pend;                 /* co lenh goto cho (sau khi dung em)         */
    float pend_goal, pend_speed;
} axis_t;

void  axis_init(axis_t *ax, float p, float vmax, float amax, float pmin, float pmax);
void  axis_set(axis_t *ax, float p);                    /* dat vi tri, dung ngay      */
void  axis_goto(axis_t *ax, float goal, float speed);   /* speed 0..1 (ti le gioi han) */
void  axis_vel(axis_t *ax, float vcmd);
void  axis_halt(axis_t *ax);
void  axis_tick(axis_t *ax, float dt);
float axis_target(const axis_t *ax);                    /* dich (GOTO) hoac vi tri    */
static inline bool axis_busy(const axis_t *ax) { return ax->mode != AXIS_IDLE; }

/* Thoi gian dung em tu van toc v > 0, gia toc a (cung chieu v la duong) voi |gia toc| <= amax */
float axis_stop_time(float v, float a, float amax);

/* Quintic tong quat (q0, v0, a0) -> (q1, 0, 0) trong thoi gian T (dung chung voi traj.c) */
void  axis_quintic_coef(float q0, float v0, float a0, float q1, float T, float c[6]);
void  axis_quintic_eval(const float c[6], float t, float *q, float *qd, float *qdd);

#endif
