/**
 * traj.h - Bo tao quy dao cho canh tay 5 khop + kep, chay trong ngat TIM6 100 Hz
 *
 *   MoveJ  : quintic trong khong gian khop (doi dich muot khi dang chay -> jog giu nut)
 *   MoveL  : duong thang Descartes + slerp huong kep, CLIK/DLS moi chu ky
 *   MoveC  : cung tron qua 3 diem (hien tai -> via -> dich) + slerp huong
 *   Spline : cubic spline C2 qua nhieu diem khop (che do Smooth cua Teach)
 *   Grip   : quintic goc kep, chay song song voi canh tay
 *   Jog    : GIU nut -/+ -> khop quay lien tuc, tang / giam toc em (gia toc lien tuc)
 *   Halt   : dung EM (gia toc <= gioi han) tu bat ky chuyen dong nao, khong giat
 *
 * Moi chuyen dong deu dung time-scaling quintic: van toc va gia toc = 0 o hai dau,
 * thoi gian tu dong keo dai de khong vuot gioi han toc do / gia toc tung khop.
 * MoveL/MoveC/Spline duoc MO PHONG TRUOC toan bo quy dao; neu di qua vung ky di,
 * ra ngoai tam voi hoac vuot gioi han khop thi tu choi, robot khong cu dong.
 */
#ifndef TRAJ_H
#define TRAJ_H

#include "kinematics.h"

#define TRAJ_HZ        100.0f
#define TRAJ_DT        (1.0f / TRAJ_HZ)
#define TRAJ_SPLINE_MAX 48           /* so diem toi da cho Spline (khong tinh diem hien tai) */

typedef enum {
    TRAJ_OK            =  0,
    TRAJ_E_BUSY        = -1,         /* dang chay chuyen dong khac          */
    TRAJ_E_UNREACHABLE = -2,         /* diem dich ngoai tam voi             */
    TRAJ_E_SINGULAR    = -3,         /* duong di qua vung ky di             */
    TRAJ_E_LIMIT       = -4,         /* vuot gioi han khop                  */
    TRAJ_E_ARG         = -5,         /* tham so sai (vd 3 diem thang hang)  */
} traj_err_t;

typedef enum { TRAJ_IDLE, TRAJ_JOINT, TRAJ_LINE, TRAJ_ARC, TRAJ_SPLINE, TRAJ_JOG, TRAJ_STREAM } traj_mode_t;

typedef struct {
    float qd_max[KIN_NJ];            /* rad/s   */
    float qdd_max[KIN_NJ];           /* rad/s^2 */
    float v_max;                     /* mm/s    toc do TCP              */
    float acc_max;                   /* mm/s^2  gia toc TCP             */
    float w_max;                     /* rad/s   toc do xoay huong kep   */
    float grip_speed;                /* do/s                            */
    float grip_acc;                  /* do/s^2                          */
    float grip_min, grip_max;        /* do: dong / mo                   */
} traj_limits_t;

extern traj_limits_t traj_lim;

void        traj_init(const float q0[KIN_NJ], float grip_deg);
void        traj_tick(void);                    /* goi moi 10 ms (ngat TIM6) */
void        traj_stop(void);                    /* dung ngay, giu vi tri    */
void        traj_halt(void);                    /* dung EM trong thoi gian ngan nhat (nut STOP) */

bool        traj_busy(void);                    /* canh tay dang chay       */
traj_mode_t traj_mode(void);
float       traj_progress(void);                /* 0..1                     */
void        traj_get_q(float q[KIN_NJ]);        /* goc lenh hien tai [rad]  */
float       traj_get_grip(void);                /* goc kep lenh [do]        */
float       traj_get_grip_goal(void);           /* goc kep dich [do]        */
bool        traj_grip_busy(void);
void        traj_get_goal(float q[KIN_NJ]);     /* dich cua MoveJ dang chay */

/* speed: 0..1 (ti le so voi gioi han) */
traj_err_t  traj_movej(const float q_goal[KIN_NJ], float speed);
traj_err_t  traj_movel(const kin_target_t *goal, float speed);
traj_err_t  traj_movec(const kin_target_t *via, const kin_target_t *goal, float speed);
traj_err_t  traj_spline(const float q_pts[][KIN_NJ], int n, float speed);
traj_err_t  traj_grip(float deg);
traj_err_t  traj_grip_speed(float deg, float speed);   /* speed 0..1 */
traj_err_t  traj_grip_vel(float deg_s);                /* giu nut: quay lien tuc, 0 = dung em */
/* Jog lien tuc khop j (giu nut): v [rad/s], 0 = dung em. TRAJ_E_BUSY neu khop khac dang chay */
traj_err_t  traj_jog_vel(int j, float v);
/* Dong bo goc tu xung: servo.c goi (trong ngat TIM6) khi jog truc tiep bang xung.
 * Chi dung khi traj dang nghi doi voi khop / kep do. */
void        traj_set_joint(int j, float q);
void        traj_set_grip(float deg);

/* ROS 2: bam setpoint gui tu laptop (ros_link.c).
 *   begin : chi khi dang nghi -> che do TRAJ_STREAM, giu nguyen vi tri
 *   set   : di tuyen tinh tu vi tri hien tai toi setpoint moi trong T giay (= chu ky setpoint),
 *           toc do moi khop <= 1.2 x qd_max, kep trong gioi han khop
 *   end   : dung em (gia toc <= gioi han) roi ve nghi */
traj_err_t  traj_stream_begin(void);
void        traj_stream_set(const float q[KIN_NJ], float grip_deg, float T);
void        traj_stream_end(void);
bool        traj_stream_limited(void);          /* da phai gioi han toc do (doc xong tu xoa) */

const char *traj_err_str(traj_err_t e);

/* Moi chu ky traj_tick() goi ham nay voi goc lenh moi. Driver servo se dinh nghia lai
 * (ham weak, mac dinh khong lam gi). */
void        traj_on_output(const float q[KIN_NJ], float grip_deg);

#endif
