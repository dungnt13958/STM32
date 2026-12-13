#ifndef INC_MOTION_H_
#define INC_MOTION_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f411xe.h"

/* ================= CẤU TRÚC DỮ LIỆU ĐỘNG HỌC & PID ================= */
/* ================= MACRO TƯƠNG THÍCH NGƯỢC ================= */
#define Move_Forward_Encoder_Gyro(dist) Move_Forward_Kinematics(dist)
#define target_heading_deg              target_heading_rad
#define current_heading_deg             (robot_pose.theta)

// Trạng thái tọa độ & vận tốc toàn cục (Odometry)
typedef struct {
    float x;             // Tọa độ X (mm)
    float y;             // Tọa độ Y (mm)
    float theta;         // Góc hướng tuyệt đối [-pi, pi] (rad)
    float v_linear;      // Vận tốc tịnh tiến tức thời (mm/s)
    float w_angular;     // Vận tốc góc tức thời (rad/s)
} RobotPose_t;

// Cấu trúc bộ điều khiển PID có Anti-windup và Derivative-on-Measurement
typedef struct {
    float kp;
    float ki;
    float kd;
    float kff;           // Hệ số Feedforward
    float integral;
    float prev_meas;
    float out_max;
    float out_min;
    float i_max;         // Giới hạn chống tràn tích phân (Anti-windup)
} PID_t;

typedef enum {
    MOTION_STOP = 0,
    MOTION_FORWARD,
    MOTION_TURN
} MotionMode_t;

extern volatile RobotPose_t robot_pose;
extern volatile float target_heading_rad;
extern volatile uint8_t forward_done;
extern volatile uint8_t turn_done;
extern volatile uint32_t sys_tick_ms;

/* Khởi tạo & Định thời */
void Motion_Init(void);
void Motion_SysTick_Handler_5ms(void);
void Motion_Delay_MS(uint32_t ms);

/* Điều khiển vị trí & Động học */
void Move_Forward_Kinematics(float distance_mm);
void Move_Forward_One_Cell(void);
void Turn_Left_90(void);
void Turn_Right_90(void);
void Turn_Around_180(void);

/* Reset Odometry */
void Odometry_Reset(void);

#endif /* INC_MOTION_H_ */
