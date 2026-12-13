/**
 * @file    motion.c
 * @brief   Bộ điều khiển chuyển động vi sai 200 Hz - Đã tối ưu băm xung siêu mượt
 *          Tích hợp Low-Pass Filter, Soft Deadband & PWM Slew-Rate Limiter
 *          STM32F411 Bare-metal (CMSIS)
 */

#include "motion.h"
#include "motor.h"
#include "mpu6500.h"
#include "encoder.h"
#include "ir_sensor.h"
#include <math.h>

/* ================= TRẠNG THÁI TOÀN CỤC ================= */
volatile RobotPose_t robot_pose      = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
volatile float target_heading_rad    = 0.0f;
volatile uint8_t forward_done        = 0;
volatile uint8_t turn_done           = 0;
volatile uint32_t sys_tick_ms        = 0;

static volatile uint8_t motion_ready = 0;
static volatile MotionMode_t current_mode = MOTION_STOP;

/* ================= THÔNG SỐ ĐỘNG HỌC CƠ KHÍ ================= */
#define WHEEL_TRACK_W             70.0f    // Khoảng cách 2 bánh W = 80mm
#define MOTION_PWM_LIMIT          1599.0f  // 100% ARR của TIM1
#define HALF_PI_RAD               1.5707963f

/* ================= THAM SỐ VẬN TỐC TUYẾN TÍNH (PROFILE) ================= */
#define V_START_MM_S              100.0f   // Vận tốc khởi hành êm (mm/s)
#define V_CRUISE_MAX_MM_S         850.0f   // Vận tốc hành trình max (mm/s)
#define ACCEL_MM_S2               1600.0f  // Gia tốc tăng tốc mượt mà (mm/s^2)
#define DECEL_DIST_MM             110.0f   // Khoảng cách hãm tốc êm ái (mm)

#define W_START_RAD_S             1.2f     // Vận tốc góc khởi đầu (rad/s)
#define W_CRUISE_MAX_RAD_S        7.0f     // Vận tốc góc xoay max (rad/s)
#define ACCEL_W_RAD_S2            22.0f    // Gia tốc góc (rad/s^2)
#define DECEL_ANGLE_RAD           0.48f    // Bắt đầu hãm xoay (rad ~ 27 độ)

static float target_distance_mm   = 0.0f;
static float profile_v_target     = 0.0f;
static float profile_w_target     = 0.0f;

/* Biến lưu trữ xung đếm vòng trước */
static int32_t last_enc_l = 0;
static int32_t last_enc_r = 0;

/* ================= THÔNG SỐ LÀM MƯỢT XUNG (SMOOTHING) ================= */
#define VEL_LPF_ALPHA             0.75f    // Bộ lọc thông thấp vận tốc (75% cũ, 25% mới)
#define PWM_MAX_SLEW_RATE         45.0f    // Trần thay đổi PWM tối đa mỗi 5ms (chống giật sốc)

static float actual_pwm_l         = 0.0f;  // PWM thực tế đã qua bộ lọc dốc
static float actual_pwm_r         = 0.0f;

/* ================= CẤU HÌNH BỘ ĐIỀU KHIỂN PID ================= */
static PID_t pid_linear;
static PID_t pid_angular;

static void PID_Init(PID_t *pid, float kp, float ki, float kd, float kff, float out_min, float out_max, float i_max) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->kff = kff;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->i_max = i_max;
    pid->integral = 0.0f;
    pid->prev_meas = 0.0f;
}

static float PID_Compute(PID_t *pid, float error, float measured, float dt) {
    // 1. Tích phân chống bão hòa (Anti-windup)
    pid->integral += error * dt;
    if (pid->integral > pid->i_max)  pid->integral = pid->i_max;
    if (pid->integral < -pid->i_max) pid->integral = -pid->i_max;

    // 2. Vi phân theo biến đo
    float d_meas = (measured - pid->prev_meas) / dt;
    pid->prev_meas = measured;

    // 3. Tổng hợp lực
    float output = (pid->kp * error) + (pid->ki * pid->integral) - (pid->kd * d_meas);

    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    return output;
}

/**
 * @brief Bộ giới hạn độ dốc PWM (PWM Slew-Rate Limiter)
 *        Ngăn chặn mọi cú nhảy xung đột ngột, ép dòng điện tăng/giảm tuyến tính
 */
static void Motor_Set_Speeds_Smooth(float target_l, float target_r) {
    // Giới hạn tốc độ thay đổi bánh trái
    float delta_l = target_l - actual_pwm_l;
    if (delta_l > PWM_MAX_SLEW_RATE)       delta_l = PWM_MAX_SLEW_RATE;
    else if (delta_l < -PWM_MAX_SLEW_RATE) delta_l = -PWM_MAX_SLEW_RATE;
    actual_pwm_l += delta_l;

    // Giới hạn tốc độ thay đổi bánh phải
    float delta_r = target_r - actual_pwm_r;
    if (delta_r > PWM_MAX_SLEW_RATE)       delta_r = PWM_MAX_SLEW_RATE;
    else if (delta_r < -PWM_MAX_SLEW_RATE) delta_r = -PWM_MAX_SLEW_RATE;
    actual_pwm_r += delta_r;

    Motor_Set_Speeds((int16_t)actual_pwm_l, (int16_t)actual_pwm_r);
}

void Odometry_Reset(void) {
    robot_pose.x = 0.0f;
    robot_pose.y = 0.0f;
    robot_pose.theta = 0.0f;
    robot_pose.v_linear = 0.0f;
    robot_pose.w_angular = 0.0f;
    actual_pwm_l = 0.0f;
    actual_pwm_r = 0.0f;
    Encoder_Reset();
    last_enc_l = 0;
    last_enc_r = 0;
}

void Motion_Delay_MS(uint32_t ms) {
    uint32_t start = sys_tick_ms;
    while ((sys_tick_ms - start) < ms) {
        __NOP();
    }
}

void Motion_Init(void) {
    Encoder_Init();

    // 1. Kênh Vận tốc dài: Đưa Kd = 0.0f triệt tiêu hoàn toàn nhiễu rời rạc của Encoder!
    // Kff: 1.45 cung cấp mô-men nền, Kp & Ki bù tải
    PID_Init(&pid_linear, 1.40f, 3.50f, 0.0f, 1.45f, -MOTION_PWM_LIMIT, MOTION_PWM_LIMIT, 200.0f);

    // 2. Kênh Vận tốc góc & Hướng: Giảm nhẹ Kd để hết gằn
    PID_Init(&pid_angular, 460.0f, 8.0f, 12.0f, 0.0f, -600.0f, 600.0f, 80.0f);

    // 3. SysTick 200 Hz (5ms)
    SysTick->LOAD = (SystemCoreClock / 200U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;

    Odometry_Reset();
    target_heading_rad = 0.0f;
    current_mode = MOTION_STOP;
    motion_ready = 1;
}

/**
 * @brief Vòng lặp kín 200 Hz thời gian thực
 */
void Motion_SysTick_Handler_5ms(void) {
    sys_tick_ms += 5;
    if (!motion_ready) return;

    const float dt = 0.005f;

    /* ==================================================================== */
    /* 1. ĐỘNG HỌC THUẬN (FORWARD KINEMATICS) & LỌC NHIỄU VẬN TỐC           */
    /* ==================================================================== */
    int32_t cur_enc_l = Encoder_Get_Left_Count();
    int32_t cur_enc_r = Encoder_Get_Right_Count();

    int32_t delta_l = cur_enc_l - last_enc_l;
    int32_t delta_r = cur_enc_r - last_enc_r;
    last_enc_l = cur_enc_l;
    last_enc_r = cur_enc_r;

    float ds_l = (float)delta_l / PULSES_PER_MM;
    float ds_r = (float)delta_r / PULSES_PER_MM;
    float ds   = (ds_r + ds_l) * 0.5f;

    // Vận tốc thô và bộ lọc thông thấp LPF
    float v_raw = ds / dt;
    robot_pose.v_linear = (VEL_LPF_ALPHA * robot_pose.v_linear) + ((1.0f - VEL_LPF_ALPHA) * v_raw);

    // Vận tốc góc Gyro + Encoder Fusion
    MPU_Update_Angle(dt);
    float w_gyro = live_gz_rad_s;
    float w_enc  = (ds_r - ds_l) / (WHEEL_TRACK_W * dt);

    float w_fused = (fabsf(w_gyro - w_enc) < 1.0f) ? (0.85f * w_gyro + 0.15f * w_enc) : w_gyro;
    robot_pose.w_angular = w_fused;

    // Runge-Kutta bậc 2 cập nhật vị trí
    float d_theta = w_fused * dt;
    float theta_mid = MPU_Wrap_To_Pi(robot_pose.theta + d_theta * 0.5f);

    robot_pose.x += ds * cosf(theta_mid);
    robot_pose.y += ds * sinf(theta_mid);
    robot_pose.theta = MPU_Wrap_To_Pi(robot_pose.theta + d_theta);

    /* ==================================================================== */
    /* 2. ĐIỀU KHIỂN CHUYỂN ĐỘNG & BĂM XUNG MƯỢT                            */
    /* ==================================================================== */

    // ---------------------- CHẾ ĐỘ 1: XOAY TẠI CHỖ ----------------------
    if (current_mode == MOTION_TURN) {
        static uint16_t turn_settle = 0;

        float heading_err = MPU_Wrap_To_Pi(target_heading_rad - robot_pose.theta);
        float abs_h_err   = fabsf(heading_err);

        // Tiêu chuẩn dừng góc
        if (abs_h_err <= 0.015f && fabsf(robot_pose.w_angular) < 0.06f) {
            turn_settle++;
            if (turn_settle >= 8) {
                Motor_Short_Brake();
                actual_pwm_l = 0.0f;
                actual_pwm_r = 0.0f;
                current_mode = MOTION_STOP;
                turn_done = 1;
                return;
            }
        } else {
            turn_settle = 0;
        }

        // Profile vận tốc góc hình thang
        if (abs_h_err < DECEL_ANGLE_RAD) {
            float decel_target = W_START_RAD_S +
                (W_CRUISE_MAX_RAD_S - W_START_RAD_S) * (abs_h_err / DECEL_ANGLE_RAD);
            if (profile_w_target > decel_target) {
                profile_w_target -= ACCEL_W_RAD_S2 * dt * 1.5f;
            }
        } else if (profile_w_target < W_CRUISE_MAX_RAD_S) {
            profile_w_target += ACCEL_W_RAD_S2 * dt;
            if (profile_w_target > W_CRUISE_MAX_RAD_S) profile_w_target = W_CRUISE_MAX_RAD_S;
        }

        float w_cmd = (heading_err > 0.0f) ? profile_w_target : -profile_w_target;

        // PID vận tốc góc
        float w_error = w_cmd - robot_pose.w_angular;
        float u_w = PID_Compute(&pid_angular, w_error, robot_pose.w_angular, dt);

        // Bù ma sát mềm (Soft Deadband Compensation) thay vì nhảy bậc thô bạo:
        if (fabsf(u_w) < 220.0f && abs_h_err > 0.02f) {
            u_w = (u_w > 0.0f) ? (u_w + 120.0f) : (u_w - 120.0f);
        }

        // Băm xung qua bộ lọc Slew-Rate Limiter
        Motor_Set_Speeds_Smooth(-u_w, u_w);
        return;
    }

    // ---------------------- CHẾ ĐỘ 2: TIẾN THẲNG ------------------------
    if (current_mode == MOTION_FORWARD) {
        float traveled_dist = fabsf(Encoder_Get_Distance_MM());
        float remain_dist   = target_distance_mm - traveled_dist;

        if (remain_dist <= 0.0f) {
            Motor_Short_Brake();
            actual_pwm_l = 0.0f;
            actual_pwm_r = 0.0f;
            current_mode = MOTION_STOP;
            forward_done = 1;
            return;
        }

        // Profile vận tốc dài hình thang
        if (remain_dist <= DECEL_DIST_MM) {
            float decel_target = V_START_MM_S +
                (V_CRUISE_MAX_MM_S - V_START_MM_S) * (remain_dist / DECEL_DIST_MM);
            if (profile_v_target > decel_target) {
                profile_v_target -= ACCEL_MM_S2 * dt * 1.4f;
            }
        } else if (profile_v_target < V_CRUISE_MAX_MM_S) {
            profile_v_target += ACCEL_MM_S2 * dt;
            if (profile_v_target > V_CRUISE_MAX_MM_S) profile_v_target = V_CRUISE_MAX_MM_S;
        }

        // Kênh Vận tốc tịnh tiến PI-FF (Siêu mượt vì không có gai Kd)
        float v_error = profile_v_target - robot_pose.v_linear;
        float u_v = (pid_linear.kff * profile_v_target) +
                    PID_Compute(&pid_linear, v_error, robot_pose.v_linear, dt);

        // Kênh Góc hướng (Heading Lock)
        float heading_err = MPU_Wrap_To_Pi(target_heading_rad - robot_pose.theta);
        float u_w = PID_Compute(&pid_angular, heading_err, robot_pose.w_angular, dt);

        // Bù cảm biến vách IR (nếu bật)
        IR_Update();
        float wall_corr = 0.0f;
        if (sensor.Active) {
            wall_corr = Get_Steering_Feedback(); // hoặc Sensors_GetSteeringFeedback()
        }
        if (sensor.Active) {
            u_w -= Get_Steering_Feedback();
        }
        u_w -= wall_corr;

        // Động học nghịch & Bảo toàn lực lái
        float target_pwm_l = u_v - u_w;
        float target_pwm_r = u_v + u_w;

        float max_val = fmaxf(fabsf(target_pwm_l), fabsf(target_pwm_r));
        if (max_val > MOTION_PWM_LIMIT) {
            float excess = max_val - MOTION_PWM_LIMIT;
            target_pwm_l -= excess;
            target_pwm_r -= excess;
        }

        if (target_pwm_l < 0.0f) target_pwm_l = 0.0f;
        if (target_pwm_r < 0.0f) target_pwm_r = 0.0f;

        // Đưa qua bộ làm dốc xung PWM
        Motor_Set_Speeds_Smooth(target_pwm_l, target_pwm_r);
        return;
    }

    if (current_mode == MOTION_STOP) {
        Motor_Short_Brake();
        actual_pwm_l = 0.0f;
        actual_pwm_r = 0.0f;
    }
}

/* ================= LỆNH ĐIỀU HƯỚNG CẤP CAO ================= */

void Move_Forward_Kinematics(float distance_mm) {
    Encoder_Reset();
    last_enc_l = 0;
    last_enc_r = 0;

    target_distance_mm = distance_mm;
    profile_v_target   = V_START_MM_S;
    pid_linear.integral = 0.0f;

    forward_done = 0;
    current_mode = MOTION_FORWARD;

    uint32_t start_time = sys_tick_ms;
    uint32_t timeout_ms = (uint32_t)(distance_mm * 2.2f) + 600;

    while (!forward_done && ((sys_tick_ms - start_time) < timeout_ms)) {
        __WFI();
    }

    current_mode = MOTION_STOP;
    Motor_Short_Brake();
    Motion_Delay_MS(80);
}

void Move_Forward_One_Cell(void) {
    Move_Forward_Kinematics(180.0f);
}

static void Execute_Turn_Kinematics(float delta_rad, uint32_t timeout_ms) {
    MPU_Reset_Turn_Angle();

    target_heading_rad = MPU_Wrap_To_Pi(target_heading_rad + delta_rad);
    profile_w_target   = W_START_RAD_S;
    pid_angular.integral = 0.0f;

    turn_done    = 0;
    current_mode = MOTION_TURN;

    uint32_t start_time = sys_tick_ms;
    while (!turn_done && ((sys_tick_ms - start_time) < timeout_ms)) {
        __WFI();
    }

    current_mode = MOTION_STOP;
    Motor_Short_Brake();
    Motion_Delay_MS(60);
}

void Turn_Left_90(void) {
    Execute_Turn_Kinematics(HALF_PI_RAD, 1200);
}

void Turn_Right_90(void) {
    Execute_Turn_Kinematics(-HALF_PI_RAD, 1200);
}

void Turn_Around_180(void) {
    Execute_Turn_Kinematics(-HALF_PI_RAD, 800);
    Execute_Turn_Kinematics(-HALF_PI_RAD, 800);
}
