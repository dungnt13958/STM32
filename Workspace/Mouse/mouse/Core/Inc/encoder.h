#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include <stdint.h>
#include "stm32f411xe.h"

/* ================= THÔNG SỐ CƠ KHÍ XE ================= */
#define PI_FLOAT                 3.14159265f
#define TWO_PI_FLOAT             6.28318531f

#define WHEEL_DIAMETER_MM        31.0f    // Đường kính bánh xe: 31 mm
#define ENCODER_PPR              2785.0f  // Số xung / vòng
#define WHEEL_TRACK_MM           80.0f    // Trục cơ sở (khoảng cách 2 bánh): 80 mm
#define ROBOT_LENGTH_MM          100.0f   // Chiều dài xe: 100 mm

#define WHEEL_CIRCUMFERENCE_MM   (PI_FLOAT * WHEEL_DIAMETER_MM)          // ~97.3894 mm
#define PULSES_PER_MM            (ENCODER_PPR / WHEEL_CIRCUMFERENCE_MM)  // ~28.5965 xung/mm

void Encoder_Init(void);
void Encoder_Reset(void);
int32_t Encoder_Get_Left_Count(void);
int32_t Encoder_Get_Right_Count(void);
float Encoder_Get_Left_Distance_MM(void);
float Encoder_Get_Right_Distance_MM(void);
float Encoder_Get_Distance_MM(void);
float Encoder_Get_Turn_Angle_Rad(void);

#endif /* INC_ENCODER_H_ */
