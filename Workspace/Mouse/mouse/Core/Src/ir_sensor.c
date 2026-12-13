
#include "ir_sensor.h"
#include <math.h>

/*
 * ADC interface cần được cung cấp bởi adc.c/adc.h:
 * adc_update()
 * adc_get_L()
 * adc_get_R()
 * adc_get_FL()
 * adc_get_FR()
 *
 * Thời gian: sử dụng HAL_GetTick() và HAL_Delay()
 * từ STM32 HAL.
 */

Sensors sensor;

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static int clamp_int(int value, int min_value, int max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static float safe_sqrt_adc(int raw)
{
    return sqrtf((float)((raw > 0) ? raw : 1));
}

void sensor_init(void)
{
    sensor.LastSteeringError = 0.0f;
    sensor.Active = false;
    sensor.CrossTrackError = 0.0f;
    sensor.SteeringAdjustment = 0.0f;
    sensor.FrontSum = 0;
    sensor.FrontDiff = 0;

    sensor.lfs_val = 0;
    sensor.lss_val = 0;
    sensor.rss_val = 0;
    sensor.rfs_val = 0;

    sensor.SeeFrontWall = false;
    sensor.SeeLeftWall = false;
    sensor.SeeRightWall = false;

    sensor.scale_lss = 2119.2158f;
    sensor.scale_rss = 2145.2858f;
    sensor.scale_lfs = 3668.6240f;
    sensor.scale_rfs = 3452.4658f;

    sensor.steering_mode = STEER_NORMAL;
    sensor.filter_initialized = false;
}

float sensor_get_distance(float sensor_value, float k_constant)
{
    if (sensor_value < 5.0f) {
        return 150.0f;
    }

    return clamp_float(
        k_constant / sqrtf(sensor_value),
        10.0f,
        150.0f
    );
}

int sensor_get_front_sum(void)
{
    return sensor.FrontSum;
}

int sensor_get_front_diff(void)
{
    return sensor.FrontDiff;
}

float sensor_get_steering_feedback(void)
{
    return sensor.SteeringAdjustment;
}

float sensor_get_cross_track_error(void)
{
    return sensor.CrossTrackError;
}

float sensor_calculate_steering_adjustment(void)
{
    float error = sensor.CrossTrackError;

    float p_term = STEERING_KP * error;
    float d_term = STEERING_KD *
                   (error - sensor.LastSteeringError);

    float raw_adjustment = p_term + d_term;

    float adjustment = clamp_float(
        raw_adjustment,
        -STEERING_ADJUST_LIMIT,
        STEERING_ADJUST_LIMIT
    );

    sensor.LastSteeringError = error;
    sensor.SteeringAdjustment = adjustment;

    return adjustment;
}

void sensor_set_steering_mode(SteeringMode mode)
{
    sensor.LastSteeringError = sensor.CrossTrackError;
    sensor.SteeringAdjustment = 0.0f;
    sensor.steering_mode = mode;
}

void sensor_enable(void)
{
    sensor.Active = true;
}

void sensor_disable(void)
{
    sensor.Active = false;
    sensor.CrossTrackError = 0.0f;
    sensor.SteeringAdjustment = 0.0f;
}

void sensor_auto_calibrate_lr(void)
{
    long sum_l = 0;
    long sum_r = 0;
    uint32_t count = 0;
    uint32_t start_time = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - start_time) < 1000U) {
        adc_update();

        sum_l += adc_get_L();
        sum_r += adc_get_R();
        count++;

        HAL_Delay(5);
    }

    if (count > 0U) {
        float avg_l = (float)sum_l / (float)count;
        float avg_r = (float)sum_r / (float)count;

        if (avg_l > 50.0f) {
            sensor.scale_lss = WALL_TARGET_L * sqrtf(avg_l);
        }

        if (avg_r > 50.0f) {
            sensor.scale_rss = WALL_TARGET_R * sqrtf(avg_r);
        }
    }
}

void sensor_auto_calibrate_flfr(void)
{
    long sum_fl = 0;
    long sum_fr = 0;
    uint32_t count = 0;
    uint32_t start_time = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - start_time) < 1000U) {
        adc_update();

        sum_fl += adc_get_FL();
        sum_fr += adc_get_FR();
        count++;

        HAL_Delay(5);
    }

    if (count > 0U) {
        float avg_fl = (float)sum_fl / (float)count;
        float avg_fr = (float)sum_fr / (float)count;

        if (avg_fl > 50.0f) {
            sensor.scale_lfs = FRONT_REFERENCE * sqrtf(avg_fl);
        }

        if (avg_fr > 50.0f) {
            sensor.scale_rfs = FRONT_REFERENCE * sqrtf(avg_fr);
        }
    }
}

void sensor_update(void)
{
    if (!sensor.Active) {
        sensor.CrossTrackError = 0.0f;
        sensor.SteeringAdjustment = 0.0f;
        return;
    }

    /* 1. Đọc ADC thô */
    int raw_lss = adc_get_L();
    int raw_rss = adc_get_R();
    int raw_lfs = adc_get_FL();
    int raw_rfs = adc_get_FR();

    /* 2. Đổi ADC sang khoảng cách */
    int new_lss = (int)(
        sensor.scale_lss / safe_sqrt_adc(raw_lss)
    );

    int new_rss = (int)(
        sensor.scale_rss / safe_sqrt_adc(raw_rss)
    );

    int new_lfs = (int)(
        sensor.scale_lfs / safe_sqrt_adc(raw_lfs)
    );

    int new_rfs = (int)(
        sensor.scale_rfs / safe_sqrt_adc(raw_rfs)
    );

    /* 3. Khởi tạo bộ lọc bằng mẫu đầu tiên */
    if (!sensor.filter_initialized) {
        sensor.lss_val = new_lss;
        sensor.rss_val = new_rss;
        sensor.lfs_val = new_lfs;
        sensor.rfs_val = new_rfs;
        sensor.filter_initialized = true;
    } else {
        /* EMA: 70% giá trị cũ, 30% giá trị mới */
        sensor.lss_val =
            (sensor.lss_val * 7 + new_lss * 3) / 10;

        sensor.rss_val =
            (sensor.rss_val * 7 + new_rss * 3) / 10;

        sensor.lfs_val =
            (sensor.lfs_val * 7 + new_lfs * 3) / 10;

        sensor.rfs_val =
            (sensor.rfs_val * 7 + new_rfs * 3) / 10;
    }

    /* 4. Phát hiện tường */
    sensor.SeeLeftWall =
        (sensor.lss_val < LEFT_THRESHOLD);

    sensor.SeeRightWall =
        (sensor.rss_val < RIGHT_THRESHOLD);

    sensor.FrontSum =
        sensor.lfs_val + sensor.rfs_val;

    sensor.FrontDiff =
        sensor.lfs_val - sensor.rfs_val;

    sensor.SeeFrontWall =
        ((float)sensor.FrontSum / 2.0f < FRONT_THRESHOLD);

    /* 5. Tính sai số bám tường */
    float error = 0.0f;

    float right_error =
        WALL_TARGET_R - (float)sensor.rss_val;

    float left_error =
        WALL_TARGET_L - (float)sensor.lss_val;

    switch (sensor.steering_mode) {
        case STEER_NORMAL:
            if (sensor.SeeLeftWall && sensor.SeeRightWall) {
                error = -left_error + right_error;
            } else if (sensor.SeeLeftWall) {
                error = -2.0f * left_error;
            } else if (sensor.SeeRightWall) {
                error = 2.0f * right_error;
            }
            break;

        case STEER_LEFT_WALL:
            error = -2.0f * left_error;
            break;

        case STEER_RIGHT_WALL:
            error = 2.0f * right_error;
            break;

        case STEERING_OFF:
        default:
            error = 0.0f;
            break;
    }

    /* Giữ nguyên điều kiện chống kẹt mũi từ code gốc */
    if (sensor.FrontSum < FRONT_WALL_RELIABILITY_LIMIT) {
        error = 0.0f;
    }

    sensor.CrossTrackError = clamp_float(error, -15.0f, 15.0f);

    sensor_calculate_steering_adjustment();
}

bool sensor_occluded_left(void)
{
    return (sensor.lfs_val < 50 && sensor.rfs_val > 100);
}

bool sensor_occluded_right(void)
{
    return (sensor.rfs_val < 50 && sensor.lfs_val > 100);
}

uint16_t sensor_wait_start(void)
{
    uint16_t choice = NO_START;

    sensor_enable();

    while (choice == NO_START) {
        adc_update();
        sensor_update();

        int count = 0;

        while (sensor_occluded_left()) {
            count++;
            HAL_Delay(20);
            adc_update();
            sensor_update();
        }

        if (count > 3) {
            choice = LEFT_START;
            break;
        }

        count = 0;

        while (sensor_occluded_right()) {
            count++;
            HAL_Delay(20);
            adc_update();
            sensor_update();
        }

        if (count > 3) {
            choice = RIGHT_START;
            break;
        }
    }

    sensor_disable();

    return choice;
}

void IR_Update(void)
{
    adc_update();
    sensor_update();
}

float Get_Steering_Feedback(void)
{
    return sensor_get_steering_feedback();
}
