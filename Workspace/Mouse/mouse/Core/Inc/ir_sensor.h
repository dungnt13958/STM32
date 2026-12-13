
#include "ir_sensor.h"

Sensors sensor;

/* Hệ số lọc: càng nhỏ thì càng mượt nhưng phản hồi chậm hơn */
#define IR_FILTER_ALPHA       0.35f
#define IR_START_THRESHOLD    100U

static float IR_Filter(float input, float previous)
{
    return previous + IR_FILTER_ALPHA * (input - previous);
}

static int IR_Clamp_To_Int(float value)
{
    if (value < 0.0f) {
        return 0;
    }

    if (value > 4095.0f) {
        return 4095;
    }

    return (int)(value + 0.5f);
}

void sensor_init(void)
{
    sensor.LastSteeringError = 0.0f;
    sensor.Active = true;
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

    sensor.scale_lss = 1.0f;
    sensor.scale_rss = 1.0f;
    sensor.scale_lfs = 1.0f;
    sensor.scale_rfs = 1.0f;

    sensor.steering_mode = STEER_NORMAL;
    sensor.filter_initialized = false;

    adc_begin();
}

void sensor_enable(void)
{
    sensor.Active = true;
}

void sensor_disable(void)
{
    sensor.Active = false;
    sensor.SteeringAdjustment = 0.0f;
}

void sensor_set_steering_mode(SteeringMode mode)
{
    sensor.steering_mode = mode;
}

void sensor_update(void)
{
    float fl, l, r, fr;

    if (!sensor.Active) {
        return;
    }

    /* Đọc 4 cảm biến thông qua driver ADC */
    adc_update();

    fl = (float)adc_get_FL();
    l  = (float)adc_get_L();
    r  = (float)adc_get_R();
    fr = (float)adc_get_FR();

    if (!sensor.filter_initialized) {
        sensor.lfs_val = (int)fl;
        sensor.lss_val = (int)l;
        sensor.rss_val = (int)r;
        sensor.rfs_val = (int)fr;
        sensor.filter_initialized = true;
    } else {
        sensor.lfs_val = IR_Clamp_To_Int(
            IR_Filter(fl, (float)sensor.lfs_val));

        sensor.lss_val = IR_Clamp_To_Int(
            IR_Filter(l, (float)sensor.lss_val));

        sensor.rss_val = IR_Clamp_To_Int(
            IR_Filter(r, (float)sensor.rss_val));

        sensor.rfs_val = IR_Clamp_To_Int(
            IR_Filter(fr, (float)sensor.rfs_val));
    }

    sensor.FrontSum = sensor.lfs_val + sensor.rfs_val;
    sensor.FrontDiff = sensor.lfs_val - sensor.rfs_val;

    sensor.SeeLeftWall =
        (sensor.lss_val >= (int)LEFT_THRESHOLD);

    sensor.SeeRightWall =
        (sensor.rss_val >= (int)RIGHT_THRESHOLD);

    sensor.SeeFrontWall =
        (sensor.FrontSum >= (int)FRONT_THRESHOLD);

    sensor.CrossTrackError = 0.0f;

    if (sensor.SeeLeftWall && sensor.SeeRightWall) {
        sensor.CrossTrackError =
            (float)sensor.lss_val - (float)sensor.rss_val;
    } else if (sensor.SeeLeftWall) {
        sensor.CrossTrackError =
            (float)sensor.lss_val - (float)LEFT_THRESHOLD;
    } else if (sensor.SeeRightWall) {
        sensor.CrossTrackError =
            (float)RIGHT_THRESHOLD - (float)sensor.rss_val;
    }

    sensor.LastSteeringError = sensor.CrossTrackError;

    sensor.SteeringAdjustment =
        sensor_calculate_steering_adjustment();
}

void IR_Update(void)
{
    sensor_update();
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

float Get_Steering_Feedback(void)
{
    return sensor_get_steering_feedback();
}

float sensor_get_cross_track_error(void)
{
    return sensor.CrossTrackError;
}

float sensor_calculate_steering_adjustment(void)
{
    float output;

    if (!sensor.Active || sensor.steering_mode == STEERING_OFF) {
        return 0.0f;
    }

    output = sensor.CrossTrackError * STEERING_KP;

    if (output > STEERING_ADJUST_LIMIT) {
        output = STEERING_ADJUST_LIMIT;
    } else if (output < -STEERING_ADJUST_LIMIT) {
        output = -STEERING_ADJUST_LIMIT;
    }

    return output;
}

/*
 * Hàm này quy đổi theo hệ số hiệu chuẩn do người dùng cung cấp.
 * sensor_value phải lớn hơn 0; k_constant phải được hiệu chuẩn
 * theo đặc tính cảm biến thực tế.
 */
float sensor_get_distance(float sensor_value, float k_constant)
{
    if (sensor_value <= 0.0f || k_constant <= 0.0f) {
        return 0.0f;
    }

    return k_constant / sensor_value;
}

void sensor_auto_calibrate_lr(void)
{
    sensor.scale_lss = 1.0f;
    sensor.scale_rss = 1.0f;
}

void sensor_auto_calibrate_flfr(void)
{
    sensor.scale_lfs = 1.0f;
    sensor.scale_rfs = 1.0f;
}

bool sensor_occluded_left(void)
{
    return sensor.SeeLeftWall;
}

bool sensor_occluded_right(void)
{
    return sensor.SeeRightWall;
}

uint16_t sensor_wait_start(void)
{
    while (1) {
        sensor_update();

        if (sensor.FrontSum >= (int)IR_START_THRESHOLD) {
            return NO_START;
        }

        if (sensor.SeeLeftWall) {
            return LEFT_START;
        }

        if (sensor.SeeRightWall) {
            return RIGHT_START;
        }
    }
}
