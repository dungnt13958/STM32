
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"
#include "system_ui.h"
#include "adc.h"
#include "ir_sensor.h"

int main(void)
{
    HAL_Init();
    SystemClock_Config_100MHz();

    /* Khởi tạo giao diện LED và nút nhấn */
    UI_Init();

    /* Khởi tạo ADC và 4 cảm biến IR */
    sensor_init();

    while (1)
    {
        /* Cập nhật dữ liệu ADC raw và giá trị đã trừ ánh sáng nền */
        sensor_update();

        /* Có thể theo dõi các biến này trong Live Expressions:
           adc.raw_amb[0..3]
           adc.raw_peak[0..3]
           adc.final_val[0..3]
           sensor.lfs_val
           sensor.lss_val
           sensor.rss_val
           sensor.rfs_val
        */
    }
}
