
#include "adc.h"

ADC_Sensor adc;

/* Delay ngắn để LED IR và mạch thu ổn định.
   Thời gian thực tế phụ thuộc clock CPU và compiler. */
static void ADC_Delay_Peak(void)
{
    for (volatile uint32_t i = 0U; i < 600U; i++) {
        __NOP();
    }
}

/* Đọc một kênh ADC1, kết quả 12-bit: 0..4095 */
static uint16_t ADC_Read_Channel(uint8_t channel)
{
    /* Chọn một kênh trong regular sequence */
    ADC1->SQR1 = 0U;
    ADC1->SQR3 = (uint32_t)channel;

    /* Xóa EOC cũ bằng cách đọc DR nếu còn dữ liệu */
    if (ADC1->SR & ADC_SR_EOC) {
        (void)ADC1->DR;
    }

    /* Bắt đầu chuyển đổi */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    /* Chờ hoàn tất chuyển đổi */
    while ((ADC1->SR & ADC_SR_EOC) == 0U) {
    }

    return (uint16_t)(ADC1->DR & 0x0FFFU);
}

static uint16_t ADC_Positive_Difference(uint16_t peak, uint16_t ambient)
{
    if (peak > ambient) {
        return (uint16_t)(peak - ambient);
    }

    return 0U;
}

void adc_begin(void)
{
    /* Clock GPIOA, GPIOB và ADC1 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN |
                    RCC_AHB1ENR_GPIOBEN;

    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;

    /* Đảm bảo clock GPIO đã được bật */
    (void)RCC->AHB1ENR;

    /* PA2, PA3, PA4, PA5: Analog mode */
    GPIOA->MODER &= ~((3U << (2U * 2U)) |
                      (3U << (3U * 2U)) |
                      (3U << (4U * 2U)) |
                      (3U << (5U * 2U)));

    GPIOA->MODER |=  ((3U << (2U * 2U)) |
                      (3U << (3U * 2U)) |
                      (3U << (4U * 2U)) |
                      (3U << (5U * 2U)));

    /* Không bật pull-up/pull-down cho chân ADC */
    GPIOA->PUPDR &= ~((3U << (2U * 2U)) |
                      (3U << (3U * 2U)) |
                      (3U << (4U * 2U)) |
                      (3U << (5U * 2U)));

    /* PB6, PB7: Output điều khiển LED IR */
    GPIOB->MODER &= ~((3U << (6U * 2U)) |
                      (3U << (7U * 2U)));

    GPIOB->MODER |=  ((1U << (6U * 2U)) |
                      (1U << (7U * 2U)));

    GPIOB->OTYPER &= ~((1U << 6U) | (1U << 7U));

    GPIOB->OSPEEDR |= ((3U << (6U * 2U)) |
                       (3U << (7U * 2U)));

    GPIOB->PUPDR &= ~((3U << (6U * 2U)) |
                      (3U << (7U * 2U)));

    /* Tắt cả hai LED IR khi khởi tạo */
    GPIOB->BSRR = GPIO_BSRR_BR6 | GPIO_BSRR_BR7;

    /* ADC clock = PCLK2 / 4 */
    ADC->CCR &= ~(3U << 16U);
    ADC->CCR |=  (1U << 16U);

    /* Reset cấu hình ADC1 */
    ADC1->CR1 = 0U;
    ADC1->CR2 = 0U;
    ADC1->SQR1 = 0U;

    /* Sample time = 480 ADC cycles cho channels 2..5 */
    ADC1->SMPR2 &= ~((7U << (3U * ADC_CH_SENFL)) |
                    (7U << (3U * ADC_CH_SENL))  |
                    (7U << (3U * ADC_CH_SENR))  |
                    (7U << (3U * ADC_CH_SENFR)));

    ADC1->SMPR2 |=  ((7U << (3U * ADC_CH_SENFL)) |
                    (7U << (3U * ADC_CH_SENL))  |
                    (7U << (3U * ADC_CH_SENR))  |
                    (7U << (3U * ADC_CH_SENFR)));

    /* Bật ADC1 */
    ADC1->CR2 |= ADC_CR2_ADON;

    for (volatile uint32_t i = 0U; i < 1000U; i++) {
        __NOP();
    }

    /* Khởi tạo dữ liệu debug */
    for (uint32_t i = 0U; i < 4U; i++) {
        adc.final_val[i] = 0U;
        adc.raw_amb[i] = 0U;
        adc.raw_peak[i] = 0U;
    }
}

void adc_update(void)
{
    uint16_t amb_fl, amb_l, amb_r, amb_fr;
    uint16_t peak_fl, peak_l, peak_r, peak_fr;

    /* -----------------------------------------------------
       CỤM 1: PB6 bật LED IR1, đọc FL và R
       ----------------------------------------------------- */
    amb_fl = ADC_Read_Channel(ADC_CH_SENFL);
    amb_r  = ADC_Read_Channel(ADC_CH_SENR);

    adc.raw_amb[0] = amb_fl;
    adc.raw_amb[2] = amb_r;

    GPIOB->BSRR = GPIO_BSRR_BS6;
    ADC_Delay_Peak();

    peak_fl = ADC_Read_Channel(ADC_CH_SENFL);
    peak_r  = ADC_Read_Channel(ADC_CH_SENR);

    GPIOB->BSRR = GPIO_BSRR_BR6;

    adc.raw_peak[0] = peak_fl;
    adc.raw_peak[2] = peak_r;

    adc.final_val[0] = ADC_Positive_Difference(peak_fl, amb_fl);
    adc.final_val[2] = ADC_Positive_Difference(peak_r, amb_r);

    /* -----------------------------------------------------
       CỤM 2: PB7 bật LED IR2, đọc L và FR
       ----------------------------------------------------- */
    amb_l  = ADC_Read_Channel(ADC_CH_SENL);
    amb_fr = ADC_Read_Channel(ADC_CH_SENFR);

    adc.raw_amb[1] = amb_l;
    adc.raw_amb[3] = amb_fr;

    GPIOB->BSRR = GPIO_BSRR_BS7;
    ADC_Delay_Peak();

    peak_l  = ADC_Read_Channel(ADC_CH_SENL);
    peak_fr = ADC_Read_Channel(ADC_CH_SENFR);

    GPIOB->BSRR = GPIO_BSRR_BR7;

    adc.raw_peak[1] = peak_l;
    adc.raw_peak[3] = peak_fr;

    adc.final_val[1] = ADC_Positive_Difference(peak_l, amb_l);
    adc.final_val[3] = ADC_Positive_Difference(peak_fr, amb_fr);
}

uint16_t adc_get_FL(void)
{
    return adc.final_val[0];
}

uint16_t adc_get_L(void)
{
    return adc.final_val[1];
}

uint16_t adc_get_R(void)
{
    return adc.final_val[2];
}

uint16_t adc_get_FR(void)
{
    return adc.final_val[3];
}
