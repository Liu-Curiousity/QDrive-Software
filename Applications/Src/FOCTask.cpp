/**
 * @file        FOCTask.cpp
 * @brief       FOC控制任务
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-6-14
 * @version     V1.1.3
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-2-16
 *		        V1.0.1创建于2022-4-11, 适配滤波器重构
 *		        V1.1.0创建于2025-4-30, 优化启动流程,添加储存功能
 *		        V1.1.1创建于2025-5-4, 优化ADC采样方式
 *		        V1.1.2创建于2025-12-27, 适配QD4310重构
 *		        V1.1.3创建于2026-6-14, 适配PID重构
 * @copyright   (c) 2026 QDrive
 */

#include "task_public.h"
#include "QDrive.h"
#include "QDrive_cfg.h"
#include "tim.h"
#include "spi.h"
#include "adc.h"
#include "cmsis_os2.h"
#include "Encoder_MT6826S.h"
#include "BLDC_Driver_DRV8300.h"
#include "CurrentSensor_Embed.h"
#include "filters.h"
#include "QD4310.h"
#include "QD4310Storage.h"

static BLDC_Driver_DRV8300 bldc_driver(&htim1, 2125);
static Encoder_MT6826S bldc_encoder(SPI1_CSn_GPIO_Port, SPI1_CSn_Pin, &hspi1);
static CurrentSensor_Embed current_sensor(&hadc1, &hadc2);

static LowPassFilter_2_Order CurrentQFilter(1.0f / FOC_CURRENT_CTRL_FREQUENCY, FOC_CURRENT_FILTER_CUTOFF);
static LowPassFilter_2_Order CurrentDFilter(1.0f / FOC_CURRENT_CTRL_FREQUENCY, FOC_CURRENT_FILTER_CUTOFF);
static LowPassFilter_2_Order SpeedFilter(1.0f / FOC_CURRENT_CTRL_FREQUENCY, FOC_SPEED_FILTER_CUTOFF);

QD4310 qd4310(FOC_POLE_PAIRS, FOC_CTRL_FREQUENCY, FOC_CURRENT_CTRL_FREQUENCY,
              CurrentQFilter, CurrentDFilter, SpeedFilter,
              bldc_driver, bldc_encoder, current_sensor,
              PID(PID::delta_type,
                  FOC_CURRENT_KP,
                  FOC_CURRENT_KI,
                  FOC_CURRENT_KD,
                  1.0f / FOC_CURRENT_CTRL_FREQUENCY,
                  INFINITY,
                  -INFINITY,
                  1.0f,
                  -1.0f
              ),
              PID(PID::delta_type,
                  FOC_CURRENT_KP,
                  FOC_CURRENT_KI,
                  FOC_CURRENT_KD,
                  1.0f / FOC_CURRENT_CTRL_FREQUENCY,
                  INFINITY,
                  -INFINITY,
                  1.0f,
                  -1.0f
              ),
              PID(PID::position_type,
                  FOC_SPEED_KP,
                  FOC_SPEED_KI,
                  FOC_SPEED_KD,
                  1.0f / FOC_CTRL_FREQUENCY,
                  FOC_SPEED_INTEGRAL_LIMIT,
                  -FOC_SPEED_INTEGRAL_LIMIT
              ),
              PID(PID::position_type,
                  FOC_ANGLE_KP,
                  FOC_ANGLE_KI,
                  FOC_ANGLE_KD,
                  1.0f / FOC_CTRL_FREQUENCY,
                  FOC_ANGLE_INTEGRAL_LIMIT,
                  -FOC_ANGLE_INTEGRAL_LIMIT
              )
);

QDrive& qdrive = *reinterpret_cast<QDrive *>(&qd4310);

void StartFOCTask(void *argument) {
    QD4310Storage::load_parameters();
    CurrentQFilter.setFc(config.current_filter_cutoff);
    CurrentDFilter.setFc(config.current_filter_cutoff);
    SpeedFilter.setFc(config.speed_filter_cutoff);
    HAL_TIM_Base_Start_IT(&htim6);            // 开启速度环位置环中断控制
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); //开启PWM输出,用于触发ADC采样
    qd4310.init();                            // 初始化FOC
    qd4310.enable();                          // 使能FOC
    while (true) {
        qd4310.error_detect();
        delay(1);
    }
}

__attribute__((section(".ccmram_func")))
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (&hadc1 == hadc) {
        current_sensor.update();

        static uint8_t count = 0;
        if (++count >= 20) {
            count = 0;
            // 先读取上一轮结果，读取 DR 会清除对应 ADC 的 EOC。
            if (!LL_ADC_REG_IsConversionOngoing(hadc1.Instance) &&
                !LL_ADC_REG_IsConversionOngoing(hadc2.Instance)) {
                if (LL_ADC_IsActiveFlag_EOC(hadc1.Instance)) {
                    const uint16_t adc_value = LL_ADC_REG_ReadConversionData12(hadc1.Instance);
                    qd4310.update_voltage(adc_value / 4095.0f * 3.3f / 2 * 17);
                }
                if (LL_ADC_IsActiveFlag_EOC(hadc2.Instance)) {
                    (void)LL_ADC_REG_ReadConversionData12(hadc2.Instance);
                }

                // 仅在安全的 PWM 相位启动下一轮双 ADC 常规转换。
                if (!__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim1)) {
                    LL_ADC_REG_StartConversion(hadc1.Instance);
                }
            }
        }

        qd4310.loop_ctrl();
    }
}

__attribute__((section(".ccmram_func")))
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (&htim6 == htim) {
        qd4310.ctrl_isr();
    }
}
