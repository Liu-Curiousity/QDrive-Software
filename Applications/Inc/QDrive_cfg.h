/**
 * @file        FOC_config.h
 * @brief 		用于定义FOC控制器的配置常量
 * @detail
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        26-5-28
 * @version 	V2.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于25-5-5
                V2.0.0创建于26-5-28, 添加硬件版本检测
 * @copyright   (c) 2026 QDrive
 * */

#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#ifdef __cplusplus

#include <cstdint>
#include "stm32g4xx.h"

class irqMutex {
public:
    irqMutex() {
        PRIMASK = __get_PRIMASK();
        __disable_irq();
    }

    ~irqMutex() {
        __set_PRIMASK(PRIMASK);
    }

private:
    uint32_t PRIMASK;
};

inline constexpr const char *FOC_HARDWARE_VERSIONS[] = {
    "unknown",
    "4310_6.1.0",
    "4310_6.2.1",
    "4310_6.2.2"
};
inline const char *FOC_HARDWARE_VERSION = FOC_HARDWARE_VERSIONS[0]; // 硬件版本

/*==========================环境配置==========================*/
void qdrive_delay_ms(uint32_t ms);
#define QDRIVE_DELAY_MS(ms)         qdrive_delay_ms(ms) // 延时函数,单位ms
#define QDRIVE_IRQ_MUTEX            irqMutex            // 中断锁

extern "C" {
#endif

#define FOC_SOFTWARE_VERSION "6.4.1"  // 软件版本

/*==========================电机参数==========================*/
#define FOC_KV                      33.0f   // KV值,单位rpm/V
#define FOC_POLE_PAIRS              14      // 极对数
#define FOC_NOMINAL_VOLTAGE         24      // 额定电压,单位V
#define FOC_PHASE_INDUCTANCE        4.74f   // 相电感,单位mH
#define FOC_PHASE_RESISTANCE        10.9f   // 相电阻,单位Ω
#define FOC_TORQUE_CONSTANT         0.27f   // 转矩常数,单位Nm/A

/*=========================驱动板参数==========================*/
#define FOC_MAX_CURRENT             1.65f   // 最大电流,单位A
#define FOC_ABSOLUTE_MIN_VOLTAGE    6.0f    // 绝对最小电压,单位V
#define FOC_ABSOLUTE_MAX_VOLTAGE    27.0f   // 绝对最大电压,单位V

/*==========================配置参数==========================*/
#define FOC_MAX_SPEED               100.0f  // 最大转速,单位rad/s

#define FOC_CURRENT_KP              8.7f
#define FOC_CURRENT_KI              17000.0f
#define FOC_CURRENT_KD              0.0f
#define FOC_SPEED_KP                0.029f
#define FOC_SPEED_KI                3.7f
#define FOC_SPEED_KD                0.0f
#define FOC_ANGLE_KP                100.0f
#define FOC_ANGLE_KI                0.0f
#define FOC_ANGLE_KD                0.0f

/*=========================通信参数==========================*/
#define MAX_ANGLE                   ((float)(2 * M_PI)) // rad
#define MAX_STEP_ANGLE              ((float)(2 * M_PI)) // rad
#define MAX_SPEED                   100.0f              // rad/s
#define MAX_TORQUE                  0.45f               // Nm
#define MAX_ACCEL                   5000.0f             // rad/(s^2)
#define MAX_KP                      2.5f                // Nm/rad
#define MAX_KD                      0.5f                // Nm/(rad/s)

#ifdef __cplusplus
}
#endif

#endif //FOC_CONFIG_H
