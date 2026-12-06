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
#include "sys_public.h"

inline constexpr const char *FOC_HARDWARE_VERSIONS[] = {
    "unknown",
    "4310_6.1.0",
    "4310_6.2.1",
    "4310_6.2.2"
};
inline const char *FOC_HARDWARE_VERSION = FOC_HARDWARE_VERSIONS[0]; // 硬件版本

/*==========================环境配置==========================*/
#define QDRIVE_DELAY_MS(ms)         delay_ms(ms)    // 延时函数,单位ms
#define QDRIVE_IRQ_MUTEX            irqMutex        // 中断锁

extern "C" {
#endif

#define FOC_SOFTWARE_VERSION "6.4.1"  // 软件版本

/*==========================电机参数==========================*/
#define FOC_KV                      33.0f   // KV值,单位rpm/V
#define FOC_POLE_PAIRS              14.0f   // 极对数
#define FOC_NOMINAL_VOLTAGE         24.0f   // 额定电压,单位V
#define FOC_PHASE_INDUCTANCE        4.74f   // 相电感,单位mH
#define FOC_PHASE_RESISTANCE        10.9f   // 相电阻,单位Ω
#define FOC_TORQUE_CONSTANT         0.27f   // 转矩常数,单位Nm/A
#define FOC_GEAR_RATIO              1.0f    // 电机转数与输出转数之比

/*=========================驱动板参数==========================*/
#define FOC_MAX_CURRENT             1.65f   // 最大电流,单位A
#define FOC_DEFAULT_UNDERVOLTAGE    6.0f    // 默认欠压阈值,单位V
#define FOC_DEFAULT_OVERVOLTAGE     27.0f   // 默认过压阈值,单位V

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

#ifdef __cplusplus
}
#endif

#endif //FOC_CONFIG_H
