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

#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>
#include "sys_public.h"

inline constexpr uint32_t FOC_HARDWARE_VERSIONS[] = {
    0x0000'00'00,
    0x0006'01'00,
    0x0006'02'01,
    0x0006'02'02
};
inline uint32_t FOC_HARDWARE_VERSION = FOC_HARDWARE_VERSIONS[0]; // 硬件版本

/*==========================环境配置==========================*/
inline auto QDRIVE_DELAY_MS(const uint32_t ms) {
    return delay_ms(ms);
}

using QDRIVE_IRQ_MUTEX = irqMutex;

inline constexpr uint32_t FOC_SOFTWARE_VERSION   = 0x0006'05'00u;   // 软件版本
inline constexpr uint32_t FOC_BOOTLOADER_VERSION = 0x0000'00'00u;   // Bootloader版本
inline constexpr uint32_t FOC_PRODUCT_ID         = 4310u << 16;     // 产品ID

/*==========================电机参数==========================*/
inline constexpr float FOC_KV                 = 33.0f;  // KV值,单位rpm/V
inline constexpr uint32_t FOC_POLE_PAIRS      = 14;     // 极对数
inline constexpr float FOC_MOTOR_WEIGHT       = 127.0f; // 电机重量,单位g
inline constexpr float FOC_INERTIA            = 202.0f; // 转动惯量,单位g·cm²
inline constexpr float FOC_PHASE_INDUCTANCE   = 4.74f;  // 相电感,单位mH
inline constexpr float FOC_PHASE_RESISTANCE   = 10.9f;  // 相电阻,单位Ω
inline constexpr float FOC_TORQUE_CONSTANT    = 0.172f;  // 转矩常数,单位Nm/A
inline constexpr float FOC_GEAR_RATIO         = 1.0f;   // 电机转数与输出转数之比

/*=========================驱动板参数==========================*/
inline constexpr float FOC_MAX_CURRENT      = 1.65f;    // 最大电流,单位A
inline constexpr float FOC_UNDERVOLTAGE     = 6.0f;     // 默认欠压阈值,单位V
inline constexpr float FOC_OVERVOLTAGE      = 27.0f;    // 默认过压阈值,单位V
inline constexpr float FOC_OVERTEMPERATURE  = 100.0f;   // 默认过温保护阈值,单位℃

/*==========================配置参数==========================*/
inline constexpr float FOC_MAX_SPEED  = 100.0f;     // 最大转速,单位rad/s

inline constexpr float FOC_CURRENT_KP = 8.7f;
inline constexpr float FOC_CURRENT_KI = 17000.0f;
inline constexpr float FOC_CURRENT_KD = 0.0f;
inline constexpr float FOC_SPEED_KP   = 0.0085f;
inline constexpr float FOC_SPEED_KI   = 0.5f;
inline constexpr float FOC_SPEED_KD   = 0.0f;
inline constexpr float FOC_SPEED_INTEGRAL_LIMIT = 0.13f;
inline constexpr float FOC_ANGLE_KP   = 50.0f;
inline constexpr float FOC_ANGLE_KI   = 0.0f;
inline constexpr float FOC_ANGLE_KD   = 0.0f;
inline constexpr float FOC_ANGLE_INTEGRAL_LIMIT = INFINITY;

inline constexpr float FOC_PMAX = std::numbers::pi_v<float>;
inline constexpr float FOC_VMAX = 100.0f;
inline constexpr float FOC_TMAX = FOC_TORQUE_CONSTANT * FOC_MAX_CURRENT;
inline constexpr float FOC_AMAX = 2500.0f;
inline constexpr float FOC_KPMAX = 2.5f;
inline constexpr float FOC_KDMAX = 0.5f;

inline constexpr uint16_t FOC_CTRL_FREQUENCY         = 5000;
inline constexpr uint16_t FOC_CURRENT_CTRL_FREQUENCY = 20000;
inline constexpr float FOC_CURRENT_FILTER_CUTOFF = 1500.0f;
inline constexpr float FOC_SPEED_FILTER_CUTOFF   = 300.0f;
