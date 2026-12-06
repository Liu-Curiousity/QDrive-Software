/**
 * @file        QD4310.cpp
 * @brief       QD4310电机控制库
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-11-25
 * @version     V1.4.1
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-12-28, 将FOC非核心功能剥离,使用QD4310类集FOC实现解耦
 *		        V1.0.1创建于2026-1-9, 添加更多错误判断
 *		        V1.0.2创建于2026-3-8, 优化储存函数接口、优化qd4310设置api
 *		        V1.1.0创建于2026-3-9, 添加UART波特率设置功能
 *		        V1.2.0创建于2026-3-29, restore移至QD4310类内
 *		        V1.2.1创建于2026-5-5, 调整PID参数存储位置
 *		        V1.3.0创建于2026-5-30, 优化初始化时从储存器读取参数的流程,添加清除校准数据的功能
 *		        V1.3.1修改于2026-6-14,适配PID重构,修复若干问题
 *		        V1.4.0修改于2026-7-2,添加错误检测
 *		        V1.4.1修改于2026-11-25,电压错误添加消抖，防止误报
 * @copyright   (c) 2026 QDrive
 */

#include "QD4310.h"
#include "QDrive_cfg.h"
#include "main.h"

bool QD4310::start() {
    if (error_code == NoError) QDriveExt::start();
    return is_started();
}

auto QD4310::calibrate() -> CalibrationStatus {
    if (error_code & VoltageError) return CalibrationStatus::VoltageError;
    if (error_code & ~(CalibrationError | TimeoutError)) return CalibrationStatus::EnvironmentError;
    return QDriveExt::calibrate();
}

auto QD4310::anticogging_calibrate() -> CalibrationStatus {
    if (error_code != NoError) return CalibrationStatus::EnvironmentError;
    return QDriveExt::anticogging_calibrate();
}

bool QD4310::set_zero_position() {
    if (is_started()) return false;
    zero_pos = QDriveExt::get_angle();
    return true;
}

bool QD4310::ctrl(CtrlType ctrl_type, float value, float param1, float param2, float param3, float param4) {
    if (!is_started() || error_code != NoError) return false;
    if (ctrl_type == CtrlType::AngleCtrl || ctrl_type == CtrlType::MitCtrl) {
        value = wrap(value + zero_pos);
    }
    QDriveExt::ctrl(ctrl_type, value, param1, param2, param3, param4);
    return true;
}

auto QD4310::error_detect() -> ErrorCode {
    if (timeout != 0) {
        timeout_time += 0.001f; // 每次调用增加1ms
        if (timeout_time > timeout) {
            ctrl(CtrlType::CurrentCtrl, 0); // 超时后强制电流控制为0
            error_code = static_cast<ErrorCode>(error_code | TimeoutError);
        }
    } else {
        error_code = static_cast<ErrorCode>(error_code & ~TimeoutError);
    }
    const float voltage = get_voltage();
    if (voltage < undervoltage_threshold || voltage > overvoltage_threshold) {
        if (voltage_error_count < VOLTAGE_ERROR_DEBOUNCE_COUNT) {
            ++voltage_error_count;
        }
        if (voltage_error_count >= VOLTAGE_ERROR_DEBOUNCE_COUNT) {
            error_code = static_cast<ErrorCode>(error_code | VoltageError);
        }
    } else {
        voltage_error_count = 0;
        error_code = static_cast<ErrorCode>(error_code & ~VoltageError);
    }
    if (!is_calibrated()) {
        error_code = static_cast<ErrorCode>(error_code | CalibrationError);
    } else {
        error_code = static_cast<ErrorCode>(error_code & ~CalibrationError);
    }
    // 如果有除timeout以外的错误,则闪报警灯
    if (error_code & ~TimeoutError) {
        stop();
        HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_SET);
        static uint16_t count = 0;
        count = (count + 1) % 100; // 1kHz/100/2 = 5Hz
        if (count == 0) HAL_GPIO_TogglePin(LED_R_GPIO_Port, LED_R_Pin);
    } else if (is_started()) {
        HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
    }
    return error_code;
}

void QD4310::clear_errors() {
    irqMutex mutex;
    timeout_time = 0.0f;
    error_code = static_cast<ErrorCode>(error_code & (CalibrationError | VoltageError));
}
