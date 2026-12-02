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
#include "FreeRTOS.h"
#include "task.h"
#include "task_public.h"
#include <cstddef>
#include <numbers>
#include "usart.h"

using namespace std;

namespace {
    constexpr uint32_t BASE_CALIBRATION_ADDRESS = 0x000;
    constexpr uint32_t ZERO_POSITION_ADDRESS = 0x100;
    constexpr uint32_t PARAMETERS_ADDRESS = 0x200;
    constexpr uint32_t ANTICOGGING_ADDRESS = 0x800;
    constexpr uint32_t STORAGE_MAGIC = 0x51443431;

    struct BaseCalibration {
        float zero_electric_angle;
        float iu_offset;
        float iv_offset;
        float phase_resistance;
        float phase_inductance;
        uint32_t encoder_direction;
    };

    struct Parameters {
        float speed_kp;
        float speed_ki;
        float speed_kd;
        float angle_kp;
        float angle_ki;
        float angle_kd;
        float max_speed;
        float max_current;
        float timeout;
        uint32_t uart_baud_rate;
        uint32_t id;
        uint32_t can_baud_rate;
    };
}

void QD4310::init() {
    // 1.初始化flash
    if (!storage.initialized)
        storage.init();
    // 2.从flash中读取数据
    load_storage();
    // 3.初始化FOC
    QDriveExt::init();
}

bool QD4310::start() {
    if (error_code == NoError) QDriveExt::start();
    if (is_started()) return true;
    else return false;
}

bool QD4310::stop() {
    QDriveExt::stop();
    if (!is_started()) {
        QDriveExt::ctrl(CtrlType::CurrentCtrl, 0);
        return true;
    }
    return false;
}

auto QD4310::calibrate() -> CalibrationStatus {
    if (error_code & VoltageError) return CalibrationStatus::VoltageError;          // 如果电压异常,则不能校准
    if (error_code & ~CalibrationError) return CalibrationStatus::EnvironmentError; // 如果有错误,则不能校准
    const auto status = QDriveExt::calibrate();
    if (status == CalibrationStatus::Success) {
        const BaseCalibration calibration{
            zero_electric_angle, iu_offset, iv_offset, phase_resistance, phase_inductance, encoder_direction
        };
        if (!store_record(BASE_CALIBRATION_ADDRESS, &calibration, sizeof(calibration)))
            return CalibrationStatus::OtherError;
    }
    return status;
}

void QD4310::anticogging_calibrate() {
    if (error_code != NoError) return; // 如果有错误,则不能校准
    if (QDriveExt::anticogging_calibrate() == CalibrationStatus::Success)
        store_record(ANTICOGGING_ADDRESS, anticogging_map, map_len * sizeof(*anticogging_map));
}

bool QD4310::ctrl(CtrlType ctrl_type, float value, float param1, float param2, float param3, float param4) {
    if (!is_started()) return false;
    if (error_code != NoError) return false;
    if (ctrl_type == CtrlType::AngleCtrl) {
        value = wrap(value + zero_pos);
    }
    QDriveExt::ctrl(ctrl_type, value, param1, param2, param3, param4);
    return true;
}

bool QD4310::set_id(const uint8_t new_id) {
    id = new_id;
    return true;
}

bool QD4310::set_timeout(const float new_timeout) {
    if (new_timeout < 0) return false; // timeout必须大于0
    timeout = new_timeout;
    return true;
}

bool QD4310::set_PID(const std::optional<float>& pid_speed_kp,
                     const std::optional<float>& pid_speed_ki,
                     const std::optional<float>& pid_speed_kd,
                     const std::optional<float>& pid_angle_kp,
                     const std::optional<float>& pid_angle_ki,
                     const std::optional<float>& pid_angle_kd) {
    if (pid_speed_kp) pid_speed.kp = pid_speed_kp.value();
    if (pid_speed_ki) pid_speed.ki = pid_speed_ki.value();
    if (pid_speed_kd) pid_speed.kd = pid_speed_kd.value();
    if (pid_angle_kp) pid_angle.kp = pid_angle_kp.value();
    if (pid_angle_ki) pid_angle.ki = pid_angle_ki.value();
    if (pid_angle_kd) pid_angle.kd = pid_angle_kd.value();
    return true;
}

bool QD4310::set_zero_position(const std::optional<float> position) {
    if (is_started()) return false; // 如果电机已经启动,则不能设置零点
    zero_pos = wrap(zero_pos + position.value_or(get_angle()), 0, 2 * numbers::pi_v<float>);
    return store_record(ZERO_POSITION_ADDRESS, &zero_pos, sizeof(zero_pos));
}

bool QD4310::set_uart_baudrate(const uint32_t baudrate) {
    if (baudrate < 50'000 || baudrate > 10'000'000) return false; // 波特率必须在50'000-10'000'000之间
    if (baudrate == uart_baudrate) return true;
    HAL_UART_DeInit(&huart3);
    huart3.Init.BaudRate = baudrate;
    if (HAL_UART_Init(&huart3) != HAL_OK) {
        Error_Handler();
    }
    // 软件触发进HAL_UART_ErrorCallback,以重新开启接受
    HAL_UART_ErrorCallback(&huart3);
    uart_baudrate = baudrate;
    return true;
}

bool CAN_SetBaudRate(uint32_t baudrate);

bool QD4310::set_can_baudrate(const uint32_t baudrate) {
    if (baudrate == can_baudrate) return true;
    if (!CAN_SetBaudRate(baudrate)) return false;
    can_baudrate = baudrate;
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
    if (get_voltage() < FOC_ABSOLUTE_MIN_VOLTAGE || get_voltage() > FOC_ABSOLUTE_MAX_VOLTAGE) {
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

void QD4310::restore_parameters() {
    set_PID(FOC_SPEED_KP, FOC_SPEED_KI, FOC_SPEED_KD,
            FOC_ANGLE_KP, FOC_ANGLE_KI, FOC_ANGLE_KD);
    set_speed_limit(FOC_MAX_SPEED);
    set_current_limit(FOC_MAX_CURRENT);
    set_id(0);
    set_timeout(0);
    set_uart_baudrate(115200);
    set_can_baudrate(DEFAULT_CAN_BAUDRATE);
}

bool QD4310::store_parameters() {
    const Parameters parameters{
        pid_speed.kp, pid_speed.ki, pid_speed.kd,
        pid_angle.kp, pid_angle.ki, pid_angle.kd,
        max_speed, max_current, timeout, uart_baudrate, id, can_baudrate
    };
    return store_record(PARAMETERS_ADDRESS, &parameters, sizeof(parameters));
}

void QD4310::load_storage() {
    BaseCalibration calibration;
    if (load_record(BASE_CALIBRATION_ADDRESS, &calibration, sizeof(calibration))) {
        zero_electric_angle = calibration.zero_electric_angle;
        iu_offset = calibration.iu_offset;
        iv_offset = calibration.iv_offset;
        phase_resistance = calibration.phase_resistance;
        phase_inductance = calibration.phase_inductance;
        encoder_direction = calibration.encoder_direction;
        calibrated = true;
    }

    Parameters parameters{};
    parameters.can_baud_rate = DEFAULT_CAN_BAUDRATE;
    if (load_record(PARAMETERS_ADDRESS, &parameters, sizeof(parameters)) ||
        load_record(PARAMETERS_ADDRESS, &parameters, offsetof(Parameters, can_baud_rate))) {
        set_PID(parameters.speed_kp, parameters.speed_ki, parameters.speed_kd,
                parameters.angle_kp, parameters.angle_ki, parameters.angle_kd);
        set_speed_limit(parameters.max_speed);
        set_current_limit(parameters.max_current);
        set_id(parameters.id);
        set_timeout(parameters.timeout);
        set_uart_baudrate(parameters.uart_baud_rate);
        set_can_baudrate(parameters.can_baud_rate);
    }

    load_record(ZERO_POSITION_ADDRESS, &zero_pos, sizeof(zero_pos));
    anticogging_calibrated = load_record(ANTICOGGING_ADDRESS, anticogging_map, map_len * sizeof(*anticogging_map));
}

bool QD4310::load_record(const uint32_t address, void *data, const uint32_t size) {
    uint32_t magic;
    return storage.read(address + size, &magic, sizeof(magic)) && magic == STORAGE_MAGIC &&
           storage.read(address, data, size);
}

bool QD4310::store_record(const uint32_t address, const void *data, const uint32_t size) {
    const Storage::WriteItem items[]{
        {address, data, size},
        {address + size, &STORAGE_MAGIC, sizeof(STORAGE_MAGIC)}
    };
    vTaskSuspendAll();
    const bool success = storage.write_items(items, 2);
    xTaskResumeAll();
    return success;
}
