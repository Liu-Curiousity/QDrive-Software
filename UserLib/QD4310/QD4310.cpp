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
#include <bit>
#include <cmath>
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
        uint32_t control_mode;
    };

    bool valid_uart_baudrate(const uint32_t baudrate) {
        return baudrate >= 50'000 && baudrate <= 10'000'000;
    }
}

bool CAN_InitBaudRate(uint32_t baudrate);
bool CAN_IsBaudRateValid(uint32_t baudrate);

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
    if (error_code & ~(CalibrationError | TimeoutError)) return CalibrationStatus::EnvironmentError;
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
    if (ctrl_type == CtrlType::AngleCtrl || ctrl_type == CtrlType::MitCtrl) {
        value = wrap(value + zero_pos);
    }
    QDriveExt::ctrl(ctrl_type, value, param1, param2, param3, param4);
    return true;
}

/**
 * @brief 设置电机timeout,0表示不超时
 * @param new_timeout 电机超时时间,单位s,范围[0,+inf)
 * @return 设置成功返回true,失败返回false
*/
bool QD4310::set_timeout(const float new_timeout) {
    if (new_timeout < 0) return false; // timeout必须大于0
    timeout = new_timeout;
    return true;
}

/**
 * @brief 设置位置零点
 * @return 设置成功返回true,失败返回false
 */
bool QD4310::set_zero_position() {
    if (is_started()) return false; // 如果电机已经启动,则不能设置零点
    zero_pos = wrap(zero_pos + get_angle());
    return store_record(ZERO_POSITION_ADDRESS, &zero_pos, sizeof(zero_pos));
}

void QD4310::init_uart_baudrate(const uint32_t baudrate) {
    if (!valid_uart_baudrate(baudrate) || baudrate == uart_baudrate) return;
    huart3.Init.BaudRate = baudrate;
    if (HAL_UART_Init(&huart3) != HAL_OK) {
        Error_Handler();
    }
    uart_baudrate = baudrate;
}

void QD4310::init_can_baudrate(const uint32_t baudrate) {
    if (baudrate != can_baudrate && CAN_InitBaudRate(baudrate))
        can_baudrate = baudrate;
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
    irqMutex mutex;
    set_speed_kp(FOC_SPEED_KP);
    set_speed_ki(FOC_SPEED_KI);
    set_speed_kd(FOC_SPEED_KD);
    set_angle_kp(FOC_ANGLE_KP);
    set_angle_ki(FOC_ANGLE_KI);
    set_angle_kd(FOC_ANGLE_KD);
    set_speed_limit(FOC_MAX_SPEED);
    set_current_limit(FOC_MAX_CURRENT);
    set_timeout(0);
    configured_communication = {};
}

std::optional<QD4310::CtrlType> QD4310::get_configured_mode() const {
    if (configured_mode == NO_CONTROL_MODE) return nullopt;
    return static_cast<CtrlType>(configured_mode);
}

float *QD4310::float_parameter(const Parameter parameter) {
    switch (parameter) {
        case Parameter::SpeedKp: return &pid_speed.kp;
        case Parameter::SpeedKi: return &pid_speed.ki;
        case Parameter::SpeedKd: return &pid_speed.kd;
        case Parameter::AngleKp: return &pid_angle.kp;
        case Parameter::AngleKi: return &pid_angle.ki;
        case Parameter::AngleKd: return &pid_angle.kd;
        case Parameter::SpeedLimit: return &max_speed;
        case Parameter::CurrentLimit: return &max_current;
        case Parameter::Timeout: return &timeout;
        default: return nullptr;
    }
}

auto QD4310::read_parameter(const Parameter parameter, uint32_t &value) -> CommandResult {
    if (const auto *setting = float_parameter(parameter)) {
        value = bit_cast<uint32_t>(*setting);
        return CommandResult::Success;
    }

    uint32_t active_value;
    switch (parameter) {
        case Parameter::NodeId:
            value = configured_communication.id;
            active_value = id;
            break;
        case Parameter::CanBaudrate:
            value = configured_communication.can_baudrate;
            active_value = can_baudrate;
            break;
        case Parameter::UartBaudrate:
            value = configured_communication.uart_baudrate;
            active_value = uart_baudrate;
            break;
        case Parameter::ControlMode:
            value = configured_mode;
            return CommandResult::Success;
        default:
            return CommandResult::UnknownParameter;
    }
    return value == active_value ? CommandResult::Success : CommandResult::PendingRestart;
}

auto QD4310::write_parameter(const Parameter parameter, uint32_t value) -> CommandResult {
    if (auto *setting = float_parameter(parameter)) {
        const float number = bit_cast<float>(value);
        if (!isfinite(number) || (parameter >= Parameter::SpeedLimit && number < 0))
            return CommandResult::InvalidValue;
        irqMutex mutex;
        *setting = number;
        return CommandResult::Success;
    }

    switch (parameter) {
        case Parameter::NodeId:
            if (value > UINT8_MAX) return CommandResult::InvalidValue;
            configured_communication.id = value;
            break;
        case Parameter::CanBaudrate:
            if (!CAN_IsBaudRateValid(value)) return CommandResult::InvalidValue;
            configured_communication.can_baudrate = value;
            break;
        case Parameter::UartBaudrate:
            if (!valid_uart_baudrate(value)) return CommandResult::InvalidValue;
            configured_communication.uart_baudrate = value;
            break;
        case Parameter::ControlMode:
            if (value > static_cast<uint32_t>(CtrlType::MitCtrl)) return CommandResult::InvalidValue;
            configured_mode = value;
            return CommandResult::Success;
        default:
            return CommandResult::UnknownParameter;
    }
    return read_parameter(parameter, value);
}

bool QD4310::store_parameters() {
    const Parameters parameters{
        pid_speed.kp, pid_speed.ki, pid_speed.kd,
        pid_angle.kp, pid_angle.ki, pid_angle.kd,
        max_speed, max_current, timeout,
        configured_communication.uart_baudrate, configured_communication.id, configured_communication.can_baudrate,
        configured_mode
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
    parameters.control_mode = NO_CONTROL_MODE;
    if (load_record(PARAMETERS_ADDRESS, &parameters, sizeof(parameters)) ||
        load_record(PARAMETERS_ADDRESS, &parameters, offsetof(Parameters, control_mode)) ||
        load_record(PARAMETERS_ADDRESS, &parameters, offsetof(Parameters, can_baud_rate))) {
        set_speed_kp(parameters.speed_kp);
        set_speed_ki(parameters.speed_ki);
        set_speed_kd(parameters.speed_kd);
        set_angle_kp(parameters.angle_kp);
        set_angle_ki(parameters.angle_ki);
        set_angle_kd(parameters.angle_kd);
        set_speed_limit(parameters.max_speed);
        set_current_limit(parameters.max_current);
        set_id(parameters.id);
        set_timeout(parameters.timeout);
        init_uart_baudrate(parameters.uart_baud_rate);
        init_can_baudrate(parameters.can_baud_rate);
        configured_communication = {uart_baudrate, can_baudrate, id};
        if (parameters.control_mode <= static_cast<uint32_t>(CtrlType::MitCtrl))
            configured_mode = parameters.control_mode;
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
