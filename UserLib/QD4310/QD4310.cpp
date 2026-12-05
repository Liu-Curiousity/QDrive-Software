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
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <numbers>
#include "usart.h"

using namespace std;

namespace {
    constexpr uint32_t BASE_CALIBRATION_ADDRESS = 0x000;
    constexpr uint32_t ZERO_POSITION_ADDRESS = 0x100;
    constexpr uint32_t PARAMETERS_ADDRESS = 0x200;
    constexpr uint32_t ANTICOGGING_ADDRESS = 0x800;
    constexpr uint32_t STORAGE_MAGIC = 0x51443431;
    constexpr float CONTROL_RANGE_MIN = 1e-6f;
    constexpr float CONTROL_RANGE_MAX = 1e6f;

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
        QD4310::ControlRanges control_ranges;
    };
}

constexpr QD4310::ControlRanges QD4310::DEFAULT_CONTROL_RANGES{
    MAX_ANGLE, MAX_SPEED, MAX_TORQUE, MAX_ACCEL, MAX_KP, MAX_KD
};

struct QD4310::Parameter {
    enum class Field : uint16_t {
        SpeedKp = 0x0001,
        SpeedKi = 0x0002,
        SpeedKd = 0x0003,
        AngleKp = 0x0004,
        AngleKi = 0x0005,
        AngleKd = 0x0006,
        SpeedLimit = 0x0007,
        CurrentLimit = 0x0008,
        Timeout = 0x0009,
        NodeId = 0x000A,
        CanBaudrate = 0x000B,
        UartBaudrate = 0x000C,
        ControlMode = 0x000D,
        MotorKv = 0x000E,
        PolePairs = 0x000F,
        NominalVoltage = 0x0010,
        PhaseInductance = 0x0011,
        PhaseResistance = 0x0012,
        TorqueConstant = 0x0013,
        AngleRange = 0x0014,
        SpeedRange = 0x0015,
        TorqueRange = 0x0016,
        AccelerationRange = 0x0017,
        KpRange = 0x0018,
        KdRange = 0x0019,
    };

    Field field;
    bool writable;
    float min;
    float max;

    static const Parameter* find(uint16_t address);
};

const QD4310::Parameter* QD4310::Parameter::find(const uint16_t address) {
    static constexpr Parameter parameters[] = {
        {Field::SpeedKp, true, -FLT_MAX, FLT_MAX},
        {Field::SpeedKi, true, -FLT_MAX, FLT_MAX},
        {Field::SpeedKd, true, -FLT_MAX, FLT_MAX},
        {Field::AngleKp, true, -FLT_MAX, FLT_MAX},
        {Field::AngleKi, true, -FLT_MAX, FLT_MAX},
        {Field::AngleKd, true, -FLT_MAX, FLT_MAX},
        {Field::SpeedLimit, true, 0, FLT_MAX},
        {Field::CurrentLimit, true, 0, FLT_MAX},
        {Field::Timeout, true, 0, FLT_MAX},
        {Field::NodeId, true, 0, UINT8_MAX},
        {Field::CanBaudrate, true, 10'000, 1'000'000},
        {Field::UartBaudrate, true, 50'000, 10'000'000},
        {Field::ControlMode, true, 0, static_cast<float>(CtrlType::MitCtrl)},
        {Field::MotorKv, false, FOC_KV, FOC_KV},
        {Field::PolePairs, false, FOC_POLE_PAIRS, FOC_POLE_PAIRS},
        {Field::NominalVoltage, false, FOC_NOMINAL_VOLTAGE, FOC_NOMINAL_VOLTAGE},
        {Field::PhaseInductance, false, FOC_PHASE_INDUCTANCE, FOC_PHASE_INDUCTANCE},
        {Field::PhaseResistance, false, FOC_PHASE_RESISTANCE, FOC_PHASE_RESISTANCE},
        {Field::TorqueConstant, false, FOC_TORQUE_CONSTANT, FOC_TORQUE_CONSTANT},
        {Field::AngleRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
        {Field::SpeedRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
        {Field::TorqueRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
        {Field::AccelerationRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
        {Field::KpRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
        {Field::KdRange, true, CONTROL_RANGE_MIN, CONTROL_RANGE_MAX},
    };
    static_assert([] {
        for (unsigned i = 0; i < size(parameters); ++i)
            if (static_cast<uint16_t>(parameters[i].field) != i + 1) return false;
        return true;
    }());
    const unsigned index = address - 1u;
    return index < size(parameters) ? &parameters[index] : nullptr;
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
    if (error_code & VoltageError) return CalibrationStatus::VoltageError; // 如果电压异常,则不能校准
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
    if (baudrate == uart_baudrate) return;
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

void QD4310::clear_errors() {
    irqMutex mutex;
    timeout_time = 0.0f;
    error_code = static_cast<ErrorCode>(error_code & (CalibrationError | VoltageError));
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
    configured_mode = CtrlType::CurrentCtrl;
    control_ranges = DEFAULT_CONTROL_RANGES;
}

void* QD4310::parameter_pointer(const Parameter& parameter) {
    switch (parameter.field) {
        case Parameter::Field::SpeedKp: return &pid_speed.kp;
        case Parameter::Field::SpeedKi: return &pid_speed.ki;
        case Parameter::Field::SpeedKd: return &pid_speed.kd;
        case Parameter::Field::AngleKp: return &pid_angle.kp;
        case Parameter::Field::AngleKi: return &pid_angle.ki;
        case Parameter::Field::AngleKd: return &pid_angle.kd;
        case Parameter::Field::SpeedLimit: return &max_speed;
        case Parameter::Field::CurrentLimit: return &max_current;
        case Parameter::Field::Timeout: return &timeout;
        case Parameter::Field::NodeId: return &configured_communication.id;
        case Parameter::Field::CanBaudrate: return &configured_communication.can_baudrate;
        case Parameter::Field::UartBaudrate: return &configured_communication.uart_baudrate;
        case Parameter::Field::ControlMode: return &configured_mode;
        case Parameter::Field::AngleRange: return &control_ranges.angle;
        case Parameter::Field::SpeedRange: return &control_ranges.speed;
        case Parameter::Field::TorqueRange: return &control_ranges.torque;
        case Parameter::Field::AccelerationRange: return &control_ranges.acceleration;
        case Parameter::Field::KpRange: return &control_ranges.kp;
        case Parameter::Field::KdRange: return &control_ranges.kd;
        default: return nullptr;
    }
}

auto QD4310::read_parameter(const uint16_t address, uint32_t& value) -> CommandResult {
    const auto *parameter = Parameter::find(address);
    if (!parameter) return CommandResult::UnknownParameter;

    using Field = Parameter::Field;
    const auto field = parameter->field;
    if (!parameter->writable) {
        if (field == Field::PolePairs || field == Field::NominalVoltage)
            value = static_cast<uint32_t>(parameter->min);
        else
            value = bit_cast<uint32_t>(parameter->min);
        return CommandResult::Success;
    }

    const void *setting = parameter_pointer(*parameter);
    if (field <= Field::Timeout || field >= Field::AngleRange) value = bit_cast<uint32_t>(*static_cast<const float*>(setting));
    else if (field == Field::NodeId) value = *static_cast<const uint8_t*>(setting);
    else if (field == Field::ControlMode) value = static_cast<uint32_t>(*static_cast<const CtrlType*>(setting));
    else value = *static_cast<const uint32_t*>(setting);
    return CommandResult::Success;
}

auto QD4310::write_parameter(const uint16_t address, uint32_t value) -> CommandResult {
    const auto *parameter = Parameter::find(address);
    if (!parameter) return CommandResult::UnknownParameter;
    if (!parameter->writable) return CommandResult::ReadOnly;

    using Field = Parameter::Field;
    const auto field = parameter->field;
    const bool is_control_range = field >= Field::AngleRange;
    const bool is_float = field <= Field::Timeout || is_control_range;
    const float number = is_float ? bit_cast<float>(value) : static_cast<float>(value);
    if (number < parameter->min || number > parameter->max || (is_control_range && isnan(number)))
        return CommandResult::InvalidValue;
    if (field == Field::CanBaudrate && !CAN_IsBaudRateValid(value)) return CommandResult::InvalidValue;

    void *setting = parameter_pointer(*parameter);
    if (is_float) {
        irqMutex mutex;
        *static_cast<float*>(setting) = number;
    } else if (field == Field::NodeId) {
        *static_cast<uint8_t*>(setting) = value;
    } else if (field == Field::ControlMode) {
        *static_cast<CtrlType*>(setting) = static_cast<CtrlType>(value);
    } else {
        *static_cast<uint32_t*>(setting) = value;
    }
    return CommandResult::Success;
}

bool QD4310::store_parameters() {
    const Parameters parameters{
        pid_speed.kp, pid_speed.ki, pid_speed.kd,
        pid_angle.kp, pid_angle.ki, pid_angle.kd,
        max_speed, max_current, timeout,
        configured_communication.uart_baudrate, configured_communication.id, configured_communication.can_baudrate,
        static_cast<uint32_t>(configured_mode), control_ranges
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
    parameters.control_ranges = DEFAULT_CONTROL_RANGES;
    if (load_record(PARAMETERS_ADDRESS, &parameters, sizeof(parameters)) ||
        load_record(PARAMETERS_ADDRESS, &parameters, offsetof(Parameters, control_ranges)) ||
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
            configured_mode = static_cast<CtrlType>(parameters.control_mode);
        control_ranges = parameters.control_ranges;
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
