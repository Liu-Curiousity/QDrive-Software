#include "QD4310Storage.h"
#include "QDrive_cfg.h"
#include "Storage_EmbeddedFlash.h"
#include "task.h"
#include <bit>
#include <cmath>
#include <numbers>

extern QD4310 qd4310;
constinit CommunicationSettings config;

namespace {
    constexpr uint32_t BASE_CALIBRATION_ADDRESS = 0x000;
    constexpr uint32_t ZERO_POSITION_ADDRESS = 0x100;
    constexpr uint32_t PARAMETERS_ADDRESS = 0x200;
    constexpr uint32_t ANTICOGGING_ADDRESS = 0x800;
    constexpr uint32_t STORAGE_MAGIC = 0x51443431;
    constexpr float UINT32_LIMIT = static_cast<float>(uint64_t{UINT32_MAX} + 1);

    enum Address : uint8_t {
        SpeedKp, SpeedKi, SpeedKd,
        AngleKp, AngleKi, AngleKd,
        SpeedLimit, CurrentLimit, Timeout,
        NodeId, CanBaudrate, UartBaudrate, ControlMode,
        AngleRange, SpeedRange, TorqueRange,
        AccelerationRange, KpRange, KdRange,
        UVPThreshold, OVPThreshold, GearRatio,
        MotorKv, PolePairs, NominalVoltage,
        PhaseInductance, PhaseResistance, TorqueConstant,
    };

    enum class Encoding : uint8_t {
        Float32,
        Uint32,
    };

    struct Parameter {
        Address address;
        Encoding encoding;
        float (*getter)();
        void (*setter)(float);
        float default_value;
        float min{};
        float max{};
    };

    struct BaseCalibration {
        float zero_electric_angle;
        float iu_offset;
        float iv_offset;
        float phase_resistance;
        float phase_inductance;
        uint32_t encoder_direction;
    };

    uint32_t encode_parameter(const Parameter& parameter) {
        const float value = parameter.getter();
        return parameter.encoding == Encoding::Float32 ? std::bit_cast<uint32_t>(value) : static_cast<uint32_t>(value);
    }

    float decode_parameter(const Parameter& parameter, const uint32_t value) {
        return parameter.encoding == Encoding::Float32 ? std::bit_cast<float>(value) : static_cast<float>(value);
    }

    bool load_record(const uint32_t address, void *data, const uint32_t size) {
        uint32_t magic;
        return storage.read(address + size, &magic, sizeof(magic)) && magic == STORAGE_MAGIC &&
               storage.read(address, data, size);
    }

    bool store_record(const uint32_t address, const void *data, const uint32_t size) {
        const Storage::WriteItem items[]{
            {address, data, size},
            {address + size, &STORAGE_MAGIC, sizeof(STORAGE_MAGIC)}
        };
        vTaskSuspendAll();
        const bool success = storage.write_items(items, 2);
        xTaskResumeAll();
        return success;
    }
}

struct QD4310Storage::ParameterTable {
    static constexpr Parameter PARAMETERS[] = {
        // 地址、编码、getter、setter、默认值、最小值、最大值
        {SpeedKp,           Encoding::Float32,  []{return qd4310.pid_speed.kp;},            [](const float value){qd4310.pid_speed.kp = value;},            FOC_SPEED_KP,           -INFINITY,  INFINITY},
        {SpeedKi,           Encoding::Float32,  []{return qd4310.pid_speed.ki;},            [](const float value){qd4310.pid_speed.ki = value;},            FOC_SPEED_KI,           -INFINITY,  INFINITY},
        {SpeedKd,           Encoding::Float32,  []{return qd4310.pid_speed.kd;},            [](const float value){qd4310.pid_speed.kd = value;},            FOC_SPEED_KD,           -INFINITY,  INFINITY},
        {AngleKp,           Encoding::Float32,  []{return qd4310.pid_angle.kp;},            [](const float value){qd4310.pid_angle.kp = value;},            FOC_ANGLE_KP,           -INFINITY,  INFINITY},
        {AngleKi,           Encoding::Float32,  []{return qd4310.pid_angle.ki;},            [](const float value){qd4310.pid_angle.ki = value;},            FOC_ANGLE_KI,           -INFINITY,  INFINITY},
        {AngleKd,           Encoding::Float32,  []{return qd4310.pid_angle.kd;},            [](const float value){qd4310.pid_angle.kd = value;},            FOC_ANGLE_KD,           -INFINITY,  INFINITY},
        {SpeedLimit,        Encoding::Float32,  []{return qd4310.max_speed;},               [](const float value){qd4310.max_speed = value;},               FOC_MAX_SPEED,          0,          INFINITY},
        {CurrentLimit,      Encoding::Float32,  []{return qd4310.max_current;},             [](const float value){qd4310.max_current = value;},             FOC_MAX_CURRENT,        0,          INFINITY},
        {Timeout,           Encoding::Float32,  []{return qd4310.timeout;},                 [](const float value){qd4310.timeout = value;},                 0,                      0,          INFINITY},
        {NodeId,            Encoding::Uint32,   []{return (float)config.id;},               [](const float value){config.id=value;},                        0,                      0,          UINT8_MAX},
        {CanBaudrate,       Encoding::Uint32,   []{return (float)config.can_baudrate;},     [](const float value){config.can_baudrate = value;},            1'000'000,              10'000,     1'000'000},
        {UartBaudrate,      Encoding::Uint32,   []{return (float)config.uart_baudrate;},    [](const float value){config.uart_baudrate = value;},           115'200,                50'000,     10'000'000},
        {ControlMode,       Encoding::Uint32,   []{return (float)config.mode;},             [](const float value){config.mode = (QD4310::CtrlType)value;},  static_cast<float>(QD4310::CtrlType::CurrentCtrl), 0, static_cast<float>(QD4310::CtrlType::MitCtrl)},
        {AngleRange,        Encoding::Float32,  []{return config.PMAX;},                    [](const float value){config.PMAX = value;},                    std::numbers::pi_v<float>, 1e-6f,   1e6f},
        {SpeedRange,        Encoding::Float32,  []{return config.VMAX;},                    [](const float value){config.VMAX = value;},                    100.0f,                 1e-6f,      1e6f},
        {TorqueRange,       Encoding::Float32,  []{return config.TMAX;},                    [](const float value){config.TMAX = value;},                    0.45f,                  1e-6f,      1e6f},
        {AccelerationRange, Encoding::Float32,  []{return config.AMAX;},                    [](const float value){config.AMAX = value;},                    2500.0f,                1e-6f,      1e6f},
        {KpRange,           Encoding::Float32,  []{return config.KPMAX;},                   [](const float value){config.KPMAX = value;},                   2.5f,                   1e-6f,      1e6f},
        {KdRange,           Encoding::Float32,  []{return config.KDMAX;},                   [](const float value){config.KDMAX = value;},                   0.5f,                   1e-6f,      1e6f},
        {UVPThreshold,      Encoding::Float32,  []{return qd4310.undervoltage_threshold;},  [](const float value){qd4310.undervoltage_threshold = value;},  FOC_DEFAULT_UNDERVOLTAGE, 0,        100},
        {OVPThreshold,      Encoding::Float32,  []{return qd4310.overvoltage_threshold;},   [](const float value){qd4310.overvoltage_threshold = value;},   FOC_DEFAULT_OVERVOLTAGE,  0,        100},
        {GearRatio,         Encoding::Float32,  []{return FOC_GEAR_RATIO;},                 nullptr,                                                                 FOC_GEAR_RATIO,         0,          0},
        {MotorKv,           Encoding::Float32,  []{return FOC_KV;},                         nullptr,                                                                 FOC_KV,                 0,          0},
        {PolePairs,         Encoding::Uint32,   []{return FOC_POLE_PAIRS;},                 nullptr,                                                                 FOC_POLE_PAIRS,         0,          0},
        {NominalVoltage,    Encoding::Float32,  []{return FOC_NOMINAL_VOLTAGE;},            nullptr,                                                                 FOC_NOMINAL_VOLTAGE,    0,          0},
        {PhaseInductance,   Encoding::Float32,  []{return FOC_PHASE_INDUCTANCE;},           nullptr,                                                                 FOC_PHASE_INDUCTANCE,   0,          0},
        {PhaseResistance,   Encoding::Float32,  []{return FOC_PHASE_RESISTANCE;},           nullptr,                                                                 FOC_PHASE_RESISTANCE,   0,          0},
        {TorqueConstant,    Encoding::Float32,  []{return FOC_TORQUE_CONSTANT;},            nullptr,                                                                 FOC_TORQUE_CONSTANT,    0,          0},
    };

    static constexpr auto STORED_PARAMETER_COUNT = [] {
        unsigned count = 0;
        for (const auto& parameter : PARAMETERS)
            count += parameter.setter != nullptr;
        return count;
    }();

    static constexpr const Parameter* find_parameter(const uint16_t address) {
        for (const auto& parameter : PARAMETERS)
            if (parameter.address == address) return &parameter;
        return nullptr;
    }
};

auto QD4310Storage::read_parameter(const uint16_t address, uint32_t& value) -> ParameterResult {
    const auto *parameter = ParameterTable::find_parameter(address);
    if (!parameter) return ParameterResult::UnknownParameter;
    value = encode_parameter(*parameter);
    return ParameterResult::Success;
}

auto QD4310Storage::write_parameter(const uint16_t address, const uint32_t value) -> ParameterResult {
    const auto *parameter = ParameterTable::find_parameter(address);
    if (!parameter) return ParameterResult::UnknownParameter;
    if (!parameter->setter) return ParameterResult::ReadOnly;

    const float number = decode_parameter(*parameter, value);
    if (number < parameter->min || number > parameter->max) return ParameterResult::InvalidValue; // TODO:检查CAN波特率

    parameter->setter(number);
    return ParameterResult::Success;
}

void QD4310Storage::load_parameters() {
    if (!storage.initialized)
        storage.init();

    BaseCalibration calibration{};
    if (load_record(BASE_CALIBRATION_ADDRESS, &calibration, sizeof(calibration))) {
        qd4310.zero_electric_angle = calibration.zero_electric_angle;
        qd4310.iu_offset = calibration.iu_offset;
        qd4310.iv_offset = calibration.iv_offset;
        qd4310.phase_resistance = calibration.phase_resistance;
        qd4310.phase_inductance = calibration.phase_inductance;
        qd4310.encoder_direction = calibration.encoder_direction;
        qd4310.calibrated = true;
    }

    uint32_t record[ParameterTable::STORED_PARAMETER_COUNT];
    if (load_record(PARAMETERS_ADDRESS, record, sizeof(record))) {
        unsigned i = 0;
        for (const auto& parameter : ParameterTable::PARAMETERS) {
            if (!parameter.setter) continue;
            const uint32_t stored = record[i++];
            const uint32_t raw = parameter.address == NodeId ? static_cast<uint8_t>(stored) : stored;
            float value = decode_parameter(parameter, raw);
            if (parameter.encoding == Encoding::Uint32 && value >= UINT32_LIMIT)
                value = parameter.default_value;
            parameter.setter(value);
        }
    } else {
        restore_parameters();
    }

    load_record(ZERO_POSITION_ADDRESS, &qd4310.zero_pos, sizeof(qd4310.zero_pos));
    qd4310.anticogging_calibrated = load_record(ANTICOGGING_ADDRESS, qd4310.anticogging_map,
                                               qd4310.map_len * sizeof(*qd4310.anticogging_map));
}

bool QD4310Storage::store_parameters() {
    uint32_t record[ParameterTable::STORED_PARAMETER_COUNT];
    unsigned i = 0;
    for (const auto& parameter : ParameterTable::PARAMETERS)
        if (parameter.setter) record[i++] = encode_parameter(parameter);
    return store_record(PARAMETERS_ADDRESS, record, sizeof(record));
}

void QD4310Storage::restore_parameters() {
    irqMutex mutex;
    for (const auto& parameter : ParameterTable::PARAMETERS)
        if (parameter.setter) parameter.setter(parameter.default_value);
}

bool QD4310Storage::store_calibration(const QD4310& motor) {
    const BaseCalibration calibration{
        motor.zero_electric_angle, motor.iu_offset, motor.iv_offset,
        motor.phase_resistance, motor.phase_inductance, motor.encoder_direction
    };
    return store_record(BASE_CALIBRATION_ADDRESS, &calibration, sizeof(calibration));
}

bool QD4310Storage::store_zero_position(const QD4310& motor) {
    return store_record(ZERO_POSITION_ADDRESS, &motor.zero_pos, sizeof(motor.zero_pos));
}

void QD4310Storage::anticogging_calibrate(QD4310& motor) {
    if (motor.anticogging_calibrate() == QD4310::CalibrationStatus::Success)
        store_record(ANTICOGGING_ADDRESS, motor.anticogging_map, motor.map_len * sizeof(*motor.anticogging_map));
}
