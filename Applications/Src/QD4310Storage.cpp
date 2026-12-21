#include "QD4310Storage.h"
#include "CanTiming.h"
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
    constexpr float MAX_FILTER_CUTOFF = 0.5f * FOC_CURRENT_CTRL_FREQUENCY - 1.0f;

    // TODO:临时变量
    constexpr float BOARD_TEMPERATURE = 0.0f;
    constexpr float MOTOR_TEMPERATURE = 0.0f;

    enum Address : uint16_t {
        CurrentBandwidth,
        SpeedKp, SpeedKi, SpeedKd, SpeedIntegralLimit,
        AngleKp, AngleKi, AngleKd, AngleIntegralLimit,
        CurrentFilterCutoff, SpeedFilterCutoff,
        CurrentLimit, SpeedLimit, Timeout,
        NodeId, CanBaudrate, UartBaudrate, ControlMode,
        AngleRange, SpeedRange, TorqueRange,
        AccelerationRange, KpRange, KdRange,
        UVPThreshold, OVPThreshold, OTPThreshold,
        ProductId = 0x1000, SoftwareVersion, HardwareVersion, BootloaderVersion,
        PolePairs, GearRatio, MotorKv, MotorWeight, Inertia,
        LineInductance, LineResistance, TorqueConstant,
        CurrentOffsetU, CurrentOffsetV, CurrentOffsetW,
        BusVoltage, BoardTemperature, MotorTemperature,
    };

    enum class Encoding : uint8_t {
        Float32,
        Uint32,
        CtrlType,
    };

    struct Parameter {
        Address address;
        Encoding encoding;
        bool writable;
        const void *value;
        float default_value;
        float min{};
        float max{};
    };

    struct BaseCalibration {
        float zero_electric_angle;
        float iu_offset;
        float iv_offset;
        float iw_offset;
        float line_resistance;
        float line_inductance;
        uint32_t encoder_direction;
    };

    uint32_t encode_parameter(const Parameter& parameter) {
        if (parameter.encoding == Encoding::Float32)
            return std::bit_cast<uint32_t>(*static_cast<const float *>(parameter.value));
        if (parameter.encoding == Encoding::CtrlType)
            return static_cast<uint32_t>(*static_cast<const QD4310::CtrlType *>(parameter.value));
        return *static_cast<const uint32_t *>(parameter.value);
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
    static void write_value(const Parameter& parameter, const uint32_t value) {
        // 几种特殊处理
        if (parameter.address == CurrentBandwidth) {
            qd4310.set_current_bandwidth(std::bit_cast<float>(value));
            return;
        }
        if (parameter.address == SpeedIntegralLimit || parameter.address == AngleIntegralLimit) {
            const float limit = std::bit_cast<float>(value);
            auto& pid = parameter.address == SpeedIntegralLimit ? qd4310.pid_speed : qd4310.pid_angle;
            irqMutex mutex;
            pid.sum_error_limit_p = limit;
            pid.sum_error_limit_n = -limit;
            return;
        }

        auto *target = const_cast<void *>(parameter.value);
        if (parameter.encoding == Encoding::Float32)
            *static_cast<float *>(target) = std::bit_cast<float>(value);
        else if (parameter.encoding == Encoding::CtrlType)
            *static_cast<QD4310::CtrlType *>(target) = static_cast<QD4310::CtrlType>(value);
        else
            *static_cast<uint32_t *>(target) = value;
    }

    static constexpr Parameter PARAMETERS[] = {
        // 地址、编码、可写、值、默认值、最小值、最大值
        {CurrentBandwidth,      Encoding::Float32,  true,   &qd4310.current_bandwidth,              FOC_CURRENT_BANDWIDTH,      1,          MAX_FILTER_CUTOFF},
        {SpeedKp,               Encoding::Float32,  true,   &qd4310.pid_speed.kp,                   FOC_SPEED_KP,               -INFINITY,  INFINITY},
        {SpeedKi,               Encoding::Float32,  true,   &qd4310.pid_speed.ki,                   FOC_SPEED_KI,               -INFINITY,  INFINITY},
        {SpeedKd,               Encoding::Float32,  true,   &qd4310.pid_speed.kd,                   FOC_SPEED_KD,               -INFINITY,  INFINITY},
        {SpeedIntegralLimit,    Encoding::Float32,  true,   &qd4310.pid_speed.sum_error_limit_p,    FOC_SPEED_INTEGRAL_LIMIT,   0,          INFINITY},
        {AngleKp,               Encoding::Float32,  true,   &qd4310.pid_angle.kp,                   FOC_ANGLE_KP,               -INFINITY,  INFINITY},
        {AngleKi,               Encoding::Float32,  true,   &qd4310.pid_angle.ki,                   FOC_ANGLE_KI,               -INFINITY,  INFINITY},
        {AngleKd,               Encoding::Float32,  true,   &qd4310.pid_angle.kd,                   FOC_ANGLE_KD,               -INFINITY,  INFINITY},
        {AngleIntegralLimit,    Encoding::Float32,  true,   &qd4310.pid_angle.sum_error_limit_p,    FOC_ANGLE_INTEGRAL_LIMIT,   0,          INFINITY},
        {CurrentFilterCutoff,   Encoding::Float32,  true,   &config.current_filter_cutoff,          FOC_CURRENT_FILTER_CUTOFF,  1,          MAX_FILTER_CUTOFF},
        {SpeedFilterCutoff,     Encoding::Float32,  true,   &config.speed_filter_cutoff,            FOC_SPEED_FILTER_CUTOFF,    1,          MAX_FILTER_CUTOFF},
        {CurrentLimit,          Encoding::Float32,  true,   &qd4310.max_current,                    FOC_MAX_CURRENT,            0,          INFINITY},
        {SpeedLimit,            Encoding::Float32,  true,   &qd4310.max_speed,                      FOC_MAX_SPEED,              0,          INFINITY},
        {Timeout,               Encoding::Float32,  true,   &qd4310.timeout,                        0,                          0,          INFINITY},
        {NodeId,                Encoding::Uint32,   true,   &config.id,                             0,                          0,          UINT8_MAX},
        {CanBaudrate,           Encoding::Uint32,   true,   &config.can_baudrate,                   CanTiming::MAX_BAUDRATE, CanTiming::MIN_BAUDRATE, CanTiming::MAX_BAUDRATE},
        {UartBaudrate,          Encoding::Uint32,   true,   &config.uart_baudrate,                  115'200,                    50'000,     10'000'000},
        {ControlMode,           Encoding::CtrlType, true,   &config.mode,                           static_cast<float>(QD4310::CtrlType::CurrentCtrl), 0, static_cast<float>(QD4310::CtrlType::MitCtrl)},
        {AngleRange,            Encoding::Float32,  true,   &config.PMAX,                           FOC_PMAX,                   1e-6f,      1e6f},
        {SpeedRange,            Encoding::Float32,  true,   &config.VMAX,                           FOC_VMAX,                   1e-6f,      1e6f},
        {TorqueRange,           Encoding::Float32,  true,   &config.TMAX,                           FOC_TMAX,                   1e-6f,      1e6f},
        {AccelerationRange,     Encoding::Float32,  true,   &config.AMAX,                           FOC_AMAX,                   1e-6f,      1e6f},
        {KpRange,               Encoding::Float32,  true,   &config.KPMAX,                          FOC_KPMAX,                  1e-6f,      1e6f},
        {KdRange,               Encoding::Float32,  true,   &config.KDMAX,                          FOC_KDMAX,                  1e-6f,      1e6f},
        {UVPThreshold,          Encoding::Float32,  true,   &qd4310.uvc_threshold,                  FOC_UNDERVOLTAGE,           0,          INFINITY},
        {OVPThreshold,          Encoding::Float32,  true,   &qd4310.ovc_threshold,                  FOC_OVERVOLTAGE,            0,          INFINITY},
        {OTPThreshold,          Encoding::Float32,  true,   &config.otp_threshold,                  FOC_OVERTEMPERATURE,        0,          INFINITY},
        {ProductId,             Encoding::Uint32,   false,  &FOC_PRODUCT_ID         },
        {SoftwareVersion,       Encoding::Uint32,   false,  &FOC_SOFTWARE_VERSION   },
        {HardwareVersion,       Encoding::Uint32,   false,  &FOC_HARDWARE_VERSION   },
        {BootloaderVersion,     Encoding::Uint32,   false,  &FOC_BOOTLOADER_VERSION },
        {PolePairs,             Encoding::Uint32,   false,  &FOC_POLE_PAIRS         },
        {GearRatio,             Encoding::Float32,  false,  &FOC_GEAR_RATIO         },
        {MotorKv,               Encoding::Float32,  false,  &FOC_KV                 },
        {MotorWeight,           Encoding::Float32,  false,  &FOC_MOTOR_WEIGHT       },
        {Inertia,               Encoding::Float32,  false,  &FOC_INERTIA            },
        {LineInductance,        Encoding::Float32,  false,  &FOC_LINE_INDUCTANCE    },
        {LineResistance,        Encoding::Float32,  false,  &FOC_LINE_RESISTANCE    },
        {TorqueConstant,        Encoding::Float32,  false,  &FOC_TORQUE_CONSTANT    },
        {CurrentOffsetU,        Encoding::Float32,  false,  &qd4310.iu_offset       },
        {CurrentOffsetV,        Encoding::Float32,  false,  &qd4310.iv_offset       },
        {CurrentOffsetW,        Encoding::Float32,  false,  &qd4310.iw_offset       },
        {BusVoltage,            Encoding::Float32,  false,  &qd4310.voltage         },
        {BoardTemperature,      Encoding::Float32,  false,  &BOARD_TEMPERATURE      },
        {MotorTemperature,      Encoding::Float32,  false,  &MOTOR_TEMPERATURE      },
    };

    static constexpr auto STORED_PARAMETER_COUNT = [] {
        unsigned count = 0;
        for (const auto& parameter : PARAMETERS)
            count += parameter.writable;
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
    if (!parameter->writable) return ParameterResult::ReadOnly;

    const float number = decode_parameter(*parameter, value);
    if (!(parameter->min <= number && number <= parameter->max)) return ParameterResult::InvalidValue;
    if (address == CanBaudrate && !CanTiming::calculate(value).prescaler) return ParameterResult::InvalidValue;

    ParameterTable::write_value(*parameter, value);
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
        qd4310.iw_offset = calibration.iw_offset;
        qd4310.line_resistance = calibration.line_resistance;
        qd4310.line_inductance = calibration.line_inductance;
        qd4310.encoder_direction = calibration.encoder_direction;
        qd4310.calibrated = true;
    }

    uint32_t record[ParameterTable::STORED_PARAMETER_COUNT];
    if (load_record(PARAMETERS_ADDRESS, record, sizeof(record))) {
        unsigned i = 0;
        for (const auto& parameter : ParameterTable::PARAMETERS)
            if (parameter.writable) ParameterTable::write_value(parameter, record[i++]);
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
        if (parameter.writable) record[i++] = encode_parameter(parameter);
    return store_record(PARAMETERS_ADDRESS, record, sizeof(record));
}

bool QD4310Storage::request_upgrade() {
    // 设置系统引导到系统内置的DFU bootloader
    uint32_t magic = 0x44465521;                        // 'D' 'F' 'U' '!'
    return DFU_storage.write(0, &magic, sizeof(magic)); // 设置bootloader标志
}

void QD4310Storage::restore_parameters() {
    irqMutex mutex;
    for (const auto& parameter : ParameterTable::PARAMETERS) {
        if (!parameter.writable) continue;
        const uint32_t value = parameter.encoding == Encoding::Float32
                               ? std::bit_cast<uint32_t>(parameter.default_value)
                               : static_cast<uint32_t>(parameter.default_value);
        ParameterTable::write_value(parameter, value);
    }
}

bool QD4310Storage::store_calibration(const QD4310& motor) {
    const BaseCalibration calibration{
        motor.zero_electric_angle, motor.iu_offset, motor.iv_offset, motor.iw_offset,
        motor.line_resistance, motor.line_inductance, motor.encoder_direction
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
