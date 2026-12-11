#pragma once

#include <cstdint>

#include "QD4310.h"

struct CommunicationSettings {
    uint32_t id{};
    uint32_t uart_baudrate{};
    uint32_t can_baudrate{};
    QD4310::CtrlType mode{};
    float PMAX{};                  // rad
    float VMAX{};                  // rad/s
    float TMAX{};                  // Nm
    float AMAX{};                  // rad/s²
    float KPMAX{};                 // Nm/rad
    float KDMAX{};                 // Nm/(rad/s)
    float otp_threshold{};         // ℃
    float current_filter_cutoff{}; // Hz
    float speed_filter_cutoff{};   // Hz
};

extern CommunicationSettings config;

class QD4310Storage {
public:
    enum class ParameterResult : uint8_t {
        Success = 0x00,
        UnknownParameter = 0x02,
        InvalidValue = 0x03,
        ReadOnly = 0x04,
    };

    static ParameterResult read_parameter(uint16_t address, uint32_t& value);
    static ParameterResult write_parameter(uint16_t address, uint32_t value);

    static void load_parameters();
    static bool store_parameters();
    static bool request_upgrade();
    static void restore_parameters();
    static bool store_calibration(const QD4310& motor);
    static bool store_zero_position(const QD4310& motor);
    static void anticogging_calibrate(QD4310& motor);

private:
    struct ParameterTable;
};
