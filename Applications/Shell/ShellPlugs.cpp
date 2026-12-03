/**
 * @file        ShellPlugs.cpp
 * @brief       shell 接口函数
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-7-2
 * @version     V1.5.3
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-6-22
 *		        V1.1.0创建于2025-7-8, 添加校准接口
 *		        V1.2.0创建于2025-7-11, 添加限幅设置接口
 *		        V1.3.0创建于2025-7-24, 添加静默模式
 *		        V1.4.0创建于2025-8-15, 添加ID设置功能
 *		        V1.4.0创建于2025-12-18, 添加角度步进控制功能
 *		        V1.4.0创建于2025-12-28, 适配QD4310类
 *		        V1.4.1创建于2026-1-9, 重新实现轻量化atof函数，避免引入庞大的标准库
 *		        V1.5.0创建于2026-3-9, 添加UART波特率设置功能
 *		        V1.5.1创建于2026-5-5, 修复角度步进模式和速度模式均错误显示角度模式的问题
 *		        V1.5.2创建于2026-5-30, 补充打印校准信息
 *		        V1.5.3创建于2026-7-2, 补充打印错误信息
 * @copyright   (c) 2026 QDrive
 */

#include <cstring>

#include "util.h"
#include "shell_cpp.h"
#include "retarget/retarget.h"
#include "QD4310.h"
#include "QDrive_cfg.h"

extern QD4310 qd4310;

#define print_line(format, ...) print(format "\r\n" __VA_OPT__(,) __VA_ARGS__)

class ShellPlugs {
    using CtrlType = QD4310::CtrlType;
    using CalibrationStatus = QD4310::CalibrationStatus;
    static constexpr unsigned max_control_arguments = 5;

public:
    static void print_version() {
        print_line("Hardware version %s", FOC_HARDWARE_VERSION);
        print_line("Software version %s", FOC_SOFTWARE_VERSION);
    }

    static void print_hardware_info() {
        print_line("Hardware Info:");
        print_line("  Pole pairs       : %d ", FOC_POLE_PAIRS);
        print_line("  KV rating        : %.1f rpm/V", FOC_KV);
        print_line("  Nominal voltage  : %d V", FOC_NOMINAL_VOLTAGE);
        print_line("  Phase inductance : %.3f mH", FOC_PHASE_INDUCTANCE);
        print_line("  Phase resistance : %.3f Ω", FOC_PHASE_RESISTANCE);
        print_line("  Torque constant  : %.3f Nm/A", FOC_TORQUE_CONSTANT);
        print_line("  Max current      : %.3f A", FOC_MAX_CURRENT);
    }

    static void print_motor_status() {
        print_line("Motor Status:");
        print_line("  ID           : %03d", qd4310.get_id());
        print_line("  Status       : %s", qd4310.is_started() ? "enabled" : "disabled");
        const char *mode_name = "Unknown";
        for (const auto& mode : control_modes) {
            if (mode.type == qd4310.get_ctrl_type()) {
                mode_name = mode.name;
                break;
            }
        }
        print_line("  CtrlMode     : %s ctrl", mode_name);
        print_line("  Current      : %.3f A", qd4310.get_current());
        print_line("  Speed        : %.3f rad/s", qd4310.get_speed());
        print_line("  Angle        : %.3f rad", qd4310.get_angle());
        print_line("  Voltage      : %.3f V", qd4310.get_voltage());
    }

    static void configure(const int argc, char *argv[]) {
        if (wants_help(argc, argv)) {
            print_config_help();
            return;
        }

        if (strcmp(argv[1], "--list") == 0) {
            print_config_list();
            return;
        }

        const char *key = argv[1];
        const char *argument = argc >= 3 ? argv[2] : nullptr;

        const auto *parameter = find_by_name(config_parameters, key);
        if (!parameter) {
            print_line("Unknown %s target: %s", "config", key);
            return;
        }
        if (!argument && !parameter->value_optional) {
            print_line("Missing value for config [%s]", key);
            return;
        }
        const float parsed_value = argument ? atof_lite(argument) : NAN;
        if (!parameter->set_value(parsed_value)) {
            print_line("Config [%s] failed", key);
            return;
        }
        print("Config [%s]", key);
        if (!std::isnan(parsed_value)) {
            print(" = ");
            if (parameter->print_value)
                parameter->print_value();
            else
                print("%.3g", parsed_value);
        }
        print_line("");
    }

    static void control(const int argc, char *argv[]) {
        if (wants_help(argc, argv)) {
            print_control_help();
            return;
        }

        if (!qd4310.is_started()) {
            print_line("QDrive is not running, please enable it first");
            return;
        }

        const char *key = argv[1];
        const auto *mode = find_by_name(control_modes, key);
        if (!mode) {
            print_line("Unknown %s target: %s", "ctrl", key);
            return;
        }
        const int argument_count = argc - 2;
        if (argument_count < mode->min_arguments || argument_count > mode->max_arguments) {
            print_line("Invalid arguments for ctrl [%s]\r\nUsage: ctrl %s %s", key, key, mode->argument_usage);
            return;
        }
        float values[max_control_arguments] = {};
        for (int i = 0; i < argument_count; ++i) {
            values[i] = atof_lite(argv[i + 2]);
        }
        if (!qd4310.ctrl(mode->type, values[0], values[1], values[2], values[3], values[4])) {
            print_line("Ctrl [%s] failed", key);
            return;
        }
        print("Setting [%s] =", key);
        for (int i = 0; i < argument_count; ++i) {
            print(" %.3g", values[i]);
        }
        print_line("");
    }

    static void enable() {
        if (qd4310.start()) {
            print_line("QDrive enabled");
            return;
        }
        const auto error = qd4310.error_code;
        print_line("Enable failed, %s", error & QD4310::CalibrationError ? "please calibrate first" :
                   error & QD4310::VoltageError ? "voltage error" : "unknown error");
    }

    static void disable() {
        qd4310.stop();
        print_line("QDrive disabled");
    }

    static void calibrate() {
        if (!require_disabled()) return;
        if (qd4310.is_calibrated() &&
            !confirm("QDrive already calibrated,do you want to re-calibrate? (y/n)", "Calibration cancelled"))
            return;
        print_line("Calibration started, please wait...");
        const auto status = qd4310.calibrate();
        if (status == CalibrationStatus::Success)
            print_line("Calibration completed");
        else
            print_line("Calibration failed: %s", calibration_error_message(status));
    }

    static void restore() {
        if (!require_disabled()) return;
        if (!confirm("Are you sure you want to restore factory settings? (y/n)", "Factory restore cancelled"))
            return;
        qd4310.restore_parameters();
        print_line("Factory settings applied. Run store to save them.");
        print_config_list();
    }

    static void store() {
        if (!require_disabled()) return;
        print_config_list();
        if (!confirm("Are you sure you want to store configurations? (y/n)", "Store operation cancelled"))
            return;
        if (qd4310.store_parameters())
            print_line("Store operation completed");
        else
            print_line("Store operation failed");
    }

    static void reboot() {
        NVIC_SystemReset();
    }

private:
    static bool wants_help(int argc, char *argv[]) {
        return argc < 2 || strcmp(argv[1], "--help") == 0;
    }

    static void print_config_help() {
        print_line("Usage: config [--list | CONFIG_PARAM VALUE | zero_pos]\r\n\r\n"
                   "Examples:\r\n"
                   "  config %s 0.1\r\n"
                   "  config zero_pos\r\n"
                   "  config --help\r\n"
                   "  config --list\r\n\r\n"
                   "Configuration Parameters:",
                   config_parameters[0].name);
        for (const auto& parameter : config_parameters) {
            print_line("  %-18s : %s", parameter.name, parameter.description);
        }
    }

    static void print_config_list() {
        print_line("QDrive Configuration:");
        for (const auto& parameter : config_parameters) {
            if (parameter.print_value) {
                print("%s = ", parameter.name);
                parameter.print_value();
                print_line(" %s", parameter.unit);
            }
        }
    }

    static void print_control_help() {
        print_line("Usage: ctrl MODE VALUE [PARAM ...]\r\n\r\n"
            "Examples:\r\n"
            "  ctrl speed 100 50\r\n"
            "  ctrl angle 1.57 10 20\r\n"
            "  ctrl mit 1.57 0 1 0.1 0\r\n"
            "  ctrl --help\r\n\r\n"
            "Control Parameters:");
        for (const auto& mode : control_modes) {
            print_line("  %-14s : %s\r\n    %s", mode.name, mode.description, mode.argument_usage);
        }
    }

    static const char* calibration_error_message(CalibrationStatus status) {
        switch (status) {
            case CalibrationStatus::EnvironmentError: return "environment error";
            case CalibrationStatus::VoltageError: return "voltage error";
            case CalibrationStatus::Busy: return "busy";
            case CalibrationStatus::CurrentSensorError: return "current sensor error";
            case CalibrationStatus::DriverError: return "driver error";
            case CalibrationStatus::EncoderError: return "encoder error";
            default: return "unknown error";
        }
    }

    static bool require_disabled() {
        if (!qd4310.is_started()) return true;
        print_line("QDrive is running, please disable it first");
        return false;
    }

    static bool confirm(const char *prompt, const char *cancelled) {
        print_line("%s", prompt);
        char response;
        while (!shellRead(&response, 1)) {
            delay(1);
        }
        if (response == 'y' || response == 'Y') return true;
        print_line("%s", cancelled);
        return false;
    }

    static void print(const char *format, ...) {
        va_list args;
        va_start(args, format);
        vprintf(format, args);
        va_end(args);
    }

    template <typename Entry, size_t Count>
    static const Entry* find_by_name(const Entry (&entries)[Count], const char *name) {
        for (const auto& entry : entries) {
            if (strcmp(entry.name, name) == 0) return &entry;
        }
        return nullptr;
    }

    struct ConfigParameter {
        const char *name;
        const char *description;
        const char *unit;
        void (*print_value)();
        bool (*set_value)(float);
        bool value_optional;
    };

    template <auto Getter>
    static void print_float() {
        print("%.3g", Getter());
    }

    template <auto Getter>
    static void print_unsigned() {
        print("%u", static_cast<unsigned>((qd4310.*Getter)()));
    }

    template <auto Loop, auto Gain>
    static float get_pid_gain() {
        return (qd4310.*Loop).*Gain;
    }

    static bool set_pid_gain(float gain, unsigned index) {
        const std::optional<float> value{gain}, empty;
        return qd4310.set_PID(index == 0 ? value : empty, index == 1 ? value : empty,
                              index == 2 ? value : empty, index == 3 ? value : empty,
                              index == 4 ? value : empty, index == 5 ? value : empty);
    }

    template <auto Loop, auto Gain>
    static bool set_pid_gain(float value) {
        constexpr unsigned index = (Loop == &QD4310::pid_speed ? 0 : 3) +
                                   (Gain == &PID::kp ? 0 : Gain == &PID::ki ? 1 : 2);
        return set_pid_gain(value, index);
    }

    template <auto Setter>
    static bool set_limit(float value) {
        (qd4310.*Setter)(value);
        return true;
    }

    static bool set_uart_baudrate(float value) {
        if (!qd4310.set_uart_baudrate(static_cast<uint32_t>(value))) {
            print_line("Invalid UART baud rate: %d, must be between 50'000 and 10'000'000",
                       static_cast<int>(value));
            return false;
        }
        print_line("UART baud rate applied. Run store to save it.");
        return true;
    }

    static bool set_can_baudrate(float value) {
        if (value >= 1 && value <= 1'000'000 && value == std::trunc(value) &&
            qd4310.set_can_baudrate(static_cast<uint32_t>(value)))
            return true;
        print_line("Unsupported CAN baud rate");
        return false;
    }

    static bool set_id(float value) {
        if (qd4310.set_id(static_cast<uint8_t>(value))) return true;
        print_line("Invalid ID: %d, must be between 0 and 255", static_cast<int>(value));
        return false;
    }

    static bool set_zero_position(float value) {
        return require_disabled() &&
               qd4310.set_zero_position(std::isnan(value) ? qd4310.get_angle() : value);
    }

    static constexpr ConfigParameter config_parameters[] = {
        {
            "pid.speed.kp", "Speed PID proportional gain", "",
            print_float<get_pid_gain<&QD4310::pid_speed, &PID::kp>>, set_pid_gain<&QD4310::pid_speed, &PID::kp>, false
        },
        {
            "pid.speed.ki", "Speed PID integral gain", "",
            print_float<get_pid_gain<&QD4310::pid_speed, &PID::ki>>, set_pid_gain<&QD4310::pid_speed, &PID::ki>, false
        },
        {
            "pid.speed.kd", "Speed PID derivative gain", "",
            print_float<get_pid_gain<&QD4310::pid_speed, &PID::kd>>, set_pid_gain<&QD4310::pid_speed, &PID::kd>, false
        },
        {
            "pid.angle.kp", "Angle PID proportional gain", "",
            print_float<get_pid_gain<&QD4310::pid_angle, &PID::kp>>, set_pid_gain<&QD4310::pid_angle, &PID::kp>, false
        },
        {
            "pid.angle.ki", "Angle PID integral gain", "",
            print_float<get_pid_gain<&QD4310::pid_angle, &PID::ki>>, set_pid_gain<&QD4310::pid_angle, &PID::ki>, false
        },
        {
            "pid.angle.kd", "Angle PID derivative gain", "",
            print_float<get_pid_gain<&QD4310::pid_angle, &PID::kd>>, set_pid_gain<&QD4310::pid_angle, &PID::kd>, false
        },
        {
            "limit.speed", "Speed limit in rad/s", "rad/s",
            print_float<[] { return qd4310.max_speed; }>, set_limit<&QD4310::set_speed_limit>, false
        },
        {
            "limit.current", "Current limit in A", "A",
            print_float<[] { return qd4310.max_current; }>, set_limit<&QD4310::set_current_limit>, false
        },
        {
            "uart.baud_rate", "UART BaudRate of the motor (50K-10M)", "bps",
            print_unsigned<&QD4310::get_uart_baudrate>, set_uart_baudrate, false
        },
        {
            "can.baud_rate", "CAN bus baud rate (up to 1M)", "bps",
            print_unsigned<&QD4310::get_can_baudrate>, set_can_baudrate, false
        },
        {
            "id", "ID of the motor (0-255)", "",
            [] { print("%03u", static_cast<unsigned>(qd4310.get_id())); }, set_id, false
        },
        {
            "timeout", "Communication timeout", "s",
            print_float<[] { return qd4310.get_timeout(); }>,
            [](float value) { return qd4310.set_timeout(value); }, false
        },
        {
            "zero_pos", "Set and store the zero position (defaults to the current position)", "",
            nullptr, set_zero_position, true
        },
    };

    struct ControlMode {
        const char *name;
        const char *description;
        const char *argument_usage;
        CtrlType type;
        uint8_t min_arguments;
        uint8_t max_arguments;
    };

    static constexpr ControlMode control_modes[] = {
        {
            "current", "Set current in Q axis", "current(A)",
            CtrlType::CurrentCtrl, 1, 1
        },
        {
            "speed", "Set speed", "speed(rad/s) [accel(rad/s^2)]",
            CtrlType::SpeedCtrl, 1, 2
        },
        {
            "angle", "Set angle", "angle(rad) [speed(rad/s) [accel(rad/s^2)]]",
            CtrlType::AngleCtrl, 1, 3
        },
        {
            "step_angle", "Step by a specified angle", "angle(rad) [speed(rad/s) [accel(rad/s^2)]]",
            CtrlType::StepAngleCtrl, 1, 3
        },
        {
            "low_speed", "Set speed by increasing angle", "speed(rad/s) [accel(rad/s^2)]",
            CtrlType::LowSpeedCtrl, 1, 2
        },
        {
            "mit", "Set MIT control targets", "angle(rad) speed(rad/s) kp(A/rad) kd(A*s/rad) current(A)",
            CtrlType::MitCtrl, 5, 5
        },
    };

    static_assert([] {
        for (const auto& mode : control_modes) {
            if (mode.min_arguments > mode.max_arguments || mode.max_arguments > max_control_arguments) return false;
        }
        return true;
    }());
};

#define SHELL_REGISTER_COMMAND(name, handler, description) \
    SHELL_EXPORT_CMD(SHELL_CMD_DISABLE_RETURN | SHELL_CMD_PERMISSION(0) | SHELL_CMD_TYPE(SHELL_TYPE_CMD_MAIN), \
                     name, ShellPlugs::handler, description)

SHELL_REGISTER_COMMAND(version, print_version, Show version info);
SHELL_REGISTER_COMMAND(reboot, reboot, reboot system);
SHELL_REGISTER_COMMAND(store, store, Store configurations);
SHELL_REGISTER_COMMAND(restore, restore, Factory restore);
SHELL_REGISTER_COMMAND(ctrl, control, Set control targets);
SHELL_REGISTER_COMMAND(config, configure, Configure system parameters);
SHELL_REGISTER_COMMAND(calibrate, calibrate, Calibrate FOC system);
SHELL_REGISTER_COMMAND(disable, disable, Disable FOC control);
SHELL_REGISTER_COMMAND(enable, enable, Enable FOC control);
SHELL_REGISTER_COMMAND(status, print_motor_status, Show current motor status);
SHELL_REGISTER_COMMAND(info, print_hardware_info, Show hardware information);
