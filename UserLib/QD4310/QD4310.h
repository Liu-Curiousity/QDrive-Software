/**
 * @file        QD4310.h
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

#ifndef FOC_QD4310_QD4310_H
#define FOC_QD4310_QD4310_H

#include "QDriveExt.h"
#include "QDrive_cfg.h"

class QD4310 : public QDriveExt {
public:
    enum ErrorCode : uint8_t {
        NoError = 0b0000'0000,
        CalibrationError = 0b0000'0001,
        VoltageError = 0b0000'0010,
        TimeoutError = 0b0000'0100,
        TemperatureError = 0b0000'1000,
    } error_code = NoError;

    /**
     * @brief 初始化
     * @param pole_pairs 极对数
     * @param CtrlFrequency 控制频率,用于计算转速
     * @param CurrentCtrlFrequency 电流控制频率,单位Hz
     * @param CurrentQFilter Q轴电流采样滤波器系数
     * @param CurrentDFilter D轴电流采样滤波器系数
     * @param SpeedFilter 速度滤波器系数
     * @param driver BLDC驱动
     * @param encoder 编码器驱动
     * @param current_sensor 电流传感器
     * @param PID_CurrentQ Q轴电流PID
     * @param PID_CurrentD D轴电流PID
     * @param PID_Speed 速度PID
     * @param PID_Angle 角度PID
     */
    QD4310(const uint8_t pole_pairs, const uint16_t CtrlFrequency, const uint16_t CurrentCtrlFrequency,
           Filter& CurrentQFilter, Filter& CurrentDFilter, Filter& SpeedFilter,
           BLDC_Driver& driver, Encoder& encoder, CurrentSensor& current_sensor,
           const PID& PID_CurrentQ, const PID& PID_CurrentD, const PID& PID_Speed, const PID& PID_Angle) :
        QDriveExt(pole_pairs, CtrlFrequency, CurrentCtrlFrequency,
                  CurrentQFilter, CurrentDFilter, SpeedFilter,
                  driver, encoder, current_sensor,
                  PID_CurrentQ, PID_CurrentD, PID_Speed, PID_Angle) {}

    bool start();
    CalibrationStatus calibrate();
    CalibrationStatus anticogging_calibrate();

    [[nodiscard]] auto get_angle() const { return wrap(QDriveExt::get_angle() - zero_pos); }
    [[nodiscard]] uint8_t get_id() const { return id; }

    bool set_zero_position();
    void set_id(const uint8_t new_id) { id = new_id; }

    /**
     * @brief 错误检测函数,用于检测电机是否有错误,并在有错误时停止电机
     * @note 此函数需以1kHz调用
     * @return ErrorCode 错误码
     */
    ErrorCode error_detect();
    void clear_errors();

    /**
     * @brief QD4310控制设置函数
     * @param ctrl_type 控制类型
     * @return 设置成功返回true,失败返回false
     */
    bool ctrl(CtrlType ctrl_type, float value, float param1 = 0, float param2 = 0, float param3 = 0, float param4 = 0);

    /**
     * @brief 喂狗函数,用于喂养超时计时器
     */
    void feed_timeout() {
        timeout_time = 0.0f;
        error_code = static_cast<ErrorCode>(error_code & ~TimeoutError);
    }

private:
    friend class QD4310Storage;

    static constexpr uint8_t VOLTAGE_ERROR_DEBOUNCE_COUNT = 50; // 1kHz检测，连续异常约50ms后触发

    uint8_t id{};                          // 电机ID
    float zero_pos{0.0f};                  // 位置零点, 单位rad
    float timeout{0.0f};                   // 超时时间, 单位s
    float timeout_time{0.0f};              // 超时计时器, 单位s
    float uvc_threshold{FOC_UNDERVOLTAGE}; // 欠压阈值, 单位V
    float ovc_threshold{FOC_OVERVOLTAGE};  // 过压阈值, 单位V
    uint16_t voltage_error_count{0};       // 连续电压异常次数，正常时清零
};

#endif //FOC_QD4310_QD4310_H
