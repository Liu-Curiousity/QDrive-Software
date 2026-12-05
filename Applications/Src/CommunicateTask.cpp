/**
 * @file        CommunicateTask.cpp
 * @brief       通信任务
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-7-2
 * @version     V1.4.0
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-5-6
 *		        V1.1.0创建于2025-8-6, 添加低速控制
 *		        V1.1.0创建于2025-12-18, 添加角度步进控制
 *		        V1.1.1创建于2025-12-27, 适配新的QD4310类接口
 *		        V1.2.0创建于2026-3-9, 使用union联合替代数组实现命令解析,添加UART通信接口支持
 *		        V1.2.1创建于2026-3-12, 修复CAN通信失效的问题
 *		        V1.2.2创建于2026-5-4, 修复CAN通信发送超过指令长度帧可能导致的溢出问题
 *		        V1.2.3创建于2026-5-5, 优化上电初始化后通信开启逻辑
 *		        V1.3.0创建于2026-5-14, 添加通过Uart/Can设置零点和重启设备
 *		        V1.4.0创建于2026-7-2, 收到重启命令后先发送反馈报文再执行重启
 *		                             反馈报文添加控制状态反馈和错误码反馈
 * @copyright   (c) 2026 QDrive
 */

#include <algorithm>

#include "util.h"
#include "task_public.h"
#include "fdcan.h"
#include "usart.h"
#include "QD4310.h"

#include "usb_device.h"
#include "FreeRTOS.h"
#include "QDrive_cfg.h"
#include "queue.h"
#include "task.h"

using namespace std;

static constexpr uint32_t MANAGEMENT_ID = 0x100;
static constexpr uint8_t DATA_SIZE = 8;
static constexpr uint8_t UART_ID_SIZE = 2;
static constexpr uint8_t UART_OVERHEAD = UART_ID_SIZE + 1;

using CtrlType = QD4310::CtrlType;
using CommandResult = QD4310::CommandResult;
using CalibrationStatus = QD4310::CalibrationStatus;

enum class PlugType : uint8_t {
    CAN,
    UART,
};

enum class CmdType : uint8_t {
    Invalid,
    ReadParameter = 0x01,
    WriteParameter = 0x02,
    Control = 0x08,
    Calibrate = 0xF6,
    StoreParameters = 0xF8,
    RestoreParameters = 0xF9,
    Enable = 0xFC,
    Disable = 0xFD,
    SetZeroPos = 0xFE,
    Reboot = 0xFF,
};

struct RxPack {
    uint16_t id;
    PlugType plug;
    uint8_t data[DATA_SIZE];
};

extern QD4310 qd4310;
static uint8_t UART_RxBuffer[DATA_SIZE + UART_OVERHEAD + 1];
static QueueHandle_t xQueue1;

static uint16_t read_u16(const uint8_t *data) {
    return data[0] | static_cast<uint16_t>(data[1]) << 8;
}

static int16_t read_16(const uint8_t *data) {
    return data[0] | static_cast<int16_t>(data[1]) << 8;
}

static void write_u16(uint8_t *data, const uint16_t value) {
    data[0] = value & UINT8_MAX;
    data[1] = value >> 8;
}

static uint32_t read_u32(const uint8_t *data) {
    return read_u16(data) | static_cast<uint32_t>(read_u16(data + 2)) << 16;
}

static void write_u32(uint8_t *data, const uint32_t value) {
    write_u16(data, value & UINT16_MAX);
    write_u16(data + 2, value >> 16);
}

static bool is_request_id(const uint32_t id) {
    const auto node_id = qd4310.get_id();
    return id == node_id || id == MANAGEMENT_ID + node_id;
}

static void enqueue_request(const uint16_t id, const PlugType plug, const uint8_t *data, BaseType_t& task_woken) {
    RxPack request{.id = id, .plug = plug, .data = {}};
    copy_n(data, DATA_SIZE, request.data);
    xQueueSendToBackFromISR(xQueue1, &request, &task_woken);
}

static CmdType get_command(const RxPack& request) {
    if (request.id < MANAGEMENT_ID) return CmdType::Control;

    const auto command = static_cast<CmdType>(request.data[0]);
    if (command == CmdType::ReadParameter || command == CmdType::WriteParameter) return command;

    if (!all_of(request.data, request.data + DATA_SIZE - 1, [](uint8_t byte) { return byte == 0xFF; }))
        return CmdType::Invalid;

    const auto opcode = static_cast<CmdType>(request.data[DATA_SIZE - 1]);
    if (opcode == CmdType::Calibrate || opcode == CmdType::StoreParameters ||
        opcode == CmdType::RestoreParameters || opcode >= CmdType::Enable)
        return opcode;
    return CmdType::Invalid;
}

static constexpr int16_t MIT_SIGNED_MAX = 2047;

static int16_t decode_i12(const uint16_t raw) {
    return max<int16_t>(static_cast<int16_t>(raw << 4) >> 4, -MIT_SIGNED_MAX);
}

static bool set_control(const CtrlType mode, const uint8_t *data) {
    switch (mode) {
        case CtrlType::CurrentCtrl: {
            return qd4310.ctrl(
                mode,
                read_16(data) * (MAX_TORQUE / (INT16_MAX * FOC_TORQUE_CONSTANT))
            );
        }
        case CtrlType::SpeedCtrl:
        case CtrlType::LowSpeedCtrl:
            return qd4310.ctrl(
                mode,
                read_16(data) * (MAX_SPEED / INT16_MAX),
                read_16(data + 2) * (MAX_ACCEL / UINT16_MAX)
            );
        case CtrlType::AngleCtrl:
        case CtrlType::StepAngleCtrl: {
            return qd4310.ctrl(
                mode,
                read_16(data) * (MAX_ANGLE / INT16_MAX),
                read_16(data + 2) * (MAX_SPEED / INT16_MAX),
                read_16(data + 4) * (MAX_ACCEL / UINT16_MAX)
            );
        }
        case CtrlType::MitCtrl: {
            const uint16_t position = static_cast<uint16_t>(data[0]) << 8 | data[1];
            const auto speed = decode_i12(static_cast<uint16_t>(data[2]) << 4 | data[3] >> 4);
            const auto kp = decode_i12(static_cast<uint16_t>(data[3] & 0x0F) << 8 | data[4]);
            const auto kd = decode_i12(static_cast<uint16_t>(data[5]) << 4 | data[6] >> 4);
            const auto torque = decode_i12(static_cast<uint16_t>(data[6] & 0x0F) << 8 | data[7]);

            return qd4310.ctrl(
                mode,
                position * (MAX_ANGLE / INT16_MAX),
                speed * (MAX_SPEED / MIT_SIGNED_MAX),
                kp * (MAX_KP / (MIT_SIGNED_MAX * FOC_TORQUE_CONSTANT)),
                kd * (MAX_KD / (MIT_SIGNED_MAX * FOC_TORQUE_CONSTANT)),
                torque * (MAX_TORQUE / (MIT_SIGNED_MAX * FOC_TORQUE_CONSTANT))
            );
        }
        default:
            return false;
    }
}

static bool config_can_filter(FDCAN_HandleTypeDef *hfdcan) {
    FDCAN_FilterTypeDef Filter;
    Filter.IdType = FDCAN_STANDARD_ID;
    Filter.FilterIndex = 0;
    Filter.FilterType = FDCAN_FILTER_RANGE;
    Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    Filter.FilterID1 = 0;
    Filter.FilterID2 = MANAGEMENT_ID + UINT8_MAX;

    return HAL_FDCAN_ConfigFilter(hfdcan, &Filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK;
}

static bool can_transmit(const uint16_t id, const uint8_t *pdata) {
    const FDCAN_TxHeaderTypeDef TxHeader = {
        id, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
        FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
    };
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, pdata) == HAL_OK;
}

static void send_frame(const uint16_t id, const PlugType plug, const uint8_t *data, const bool reboot = false) {
    if (plug == PlugType::CAN) {
        if (can_transmit(id, data) && reboot) {
            const auto tx_buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
            while (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, tx_buffer)) {
                FDCAN_ProtocolStatusTypeDef can_status;
                if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &can_status) != HAL_OK || can_status.BusOff ||
                    can_status.LastErrorCode == FDCAN_PROTOCOL_ERROR_ACK)
                    break;
                delay(1);
            }
        }
    } else if (huart3.gState == HAL_UART_STATE_READY) {
        static uint8_t buffer[DATA_SIZE + UART_OVERHEAD];
        write_u16(buffer, id);
        copy_n(data, DATA_SIZE, buffer + UART_ID_SIZE);
        buffer[sizeof(buffer) - 1] = CRC8(buffer, sizeof(buffer) - 1, 0x07, 0x00, 0x00, false, false);
        if (HAL_UART_Transmit_DMA(&huart3, buffer, sizeof(buffer)) == HAL_OK && reboot) {
            while (huart3.gState != HAL_UART_STATE_READY)
                delay(1);
        }
    }
}

static void send_feedback(const RxPack& request, const bool status) {
    uint8_t data[DATA_SIZE];
    data[0] = qd4310.is_started() | status << 1 | static_cast<uint8_t>(qd4310.get_ctrl_type()) << 4;
    data[1] = qd4310.error_code;
    const float current = clamp(qd4310.get_current() / 10.0f, -1.0f, 1.0f);
    const float speed = clamp(qd4310.get_speed() / MAX_SPEED, -1.0f, 1.0f);
    const float angle = qd4310.get_angle() / MAX_ANGLE;
    write_u16(data + 2, static_cast<int16_t>(current * INT16_MAX));
    write_u16(data + 4, static_cast<int16_t>(speed * INT16_MAX));
    write_u16(data + 6, static_cast<int16_t>(angle * INT16_MAX));
    send_frame(request.id, request.plug, data);
}

static void send_command_reply(const RxPack& request, const CmdType command, const CommandResult result,
                               const uint16_t address = 0, const uint32_t value = 0) {
    uint8_t data[DATA_SIZE];
    data[0] = static_cast<uint8_t>(command) | 0x80;
    data[1] = static_cast<uint8_t>(result);
    write_u16(data + 2, address);
    write_u32(data + 4, value);
    send_frame(request.id, request.plug, data, command == CmdType::Reboot);
}

static void handle_parameters(const RxPack& request, const CmdType command) {
    const uint16_t address = read_u16(request.data + 2);
    const auto parameter = static_cast<QD4310::Parameter>(address);
    uint32_t value = 0;
    CommandResult result;
    if (command == CmdType::ReadParameter) {
        result = qd4310.read_parameter(parameter, value);
    } else {
        const auto new_value = read_u32(request.data + 4);
        result = qd4310.write_parameter(parameter, new_value);
        if (result == CommandResult::Success || result == CommandResult::PendingRestart)
            value = new_value;
    }

    send_command_reply(request, command, result, address, value);
}

static void handle_calibration(const RxPack& request) {
    auto result = CommandResult::RequiresDisabled;
    uint32_t detail = 0;
    if (!qd4310.is_started()) {
        const auto status = qd4310.calibrate();
        xQueueReset(xQueue1);

        if (status == CalibrationStatus::Success) result = CommandResult::Success;
        else if (status == CalibrationStatus::OtherError) result = CommandResult::StorageError;
        else {
            result = CommandResult::OperationError;
            detail = static_cast<uint32_t>(status);
        }
    }
    send_command_reply(request, CmdType::Calibrate, result, 0, detail);
}

static void handle_management(const RxPack& request, const CmdType command) {
    auto result = CommandResult::Success;
    switch (command) {
        case CmdType::StoreParameters:
            if (qd4310.is_started()) result = CommandResult::RequiresDisabled;
            else if (!qd4310.store_parameters()) result = CommandResult::StorageError;
            break;
        case CmdType::RestoreParameters:
            qd4310.restore_parameters();
            break;
        case CmdType::Enable:
            if (!qd4310.start()) result = CommandResult::OperationError;
            break;
        case CmdType::Disable:
            if (!qd4310.stop()) result = CommandResult::OperationError;
            break;
        case CmdType::SetZeroPos:
            if (qd4310.is_started()) result = CommandResult::RequiresDisabled;
            else if (!qd4310.set_zero_position()) result = CommandResult::StorageError;
            break;
        case CmdType::Reboot:
            break;
        default:
            return;
    }
    send_command_reply(request, command, result);
    if (command == CmdType::Reboot)
        NVIC_SystemReset();
}

static bool start_can_receive(FDCAN_HandleTypeDef *hfdcan) {
    return HAL_FDCAN_Start(hfdcan) == HAL_OK &&
           HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF, 0) == HAL_OK;
}

static bool start_uart_receive(UART_HandleTypeDef *huart) {
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, UART_RxBuffer, sizeof(UART_RxBuffer)) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
        return true;
    }
    return false;
}

void disconnect_usb() {
    __HAL_RCC_USB_FORCE_RESET();
    delay_ms(200);
    __HAL_RCC_USB_RELEASE_RESET();

    GPIO_InitTypeDef GPIO_Initure;
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_Initure.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_Initure.Pull = GPIO_PULLDOWN;
    GPIO_Initure.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_Initure);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
    delay_ms(300);
}

void StartCommunicateTask(void *argument) {
    xQueue1 = xQueueCreate(5, sizeof(RxPack));
    // 1.等待foc启动
    while (!qd4310.is_enabled())
        delay(10);
    // 2.初始化CAN并开启CAN接收
    config_can_filter(&hfdcan1);
    start_can_receive(&hfdcan1);
    // 3.开启UART接收
    start_uart_receive(&huart3);
    // 4.启动USB-CDC
    disconnect_usb(); //USB重枚举
    MX_USB_Device_Init();

    RxPack request;
    while (true) {
        xQueueReceive(xQueue1, &request, portMAX_DELAY);
        const auto command = get_command(request);
        if (command == CmdType::Invalid) continue;

        qd4310.feed_timeout();
        if (command == CmdType::Control) {
            const auto mode = qd4310.get_configured_mode();
            send_feedback(request, mode && set_control(*mode, request.data));
        } else if (command == CmdType::ReadParameter || command == CmdType::WriteParameter) {
            handle_parameters(request, command);
        } else if (command == CmdType::Calibrate) {
            handle_calibration(request);
        } else {
            handle_management(request, command);
        }
    }
}

/**
 * @brief 设置CAN波特率
 * */
static uint32_t can_baudrate_prescaler(const uint32_t baudrate) {
    if (baudrate == 0 || baudrate > 1'000'000) return 0;
    const auto& init = hfdcan1.Init;
    const uint32_t clock = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    const uint32_t bit_clock = baudrate * (1 + init.NominalTimeSeg1 + init.NominalTimeSeg2);
    const uint32_t prescaler = clock / bit_clock;
    return IS_FDCAN_NOMINAL_PRESCALER(prescaler) && clock % bit_clock == 0 ? prescaler : 0;
}

bool CAN_IsBaudRateValid(const uint32_t baudrate) {
    return can_baudrate_prescaler(baudrate) != 0;
}

bool CAN_InitBaudRate(const uint32_t baudrate) {
    const auto prescaler = can_baudrate_prescaler(baudrate);
    if (!prescaler) return false;

    hfdcan1.Init.NominalPrescaler = prescaler;
    return HAL_FDCAN_Init(&hfdcan1) == HAL_OK;
}

/**
 * @brief CAN接收回调函数
 * */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (hfdcan == &hfdcan1) {
        FDCAN_RxHeaderTypeDef RxHeader;
        static uint8_t data[64]; // HAL按DLC读取数据
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, data) != HAL_OK) break;
            if (RxHeader.IdType == FDCAN_STANDARD_ID && RxHeader.RxFrameType == FDCAN_DATA_FRAME &&
                RxHeader.FDFormat == FDCAN_CLASSIC_CAN && RxHeader.DataLength == FDCAN_DLC_BYTES_8 &&
                is_request_id(RxHeader.Identifier)) {
                enqueue_request(RxHeader.Identifier, PlugType::CAN, data, xHigherPriorityTaskWoken);
            }
        }
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs) {
    if (hfdcan == &hfdcan1) {
        if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != RESET) {
            FDCAN_ProtocolStatusTypeDef status{};
            if (HAL_FDCAN_GetProtocolStatus(hfdcan, &status) == HAL_OK && status.BusOff)
                CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
        }
    }
}

/**
 * @brief UART空闲接收回调函数
 * */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (huart == &huart3) {
        if (Size == DATA_SIZE + UART_OVERHEAD) {
            const auto id = read_u16(UART_RxBuffer);
            if (is_request_id(id) &&
                CRC8(UART_RxBuffer, Size - 1, 0x07, 0x00, 0x00, false, false) == UART_RxBuffer[Size - 1]) {
                enqueue_request(id, PlugType::UART, UART_RxBuffer + UART_ID_SIZE, xHigherPriorityTaskWoken);
            }
        }
        start_uart_receive(huart);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart3) {
        __HAL_UNLOCK(huart);
        start_uart_receive(huart);
    }
}
