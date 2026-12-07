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
#include "QD4310Storage.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "retarget/CDC_Tx_DualBuffer.h"
#include "FreeRTOS.h"
#include "QDrive_cfg.h"
#include "queue.h"
#include "task.h"

using namespace std;

static constexpr int16_t INT12_MAX = 2047;
static constexpr uint32_t MANAGEMENT_ID = 0x100;
static constexpr uint8_t DATA_SIZE = 8;
static constexpr uint8_t UART_ID_SIZE = 2;
static constexpr uint8_t UART_FRAME_SIZE = DATA_SIZE + UART_ID_SIZE + 1;
static constexpr uint8_t REQUEST_QUEUE_SIZE = 15;

using CtrlType = QD4310::CtrlType;
using CalibrationStatus = QD4310::CalibrationStatus;

enum class CommandResult : uint8_t {
    Success = 0x00,
    UnknownParameter = static_cast<uint8_t>(QD4310Storage::ParameterResult::UnknownParameter),
    InvalidValue = static_cast<uint8_t>(QD4310Storage::ParameterResult::InvalidValue),
    ReadOnly = static_cast<uint8_t>(QD4310Storage::ParameterResult::ReadOnly),
    RequiresDisabled = 0x05,
    StorageError = 0x06,
    OperationError = 0x07,
    CalibrationEnvironmentError = 0x11,
    CalibrationVoltageError = 0x12,
    CalibrationCurrentSensorError = 0x13,
    CalibrationDriverError = 0x14,
    CalibrationEncoderError = 0x15,
};

enum class PlugType : uint8_t {
    CAN,
    UART,
    CDC,
};

enum class CmdType : uint8_t {
    ReadParameter = 0x01,
    WriteParameter = 0x02,
    ReadStatus = 0x77,
    Calibrate = 0x78,
    StoreParameters = 0x79,
    RestoreParameters = 0x7A,
    ClearErrors = 0x7B,
    Enable = 0x7C,
    Disable = 0x7D,
    SetZeroPos = 0x7E,
    Reboot = 0x7F,
};

struct RxPack {
    uint16_t id;
    PlugType plug;
    uint8_t data[DATA_SIZE];
};

extern QD4310 qd4310;
static uint8_t UART_RxBuffer[UART_FRAME_SIZE + 1];
static uint8_t CDC_RxFrame[UART_FRAME_SIZE];
static TxDualBuffer<uint8_t, REQUEST_QUEUE_SIZE * UART_FRAME_SIZE> cdc_tx_buffer(CDC_Transmit_FS);
static QueueHandle_t xQueue1;

static uint16_t read_u16(const uint8_t *data) {
    return data[0] | static_cast<uint16_t>(data[1]) << 8;
}

static int16_t read_16(const uint8_t *data) {
    return static_cast<int16_t>(read_u16(data));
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

static int16_t decode_i12(const uint16_t raw) {
    return static_cast<int16_t>(raw << 4) >> 4;
}

struct CanTiming {
    uint32_t clock = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    uint32_t time_quanta = 1 + hfdcan1.Init.NominalTimeSeg1 + hfdcan1.Init.NominalTimeSeg2;

    [[nodiscard]] uint32_t prescaler(const uint32_t baudrate) const {
        const uint32_t value = baudrate ? clock / time_quanta / baudrate : 0;
        return IS_FDCAN_NOMINAL_PRESCALER(value) ? value : 0;
    }
};

static bool is_request_id(const uint32_t id) {
    return id == qd4310.get_id() || id == MANAGEMENT_ID + qd4310.get_id();
}

static void enqueue_request(const uint16_t id, const PlugType plug, const uint8_t *data, BaseType_t& task_woken) {
    RxPack request{.id = id, .plug = plug, .data = {}};
    copy_n(data, DATA_SIZE, request.data);
    xQueueSendToBackFromISR(xQueue1, &request, &task_woken);
}

static uint8_t frame_crc(const uint8_t *frame) {
    return CRC8(frame, UART_FRAME_SIZE - 1, 0x07, 0x00, 0x00, false, false);
}

static void enqueue_uart_frame(const uint8_t *frame, const PlugType plug, BaseType_t& task_woken) {
    const auto id = read_u16(frame);
    if (is_request_id(id) && frame_crc(frame) == frame[UART_FRAME_SIZE - 1])
        enqueue_request(id, plug, frame + UART_ID_SIZE, task_woken);
}

static void encode_uart_frame(uint8_t *frame, const uint16_t id, const uint8_t *data) {
    write_u16(frame, id);
    copy_n(data, DATA_SIZE, frame + UART_ID_SIZE);
    frame[UART_FRAME_SIZE - 1] = frame_crc(frame);
}

static bool set_control(const CtrlType mode, const uint8_t *data) {
    switch (mode) {
        case CtrlType::CurrentCtrl:
            return qd4310.ctrl(
                mode,
                read_16(data) * (config.TMAX / (INT16_MAX * FOC_TORQUE_CONSTANT))
            );
        case CtrlType::SpeedCtrl:
        case CtrlType::LowSpeedCtrl:
            return qd4310.ctrl(
                mode,
                read_16(data) * (config.VMAX / INT16_MAX),
                read_16(data + 2) * (config.AMAX / INT16_MAX)
            );
        case CtrlType::AngleCtrl:
        case CtrlType::StepAngleCtrl:
            return qd4310.ctrl(
                mode,
                read_16(data) * (config.PMAX / INT16_MAX),
                read_16(data + 2) * (config.VMAX / INT16_MAX),
                read_16(data + 4) * (config.AMAX / INT16_MAX)
            );
        case CtrlType::MitCtrl: {
            const auto position = read_16(data);
            const auto speed = decode_i12(read_u16(data + 2));
            const auto kp = decode_i12(read_u16(data + 3) >> 4);
            const auto kd = decode_i12(read_u16(data + 5));
            const auto torque = decode_i12(read_u16(data + 6) >> 4);

            return qd4310.ctrl(
                mode,
                position * (config.PMAX / INT16_MAX),
                speed * (config.VMAX / INT12_MAX),
                kp * (config.KPMAX / (INT12_MAX * FOC_TORQUE_CONSTANT)),
                kd * (config.KDMAX / (INT12_MAX * FOC_TORQUE_CONSTANT)),
                torque * (config.TMAX / (INT12_MAX * FOC_TORQUE_CONSTANT))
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
    } else if (plug == PlugType::CDC) {
        uint8_t frame[UART_FRAME_SIZE];
        encode_uart_frame(frame, id, data);
        if (cdc_tx_buffer.inBuffer(frame, sizeof(frame)) && reboot) {
            while (cdc_tx_buffer.isTransmitting())
                delay(1);
        }
    } else if (huart3.gState == HAL_UART_STATE_READY) {
        static uint8_t buffer[UART_FRAME_SIZE];
        encode_uart_frame(buffer, id, data);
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
    const float torque = clamp(qd4310.get_current() * (FOC_TORQUE_CONSTANT / config.TMAX), -1.0f, 1.0f);
    const float speed = clamp(qd4310.get_speed() / config.VMAX, -1.0f, 1.0f);
    const float angle = clamp(qd4310.get_angle() / config.PMAX, -1.0f, 1.0f);
    write_u16(data + 2, static_cast<int16_t>(angle * INT16_MAX));
    write_u16(data + 4, static_cast<int16_t>(speed * INT16_MAX));
    write_u16(data + 6, static_cast<int16_t>(torque * INT16_MAX));
    send_frame(qd4310.get_id(), request.plug, data);
}

static void send_command_reply(const RxPack& request, const CmdType command, const CommandResult result,
                               const uint16_t address = 0xFFFF, const uint32_t value = 0xFFFFFFFF) {
    uint8_t data[DATA_SIZE];
    data[0] = static_cast<uint8_t>(command) | 0x80;
    data[1] = static_cast<uint8_t>(result);
    write_u16(data + 2, address);
    write_u32(data + 4, result == CommandResult::Success ? value : UINT32_MAX);
    send_frame(request.id, request.plug, data, command == CmdType::Reboot);
}

static CommandResult calibrate() {
    if (qd4310.is_started()) return CommandResult::RequiresDisabled;
    auto status = qd4310.calibrate();
    if (status == CalibrationStatus::Success && !QD4310Storage::store_calibration(qd4310))
        status = CalibrationStatus::OtherError;
    xQueueReset(xQueue1);
    switch (status) {
        case CalibrationStatus::Success: return CommandResult::Success;
        case CalibrationStatus::EnvironmentError: return CommandResult::CalibrationEnvironmentError;
        case CalibrationStatus::VoltageError: return CommandResult::CalibrationVoltageError;
        case CalibrationStatus::CurrentSensorError: return CommandResult::CalibrationCurrentSensorError;
        case CalibrationStatus::DriverError: return CommandResult::CalibrationDriverError;
        case CalibrationStatus::EncoderError: return CommandResult::CalibrationEncoderError;
        case CalibrationStatus::OtherError: return CommandResult::StorageError;
        default: return CommandResult::OperationError;
    }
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
    xQueue1 = xQueueCreate(REQUEST_QUEUE_SIZE, sizeof(RxPack));
    // 1.等待foc启动
    while (!qd4310.is_enabled())
        delay(10);
    // 2.应用ID
    qd4310.set_id(config.id);
    // 2.初始化CAN并开启CAN接收
    const CanTiming timing;
    const auto initial_prescaler = hfdcan1.Init.NominalPrescaler;
    auto prescaler = timing.prescaler(config.can_baudrate);
    if (prescaler && prescaler != initial_prescaler) {
        hfdcan1.Init.NominalPrescaler = prescaler;
        if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) prescaler = 0;
    }
    if (!prescaler) config.can_baudrate = timing.clock / timing.time_quanta / initial_prescaler;
    config_can_filter(&hfdcan1);
    start_can_receive(&hfdcan1);
    // 3.开启UART接收
    if (config.uart_baudrate != huart3.Init.BaudRate) {
        huart3.Init.BaudRate = config.uart_baudrate;
        if (HAL_UART_Init(&huart3) != HAL_OK) Error_Handler();
    }
    start_uart_receive(&huart3);
    // 4.启动USB-CDC
    disconnect_usb(); //USB重枚举
    MX_USB_Device_Init();

    RxPack request;
    while (true) {
        xQueueReceive(xQueue1, &request, portMAX_DELAY);
        qd4310.feed_timeout(); // TODO:timeout_error总会被清除

        if (request.id == qd4310.get_id()) {
            send_feedback(request, set_control(config.mode, request.data));
            continue;
        }

        const auto command = static_cast<CmdType>(request.data[0]);
        if (request.id == MANAGEMENT_ID + qd4310.get_id() && command == CmdType::ReadStatus) {
            send_feedback(request, true);
            continue;
        }
        auto result = CommandResult::Success;
        uint16_t address = 0xFFFF;
        uint32_t value = 0xFFFFFFFF;
        if (command == CmdType::ReadParameter) {
            address = read_u16(request.data + 2);
            result = static_cast<CommandResult>(QD4310Storage::read_parameter(address, value));
        } else if (command == CmdType::WriteParameter) {
            address = read_u16(request.data + 2);
            value = read_u32(request.data + 4);
            result = static_cast<CommandResult>(QD4310Storage::write_parameter(address, value));
        } else if (command == CmdType::Calibrate) {
            result = calibrate();
        } else if (command == CmdType::StoreParameters) {
            if (qd4310.is_started()) result = CommandResult::RequiresDisabled;
            else if (!QD4310Storage::store_parameters())
                result = CommandResult::StorageError;
        } else if (command == CmdType::RestoreParameters) {
            QD4310Storage::restore_parameters();
        } else if (command == CmdType::ClearErrors) {
            qd4310.clear_errors();
        } else if (command == CmdType::Enable) {
            if (!qd4310.start()) result = CommandResult::OperationError;
        } else if (command == CmdType::Disable) {
            if (!qd4310.stop()) result = CommandResult::OperationError;
        } else if (command == CmdType::SetZeroPos) {
            if (!qd4310.set_zero_position()) result = CommandResult::RequiresDisabled;
            else if (!QD4310Storage::store_zero_position(qd4310)) result = CommandResult::StorageError;
        } else if (command != CmdType::Reboot) {
            continue;
        }
        send_command_reply(request, command, result, address, value);
        if (command == CmdType::Reboot)
            NVIC_SystemReset();
    }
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
        if (Size == UART_FRAME_SIZE)
            enqueue_uart_frame(UART_RxBuffer, PlugType::UART, xHigherPriorityTaskWoken);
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

static uint8_t cdc_rx_size;

void CDC_Receive_FS_Callback(uint8_t *Buf, uint32_t *Len) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    for (uint32_t i = 0; i < *Len; ++i) {
        CDC_RxFrame[cdc_rx_size++] = Buf[i];
        if (cdc_rx_size == UART_FRAME_SIZE) {
            enqueue_uart_frame(CDC_RxFrame, PlugType::CDC, xHigherPriorityTaskWoken);
            cdc_rx_size = 0;
        }
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void CDC_TransmitCplt_FS_Callback() {
    cdc_tx_buffer.transmitComplete();
}

void CDC_DeInit_FS_Callback() {
    cdc_rx_size = 0;
    cdc_tx_buffer.reset();
}
