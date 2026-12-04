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

static constexpr auto CAN_ID_BASE_RX = 0x400;
static constexpr auto CAN_ID_BASE_TX = 0x500;

class RxPack {
public:
    enum class PlugType : uint8_t {
        CAN = 0x00,  // CAN总线
        UART = 0x01, // UART串口
        PWM = 0x02,  // PWM信号
    };

    enum class CmdType : uint8_t {
        NOP = 0x00,           // 无操作
        Enable = 0x01,        // 使能
        Disable = 0x02,       // 失能
        CurrentCtrl = 0x03,   // 电流控制
        SpeedCtrl = 0x04,     // 速度控制
        AngleCtrl = 0x05,     // 角度控制
        LowSpeedCtrl = 0x06,  // 低速控制
        StepAngleCtrl = 0x07, // 角度步进控制

        Reboot = 0xFF,     // 重启
        SetZeroPos = 0xFE, // 设置零点
        ClearError = 0xFB, // 清除错误
    };

    static bool is_CmdType(const CmdType cmd) {
        switch (cmd) {
            case CmdType::NOP:
            case CmdType::Enable:
            case CmdType::Disable:
            case CmdType::CurrentCtrl:
            case CmdType::SpeedCtrl:
            case CmdType::AngleCtrl:
            case CmdType::LowSpeedCtrl:
            case CmdType::StepAngleCtrl:
            case CmdType::Reboot:
            case CmdType::SetZeroPos:
            case CmdType::ClearError:
                return true;
            default:
                return false;
        }
    }

    static constexpr auto PACK_MAX_SIZE = 8;

    union RxData {
        struct __attribute__((packed)) {
            CmdType cmd_type; // 命令类型
            int16_t data;     // 命令数据
        } fields;

        uint8_t raw[PACK_MAX_SIZE]; // 原始数据
    } rx_data{};

    PlugType plug = PlugType::CAN;
};

struct TxPack {
    static constexpr auto PACK_MAX_SIZE = 8;

    uint8_t id; // 电机ID
    union {
        struct __attribute__((packed)) {
            uint8_t motor_state; // 电机状态
            uint8_t error_code;  // 错误码(预留)
            int16_t current;     // Q轴电流
            int16_t speed;       // 电机转速
            int16_t angle;       // 电机角度
        } data;

        uint8_t raw[PACK_MAX_SIZE]; // 原始数据
    };

    uint8_t crc8; // CRC8校验
};

extern QD4310 qd4310;
static uint8_t UART_RxBuffer[sizeof(RxPack::rx_data) + 2]; // UART接收缓冲区

static bool config_can_filter(FDCAN_HandleTypeDef *hfdcan) {
    FDCAN_FilterTypeDef Filter;
    Filter.IdType = FDCAN_STANDARD_ID;
    Filter.FilterIndex = 0;
    Filter.FilterType = FDCAN_FILTER_RANGE;
    Filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    Filter.FilterID1 = CAN_ID_BASE_RX;
    Filter.FilterID2 = CAN_ID_BASE_RX + UINT8_MAX;

    return HAL_FDCAN_ConfigFilter(hfdcan, &Filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK;
}

static bool can_transmit(const uint8_t length, const uint8_t *pdata) {
    /*定义CAN数据包头*/
    static FDCAN_TxHeaderTypeDef TxHeader = {
        CAN_ID_BASE_TX, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
        FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
    };
    TxHeader.Identifier = CAN_ID_BASE_TX + qd4310.get_id();
    TxHeader.DataLength = length;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, pdata) == HAL_OK;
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

void USB_Disconnected() {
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

xQueueHandle xQueue1;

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
    USB_Disconnected(); //USB重枚举
    MX_USB_Device_Init();

    RxPack rx_command;
    while (true) {
        xQueueReceive(xQueue1, &rx_command, portMAX_DELAY);
        if (!RxPack::is_CmdType(rx_command.rx_data.fields.cmd_type)) continue;
        qd4310.feed_timeout(); // 喂狗,重置超时计时器

        bool status = false;
        switch (rx_command.rx_data.fields.cmd_type) {
            case RxPack::CmdType::NOP: // NOP指令,只发送反馈报文
                status = true;
                break;
            case RxPack::CmdType::Enable: // 使能指令
                status = qd4310.start();
                break;
            case RxPack::CmdType::Disable: // 失能指令
                status = qd4310.stop();
                break;
            case RxPack::CmdType::CurrentCtrl: // 电流控制
                status = qd4310.ctrl(
                    QD4310::CtrlType::CurrentCtrl,
                    rx_command.rx_data.fields.data * 10.0f / INT16_MAX
                );
                break;
            case RxPack::CmdType::SpeedCtrl: // 速度控制
                status = qd4310.ctrl(
                    QD4310::CtrlType::SpeedCtrl,
                    rx_command.rx_data.fields.data * MAX_SPEED / INT16_MAX
                );
                break;
            case RxPack::CmdType::AngleCtrl: // 角度控制
                status = qd4310.ctrl(
                    QD4310::CtrlType::AngleCtrl,
                    rx_command.rx_data.fields.data * MAX_ANGLE / UINT16_MAX
                );
                break;
            case RxPack::CmdType::LowSpeedCtrl: // 低速控制
                status = qd4310.ctrl(
                    QD4310::CtrlType::LowSpeedCtrl,
                    rx_command.rx_data.fields.data * MAX_SPEED / INT16_MAX
                );
                break;
            case RxPack::CmdType::StepAngleCtrl: // 角度步进
                status = qd4310.ctrl(
                    QD4310::CtrlType::StepAngleCtrl,
                    rx_command.rx_data.fields.data * MAX_STEP_ANGLE / INT16_MAX
                );
                break;
            case RxPack::CmdType::Reboot: // 重启
                status = true;
                break;
            case RxPack::CmdType::SetZeroPos: // 设置零点
                status = qd4310.set_zero_position();
                break;
            default:
                status = false;
                break;
        }
        static TxPack tx_pack{};
        tx_pack.id = qd4310.get_id();
        tx_pack.data.motor_state = qd4310.is_started() | status << 1 |
                                   static_cast<uint8_t>(qd4310.get_ctrl_type()) << 4; // 电机状态
        tx_pack.data.error_code = qd4310.error_code;                                  // 错误码
        tx_pack.data.current = qd4310.get_current() / 10 * INT16_MAX;                 // Q轴电流
        tx_pack.data.speed = qd4310.get_speed() / MAX_SPEED * INT16_MAX;              // 电机转速
        tx_pack.data.angle = qd4310.get_angle() / MAX_ANGLE * UINT16_MAX;             // 电机角度
        tx_pack.crc8 = CRC8(reinterpret_cast<uint8_t *>(&tx_pack), sizeof(tx_pack) - 1, 0x07, 0x00, 0x00, false, false);
        // 根据不同的接口类型发送反馈报文
        if (rx_command.plug == RxPack::PlugType::CAN) {
            can_transmit(sizeof(tx_pack.raw), tx_pack.raw);
        } else if (rx_command.plug == RxPack::PlugType::UART) {
            HAL_UART_Transmit_DMA(&huart3, reinterpret_cast<uint8_t *>(&tx_pack), sizeof(tx_pack));
        } else if (rx_command.plug == RxPack::PlugType::PWM) {} else {}

        // 发送完毕后如果是重启指令则重启设备
        if (rx_command.rx_data.fields.cmd_type == RxPack::CmdType::Reboot) {
            NVIC_SystemReset();
        }
    }
}

/**
 * @brief 设置CAN波特率
 * */
bool CAN_SetBaudRate(const uint32_t baudrate) {
    if (baudrate == 0 || baudrate > 1'000'000) return false;

    auto& init = hfdcan1.Init;
    const uint32_t clock = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    const uint32_t bit_clock = baudrate * (1 + init.NominalTimeSeg1 + init.NominalTimeSeg2);
    const uint32_t prescaler = clock / bit_clock;
    if (!IS_FDCAN_NOMINAL_PRESCALER(prescaler) || clock % bit_clock != 0) return false;

    vTaskSuspendAll();
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_DisableIRQ(FDCAN1_IT1_IRQn);
    const bool running = hfdcan1.State == HAL_FDCAN_STATE_BUSY;
    bool success = !running || HAL_FDCAN_Stop(&hfdcan1) == HAL_OK;
    if (success) {
        init.NominalPrescaler = prescaler;
        success = HAL_FDCAN_Init(&hfdcan1) == HAL_OK && (
                      !running || (config_can_filter(&hfdcan1) && start_can_receive(&hfdcan1)));
    }
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    xTaskResumeAll();
    return success;
}

/**
 * @brief CAN接收回调函数
 * */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (hfdcan == &hfdcan1) {
        static FDCAN_RxHeaderTypeDef RxHeader;
        static RxPack rx_command{.rx_data = {}, .plug = RxPack::PlugType::CAN};
        /*如果FIFO中有数据*/
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
            /*读取数据*/
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, rx_command.rx_data.raw) != HAL_OK) break;
            // 如果是自己ID的报文且数据长度匹配,进行处理
            if (RxHeader.Identifier == CAN_ID_BASE_RX + qd4310.get_id() && RxHeader.DataLength == 3) {
                xQueueSendToBackFromISR(xQueue1, &rx_command, &xHigherPriorityTaskWoken);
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
        static RxPack rx_command{.rx_data = {}, .plug = RxPack::PlugType::UART};
        // 如果是自己ID的报文、数据长度匹配且CRC8校验通过,进行处理
        // id:1 byte, cmd:1 byte, data:2 bytes, crc8:1 byte
        if (UART_RxBuffer[0] == qd4310.get_id() && Size == 5 &&
            CRC8(UART_RxBuffer, Size - 1, 0x07, 0x00, 0x00, false, false) == UART_RxBuffer[4]) {
            std::copy_n(UART_RxBuffer + 1, 3, rx_command.rx_data.raw);
            xQueueSendToBackFromISR(xQueue1, &rx_command, &xHigherPriorityTaskWoken);
        }
        std::fill_n(UART_RxBuffer, sizeof(UART_RxBuffer), 0);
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
