/**
 * @brief 		CDC_Tx_DualBuffer.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2025/9/11
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2025/9/11
 * */

#pragma once

#include <algorithm>

template <typename Tp, std::size_t Nm>
class TxDualBuffer {
public:
    explicit TxDualBuffer(uint8_t (*TxFunc)(uint8_t *, uint16_t)) : TxFunc(TxFunc) {};

    [[nodiscard]] bool isTransmitting() const { return transmitting; }

    bool inBuffer(const Tp *buf, std::size_t len) {
        HAL_NVIC_DisableIRQ(USB_LP_IRQn);
        bool result = Nm - buffer_index >= len;
        if (result) {
            std::copy(buf, buf + len, vice_buffer + buffer_index);
            buffer_index += len;
            if (!transmitting) result = start_transmit();
        }
        HAL_NVIC_EnableIRQ(USB_LP_IRQn);
        return result;
    }

    void transmitComplete() {
        if (buffer_index) start_transmit();
        else transmitting = false;
    }

    void reset() {
        buffer_index = 0;
        transmitting = false;
    }

private:
    Tp buffer1[Nm]{};
    Tp buffer2[Nm]{};
    Tp *main_buffer{buffer1};
    Tp *vice_buffer{buffer2};
    size_t buffer_index{0};
    volatile bool transmitting{false};
    uint8_t (*TxFunc)(uint8_t *, uint16_t);

    bool start_transmit() {
        const bool started = TxFunc(reinterpret_cast<uint8_t *>(vice_buffer), buffer_index) == 0;
        if (started)
            std::swap(main_buffer, vice_buffer);
        buffer_index = 0;
        transmitting = started;
        return started;
    }
};
