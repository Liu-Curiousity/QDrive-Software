#include "util.h"

/**
 * @brief 反转字节(按bit反转)
 * */
static uint8_t ReverseBits(uint8_t data) {
    data = ((data & 0x55) << 1) | ((data & 0xAA) >> 1);
    data = ((data & 0x33) << 2) | ((data & 0xCC) >> 2);
    data = ((data & 0x0F) << 4) | ((data & 0xF0) >> 4);
    return data;
}

uint8_t CRC8(const uint8_t *data, uint32_t len, uint8_t polynomial, uint8_t init,
             uint8_t xor_out, bool input_invert, bool output_invert) {
    /**1.校验参数**/
    assert_param(data != NULL);
    assert_param(len > 0);
    /**2.变量定义**/
    uint8_t crc = init;
    /**3.计算**/
    do {
        crc ^= input_invert ? ReverseBits(*(data++)) : *(data++);
        for (uint8_t i = 0; i < 8; ++i) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ polynomial;
            } else {
                crc <<= 1;
            }
        }
    } while (--len);
    return output_invert ? ReverseBits(crc ^ xor_out) : (crc ^ xor_out);
}

float atof_lite(const char *s) {
    if (!s) return 0.0f;

    // 可选符号
    const bool negative = *s == '-';
    if (negative || *s == '+') ++s;

    // 解析整数部分
    float int_part = 0.0f;
    bool has_digit = false;
    while (*s >= '0' && *s <= '9') {
        has_digit = true;
        int_part = int_part * 10.0f + (float)(*s - '0');
        ++s;
    }

    // 解析小数部分
    float frac_part = 0.0f;
    float scale = 1.0f;
    if (*s == '.') {
        ++s;
        while (*s >= '0' && *s <= '9') {
            has_digit = true;
            frac_part = frac_part * 10.0f + (float)(*s - '0');
            scale *= 10.0f;
            ++s;
        }
    }

    if (!has_digit) return 0.0f;

    const float result = int_part + (frac_part / scale);
    return negative ? -result : result;
}