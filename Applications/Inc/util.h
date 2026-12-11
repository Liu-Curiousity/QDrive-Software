/**
 * @brief 		util.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2026/12/3
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2026/12/3
 * */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "stdbool.h"

uint8_t CRC8(const uint8_t *data, uint32_t len, uint8_t polynomial, uint8_t init,
             uint8_t xor_out, bool input_invert, bool output_invert);

float atof_lite(const char *s);

#ifdef __cplusplus
};
#endif
