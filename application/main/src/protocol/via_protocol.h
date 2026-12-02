/*
 * QMK VIA Protocol v12 (0x000C) adaptation for nrf52-keyboard
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VIA_PROTOCOL_VERSION 0x000C
#define VIA_RAW_EPSIZE 32
#define VIA_MACRO_COUNT 16

/**
 * @brief 从中断/UART 接收线程将 32 字节 VIA Raw HID 数据包入队并触发处理事件
 *
 * @param data 指向接收载荷的指针
 * @param len  载荷长度（不足 32 字节自动补 0，超过 32 字节截断）
 */
void via_rx_enqueue_isr(const uint8_t* data, uint8_t len);

/**
 * @brief 供 data_storage / macro 调用：触发 VIA 宏播放（非阻塞异步播放）
 *
 * @param id 宏编号 (0..15)
 * @return true  该宏已由 VIA 引擎接管播放
 * @return false 未启用或编号越界，交由旧引擎处理
 */
bool via_macro_play(uint8_t id);

#ifdef __cplusplus
}
#endif
