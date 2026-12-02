/*
Copyright (C) 2018,2019 Jim Jiang <jim@lotlab.org>

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include "uart.h"
#include "CH554_SDCC.h"
#include "config.h"
#include "endpoints.h"
#include "system.h"
#include "usb_comm.h"
#include <stdbool.h>
#include <string.h>

#ifdef PIN_STANDBY
#define IS_CHARGING (PIN_CHARGING && !PIN_STANDBY)
#else
#define IS_CHARGING (PIN_CHARGING)
#endif

volatile uart_state uart_rx_state;
static volatile uint8_t recv_len, pos;
static uint8_t __XDATA volatile recv_buff[64];

static volatile bool uart_arrive_flag;
static bool last_success;
static uint8_t last_pos;
#ifdef VIA_ENABLE
static volatile uint8_t via_req_len = 0;
static volatile bool via_req_pending = false;
static uint8_t via_retry_ticks = 0;
static uint8_t via_retry_count = 0;
#endif

/**
 * @brief 发送数据
 * 
 * @param c 
 */
static void uart_tx(uint8_t c)
{
    SBUF1 = c;
    while (U1TI == 0)
        ;
    U1TI = 0;
}

/**
 * @brief 发送字节间节流延时（~380us @ 24MHz，防 nRF52 被 BLE 抢占时 UART0 溢出）
 *
 */
static void uart_tx_pace(void)
{
    for (volatile uint16_t i = 0; i < 220; i++) {
        __asm__("nop");
    }
}

/**
 * @brief 接收数据
 * 
 * @return uint8_t 
 */
static uint8_t uart_rx()
{
    while (U1RI == 0)
        ;
    U1RI = 0;
    return SBUF1;
}

/**
 * @brief 获取数据的校验和
 * 
 * @return uint8_t 
 */
static uint8_t checksum(uint8_t* data, uint8_t len)
{
    uint8_t sum = 0x00;

    for (int i = 0; i < len; i++)
        sum += data[i];
    return sum;
}

/**
 * @brief 初始化UART
 * 
 */
void uart_init()
{
    U1SM0 = 0; // 8Bit
    U1SMOD = 1; // fast mode
    U1REN = 1; //串口0接收使能
    SBAUD1 = 256 - (FREQ_SYS / 16 / 115200) & 0xFF;
    IP_EX |= bIP_UART1; // 提升 UART1 接收中断优先级，防止被 USB 中断阻塞丢字节
    IE_UART1 = 1; //启用串口中断
}

/**
 * @brief 解析发来的UART数据包
 * 
 */
static void uart_data_parser(void)
{
    if (checksum(recv_buff, recv_len - 1) != recv_buff[recv_len - 1]) {
        // 不做任何事情，等待下次重发
        return;
    }

    uint8_t command = recv_buff[0];
    if (command >= 0x80) {
        // 通信响应数据包
        uint8_t datalen = command & 0x7F;
        if (ResponseConfigurePacket(&recv_buff[1], datalen)) {
            last_success = true;
#ifdef VIA_ENABLE
            via_req_pending = false;
            via_retry_ticks = 0;
            via_retry_count = 0;
#endif
        }
    } else if (command >= 0x40) {
        uint8_t index = recv_buff[1];
        uint8_t kplen = (command & 0x3F);
        if (index == 0) {
            // 通常键盘数据包
            if (KeyboardGenericUpload(&recv_buff[2], kplen)) {
                last_success = true;
            }
        } else {
            // 附加数据包
            // 发过来的包的id和reportID一致，不用处理
            if (KeyboardExtraUpload(&recv_buff[1], kplen + 1)) {
                last_success = true;
            }
        }
    }
}

/**
 * @brief 发送当前主机的状态
 * 
 */
static void uart_send_status()
{
    uint8_t data = 0x10;
#ifdef PIN_CHARGING
    if (!IS_CHARGING) // 是否充满
        data |= 0x02;
#endif
    if (usb_state.is_ready) // 是否连接主机
        data |= 0x04;
    if (usb_state.protocol)
        data |= 0x08;
    if (last_success) // 上次接收状态
        data |= 0x01;
    uart_tx(data);
}

static uint8_t volatile __XDATA send_buff[64];
static uint8_t volatile send_len = 0;
static volatile bool led_pending = false;
static volatile uint8_t led_pending_val = 0;
static uint8_t rx_idle_ticks = 0;
static uint8_t busy_ticks = 0;

/**
 * @brief UART状态的定期检测
 * 
 */
void uart_check()
{
    // UART接收超时强制退出（20ms 无新字节则复位）
    if (uart_rx_state == STATE_DATA && last_pos == pos) {
        if (++rx_idle_ticks >= 20) {
            IE_UART1 = 0;
            if (uart_rx_state == STATE_DATA && last_pos == pos) {
                uart_rx_state = STATE_IDLE;
                pos = 0;
            }
            IE_UART1 = 1;
            rx_idle_ticks = 0;
        }
    } else {
        rx_idle_ticks = 0;
    }

    // 防止主机未轮询或总线异常导致 is_busy 永久死锁（50ms 超时恢复）
    if (usb_state.is_busy) {
        if (++busy_ticks >= 50) {
            IE_USB = 0;
            usb_state.is_busy = false;
            IE_USB = 1;
            busy_ticks = 0;
        }
    } else {
        busy_ticks = 0;
    }

    // UART数据接收完毕，准备解析（先解析再清标志，防止 ISR 覆盖 recv_buff）
    if (uart_arrive_flag) {
        uart_data_parser();
        uart_arrive_flag = false;
    }

#ifdef VIA_ENABLE
    if (via_req_pending && send_len == 0) {
        if (++via_retry_ticks >= 80) {
            via_retry_ticks = 0;
            if (via_retry_count < 4 && via_req_len > 0) {
                IE_USB = 0;
                if (via_req_pending && send_len == 0) {
                    send_len = via_req_len;
                    via_retry_count++;
                }
                IE_USB = 1;
            } else {
                via_req_pending = false;
            }
        }
    } else {
        via_retry_ticks = 0;
    }
#endif

    // 当前不在接收数据
    if (uart_rx_state == STATE_IDLE && !uart_arrive_flag) {
        if (last_success && !usb_state.is_busy) {
            // 仅在 USB 空闲时确认上一包成功收下，确保先让 nRF52 出队，再允许下一包下发
            uart_send_status();
            last_success = false;
        } else if (led_pending) {
            IE_USB = 0;
            uint8_t led_cmd = led_pending_val;
            led_pending = false;
            IE_USB = 1;
            uart_tx(led_cmd);
        } else if (send_len > 0) {
            // 有等待发送的数据则发送数据
            uint8_t tx_len = send_len;
            for (uint8_t i = 0; i < tx_len; i++) {
                uart_tx(send_buff[i]);
                if (i + 1 < tx_len) {
                    uart_tx_pace();
                }
            }
            IE_USB = 0;
            send_len = 0;
            IE_USB = 1;
        } else if (!usb_state.is_busy) { // USB 当前空闲，可以轮询下一个数据包
            // 没有等待发送的数据，发送定期Query状态包
            uart_send_status();
            // 重置success状态，默认接收失败
            last_success = false;
        }
    }
    last_pos = pos;
}

/**
 * @brief 接收数据
 * 
 */
void uart_recv(void)
{
    /**
     * Packet Format:
     *     Len  Type   Data[0] ... Data[Len-2]
     * Variable:
     *     len  buf[0] buf[1]  ... Buf[Len-1]
     */
    uint8_t data = uart_rx();

    if (uart_arrive_flag) {
        return;
    }

    switch (uart_rx_state) {
    case STATE_IDLE:
        if (data >= 0x40) {
            uint8_t expected_len = (data >= 0x80) ? ((data & 0x7F) + 2) : ((data & 0x3F) + 3);
            if (expected_len <= sizeof(recv_buff)) {
                recv_len = expected_len;
                pos = 0;
                recv_buff[pos++] = data;
                uart_rx_state = STATE_DATA;
            }
        }
        break;

    case STATE_DATA:
        if (pos < sizeof(recv_buff)) {
            recv_buff[pos++] = data;
            if (pos >= recv_len) {
                uart_rx_state = STATE_IDLE;
                uart_arrive_flag = true;
            }
        } else {
            uart_rx_state = STATE_IDLE;
            pos = 0;
        }
        break;
    }
}

/**
 * @brief 下发LED信号
 * 
 * @param val 
 */
void uart_send_led(uint8_t val)
{
    led_pending_val = 0x20 + (val & 0x1F);
    led_pending = true;
}

/**
 * @brief 下发keymap数据
 * 
 * @param data 
 * @param len 
 */
void uart_send_keymap(uint8_t* data, uint8_t len)
{
    if (len > sizeof(send_buff) - 2 || send_len > 0)
        return;

    send_buff[0] = len + 0x80; // command
    for (uint8_t i = 0; i < len; i++)
        send_buff[i + 1] = data[i];

    send_buff[len + 1] = checksum(send_buff, len + 1);
    send_len = len + 2; // cmd + sum
#ifdef VIA_ENABLE
    via_req_len = len + 2;
    via_req_pending = true;
    via_retry_ticks = 0;
    via_retry_count = 0;
#endif
}
