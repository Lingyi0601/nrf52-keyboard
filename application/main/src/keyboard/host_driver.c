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

#include "keyboard_host_driver.h"
#include <stddef.h>
#include <stdint.h>

#include "../config/keyboard_config.h"
#include "action_util.h"
#include "events.h"
#include "keyboard_evt.h"
#ifdef MOUSEKEY_ENABLE
#include "mousekey.h"
#endif
#include "report.h"

#define DIRTY_KEYBOARD (1U << 0)
#define DIRTY_NKRO     (1U << 1)
#define DIRTY_MOUSE    (1U << 2)
#define DIRTY_SYSTEM   (1U << 3)
#define DIRTY_CONSUMER (1U << 4)

#ifdef NKRO_ENABLE
#define ZERO_REPORT_SIZE (NKRO_EPSIZE > 8 ? NKRO_EPSIZE : 8)
#else
#define ZERO_REPORT_SIZE 8
#endif

static struct host_driver* active_driver = NULL;
static uint8_t active_dirty_mask = 0;
static uint8_t zero_report[ZERO_REPORT_SIZE];

NRF_SECTION_SET_DEF(host_driver, struct host_driver*, 3);

/**
 * @brief 获取当前正在工作的host driver
 * 
 * @return struct host_driver* 
 */
static struct host_driver* get_working_driver()
{
    nrf_section_iter_t iter;
    for (nrf_section_iter_init(&iter, &host_driver);
         nrf_section_iter_get(&iter) != NULL;
         nrf_section_iter_next(&iter)) {
        struct host_driver* p_item = *(struct host_driver**)nrf_section_iter_get(&iter);
        if (p_item->driver_working())
            return p_item;
    }
    return 0;
}

uint8_t keyboard_idle = 0; // 没有用到的变量
uint8_t keyboard_protocol = 0;

static uint8_t packet_dirty_bit(uint8_t index)
{
    switch (index) {
    case PACKET_KEYBOARD:
        return DIRTY_KEYBOARD;
    case PACKET_NKRO:
        return DIRTY_NKRO;
    case PACKET_MOUSE:
        return DIRTY_MOUSE;
    case PACKET_SYSTEM:
        return DIRTY_SYSTEM;
    case PACKET_CONSUMER:
        return DIRTY_CONSUMER;
    default:
        return 0;
    }
}

static bool is_all_zero(const uint8_t* data, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        if (data[i] != 0)
            return false;
    }
    return true;
}

static void clear_local_key_state(void)
{
    clear_mods();
    clear_weak_mods();
#ifndef NO_ACTION_ONESHOT
    clear_oneshot_mods();
#endif
    clear_keys();
    keyboard_report->mods = 0;
#ifdef MOUSEKEY_ENABLE
    mousekey_clear();
#endif
}

static void release_driver_keys(struct host_driver* drv)
{
    if (drv != NULL && active_dirty_mask != 0 && drv->driver_working()) {
        if (active_dirty_mask & DIRTY_KEYBOARD)
            drv->send_packet(PACKET_KEYBOARD, 8, zero_report);
#ifdef NKRO_ENABLE
        if (active_dirty_mask & DIRTY_NKRO)
            drv->send_packet(PACKET_NKRO, NKRO_EPSIZE, zero_report);
#endif
#ifdef MOUSEKEY_ENABLE
        if (active_dirty_mask & DIRTY_MOUSE)
            drv->send_packet(PACKET_MOUSE, sizeof(report_mouse_t), zero_report);
#endif
#ifdef EXTRAKEY_ENABLE
        if (active_dirty_mask & DIRTY_SYSTEM)
            drv->send_packet(PACKET_SYSTEM, 2, zero_report);
        if (active_dirty_mask & DIRTY_CONSUMER)
            drv->send_packet(PACKET_CONSUMER, 2, zero_report);
#endif
    }
    active_dirty_mask = 0;
}

static void host_driver_sync(void)
{
    struct host_driver* current = get_working_driver();
    if (current != active_driver) {
        if (active_driver != NULL) {
            release_driver_keys(active_driver);
            clear_local_key_state();
        }
        active_driver = current;
    }
}

void host_driver_clear_all(void)
{
    host_driver_sync();
    if (active_driver != NULL)
        release_driver_keys(active_driver);
    clear_local_key_state();
}

uint8_t keyboard_leds()
{
    struct host_driver* driver = get_working_driver();
    if (driver != NULL)
        return driver->keyboard_leds();
    else
        return 0;
}

/**
 * @brief 发送按键包
 * 
 * @param index 类型Index。0: generic, 1: mouse, 2: system, 3: consumer, 0x80: nkro
 * @param len 长度
 * @param keys 按键
 */
void send_packet(uint8_t index, uint8_t len, uint8_t* keys)
{
    host_driver_sync();
    if (active_driver != NULL) {
        uint8_t bit = packet_dirty_bit(index);
        if (bit != 0) {
            if (is_all_zero(keys, len))
                active_dirty_mask &= ~bit;
            else
                active_dirty_mask |= bit;
        }
        active_driver->send_packet(index, len, keys);
    }
}

void send_keyboard(report_keyboard_t* report)
{
#if defined(NKRO_ENABLE)
    if (keyboard_protocol && keyboard_nkro) {
        send_packet(0x80, NKRO_EPSIZE, report->raw);
    } else
#endif
    {
        send_packet(0, 8, report->raw);
    }
}

void send_mouse(report_mouse_t* report)
{
    send_packet(REPORT_ID_MOUSE, sizeof(report_mouse_t), (uint8_t*)report);
}

void send_system(uint16_t data)
{
    send_packet(REPORT_ID_SYSTEM, 2, (uint8_t*)&data);
}

void send_consumer(uint16_t data)
{
    send_packet(REPORT_ID_CONSUMER, 2, (uint8_t*)&data);
}

host_driver_t driver = {
    keyboard_leds,
    send_keyboard,
    send_mouse,
    send_system,
    send_consumer
};

/**
 * 待发送按键是否为空
 */
bool keys_queue_empty()
{
    struct host_driver* driver = get_working_driver();
    if (driver != NULL)
        return driver->queue_empty();
    return true;
}

static void host_driver_event_handler(uint8_t event, void* arg)
{
    (void)arg;
    switch (event) {
    case USER_EVT_USB:
    case USER_EVT_BLE_STATE_CHANGE:
    case USER_EVT_BLE_DEVICE_SWITCH:
        host_driver_sync();
        break;
    default:
        break;
    }
}

EVENT_HANDLER(host_driver_event_handler);
