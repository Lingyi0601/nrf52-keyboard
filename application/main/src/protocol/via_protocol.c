/*
 * Copyright (C) 2019 Jim Jiang <jim@lotlab.org>
 * VIA Protocol v12 Adaptation (C) 2026
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "via_protocol.h"

#include "action.h"
#include "action_code.h"
#include "actionmap.h"
#include "app_timer.h"
#include "app_util_platform.h"
#include "config.h"
#include "data_storage.h"
#include "events.h"
#include "keyboard_config.h"
#include "keyboard_evt.h"
#include "keyboard_fn.h"
#include "keycode.h"
#ifndef ACTIONMAP_ENABLE
#include "keymap.h"
#endif
#include "matrix.h"
#ifdef MOUSEKEY_ENABLE
#include "mousekey.h"
#endif
#include "report.h"
#include "timer.h"

#ifdef HAS_USB
#include "usb_comm.h"
#endif

#ifdef RGB_MATRIX_ENABLE
#include "rgb_matrix.h"
#elif defined(RGBLIGHT_ENABLE)
#include "rgblight.h"
#endif

#ifndef VERSION
#define VERSION 00000000
#endif
#define APP_VERSION CONCAT_2(0x, VERSION)

// VIA Protocol v12 命令 ID
enum via_command_id {
    VIA_ID_GET_PROTOCOL_VERSION = 0x01,
    VIA_ID_GET_KEYBOARD_VALUE = 0x02,
    VIA_ID_SET_KEYBOARD_VALUE = 0x03,
    VIA_ID_DYNAMIC_KEYMAP_GET_KEYCODE = 0x04,
    VIA_ID_DYNAMIC_KEYMAP_SET_KEYCODE = 0x05,
    VIA_ID_DYNAMIC_KEYMAP_RESET = 0x06,
    VIA_ID_CUSTOM_SET_VALUE = 0x07,
    VIA_ID_CUSTOM_GET_VALUE = 0x08,
    VIA_ID_CUSTOM_SAVE = 0x09,
    VIA_ID_EEPROM_RESET = 0x0A,
    VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_COUNT = 0x0C,
    VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_BUFFER_SIZE = 0x0D,
    VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_BUFFER = 0x0E,
    VIA_ID_DYNAMIC_KEYMAP_MACRO_SET_BUFFER = 0x0F,
    VIA_ID_DYNAMIC_KEYMAP_MACRO_RESET = 0x10,
    VIA_ID_DYNAMIC_KEYMAP_GET_LAYER_COUNT = 0x11,
    VIA_ID_DYNAMIC_KEYMAP_GET_BUFFER = 0x12,
    VIA_ID_DYNAMIC_KEYMAP_SET_BUFFER = 0x13,
    VIA_ID_UNHANDLED = 0xFF,
};

enum via_keyboard_value_id {
    VIA_VAL_UPTIME = 0x01,
    VIA_VAL_LAYOUT_OPTIONS = 0x02,
    VIA_VAL_SWITCH_MATRIX_STATE = 0x03,
    VIA_VAL_FIRMWARE_VERSION = 0x04,
    VIA_VAL_DEVICE_INDICATION = 0x05,
};

enum via_channel_id {
    VIA_CHANNEL_CUSTOM = 0,
    VIA_CHANNEL_BACKLIGHT = 1,
    VIA_CHANNEL_RGBLIGHT = 2,
    VIA_CHANNEL_RGB_MATRIX = 3,
    VIA_CHANNEL_AUDIO = 4,
};

enum via_rgb_value_id {
    VIA_RGB_VALUE_BRIGHTNESS = 1,
    VIA_RGB_VALUE_EFFECT = 2,
    VIA_RGB_VALUE_EFFECT_SPEED = 3,
    VIA_RGB_VALUE_COLOR = 4,
};

// QMK VIA v12 扩展键值常量
#define QK_MODS_BASE 0x0100
#define QK_MODS_END 0x1FFF
#define QK_MOD_TAP_BASE 0x2000
#define QK_MOD_TAP_END 0x3FFF
#define QK_LAYER_TAP_BASE 0x4000
#define QK_LAYER_TAP_END 0x4FFF
#define QK_LAYER_MOD_BASE 0x5000
#define QK_LAYER_MOD_END 0x51FF
#define QK_TO_BASE 0x5200
#define QK_TO_END 0x521F
#define QK_MOMENTARY_BASE 0x5220
#define QK_MOMENTARY_END 0x523F
#define QK_DEF_LAYER_BASE 0x5240
#define QK_DEF_LAYER_END 0x525F
#define QK_TOGGLE_LAYER_BASE 0x5260
#define QK_TOGGLE_LAYER_END 0x527F
#define QK_ONE_SHOT_MOD_BASE 0x52A0
#define QK_ONE_SHOT_MOD_END 0x52BF
#define QK_LAYER_TAP_TOGGLE_BASE 0x52C0
#define QK_LAYER_TAP_TOGGLE_END 0x52DF
#define QK_MAGIC_TOGGLE_NKRO 0x7013
#define QK_MACRO_BASE 0x7700
#define QK_MACRO_END 0x777F
#define QK_UNDERGLOW_TOG 0x7820
#define QK_UNDERGLOW_SPD 0x782A
#define QK_BOOTLOADER 0x7C00
#define QK_KB_BASE 0x7E00
#define QK_KB_COUNT 10

// 自定义键码功能函数 ID（与 keyboard/sn80/user_fn.h 保持一致，避免强耦合头文件）
#define SN80_USER_CONTROL_ID 0x12
#define SN80_USER_SYSTEMOFF 0
#define SN80_USER_TOGGLE_IND 1

// RX 环形缓冲（单生产者 ISR -> 单消费者主循环）
#define VIA_RX_QUEUE_DEPTH 8
static uint8_t s_rx_queue[VIA_RX_QUEUE_DEPTH][VIA_RAW_EPSIZE];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

// 延迟落盘状态（500ms 防抖）
#define VIA_SAVE_DEBOUNCE_MS 500
static uint8_t s_dirty_mask = 0;
static uint32_t s_dirty_deadline = 0;

// 布局选项与元信息持久化（使用独立 FDS 记录 0x0498，不占用并破坏原有 config 块）
// bytes 0..3: layout_options (uint32 BE)
// byte 4 bit0: VIA_META_FLAG_MACRO_FORMAT (0=旧版 TMK 宏格式, 1=VIA SendString 宏格式)
#define VIA_META_FLAG_OFFSET 4
#define VIA_META_FLAG_MACRO_FORMAT 0x01U

static uint32_t via_layout_options_get(void)
{
    uint8_t buf[4] = { 0 };
    if (storage_read_data(STORAGE_VIA_LAYOUT, 0, 4, buf) == 4) {
        return ((uint32_t)buf[0] << 24)
            | ((uint32_t)buf[1] << 16)
            | ((uint32_t)buf[2] << 8)
            | (uint32_t)buf[3];
    }
    return 0;
}

static void via_layout_options_set(uint32_t val)
{
    uint8_t buf[4] = {
        (uint8_t)(val >> 24),
        (uint8_t)(val >> 16),
        (uint8_t)(val >> 8),
        (uint8_t)(val & 0xFF),
    };
    storage_write_data(STORAGE_VIA_LAYOUT, 0, 4, buf);
}

#ifdef MACRO_STORAGE
static bool via_macro_is_via_format(void)
{
    uint8_t flags = 0;
    if (storage_read_data(STORAGE_VIA_LAYOUT, VIA_META_FLAG_OFFSET, 1, &flags) == 1) {
        return (flags & VIA_META_FLAG_MACRO_FORMAT) != 0;
    }
    return false;
}
#endif

static void via_macro_set_via_format(void)
{
    uint8_t flags = 0;
    storage_read_data(STORAGE_VIA_LAYOUT, VIA_META_FLAG_OFFSET, 1, &flags);
    flags |= VIA_META_FLAG_MACRO_FORMAT;
    storage_write_data(STORAGE_VIA_LAYOUT, VIA_META_FLAG_OFFSET, 1, &flags);
}

static void via_mark_dirty(uint8_t mask)
{
    s_dirty_mask |= mask;
    s_dirty_deadline = timer_read32() + VIA_SAVE_DEBOUNCE_MS;
}

static void via_flush_dirty_if_due(bool force)
{
    uint8_t async_failed = storage_take_failed_mask();
    if (async_failed != 0) {
        bool was_clean = (s_dirty_mask == 0);
        s_dirty_mask |= async_failed;
        if (was_clean) {
            s_dirty_deadline = timer_read32() + VIA_SAVE_DEBOUNCE_MS;
        }
    }
    if (s_dirty_mask == 0) {
        return;
    }
    if (force || timer_expired32(timer_read32(), s_dirty_deadline)) {
        uint8_t failed = storage_write_mask(s_dirty_mask);
        s_dirty_mask = failed;
        if (failed != 0) {
            s_dirty_deadline = timer_read32() + VIA_SAVE_DEBOUNCE_MS;
        }
    }
}

// ---------------------------------------------------------------------------
// QMK VIA v12 (16-bit) <-> TMK action_t / keycode 双向转换
// ---------------------------------------------------------------------------

// 下标 = TMK keycode - 0xA8 (覆盖 0xA8..0xBE 媒体与浏览器按键)
static const uint16_t s_tmk_to_via_media[23] = {
    0x00A8, // 0xA8 KC_AUDIO_MUTE
    0x00A9, // 0xA9 KC_AUDIO_VOL_UP
    0x00AA, // 0xAA KC_AUDIO_VOL_DOWN
    0x00AB, // 0xAB KC_MEDIA_NEXT_TRACK
    0x00AC, // 0xAC KC_MEDIA_PREV_TRACK
    0x00BB, // 0xAD KC_MEDIA_FAST_FORWARD
    0x00BC, // 0xAE KC_MEDIA_REWIND
    0x00AD, // 0xAF KC_MEDIA_STOP
    0x00AE, // 0xB0 KC_MEDIA_PLAY_PAUSE
    0x00B0, // 0xB1 KC_MEDIA_EJECT
    0x00AF, // 0xB2 KC_MEDIA_SELECT
    0x00B1, // 0xB3 KC_MAIL
    0x00B2, // 0xB4 KC_CALCULATOR
    0x00B3, // 0xB5 KC_MY_COMPUTER
    0x00B4, // 0xB6 KC_WWW_SEARCH
    0x00B5, // 0xB7 KC_WWW_HOME
    0x00B6, // 0xB8 KC_WWW_BACK
    0x00B7, // 0xB9 KC_WWW_FORWARD
    0x00B8, // 0xBA KC_WWW_STOP
    0x00B9, // 0xBB KC_WWW_REFRESH
    0x00BA, // 0xBC KC_WWW_FAVORITES
    0x00BD, // 0xBD KC_BRIGHTNESS_INC
    0x00BE, // 0xBE KC_BRIGHTNESS_DEC
};

// 下标 = TMK mousekey - 0xF0 (0xF0..0xFF)
static const uint16_t s_tmk_to_via_mouse[16] = {
    0x00CD, // 0xF0 KC_MS_UP
    0x00CE, // 0xF1 KC_MS_DOWN
    0x00CF, // 0xF2 KC_MS_LEFT
    0x00D0, // 0xF3 KC_MS_RIGHT
    0x00D1, // 0xF4 KC_MS_BTN1
    0x00D2, // 0xF5 KC_MS_BTN2
    0x00D3, // 0xF6 KC_MS_BTN3
    0x00D4, // 0xF7 KC_MS_BTN4
    0x00D5, // 0xF8 KC_MS_BTN5
    0x00D9, // 0xF9 KC_MS_WH_UP
    0x00DA, // 0xFA KC_MS_WH_DOWN
    0x00DB, // 0xFB KC_MS_WH_LEFT
    0x00DC, // 0xFC KC_MS_WH_RIGHT
    0x00DD, // 0xFD KC_MS_ACCEL0
    0x00DE, // 0xFE KC_MS_ACCEL1
    0x00DF, // 0xFF KC_MS_ACCEL2
};

// 自定义键码 (QK_KB_0 .. QK_KB_9) 与 TMK ACTION_FUNCTION_OPT 对应表
struct via_custom_fn_entry {
    uint8_t id;
    uint8_t opt;
};

static const struct via_custom_fn_entry s_custom_fn_table[QK_KB_COUNT] = {
    { SWITCH_DEVICE, SWITCH_DEVICE_BLE_0 },             // QK_KB_0: BLE 1
    { SWITCH_DEVICE, SWITCH_DEVICE_BLE_1 },             // QK_KB_1: BLE 2
    { SWITCH_DEVICE, SWITCH_DEVICE_BLE_2 },             // QK_KB_2: BLE 3
    { SWITCH_DEVICE, SWITCH_DEVICE_BLE_READV },         // QK_KB_3: BLE Adv
    { SWITCH_DEVICE, SWITCH_DEVICE_BLE_REBOND },        // QK_KB_4: BLE Bond
    { SWITCH_DEVICE, SWITCH_DEVICE_USB },               // QK_KB_5: USB/BLE
    { KEYBOARD_CONTROL, CONTROL_SLEEP },                // QK_KB_6: Sleep
    { KEYBOARD_CONTROL, CONTROL_BATTERY_PERCENTAGE },   // QK_KB_7: Batt %
    { SN80_USER_CONTROL_ID, SN80_USER_SYSTEMOFF },      // QK_KB_8: Power Off
    { SN80_USER_CONTROL_ID, SN80_USER_TOGGLE_IND },     // QK_KB_9: Indicator Toggle
};

static uint8_t tmk_basic_to_via_low(uint8_t tmk_kc)
{
    if (tmk_kc >= 0xA8 && tmk_kc <= 0xBE) {
        return (uint8_t)(s_tmk_to_via_media[tmk_kc - 0xA8] & 0xFF);
    }
    if (tmk_kc >= 0xF0) {
        return (uint8_t)(s_tmk_to_via_mouse[tmk_kc - 0xF0] & 0xFF);
    }
    if (tmk_kc >= 0xC0 && tmk_kc <= 0xDF) {
        return 0x00;
    }
    return tmk_kc;
}

static bool via_basic_to_tmk(uint8_t via_kc, uint8_t* out_kc)
{
    if (via_kc == 0x00 || via_kc == 0x01 || (via_kc >= 0x04 && via_kc <= 0xA7)
        || (via_kc >= 0xE0 && via_kc <= 0xE7)) {
        *out_kc = via_kc;
        return true;
    }
    if (via_kc >= 0xA8 && via_kc <= 0xBE) {
        for (uint8_t i = 0; i < (uint8_t)(sizeof(s_tmk_to_via_media) / sizeof(s_tmk_to_via_media[0])); i++) {
            if ((uint8_t)(s_tmk_to_via_media[i] & 0xFF) == via_kc) {
                *out_kc = (uint8_t)(0xA8 + i);
                return true;
            }
        }
        return false;
    }
    if (via_kc >= 0xCD && via_kc <= 0xDF) {
        for (uint8_t i = 0; i < (uint8_t)(sizeof(s_tmk_to_via_mouse) / sizeof(s_tmk_to_via_mouse[0])); i++) {
            if ((uint8_t)(s_tmk_to_via_mouse[i] & 0xFF) == via_kc) {
                *out_kc = (uint8_t)(0xF0 + i);
                return true;
            }
        }
        return false;
    }
    return false;
}

static int8_t bit_to_layer_in_part(uint8_t part, uint8_t bits)
{
    for (uint8_t i = 0; i < 4; i++) {
        if (bits == (uint8_t)(1U << i)) {
            return (int8_t)(part * 4 + i);
        }
    }
    return -1;
}

static uint16_t tmk_action_to_via(action_t act)
{
    if (act.code == 0x0000) {
        return 0x0000;
    }
    if (act.code == 0x0001) {
        return 0x0001;
    }

    switch (act.kind.id) {
    case ACT_LMODS:
    case ACT_RMODS: {
        uint16_t mods5 = (act.code >> 8) & 0x1F;
        uint8_t basic = tmk_basic_to_via_low(act.key.code);
        return (mods5 << 8) | basic;
    }
    case ACT_LMODS_TAP:
    case ACT_RMODS_TAP: {
        uint16_t mods5 = (act.code >> 8) & 0x1F;
        if (act.key.code == MODS_ONESHOT) {
            return (uint16_t)(QK_ONE_SHOT_MOD_BASE | mods5);
        }
        if (act.key.code == MODS_TAP_TOGGLE) {
            return 0x0000;
        }
        return (uint16_t)(QK_MOD_TAP_BASE | (mods5 << 8) | tmk_basic_to_via_low(act.key.code));
    }
    case ACT_LAYER: {
        int8_t layer = bit_to_layer_in_part(act.layer_bitop.part, act.layer_bitop.bits);
        if (layer < 0 || layer >= 32) {
            return 0x0000;
        }
        if (act.layer_bitop.op == OP_BIT_SET && act.layer_bitop.on == 0) {
            return (uint16_t)(QK_DEF_LAYER_BASE | (uint16_t)layer);
        }
        if (act.layer_bitop.op == OP_BIT_SET && act.layer_bitop.on == ON_PRESS) {
            return (uint16_t)(QK_TO_BASE | (uint16_t)layer);
        }
        if (act.layer_bitop.op == OP_BIT_XOR && act.layer_bitop.on != 0) {
            return (uint16_t)(QK_TOGGLE_LAYER_BASE | (uint16_t)layer);
        }
        return 0x0000;
    }
    case ACT_LAYER_TAP: {
        uint8_t layer = act.layer_tap.val & 0x0F;
        uint8_t code = act.layer_tap.code;
        if (code == OP_ON_OFF) {
            return (uint16_t)(QK_MOMENTARY_BASE | layer);
        }
        if (code == OP_TAP_TOGGLE) {
            return (uint16_t)(QK_LAYER_TAP_TOGGLE_BASE | layer);
        }
        if ((code & 0xE0) == 0xC0) {
            return (uint16_t)(QK_LAYER_MOD_BASE | ((uint16_t)layer << 5) | (code & 0x1F));
        }
        return (uint16_t)(QK_LAYER_TAP_BASE | ((uint16_t)layer << 8) | tmk_basic_to_via_low(code));
    }
    case ACT_MACRO: {
        uint8_t id = (uint8_t)(act.code & 0xFF);
        if (id < VIA_MACRO_COUNT) {
            return (uint16_t)(QK_MACRO_BASE + id);
        }
        return 0x0000;
    }
    case ACT_FUNCTION: {
        uint8_t id = act.func.id;
        uint8_t opt = act.func.opt;
        if ((id == RGBMATRIX_CONTROL || id == RGBLIGHT_CONTROL) && opt <= RGBLIGHT_SPEED_DECREASE) {
            return (uint16_t)(QK_UNDERGLOW_TOG + opt);
        }
        if (id == KEYBOARD_CONTROL && opt == CONTROL_NKRO) {
            return QK_MAGIC_TOGGLE_NKRO;
        }
        if (id == KEYBOARD_CONTROL && opt == CONTROL_BOOTLOADER) {
            return QK_BOOTLOADER;
        }
        for (uint8_t i = 0; i < QK_KB_COUNT; i++) {
            if (s_custom_fn_table[i].id == id && s_custom_fn_table[i].opt == opt) {
                return (uint16_t)(QK_KB_BASE + i);
            }
        }
        return 0x0000;
    }
    case ACT_COMMAND:
        if (act.command.id == COMMAND_BOOTLOADER) {
            return QK_BOOTLOADER;
        }
        return 0x0000;
    case ACT_MOUSEKEY:
        if (act.key.code >= KC_MS_UP && act.key.code <= KC_MS_ACCEL2) {
            return s_tmk_to_via_mouse[act.key.code - KC_MS_UP];
        }
        return 0x0000;
    case ACT_USAGE:
        if (act.usage.page == PAGE_SYSTEM) {
            for (uint8_t kc = KC_SYSTEM_POWER; kc <= KC_SYSTEM_WAKE; kc++) {
                if (KEYCODE2SYSTEM(kc) == act.usage.code) {
                    return kc;
                }
            }
        } else if (act.usage.page == PAGE_CONSUMER) {
            for (uint8_t kc = KC_AUDIO_MUTE; kc <= KC_BRIGHTNESS_DEC; kc++) {
                if (KEYCODE2CONSUMER(kc) == act.usage.code) {
                    return s_tmk_to_via_media[kc - KC_AUDIO_MUTE];
                }
            }
        }
        return 0x0000;
    default:
        return 0x0000;
    }
}

static bool via_keycode_to_tmk(uint16_t via_kc, action_t* out_act)
{
    if (via_kc == 0x0000) {
        action_t act = ACTION_NO;
        *out_act = act;
        return true;
    }
    if (via_kc == 0x0001) {
        action_t trns = ACTION_TRANSPARENT;
        *out_act = trns;
        return true;
    }
    if (via_kc <= 0x00FF) {
        if (via_kc >= 0x00A5 && via_kc <= 0x00BE) {
#ifndef EXTRAKEY_ENABLE
            return false;
#endif
        }
        if (via_kc >= 0x00CD && via_kc <= 0x00DF) {
#ifdef MOUSEKEY_ENABLE
            uint8_t basic = KC_NO;
            if (!via_basic_to_tmk((uint8_t)via_kc, &basic)) {
                return false;
            }
            action_t mouse_act = ACTION_MOUSEKEY(basic);
            *out_act = mouse_act;
            return true;
#else
            return false;
#endif
        }
        uint8_t basic = KC_NO;
        if (!via_basic_to_tmk((uint8_t)via_kc, &basic)) {
            return false;
        }
        action_t key_act = ACTION_KEY(basic);
        *out_act = key_act;
        return true;
    }
    if (via_kc <= QK_MODS_END) {
        uint16_t mods5 = (via_kc >> 8) & 0x1F;
        uint8_t basic_raw = (uint8_t)(via_kc & 0xFF);
        if (mods5 == 0 || (basic_raw != 0x00 && (basic_raw < 0x04 || basic_raw > 0xA4))) {
            return false;
        }
        action_t mods_act = ACTION_MODS_KEY(mods5 << 8, basic_raw);
        *out_act = mods_act;
        return true;
    }
    if (via_kc >= QK_MOD_TAP_BASE && via_kc <= QK_MOD_TAP_END) {
        uint16_t mods5 = (via_kc >> 8) & 0x1F;
        uint8_t basic_raw = (uint8_t)(via_kc & 0xFF);
        if (mods5 == 0 || basic_raw < 0x04 || basic_raw > 0xA4) {
            return false;
        }
        action_t mt_act = ACTION_MODS_TAP_KEY(mods5 << 8, basic_raw);
        *out_act = mt_act;
        return true;
    }
    if (via_kc >= QK_LAYER_TAP_BASE && via_kc <= QK_LAYER_TAP_END) {
        uint8_t layer = (via_kc >> 8) & 0x0F;
        uint8_t basic_raw = (uint8_t)(via_kc & 0xFF);
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT
            || !((basic_raw >= 0x04 && basic_raw <= 0xA4) || (basic_raw >= 0xE0 && basic_raw <= 0xE7))) {
            return false;
        }
        action_t lt_act = ACTION_LAYER_TAP_KEY(layer, basic_raw);
        *out_act = lt_act;
        return true;
    }
    if (via_kc >= QK_LAYER_MOD_BASE && via_kc <= QK_LAYER_MOD_END) {
        uint8_t layer = (via_kc >> 5) & 0x0F;
        uint8_t mods5 = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT || mods5 == 0) {
            return false;
        }
        action_t lm_act = ACTION_LAYER_MODS(layer, (uint16_t)mods5 << 8);
        *out_act = lm_act;
        return true;
    }
    if (via_kc >= QK_TO_BASE && via_kc <= QK_TO_END) {
        uint8_t layer = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT) {
            return false;
        }
        action_t to_act = ACTION_LAYER_SET(layer, ON_PRESS);
        *out_act = to_act;
        return true;
    }
    if (via_kc >= QK_MOMENTARY_BASE && via_kc <= QK_MOMENTARY_END) {
        uint8_t layer = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT) {
            return false;
        }
        action_t mo_act = ACTION_LAYER_MOMENTARY(layer);
        *out_act = mo_act;
        return true;
    }
    if (via_kc >= QK_DEF_LAYER_BASE && via_kc <= QK_DEF_LAYER_END) {
        uint8_t layer = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT) {
            return false;
        }
        action_t df_act = ACTION_DEFAULT_LAYER_SET(layer);
        *out_act = df_act;
        return true;
    }
    if (via_kc >= QK_TOGGLE_LAYER_BASE && via_kc <= QK_TOGGLE_LAYER_END) {
        uint8_t layer = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT) {
            return false;
        }
        action_t tg_act = ACTION_LAYER_TOGGLE(layer);
        *out_act = tg_act;
        return true;
    }
    if (via_kc >= QK_ONE_SHOT_MOD_BASE && via_kc <= QK_ONE_SHOT_MOD_END) {
        uint16_t mods5 = via_kc & 0x1F;
        if (mods5 == 0) {
            return false;
        }
        action_t osm_act = ACTION_MODS_ONESHOT(mods5 << 8);
        *out_act = osm_act;
        return true;
    }
    if (via_kc >= QK_LAYER_TAP_TOGGLE_BASE && via_kc <= QK_LAYER_TAP_TOGGLE_END) {
        uint8_t layer = via_kc & 0x1F;
        if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT) {
            return false;
        }
        action_t tt_act = ACTION_LAYER_TAP_TOGGLE(layer);
        *out_act = tt_act;
        return true;
    }
    if (via_kc == QK_MAGIC_TOGGLE_NKRO) {
        action_t nk_act = ACTION_FUNCTION_OPT(KEYBOARD_CONTROL, CONTROL_NKRO);
        *out_act = nk_act;
        return true;
    }
    if (via_kc >= QK_MACRO_BASE && via_kc <= QK_MACRO_END) {
        uint8_t id = (uint8_t)(via_kc - QK_MACRO_BASE);
        if (id >= VIA_MACRO_COUNT) {
            return false;
        }
        action_t macro_act = ACTION_MACRO(id);
        *out_act = macro_act;
        return true;
    }
    if (via_kc >= QK_UNDERGLOW_TOG && via_kc <= QK_UNDERGLOW_SPD) {
        uint8_t opt = (uint8_t)(via_kc - QK_UNDERGLOW_TOG);
#ifdef RGB_MATRIX_ENABLE
        action_t rgb_act = ACTION_FUNCTION_OPT(RGBMATRIX_CONTROL, opt);
#else
        action_t rgb_act = ACTION_FUNCTION_OPT(RGBLIGHT_CONTROL, opt);
#endif
        *out_act = rgb_act;
        return true;
    }
    if (via_kc == QK_BOOTLOADER) {
        action_t boot_act = ACTION_FUNCTION_OPT(KEYBOARD_CONTROL, CONTROL_BOOTLOADER);
        *out_act = boot_act;
        return true;
    }
    if (via_kc >= QK_KB_BASE && via_kc < QK_KB_BASE + QK_KB_COUNT) {
        uint8_t idx = (uint8_t)(via_kc - QK_KB_BASE);
        action_t kb_act = ACTION_FUNCTION_OPT(s_custom_fn_table[idx].id, s_custom_fn_table[idx].opt);
        *out_act = kb_act;
        return true;
    }

    return false;
}

// ---------------------------------------------------------------------------
// 动态 Keymap 读写辅助（统一以 16-bit Big-Endian QMK VIA 码字对外暴露）
// ---------------------------------------------------------------------------

static uint16_t via_dynamic_keymap_get_keycode(uint8_t layer, uint8_t row, uint8_t col)
{
    if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT || layer >= MAX_LAYER
        || row >= MATRIX_ROWS || col >= MATRIX_COLS) {
        return 0x0000;
    }

    storage_keymap_ensure_loaded();
    keypos_t pos = { .col = col, .row = row };
#ifdef ACTIONMAP_ENABLE
    return tmk_action_to_via(action_for_key(layer, pos));
#else
    uint8_t kc = keymap_key_to_keycode(layer, pos);
    return tmk_action_to_via((action_t)ACTION_KEY(kc));
#endif
}

static bool via_dynamic_keymap_set_keycode(uint8_t layer, uint8_t row, uint8_t col, uint16_t via_kc)
{
    if (layer >= DYNAMIC_KEYMAP_LAYER_COUNT || layer >= MAX_LAYER
        || row >= MATRIX_ROWS || col >= MATRIX_COLS) {
        return false;
    }

    action_t act = ACTION_NO;
    if (!via_keycode_to_tmk(via_kc, &act)) {
        return false;
    }

#ifndef ACTIONMAP_ENABLE
    uint8_t raw = KC_NO;
    if (act.code == 0x0000) {
        raw = KC_NO;
    } else if (act.code == 0x0001) {
        raw = KC_TRNS;
    } else if ((act.kind.id == ACT_LMODS && act.key.mods == 0) || act.kind.id == ACT_MOUSEKEY) {
        raw = act.key.code;
    } else {
        return false;
    }
#endif

    storage_keymap_ensure_loaded();
    uint16_t offset = (uint16_t)layer * KEYMAP_LAYER_SIZE
        + (uint16_t)row * KEYMAP_ROW_SIZE
        + (uint16_t)col * SINGLE_KEY_SIZE;

#ifdef ACTIONMAP_ENABLE
    uint8_t raw[2] = { (uint8_t)(act.code & 0xFF), (uint8_t)(act.code >> 8) };
    return storage_write_data(STORAGE_KEYMAP, offset, 2, raw) == 2;
#else
    return storage_write_data(STORAGE_KEYMAP, offset, 1, &raw) == 1;
#endif
}

static uint16_t via_virtual_keymap_byte_size(void)
{
    return (uint16_t)DYNAMIC_KEYMAP_LAYER_COUNT * MATRIX_ROWS * MATRIX_COLS * 2U;
}

static void via_dynamic_keymap_get_buffer(uint16_t offset, uint16_t size, uint8_t* out)
{
    uint16_t total = via_virtual_keymap_byte_size();
    uint16_t stride_layer = (uint16_t)MATRIX_ROWS * MATRIX_COLS;
    if (offset >= total) {
        return;
    }

    for (uint16_t i = 0; i < size && i < (uint16_t)(total - offset); i++) {
        uint16_t pos = (uint16_t)(offset + i);
        uint16_t key_idx = pos >> 1;
        uint8_t layer = (uint8_t)(key_idx / stride_layer);
        uint16_t rem = key_idx % stride_layer;
        uint8_t row = (uint8_t)(rem / MATRIX_COLS);
        uint8_t col = (uint8_t)(rem % MATRIX_COLS);
        uint16_t kc = via_dynamic_keymap_get_keycode(layer, row, col);
        out[i] = (pos & 1U) ? (uint8_t)(kc & 0xFF) : (uint8_t)(kc >> 8);
    }
}

static bool via_dynamic_keymap_set_buffer(uint16_t offset, uint16_t size, const uint8_t* in)
{
    uint16_t total = via_virtual_keymap_byte_size();
    uint16_t stride_layer = (uint16_t)MATRIX_ROWS * MATRIX_COLS;
    bool any_written = false;
    if (offset >= total) {
        return false;
    }

    uint16_t max_bytes = (uint16_t)(total - offset);
    if (size > max_bytes) {
        size = max_bytes;
    }

    uint16_t i = 0;
    while (i < size) {
        uint16_t pos = (uint16_t)(offset + i);
        uint16_t key_idx = pos >> 1;
        uint8_t layer = (uint8_t)(key_idx / stride_layer);
        uint16_t rem = key_idx % stride_layer;
        uint8_t row = (uint8_t)(rem / MATRIX_COLS);
        uint8_t col = (uint8_t)(rem % MATRIX_COLS);

        if ((pos & 1U) == 0 && (i + 1U) < size) {
            uint16_t kc = ((uint16_t)in[i] << 8) | in[i + 1U];
            any_written |= via_dynamic_keymap_set_keycode(layer, row, col, kc);
            i += 2;
        } else {
            uint16_t cur = via_dynamic_keymap_get_keycode(layer, row, col);
            if (pos & 1U) {
                cur = (cur & 0xFF00U) | in[i];
            } else {
                cur = (cur & 0x00FFU) | ((uint16_t)in[i] << 8);
            }
            any_written |= via_dynamic_keymap_set_keycode(layer, row, col, cur);
            i += 1;
        }
    }

    return any_written;
}

// ---------------------------------------------------------------------------
// 异步非阻塞 QMK SendString / VIA Macro 引擎 (0x01 前缀 + ASCII)
// ---------------------------------------------------------------------------

#ifdef MACRO_STORAGE

#define VIA_MACRO_TICK_MS 10

static const uint8_t s_ascii_to_kc[95] = {
    KC_SPACE, KC_1, KC_QUOTE, KC_3, KC_4, KC_5, KC_7, KC_QUOTE,
    KC_9, KC_0, KC_8, KC_EQUAL, KC_COMMA, KC_MINUS, KC_DOT, KC_SLASH,
    KC_0, KC_1, KC_2, KC_3, KC_4, KC_5, KC_6, KC_7,
    KC_8, KC_9, KC_SCOLON, KC_SCOLON, KC_COMMA, KC_EQUAL, KC_DOT, KC_SLASH,
    KC_2, KC_A, KC_B, KC_C, KC_D, KC_E, KC_F, KC_G,
    KC_H, KC_I, KC_J, KC_K, KC_L, KC_M, KC_N, KC_O,
    KC_P, KC_Q, KC_R, KC_S, KC_T, KC_U, KC_V, KC_W,
    KC_X, KC_Y, KC_Z, KC_LBRACKET, KC_BSLASH, KC_RBRACKET, KC_6, KC_MINUS,
    KC_GRAVE, KC_A, KC_B, KC_C, KC_D, KC_E, KC_F, KC_G,
    KC_H, KC_I, KC_J, KC_K, KC_L, KC_M, KC_N, KC_O,
    KC_P, KC_Q, KC_R, KC_S, KC_T, KC_U, KC_V, KC_W,
    KC_X, KC_Y, KC_Z, KC_LBRACKET, KC_BSLASH, KC_RBRACKET, KC_GRAVE,
};

static bool ascii_needs_shift(uint8_t c)
{
    if (c >= 'A' && c <= 'Z') {
        return true;
    }
    return strchr("!\"#$%&()*+:<>?@^_{|}~", (int)c) != NULL;
}

APP_TIMER_DEF(m_via_macro_timer);
static bool s_macro_timer_created = false;
static bool s_macro_timer_running = false;
static uint16_t s_macro_offset = 0;
static uint16_t s_macro_wait_ticks = 0;
static bool s_macro_active = false;
static bool s_macro_releasing_tap = false;
static uint8_t s_macro_tap_kc = KC_NO;
static bool s_macro_tap_shift = false;

#define VIA_MACRO_HELD_MAX 16
static uint8_t s_macro_held_keys[VIA_MACRO_HELD_MAX];
static uint8_t s_macro_held_count = 0;

static void via_macro_track_down(uint8_t tmk_kc)
{
    for (uint8_t i = 0; i < s_macro_held_count; i++) {
        if (s_macro_held_keys[i] == tmk_kc) {
            return;
        }
    }
    if (s_macro_held_count < VIA_MACRO_HELD_MAX) {
        s_macro_held_keys[s_macro_held_count++] = tmk_kc;
    }
}

static void via_macro_track_up(uint8_t tmk_kc)
{
    for (uint8_t i = 0; i < s_macro_held_count; i++) {
        if (s_macro_held_keys[i] == tmk_kc) {
            for (uint8_t j = i; (uint8_t)(j + 1U) < s_macro_held_count; j++) {
                s_macro_held_keys[j] = s_macro_held_keys[j + 1U];
            }
            s_macro_held_count--;
            return;
        }
    }
}

static void via_macro_key_down(uint8_t tmk_kc)
{
#ifdef MOUSEKEY_ENABLE
    if (IS_MOUSEKEY(tmk_kc)) {
        mousekey_on(tmk_kc);
        mousekey_send();
        return;
    }
#endif
    register_code(tmk_kc);
}

static void via_macro_key_up(uint8_t tmk_kc)
{
#ifdef MOUSEKEY_ENABLE
    if (IS_MOUSEKEY(tmk_kc)) {
        mousekey_off(tmk_kc);
        mousekey_send();
        return;
    }
#endif
    unregister_code(tmk_kc);
}

static void via_macro_stop(void)
{
    if (s_macro_releasing_tap && s_macro_tap_kc != KC_NO) {
        via_macro_key_up(s_macro_tap_kc);
        if (s_macro_tap_shift) {
            unregister_code(KC_LSHIFT);
        }
    }
    while (s_macro_held_count > 0) {
        via_macro_key_up(s_macro_held_keys[--s_macro_held_count]);
    }
    s_macro_releasing_tap = false;
    s_macro_tap_kc = KC_NO;
    s_macro_tap_shift = false;
    s_macro_active = false;
    if (s_macro_timer_running) {
        app_timer_stop(m_via_macro_timer);
        s_macro_timer_running = false;
    }
}

static void via_macro_timer_handler(void* p_context)
{
    (void)p_context;
    if (!s_macro_active) {
        via_macro_stop();
        return;
    }

    if (s_macro_releasing_tap) {
        via_macro_key_up(s_macro_tap_kc);
        if (s_macro_tap_shift) {
            unregister_code(KC_LSHIFT);
        }
        s_macro_releasing_tap = false;
        s_macro_tap_kc = KC_NO;
        s_macro_tap_shift = false;
        return;
    }

    if (s_macro_wait_ticks > 0) {
        s_macro_wait_ticks--;
        return;
    }

    if (s_macro_offset >= MAX_MACRO_SIZE) {
        via_macro_stop();
        return;
    }

    uint8_t ch = macro_block[s_macro_offset++];
    if (ch == 0) {
        via_macro_stop();
        return;
    }

    if (ch == 0x01) {
        // SS_QMK_PREFIX
        if (s_macro_offset >= MAX_MACRO_SIZE) {
            via_macro_stop();
            return;
        }
        uint8_t sub = macro_block[s_macro_offset++];
        if (sub == 0) {
            via_macro_stop();
            return;
        }
        if (sub == 0x01 || sub == 0x02 || sub == 0x03) {
            // 1: tap, 2: down, 3: up
            if (s_macro_offset >= MAX_MACRO_SIZE) {
                via_macro_stop();
                return;
            }
            uint8_t tmk_kc = KC_NO;
            if (!via_basic_to_tmk(macro_block[s_macro_offset++], &tmk_kc) || tmk_kc == KC_NO) {
                return;
            }
            if (sub == 0x01) {
                via_macro_key_down(tmk_kc);
                s_macro_tap_kc = tmk_kc;
                s_macro_tap_shift = false;
                s_macro_releasing_tap = true;
            } else if (sub == 0x02) {
                via_macro_track_down(tmk_kc);
                via_macro_key_down(tmk_kc);
            } else {
                via_macro_track_up(tmk_kc);
                via_macro_key_up(tmk_kc);
            }
        } else if (sub == 0x04) {
            // 4: delay ASCII decimal terminated by '|' or non-digit
            uint16_t ms = 0;
            while (s_macro_offset < MAX_MACRO_SIZE) {
                uint8_t d = macro_block[s_macro_offset++];
                if (d >= '0' && d <= '9') {
                    if (ms < 6000) {
                        ms = (uint16_t)(ms * 10 + (d - '0'));
                    }
                } else {
                    if (d == 0) {
                        // null 终止符留在当前位置让下次/本次结束
                        s_macro_offset--;
                    }
                    break;
                }
            }
            s_macro_wait_ticks = (ms + VIA_MACRO_TICK_MS - 1) / VIA_MACRO_TICK_MS;
        }
        return;
    }

    // ASCII 字符映射
    uint8_t tmk_kc = KC_NO;
    bool need_shift = false;
    if (ch >= 0x20 && ch <= 0x7E) {
        tmk_kc = s_ascii_to_kc[ch - 0x20];
        need_shift = ascii_needs_shift(ch);
    } else if (ch == '\b') {
        tmk_kc = KC_BSPACE;
    } else if (ch == '\t') {
        tmk_kc = KC_TAB;
    } else if (ch == '\n' || ch == '\r') {
        tmk_kc = KC_ENTER;
    } else if (ch == 0x1B) {
        tmk_kc = KC_ESCAPE;
    }

    if (tmk_kc != KC_NO) {
        if (need_shift) {
            register_code(KC_LSHIFT);
        }
        register_code(tmk_kc);
        s_macro_tap_kc = tmk_kc;
        s_macro_tap_shift = need_shift;
        s_macro_releasing_tap = true;
    }
}

bool via_macro_play(uint8_t id)
{
    if (id >= VIA_MACRO_COUNT) {
        return false;
    }
    // 升级后若尚未通过 VIA 写入/重置过宏，继续交给旧版 macro_player 播放
    if (!via_macro_is_via_format()) {
        return false;
    }
    if (macro_block[MAX_MACRO_SIZE - 1] != 0) {
        return true;
    }

    uint16_t offset = 0;
    uint8_t skip = id;
    while (skip > 0) {
        if (offset >= MAX_MACRO_SIZE) {
            return true;
        }
        if (macro_block[offset++] == 0) {
            skip--;
        }
    }
    if (offset >= MAX_MACRO_SIZE || macro_block[offset] == 0) {
        return true;
    }

    via_macro_stop();
    if (!s_macro_timer_created) {
        ret_code_t err = app_timer_create(&m_via_macro_timer, APP_TIMER_MODE_REPEATED, via_macro_timer_handler);
        APP_ERROR_CHECK(err);
        s_macro_timer_created = true;
    }

    s_macro_offset = offset;
    s_macro_wait_ticks = 0;
    s_macro_active = true;
    ret_code_t err = app_timer_start(m_via_macro_timer, APP_TIMER_TICKS(VIA_MACRO_TICK_MS), NULL);
    APP_ERROR_CHECK(err);
    s_macro_timer_running = true;
    return true;
}

#endif // MACRO_STORAGE

// ---------------------------------------------------------------------------
// VIA Custom Channel (RGB Matrix / RGBLight) 处理
// ---------------------------------------------------------------------------

static bool via_custom_set_value(uint8_t channel, uint8_t value_id, const uint8_t* data)
{
#ifdef RGB_MATRIX_ENABLE
    if (channel == VIA_CHANNEL_RGB_MATRIX || channel == VIA_CHANNEL_RGBLIGHT) {
        switch (value_id) {
        case VIA_RGB_VALUE_BRIGHTNESS:
            rgb_matrix_sethsv_noeeprom(rgb_matrix_get_hue(), rgb_matrix_get_sat(), data[0]);
            return true;
        case VIA_RGB_VALUE_EFFECT:
            if (data[0] >= RGB_MATRIX_EFFECT_MAX) {
                return false;
            }
            if (data[0] == 0) {
                rgb_matrix_disable_noeeprom();
            } else {
                if (!rgb_matrix_is_enabled()) {
                    rgb_matrix_enable_noeeprom();
                }
                rgb_matrix_mode_noeeprom(data[0]);
            }
            return true;
        case VIA_RGB_VALUE_EFFECT_SPEED:
            rgb_matrix_set_speed_noeeprom(data[0]);
            return true;
        case VIA_RGB_VALUE_COLOR:
            rgb_matrix_sethsv_noeeprom(data[0], data[1], rgb_matrix_get_val());
            return true;
        default:
            return false;
        }
    }
#elif defined(RGBLIGHT_ENABLE)
    if (channel == VIA_CHANNEL_RGBLIGHT) {
        switch (value_id) {
        case VIA_RGB_VALUE_BRIGHTNESS:
            rgblight_sethsv_noeeprom(rgblight_get_hue(), rgblight_get_sat(), data[0]);
            return true;
        case VIA_RGB_VALUE_EFFECT:
            if (data[0] == 0) {
                rgblight_disable_noeeprom();
            } else {
                if (!rgblight_is_enabled()) {
                    rgblight_enable_noeeprom();
                }
                rgblight_mode_noeeprom(data[0]);
            }
            return true;
        case VIA_RGB_VALUE_EFFECT_SPEED:
            rgblight_set_speed_noeeprom(data[0]);
            return true;
        case VIA_RGB_VALUE_COLOR:
            rgblight_sethsv_noeeprom(data[0], data[1], rgblight_get_val());
            return true;
        default:
            return false;
        }
    }
#else
    (void)channel;
    (void)value_id;
    (void)data;
#endif
    return false;
}

static bool via_custom_get_value(uint8_t channel, uint8_t value_id, uint8_t* data)
{
#ifdef RGB_MATRIX_ENABLE
    if (channel == VIA_CHANNEL_RGB_MATRIX || channel == VIA_CHANNEL_RGBLIGHT) {
        switch (value_id) {
        case VIA_RGB_VALUE_BRIGHTNESS:
            data[0] = rgb_matrix_get_val();
            return true;
        case VIA_RGB_VALUE_EFFECT:
            data[0] = rgb_matrix_is_enabled() ? rgb_matrix_get_mode() : 0;
            return true;
        case VIA_RGB_VALUE_EFFECT_SPEED:
            data[0] = rgb_matrix_get_speed();
            return true;
        case VIA_RGB_VALUE_COLOR:
            data[0] = rgb_matrix_get_hue();
            data[1] = rgb_matrix_get_sat();
            return true;
        default:
            return false;
        }
    }
#elif defined(RGBLIGHT_ENABLE)
    if (channel == VIA_CHANNEL_RGBLIGHT) {
        switch (value_id) {
        case VIA_RGB_VALUE_BRIGHTNESS:
            data[0] = rgblight_get_val();
            return true;
        case VIA_RGB_VALUE_EFFECT:
            data[0] = rgblight_is_enabled() ? rgblight_get_mode() : 0;
            return true;
        case VIA_RGB_VALUE_EFFECT_SPEED:
            data[0] = rgblight_get_speed();
            return true;
        case VIA_RGB_VALUE_COLOR:
            data[0] = rgblight_get_hue();
            data[1] = rgblight_get_sat();
            return true;
        default:
            return false;
        }
    }
#else
    (void)channel;
    (void)value_id;
    (void)data;
#endif
    return false;
}

static bool via_custom_save(uint8_t channel)
{
#ifdef RGB_MATRIX_ENABLE
    if (channel == VIA_CHANNEL_RGB_MATRIX || channel == VIA_CHANNEL_RGBLIGHT) {
        eeconfig_update_rgb_matrix();
        via_mark_dirty(0x08);
        return true;
    }
#elif defined(RGBLIGHT_ENABLE)
    if (channel == VIA_CHANNEL_RGBLIGHT) {
        eeconfig_update_rgblight_current();
        via_mark_dirty(0x08);
        return true;
    }
#else
    (void)channel;
#endif
    return false;
}

// ---------------------------------------------------------------------------
// VIA 主包分发器 (原位修改 32 字节 buf 并通过 UART 回传给 CH554)
// ---------------------------------------------------------------------------

static void via_process_packet(uint8_t* data)
{
    switch (data[0]) {
    case VIA_ID_GET_PROTOCOL_VERSION:
        data[1] = (uint8_t)(VIA_PROTOCOL_VERSION >> 8);
        data[2] = (uint8_t)(VIA_PROTOCOL_VERSION & 0xFF);
        break;

    case VIA_ID_GET_KEYBOARD_VALUE:
        switch (data[1]) {
        case VIA_VAL_UPTIME: {
            uint32_t ms = timer_read32();
            data[2] = (uint8_t)(ms >> 24);
            data[3] = (uint8_t)(ms >> 16);
            data[4] = (uint8_t)(ms >> 8);
            data[5] = (uint8_t)(ms & 0xFF);
            break;
        }
        case VIA_VAL_LAYOUT_OPTIONS: {
            uint32_t opt = via_layout_options_get();
            data[2] = (uint8_t)(opt >> 24);
            data[3] = (uint8_t)(opt >> 16);
            data[4] = (uint8_t)(opt >> 8);
            data[5] = (uint8_t)(opt & 0xFF);
            break;
        }
        case VIA_VAL_SWITCH_MATRIX_STATE: {
            uint8_t offset = data[2];
            uint8_t bytes_per_row = (MATRIX_COLS + 7U) / 8U;
            uint8_t rows_per_pkt = 28U / bytes_per_row;
            uint8_t out_idx = 3;
            for (uint8_t r = offset; r < MATRIX_ROWS && r < (uint8_t)(offset + rows_per_pkt); r++) {
                matrix_row_t val = matrix_get_row(r);
#if MATRIX_COLS > 24
                data[out_idx++] = (uint8_t)((val >> 24) & 0xFF);
#endif
#if MATRIX_COLS > 16
                data[out_idx++] = (uint8_t)((val >> 16) & 0xFF);
#endif
#if MATRIX_COLS > 8
                data[out_idx++] = (uint8_t)((val >> 8) & 0xFF);
#endif
                data[out_idx++] = (uint8_t)(val & 0xFF);
            }
            break;
        }
        case VIA_VAL_FIRMWARE_VERSION: {
            uint32_t ver = (uint32_t)APP_VERSION;
            data[2] = (uint8_t)(ver >> 24);
            data[3] = (uint8_t)(ver >> 16);
            data[4] = (uint8_t)(ver >> 8);
            data[5] = (uint8_t)(ver & 0xFF);
            break;
        }
        default:
            data[0] = VIA_ID_UNHANDLED;
            break;
        }
        break;

    case VIA_ID_SET_KEYBOARD_VALUE:
        if (data[1] == VIA_VAL_LAYOUT_OPTIONS) {
            uint32_t opt = ((uint32_t)data[2] << 24)
                | ((uint32_t)data[3] << 16)
                | ((uint32_t)data[4] << 8)
                | (uint32_t)data[5];
            via_layout_options_set(opt);
            via_mark_dirty(0x10);
        } else if (data[1] != VIA_VAL_DEVICE_INDICATION) {
            data[0] = VIA_ID_UNHANDLED;
        }
        break;

    case VIA_ID_DYNAMIC_KEYMAP_GET_KEYCODE: {
        uint16_t kc = via_dynamic_keymap_get_keycode(data[1], data[2], data[3]);
        data[4] = (uint8_t)(kc >> 8);
        data[5] = (uint8_t)(kc & 0xFF);
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_SET_KEYCODE: {
        uint16_t kc = ((uint16_t)data[4] << 8) | data[5];
        if (!via_dynamic_keymap_set_keycode(data[1], data[2], data[3], kc)) {
            data[0] = VIA_ID_UNHANDLED;
        } else {
            via_mark_dirty(0x01);
        }
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_RESET:
        storage_keymap_reset_default();
        via_mark_dirty(0x01);
        break;

    case VIA_ID_CUSTOM_SET_VALUE:
        if (!via_custom_set_value(data[1], data[2], &data[3])) {
            data[0] = VIA_ID_UNHANDLED;
        }
        break;

    case VIA_ID_CUSTOM_GET_VALUE:
        if (!via_custom_get_value(data[1], data[2], &data[3])) {
            data[0] = VIA_ID_UNHANDLED;
        }
        break;

    case VIA_ID_CUSTOM_SAVE:
        if (!via_custom_save(data[1])) {
            data[0] = VIA_ID_UNHANDLED;
        }
        break;

    case VIA_ID_EEPROM_RESET:
#ifdef MACRO_STORAGE
        via_macro_stop();
#endif
        storage_keymap_reset_default();
        storage_macro_reset();
        via_layout_options_set(0);
        via_macro_set_via_format();
#ifdef RGB_MATRIX_ENABLE
        eeconfig_update_rgb_matrix_default();
#elif defined(RGBLIGHT_ENABLE)
        eeconfig_update_rgblight_default();
#endif
        via_mark_dirty(0x01 | 0x04 | 0x08 | 0x10);
        break;

    case VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_COUNT:
#ifdef MACRO_STORAGE
        data[1] = VIA_MACRO_COUNT;
#else
        data[1] = 0;
#endif
        break;

    case VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_BUFFER_SIZE: {
#ifdef MACRO_STORAGE
        uint16_t sz = MAX_MACRO_SIZE;
#else
        uint16_t sz = 0;
#endif
        data[1] = (uint8_t)(sz >> 8);
        data[2] = (uint8_t)(sz & 0xFF);
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_MACRO_GET_BUFFER: {
        uint16_t offset = ((uint16_t)data[1] << 8) | data[2];
        uint8_t sz = data[3];
        if (sz > 28) {
            sz = 28;
        }
        memset(&data[4], 0, 28);
#ifdef MACRO_STORAGE
        if (via_macro_is_via_format()) {
            storage_read_data(STORAGE_MACRO, offset, sz, &data[4]);
        }
#endif
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_MACRO_SET_BUFFER: {
        uint16_t offset = ((uint16_t)data[1] << 8) | data[2];
        uint8_t sz = data[3];
        if (sz > 28) {
            sz = 28;
        }
#ifdef MACRO_STORAGE
        via_macro_stop();
        if (!via_macro_is_via_format()) {
            storage_macro_reset();
            via_macro_set_via_format();
            via_mark_dirty(0x10);
        }
        if (storage_write_data(STORAGE_MACRO, offset, sz, &data[4]) > 0) {
            via_mark_dirty(0x04);
        }
#else
        (void)offset;
        (void)sz;
#endif
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_MACRO_RESET:
#ifdef MACRO_STORAGE
        via_macro_stop();
#endif
        storage_macro_reset();
        via_macro_set_via_format();
        via_mark_dirty(0x04 | 0x10);
        break;

    case VIA_ID_DYNAMIC_KEYMAP_GET_LAYER_COUNT:
        data[1] = DYNAMIC_KEYMAP_LAYER_COUNT;
        break;

    case VIA_ID_DYNAMIC_KEYMAP_GET_BUFFER: {
        uint16_t offset = ((uint16_t)data[1] << 8) | data[2];
        uint8_t sz = data[3];
        if (sz > 28) {
            sz = 28;
        }
        memset(&data[4], 0, 28);
        via_dynamic_keymap_get_buffer(offset, sz, &data[4]);
        break;
    }

    case VIA_ID_DYNAMIC_KEYMAP_SET_BUFFER: {
        uint16_t offset = ((uint16_t)data[1] << 8) | data[2];
        uint8_t sz = data[3];
        if (sz > 28) {
            sz = 28;
        }
        if (via_dynamic_keymap_set_buffer(offset, sz, &data[4])) {
            via_mark_dirty(0x01);
        }
        break;
    }

    default:
        data[0] = VIA_ID_UNHANDLED;
        break;
    }
}

void via_rx_enqueue_isr(const uint8_t* data, uint8_t len)
{
    uint8_t next = (uint8_t)((s_rx_head + 1U) % VIA_RX_QUEUE_DEPTH);
    if (next == s_rx_tail) {
        return;
    }

    uint8_t copy_len = len > VIA_RAW_EPSIZE ? VIA_RAW_EPSIZE : len;
    memset(s_rx_queue[s_rx_head], 0, VIA_RAW_EPSIZE);
    if (copy_len > 0 && data != NULL) {
        memcpy(s_rx_queue[s_rx_head], data, copy_len);
    }
    s_rx_head = next;
    trig_event(USER_EVT_VIA_RX, NULL);
}

static void via_event_handler(uint8_t event, void* arg)
{
    (void)arg;
    switch (event) {
    case USER_EVT_VIA_RX: {
        uint8_t pkt[VIA_RAW_EPSIZE];
        while (true) {
            bool has_item = false;
            CRITICAL_REGION_ENTER();
            if (s_rx_tail != s_rx_head) {
                memcpy(pkt, s_rx_queue[s_rx_tail], VIA_RAW_EPSIZE);
                s_rx_tail = (uint8_t)((s_rx_tail + 1U) % VIA_RX_QUEUE_DEPTH);
                has_item = true;
            }
            CRITICAL_REGION_EXIT();

            if (!has_item) {
                break;
            }
            via_process_packet(pkt);
#ifdef HAS_USB
            uart_send_conf(VIA_RAW_EPSIZE, pkt);
#endif
        }
        break;
    }
    case USER_EVT_TICK:
        via_flush_dirty_if_due(false);
        break;
    case USER_EVT_SLEEP:
        via_flush_dirty_if_due(true);
        storage_wait_idle(500);
        via_flush_dirty_if_due(true);
        storage_wait_idle(500);
#ifdef MACRO_STORAGE
        via_macro_stop();
#endif
        break;
    default:
        break;
    }
}

EVENT_HANDLER(via_event_handler);
