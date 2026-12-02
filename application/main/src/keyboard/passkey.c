/*
Copyright (C) 2019 Jim Jiang <jim@lotlab.org>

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

#include "passkey.h"
#include "../ble/ble_services.h"
#include "keyboard_evt.h"
#include <string.h>

static uint8_t inputed_len = 0xFF;
static uint8_t prev_keys[6];
uint8_t passkey[7];

static bool key_in_prev(uint8_t keycode)
{
    for (uint8_t i = 0; i < sizeof(prev_keys); i++) {
        if (prev_keys[i] == keycode)
            return true;
    }
    return false;
}

bool passkey_input_handler(uint8_t len, uint8_t* keys)
{
    if (inputed_len >= 6) {
        return false;
    }

    bool changed = false;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t keycode = keys[i];
        if (keycode == 0 || key_in_prev(keycode)) {
            continue;
        }
        if (keycode >= KC_1 && keycode <= KC_0) {
            passkey[inputed_len++] = (keycode + 1 - KC_1) % 10 + '0';
            changed = true;
            break;
        } else if (keycode >= KC_KP_1 && keycode <= KC_KP_0) {
            passkey[inputed_len++] = (keycode + 1 - KC_KP_1) % 10 + '0';
            changed = true;
            break;
        } else if (keycode == KC_BSPACE && inputed_len > 0) {
            inputed_len--;
            changed = true;
            break;
        }
    }

    uint8_t copy_len = len > sizeof(prev_keys) ? sizeof(prev_keys) : len;
    memset(prev_keys, 0, sizeof(prev_keys));
    memcpy(prev_keys, keys, copy_len);

    if (changed) {
        // 触发Passkey输入事件
        trig_event_param(USER_EVT_BLE_PASSKEY_STATE, PASSKEY_STATE_INPUT);
        // 发送Passkey
        if (inputed_len == 6) {
            passkey[inputed_len] = 0;
            ble_passkey_send(passkey);
            inputed_len = 0xFF;
            memset(prev_keys, 0, sizeof(prev_keys));
        }
    }
    return true;
}

/**
 * @brief 设置需要输入Passkey
 * 
 */
void passkey_req_handler()
{
    inputed_len = 0;
    memset(prev_keys, 0, sizeof(prev_keys));
}

static void passkey_event_handler(uint8_t event, void* arg)
{
    if (event == USER_EVT_BLE_STATE_CHANGE && (uint32_t)arg == BLE_STATE_DISCONNECT) {
        inputed_len = 0xFF;
        memset(prev_keys, 0, sizeof(prev_keys));
    }
}

EVENT_HANDLER(passkey_event_handler);