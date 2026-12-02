#pragma once

#include <stdint.h>
#include <stdbool.h>

bool KeyboardGenericUpload(uint8_t * packet, uint8_t len);
bool KeyboardExtraUpload(uint8_t * packet, uint8_t len);
bool ResponseConfigurePacket(uint8_t * packet, uint8_t len);
