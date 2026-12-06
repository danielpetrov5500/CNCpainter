#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rmw_microros/rmw_microros.h"

bool painter_usb_open(struct uxrCustomTransport *transport);
bool painter_usb_close(struct uxrCustomTransport *transport);
size_t painter_usb_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t length, uint8_t *err);
size_t painter_usb_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t length, int timeout, uint8_t *err);
