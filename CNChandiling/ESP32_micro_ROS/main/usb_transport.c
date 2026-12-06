#include "usb_transport.h"

#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"

/* Preserve one XRCE datagram over USB. Windows forwards it to the local Agent. */
enum { MAX_PACKET = 1024, HEADER_SIZE = 6, CRC_SIZE = 4 };
static const uint8_t magic[] = {0xda, 0x7a, 0xc3, 0x01};
static uint8_t input[2 * (HEADER_SIZE + MAX_PACKET + CRC_SIZE)];
static size_t input_size;

static uint32_t packet_crc(const uint8_t *buffer, size_t length)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= buffer[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0U);
        }
    }
    return ~crc;
}

bool painter_usb_open(struct uxrCustomTransport *transport)
{
    (void)transport;
    if (usb_serial_jtag_is_driver_installed()) {
        return true;
    }
    usb_serial_jtag_driver_config_t config = { .tx_buffer_size = 2048, .rx_buffer_size = 2048 };
    input_size = 0;
    return usb_serial_jtag_driver_install(&config) == ESP_OK;
}

bool painter_usb_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    return true;
}

size_t painter_usb_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t length, uint8_t *err)
{
    (void)transport;
    *err = 0;
    if (length == 0 || length > MAX_PACKET) {
        *err = 1;
        return 0;
    }
    uint8_t frame[HEADER_SIZE + MAX_PACKET + CRC_SIZE];
    memcpy(frame, magic, sizeof(magic));
    frame[4] = length & 255U;
    frame[5] = length >> 8;
    memcpy(frame + HEADER_SIZE, buf, length);
    uint32_t crc = packet_crc(buf, length);
    for (int i = 0; i < CRC_SIZE; ++i) {
        frame[HEADER_SIZE + length + i] = crc >> (8 * i);
    }
    size_t total = HEADER_SIZE + length + CRC_SIZE;
    int written = usb_serial_jtag_write_bytes(frame, total, pdMS_TO_TICKS(40));
    if (written != (int)total) {
        *err = 1;
        return 0;
    }
    return length;
}

static void discard(size_t bytes)
{
    input_size -= bytes;
    memmove(input, input + bytes, input_size);
}

static size_t pop_packet(uint8_t *buf, size_t capacity)
{
    while (input_size >= HEADER_SIZE) {
        if (memcmp(input, magic, sizeof(magic)) != 0) {
            discard(1);
            continue;
        }
        size_t length = input[4] | ((size_t)input[5] << 8);
        if (!length || length > MAX_PACKET) {
            discard(1);
            continue;
        }
        size_t frame_size = HEADER_SIZE + length + CRC_SIZE;
        if (input_size < frame_size) {
            break;
        }
        uint32_t crc = 0;
        for (int i = 0; i < CRC_SIZE; ++i) {
            crc |= (uint32_t)input[HEADER_SIZE + length + i] << (8 * i);
        }
        if (crc != packet_crc(input + HEADER_SIZE, length)) {
            discard(1);
            continue;
        }
        if (length <= capacity) {
            memcpy(buf, input + HEADER_SIZE, length);
            discard(frame_size);
            return length;
        }
        discard(frame_size);
    }
    return 0;
}

size_t painter_usb_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t length, int timeout, uint8_t *err)
{
    (void)transport;
    *err = 0;
    int64_t deadline = esp_timer_get_time() + 1000LL * timeout;
    for (;;) {
        size_t packet = pop_packet(buf, length);
        if (packet) {
            return packet;
        }
        int64_t remaining = deadline - esp_timer_get_time();
        TickType_t wait = remaining > 0 ? pdMS_TO_TICKS((remaining + 999) / 1000) : 0;
        /* Read short chunks so a complete packet need not wait for a full buffer. */
        size_t available = sizeof(input) - input_size;
        int received = usb_serial_jtag_read_bytes(input + input_size, available < 64 ? available : 64, wait);
        if (received <= 0) {
            return 0;
        }
        input_size += received;
        if (esp_timer_get_time() >= deadline) {
            return pop_packet(buf, length);
        }
    }
}
