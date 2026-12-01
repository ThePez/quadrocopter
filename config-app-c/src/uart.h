/*
 *****************************************************************************
 * File: uart.h
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Interface for the serial port and frame protocol.
 *****************************************************************************
 */

/*
 * Serial link to the bridge ESP32.
 *
 * One frame shape in both directions (mirrors bridge/main/bridge.c):
 *   [0xAA 0x55][struct wifi_packet_t]   (the packet's crc16 lives inside it)
 *
 * What the packet is comes from its packet_id:
 *   bridge -> GUI : SENSOR (data.sensor is the telemetry), a config ack
 *                   PID_ACK / DRONE_CFG_ACK / REMOTE_CFG_ACK (data.result.status, 0 = OK), or
 *                   a config report PID_REPORT / DRONE_CFG_REPORT / REMOTE_CFG_REPORT (the
 *                   settings a device sent back after a *_GET request).
 *                   The bridge forwards the packet exactly as it received it.
 *   GUI -> bridge : PID_CONFIG, DRONE_CFG, DRONE_CFG_STORE, REMOTE_CFG, REMOTE_CFG_STORE, and
 *                   the requests DRONE_CFG_GET / REMOTE_CFG_GET (empty payload).
 *
 * Because the struct comes from protocol.h, the wire layout is whatever the
 * compiler says it is - the same as the firmware - so nothing is hand-parsed.
 */
#ifndef UART_H
#define UART_H

#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

#define UART_MAGIC0 0xAA
#define UART_MAGIC1 0x55

#define UART_MAX_PORTS 32

/* [magic x2][struct wifi_packet_t] */
#define UART_FRAME_SIZE        (2 + sizeof(struct wifi_packet_t))
#define UART_CONFIG_FRAME_SIZE UART_FRAME_SIZE /* GUI -> bridge: same frame */

typedef struct {
    char device[64];
    char description[64];
} PortInfo;

/**
 * @brief Finds the USB serial ports (ttyUSB*, ttyACM*), sorted by name.
 *
 * @param out Receives the ports.
 * @param max Capacity of `out`.
 * @return Number of ports found.
 */
int uart_list_ports(PortInfo *out, int max);

/**
 * @brief Opens a serial port as raw 8N1.
 *
 * Reads time out after 100 ms, so a reader thread can notice when it is told to stop.
 *
 * @param device Device path, for example "/dev/ttyUSB0".
 * @param baud   Baud rate (9600, 57600, 115200, 230400, 460800 or 921600).
 * @param err    Receives a message describing the failure.
 * @param errlen Size of `err` in bytes.
 * @return The file descriptor, or -1 with a message in `err`.
 */
int uart_open(const char *device, int baud, char *err, size_t errlen);

/**
 * @brief Closes a serial port.
 *
 * @param fd The file descriptor.
 */
void uart_close(int fd);

/**
 * @brief Writes every byte and waits for them to drain.
 *
 * @param fd   The file descriptor.
 * @param data Bytes to write.
 * @param len  Number of bytes.
 * @return 0 on success, or -1 with errno set.
 */
int uart_write_all(int fd, const uint8_t *data, size_t len);

/**
 * @brief Calculates a CRC-16/X-25.
 *
 * Reflected polynomial 0x1021, initial value 0xFFFF and final XOR 0xFFFF. It must equal the
 * firmware's esp_rom_crc16_le(0, ...), or every frame is rejected.
 *
 * @param data Bytes to check.
 * @param len  Number of bytes.
 * @return The checksum.
 */
uint16_t uart_crc16(const uint8_t *data, size_t len);

/**
 * @brief Builds a frame for the bridge carrying a payload.
 *
 * The payload is zero-padded into the packet's data union, the CRC is added, and the two magic
 * bytes go in front.
 *
 * @param packet_id   Packet id.
 * @param payload     Payload bytes, or NULL for none.
 * @param payload_len Payload length in bytes.
 * @param out         Receives the frame.
 * @param out_cap     Capacity of `out` in bytes.
 * @return The frame length, or 0 if it does not fit.
 */
size_t uart_encode_config_packet(uint8_t packet_id, const void *payload, size_t payload_len,
                                 uint8_t *out, size_t out_cap);

/* ---- Telemetry frame decoder ---- */

typedef void (*TelemetryFrameCb)(const struct sensor_telemetry_t *payload, void *ctx);
typedef void (*AckFrameCb)(const struct wifi_packet_t *packet, void *ctx);

typedef struct {
    uint8_t buf[2 * UART_FRAME_SIZE + 256];
    size_t len;
} FrameDecoder;

/**
 * @brief Resets a frame decoder.
 *
 * @param d The frame decoder.
 */
void decoder_init(FrameDecoder *d);

/**
 * @brief Feeds raw bytes into a frame decoder.
 *
 * `cb` is called once per CRC-valid SENSOR frame and `ack_cb` (which may be NULL) once per
 * CRC-valid ack or config-report frame; any other packet id is consumed and ignored. The decoder
 * resyncs after corruption by discarding only the two magic bytes of a bad candidate frame.
 *
 * @param d      The frame decoder.
 * @param data   Bytes read from the port.
 * @param n      Number of bytes.
 * @param cb     Called for each telemetry frame.
 * @param ack_cb Called for each ack or report frame, or NULL.
 * @param ctx    User pointer passed through from the caller.
 * @return The number of valid frames decoded.
 */
int decoder_feed(FrameDecoder *d, const uint8_t *data, size_t n, TelemetryFrameCb cb,
                 AckFrameCb ack_cb, void *ctx);

#endif
