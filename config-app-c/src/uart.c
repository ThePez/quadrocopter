/*
 *****************************************************************************
 * File: uart.c
 * Author: Claude (Anthropic)
 * Date: 20-11-2026
 * Brief: Serial port access, CRC-16 and the frame protocol to the bridge.
 *****************************************************************************
 */

/*
 * Serial port access and the wire protocol.
 *
 * Wire format (both directions): [0xAA][0x55][struct wifi_packet_t]. The packet holds its own
 * CRC-16 over its data union, so the decoder needs no length field: every frame is the same
 * size. The decoder is a streaming parser: bytes are appended to a buffer and complete, CRC-valid
 * frames are peeled off the front; garbage is skipped one candidate at a time.
 */

#include "uart.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <stdbool.h>
#include <unistd.h>

#include "util.h"

/* If these fire, protocol.h no longer matches what the bridge frames. */
_Static_assert(sizeof(struct wifi_packet_t) == 72, "wifi_packet_t size changed");

uint16_t uart_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
        }
    }

    return (uint16_t)(crc ^ 0xFFFF);
}

/**
 * @brief qsort comparator that orders ports by device name.
 *
 * @param a First port.
 * @param b Second port.
 * @return Negative, zero or positive, as strcmp() on the names.
 */
static int cmp_ports(const void *a, const void *b)
{
    return strcmp(((const PortInfo *)a)->device, ((const PortInfo *)b)->device);
}

int uart_list_ports(PortInfo *out, int max)
{
    int n = 0;
    DIR *d = opendir("/dev");
    if (!d) {
        return 0;
    }

    struct dirent *e;
    while ((e = readdir(d)) != NULL && n < max) {
        if (strncmp(e->d_name, "ttyUSB", 6) != 0 && strncmp(e->d_name, "ttyACM", 6) != 0) {
            continue;
        }

        if (strlen(e->d_name) > 32) { /* real tty names are short */
            continue;
        }

        char name[40];
        str_copy(name, sizeof(name), e->d_name);
        snprintf(out[n].device, sizeof(out[n].device), "/dev/%s", name);
        out[n].description[0] = '\0';

        /* The USB device's "product" string sits one level above the tty's
         * interface directory. */
        char path[160];
        snprintf(path, sizeof(path), "/sys/class/tty/%s/device/../product", name);
        FILE *f = fopen(path, "r");
        if (f) {
            if (fgets(out[n].description, sizeof(out[n].description), f)) {
                out[n].description[strcspn(out[n].description, "\r\n")] = '\0';
            }

            fclose(f);
        }

        n++;
    }

    closedir(d);

    qsort(out, (size_t)n, sizeof(out[0]), cmp_ports);
    return n;
}

/**
 * @brief Converts a baud rate to a termios speed constant.
 *
 * @param baud  Baud rate.
 * @param speed Receives the constant.
 * @return 0 on success, or -1 if the rate is not supported.
 */
static int baud_to_speed(int baud, speed_t *speed)
{
    switch (baud) {
    case 9600:
        *speed = B9600;
        return 0;
    case 57600:
        *speed = B57600;
        return 0;
    case 115200:
        *speed = B115200;
        return 0;
    case 230400:
        *speed = B230400;
        return 0;
    case 460800:
        *speed = B460800;
        return 0;
    case 921600:
        *speed = B921600;
        return 0;
    default:
        return -1;
    }
}

int uart_open(const char *device, int baud, char *err, size_t errlen)
{
    speed_t speed;
    if (baud_to_speed(baud, &speed) != 0) {
        snprintf(err, errlen, "unsupported baud rate %d", baud);
        return -1;
    }

    int fd = open(device, O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) {
        snprintf(err, errlen, "%s: %s", device, strerror(errno));
        return -1;
    }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        snprintf(err, errlen, "%s: tcgetattr: %s", device, strerror(errno));
        close(fd);
        return -1;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(tcflag_t)CRTSCTS;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cc[VMIN] = 0;  /* return whatever is there... */
    tio.c_cc[VTIME] = 1; /* ...or nothing after 100 ms, so the reader can check for shutdown */

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        snprintf(err, errlen, "%s: tcsetattr: %s", device, strerror(errno));
        close(fd);
        return -1;
    }

    tcflush(fd, TCIOFLUSH);
    return fd;
}

void uart_close(int fd)
{
    if (fd >= 0) {
        close(fd);
    }
}

int uart_write_all(int fd, const uint8_t *data, size_t len)
{
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, data + off, len - off);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                continue;
            }

            return -1;
        }

        off += (size_t)n;
    }

    tcdrain(fd);
    return 0;
}

size_t uart_encode_config_packet(uint8_t packet_id, const void *payload, size_t payload_len,
                                 uint8_t *out, size_t out_cap)
{
    if (payload_len > sizeof(union packet_data) || out_cap < UART_CONFIG_FRAME_SIZE) {
        return 0;
    }

    /* Zeroed so struct padding (and the unused tail of the union) is
     * deterministic on the wire. */
    struct wifi_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.packet_id = packet_id;
    if (payload && payload_len) {
        memcpy(&pkt.data, payload, payload_len);
    }

    pkt.crc16 = uart_crc16((const uint8_t *)&pkt.data, sizeof(pkt.data));

    out[0] = UART_MAGIC0;
    out[1] = UART_MAGIC1;
    memcpy(out + 2, &pkt, sizeof(pkt));
    return UART_CONFIG_FRAME_SIZE;
}

void decoder_init(FrameDecoder *d)
{
    d->len = 0;
}

/**
 * @brief Tells a frame relayed from a device (an ack or a config report) from other frames.
 *
 * Acks and the config reports a device sends when asked for its settings are replies.
 *
 * @param id Packet id.
 * @return true for an ack or report id.
 */
static bool is_reply_id(uint8_t id)
{
    return id == PID_ACK || id == DRONE_CFG_ACK || id == REMOTE_CFG_ACK || id == PID_REPORT ||
           id == DRONE_CFG_REPORT || id == REMOTE_CFG_REPORT;
}

/**
 * @brief Extracts every complete frame currently in the buffer.
 *
 * First it skips to the next AA 55, keeping a trailing byte that might be half a magic pair. Then
 * it waits until a whole frame is buffered. Then it checks the CRC: if it is bad only the two magic
 * bytes are dropped and the scan restarts, because the true frame start may lie inside the bytes
 * just examined; if it is good the frame is dispatched and dropped.
 *
 * @param d      The frame decoder.
 * @param cb     Called for each telemetry frame.
 * @param ack_cb Called for each ack or report frame, or NULL.
 * @param ctx    User pointer passed through from the caller.
 * @return The number of valid frames found.
 */
static int decoder_process(FrameDecoder *d, TelemetryFrameCb cb, AckFrameCb ack_cb, void *ctx)
{
    int frames = 0;

    for (;;) {
        size_t idx = 0;
        while (idx + 1 < d->len &&
               !(d->buf[idx] == UART_MAGIC0 && d->buf[idx + 1] == UART_MAGIC1)) {
            idx++;
        }

        if (idx + 1 >= d->len) {
            /* No complete magic pair. Keep the last byte - it may be the
             * first half of a split magic sequence. */
            if (d->len > 1) {
                d->buf[0] = d->buf[d->len - 1];
                d->len = 1;
            }

            break;
        }

        if (idx > 0) {
            memmove(d->buf, d->buf + idx, d->len - idx);
            d->len -= idx;
        }

        if (d->len < UART_FRAME_SIZE) {
            break;
        }

        struct wifi_packet_t pkt;
        memcpy(&pkt, d->buf + 2, sizeof(pkt));
        if (pkt.crc16 != uart_crc16((const uint8_t *)&pkt.data, sizeof(pkt.data))) {
            /* Only drop the magic bytes: the real frame boundary may be
             * somewhere inside what we just examined. */
            memmove(d->buf, d->buf + 2, d->len - 2);
            d->len -= 2;
            continue;
        }

        if (pkt.packet_id == SENSOR) {
            cb(&pkt.data.sensor, ctx);
        } else if (is_reply_id(pkt.packet_id) && ack_cb) {
            ack_cb(&pkt, ctx);
        }

        frames++;

        memmove(d->buf, d->buf + UART_FRAME_SIZE, d->len - UART_FRAME_SIZE);
        d->len -= UART_FRAME_SIZE;
    }

    return frames;
}

int decoder_feed(FrameDecoder *d, const uint8_t *data, size_t n, TelemetryFrameCb cb,
                 AckFrameCb ack_cb, void *ctx)
{
    int frames = 0;
    while (n > 0) {
        size_t room = sizeof(d->buf) - d->len;
        size_t take = n < room ? n : room;
        memcpy(d->buf + d->len, data, take);
        d->len += take;
        data += take;
        n -= take;
        frames += decoder_process(d, cb, ack_cb, ctx);
    }

    return frames;
}
