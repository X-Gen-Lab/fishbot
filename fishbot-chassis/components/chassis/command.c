/**
 * \file command.c
 * \brief Bounded little-endian FBV1 frame and sample echo checks.
 */
#include "command.h"
#include <string.h>

static uint32_t read_u32(const uint8_t* p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
           (uint32_t)p[3] << 24;
}

static uint64_t read_u64(const uint8_t* p) {
    return read_u32(p) | (uint64_t)read_u32(p + 4) << 32;
}

static int16_t read_i16(const uint8_t* p) {
    int32_t raw = p[0] | (int32_t)p[1] << 8;
    return (int16_t)(raw <= INT16_MAX ? raw : raw - 65536);
}

/** \brief CRC-32/ISO-HDLC over all bytes before the checksum. */
static uint32_t checksum(const uint8_t* frame) {
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < FB_CMD_BYTES - 4; ++i) {
        crc ^= frame[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
    }
    return ~crc;
}

bool fb_command_decode(const uint8_t* frame, size_t length, fb_command_t* out) {
    if (!frame || !out || length != FB_CMD_BYTES ||
        memcmp(frame, "FBV1", 4) != 0 || frame[31] != 0 ||
        read_u32(frame + FB_CMD_BYTES - 4) != checksum(frame))
        return false;
    fb_command_t cmd = {.boot_id = read_u64(frame + 4),
                        .echo_us = read_u64(frame + 12),
                        .seq = read_u32(frame + 20),
                        .vx = read_i16(frame + 24),
                        .vy = read_i16(frame + 26),
                        .wz = read_i16(frame + 28),
                        .op = frame[30]};
    if (cmd.op == FB_CMD_DRIVE) {
        /* Two INT16_MIN squares overflow a signed 32-bit sum. */
        int64_t x = cmd.vx, y = cmd.vy;
        if (x * x + y * y > 311 * 311 || cmd.wz < -1582 || cmd.wz > 1582)
            return false;
    } else if ((cmd.op != FB_CMD_ARM && cmd.op != FB_CMD_STOP) || cmd.vx ||
               cmd.vy || cmd.wz) {
        return false;
    }
    *out = cmd;
    return true;
}

bool fb_command_fresh(const fb_command_t* cmd, uint64_t boot_id, uint64_t now,
                      uint32_t cycle, uint32_t last_seq) {
    return cmd && boot_id && cmd->boot_id == boot_id && cmd->echo_us &&
           cmd->echo_us <= now && now - cmd->echo_us < FB_CMD_TTL_US &&
           cmd->seq > last_seq && cmd->seq <= cycle && cycle - cmd->seq <= 20;
}
