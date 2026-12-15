/** \file command_test.c
 *  \brief FBV1 reference vectors and independent validity boundaries.
 */
#include "command.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Independent Python struct.pack("<4sQQIhhhBB", ...) and zlib.crc32.
 * The unaligned 64-bit boot value tests both the high bit and byte order. */
static const uint8_t s_frame[] = {
    0x46, 0x42, 0x56, 0x31, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12, 0x89,
    0x80, 0x70, 0x60, 0x50, 0x40, 0x30, 0x20, 0x10, 0x21, 0x43, 0x65, 0x87,
    0xd4, 0xfe, 0x51, 0x00, 0xd2, 0xf9, 0x02, 0x00, 0x31, 0x65, 0xa3, 0x15};

static void framing(void) {
    assert(sizeof s_frame == FB_CMD_BYTES);
    uint8_t buf[sizeof s_frame + 1] = {0};
    uint8_t* p = buf + 1;
    memcpy(p, s_frame, sizeof s_frame);
    fb_command_t cmd;
    assert(fb_command_decode(p, sizeof s_frame, &cmd));
    assert(cmd.boot_id == UINT64_C(0x89123456789abcde));
    assert(cmd.echo_us == UINT64_C(0x1020304050607080));
    assert(cmd.seq == UINT32_C(0x87654321) && cmd.op == FB_CMD_DRIVE);
    assert(cmd.vx == -300 && cmd.vy == 81 && cmd.wz == -1582);

    memset(&cmd, 0xa5, sizeof cmd);
    unsigned char saved[sizeof cmd];
    memcpy(saved, &cmd, sizeof cmd);
    assert(!fb_command_decode(NULL, sizeof s_frame, &cmd));
    assert(!fb_command_decode(p, sizeof s_frame, NULL));
    for (size_t n = 0; n < sizeof s_frame; ++n)
        assert(!fb_command_decode(p, n, &cmd));
    memcpy(buf, s_frame, sizeof s_frame);
    assert(!fb_command_decode(buf, sizeof buf, &cmd));
    for (size_t i = 0; i < sizeof s_frame; ++i) {
        for (unsigned bit = 0; bit < 8; ++bit) {
            buf[i] ^= 1u << bit;
            assert(!fb_command_decode(buf, sizeof s_frame, &cmd));
            buf[i] ^= 1u << bit;
        }
    }
    /* Correct reference CRC over the same fields with an old magic. */
    buf[3] = '0';
    memcpy(buf + 32, "\x15\xbc\xa4\x76", 4);
    assert(!fb_command_decode(buf, sizeof s_frame, &cmd));
    assert(!memcmp(&cmd, saved, sizeof cmd));
}

/* Every semantic case carries its own valid reference CRC. */
static void verify(int16_t x, int16_t y, int16_t w, uint8_t op,
                   uint8_t reserved, uint32_t crc, bool valid) {
    uint8_t buf[sizeof s_frame];
    memcpy(buf, s_frame, sizeof buf);
    const uint16_t axes[] = {(uint16_t)x, (uint16_t)y, (uint16_t)w};
    for (size_t i = 0; i < 3; ++i) {
        buf[24 + 2 * i] = (uint8_t)axes[i];
        buf[25 + 2 * i] = (uint8_t)(axes[i] >> 8);
    }
    buf[30] = op;
    buf[31] = reserved;
    for (size_t i = 0; i < 4; ++i)
        buf[32 + i] = (uint8_t)(crc >> (8 * i));
    fb_command_t cmd = {0};
    assert(fb_command_decode(buf, sizeof buf, &cmd) == valid);
    if (valid)
        assert(cmd.vx == x && cmd.vy == y && cmd.wz == w && cmd.op == op);
    else
        assert(!cmd.boot_id && !cmd.seq && !cmd.op);
}

static void semantics(void) {
    assert(FB_CMD_ARM == 1 && FB_CMD_DRIVE == 2 && FB_CMD_STOP == 3);
    verify(0, 0, 0, 1, 0, 0x7902ed8f, true);
    verify(0, 0, 0, 2, 0, 0x522fbe4c, true);
    verify(0, 0, 0, 3, 0, 0x4b348f0d, true);
    verify(0, 0, 0, 0, 0, 0x6019dcce, false);
    verify(0, 0, 0, 4, 0, 0x047519ca, false);
    verify(0, 0, 0, 255, 0, 0xf33d21bc, false);
    verify(0, 0, 0, 2, 1, 0x25288eda, false);
    verify(1, 0, 0, 1, 0, 0xb5a8ed11, false);
    verify(0, -1, 0, 1, 0, 0x57a281cf, false);
    verify(0, 0, 1, 1, 0, 0xc1be8aea, false);
    verify(-1, 0, 0, 3, 0, 0xff49c3db, false);
    verify(0, 1, 0, 3, 0, 0x80685ca8, false);
    verify(0, 0, -1, 3, 0, 0x2ba9bd11, false);
    verify(311, 0, 1582, 2, 0, 0x3f304b23, true);
    verify(-311, 0, 0, 2, 0, 0x0387a3d4, true);
    verify(0, -311, -1582, 2, 0, 0xa5842641, true);
    verify(0, 311, 0, 2, 0, 0x7630a0e9, true);
    verify(311, 1, 0, 2, 0, 0xb00c3c39, false);
    verify(-300, 82, -1582, 2, 0, 0x9337179f, false);
    verify(0, 312, 0, 2, 0, 0x8766123c, false);
    verify(-312, 0, 0, 2, 0, 0xcf2da34a, false);
    verify(INT16_MIN, INT16_MIN, 0, 2, 0, 0x6bdfe42c, false);
    verify(INT16_MAX, INT16_MAX, 0, 2, 0, 0xf102c4ba, false);
    verify(0, 0, 1583, 2, 0, 0xaef37d96, false);
    verify(0, 0, -1583, 2, 0, 0x76d228ef, false);
    verify(0, 0, INT16_MIN, 2, 0, 0xb31aa5cc, false);
}

static void freshness(void) {
    fb_command_t cmd = {
        .boot_id = 9, .echo_us = 1, .seq = 10, .op = FB_CMD_DRIVE};
    assert(FB_CMD_TTL_US == 200000);
    assert(fb_command_fresh(&cmd, 9, 1, 10, 0));
    assert(fb_command_fresh(&cmd, 9, 200000, 30, 9));
    assert(!fb_command_fresh(&cmd, 9, 200001, 10, 0));
    assert(!fb_command_fresh(&cmd, 9, 1, 31, 0));
    assert(!fb_command_fresh(&cmd, 9, 1, 9, 0));
    assert(!fb_command_fresh(&cmd, 9, 1, 10, 10));
    assert(!fb_command_fresh(&cmd, 9, 1, 10, 11));
    assert(!fb_command_fresh(&cmd, 9, 0, 10, 0));
    assert(!fb_command_fresh(&cmd, 8, 1, 10, 0));
    assert(!fb_command_fresh(NULL, 9, 1, 10, 0));
    cmd.boot_id = 0;
    assert(!fb_command_fresh(&cmd, 0, 1, 10, 0));
    cmd.boot_id = 9;
    cmd.echo_us = 0;
    assert(!fb_command_fresh(&cmd, 9, 1, 10, 0));
    cmd.echo_us = UINT64_MAX;
    cmd.seq = 0;
    assert(!fb_command_fresh(&cmd, 9, UINT64_MAX, 1, 0));
    cmd.seq = UINT32_MAX;
    assert(fb_command_fresh(&cmd, 9, UINT64_MAX, UINT32_MAX, UINT32_MAX - 1));
    assert(!fb_command_fresh(&cmd, 9, UINT64_MAX, 1, 0));
    assert(!fb_command_fresh(&cmd, 9, 1, UINT32_MAX, 0));
    cmd.seq = 1;
    assert(!fb_command_fresh(&cmd, 9, UINT64_MAX, 1, UINT32_MAX));
}

int main(void) {
    framing();
    semantics();
    freshness();
    puts("PASS FBV1 framing, signed limits and echo freshness");
    return 0;
}
