/**
 * \file command.h
 * \brief Stateless decoding of a single FBV1 serial velocity command.
 */
#ifndef FISHBOT_COMMAND_H
#define FISHBOT_COMMAND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    FB_CMD_ARM = 1,
    FB_CMD_DRIVE = 2,
    FB_CMD_STOP = 3,
    FB_CMD_BYTES = 36,
    FB_CMD_TTL_US = 200000
};

/** \brief Echo the device boot, sample end in us and control cycle. */
typedef struct {
    uint64_t boot_id, echo_us;
    uint32_t seq;
    int16_t vx, vy, wz; /* mm/s, mm/s, mrad/s in body coordinates. */
    uint8_t op;
} fb_command_t;

/**
 * \brief Check framing, CRC, opcode and velocity limits, without I/O.
 * \param[in] frame Borrowed bytes, no alignment required.
 * \param[in] length Exactly FB_CMD_BYTES, including the trailing CRC.
 * \param[out] out Caller-owned exclusive result, unchanged on failure.
 * \return False for null arguments or an invalid frame. Reentrant.
 * Identity and age checks are separate so a stop can take priority.
 */
bool fb_command_decode(const uint8_t* frame, size_t length, fb_command_t* out);

/**
 * \brief Validate the echo without changing the receiver's sequence.
 * \param[in] cmd Borrowed, successfully decoded command. Reentrant.
 * \param[in] boot_id Nonzero identifier of the current boot.
 * \param[in] now Device monotonic time in microseconds.
 * \param[in] cycle Latest control cycle of this boot.
 * \param[in] last_seq Last consumed cycle, initially zero.
 * \return False on missing, mismatched, future, expired or replayed input.
 */
bool fb_command_fresh(const fb_command_t* cmd, uint64_t boot_id, uint64_t now,
                      uint32_t cycle, uint32_t last_seq);

#ifdef __cplusplus
}
#endif
#endif
