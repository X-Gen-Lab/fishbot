/**
 * \file diagnostics_test.h
 * \brief Shared checks for the single simulated scheduler and UART sink.
 */
#ifndef FISHBOT_DIAGNOSTICS_TEST_H
#define FISHBOT_DIAGNOSTICS_TEST_H

#include <stdbool.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/** \brief Fail if this thread holds any simulated critical section. */
void fb_test_unlocked(void);

/** \brief Only diagnostics may emit frames. Also checks lock ownership. */
void fb_test_diagnostic_context(void);

/** \brief Simulate elapsed UART time in us while CPU1 keeps running. */
void fb_test_block(unsigned us);

/** \brief Emit only encoded frames to stdout in end-to-end mode. */
void fb_test_output(const char* scenario, bool frames);

/** \brief Check the legacy text group alongside structured output. */
void fb_test_line(const char* format);

/** \brief Capture a single UART write, with optional delay or short write. */
size_t fb_test_write(const void* data, size_t size, size_t count, FILE* stream);

/** \brief Check all scheduled frames and text for the elapsed window. */
void fb_test_schedule(bool streaming, bool active);

/** \brief Check independent recovery domains and bounded event storage. */
void fb_test_off_events(bool overflow);

/** \brief Verify short sensor errors independent of the UART cadence. */
void fb_test_sensor_events(void);

#ifdef __cplusplus
}
#endif
#endif
