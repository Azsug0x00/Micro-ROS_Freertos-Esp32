#pragma once
// ================================================================
//  Quadrature Encoder Driver (Header)
//  ---------------------------------------------------------------
//  This header declares the public interface for a minimal,
//  interrupt-based quadrature encoder driver for the ESP32.
//
//  Functions provided:
//    • encoder_init()       → Configure GPIO pins and attach ISR
//    • encoder_get_count()  → Read current encoder count value
//    • encoder_reset_count()→ Reset the encoder count to zero
//
//  The implementation uses GPIO interrupts on Channel A to detect
//  both rising and falling edges, and reads Channel B to determine
//  rotation direction.
//
//  See encoder_driver.c for full documentation.
// ================================================================

#include <stdint.h>

// Allow this header to be safely included in C++ programs
#ifdef __cplusplus
extern "C" {
#endif

// ------------------------------------------------------------
// Initialize the quadrature encoder driver.
//
// This configures:
//   - Channel A as input with ANYEDGE interrupt
//   - Channel B as input without interrupt
//   - Installs ISR service and attaches encoder ISR
//
// Must be called once before using other functions.
// ------------------------------------------------------------
void encoder_init(void);

// ------------------------------------------------------------
// Retrieve the current encoder count.
//
// Returns the internally maintained count value, which is
// updated inside the interrupt service routine. The count may
// represent raw ticks or a clamped range (e.g., 0–180), depending
// on the implementation in encoder_driver.c.
// ------------------------------------------------------------
int32_t encoder_get_count(void);

// ------------------------------------------------------------
// Reset the encoder count back to zero.
//
// Useful when re-homing or re-initializing joint or actuator
// position in a robotic system.
// ------------------------------------------------------------
void encoder_reset_count(void);


// End extern "C" for C++ compatibility
#ifdef __cplusplus
}
#endif
