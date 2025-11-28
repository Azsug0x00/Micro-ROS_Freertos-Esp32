#include "encoder_driver.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"

// ===============================
//  Hardware Pin Configuration
// ===============================
// These GPIOs correspond to the two quadrature encoder outputs.
// GPIO34 and GPIO35 are INPUT-ONLY pins on the ESP32, which makes
// them well-suited for encoder inputs.
#define ENCODER_A_GPIO 34   // Encoder Channel A (interrupt-driven)
#define ENCODER_B_GPIO 35   // Encoder Channel B (direction reference)

// Global counter storing encoder position.
// Marked as volatile because it is modified inside an ISR.
static volatile int32_t encoder_count = 0;

static const char *TAG = "ENCODER";


// =====================================================
//  Quadrature Encoder Interrupt Service Routine (ISR)
// =====================================================
//
// This ISR is executed every time a change occurs on
// the A channel (rising *or* falling edge), depending on
// how the interrupt is configured.
//
// Basic quadrature decoding rule used here:
//   - Read both A and B at the moment of the interrupt.
//   - If A == B → direction is forward   (count++)
//   - If A != B → direction is backward (count--)
//
// NOTE:
// This is a simplified decoding method. It yields a
// resolution of 2 steps per full quadrature cycle.
// For many applications this is sufficient and efficient.
//
// A hard clamp is applied to restrict the encoder value
// between 0 and 180 (e.g., if used directly for a servo-like joint).
// Remove the clamp if you want full-range tick accumulation.
//
static void IRAM_ATTR encoder_isr(void *arg)
{
    // Read instantaneous logic levels of channel A and B
    int a = gpio_get_level(ENCODER_A_GPIO);
    int b = gpio_get_level(ENCODER_B_GPIO);

    // Determine direction of rotation
    if (a == b)
        encoder_count++;     // Forward direction
    else
        encoder_count--;     // Reverse direction

    // Clamp the value between 0 and 180 to prevent overflow.
    // (Useful if controlling a 0–180 degree joint.)
    if (encoder_count >= 180)
        encoder_count = 180;

    if (encoder_count <= 0)
        encoder_count = 0;
}


// ===============================
//       Encoder Initialization
// ===============================
//
// This function configures the GPIO pins and installs
// the interrupt handler for channel A.
//
// Steps:
// 1. Configure Channel A as input with ANYEDGE interrupt.
// 2. Configure Channel B as a simple input (no interrupt).
// 3. Install ISR service.
// 4. Attach encoder_isr() to Channel A.
// 5. Reset counter.
//
void encoder_init(void)
{
    gpio_config_t io = {0};

    // --- Configure Channel A (with interrupt) ---
    io.intr_type = GPIO_INTR_ANYEDGE;      // Trigger on both rising & falling edges
    io.mode = GPIO_MODE_INPUT;             // Input mode
    io.pull_up_en = GPIO_PULLUP_ENABLE;    // Use internal pull-up resistor
    io.pin_bit_mask = 1ULL << ENCODER_A_GPIO;
    gpio_config(&io);

    // --- Configure Channel B (no interrupt needed) ---
    io.intr_type = GPIO_INTR_DISABLE;      // No interrupt
    io.pin_bit_mask = 1ULL << ENCODER_B_GPIO;
    gpio_config(&io);

    // Install the global ISR service (once per program)
    gpio_install_isr_service(0);

    // Attach our ISR handler to Channel A pin
    gpio_isr_handler_add(ENCODER_A_GPIO, encoder_isr, NULL);

    // Reset encoder count
    encoder_count = 0;

    ESP_LOGI(TAG, "Quadrature encoder initialized on GPIO A=%d, B=%d",
             ENCODER_A_GPIO, ENCODER_B_GPIO);
}


// ===================================
//      Read Encoder Current Count
// ===================================
//
// Returns the current encoder count.
// No critical section needed because atomic 32-bit read is safe
// on ESP32 if ISR only writes.
//
int32_t encoder_get_count(void)
{
    return encoder_count;
}


// ===================================
//          Reset Encoder Count
// ===================================
//
// Resets the encoder counter back to zero.
// Useful when re-homing or initializing joint position.
//
void encoder_reset_count(void)
{
    encoder_count = 0;
}
