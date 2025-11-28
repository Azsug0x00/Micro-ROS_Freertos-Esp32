
// snp-00128 Encoder Demo Application
// ---------------------------------------------------------------
// This application demonstrates reading a quadrature encoder
// using GPIO interrupts on an ESP32, and publishing the encoder
// count as a std_msgs/msg/Float64 message via micro-ROS.
// It is intended to be used with a physical rotary
// encoder connected to the specified GPIO pins.
// Required hardware setup:
//   - Connect a quadrature encoder to GPIO34 (Channel A) and
//     GPIO35 (Channel B) of the ESP32.
//   - Ensure proper power and ground connections for the encoder.
// The application initializes the encoder driver, sets up
// micro-ROS, and enters a loop where it reads the encoder count
// and publishes it at regular intervals.
// ---------------------------------------------------------------

#include <stdio.h>
#include <unistd.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <std_msgs/msg/float64.h>

#include <rclc/rclc.h>
#include <rclc/executor.h>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

#include "encoder_driver.h"

// ===============================================================
//  Error-checking macros for micro-ROS RCL/RCLC calls
// ---------------------------------------------------------------
//  RCCHECK(fn):
//    - Executes fn (expected to return rcl_ret_t).
//    - If result != RCL_RET_OK, prints error and aborts the task.
//
//  RCSOFTCHECK(fn):
//    - Same as above, but only prints the error and continues.
// ===============================================================
#define RCCHECK(fn) { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { \
    printf("Failed status on line %d: %d. Aborting.\n", __LINE__, (int)temp_rc); \
    vTaskDelete(NULL); \
  } \
}

#define RCSOFTCHECK(fn) { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { \
    printf("Failed status on line %d: %d. Continuing.\n", __LINE__, (int)temp_rc); \
  } \
}

// ===============================================================
//  Global micro-ROS publisher and message instances
// ---------------------------------------------------------------
//  encoder_pub:
//    - Publishes std_msgs/msg/Float64 messages.
//
//  encoder_msg:
//    - Holds the current encoder value (converted to double).
// ===============================================================
rcl_publisher_t encoder_pub;
std_msgs__msg__Float64 encoder_msg;


// ===============================================================
//  appMain - micro-ROS application entry point (FreeRTOS task)
// ---------------------------------------------------------------
//  This function:
//    1. Initializes the encoder hardware driver.
//    2. Initializes micro-ROS support, node, and publisher.
//    3. Enters an infinite loop where it:
//       - Reads the encoder count from encoder_driver.
//       - Publishes it as a std_msgs/Float64.
//       - Calls the executor (if any handles are added later).
//       - Sleeps for 100 ms.
// ===============================================================
void appMain(void * arg)
{
  // ----------------------------
  //  micro-ROS setup
  // ----------------------------
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rclc_support_t support;

  // Initialize hardware encoder driver (GPIO + ISR)
  encoder_init();

  // Initialize micro-ROS support (context, options, etc.)
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // ----------------------------
  //  Create micro-ROS node
  // ----------------------------
  rcl_node_t node;
  RCCHECK(rclc_node_init_default(
      &node,
      "encoder_publisher_node",  // Node name
      "",
      &support));

  // ----------------------------
  //  Create encoder publisher
  // ----------------------------
  // Topic: /encoder_count
  // Type:  std_msgs/msg/Float64
  //
  // NOTE:
  // If you want to drive a Gazebo joint directly via ros_gz_bridge,
  // you can change the topic name to "/joint1/cmd_pos" (for example)
  // to match your bridge configuration.
  RCCHECK(rclc_publisher_init_default(
      &encoder_pub,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64),
      "/encoder_count"));

  // ----------------------------
  //  Create executor
  // ----------------------------
  // Currently, we do not add any timers or subscriptions, so the
  // number_of_handles is set to 0. This is still useful if you plan
  // to extend the node later (e.g., add subscribers or timers).
  rclc_executor_t executor;
  RCCHECK(rclc_executor_init(
      &executor,
      &support.context,
      0,            // number_of_handles (0 because we have no timers/subs yet)
      &allocator));

  // ----------------------------
  //  Main loop
  // ----------------------------
  while (1) {
    // Read the current encoder count (int32_t) from the driver
    int32_t count = encoder_get_count();

    // Convert to double and publish as Float64
    encoder_msg.data = (double)count;
    RCSOFTCHECK(rcl_publish(&encoder_pub, &encoder_msg, NULL));

    // Spin the executor to process callbacks (none for now, but safe)
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));

    // Sleep for 100 ms
    // You can use vTaskDelay(pdMS_TO_TICKS(100)) instead of usleep on ESP32.
    usleep(100000);
  }

  // -------------------------------------------------------------
  // Resource cleanup (normally never reached because of while(1))
  // -------------------------------------------------------------
  RCCHECK(rcl_publisher_fini(&encoder_pub, &node));
  RCCHECK(rcl_node_fini(&node));

  vTaskDelete(NULL);
}
