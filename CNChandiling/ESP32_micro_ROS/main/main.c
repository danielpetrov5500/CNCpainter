#include <stdbool.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "rcl/rcl.h"
#include "rclc/executor.h"
#include "rclc/rclc.h"
#include "rmw_microros/rmw_microros.h"
#include "std_msgs/msg/string.h"
#include "painter_motors.h"
#include "usb_transport.h"

#define PAINTER_DOMAIN 18
static const char *tag = "cnc_painter";
static rcl_publisher_t reply_pub;
static char request_buffer[PAINTER_FRAME_SIZE];
static char reply_buffer[PAINTER_FRAME_SIZE];
static char last_reply[PAINTER_FRAME_SIZE];
static std_msgs__msg__String inbound;

static void on_command(const void *message)
{
    const std_msgs__msg__String *command = message;
    if (command->data.size >= sizeof(request_buffer) || command->data.size < 18) {
        return;
    }
    request_buffer[command->data.size] = '\0';
    /* A repeated request ID must never execute a second MOVE. */
    if (last_reply[0] && memcmp(request_buffer, last_reply, 18) == 0) {
        strcpy(reply_buffer, last_reply);
    } else {
        painter_handle_frame(request_buffer, reply_buffer, sizeof(reply_buffer));
        if (reply_buffer[0] == '\0') {
            return;
        }
        strcpy(last_reply, reply_buffer);
    }
    std_msgs__msg__String response = {
        .data = { .data = reply_buffer, .size = strlen(reply_buffer), .capacity = sizeof(reply_buffer) },
    };
    if (rcl_publish(&reply_pub, &response, NULL) != RCL_RET_OK) {
        ESP_LOGW(tag, "Could not publish motor response");
    }
}

static void motor_session(rcl_init_options_t *options, rcl_allocator_t *allocator)
{
    rclc_support_t support;
    if (rclc_support_init_with_options(&support, 0, NULL, options, allocator) != RCL_RET_OK) {
        return;
    }
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t command_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    reply_pub = rcl_get_zero_initialized_publisher();

    bool node_ok = rclc_node_init_default(&node, "painter_esp32_motors", "", &support) == RCL_RET_OK;
    bool reply_ok = node_ok && rclc_publisher_init_default(&reply_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/painter_esp32_motor/reply") == RCL_RET_OK;
    bool sub_ok = reply_ok && rclc_subscription_init_default(&command_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/painter_esp32_motor/request") == RCL_RET_OK;
    bool exec_ok = sub_ok && rclc_executor_init(&executor, &support.context, 1, allocator) == RCL_RET_OK;
    inbound.data = (rosidl_runtime_c__String) {
        .data = request_buffer, .size = 0, .capacity = sizeof(request_buffer),
    };
    if (exec_ok && rclc_executor_add_subscription(&executor, &command_sub, &inbound, on_command, ON_NEW_DATA) == RCL_RET_OK) {
        ESP_LOGI(tag, "micro-ROS motor link ready");
        int64_t next_ping = esp_timer_get_time() + 1000000;
        for (;;) {
            rcl_ret_t result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
            if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT) {
                break;
            }
            if (esp_timer_get_time() >= next_ping) {
                if (rmw_uros_ping_agent(100, 1) != RCL_RET_OK) {
                    break;
                }
                next_ping = esp_timer_get_time() + 1000000;
            }
        }
    }
    rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
    if (exec_ok) { (void)rclc_executor_fini(&executor); }
    if (sub_ok) { (void)rcl_subscription_fini(&command_sub, &node); }
    if (reply_ok) { (void)rcl_publisher_fini(&reply_pub, &node); }
    if (node_ok) { (void)rcl_node_fini(&node); }
    (void)rclc_support_fini(&support);
}

void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    painter_motors_init();
    if (rmw_uros_set_custom_transport(false, NULL, painter_usb_open, painter_usb_close,
            painter_usb_write, painter_usb_read) != RMW_RET_OK) {
        ESP_LOGE(tag, "Could not initialize USB transport");
        return;
    }
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t options = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&options, allocator) != RCL_RET_OK
        || rcl_init_options_set_domain_id(&options, PAINTER_DOMAIN) != RCL_RET_OK) {
        ESP_LOGE(tag, "Could not initialize ROS domain %d", PAINTER_DOMAIN);
        return;
    }
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&options);
    if (rmw_uros_options_set_custom_transport(false, NULL, painter_usb_open, painter_usb_close,
            painter_usb_write, painter_usb_read, rmw_options) != RMW_RET_OK) {
        (void)rcl_init_options_fini(&options);
        return;
    }
    for (;;) {
        if (rmw_uros_ping_agent_options(200, 1, rmw_options) == RMW_RET_OK) {
            motor_session(&options, &allocator);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
