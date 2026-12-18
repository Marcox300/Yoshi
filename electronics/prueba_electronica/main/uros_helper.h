#ifndef UROS_HELPER_H
#define UROS_HELPER_H

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microros/discovery.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/string.h>

#define UROS_LOG_MAX_LEN    240
#define UROS_LOG_QUEUE_LEN  12
#define UROS_CMD_MAX_LEN    128
#define UROS_STATUS_LED_PIN GPIO_NUM_12

typedef void (*uros_cmd_cb_t)(const char *cmd);
typedef void (*uros_twist_cb_t)(float linear_x, float angular_z);
typedef void (*uros_twist3_cb_t)(float linear_x, float angular_z, float linear_z);
typedef void (*uros_conn_cb_t)(bool connected);
typedef rcl_ret_t (*uros_pub2_init_fn_t)(rcl_node_t *node, rcl_publisher_t *pub);
typedef rcl_ret_t (*uros_pub2_tick_fn_t)(rcl_publisher_t *pub);

typedef struct {
    const char *node_name;
    uros_cmd_cb_t cmd_cb;              // Suscripcion opcional 1: /prueba/cmd (std_msgs/String)
    const char *twist_topic;           // Nombre del topic Twist (por defecto "cmd_vel")
    uros_twist_cb_t twist_cb;          // Suscripcion opcional 2: /cmd_vel (2 ejes: linear.x, angular.z)
    uros_twist3_cb_t twist3_cb;        // Alternativa /cmd_vel con 3 ejes (+ linear.z para 3er motor DC)
    uros_conn_cb_t conn_cb;            // Callback opcional al conectar/desconectar del agente
    uros_pub2_init_fn_t pub2_init_fn;  // Segundo publisher opcional (max 2 pubs y 2 subs en libmicroros.a)
    uros_pub2_tick_fn_t pub2_tick_fn;
    uint32_t pub2_period_ms;
} uros_helper_cfg_t;

typedef struct {
    char text[UROS_LOG_MAX_LEN];
} uros_log_item_t;

typedef struct {
    float linear_x;
    float angular_z;
    float linear_z;
} uros_twist_item_t;

static QueueHandle_t s_uros_log_q = NULL;
static QueueHandle_t s_uros_cmd_q = NULL;
static QueueHandle_t s_uros_twist_q = NULL;
static uros_helper_cfg_t s_uros_cfg = {0};
static volatile bool s_uros_connected = false;

static char s_recv_cmd_buf[UROS_CMD_MAX_LEN];
static std_msgs__msg__String s_recv_cmd_msg;
static geometry_msgs__msg__Twist s_recv_twist_msg;

static inline bool uros_is_connected(void)
{
    return s_uros_connected;
}

// Imprime por ESP_LOGI (por si hay USB) y encola para publicar en /prueba/log (por Wi-Fi)
static inline void uros_logf(const char *tag, const char *fmt, ...)
{
    uros_log_item_t item;
    va_list args;
    va_start(args, fmt);
    vsnprintf(item.text, sizeof(item.text), fmt, args);
    va_end(args);

    ESP_LOGI(tag, "%s", item.text);

    if (s_uros_log_q != NULL) {
        if (xQueueSend(s_uros_log_q, &item, 0) != pdTRUE) {
            uros_log_item_t dropped;
            xQueueReceive(s_uros_log_q, &dropped, 0);
            xQueueSend(s_uros_log_q, &item, 0);
        }
    }
}

static void uros_internal_sub_cb(const void *msgin)
{
    const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;
    if (msg == NULL || msg->data.data == NULL || msg->data.size == 0) {
        return;
    }
    char cmd[UROS_CMD_MAX_LEN];
    size_t n = msg->data.size;
    if (n >= sizeof(cmd)) n = sizeof(cmd) - 1;
    memcpy(cmd, msg->data.data, n);
    cmd[n] = '\0';

    if (s_uros_cmd_q != NULL) {
        xQueueSend(s_uros_cmd_q, cmd, 0);
    }
}

static void uros_internal_twist_cb(const void *msgin)
{
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    if (msg == NULL) {
        return;
    }
    uros_twist_item_t item = {
        .linear_x  = (float)msg->linear.x,
        .angular_z = (float)msg->angular.z,
        .linear_z  = (float)msg->linear.z,
    };
    if (s_uros_twist_q != NULL) {
        xQueueOverwrite(s_uros_twist_q, &item);
    }
}

static void uros_cmd_dispatch_task(void *arg)
{
    (void)arg;
    char cmd[UROS_CMD_MAX_LEN];
    while (1) {
        if (xQueueReceive(s_uros_cmd_q, cmd, portMAX_DELAY) == pdTRUE) {
            if (s_uros_cfg.cmd_cb != NULL) {
                s_uros_cfg.cmd_cb(cmd);
            }
        }
    }
}

static void uros_twist_dispatch_task(void *arg)
{
    (void)arg;
    uros_twist_item_t item;
    while (1) {
        if (xQueueReceive(s_uros_twist_q, &item, portMAX_DELAY) == pdTRUE) {
            if (s_uros_cfg.twist3_cb != NULL) {
                s_uros_cfg.twist3_cb(item.linear_x, item.angular_z, item.linear_z);
            } else if (s_uros_cfg.twist_cb != NULL) {
                s_uros_cfg.twist_cb(item.linear_x, item.angular_z);
            }
        }
    }
}

static void uros_worker_task(void *arg)
{
    (void)arg;
    const char *TAG = "uros";
    rcl_ret_t rc_unused;

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << UROS_STATUS_LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_cfg);
    gpio_set_level(UROS_STATUS_LED_PIN, 0);

    bool led_blink = false;

    while (1) {
        rcl_allocator_t alloc = rcl_get_default_allocator();
        rcl_init_options_t init_opt = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&init_opt, alloc) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rmw_init_options_t *rmw_opt = rcl_init_options_get_rmw_init_options(&init_opt);
        rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_opt);

        bool agent_found = (rmw_uros_ping_agent_options(400, 1, rmw_opt) == RMW_RET_OK);
        if (!agent_found) {
            // Si la IP del PC cambio por DHCP en Robotech, autodescubrir el agente en la red
            rc_unused = rcl_init_options_fini(&init_opt);
            init_opt = rcl_get_zero_initialized_init_options();
            if (rcl_init_options_init(&init_opt, alloc) == RCL_RET_OK) {
                rmw_opt = rcl_init_options_get_rmw_init_options(&init_opt);
                if (rmw_uros_discover_agent(rmw_opt) == RMW_RET_OK) {
                    ESP_LOGI(TAG, "Agente micro-ROS autodescubierto en la red Wi-Fi");
                    agent_found = true;
                }
            }
        }

        if (!agent_found) {
            led_blink = !led_blink;
            gpio_set_level(UROS_STATUS_LED_PIN, led_blink ? 1 : 0);
            rc_unused = rcl_init_options_fini(&init_opt);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rclc_support_t support;
        memset(&support, 0, sizeof(support));
        if (rclc_support_init_with_options(&support, 0, NULL, &init_opt, &alloc) != RCL_RET_OK) {
            rc_unused = rcl_init_options_fini(&init_opt);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rcl_node_t node = rcl_get_zero_initialized_node();
        const char *nname = (s_uros_cfg.node_name != NULL) ? s_uros_cfg.node_name : "prueba_esp32";
        if (rclc_node_init_default(&node, nname, "", &support) != RCL_RET_OK) {
            rclc_support_fini(&support);
            rc_unused = rcl_init_options_fini(&init_opt);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rcl_publisher_t log_pub = rcl_get_zero_initialized_publisher();
        if (rclc_publisher_init_default(
                &log_pub,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                "prueba/log") != RCL_RET_OK) {
            rc_unused = rcl_node_fini(&node);
            rclc_support_fini(&support);
            rc_unused = rcl_init_options_fini(&init_opt);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        bool has_pub2 = false;
        rcl_publisher_t pub2 = rcl_get_zero_initialized_publisher();
        if (s_uros_cfg.pub2_init_fn != NULL) {
            if (s_uros_cfg.pub2_init_fn(&node, &pub2) == RCL_RET_OK) {
                has_pub2 = true;
            } else {
                ESP_LOGW(TAG, "No se pudo crear el segundo publisher");
            }
        }

        bool has_cmd_sub = false;
        bool has_twist_sub = false;
        bool has_executor = false;
        rcl_subscription_t cmd_sub = rcl_get_zero_initialized_subscription();
        rcl_subscription_t twist_sub = rcl_get_zero_initialized_subscription();
        rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();

        unsigned int num_handles = 0;
        bool want_twist = (s_uros_cfg.twist_cb != NULL) || (s_uros_cfg.twist3_cb != NULL);
        if (s_uros_cfg.cmd_cb != NULL) num_handles++;
        if (want_twist) num_handles++;

        if (num_handles > 0) {
            if (rclc_executor_init(&executor, &support.context, num_handles, &alloc) == RCL_RET_OK) {
                has_executor = true;

                if (s_uros_cfg.cmd_cb != NULL) {
                    s_recv_cmd_msg.data.data = s_recv_cmd_buf;
                    s_recv_cmd_msg.data.size = 0;
                    s_recv_cmd_msg.data.capacity = sizeof(s_recv_cmd_buf);

                    if (rclc_subscription_init_default(
                            &cmd_sub,
                            &node,
                            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                            "prueba/cmd") == RCL_RET_OK) {
                        if (rclc_executor_add_subscription(
                                &executor, &cmd_sub, &s_recv_cmd_msg, &uros_internal_sub_cb, ON_NEW_DATA) == RCL_RET_OK) {
                            has_cmd_sub = true;
                        } else {
                            rc_unused = rcl_subscription_fini(&cmd_sub, &node);
                        }
                    }
                }

                if (want_twist) {
                    memset(&s_recv_twist_msg, 0, sizeof(s_recv_twist_msg));
                    const char *ttopic = (s_uros_cfg.twist_topic != NULL) ? s_uros_cfg.twist_topic : "cmd_vel";
                    if (rclc_subscription_init_default(
                            &twist_sub,
                            &node,
                            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                            ttopic) == RCL_RET_OK) {
                        if (rclc_executor_add_subscription(
                                &executor, &twist_sub, &s_recv_twist_msg, &uros_internal_twist_cb, ON_NEW_DATA) == RCL_RET_OK) {
                            has_twist_sub = true;
                        } else {
                            rc_unused = rcl_subscription_fini(&twist_sub, &node);
                        }
                    } else {
                        ESP_LOGW(TAG, "No se pudo crear suscripcion Twist en /%s", ttopic);
                    }
                }
            }
        }

        rmw_uros_sync_session(500);
        s_uros_connected = true;
        gpio_set_level(UROS_STATUS_LED_PIN, 1);
        ESP_LOGI(TAG, "Conectado al agente micro-ROS (nodo /%s)", nname);
        if (s_uros_cfg.conn_cb != NULL) {
            s_uros_cfg.conn_cb(true);
        }

        // Enviar mensaje de bienvenida por /prueba/log
        {
            char hello[128];
            snprintf(hello, sizeof(hello), "[CONECTADO] ESP32 (%s) lista en micro-ROS", nname);
            std_msgs__msg__String msg;
            msg.data.data = hello;
            msg.data.size = strlen(hello);
            msg.data.capacity = sizeof(hello);
            rc_unused = rcl_publish(&log_pub, &msg, NULL);
        }

        uint32_t loop_ms = 20;
        uint32_t elapsed_pub2_ms = 0;
        uint32_t ping_ticks = 0;
        int fail_cnt = 0;

        while (1) {
            if (has_executor && (has_cmd_sub || has_twist_sub)) {
                if (has_cmd_sub) {
                    s_recv_cmd_msg.data.size = 0;
                }
                (void)rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
            }

            // Vaciar cola de logs hacia /prueba/log
            uros_log_item_t item;
            int drained = 0;
            while (drained < 4 && xQueueReceive(s_uros_log_q, &item, 0) == pdTRUE) {
                std_msgs__msg__String msg;
                msg.data.data = item.text;
                msg.data.size = strlen(item.text);
                msg.data.capacity = sizeof(item.text);
                if (rcl_publish(&log_pub, &msg, NULL) != RCL_RET_OK) {
                    fail_cnt++;
                } else {
                    fail_cnt = 0;
                }
                drained++;
            }

            // Segundo publisher periodico
            if (has_pub2 && s_uros_cfg.pub2_tick_fn != NULL && s_uros_cfg.pub2_period_ms > 0) {
                elapsed_pub2_ms += loop_ms;
                if (elapsed_pub2_ms >= s_uros_cfg.pub2_period_ms) {
                    elapsed_pub2_ms = 0;
                    if (s_uros_cfg.pub2_tick_fn(&pub2) != RCL_RET_OK) {
                        fail_cnt++;
                    } else {
                        fail_cnt = 0;
                    }
                }
            }

            ping_ticks++;
            if (ping_ticks >= 100) { // cada ~2 s
                ping_ticks = 0;
                if (rmw_uros_ping_agent(150, 1) != RMW_RET_OK) {
                    fail_cnt = 10;
                }
            }

            if (fail_cnt >= 6) {
                ESP_LOGW(TAG, "Agente micro-ROS desconectado, reconectando...");
                break;
            }

            vTaskDelay(pdMS_TO_TICKS(loop_ms));
        }

        s_uros_connected = false;
        gpio_set_level(UROS_STATUS_LED_PIN, 0);
        if (s_uros_cfg.conn_cb != NULL) {
            s_uros_cfg.conn_cb(false);
        }

        if (has_executor) {
            (void)rclc_executor_fini(&executor);
        }
        if (has_twist_sub) {
            rc_unused = rcl_subscription_fini(&twist_sub, &node);
        }
        if (has_cmd_sub) {
            rc_unused = rcl_subscription_fini(&cmd_sub, &node);
        }
        if (has_pub2) {
            rc_unused = rcl_publisher_fini(&pub2, &node);
        }
        rc_unused = rcl_publisher_fini(&log_pub, &node);
        rc_unused = rcl_node_fini(&node);
        (void)rclc_support_fini(&support);
        rc_unused = rcl_init_options_fini(&init_opt);
        (void)rc_unused;

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static inline void uros_helper_start(const uros_helper_cfg_t *cfg)
{
    if (cfg != NULL) {
        s_uros_cfg = *cfg;
    }
    s_uros_log_q = xQueueCreate(UROS_LOG_QUEUE_LEN, sizeof(uros_log_item_t));
    if (s_uros_cfg.cmd_cb != NULL) {
        s_uros_cmd_q = xQueueCreate(6, UROS_CMD_MAX_LEN);
        xTaskCreate(uros_cmd_dispatch_task, "uros_cmd", 4096, NULL, 5, NULL);
    }
    if (s_uros_cfg.twist_cb != NULL || s_uros_cfg.twist3_cb != NULL) {
        s_uros_twist_q = xQueueCreate(1, sizeof(uros_twist_item_t));
        xTaskCreate(uros_twist_dispatch_task, "uros_twist", 4096, NULL, 6, NULL);
    }

#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

    xTaskCreate(
        uros_worker_task,
        "uros_task",
        CONFIG_MICRO_ROS_APP_STACK,
        NULL,
        CONFIG_MICRO_ROS_APP_TASK_PRIO,
        NULL);
}

#endif // UROS_HELPER_H
