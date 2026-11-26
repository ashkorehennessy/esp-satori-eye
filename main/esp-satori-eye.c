#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "esp_chip_info.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_camera.h"
#include <string.h>
#include "context.h"
#include "camera.h"
#include "wifi.h"
#include "web_server.h"
#include "ai.h"
#include "servo.h"
#include "tracking.h"
#define TAG "app_main"
void start_benchmark(void);
void app_main(void)
{
    context_init();
    CTX()->task_main = xTaskGetCurrentTaskHandle();
    const esp_partition_t *running = esp_ota_get_running_partition();
    const char *slot_char = running->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_0 ? "A" : "B";
    ESP_LOGI(TAG, "Current Slot     : %s (%s)", slot_char, running->label);
    ESP_LOGI(TAG, "Address Offset   : 0x%06x", (unsigned int)running->address);
    esp_err_t err = camera_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "System Halted");
        return;
    }
    ai_preload_model();
    wifi_init_softap();
    start_webserver();
    servo_init();
    tracking_init();
    start_ai();
#ifdef ENABLE_CPU_BENCHMARK
    start_benchmark();
#endif
    ESP_LOGI(TAG, "Internal RAM free after all init: total=%u B, largest=%u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    ESP_LOGI(TAG, "System Ready! Connect to WiFi 'Satori-Eye' and visit http://192.168.4.1");
    while (!CTX()->flags.ota_in_progress) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) { vTaskDelay(1); continue; }

        // 共享 JPEG 槽：始终更新最新帧供 AI 推理与 /api/snapshot 使用（零阻塞、零竞态）
        if (!CTX()->flags.ota_in_progress && fb->len > 0 && fb->len <= AI_JPG_BUF_SIZE) {
            if (xSemaphoreTake(CTX()->ai.jpg_mutex, 0) == pdTRUE) {
                memcpy(CTX()->ai.jpg_buf, fb->buf, fb->len);
                CTX()->ai.jpg_len = fb->len;
                xSemaphoreGive(CTX()->ai.jpg_mutex);
                if (CTX()->flags.ai_enabled) {
                    xSemaphoreGive(CTX()->ai.sem_frame);
                }
            }
        }

        // Web 分支：用 CTX()->mutex 保护连接标志与入队，杜绝断开瞬间残留 fb 泄漏
        bool frame_taken_by_web = false;

        if (!CTX()->flags.ota_in_progress && CTX()->flags.is_web_connected) {
            if (xSemaphoreTake(CTX()->mutex, 0) == pdTRUE) {
                if (!CTX()->flags.ota_in_progress && CTX()->flags.is_web_connected &&
                    xQueueSend(CTX()->q_camera_frame, &fb, 0) == pdTRUE) {
                    frame_taken_by_web = true;
                }
                xSemaphoreGive(CTX()->mutex);
            }
        }

        // 只有当 Web 没拿走 fb 时才回收
        if (!frame_taken_by_web) {
            esp_camera_fb_return(fb);
        }

        // 快速追踪：每帧用预测位置跑 PID → 舵机（~30 FPS）
        tracking_predict();

        // 喂狗
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    ESP_LOGI(TAG, "Main capture loop stopped for OTA");
    CTX()->task_main = NULL;
}

