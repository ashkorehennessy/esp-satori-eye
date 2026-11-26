#include "context.h"
#include <esp_camera.h>
#include "esp_log.h"
#include "ai.h"

context_t g_app_ctx = {0};

void context_init(void) {
    g_app_ctx.q_camera_frame = xQueueCreate(1, sizeof(camera_fb_t *));

    g_app_ctx.ai.jpg_buf = heap_caps_malloc(AI_JPG_BUF_SIZE, MALLOC_CAP_SPIRAM);
    g_app_ctx.ai.jpg_len = 0;
    g_app_ctx.ai.jpg_mutex = xSemaphoreCreateMutex();
    g_app_ctx.ai.sem_frame = xSemaphoreCreateBinary();
    if (!g_app_ctx.ai.jpg_buf || !g_app_ctx.ai.jpg_mutex || !g_app_ctx.ai.sem_frame) {
        ESP_LOGE("CTX", "CRITICAL: Failed to initialize AI frame handoff resources!");
    }

    g_app_ctx.flags.is_web_connected = false;
    g_app_ctx.flags.is_bench_running = false;
    g_app_ctx.flags.ai_enabled = true;
    g_app_ctx.flags.tracking_enabled = true;
    g_app_ctx.flags.ota_in_progress = false;

    // 舵机初始位置：居中
    g_app_ctx.servo.x = 90;
    g_app_ctx.servo.y = 90;
    g_app_ctx.servo.eyelid = 90;

    // 检测结果清零
    g_app_ctx.detections.count = 0;
    g_app_ctx.detections.timestamp = 0;

    g_app_ctx.mutex = xSemaphoreCreateMutex();

    ESP_LOGI("CTX", "System Context Initialized");
}
