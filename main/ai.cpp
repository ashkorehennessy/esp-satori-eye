#include "ai.h"
#include "cat_detect.hpp"
#include "esp_jpeg_dec.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include <cstring>
#include "context.h"
#include "tracking.h"

static const char *TAG = "AI";
static CatDetect *s_detect = nullptr;

extern "C" void ai_preload_model(void) {
    if (!s_detect) {
        s_detect = new CatDetect(static_cast<CatDetect::model_type_t>(CONFIG_DEFAULT_CAT_DETECT_MODEL), false);
    }
}

extern "C" void start_ai(void) {
    xTaskCreatePinnedToCore(ai_inference_task, "AI_Task", 8192, NULL, 5, &CTX()->task_ai, 1);
}

static bool open_jpeg_decoder(jpeg_dec_handle_t *handle) {
    jpeg_dec_config_t cfg = {
        .output_type = JPEG_PIXEL_FORMAT_RGB565_LE,
        .scale = {.width = 0, .height = 0},
        .clipper = {.width = 0, .height = 0},
        .rotate = JPEG_ROTATE_0D,
        .block_enable = false,
    };
    if (jpeg_dec_open(&cfg, handle) != JPEG_ERR_OK) {
        ESP_LOGE(TAG, "Failed to open persistent JPEG decoder");
        *handle = nullptr;
        return false;
    }
    return true;
}

extern "C" void ai_inference_task(void *arg) {
    if (!s_detect) {
        s_detect = new CatDetect(static_cast<CatDetect::model_type_t>(CONFIG_DEFAULT_CAT_DETECT_MODEL), false);
    }
    auto *detect = s_detect;

    // Core 1 私有缓冲：零竞态、零撕裂、零重复 malloc/memcpy
    uint8_t *work_jpg_buf = static_cast<uint8_t *>(heap_caps_malloc(AI_JPG_BUF_SIZE, MALLOC_CAP_SPIRAM));
    uint8_t *work_rgb_buf = static_cast<uint8_t *>(heap_caps_aligned_alloc(16, AI_RGB565_SIZE, MALLOC_CAP_SPIRAM));
    if (!work_jpg_buf || !work_rgb_buf) {
        ESP_LOGE(TAG, "CRITICAL: Failed to allocate AI worker buffers!");
        if (work_jpg_buf) heap_caps_free(work_jpg_buf);
        if (work_rgb_buf) heap_caps_free(work_rgb_buf);
        CTX()->task_ai = NULL;
        vTaskDelete(NULL);
        return;
    }

    jpeg_dec_handle_t jpeg_dec = nullptr;
    open_jpeg_decoder(&jpeg_dec);

    ESP_LOGI(TAG, "Core 1 AI Task Started (RGB565_LE persistent decoder)");

    uint32_t frame_cnt = 0;

    while (!CTX()->flags.ota_in_progress) {
        // 等待最新一帧通知（若推理期间已有新帧，立即返回，零额外等待）
        if (xSemaphoreTake(CTX()->ai.sem_frame, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (CTX()->flags.ota_in_progress) {
            break;
        }
        if (!CTX()->flags.ai_enabled) {
            continue;
        }

        // 从共享槽拷出最新 JPEG（~6-10KB，< 0.15ms）
        size_t jpg_len = 0;
        if (xSemaphoreTake(CTX()->ai.jpg_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            jpg_len = CTX()->ai.jpg_len;
            if (jpg_len > 0 && jpg_len <= AI_JPG_BUF_SIZE) {
                memcpy(work_jpg_buf, CTX()->ai.jpg_buf, jpg_len);
            } else {
                jpg_len = 0;
            }
            xSemaphoreGive(CTX()->ai.jpg_mutex);
        }
        if (jpg_len == 0) {
            continue;
        }

        if (!jpeg_dec && !open_jpeg_decoder(&jpeg_dec)) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // 直接软解到 16 字节对齐的 RGB565LE 缓冲
        int64_t dec_start = esp_timer_get_time();
        jpeg_dec_io_t jpeg_io = {};
        jpeg_io.inbuf = work_jpg_buf;
        jpeg_io.inbuf_len = static_cast<int>(jpg_len);
        jpeg_io.outbuf = work_rgb_buf;

        jpeg_dec_header_info_t out_info = {};
        bool decode_ok = false;
        if (jpeg_dec_parse_header(jpeg_dec, &jpeg_io, &out_info) == JPEG_ERR_OK) {
            size_t need_bytes = static_cast<size_t>(out_info.width) * static_cast<size_t>(out_info.height) * 2;
            if (need_bytes <= AI_RGB565_SIZE && jpeg_dec_process(jpeg_dec, &jpeg_io) == JPEG_ERR_OK) {
                decode_ok = true;
            }
        }
        if (!decode_ok) {
            ESP_LOGW(TAG, "JPEG decode failed (len=%u), reopening decoder", static_cast<unsigned>(jpg_len));
            jpeg_dec_close(jpeg_dec);
            jpeg_dec = nullptr;
            open_jpeg_decoder(&jpeg_dec);
            continue;
        }
        int64_t start_time = esp_timer_get_time();

        // 构造 img_t 给模型（RGB565LE，比 RGB888 少 1/3 PSRAM 带宽）
        dl::image::img_t img;
        img.data = work_rgb_buf;
        img.width = out_info.width;
        img.height = out_info.height;
        img.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;

        // 推理
        auto &detect_results = detect->run(img);
        int64_t end_time = esp_timer_get_time();

        // 将检测结果写入 context，供 Web UI 读取
        int count = 0;
        for (const auto &res : detect_results) {
            if (count >= MAX_DETECTIONS) break;
            CTX()->detections.items[count].x1 = res.box[0];
            CTX()->detections.items[count].y1 = res.box[1];
            CTX()->detections.items[count].x2 = res.box[2];
            CTX()->detections.items[count].y2 = res.box[3];
            CTX()->detections.items[count].category = res.category;
            CTX()->detections.items[count].score = res.score;
            count++;
        }
        // 先写完所有 items 再更新 count，避免读取端看到不一致的状态
        CTX()->detections.count = count;
        CTX()->detections.timestamp = end_time;

        // 精简日志：每 20 帧（约 2 秒）打印一次耗时和检出概要，避免 115200 串口阻塞热路径
        if (++frame_cnt % 20 == 1) {
            if (count > 0) {
                const auto &d0 = CTX()->detections.items[0];
                ESP_LOGI(TAG, "Det(%d): Score:%.2f Box:[%d,%d,%d,%d] dec:%.1fms infer:%.1fms jpg:%uB",
                         count, d0.score, d0.x1, d0.y1, d0.x2, d0.y2,
                         (start_time - dec_start) / 1000.0f,
                         (end_time - start_time) / 1000.0f,
                         static_cast<unsigned>(jpg_len));
            } else {
                ESP_LOGI(TAG, "Det(0): dec:%.1fms infer:%.1fms jpg:%uB",
                         (start_time - dec_start) / 1000.0f,
                         (end_time - start_time) / 1000.0f,
                         static_cast<unsigned>(jpg_len));
            }
        }

        // 追踪：选择对角线最长的目标（最大/最近的脸）
        if (count > 0) {
            int best = 0;
            int best_diag2 = 0;
            for (int i = 0; i < count; i++) {
                int dx = CTX()->detections.items[i].x2 - CTX()->detections.items[i].x1;
                int dy = CTX()->detections.items[i].y2 - CTX()->detections.items[i].y1;
                int diag2 = dx * dx + dy * dy;
                if (diag2 > best_diag2) {
                    best_diag2 = diag2;
                    best = i;
                }
            }
            float cx = (float)(CTX()->detections.items[best].x1 + CTX()->detections.items[best].x2) / 2.0f;
            float cy = (float)(CTX()->detections.items[best].y1 + CTX()->detections.items[best].y2) / 2.0f;
            tracking_correct(cx, cy,
                CTX()->detections.items[best].x1, CTX()->detections.items[best].y1,
                CTX()->detections.items[best].x2, CTX()->detections.items[best].y2);
        } else {
            tracking_target_lost();
        }
        vTaskDelay(1);
    }

    if (jpeg_dec) {
        jpeg_dec_close(jpeg_dec);
    }
    heap_caps_free(work_jpg_buf);
    heap_caps_free(work_rgb_buf);
    ESP_LOGI(TAG, "Core 1 AI Task stopped for OTA");
    CTX()->task_ai = NULL;
    vTaskDelete(NULL);
}
