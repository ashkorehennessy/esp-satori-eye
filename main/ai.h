#ifndef ESP_SATORI_EYE_AI_H
#define ESP_SATORI_EYE_AI_H
#include "freertos/FreeRTOS.h"

// AI 模型输入参数
#define AI_W 240
#define AI_H 240
#define AI_RGB565_SIZE (AI_W * AI_H * 2)

#ifdef __cplusplus
extern "C" {
#endif

    // 预加载 AI 模型（在 WiFi 之前调用以获取大块连续内部 SRAM）
    void ai_preload_model(void);

    // 初始化 AI
    void start_ai(void);

    // AI 推理任务
    void ai_inference_task(void *arg);

#ifdef __cplusplus
}
#endif
#endif //ESP_SATORI_EYE_AI_H