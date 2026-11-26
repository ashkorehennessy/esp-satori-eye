#include "cat_detect.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <filesystem>

#if CONFIG_CAT_DETECT_MODEL_IN_FLASH_RODATA
extern const uint8_t cat_detect_espdl[] asm("_binary_cat_detect_espdl_start");
static const char *path = (const char *)cat_detect_espdl;
#elif CONFIG_CAT_DETECT_MODEL_IN_FLASH_PARTITION
static const char *path = "cat_det";
#else
#if !defined(CONFIG_BSP_SD_MOUNT_POINT)
#define CONFIG_BSP_SD_MOUNT_POINT "/sdcard"
#endif
#endif
namespace cat_detect {
ESPDet::ESPDet(const char *model_name, float score_thr, float nms_thr)
{
    const uint32_t simd_caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT | MALLOC_CAP_SIMD;
    const size_t free_simd = heap_caps_get_largest_free_block(simd_caps);
    // 预留至少 136KB 给建图元数据 + 后续 WiFi/WebServer，最多给模型 80KB 连续内部 SRAM
    const size_t reserve_for_sys = 136 * 1024;
    size_t max_internal_size = 0;
    if (free_simd > reserve_for_sys + 16 * 1024) {
        max_internal_size = (free_simd - reserve_for_sys) & ~15;
        if (max_internal_size > 80 * 1024) {
            max_internal_size = 80 * 1024;
        }
    }
    ESP_LOGI("cat_detect",
             "Before model load: simd_largest=%u B, max_internal_size=%u B",
             static_cast<unsigned>(free_simd),
             static_cast<unsigned>(max_internal_size));
#if !CONFIG_CAT_DETECT_MODEL_IN_SDCARD
    m_model = new dl::Model(path,
                            model_name,
                            static_cast<fbs::model_location_type_t>(CONFIG_CAT_DETECT_MODEL_LOCATION),
                            static_cast<int>(max_internal_size));
#else
    auto sd_path = std::filesystem::path(CONFIG_BSP_SD_MOUNT_POINT) / CONFIG_CAT_DETECT_MODEL_SDCARD_DIR / model_name;
    m_model = new dl::Model(sd_path.c_str(), fbs::MODEL_LOCATION_IN_SDCARD, static_cast<int>(max_internal_size));
#endif
    m_model->profile_memory();
    m_model->minimize();
    ESP_LOGI("cat_detect",
             "Internal RAM free after model build: total=%u B, largest=%u B",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    m_image_preprocessor = new dl::image::ImagePreprocessor(m_model, {0, 0, 0}, {255, 255, 255});
    m_image_preprocessor->enable_letterbox({114, 114, 114});
    m_postprocessor = new dl::detect::ESPDetPostProcessor(
        m_model, m_image_preprocessor, score_thr, nms_thr, 10, {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
}

std::list<dl::detect::result_t> &ESPDet::run(const dl::image::img_t &img)
{
    static int s_frame_cnt = 0;
    const int64_t t0 = esp_timer_get_time();
    m_image_preprocessor->preprocess(img);
    const int64_t t1 = esp_timer_get_time();
    m_model->run(dl::RUNTIME_MODE_SINGLE_CORE);
    const int64_t t2 = esp_timer_get_time();
    m_postprocessor->clear_result();
    m_postprocessor->postprocess();
    std::list<dl::detect::result_t> &res = m_postprocessor->get_result(img.width, img.height);
    const int64_t t3 = esp_timer_get_time();
    if (++s_frame_cnt % 20 == 1) {
        ESP_LOGI("cat_detect",
                 "Stage timing: pre=%.1fms model=%.1fms post=%.1fms total=%.1fms",
                 (t1 - t0) / 1000.0f,
                 (t2 - t1) / 1000.0f,
                 (t3 - t2) / 1000.0f,
                 (t3 - t0) / 1000.0f);
    }
    return res;
}

} // namespace cat_detect

CatDetect::CatDetect(model_type_t model_type, bool lazy_load) : m_model_type(model_type)
{
    switch (model_type) {
    case model_type_t::ESPDET_PICO_224_224_CAT:
    case model_type_t::ESPDET_PICO_416_416_CAT:
        m_score_thr[0] = cat_detect::ESPDet::default_score_thr;
        m_nms_thr[0] = cat_detect::ESPDet::default_nms_thr;
        break;
    }
    if (lazy_load) {
        m_model = nullptr;
    } else {
        load_model();
    }
}

void CatDetect::load_model()
{
    switch (m_model_type) {
    case model_type_t::ESPDET_PICO_224_224_CAT:
#if CONFIG_FLASH_ESPDET_PICO_224_224_CAT || CONFIG_CAT_DETECT_MODEL_IN_SDCARD
        m_model = new cat_detect::ESPDet("espdet_pico_224_224_cat.espdl", m_score_thr[0], m_nms_thr[0]);
#else
        ESP_LOGE("cat_detect", "espdet_pico_224_224_cat is not selected in menuconfig.", m_score_thr[0], m_nms_thr[0]);
#endif
        break;
    case model_type_t::ESPDET_PICO_416_416_CAT:
#if CONFIG_FLASH_ESPDET_PICO_416_416_CAT || CONFIG_CAT_DETECT_MODEL_IN_SDCARD
        m_model = new cat_detect::ESPDet("espdet_pico_416_416_cat.espdl", m_score_thr[0], m_nms_thr[0]);
#else
        ESP_LOGE("cat_detect", "espdet_pico_416_416_cat is not selected in menuconfig.");
#endif
        break;
    }
}
