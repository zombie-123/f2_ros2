#ifndef ESP_LOG_H
#define ESP_LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 日志级别定义
typedef enum {
    ESP_LOG_NONE,       // 无日志输出
    ESP_LOG_ERROR,      // 错误
    ESP_LOG_WARN,       // 警告
    ESP_LOG_INFO,       // 信息
    ESP_LOG_DEBUG,      // 调试
    ESP_LOG_VERBOSE     // 详细
} esp_log_level_t;

// 函数声明
void esp_log_write(esp_log_level_t level, const char* tag, const char* format, ...);
uint32_t esp_log_timestamp(void);
void esp_log_level_set(const char* tag, esp_log_level_t level);
esp_log_level_t esp_log_level_get(void);

// 日志宏定义
#define ESP_LOGE(tag, format, ...) \
    esp_log_write(ESP_LOG_ERROR, tag, format, ##__VA_ARGS__)

#define ESP_LOGW(tag, format, ...) \
    esp_log_write(ESP_LOG_WARN, tag, format, ##__VA_ARGS__)

#define ESP_LOGI(tag, format, ...) \
    esp_log_write(ESP_LOG_INFO, tag, format, ##__VA_ARGS__)

#define ESP_LOGD(tag, format, ...) \
    esp_log_write(ESP_LOG_DEBUG, tag, format, ##__VA_ARGS__)

#define ESP_LOGV(tag, format, ...) \
    esp_log_write(ESP_LOG_VERBOSE, tag, format, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif // ESP_LOG_H