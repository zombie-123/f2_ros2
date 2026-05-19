#include "esp_log.h"
#include <stdio.h>
#include <stdarg.h>
#include <time.h>

// ANSI颜色代码
#define LOG_COLOR_BLACK   "30"
#define LOG_COLOR_RED     "31"
#define LOG_COLOR_GREEN   "32"
#define LOG_COLOR_BROWN   "33"
#define LOG_COLOR_BLUE    "34"
#define LOG_COLOR_PURPLE  "35"
#define LOG_COLOR_CYAN    "36"
#define LOG_COLOR(COLOR)  "\033[0;" COLOR "m"
#define LOG_BOLD(COLOR)   "\033[1;" COLOR "m"
#define LOG_RESET_COLOR   "\033[0m"

// 日志颜色定义
#define LOG_COLOR_E       LOG_COLOR(LOG_COLOR_RED)
#define LOG_COLOR_W       LOG_COLOR(LOG_COLOR_BROWN)
#define LOG_COLOR_I       LOG_COLOR(LOG_COLOR_GREEN)
#define LOG_COLOR_D       LOG_COLOR(LOG_COLOR_PURPLE)
#define LOG_COLOR_V       LOG_COLOR(LOG_COLOR_CYAN)

// 全局日志级别
static esp_log_level_t s_log_default_level = ESP_LOG_VERBOSE;

// 获取时间戳（毫秒）
uint32_t esp_log_timestamp(void) {
    // 方案1: 使用系统时钟（适用于PC端测试）
    static uint32_t start_time = 0;
    if (start_time == 0) {
        start_time = (uint32_t)clock();
    }
    return (uint32_t)((clock() - start_time) * 1000 / CLOCKS_PER_SEC);
    
    // 方案2: 简单计数器（适用于嵌入式）
    // static uint32_t tick = 0;
    // return tick++;
    
    // 方案3: ESP32实际实现
    // return (uint32_t)(esp_timer_get_time() / 1000);
}

// 核心日志函数
void esp_log_write(esp_log_level_t level, const char* tag, const char* format, ...) {
    if (level > s_log_default_level) {
        return;
    }

    const char* color = "";
    const char* level_str = "";
    
    switch (level) {
        case ESP_LOG_ERROR:
            color = LOG_COLOR_E;
            level_str = "E";
            break;
        case ESP_LOG_WARN:
            color = LOG_COLOR_W;
            level_str = "W";
            break;
        case ESP_LOG_INFO:
            color = LOG_COLOR_I;
            level_str = "I";
            break;
        case ESP_LOG_DEBUG:
            color = LOG_COLOR_D;
            level_str = "D";
            break;
        case ESP_LOG_VERBOSE:
            color = LOG_COLOR_V;
            level_str = "V";
            break;
        default:
            return;
    }

    // 打印日志头：颜色 + 级别 + 时间戳 + TAG
    printf("%s%s (%u) %s: ", color, level_str, 
           esp_log_timestamp(), tag);
    
    // 打印格式化内容
    va_list args;
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
    
    // 重置颜色并换行
    printf("%s\n", LOG_RESET_COLOR);
}

// 设置日志级别
void esp_log_level_set(const char* tag, esp_log_level_t level) {
    // 简化实现：设置全局级别
    // 完整实现可以针对不同tag设置不同级别
    s_log_default_level = level;
}

// 获取日志级别
esp_log_level_t esp_log_level_get(void) {
    return s_log_default_level;
}