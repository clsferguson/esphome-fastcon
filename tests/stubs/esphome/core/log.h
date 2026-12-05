#pragma once
#include <cstdio>
#include <string>
#include <vector>
namespace esphome {
inline std::vector<std::string> test_log_lines;
inline std::vector<std::string> test_log_info_lines;
template<typename... Ts> inline void test_log(bool info_or_above, const char *, const char *format, const Ts &...args) {
    char buffer[2048];
    if constexpr (sizeof...(args) == 0)
        std::snprintf(buffer, sizeof(buffer), "%s", format);
    else
        std::snprintf(buffer, sizeof(buffer), format, args...);
    test_log_lines.emplace_back(buffer);
    if (info_or_above) test_log_info_lines.emplace_back(buffer);
}
}
#define ESP_LOGV(...) esphome::test_log(false, __VA_ARGS__)
#define ESP_LOGD(...) esphome::test_log(false, __VA_ARGS__)
#define ESP_LOGI(...) esphome::test_log(true, __VA_ARGS__)
#define ESP_LOGW(...) esphome::test_log(true, __VA_ARGS__)
#define ESP_LOGE(...) esphome::test_log(true, __VA_ARGS__)
#define ESP_LOGCONFIG(...) esphome::test_log(false, __VA_ARGS__)
