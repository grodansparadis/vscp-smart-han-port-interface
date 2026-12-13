#ifndef TEST_ESP_LOG_H
#define TEST_ESP_LOG_H
#include <stdio.h>
#define ESP_LOGE(tag, fmt, ...) fprintf(stderr, "%s: " fmt "\n", tag, __VA_ARGS__)
#endif
