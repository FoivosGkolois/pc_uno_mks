#pragma once
#include "Arduino.h"
using esp_timer_handle_t=void*;
using esp_err_t=int;
constexpr int ESP_OK=0;
struct esp_timer_create_args_t { void(*callback)(void*)=nullptr; void* arg=nullptr; int dispatch_method=0; const char* name=nullptr; bool skip_unhandled_events=false; };
inline esp_err_t esp_timer_create(const esp_timer_create_args_t*,esp_timer_handle_t*){return ESP_OK;}
inline esp_err_t esp_timer_start_periodic(esp_timer_handle_t,uint64_t){return ESP_OK;}
