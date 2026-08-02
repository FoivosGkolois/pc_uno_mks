#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
using std::size_t;
#define OUTPUT 1
#define LOW 0
#define SERIAL_8N1 0
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0xffffffffu
#define ESP_TIMER_TASK 0
using BaseType_t=int;
using QueueHandle_t=void*;
using TaskHandle_t=void*;
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
inline void portENTER_CRITICAL(portMUX_TYPE*){}
inline void portEXIT_CRITICAL(portMUX_TYPE*){}
inline uint32_t millis(){return 0;}
inline uint32_t micros(){return 0;}
inline void delay(unsigned long){}
inline void pinMode(int,int){}
inline void digitalWrite(int,int){}
inline int digitalRead(int){return 0;}
inline void analogReadResolution(int){}
inline uint32_t pdMS_TO_TICKS(uint32_t x){return x;}
template<class T> inline T constrain(T v,T lo,T hi){return v<lo?lo:(v>hi?hi:v);}
class HardwareSerial { public: HardwareSerial(int=0){}; void setRxBufferSize(size_t){}; void begin(uint32_t,int=0,int=-1,int=-1){}; int available(){return 0;} int read(){return -1;} size_t write(const uint8_t*,size_t n){return n;} size_t write(uint8_t){return 1;} void println(const char*){};};
extern HardwareSerial Serial;
struct ESPClass { uint32_t getFreeHeap() const { return 100000; } };
extern ESPClass ESP;
inline QueueHandle_t xQueueCreate(size_t,size_t){return reinterpret_cast<void*>(1);}
inline BaseType_t xQueueSend(QueueHandle_t,const void*,uint32_t){return pdTRUE;}
inline BaseType_t xQueueReceive(QueueHandle_t,void*,uint32_t){return 0;}
inline BaseType_t xQueueOverwrite(QueueHandle_t,const void*){return pdTRUE;}
using TaskFunction_t=void(*)(void*);
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t,const char*,uint32_t,void*,int,TaskHandle_t*,int){return pdPASS;}
inline uint32_t ulTaskNotifyTake(BaseType_t,uint32_t){return 1;}
inline void xTaskNotifyGive(TaskHandle_t){}
inline void vTaskDelay(uint32_t){}
