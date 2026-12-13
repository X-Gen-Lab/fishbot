/**
 * \file mock_sdk.h
 * \brief Narrow declarations, real host mutexes and a deterministic clock.
 */
#ifndef FISHBOT_MOCK_SDK_H
#define FISHBOT_MOCK_SDK_H
#ifdef NDEBUG
#error "FishBot tests require active assertions"
#endif
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef int esp_err_t;
typedef pthread_mutex_t portMUX_TYPE;
typedef void* TaskHandle_t;
typedef void* esp_timer_handle_t;
typedef uint32_t TickType_t;
typedef struct {
    void (*callback)(void*);
    void* arg;
    int dispatch_method;
    bool skip_unhandled_events;
    const char* name;
} esp_timer_create_args_t;
typedef struct {
    const char* version;
    const char* idf_ver;
} esp_app_desc_t;

enum { ESP_OK, ESP_TIMER_TASK, MALLOC_CAP_INTERNAL, pdPASS, pdTRUE };
#define portMAX_DELAY                UINT32_MAX
#define portMUX_INITIALIZER_UNLOCKED PTHREAD_MUTEX_INITIALIZER
#define pdMS_TO_TICKS(ms)            (ms)
#define ESP_LOGE(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define portENTER_CRITICAL(lock)     assert(pthread_mutex_lock(lock) == 0)
#define portEXIT_CRITICAL(lock)      assert(pthread_mutex_unlock(lock) == 0)

void fb_test_log(const char* tag, const char* format, ...);
const esp_app_desc_t* esp_app_get_description(void);
int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
void xTaskNotifyGive(TaskHandle_t task);
unsigned ulTaskNotifyTake(int clear, unsigned wait);
void vTaskDelay(unsigned ms);
int xTaskDelayUntil(TickType_t* last, unsigned ms);
TickType_t xTaskGetTickCount(void);
int64_t esp_timer_get_time(void);
esp_err_t esp_timer_create(const esp_timer_create_args_t* args,
                           esp_timer_handle_t* timer);
esp_err_t esp_timer_start_periodic_at(esp_timer_handle_t timer, uint64_t period,
                                      uint64_t release);
esp_err_t esp_timer_delete(esp_timer_handle_t timer);
esp_err_t esp_task_wdt_add(TaskHandle_t task);
esp_err_t esp_task_wdt_reset(void);
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task);
unsigned heap_caps_get_minimum_free_size(int caps);
unsigned heap_caps_get_largest_free_block(int caps);

#endif
