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
typedef int32_t psa_status_t;
typedef uint32_t psa_algorithm_t;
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
enum { UART_NUM_0 = 0 };
enum { PSA_SUCCESS = 0, PSA_ALG_SHA_256 = 0x02000009 };
#define portMAX_DELAY                UINT32_MAX
#define portMUX_INITIALIZER_UNLOCKED PTHREAD_MUTEX_INITIALIZER
#define pdMS_TO_TICKS(ms)            (ms)
#define ESP_LOGE(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...)           fb_test_log(tag, __VA_ARGS__)
#define portENTER_CRITICAL(lock)     fb_test_enter(lock)
#define portEXIT_CRITICAL(lock)      fb_test_leave(lock)

void fb_test_enter(portMUX_TYPE* lock);
void fb_test_leave(portMUX_TYPE* lock);
void fb_test_log(const char* tag, const char* format, ...);
const esp_app_desc_t* esp_app_get_description(void);
esp_err_t esp_efuse_mac_get_default(uint8_t* mac);
uint32_t esp_random(void);
psa_status_t psa_crypto_init(void);
psa_status_t psa_hash_compute(psa_algorithm_t alg, const uint8_t* input,
                              size_t n, uint8_t* hash, size_t cap,
                              size_t* size);
int xTaskCreatePinnedToCore(void (*task)(void*), const char* name, int stack,
                            void* arg, int priority, TaskHandle_t* handle,
                            int cpu);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
void xTaskNotifyGive(TaskHandle_t task);
unsigned ulTaskNotifyTake(int clear, unsigned wait);
void vTaskDelay(unsigned ms);
void vTaskDelete(TaskHandle_t task);
esp_err_t uart_driver_install(int port, int rx, int tx, int queue_size,
                              void* queue, int flags);
esp_err_t uart_driver_delete(int port);
esp_err_t uart_flush_input(int port);
int uart_read_bytes(int port, void* buffer, uint32_t length, TickType_t wait);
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
