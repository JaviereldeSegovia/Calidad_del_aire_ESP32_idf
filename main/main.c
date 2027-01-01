#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "led_strip.h"

// Cabeceras de los componentes k0i05
#include "ahtxx.h"
#include "ens160.h"

static const char *TAG = "SAOLA_AIR_QUALITY";

// Pines de la placa ESP32-S2 Saola
#define RGB_LED_GPIO    18
#define I2C_SDA_GPIO    8
#define I2C_SCL_GPIO    9

// Estructura para compartir Temperatura y Humedad
typedef struct {
    float temperature;
    float humidity;
    bool updated;
} env_data_t;

// Handles de FreeRTOS, I2C y Periféricos
SemaphoreHandle_t data_mutex;
QueueHandle_t aqi_queue;
led_strip_handle_t led_strip;

i2c_master_bus_handle_t i2c_bus_hdl = NULL;
ahtxx_handle_t aht21_hdl = NULL;
ens160_handle_t ens160_hdl = NULL;

env_data_t shared_env = {25.0f, 50.0f, false};

// --- INICIALIZACIÓN DEL LED RGB (WS2812B en GPIO 18) ---
void init_rgb_led(void) 
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = RGB_LED_GPIO,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000, // 10 MHz
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip));
    led_strip_clear(led_strip);
}

// --- INICIALIZACIÓN DEL BUS I2C Y SENSORES ---
void init_sensors(void) 
{
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus_hdl));

    // Inicializar AHT21
    ahtxx_config_t aht_cfg = I2C_AHT20_CONFIG_DEFAULT;
    ESP_ERROR_CHECK(ahtxx_init(i2c_bus_hdl, &aht_cfg, &aht21_hdl));

    // Inicializar ENS160
    ens160_config_t ens_cfg = I2C_ENS160_CONFIG_DEFAULT;
    // Si tu módulo usa dirección 0x52 en lugar de 0x53, descomenta:
    // ens_cfg.i2c_address = I2C_ENS160_DEV_ADDR_LO;
    ESP_ERROR_CHECK(ens160_init(i2c_bus_hdl, &ens_cfg, &ens160_hdl));
}

// --- TAREA 1: LECTURA DEL AHT21 ---
void task_aht21(void *pvParameters) 
{
    float temperature = 0.0f;
    float humidity = 0.0f;

    while (1) {
        esp_err_t ret = ahtxx_get_measurement(aht21_hdl, &temperature, &humidity);

        if (ret == ESP_OK) 
        {
            if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) 
            {
                shared_env.temperature = temperature;
                shared_env.humidity = humidity;
                shared_env.updated = true;
                xSemaphoreGive(data_mutex);
            }
            ESP_LOGI(TAG, "AHT21 -> Temp: %.2f °C | Hum: %.2f %%", temperature, humidity);
        } 
        else 
        {
            ESP_LOGW(TAG, "Error leyendo AHT21: %s", esp_err_to_name(ret));
        }
        vTaskDelay(pdMS_TO_TICKS(2000)); // Leer cada 2 segundos
    }
}

// --- TAREA 2: LECTURA Y COMPENSACIÓN DEL ENS160 ---
void task_ens160(void *pvParameters) 
{
    ens160_validity_flags_t dev_flag;
    ens160_air_quality_data_t aq_data;

    while (1) 
    {
        env_data_t local_env = {0};

        // 1. Obtener última lectura ambiental si hay datos nuevos
        if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(100)) == pdTRUE) 
        {
            local_env = shared_env;
            shared_env.updated = false;
            xSemaphoreGive(data_mutex);
        }
        
        // Escribir compensación térmica y de humedad en el ENS160
        if (local_env.updated) 
        {
            if (ens160_set_compensation_registers(ens160_hdl, local_env.temperature, local_env.humidity) == ESP_OK) 
            {
                ESP_LOGD(TAG, "Compensación actualizada: %.2f C, %.2f %%", local_env.temperature, local_env.humidity);
            }
        }

        // 2. Comprobar validez y leer calidad del aire
        if (ens160_get_validity_status(ens160_hdl, &dev_flag) == ESP_OK) 
        {
            if (dev_flag == ENS160_VALFLAG_NORMAL) 
            {
                esp_err_t ret = ens160_get_measurement(ens160_hdl, &aq_data);

                if (ret == ESP_OK) 
                {
                    ens160_aqi_uba_row_t uba_aqi = ens160_aqi_index_to_definition(aq_data.uba_aqi);
                    
                    ESP_LOGI(TAG, "ENS160 -> AQI: %d (%s) | TVOC: %u ppb | eCO2: %u ppm",
                            aq_data.uba_aqi, uba_aqi.rating, aq_data.tvoc, aq_data.eco2);

                    uint8_t aqi_val = (uint8_t)aq_data.uba_aqi;
                    xQueueSend(aqi_queue, &aqi_val, 0);
                } 
                else 
                {
                    ESP_LOGW(TAG, "Error leyendo ENS160: %s", esp_err_to_name(ret));
                }
            } 
            else if (dev_flag == ENS160_VALFLAG_WARMUP || dev_flag == ENS160_VALFLAG_INITIAL_STARTUP) 
            {
                ESP_LOGI(TAG, "ENS160 calentando / estabilizando...");
                uint8_t warmup_code = 0; // Código 0 -> LED Azul
                xQueueSend(aqi_queue, &warmup_code, 0);
            } 
            else 
            {
                ESP_LOGW(TAG, "ENS160 señal inválida");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000)); // Leer cada 1 segundo
    }
}

// --- TAREA 3: CONTROL DEL LED RGB ---
void task_rgb_led(void *pvParameters) 
{
    uint8_t current_aqi = 0;

    while (1) 
    {
        if (xQueueReceive(aqi_queue, &current_aqi, portMAX_DELAY) == pdTRUE) 
        {
            uint8_t r = 0, g = 0, b = 0;

            switch (current_aqi) 
            {
                case 0: // Calentando -> Azul
                    b = 40;
                    break;
                case 1: // Excelente -> Verde
                    g = 40;
                    break;
                case 2: // Bueno -> Verde/Cian suave
                    g = 30; 
                    b = 15;
                    break;
                case 3: // Moderado -> Amarillo
                    r = 40; 
                    g = 30;
                    break;
                case 4: // Pobre -> Naranja
                    r = 50; 
                    g = 10;
                    break;
                case 5: // Insalubre -> Rojo
                    r = 50;
                    break;
                default:
                    b = 40;
                    break;
            }
            led_strip_set_pixel(led_strip, 0, r, g, b);
            led_strip_refresh(led_strip);
        }
    }
}

void app_main(void) 
{
    data_mutex = xSemaphoreCreateMutex();
    aqi_queue = xQueueCreate(5, sizeof(uint8_t));

    init_rgb_led();
    init_sensors();

    xTaskCreate(task_aht21, "Task_AHT21", 4096, NULL, 5, NULL);
    xTaskCreate(task_ens160, "Task_ENS160", 4096, NULL, 5, NULL);
    xTaskCreate(task_rgb_led, "Task_RGB", 2048, NULL, 4, NULL);
}

