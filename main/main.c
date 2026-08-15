/*
 * main.c
 * ------
 * Aplicação de demonstração para aquisição de sinais com ADS1299 no ESP-IDF.
 * Suporta ESP32, ESP32-S3, ESP32-C3 e ESP32-C6.
 */

#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "ads1299.h"

static const char *TAG = "app_main";

/* --------------------------------------------------------------------------
 * Mapeamento de Pinos
 * Ajuste conforme a sua placa de desenvolvimento e o SoC utilizado.
 * --------------------------------------------------------------------------
 * Exemplo padrão para ESP32-C6:
 *   SCLK  -> GPIO 6
 *   MOSI  -> GPIO 7  (ESP32 MOSI -> ADS1299 DIN, J3-11)
 *   MISO  -> GPIO 2  (ADS1299 DOUT -> ESP32 MISO, J3-13)
 *   /CS   -> GPIO 10 (J3-7)
 *   /DRDY -> GPIO 3  (J3-15)
 *   /RST  -> GPIO 11 (J3-8)   [-1 se não utilizado]
 *   START -> GPIO 18 (J3-1)   [-1 se comandado via SPI]
 * -------------------------------------------------------------------------- */
#if defined(CONFIG_IDF_TARGET_ESP32)
  #define PIN_SCLK    18
  #define PIN_MOSI    23
  #define PIN_MISO    19
  #define PIN_CS      5
  #define PIN_DRDY    4
  #define PIN_RST     21
  #define PIN_START   22
  #define ADS_SPI_HOST SPI2_HOST
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
  #define PIN_SCLK    12
  #define PIN_MOSI    11
  #define PIN_MISO    13
  #define PIN_CS      10
  #define PIN_DRDY    4
  #define PIN_RST     5
  #define PIN_START   6
  #define ADS_SPI_HOST SPI2_HOST
#else
  /* Padrão para ESP32-C6 / ESP32-C3 */
  #define PIN_SCLK    6
  #define PIN_MOSI    7
  #define PIN_MISO    2
  #define PIN_CS      10
  #define PIN_DRDY    3
  #define PIN_RST     11
  #define PIN_START   18
  #define ADS_SPI_HOST SPI2_HOST
#endif

#define ADS_SPI_SPEED_HZ 2000000 /* 2 MHz */

static TaskHandle_t s_ads_task_handle = NULL;

static void ads1299_acquisition_task(void *pvParameters) {
    ESP_LOGI(TAG, "Iniciando tarefa de aquisicao ADS1299...");

    ads1299_config_t config = {
        .spi_host    = ADS_SPI_HOST,
        .pin_sclk    = PIN_SCLK,
        .pin_mosi    = PIN_MOSI,
        .pin_miso    = PIN_MISO,
        .pin_cs      = PIN_CS,
        .pin_drdy    = PIN_DRDY,
        .pin_rst     = PIN_RST,
        .pin_start   = PIN_START,
        .spi_freq_hz = ADS_SPI_SPEED_HZ,
    };

    /* 1. Inicializa o hardware (GPIO, SPI, ISR) */
    esp_err_t err = ads1299_init(&config, xTaskGetCurrentTaskHandle());
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Erro fatal ao inicializar driver ADS1299 (%s)", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    /* 2. Reseta e verifica se o chip responde com o ID correto */
    uint8_t chip_id = 0;
    if (!ads1299_reset_and_probe(&chip_id)) {
        ESP_LOGE(TAG, "--------------------------------------------------------");
        ESP_LOGE(TAG, "ADS1299 nao respondeu ou ID incorreto (Lido: 0x%02X)", chip_id);
        ESP_LOGE(TAG, "Verifique as seguintes conexoes:");
        ESP_LOGE(TAG, " 1. DVDD (JP24 na posicao 2-3 para 3.3V)");
        ESP_LOGE(TAG, " 2. GND comum entre ESP e ADS1299");
        ESP_LOGE(TAG, " 3. Fiacao SPI: SCLK=%d, MOSI=%d, MISO=%d, CS=%d, DRDY=%d",
                 PIN_SCLK, PIN_MOSI, PIN_MISO, PIN_CS, PIN_DRDY);
        ESP_LOGE(TAG, "--------------------------------------------------------");
        vTaskDelete(NULL);
        return;
    }

    /* 3. Configura o modo de teste ou aquisição normal:
     *    ADS1299_MODE_SHORTED     -> Entradas em curto (medir ruído de fundo do sistema)
     *    ADS1299_MODE_TEST_SIGNAL -> Onda quadrada interna de teste (validação de ganho e canais)
     *    ADS1299_MODE_NORMAL      -> Eletrodos normais (aquisição EEG real com SRB1)
     */
    ads1299_configure_mode(ADS1299_MODE_NORMAL);

    /* 4. Inicia conversões contínuas */
    ads1299_start();

    ads1299_data_frame_t frame;
    uint32_t sample_count = 0;

    ESP_LOGI(TAG, "Loop de amostragem em execucao a 250 SPS...");

    while (1) {
        /* Aguarda sinal de interrupção do pino DRDY via Task Notification */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == pdPASS) {
            if (ads1299_read_frame(&frame) == ESP_OK) {
                sample_count++;

                /* Loga os dados 1 vez por segundo (a cada 250 amostras) */
                if (sample_count % 250 == 0) {
                    ESP_LOGI(TAG, "[Amostra %" PRIu32 "] Status: 0x%06" PRIX32 " | CH1: %8.2f uV | CH2: %8.2f uV | CH3: %8.2f uV | CH4: %8.2f uV",
                             sample_count,
                             frame.status_raw,
                             frame.voltage_uv[0],
                             frame.voltage_uv[1],
                             frame.voltage_uv[2],
                             frame.voltage_uv[3]);
                }

                /* 
                 * Espaço para processamento adicional:
                 * - Filtro Notch 60Hz / Passa-Faixa
                 * - Transmissão via WiFi / UDP / WebSocket / Bluetooth / LSL
                 * - Gravação em cartão SD
                 */
            }
        } else {
            ESP_LOGW(TAG, "Timeout aguardando pulso /DRDY do ADS1299...");
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Iniciando Sistema de Aquisicao ADS1299 no ESP-IDF...");

    xTaskCreatePinnedToCore(
        ads1299_acquisition_task,
        "ads1299_task",
        4096,
        NULL,
        configMAX_PRIORITIES - 2,
        &s_ads_task_handle,
        0
    );
}
