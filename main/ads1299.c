#include "ads1299.h"
#include "esp_log.h"
#include "esp_attr.h"
#include <string.h>

#if __has_include("esp_rom_sys.h")
#include "esp_rom_sys.h"
#define delay_us(us) esp_rom_delay_us(us)
#else
#include "rom/ets_sys.h"
#define delay_us(us) ets_delay_us(us)
#endif

static const char *TAG = "ads1299_drv";

/* tCLK = 1 / 2.048 MHz ≈ 488 ns. 4 tCLK ≈ 2 us */
#define T4CLK_US 2

static ads1299_config_t s_cfg;
static spi_device_handle_t s_spi_dev = NULL;
static TaskHandle_t s_notify_task = NULL;

/* --------------------------------------------------------------------------
 * Controle manual de Chip Select (/CS)
 * -------------------------------------------------------------------------- */
static inline void cs_low(void) {
    if (s_cfg.pin_cs >= 0) {
        gpio_set_level(s_cfg.pin_cs, 0);
        delay_us(1);
    }
}

static inline void cs_high(void) {
    if (s_cfg.pin_cs >= 0) {
        delay_us(T4CLK_US);
        gpio_set_level(s_cfg.pin_cs, 1);
    }
}

/* --------------------------------------------------------------------------
 * Transferência SPI de baixo nível
 * -------------------------------------------------------------------------- */
static esp_err_t ads_xfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(s_spi_dev, &t);
}

void ads1299_cmd(uint8_t cmd) {
    cs_low();
    ads_xfer(&cmd, NULL, 1);
    cs_high();
    delay_us(T4CLK_US);
}

void ads1299_wreg(uint8_t addr, uint8_t val) {
    uint8_t tx[3] = { (uint8_t)(ADS1299_CMD_WREG | (addr & 0x1F)), 0x00, val };
    cs_low();
    ads_xfer(tx, NULL, sizeof(tx));
    cs_high();
    delay_us(T4CLK_US);
}

uint8_t ads1299_rreg(uint8_t addr) {
    uint8_t tx[3] = { (uint8_t)(ADS1299_CMD_RREG | (addr & 0x1F)), 0x00, 0x00 };
    uint8_t rx[3] = { 0 };
    cs_low();
    ads_xfer(tx, rx, sizeof(tx));
    cs_high();
    delay_us(T4CLK_US);
    return rx[2];
}

/* --------------------------------------------------------------------------
 * Interrupção de DRDY (Data Ready)
 * -------------------------------------------------------------------------- */
static void IRAM_ATTR drdy_isr_handler(void *arg) {
    if (s_notify_task != NULL) {
        BaseType_t higher_priority_task_woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_notify_task, &higher_priority_task_woken);
        if (higher_priority_task_woken) {
            portYIELD_FROM_ISR();
        }
    }
}

/* --------------------------------------------------------------------------
 * Conversão de formato 24-bit Big-Endian (complemento de 2) para int32_t
 * -------------------------------------------------------------------------- */
static inline int32_t be24_to_i32(const uint8_t *p) {
    int32_t v = ((int32_t)p[0] << 16) | ((int32_t)p[1] << 8) | (int32_t)p[2];
    if (v & 0x800000) {
        v |= 0xFF000000; /* Extensão de sinal para negativo de 32 bits */
    }
    return v;
}

/* --------------------------------------------------------------------------
 * Inicialização
 * -------------------------------------------------------------------------- */
esp_err_t ads1299_init(const ads1299_config_t *cfg, TaskHandle_t notify_task) {
    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(&s_cfg, cfg, sizeof(ads1299_config_t));
    s_notify_task = notify_task;

    /* Configura pinos de saída */
    uint64_t out_mask = 0;
    if (s_cfg.pin_cs >= 0)    out_mask |= (1ULL << s_cfg.pin_cs);
    if (s_cfg.pin_rst >= 0)   out_mask |= (1ULL << s_cfg.pin_rst);
    if (s_cfg.pin_start >= 0) out_mask |= (1ULL << s_cfg.pin_start);

    if (out_mask > 0) {
        gpio_config_t out_conf = {
            .pin_bit_mask = out_mask,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&out_conf));

        if (s_cfg.pin_cs >= 0)    gpio_set_level(s_cfg.pin_cs, 1);
        if (s_cfg.pin_rst >= 0)   gpio_set_level(s_cfg.pin_rst, 1);
        if (s_cfg.pin_start >= 0) gpio_set_level(s_cfg.pin_start, 0);
    }

    /* Configura pino de entrada DRDY */
    if (s_cfg.pin_drdy >= 0) {
        gpio_config_t in_conf = {
            .pin_bit_mask = (1ULL << s_cfg.pin_drdy),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_NEGEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&in_conf));
    }

    /* Inicializa SPI Bus */
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = s_cfg.pin_mosi,
        .miso_io_num = s_cfg.pin_miso,
        .sclk_io_num = s_cfg.pin_sclk,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    esp_err_t ret = spi_bus_initialize(s_cfg.spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Falha ao inicializar SPI Bus: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Adiciona dispositivo SPI (Modo 1: CPOL=0, CPHA=1) */
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = (s_cfg.spi_freq_hz > 0) ? s_cfg.spi_freq_hz : 2000000,
        .mode = 1,          /* CPOL=0, CPHA=1 exigido pelo ADS1299 */
        .spics_io_num = -1, /* Controle de CS manual */
        .queue_size = 4,
    };
    ret = spi_bus_add_device(s_cfg.spi_host, &dev_cfg, &s_spi_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao adicionar dispositivo SPI: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Configura serviço de interrupção GPIO */
    if (s_cfg.pin_drdy >= 0) {
        gpio_install_isr_service(0);
        gpio_isr_handler_add(s_cfg.pin_drdy, drdy_isr_handler, NULL);
    }

    ESP_LOGI(TAG, "ADS1299 inicializado com sucesso no barramento SPI.");
    return ESP_OK;
}

bool ads1299_reset_and_probe(uint8_t *out_id) {
    /* Aguarda estabilização das fontes (DVDD, AVDD) */
    vTaskDelay(pdMS_TO_TICKS(1000));

    if (s_cfg.pin_rst >= 0) {
        gpio_set_level(s_cfg.pin_rst, 0);
        delay_us(10); /* >= 2 tCLK */
        gpio_set_level(s_cfg.pin_rst, 1);
        delay_us(20); /* >= 18 tCLK antes de enviar comandos */
    } else {
        ads1299_cmd(ADS1299_CMD_RESET);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    /* Obrigatório cancelar leitura contínua antes de ler/escrever registradores */
    ads1299_cmd(ADS1299_CMD_SDATAC);
    delay_us(10);

    uint8_t id = ads1299_rreg(ADS1299_REG_ID);
    if (out_id) {
        *out_id = id;
    }

    ESP_LOGI(TAG, "Leitura de ID = 0x%02X", id);

    if (id == ADS1299_ID_8CHAN) {
        ESP_LOGI(TAG, "Identificado: ADS1299 (8 Canais)");
        return true;
    } else if (id == ADS1299_ID_4CHAN) {
        ESP_LOGI(TAG, "Identificado: ADS1299-4 (4 Canais)");
        return true;
    } else if (id == ADS1299_ID_6CHAN) {
        ESP_LOGI(TAG, "Identificado: ADS1299-6 (6 Canais)");
        return true;
    }

    ESP_LOGE(TAG, "ADS1299 ID desconhecido (0x%02X). Verifique alimentacao, jumpers e cabeamento SPI.", id);
    return false;
}

void ads1299_configure_mode(ads1299_input_mode_t mode) {
    /* Ativa referência interna de 4.5V */
    ads1299_wreg(ADS1299_REG_CONFIG3, 0xE0);
    vTaskDelay(pdMS_TO_TICKS(200)); /* Aguarda carga do capacitor VCAP1 (1 uF) */

    /* Taxa de amostragem: 250 SPS (padrão EEG) */
    ads1299_wreg(ADS1299_REG_CONFIG1, 0x96);

    /* CONFIG2: Sinal de teste interno */
    ads1299_wreg(ADS1299_REG_CONFIG2, (mode == ADS1299_MODE_TEST_SIGNAL) ? 0xD0 : 0xC0);

    uint8_t chset;
    switch (mode) {
        case ADS1299_MODE_SHORTED:
            chset = 0x61; /* Ganho 24, MUX = 001 (Entrada em curto) */
            ESP_LOGI(TAG, "Configurado para Modo Curto Interno (Piso de Ruído)");
            break;
        case ADS1299_MODE_TEST_SIGNAL:
            chset = 0x65; /* Ganho 24, MUX = 101 (Sinal de teste) */
            ESP_LOGI(TAG, "Configurado para Modo Sinal de Teste Interno");
            break;
        case ADS1299_MODE_NORMAL:
        default:
            chset = 0x60; /* Ganho 24, MUX = 000 (Entrada de eletrodo normal) */
            ESP_LOGI(TAG, "Configurado para Modo Eletrodos Normais");
            break;
    }

    /* Aplica configuração a todos os 8 canais */
    for (uint8_t ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        ads1299_wreg(ADS1299_REG_CH1SET + ch, chset);
    }

    /* No modo normal, roteia o eletrodo de referência SRB1 para as entradas negativas */
    if (mode == ADS1299_MODE_NORMAL) {
        ads1299_wreg(ADS1299_REG_MISC1, 0x20); // SRB1 conectado
    } else {
        ads1299_wreg(ADS1299_REG_MISC1, 0x00);
    }
}

void ads1299_start(void) {
    if (s_cfg.pin_start >= 0) {
        gpio_set_level(s_cfg.pin_start, 1);
    } else {
        ads1299_cmd(ADS1299_CMD_START);
    }
    ads1299_cmd(ADS1299_CMD_RDATAC);
    ESP_LOGI(TAG, "Aquisicao continua iniciada (START=1, RDATAC).");
}

void ads1299_stop(void) {
    ads1299_cmd(ADS1299_CMD_SDATAC);
    if (s_cfg.pin_start >= 0) {
        gpio_set_level(s_cfg.pin_start, 0);
    } else {
        ads1299_cmd(ADS1299_CMD_STOP);
    }
    ESP_LOGI(TAG, "Aquisicao continua parada (SDATAC, START=0).");
}

esp_err_t ads1299_read_frame(ads1299_data_frame_t *out_frame) {
    if (!out_frame) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t rx_buf[ADS1299_FRAME_BYTES] = {0};

    cs_low();
    esp_err_t ret = ads_xfer(NULL, rx_buf, ADS1299_FRAME_BYTES);
    cs_high();

    if (ret != ESP_OK) {
        return ret;
    }

    /* Palavra de status (3 bytes) */
    out_frame->status_raw = ((uint32_t)rx_buf[0] << 16) | ((uint32_t)rx_buf[1] << 8) | (uint32_t)rx_buf[2];

    /* Decodifica os 8 canais de 24 bits */
    for (int ch = 0; ch < ADS1299_NUM_CHANNELS; ch++) {
        int32_t val = be24_to_i32(&rx_buf[3 + (3 * ch)]);
        out_frame->raw[ch] = val;
        out_frame->voltage_uv[ch] = (float)val * ADS1299_UV_PER_LSB;
    }

    return ESP_OK;
}
