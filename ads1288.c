/*
 * ads1299_esp32c6.c
 * -----------------
 * Driver mínimo para a placa ADS1299EEG-FE (TI) controlada por um ESP32-C6
 * via SPI, sem a placa-mãe MMB0.
 *
 * Ligação ao conector J3 do ADS1299EEG-FE (Tabela 8 do SLAU443B):
 *   J3-3   CLK (SPI SCLK)  <- PIN_SCLK
 *   J3-11  DIN             <- PIN_MOSI
 *   J3-13  DOUT            -> PIN_MISO
 *   J3-7   /CS             <- PIN_CS
 *   J3-15  /DRDY           -> PIN_DRDY
 *   J3-8   /RESET          <- PIN_RST
 *   J3-1   START           <- PIN_START   (opcional; dá para usar o comando
 * 0x08) J3-4 / J3-10 / J3-18   GND comum obrigatório
 *
 * ATENÇÃO: confirme JP24 na posição 2-3 (DVDD = 3.0/3.3 V). Se estiver em
 * 1-2 (DVDD = 1.8 V), o ESP32-C6 pode danificar o ADS1299. Meça TP10 (3.3 V)
 * e TP9 (1.8 V) antes de ligar qualquer coisa.
 *
 * Alimentação: J4 recebe +5V, +3.3V e +1.8V. Sem o MMB0 você fornece esses
 * trilhos externamente. O próprio guia da TI recomenda alimentar por bateria
 * para reduzir captação de 50/60 Hz.
 */

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"
#include <stdio.h>
#include <string.h>


static const char *TAG = "ads1299";

/* ---------------- Pinos (ajuste ao seu devkit) ---------------- */
/* GPIO 6/7/2 são pinos IOMUX do SPI2 no C6. Evite os strapping
 * (GPIO 8, 9, 15) e os do USB-JTAG (GPIO 12, 13). */
#define PIN_SCLK 6
#define PIN_MOSI 7 /* -> DIN  */
#define PIN_MISO 2 /* <- DOUT */
#define PIN_CS 10
#define PIN_DRDY 3
#define PIN_RST 11
#define PIN_START 18 /* -1 para não usar o pino e comandar por SPI */

#define ADS_SPI_HZ 2000000 /* 2 MHz é folgado e seguro para 250 SPS */

/* tCLK = 1/2.048 MHz = 488 ns. Vários requisitos são "4 tCLK" ≈ 2 us. */
#define T4CLK_US 2

/* ---------------- Comandos ---------------- */
#define CMD_WAKEUP 0x02
#define CMD_STANDBY 0x04
#define CMD_RESET 0x06
#define CMD_START 0x08
#define CMD_STOP 0x0A
#define CMD_RDATAC 0x10
#define CMD_SDATAC 0x11
#define CMD_RDATA 0x12
#define CMD_RREG 0x20
#define CMD_WREG 0x40

/* ---------------- Registradores ---------------- */
#define REG_ID 0x00
#define REG_CONFIG1 0x01
#define REG_CONFIG2 0x02
#define REG_CONFIG3 0x03
#define REG_CH1SET 0x05
#define REG_MISC1 0x15

#define ADS1299_ID 0x3E /* 8 canais. -4 = 0x1E, -6 = 0x2E */

#define N_CHAN 8
#define FRAME_BYTES (3 + 3 * N_CHAN) /* 3 status + 8 x 24 bits = 27 */

/* Ganho 24, VREF interna 4.5 V -> 4.5 / (24 * 2^23) V por LSB */
#define UV_PER_LSB (4.5e6f / (24.0f * 8388608.0f)) /* ~0.02235 uV */

static spi_device_handle_t s_ads;
static TaskHandle_t s_task;

/* ---------------- Primitivas ---------------- */

static inline void cs_low(void) {
  gpio_set_level(PIN_CS, 0);
  ets_delay_us(1);
}
static inline void cs_high(void) {
  ets_delay_us(T4CLK_US);
  gpio_set_level(PIN_CS, 1);
}

/* Transferência crua, CS já deve estar baixo. */
static void ads_xfer(const uint8_t *tx, uint8_t *rx, size_t len) {
  spi_transaction_t t = {
      .length = len * 8,
      .tx_buffer = tx,
      .rx_buffer = rx,
  };
  ESP_ERROR_CHECK(spi_device_polling_transmit(s_ads, &t));
}

static void ads_cmd(uint8_t cmd) {
  cs_low();
  ads_xfer(&cmd, NULL, 1);
  cs_high();
  ets_delay_us(T4CLK_US);
}

static void ads_wreg(uint8_t addr, uint8_t val) {
  uint8_t tx[3] = {(uint8_t)(CMD_WREG | addr), 0x00, val};
  cs_low();
  ads_xfer(tx, NULL, sizeof(tx));
  cs_high();
  ets_delay_us(T4CLK_US);
}

static uint8_t ads_rreg(uint8_t addr) {
  uint8_t tx[3] = {(uint8_t)(CMD_RREG | addr), 0x00, 0x00};
  uint8_t rx[3] = {0};
  cs_low();
  ads_xfer(tx, rx, sizeof(tx));
  cs_high();
  ets_delay_us(T4CLK_US);
  return rx[2];
}

/* ---------------- DRDY ---------------- */

static void IRAM_ATTR drdy_isr(void *arg) {
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &hp);
  if (hp)
    portYIELD_FROM_ISR();
}

/* ---------------- Inicialização ---------------- */

static void ads_hw_init(void) {
  gpio_config_t out = {
      .pin_bit_mask =
          (1ULL << PIN_CS) | (1ULL << PIN_RST) | (1ULL << PIN_START),
      .mode = GPIO_MODE_OUTPUT,
  };
  gpio_config(&out);
  gpio_set_level(PIN_CS, 1);
  gpio_set_level(PIN_RST, 1);
  gpio_set_level(PIN_START, 0);

  gpio_config_t in = {
      .pin_bit_mask = (1ULL << PIN_DRDY),
      .mode = GPIO_MODE_INPUT,
      .intr_type = GPIO_INTR_NEGEDGE,
  };
  gpio_config(&in);

  spi_bus_config_t bus = {
      .mosi_io_num = PIN_MOSI,
      .miso_io_num = PIN_MISO,
      .sclk_io_num = PIN_SCLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = 64,
  };
  ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

  spi_device_interface_config_t dev = {
      .clock_speed_hz = ADS_SPI_HZ,
      .mode = 1,          /* CPOL=0, CPHA=1 — exigido pelo ADS1299 */
      .spics_io_num = -1, /* CS manual: precisamos segurá-lo baixo */
      .queue_size = 4,
  };
  ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &s_ads));
}

/* Retorna true se o ID bater. */
static bool ads_reset_and_probe(void) {
  vTaskDelay(pdMS_TO_TICKS(1000)); /* deixa as fontes estabilizarem */

  gpio_set_level(PIN_RST, 0);
  ets_delay_us(10); /* >= 2 tCLK */
  gpio_set_level(PIN_RST, 1);
  ets_delay_us(20); /* >= 18 tCLK antes de comandar */

  ads_cmd(CMD_SDATAC); /* obrigatório antes de mexer em registrador */
  ets_delay_us(10);

  uint8_t id = ads_rreg(REG_ID);
  ESP_LOGI(TAG, "ID = 0x%02X (esperado 0x%02X)", id, ADS1299_ID);
  return id == ADS1299_ID;
}

/* mode 0 = entradas em curto (piso de ruído)
 * mode 1 = sinal de teste quadrado interno
 * mode 2 = eletrodo normal                      */
static void ads_configure(int mode) {
  ads_wreg(REG_CONFIG3, 0xE0);    /* referência interna ligada */
  vTaskDelay(pdMS_TO_TICKS(200)); /* VCAP1 tem 1 uF: espere assentar */

  ads_wreg(REG_CONFIG1, 0x96); /* 250 SPS */
  ads_wreg(REG_CONFIG2, (mode == 1) ? 0xD0 : 0xC0);

  uint8_t chset;
  switch (mode) {
  case 0:
    chset = 0x61;
    break; /* ganho 24, MUX=001 curto interno */
  case 1:
    chset = 0x65;
    break; /* ganho 24, MUX=101 sinal de teste */
  default:
    chset = 0x60;
    break; /* ganho 24, MUX=000 eletrodo normal */
  }
  for (uint8_t ch = 0; ch < N_CHAN; ch++) {
    ads_wreg(REG_CH1SET + ch, chset);
  }

  if (mode == 2) {
    ads_wreg(REG_MISC1, 0x20); /* SRB1 -> entradas negativas */
  }
}

/* ---------------- Aquisição ---------------- */

static inline int32_t be24_to_i32(const uint8_t *p) {
  int32_t v = ((int32_t)p[0] << 16) | ((int32_t)p[1] << 8) | p[2];
  if (v & 0x800000)
    v |= 0xFF000000; /* extensão de sinal */
  return v;
}

static void ads_task(void *arg) {
  uint8_t rx[FRAME_BYTES];
  int32_t raw[N_CHAN];
  uint32_t n = 0;

  ads_hw_init();

  if (!ads_reset_and_probe()) {
    ESP_LOGE(TAG, "ADS1299 não respondeu. Confira DVDD (JP24), GND comum e a "
                  "fiação do J3.");
    vTaskDelete(NULL);
  }

  ads_configure(0); /* comece pelo curto interno */

  ESP_ERROR_CHECK(gpio_install_isr_service(0));
  ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_DRDY, drdy_isr, NULL));

  gpio_set_level(PIN_START, 1);
  ads_cmd(CMD_RDATAC);

  while (1) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    cs_low();
    ads_xfer(NULL, rx, FRAME_BYTES);
    cs_high();

    for (int c = 0; c < N_CHAN; c++) {
      raw[c] = be24_to_i32(&rx[3 + 3 * c]);
    }

    if (++n % 250 == 0) { /* 1 log por segundo a 250 SPS */
      ESP_LOGI(TAG, "ch1=%.2f uV  ch2=%.2f uV  status=%02X%02X%02X",
               raw[0] * UV_PER_LSB, raw[1] * UV_PER_LSB, rx[0], rx[1], rx[2]);
    }
    /* Daqui em diante: fila -> WiFi/UDP, LSL, SD, o que o experimento pedir. */
  }
}

void app_main(void) {
  xTaskCreate(ads_task, "ads1299", 4096, NULL, 10, &s_task);
}