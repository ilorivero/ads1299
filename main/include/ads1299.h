#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * Comandos SPI do ADS1299
 * -------------------------------------------------------------------------- */
#define ADS1299_CMD_WAKEUP     0x02  // Sai do modo standby
#define ADS1299_CMD_STANDBY    0x04  // Entra em modo standby
#define ADS1299_CMD_RESET      0x06  // Reinicia registradores para valores padrão
#define ADS1299_CMD_START      0x08  // Inicia conversões
#define ADS1299_CMD_STOP       0x0A  // Para conversões
#define ADS1299_CMD_RDATAC     0x10  // Modo leitura contínua (Read Data Continuous)
#define ADS1299_CMD_SDATAC     0x11  // Cancela leitura contínua (Stop Read Continuous)
#define ADS1299_CMD_RDATA      0x12  // Lê dados pontualmente
#define ADS1299_CMD_RREG       0x20  // Leitura de registrador (0x20 | addr)
#define ADS1299_CMD_WREG       0x40  // Escrita de registrador (0x40 | addr)

/* --------------------------------------------------------------------------
 * Mapa de Registradores do ADS1299
 * -------------------------------------------------------------------------- */
#define ADS1299_REG_ID         0x00  // Chip ID (0x3E para ADS1299 8 canais)
#define ADS1299_REG_CONFIG1    0x01  // Taxa de amostragem e modo daisy chain
#define ADS1299_REG_CONFIG2    0x02  // Fonte e amplitude do sinal de teste
#define ADS1299_REG_CONFIG3    0x03  // Referência interna e buffer de referência
#define ADS1299_REG_LOFF       0x04  // Detecção de lead-off
#define ADS1299_REG_CH1SET     0x05  // Configuração do Canal 1
#define ADS1299_REG_CH2SET     0x06  // Configuração do Canal 2
#define ADS1299_REG_CH3SET     0x07  // Configuração do Canal 3
#define ADS1299_REG_CH4SET     0x08  // Configuração do Canal 4
#define ADS1299_REG_CH5SET     0x09  // Configuração do Canal 5
#define ADS1299_REG_CH6SET     0x0A  // Configuração do Canal 6
#define ADS1299_REG_CH7SET     0x0B  // Configuração do Canal 7
#define ADS1299_REG_CH8SET     0x0C  // Configuração do Canal 8
#define ADS1299_REG_BIAS_SENSP 0x0D  // Seleção de sinal positivo para bias
#define ADS1299_REG_BIAS_SENSN 0x0E  // Seleção de sinal negativo para bias
#define ADS1299_REG_LOFF_SENSP 0x0F  // Seleção lead-off positivo
#define ADS1299_REG_LOFF_SENSN 0x10  // Seleção lead-off negativo
#define ADS1299_REG_LOFF_FLIP  0x11  // Controle de polaridade lead-off
#define ADS1299_REG_LOFF_STATP 0x12  // Status lead-off positivo
#define ADS1299_REG_LOFF_STATN 0x13  // Status lead-off negativo
#define ADS1299_REG_GPIO       0x14  // Controle de pinos GPIO
#define ADS1299_REG_MISC1      0x15  // Conexão SRB1 e oscilador
#define ADS1299_REG_MISC2      0x16  // Configurações diversas
#define ADS1299_REG_CONFIG4    0x17  // Lead-off comparador e canal único

/* IDs conhecidos */
#define ADS1299_ID_8CHAN       0x3E  // ADS1299 (8 canais)
#define ADS1299_ID_4CHAN       0x1E  // ADS1299-4 (4 canais)
#define ADS1299_ID_6CHAN       0x2E  // ADS1299-6 (6 canais)

#define ADS1299_NUM_CHANNELS   8
#define ADS1299_FRAME_BYTES    (3 + (3 * ADS1299_NUM_CHANNELS)) // 27 bytes

/* Fator de conversão: VREF=4.5V interna, Ganho=24, Resolução 24 bits (2^23 - 1) */
#define ADS1299_UV_PER_LSB     (4.5e6f / (24.0f * 8388608.0f)) // ~0.02235174 uV

/* Modos de teste/aquisição */
typedef enum {
    ADS1299_MODE_SHORTED = 0,     // Entradas em curto (avaliação do piso de ruído)
    ADS1299_MODE_TEST_SIGNAL = 1, // Sinal de teste de onda quadrada interno (1 Hz / 2 Hz)
    ADS1299_MODE_NORMAL = 2       // Eletrodos normais (comum referenciado via SRB1)
} ads1299_input_mode_t;

/* Configuração de hardware */
typedef struct {
    spi_host_device_t spi_host;   // Ex: SPI2_HOST
    int pin_sclk;                 // Pino SCLK do SPI
    int pin_mosi;                 // Pino MOSI (ESP -> ADS1299 DIN)
    int pin_miso;                 // Pino MISO (ADS1299 DOUT -> ESP)
    int pin_cs;                   // Pino Chip Select (/CS)
    int pin_drdy;                 // Pino Data Ready (/DRDY)
    int pin_rst;                  // Pino Reset (/RESET) ou -1 se não conectado
    int pin_start;                // Pino START ou -1 se controlado por comando SPI
    uint32_t spi_freq_hz;         // Frequência do SPI (ex: 2000000 = 2 MHz)
} ads1299_config_t;

/* Estrutura com os dados convertidos de 1 frame de amostragem */
typedef struct {
    uint32_t status_raw;          // Palavra de status de 24 bits (3 bytes)
    int32_t  raw[ADS1299_NUM_CHANNELS];     // Amostras brutas (24 bits complemento de 2)
    float    voltage_uv[ADS1299_NUM_CHANNELS]; // Tensão calculada em microvolts (uV)
} ads1299_data_frame_t;

/**
 * @brief Inicializa o barramento SPI, pinos GPIO e interrupção do DRDY.
 * 
 * @param cfg Configurações de pinos e frequência.
 * @param notify_task Tarefa FreeRTOS a ser notificada na borda de descida do DRDY.
 * @return esp_err_t ESP_OK em caso de sucesso.
 */
esp_err_t ads1299_init(const ads1299_config_t *cfg, TaskHandle_t notify_task);

/**
 * @brief Executa ciclo de reset por hardware/software e valida o ID do ADS1299.
 * 
 * @param out_id Ponteiro para receber o ID lido (pode ser NULL).
 * @return true se o ID for compatível (ADS1299 8, 6 ou 4 canais), false caso contrário.
 */
bool ads1299_reset_and_probe(uint8_t *out_id);

/**
 * @brief Configura registradores do ADS1299 para o modo de operação desejado.
 * 
 * @param mode Modo (Curto interno, Sinal de Teste ou Aquisição Normal).
 */
void ads1299_configure_mode(ads1299_input_mode_t mode);

/**
 * @brief Inicia a amostragem contínua (ativa START e envia RDATAC).
 */
void ads1299_start(void);

/**
 * @brief Para a amostragem contínua (envia SDATAC e desativa START).
 */
void ads1299_stop(void);

/**
 * @brief Lê um frame de 27 bytes e converte para amostras brutas e microvolts.
 * 
 * @param out_frame Ponteiro para a estrutura de saída.
 * @return esp_err_t ESP_OK se lido com sucesso.
 */
esp_err_t ads1299_read_frame(ads1299_data_frame_t *out_frame);

/**
 * @brief Envia um comando de 1 byte via SPI.
 */
void ads1299_cmd(uint8_t cmd);

/**
 * @brief Escreve em um registrador do ADS1299.
 */
void ads1299_wreg(uint8_t addr, uint8_t val);

/**
 * @brief Lê o valor de um registrador do ADS1299.
 */
uint8_t ads1299_rreg(uint8_t addr);

#ifdef __cplusplus
}
#endif
