# ADS1299 EEG Acquisition - Projeto ESP-IDF

Projeto em **C nativo (ESP-IDF)** para aquisição de sinais eletroencefalográficos (EEG) de alta precisão com o conversor analógico-digital de 24 bits **Texas Instruments ADS1299** (ou módulo ADS1299EEG-FE).

---

## 📁 Estrutura do Projeto

```
ads1299/
├── CMakeLists.txt              # Arquivo de configuração raiz do CMake
├── sdkconfig.defaults          # Configurações padrão do ESP-IDF
├── .gitignore                  # Arquivos e pastas ignoradas pelo Git
├── README.md                   # Documentação do projeto e guia de pinagem
└── main/
    ├── CMakeLists.txt          # Registro do componente main
    ├── main.c                  # Aplicação principal (FreeRTOS Task e loop)
    ├── ads1299.c               # Implementação do driver ADS1299
    └── include/
        └── ads1299.h           # Declarações, registradores, comandos e tipos
```

---

## ⚡ Conexões de Hardware (ADS1299EEG-FE / Módulo ADS1299)

### 1. Conector J3 do ADS1299EEG-FE:

| Pino ADS1299 (J3) | Sinal | ESP32-C6 (Padrão) | ESP32 Clássico | ESP32-S3 | Descrição |
|---|---|---|---|---|---|
| **J3-3** | `CLK` (SCLK) | **GPIO 6** | GPIO 18 | GPIO 12 | Clock do barramento SPI |
| **J3-11** | `DIN` (MOSI) | **GPIO 7** | GPIO 23 | GPIO 11 | ESP envia comandos ao ADS1299 |
| **J3-13** | `DOUT` (MISO) | **GPIO 2** | GPIO 19 | GPIO 13 | ADS1299 envia dados ao ESP |
| **J3-7** | `/CS` | **GPIO 10** | GPIO 5 | GPIO 10 | Chip Select (ativo em nível baixo) |
| **J3-15** | `/DRDY` | **GPIO 3** | GPIO 4 | GPIO 4 | Sinal de dados prontos (interrupção) |
| **J3-8** | `/RESET` | **GPIO 11** | GPIO 21 | GPIO 5 | Reset por hardware (opcional) |
| **J3-1** | `START` | **GPIO 18** | GPIO 22 | GPIO 6 | Início de conversão (opcional) |
| **J3-4, 10, 18** | `GND` | **GND** | **GND** | **GND** | **GND Comum Obrigatório** |

> ⚠️ **ATENÇÃO COM A TENSÃO LÓGICA (DVDD):**
> No ADS1299EEG-FE, garanta que o jumper **JP24** esteja na posição **2-3** (DVDD = **3.3V**). Se estiver em 1-2 (1.8V), os níveis lógicos do ESP32 podem danificar o chip.

---

## 🚀 Como Compilar e Gravar

### Pré-requisitos
Ter o ambiente **ESP-IDF v4.4+ ou v5.x** instalado e configurado no terminal (`export.bat` / `. ./export.sh`).

### Passo a Passo

1. **Defina o chip de destino (Target):**
   ```bash
   # Para ESP32-C6
   idf.py set-target esp32c6

   # Ou para ESP32 padrão
   idf.py set-target esp32

   # Ou para ESP32-S3
   idf.py set-target esp32s3
   ```

2. **Compilar:**
   ```bash
   idf.py build
   ```

3. **Gravar e Abrir o Monitor Serial:**
   *(Substitua `COMx` pela porta serial do seu ESP32, ex: `COM3` ou `/dev/ttyUSB0`)*
   ```bash
   idf.py -p COMx flash monitor
   ```

---

## 🛠️ Modos de Operação do Driver

No arquivo [main.c](file:///c:/Users/ilori/ads1299/main/main.c), você pode alterar a função `ads1299_configure_mode()`:

1. **`ADS1299_MODE_SHORTED`** (Entradas em curto):
   - Conecta internamente as entradas positiva e negativa de cada canal.
   - Ideal para medir o **ruído térmico residual** e a calibração do offset dos canais.
2. **`ADS1299_MODE_TEST_SIGNAL`** (Sinal de Teste Interno):
   - Gera internamente uma onda quadrada de calibração ($\pm 1$ mV em 1 Hz ou 2 Hz).
   - Ideal para validar ganhos e integridade do barramento SPI.
3. **`ADS1299_MODE_NORMAL`** (Aquisição de Eletrodos Normal):
   - Configura ganho $\times 24$, taxa de 250 SPS, referência interna de 4.5 V ligada e roteamento de referência unipolar via **SRB1**.
