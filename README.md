# TunelESP32BLE

Firmware **200 Hz** para **LOLIN32 Lite** (gravação em cartão microSD + proteção de bateria) e interface web **PWA single-page** em tema claro via **Bluetooth Low Energy (BLE)** para o túnel sensorizado de contagem de formigas (*Atta sexdens*).

## 1. Instalação (ESP32 / Arduino IDE)

### Requisitos
- **Arduino IDE** com o pacote de placas **ESP32 (Espressif)** instalado.
- Biblioteca **ArduinoJson** instalada pelo Gerenciador de Bibliotecas (compatível com v6 e v7).

### Passos
1. Confira/edite a senha BLE em `EWBSecret.h` (ignorado no Git; há um modelo em `EWBSecret.h.example`):
   ```cpp
   const char* AUTH_PASSWORD = "tunel2026";
   ```
2. Abra `TunelESP32BLE.ino` na Arduino IDE e configure:
   - **Placa:** `WEMOS LOLIN32 Lite` (ou `ESP32 Dev Module`)
   - **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)` *(necessário por causa de BLE + SD)*
   - **CPU Frequency:** `80 MHz`, `160 MHz` ou `240 MHz`
3. Faça o upload.

### Pinagem (LOLIN32 Lite)
| Pino | Função |
|---|---|
| `GPIO 34 / 35 / 32` | Fototransistores `TIL78` (`S1 / S2 / S3`, ADC1) |
| `GPIO 33` | Divisor de tensão da bateria (`100 kΩ / 100 kΩ`, ADC1) |
| `GPIO 25` | Base de `Q1` (`BC337` / `BC548`) — chaveamento dos 3 `TIL32` |
| `GPIO 2` | LED externo — **indicador de obstrução (`≥ bloqueio_led`)** em tempo real |
| `GPIO 22` | LED interno da placa (ativo em `LOW`) — piscada lenta = gravando; rápida = erro SD |
| `GPIO 5 / 18 / 19 / 23` | microSD SPI (`CS / SCK / MISO / MOSI`, Catalex modificado para `3,3 V`) |

---

## 2. Como Usar a Interface PWA (`index.html`)

A interface usa **Web Bluetooth**, que requer **HTTPS** (ex.: GitHub Pages, instalável no celular como PWA) em **Chrome** ou **Edge** (Android/Desktop).

1. **Aba `Conexão`:** informe a senha de `EWBSecret.h` (pode salvar localmente no celular/navegador) e clique em **Conectar ao Túnel (`Tunel-Atta-01`)**. Ao conectar, a **data e hora local** do dispositivo é sincronizada automaticamente em milissegundos com a ESP32.
2. **Aba `Monitor`:** controle de gravação (`Iniciar / Parar`), `Recalibrar Base`, `Ligar / Desligar IR`, osciloscópio e barras em tempo real dos 3 sensores (~10 Hz). O tempo de sessão, o estado (`STANDBY`/`GRAVANDO`) e a tensão da bateria ficam sempre visíveis no topo direito.
3. **Aba `Parâmetros`:** ajuste dos parâmetros de aquisição e energia salvos automaticamente na flash (NVS).
4. **Aba `Sistema`:** lista de arquivos no microSD, `Reiniciar ESP32` e `Entrar em Deep Sleep`.

---

## 3. Parâmetros configuráveis (NVS)

| Parâmetro | Descrição | Padrão | Faixa |
|---|---|---:|---|
| `num_sensores` | Canais ativos | `3` | `1 – 3` |
| `min_arquivo` | Duração de cada arquivo `.csv` | `20 min` | `1 – 180 min` |
| `bloqueio_led` | Fração de bloqueio para acender o LED (`GPIO 2`) | `0.80` | `0.10 – 0.95` |
| `vbat_corte` | Tensão de corte para *deep sleep* (após 20 s) | `3.30 V` | `3.00 – 3.80 V` |
| `fator_vbat` | Fator de calibração do divisor `100k/100k` | `2.00` | `1.50 – 2.50` |
| `usar_modulacao` | `0` = contínuo, `1` = modulado via `GPIO 25` | `0` | `0 – 1` |
| `auto_gravar` | `0` = standby ao ligar, `1` = gravar ao ligar | `0` | `0 – 1` |

---

## 4. Formato dos arquivos gravados no microSD (hora local)

Cada trecho de gravação (`min_arquivo` minutos) gera exatamente **1 arquivo de dados** e **1 arquivo de log**:

- **Dados:** `cont_HH-MM-SS_DD_MM_AA.csv` *(FAT32 não permite `:` em nomes de arquivo, por isso usa `-`)*
  ```csv
  t,s1,s2,s3
  0,2012,1985,2040
  5,2010,1988,2039
  10,2015,1982,2041
  ```
  (`t` em milissegundos inteiros relativos ao início do arquivo.)

- **Log:** `log_HH-MM-SS_DD_MM_AA.txt`
  ```text
  Inicio: 08:45:02:137
  Fim: 09:05:02:142
  ```
  (Horário local obtido do celular via BLE no formato `HH:MM:SS:mmm`.)
