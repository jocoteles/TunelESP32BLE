# TunelESP32BLE

Firmware **200 Hz** para **LOLIN32 Lite** (gravação em cartão microSD + proteção de bateria) e interface web **PWA single-page** via **Bluetooth Low Energy (BLE)** para o túnel sensorizado de contagem de fragmentos foliares (*Atta sexdens*).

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
   - **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)` *(importante por causa de BLE + SD)*
   - **CPU Frequency:** `80 MHz` ou `160 MHz` (ou `240 MHz`)
3. Faça o upload.

### Pinagem (LOLIN32 Lite — conforme `Tunel_v1/kicad/tunel_v1.pdf`)
| Pino | Função |
|---|---|
| `GPIO 34 / 35 / 32` | Fototransistores `TIL78` (`S1 / S2 / S3`, ADC1) |
| `GPIO 33` | Divisor de tensão da bateria (`100 kΩ / 100 kΩ`, ADC1) |
| `GPIO 25` | Base de `Q1` (`BC337` / `BC548`) — chaveamento dos 3 `TIL32` |
| `GPIO 2` | LED externo — **indicador de obstrução (`≥ 80%`)** em tempo real |
| `GPIO 22` | LED interno da placa (ativo em `LOW`) — piscada lenta = gravando; rápida = erro SD |
| `GPIO 5 / 18 / 19 / 23` | microSD SPI (`CS / SCK / MISO / MOSI`, Catalex modificado para `3,3 V`) |

---

## 2. Como Usar a Interface PWA (`index.html`)

A interface usa **Web Bluetooth**, que requer **HTTPS** (ex.: GitHub Pages, instalável no celular como PWA) ou **`http://localhost`** em **Chrome** ou **Edge** (Android/Desktop):

```bash
cd Tunel_v1/TunelESP32BLE
python3 -m http.server 8000
# Abra http://localhost:8000 no Chrome ou Edge
```

1. **Aba `Conexão`:** informe a senha de `EWBSecret.h` (com **"Lembrar senha neste dispositivo"** marcado, ela fica salva localmente no navegador/celular) e clique em **Conectar ao Túnel (`Tunel-Atta-01`)**. Ao conectar, a data/hora do celular é sincronizada automaticamente com a ESP32.
2. **Aba `Monitor`:** visualize o osciloscópio e as barras dos 3 sensores em tempo real (~10 Hz), a bateria, o estado do LED de obstrução e os botões rápidos (**Iniciar/Parar Gravação**, **Marcar Sincronia**, **Recalibrar Base** e **LEDs IR ON/OFF**).
3. **Aba `Parâmetros`:** ajuste parâmetros salvos automaticamente na memória flash (NVS) da ESP32.
4. **Aba `Sistema`:** consulte os arquivos gravados no microSD, reinicie a placa ou coloque-a em **Deep Sleep** com segurança.

---

## 3. Parâmetros configuráveis (NVS)

| Parâmetro | Descrição | Padrão | Faixa |
|---|---|---:|---|
| `num_sensores` | Canais ativos | `3` | `1 – 3` |
| `min_arquivo` | Duração de cada parte `.csv` | `20 min` | `1 – 180 min` |
| `bloqueio_led` | Fração de bloqueio para acender o LED (`GPIO 2`) | `0.80` | `0.10 – 0.95` |
| `vbat_corte` | Tensão de corte para *deep sleep* (após 20 s) | `3.30 V` | `3.00 – 3.80 V` |
| `fator_vbat` | Fator de calibração do divisor `100k/100k` | `2.00` | `1.50 – 2.50` |
| `usar_modulacao` | `0` = contínuo, `1` = modulado via `GPIO 25` | `0` | `0 – 1` |
| `auto_gravar` | `0` = standby ao ligar, `1` = gravar ao ligar | `0` | `0 – 1` |
| `z1`, `z2`, `z3` | Posições longitudinais dos sensores (mm) | `-20, 0, 20` | `-100 – 100` |
| `altura_mm` | Altura dos feixes (mm) | `6.0` | `1 – 50` |
| `nota_sessao` | Anotação gravada no `.meta.json` | `""` | até 60 chars |

---

## 4. Formato dos arquivos gravados no microSD

Totalmente compatível com `python -m antflow analyze` (em `simulacao_fluxo/`):
- `S001_P00.csv` — `t_us,S1,S2,S3` a `200 Hz` (nova parte `P01, P02...` a cada `min_arquivo` minutos)
- `S001_P00.meta.json` — metadados dos sensores, data/hora UTC sincronizada e nota da sessão
- `S001_sinc.csv` — marcações de sincronia via BLE + leitura periódica de bateria (60 s)
