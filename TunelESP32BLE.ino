/*
  =============================================================================
  TunelESP32BLE - Contador de fragmentos foliares (Atta sexdens)
  Placa: LOLIN32 Lite (v1.0.0) | Amostragem: 200 Hz | microSD + BLE PWA
  =============================================================================

  Hardware (conforme Tunel_v1/kicad/tunel_v1.pdf):
    - GPIO 34, 35, 32 : Fototransistores TIL78 (S1, S2, S3 — ADC1)
    - GPIO 33         : Divisor da bateria 100k/100k (VBAT_SENSE — ADC1)
    - GPIO 25         : Controle dos 3 LEDs IR TIL32 via Q1 (BC337/BC548)
    - GPIO 2          : LED externo (indicador de obstrucao >= bloqueio_led)
    - GPIO 22         : LED interno da LOLIN32 Lite (ativo em LOW — status SD)
    - GPIO 5/18/19/23 : Modulo microSD Catalex modificado p/ 3,3V (CS/SCK/MISO/MOSI)

  Arquitetura dual-core:
    - Nucleo 0 : Pilha BLE (EWBServer)
    - Nucleo 1 : Tarefa de amostragem fixa em 200 Hz (prio 5) + loop() SD/controle

  Arduino IDE:
    - Placa: "WEMOS LOLIN32 Lite" (ou "ESP32 Dev Module")
    - Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
    - CPU Frequency: 80 MHz ou 160 MHz (ou 240 MHz)
    - Bibliotecas: ArduinoJson (BLEDevice, SD, SPI e Preferences ja vem no pacote ESP32)
*/

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <sys/time.h>
#include <time.h>
#include "driver/gpio.h"
#include "esp_sleep.h"

#include "EWBServer.h"
#include "EWBSecret.h"

// ============================== HARDWARE ====================================
const char* DEVICE_NAME     = "Tunel-Atta-01";
const char* PREFS_NAMESPACE = "tunel_atta";

const int PINO_SENSOR[3] = {34, 35, 32};
const int PINO_BATERIA   = 33;
const int PINO_LEDS_IR   = 25;
const int PINO_LED_OBS   = 2;    // LED externo: acende em HIGH com obstrucao >= 80%
const int PINO_LED_INT   = 22;   // LED interno LOLIN32 Lite: acende em LOW
const int PINO_SD_CS     = 5;

const int  FS_HZ              = 200;   // taxa fixa de amostragem por canal
const int  MEDIAS_POR_LEITURA = 4;     // media por amostra em 200 Hz
const int  ESPERA_LED_US      = 150;   // tempo de resposta no modo modulado
const int  BASE_MINIMA        = 100;   // ignora canal escuro/desconectado no LED
const bool SINAL_INVERTIDO    = true;  // emissor comum: 4095 - leitura cresce com luz
// ============================================================================

// ==================== PARAMETROS CONFIGURAVEIS (NVS/BLE) ====================
int   numSensores   = 3;
float posZ[3]       = {-20.0f, 0.0f, 20.0f};
float alturaMm      = 6.0f;
float bloqueioLed   = 0.80f;   // 80% de bloqueio -> luz <= 20% da base
float vbatCorte     = 3.30f;   // corte p/ deep sleep
float fatorVbat     = 2.00f;   // divisor 100k/100k
int   minArquivo    = 20;      // padrao: 20 min por arquivo CSV
int   usarModulacao = 0;       // padrao: 0 (continuo)
int   autoGravar    = 0;       // padrao: 0 (inicia em standby)
char  notaSessao[64] = "";

VariableConfig configurableVariables[] = {
  {"num_sensores",   TYPE_INT,    3,    0.0f,  "", 1.0f,    3.0f,   true},
  {"z1",             TYPE_FLOAT,  0,  -20.0f,  "", -100.0f, 100.0f, true},
  {"z2",             TYPE_FLOAT,  0,    0.0f,  "", -100.0f, 100.0f, true},
  {"z3",             TYPE_FLOAT,  0,   20.0f,  "", -100.0f, 100.0f, true},
  {"altura_mm",      TYPE_FLOAT,  0,    6.0f,  "", 1.0f,    50.0f,  true},
  {"bloqueio_led",   TYPE_FLOAT,  0,    0.80f, "", 0.10f,   0.95f,  true},
  {"vbat_corte",     TYPE_FLOAT,  0,    3.30f, "", 3.00f,   3.80f,  true},
  {"fator_vbat",     TYPE_FLOAT,  0,    2.00f, "", 1.50f,   2.50f,  true},
  {"min_arquivo",    TYPE_INT,   20,    0.0f,  "", 1.0f,    180.0f, true},
  {"usar_modulacao", TYPE_INT,    0,    0.0f,  "", 0.0f,    1.0f,   true},
  {"auto_gravar",    TYPE_INT,    0,    0.0f,  "", 0.0f,    1.0f,   true},
  {"nota_sessao",    TYPE_STRING, 0,    0.0f,  "", 0.0f,    0.0f,   false}
};
const int numConfigurableVariables = sizeof(configurableVariables) / sizeof(configurableVariables[0]);

// ========================== ESTADO EM TEMPO REAL ============================
struct Amostra {
  int64_t  t_us;
  uint16_t v[3];
};

EWBServer ewbServer;
Preferences preferences;
QueueHandle_t fila = nullptr;

// Leituras recentes (escritas pela task 200 Hz, lidas pelo loop/BLE)
volatile uint16_t ultS[3]      = {0, 0, 0};
volatile uint16_t baseS[3]     = {0, 0, 0};
volatile bool     ultBloqueado = false;
volatile uint32_t eventosSessao = 0;
volatile uint32_t perdidas     = 0;

// Flags de controle compartilhadas (BLE seta, loop() executa com seguranca)
volatile bool gravando      = false;
volatile bool ledsIrLigados = true;
volatile bool streamAtivo   = false;
volatile bool sdOk          = false;
volatile bool relogioSinc   = false;

volatile bool reqRecStart   = false;
volatile bool reqRecStop    = false;
volatile bool reqRecal      = false;
volatile bool reqListSd     = false;
volatile bool reqSleep      = false;
volatile bool reqReboot     = false;
volatile bool reqMark       = false;
volatile bool reqIrChange   = false;
volatile bool reqIrState    = true;
volatile bool reqTimeSync   = false;
volatile int64_t reqEpochSec = 0;
char reqMarkLabel[40]       = "marcacao_ble";

// Estado dos arquivos SD
File arquivo;
File arquivoSinc;
int  sessao = 0;
int  parte  = -1;
int64_t t0SessaoUs    = 0;
bool    primeiraAmostra = true;

char     bufCsv[4096];
size_t   nbuf = 0;
uint32_t ultimoFlushMs = 0;
uint32_t ultimoSincMs  = 0;
uint32_t ultimoStreamMs = 0;
uint32_t ultimoVbatMs  = 0;
uint32_t ultimoLedIntMs = 0;
bool     ledIntEstado  = false;

float vbatAtualV     = 0.0f;
int   contVbatBaixa  = 0;
const int LEITURAS_CORTE_VBAT = 10; // 10 x 2 s = 20 s consecutivos abaixo do corte

// =============================== UTILITARIOS ================================
void setLedInterno(bool aceso) {
  digitalWrite(PINO_LED_INT, aceso ? LOW : HIGH); // LOLIN32 Lite: ativo em LOW
}

void formatarDataHoraISO(char* out, size_t n) {
  if (!relogioSinc) {
    snprintf(out, n, "nao_sinc");
    return;
  }
  time_t agora = time(nullptr);
  struct tm tmUtc;
  gmtime_r(&agora, &tmUtc);
  strftime(out, n, "%Y-%m-%dT%H:%M:%SZ", &tmUtc);
}

float lerBateriaV() {
  uint32_t soma_mV = 0;
  for (int i = 0; i < 8; i++) {
    soma_mV += analogReadMilliVolts(PINO_BATERIA);
  }
  return ((soma_mV / 8.0f) * fatorVbat) / 1000.0f;
}

static inline uint16_t lerCanalMedia(int pino) {
  uint32_t soma = 0;
  for (int i = 0; i < MEDIAS_POR_LEITURA; i++) {
    soma += analogRead(pino);
  }
  uint16_t raw = soma / MEDIAS_POR_LEITURA;
  return SINAL_INVERTIDO ? (4095 - raw) : raw;
}

void recalibrarBase() {
  bool irAntes = ledsIrLigados;
  if (!usarModulacao && !irAntes) {
    ledsIrLigados = true;
    digitalWrite(PINO_LEDS_IR, HIGH);
    delay(80);
  }
  uint32_t soma[3] = {0, 0, 0};
  const int N = 32;
  for (int i = 0; i < N; i++) {
    for (int c = 0; c < 3; c++) soma[c] += ultS[c];
    delay(10);
  }
  for (int c = 0; c < 3; c++) baseS[c] = (uint16_t)(soma[c] / N);
  Serial.printf("Base recalibrada: S1=%u  S2=%u  S3=%u\n", baseS[0], baseS[1], baseS[2]);
}

// =============================== FLASH (NVS) ================================
void syncConfigurableVariables() {
  configurableVariables[0].intValue   = numSensores;
  configurableVariables[1].floatValue = posZ[0];
  configurableVariables[2].floatValue = posZ[1];
  configurableVariables[3].floatValue = posZ[2];
  configurableVariables[4].floatValue = alturaMm;
  configurableVariables[5].floatValue = bloqueioLed;
  configurableVariables[6].floatValue = vbatCorte;
  configurableVariables[7].floatValue = fatorVbat;
  configurableVariables[8].intValue   = minArquivo;
  configurableVariables[9].intValue   = usarModulacao;
  configurableVariables[10].intValue  = autoGravar;
  strncpy(configurableVariables[11].stringValue, notaSessao, sizeof(configurableVariables[11].stringValue) - 1);
}

void loadParamsFromFlash() {
  if (!preferences.begin(PREFS_NAMESPACE, true)) {
    syncConfigurableVariables();
    return;
  }
  numSensores   = preferences.getInt("num_sensores",   numSensores);
  posZ[0]       = preferences.getFloat("z1",           posZ[0]);
  posZ[1]       = preferences.getFloat("z2",           posZ[1]);
  posZ[2]       = preferences.getFloat("z3",           posZ[2]);
  alturaMm      = preferences.getFloat("altura_mm",    alturaMm);
  bloqueioLed   = preferences.getFloat("bloqueio_led", bloqueioLed);
  vbatCorte     = preferences.getFloat("vbat_corte",   vbatCorte);
  fatorVbat     = preferences.getFloat("fator_vbat",   fatorVbat);
  minArquivo    = preferences.getInt("min_arquivo",    minArquivo);
  usarModulacao = preferences.getInt("usar_modulacao", usarModulacao);
  autoGravar    = preferences.getInt("auto_gravar",    autoGravar);
  String nota   = preferences.getString("nota_sessao", "");
  strncpy(notaSessao, nota.c_str(), sizeof(notaSessao) - 1);
  notaSessao[sizeof(notaSessao) - 1] = '\0';
  preferences.end();

  numSensores = constrain(numSensores, 1, 3);
  minArquivo  = constrain(minArquivo, 1, 180);
  syncConfigurableVariables();
  Serial.println("NVS: parametros carregados.");
}

void saveParamToFlash(const char* varName) {
  if (!preferences.begin(PREFS_NAMESPACE, false)) return;
  if      (strcmp(varName, "num_sensores")   == 0) preferences.putInt("num_sensores", numSensores);
  else if (strcmp(varName, "z1")             == 0) preferences.putFloat("z1", posZ[0]);
  else if (strcmp(varName, "z2")             == 0) preferences.putFloat("z2", posZ[1]);
  else if (strcmp(varName, "z3")             == 0) preferences.putFloat("z3", posZ[2]);
  else if (strcmp(varName, "altura_mm")      == 0) preferences.putFloat("altura_mm", alturaMm);
  else if (strcmp(varName, "bloqueio_led")   == 0) preferences.putFloat("bloqueio_led", bloqueioLed);
  else if (strcmp(varName, "vbat_corte")     == 0) preferences.putFloat("vbat_corte", vbatCorte);
  else if (strcmp(varName, "fator_vbat")     == 0) preferences.putFloat("fator_vbat", fatorVbat);
  else if (strcmp(varName, "min_arquivo")    == 0) preferences.putInt("min_arquivo", minArquivo);
  else if (strcmp(varName, "usar_modulacao") == 0) preferences.putInt("usar_modulacao", usarModulacao);
  else if (strcmp(varName, "auto_gravar")    == 0) preferences.putInt("auto_gravar", autoGravar);
  else if (strcmp(varName, "nota_sessao")    == 0) preferences.putString("nota_sessao", notaSessao);
  preferences.end();
}

// ============================= CALLBACKS BLE ================================
void onVariableChanged(const char* varName) {
  if      (strcmp(varName, "num_sensores")   == 0) numSensores   = configurableVariables[0].intValue;
  else if (strcmp(varName, "z1")             == 0) posZ[0]       = configurableVariables[1].floatValue;
  else if (strcmp(varName, "z2")             == 0) posZ[1]       = configurableVariables[2].floatValue;
  else if (strcmp(varName, "z3")             == 0) posZ[2]       = configurableVariables[3].floatValue;
  else if (strcmp(varName, "altura_mm")      == 0) alturaMm      = configurableVariables[4].floatValue;
  else if (strcmp(varName, "bloqueio_led")   == 0) bloqueioLed   = configurableVariables[5].floatValue;
  else if (strcmp(varName, "vbat_corte")     == 0) vbatCorte     = configurableVariables[6].floatValue;
  else if (strcmp(varName, "fator_vbat")     == 0) fatorVbat     = configurableVariables[7].floatValue;
  else if (strcmp(varName, "min_arquivo")    == 0) minArquivo    = configurableVariables[8].intValue;
  else if (strcmp(varName, "usar_modulacao") == 0) {
    usarModulacao = configurableVariables[9].intValue;
    reqIrState = ledsIrLigados;
    reqIrChange = true;
  }
  else if (strcmp(varName, "auto_gravar")    == 0) autoGravar    = configurableVariables[10].intValue;
  else if (strcmp(varName, "nota_sessao")    == 0) {
    strncpy(notaSessao, configurableVariables[11].stringValue, sizeof(notaSessao) - 1);
    notaSessao[sizeof(notaSessao) - 1] = '\0';
    for (size_t i = 0; notaSessao[i]; i++) {
      if (notaSessao[i] == '"' || notaSessao[i] == '\\') notaSessao[i] = '_';
    }
  }
  saveParamToFlash(varName);
}

void onBleCommand(const char* cmd, const char* arg) {
  if (strcmp(cmd, "ping") == 0) {
    return;
  } else if (strcmp(cmd, "rec_start") == 0) {
    reqRecStart = true;
  } else if (strcmp(cmd, "rec_stop") == 0) {
    reqRecStop = true;
  } else if (strcmp(cmd, "recal") == 0) {
    reqRecal = true;
  } else if (strcmp(cmd, "ir_on") == 0) {
    reqIrState = true;
    reqIrChange = true;
  } else if (strcmp(cmd, "ir_off") == 0) {
    reqIrState = false;
    reqIrChange = true;
  } else if (strcmp(cmd, "mark") == 0) {
    if (arg && strlen(arg) > 0) {
      strncpy(reqMarkLabel, arg, sizeof(reqMarkLabel) - 1);
      reqMarkLabel[sizeof(reqMarkLabel) - 1] = '\0';
    } else {
      strcpy(reqMarkLabel, "marcacao_ble");
    }
    reqMark = true;
  } else if (strcmp(cmd, "sync_time") == 0 && arg && strlen(arg) > 0) {
    reqEpochSec = strtoll(arg, nullptr, 10);
    reqTimeSync = true;
  } else if (strcmp(cmd, "list_sd") == 0) {
    reqListSd = true;
  } else if (strcmp(cmd, "sleep") == 0) {
    reqSleep = true;
  } else if (strcmp(cmd, "reboot") == 0) {
    reqReboot = true;
  }
}

void onStatusFill(JsonDocument& doc) {
  doc["rec"]   = gravando ? 1 : 0;
  doc["sd_ok"] = sdOk ? 1 : 0;
  doc["ir_on"] = ledsIrLigados ? 1 : 0;
  doc["vbat"]  = roundf(vbatAtualV * 100.0f) / 100.0f;
  doc["ses"]   = sessao;
  doc["part"]  = (parte >= 0) ? parte : 0;
  doc["ev"]    = (uint32_t)eventosSessao;
  doc["lost"]  = (uint32_t)perdidas;
  doc["b1"]    = baseS[0];
  doc["b2"]    = baseS[1];
  doc["b3"]    = baseS[2];
}

void onStreamStart() { streamAtivo = true; }
void onStreamStop()  { streamAtivo = false; }

// ======================== TAREFA 200 Hz (NUCLEO 1) ==========================
void tarefaAmostragem(void*) {
  const TickType_t periodo = pdMS_TO_TICKS(1000 / FS_HZ); // 5 ms
  TickType_t proximo = xTaskGetTickCount();

  bool bloqueadoAnterior = false;
  int64_t ultimoEventoUs = 0;

  for (;;) {
    vTaskDelayUntil(&proximo, periodo);

    Amostra a;
    a.t_us = esp_timer_get_time();
    a.v[0] = a.v[1] = a.v[2] = 0;

    int nSens = numSensores;
    if (nSens < 1) nSens = 1;
    if (nSens > 3) nSens = 3;

    if (usarModulacao && ledsIrLigados) {
      uint16_t aceso[3] = {0, 0, 0}, apagado[3] = {0, 0, 0};
      digitalWrite(PINO_LEDS_IR, HIGH);
      delayMicroseconds(ESPERA_LED_US);
      for (int c = 0; c < nSens; c++) aceso[c] = lerCanalMedia(PINO_SENSOR[c]);
      digitalWrite(PINO_LEDS_IR, LOW);
      delayMicroseconds(ESPERA_LED_US);
      for (int c = 0; c < nSens; c++) apagado[c] = lerCanalMedia(PINO_SENSOR[c]);
      for (int c = 0; c < nSens; c++) {
        a.v[c] = (aceso[c] > apagado[c]) ? (aceso[c] - apagado[c]) : 0;
      }
    } else {
      for (int c = 0; c < nSens; c++) {
        a.v[c] = lerCanalMedia(PINO_SENSOR[c]);
      }
    }

    // Atualiza leituras recentes e LED externo de obstrucao (GPIO 2)
    bool bloqueado = false;
    float fatorRestante = 1.0f - bloqueioLed;
    for (int c = 0; c < 3; c++) {
      ultS[c] = a.v[c];
      if (c < nSens && baseS[c] >= BASE_MINIMA) {
        if (a.v[c] <= (uint16_t)(baseS[c] * fatorRestante)) {
          bloqueado = true;
        }
      }
    }

    ultBloqueado = bloqueado;
    digitalWrite(PINO_LED_OBS, bloqueado ? HIGH : LOW);

    // Contador simples de obstrucoes para telemetria no app (debounce 150 ms)
    if (bloqueado && !bloqueadoAnterior && (a.t_us - ultimoEventoUs) > 150000LL) {
      eventosSessao = eventosSessao + 1;
      ultimoEventoUs = a.t_us;
    }
    bloqueadoAnterior = bloqueado;

    if (gravando && fila != nullptr) {
      if (xQueueSend(fila, &a, 0) != pdTRUE) {
        perdidas = perdidas + 1;
      }
    }
  }
}

// ============================== MICROSD (CSV) ===============================
bool inicializarSD() {
  SD.end();
  delay(20);
  sdOk = SD.begin(PINO_SD_CS);
  Serial.println(sdOk ? "SD: cartao montado com sucesso." : "SD: cartao nao encontrado.");
  return sdOk;
}

int proximaSessao() {
  char nome[32];
  for (int s = 1; s < 1000; s++) {
    snprintf(nome, sizeof(nome), "/S%03d_P00.csv", s);
    if (!SD.exists(nome)) return s;
  }
  return 999;
}

void escreverMeta(const char* nomeMeta) {
  File m = SD.open(nomeMeta, FILE_WRITE);
  if (!m) return;
  char iso[32];
  formatarDataHoraISO(iso, sizeof(iso));

  m.printf("{\n  \"fs\": %d,\n  \"adc_bits\": 12,\n  \"modulated\": %s,\n",
           FS_HZ, usarModulacao ? "true" : "false");
  m.printf("  \"inbound_direction\": \"S1->S%d\",\n  \"source\": \"lolin32_lite_ble\",\n", numSensores);
  m.printf("  \"signal_inverted_by_firmware\": %s,\n", SINAL_INVERTIDO ? "true" : "false");
  m.printf("  \"session\": %d,\n  \"part\": %d,\n", sessao, parte);
  m.printf("  \"datetime_utc\": \"%s\",\n", iso);
  m.printf("  \"notes\": \"%s\",\n", notaSessao);
  m.printf("  \"gates\": [\n");
  for (int c = 0; c < numSensores; c++) {
    m.printf("    {\"name\": \"S%d\", \"z\": %.1f, \"height\": %.1f, \"role\": \"motion\", \"pin\": %d}%s\n",
             c + 1, posZ[c], alturaMm, PINO_SENSOR[c], (c < numSensores - 1) ? "," : "");
  }
  m.printf("  ]\n}\n");
  m.close();
}

void descarregarBuffer() {
  if (nbuf > 0 && arquivo) {
    arquivo.write((const uint8_t*)bufCsv, nbuf);
  }
  nbuf = 0;
}

bool abrirNovaParte() {
  descarregarBuffer();
  if (arquivo) arquivo.close();
  parte++;

  char nome[32], nomeMeta[40];
  snprintf(nome, sizeof(nome), "/S%03d_P%02d.csv", sessao, parte);
  snprintf(nomeMeta, sizeof(nomeMeta), "/S%03d_P%02d.meta.json", sessao, parte);

  arquivo = SD.open(nome, FILE_WRITE);
  if (!arquivo) {
    Serial.println("SD: erro ao criar arquivo CSV.");
    sdOk = false;
    return false;
  }

  char iso[32];
  formatarDataHoraISO(iso, sizeof(iso));
  arquivo.printf("# antflow lolin32 ble | sessao %d parte %d | fs %d Hz | %d sensor(es) | utc %s\n",
                 sessao, parte, FS_HZ, numSensores, iso);
  arquivo.print("t_us");
  for (int c = 0; c < numSensores; c++) arquivo.printf(",S%d", c + 1);
  arquivo.print("\n");
  arquivo.flush();

  escreverMeta(nomeMeta);
  Serial.printf("SD: gravando %s\n", nome);
  return true;
}

void registrarEventoSinc(const char* etiqueta) {
  if (!arquivoSinc) return;
  int64_t agoraUs = esp_timer_get_time();
  double dtSec = primeiraAmostra ? 0.0 : (agoraUs - t0SessaoUs) / 1e6;
  char iso[32];
  formatarDataHoraISO(iso, sizeof(iso));
  arquivoSinc.printf("%lu,%.3f,%s,%s,%.2f\n",
                     (unsigned long)(uint32_t)agoraUs, dtSec, iso, etiqueta, vbatAtualV);
  arquivoSinc.flush();
}

bool iniciarGravacao() {
  if (gravando) return true;

  if (!sdOk && !inicializarSD()) {
    return false;
  }

  // Garante LEDs IR ligados e linha de base valida
  ledsIrLigados = true;
  if (!usarModulacao) {
    digitalWrite(PINO_LEDS_IR, HIGH);
    delay(60);
  }
  if (baseS[0] < BASE_MINIMA && baseS[1] < BASE_MINIMA && baseS[2] < BASE_MINIMA) {
    recalibrarBase();
  }

  xQueueReset(fila);
  perdidas = 0;
  eventosSessao = 0;
  primeiraAmostra = true;
  parte = -1;
  sessao = proximaSessao();

  if (!abrirNovaParte()) {
    return false;
  }

  char nomeSinc[32];
  snprintf(nomeSinc, sizeof(nomeSinc), "/S%03d_sinc.csv", sessao);
  arquivoSinc = SD.open(nomeSinc, FILE_WRITE);
  if (arquivoSinc) {
    arquivoSinc.print("t_us,t_s_desde_inicio,datetime_utc,evento,bateria_V\n");
    registrarEventoSinc("inicio_sessao");
  }

  ultimoFlushMs = millis();
  ultimoSincMs  = millis();
  gravando = true;
  Serial.printf("Gravacao iniciada: sessao S%03d\n", sessao);
  return true;
}

void pararGravacao(const char* motivo) {
  if (!gravando) return;
  gravando = false;

  // Drena o restante da fila
  Amostra a;
  while (xQueueReceive(fila, &a, 0) == pdTRUE) {
    if (primeiraAmostra) { t0SessaoUs = a.t_us; primeiraAmostra = false; }
    nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, "%lu", (unsigned long)(uint32_t)a.t_us);
    for (int c = 0; c < numSensores; c++) {
      nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, ",%u", a.v[c]);
    }
    bufCsv[nbuf++] = '\n';
    if (nbuf > sizeof(bufCsv) - 64) descarregarBuffer();
  }
  descarregarBuffer();

  if (arquivo) {
    arquivo.flush();
    arquivo.close();
  }
  if (arquivoSinc) {
    registrarEventoSinc(motivo);
    arquivoSinc.close();
  }
  setLedInterno(false);
  Serial.printf("Gravacao encerrada (%s).\n", motivo);
}

void enviarListaSD() {
  if (!sdOk) inicializarSD();

  String out = "{\"type\":\"sd_list\",\"sd_ok\":";
  out += sdOk ? "1" : "0";

  if (sdOk) {
    uint64_t totalMB = SD.totalBytes() / (1024ULL * 1024ULL);
    uint64_t usedMB  = SD.usedBytes()  / (1024ULL * 1024ULL);
    out += ",\"total_mb\":" + String((unsigned long)totalMB);
    out += ",\"used_mb\":"  + String((unsigned long)usedMB);
    out += ",\"files\":[";

    File root = SD.open("/");
    int totalArq = 0;
    // Guarda ate 14 arquivos recentes para caber folgado no MTU 512
    const int MAX_SHOW = 14;
    String nomes[MAX_SHOW];
    uint32_t tamsKB[MAX_SHOW];
    int idx = 0;

    if (root && root.isDirectory()) {
      File f = root.openNextFile();
      while (f) {
        if (!f.isDirectory()) {
          String nm = String(f.name());
          if (!nm.startsWith(".")) {
            nomes[idx % MAX_SHOW] = nm;
            tamsKB[idx % MAX_SHOW] = (uint32_t)((f.size() + 1023) / 1024);
            idx++;
            totalArq++;
          }
        }
        f.close();
        f = root.openNextFile();
      }
      root.close();
    }

    int count = (totalArq < MAX_SHOW) ? totalArq : MAX_SHOW;
    int start = (totalArq < MAX_SHOW) ? 0 : (idx % MAX_SHOW);
    for (int i = 0; i < count; i++) {
      int k = (start + i) % MAX_SHOW;
      if (i > 0) out += ",";
      out += "{\"n\":\"" + nomes[k] + "\",\"kb\":" + String(tamsKB[k]) + "}";
    }
    out += "],\"total_files\":" + String(totalArq);
  }
  out += "}";
  ewbServer.sendStreamText(out);
}

void entrarEmDeepSleep(const char* motivo) {
  Serial.printf("Entrando em deep sleep (%s)...\n", motivo);
  pararGravacao(motivo);
  SD.end();

  // Desliga LEDs IR (zera ~63 mA dos 3 TIL32) e mantem LOW durante o sono
  ledsIrLigados = false;
  digitalWrite(PINO_LEDS_IR, LOW);
  gpio_hold_en((gpio_num_t)PINO_LEDS_IR);

  digitalWrite(PINO_LED_OBS, LOW);
  setLedInterno(false);
  delay(100);

  // Sem wakeup automatico: acorda no botao RST ou religando a chave SW1
  esp_deep_sleep_start();
}

// ============================= SETUP & LOOP =================================
void setup() {
  Serial.begin(115200);
  delay(200);

  // Libera hold de deep sleep anterior (se houver)
  gpio_hold_dis((gpio_num_t)PINO_LEDS_IR);

  pinMode(PINO_SD_CS, OUTPUT);
  digitalWrite(PINO_SD_CS, HIGH);

  pinMode(PINO_LED_OBS, OUTPUT);
  digitalWrite(PINO_LED_OBS, LOW);

  pinMode(PINO_LED_INT, OUTPUT);
  setLedInterno(false);

  pinMode(PINO_LEDS_IR, OUTPUT);
  digitalWrite(PINO_LEDS_IR, HIGH);
  ledsIrLigados = true;

  // ADC: 12 bits, atenuacao 11 dB (ate ~3,1 V)
  analogReadResolution(12);
  for (int c = 0; c < 3; c++) analogSetPinAttenuation(PINO_SENSOR[c], ADC_11db);
  analogSetPinAttenuation(PINO_BATERIA, ADC_11db);

  loadParamsFromFlash();

  // Inicializa BLE primeiro (garante memoria contigua limpa para o Bluedroid no Nucleo 0)
  ewbServer.setPassword(AUTH_PASSWORD);
  ewbServer.setOnVariableChangeCallback(onVariableChanged);
  ewbServer.setOnCommandCallback(onBleCommand);
  ewbServer.setStatusFillCallback(onStatusFill);
  ewbServer.begin(DEVICE_NAME, configurableVariables, numConfigurableVariables);
  ewbServer.setStreamCallbacks(onStreamStart, onStreamStop);

  // Inicializa fila de amostras (6 s de folga = ~19 KB) e tarefa 200 Hz no Nucleo 1
  fila = xQueueCreate(FS_HZ * 6, sizeof(Amostra));
  if (!fila) {
    Serial.println("ERRO: memoria insuficiente para a fila de amostras!");
  }
  xTaskCreatePinnedToCore(tarefaAmostragem, "amostragem_200Hz", 4096, nullptr, 5, nullptr, 1);

  delay(150);
  recalibrarBase();
  vbatAtualV = lerBateriaV();

  // Tenta montar o SD (nao trava se estiver sem cartao)
  inicializarSD();

  if (autoGravar && sdOk) {
    iniciarGravacao();
  }

  Serial.printf("TunelESP32BLE pronto. Heap livre: %lu bytes\n", (unsigned long)ESP.getFreeHeap());
}

void loop() {
  uint32_t agoraMs = millis();

  // 1. Processa comandos pendentes recebidos via BLE (com seguranca no loop)
  if (reqTimeSync) {
    reqTimeSync = false;
    struct timeval tv;
    tv.tv_sec  = (time_t)reqEpochSec;
    tv.tv_usec = 0;
    settimeofday(&tv, nullptr);
    relogioSinc = true;
    Serial.printf("Relogio sincronizado via BLE: epoch=%lld\n", (long long)reqEpochSec);
  }
  if (reqIrChange) {
    reqIrChange = false;
    if (!gravando || reqIrState) {
      ledsIrLigados = reqIrState;
      digitalWrite(PINO_LEDS_IR, (ledsIrLigados && !usarModulacao) ? HIGH : LOW);
    }
  }
  if (reqRecal) {
    reqRecal = false;
    recalibrarBase();
  }
  if (reqRecStart) {
    reqRecStart = false;
    iniciarGravacao();
  }
  if (reqRecStop) {
    reqRecStop = false;
    pararGravacao("parada_ble");
  }
  if (reqMark) {
    reqMark = false;
    if (gravando) {
      registrarEventoSinc(reqMarkLabel);
      Serial.printf("Marcacao registrada: %s\n", reqMarkLabel);
    }
  }
  if (reqListSd) {
    reqListSd = false;
    enviarListaSD();
  }
  if (reqSleep) {
    reqSleep = false;
    entrarEmDeepSleep("sleep_ble");
  }
  if (reqReboot) {
    reqReboot = false;
    pararGravacao("reboot_ble");
    SD.end();
    delay(150);
    ESP.restart();
  }

  // 2. Drena amostras da fila para o microSD quando estiver gravando
  if (gravando) {
    Amostra a;
    int processadas = 0;
    while (processadas < 80 && xQueueReceive(fila, &a, 0) == pdTRUE) {
      processadas++;
      if (primeiraAmostra) {
        t0SessaoUs = a.t_us;
        primeiraAmostra = false;
      }

      int64_t decorridoSec = (a.t_us - t0SessaoUs) / 1000000LL;
      if (decorridoSec >= (int64_t)(parte + 1) * (int64_t)minArquivo * 60LL) {
        if (!abrirNovaParte()) {
          pararGravacao("erro_sd");
          break;
        }
      }

      nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, "%lu", (unsigned long)(uint32_t)a.t_us);
      for (int c = 0; c < numSensores; c++) {
        nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, ",%u", a.v[c]);
      }
      bufCsv[nbuf++] = '\n';
      if (nbuf > sizeof(bufCsv) - 64) {
        descarregarBuffer();
      }
    }

    // Flush seguro a cada 5 s
    if (agoraMs - ultimoFlushMs >= 5000) {
      descarregarBuffer();
      if (arquivo) arquivo.flush();
      ultimoFlushMs = agoraMs;
    }

    // Registro periodico de bateria em *_sinc.csv a cada 60 s
    if (agoraMs - ultimoSincMs >= 60000) {
      registrarEventoSinc("periodico");
      ultimoSincMs = agoraMs;
    }
  }

  // 3. Medicao de bateria (a cada 2 s) + protecao por deep sleep
  if (agoraMs - ultimoVbatMs >= 2000) {
    ultimoVbatMs = agoraMs;
    vbatAtualV = lerBateriaV();

    // So aciona protecao se houver bateria conectada (> 2,2 V) abaixo do corte por 20 s
    if (vbatAtualV > 2.20f && vbatAtualV <= vbatCorte) {
      contVbatBaixa++;
      Serial.printf("ATENCAO: bateria baixa %.2f V (%d/%d)\n", vbatAtualV, contVbatBaixa, LEITURAS_CORTE_VBAT);
      if (contVbatBaixa >= LEITURAS_CORTE_VBAT) {
        entrarEmDeepSleep("bateria_critica");
      }
    } else {
      contVbatBaixa = 0;
    }
  }

  // 4. Telemetria em tempo real via BLE (~10 Hz) quando cliente ativar stream
  if (streamAtivo && ewbServer.isClientConnected() && (agoraMs - ultimoStreamMs >= 100)) {
    ultimoStreamMs = agoraMs;
    int64_t tSec = (gravando && !primeiraAmostra)
                   ? ((esp_timer_get_time() - t0SessaoUs) / 1000000LL) : 0;
    char pkt[240];
    snprintf(pkt, sizeof(pkt),
      "{\"type\":\"tel\",\"s\":[%u,%u,%u],\"b\":[%u,%u,%u],\"obs\":%d,"
      "\"vbat\":%.2f,\"rec\":%d,\"sd\":%d,\"ir\":%d,\"ses\":%d,\"part\":%d,"
      "\"t_s\":%ld,\"ev\":%lu,\"lost\":%lu}",
      ultS[0], ultS[1], ultS[2],
      baseS[0], baseS[1], baseS[2],
      ultBloqueado ? 1 : 0,
      vbatAtualV,
      gravando ? 1 : 0,
      sdOk ? 1 : 0,
      ledsIrLigados ? 1 : 0,
      sessao,
      (parte >= 0) ? parte : 0,
      (long)tSec,
      (unsigned long)eventosSessao,
      (unsigned long)perdidas
    );
    ewbServer.sendStreamData((const uint8_t*)pkt, strlen(pkt));
  }

  // 5. LED interno da LOLIN32 Lite (GPIO 22): status discreto sem interferir no GPIO 2
  uint32_t intervaloLed = gravando ? 1000 : (!sdOk ? 200 : 0);
  if (intervaloLed == 0) {
    setLedInterno(false);
  } else if (agoraMs - ultimoLedIntMs >= intervaloLed) {
    ultimoLedIntMs = agoraMs;
    ledIntEstado = !ledIntEstado;
    setLedInterno(ledIntEstado);
  }

  delay(2);
}
