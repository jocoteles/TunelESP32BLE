/*
  =============================================================================
  TunelESP32BLE — Contador Optico de Formigas (200 Hz)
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

  Formato dos arquivos no microSD (FAT32 — usa '-' no lugar de ':' no nome):
    - Dados: /cont_HH-MM-SS_DD_MM_AA.csv   (cabecalho: t,s1,s2,s3 | t em ms inteiros)
    - Log:   /log_HH-MM-SS_DD_MM_AA.txt    (Inicio e Fim em hora local: HH:MM:SS:mmm)

  Arduino IDE:
    - Placa: "WEMOS LOLIN32 Lite" (ou "ESP32 Dev Module")
    - Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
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

const int  FS_HZ              = 200;   // taxa fixa de amostragem por canal (5 ms)
const int  MEDIAS_POR_LEITURA = 4;     // media por amostra em 200 Hz
const int  ESPERA_LED_US      = 150;   // tempo de resposta no modo modulado
const int  BASE_MINIMA        = 100;   // ignora canal escuro/desconectado no LED
const bool SINAL_INVERTIDO    = true;  // emissor comum: 4095 - leitura cresce com luz
// ============================================================================

// ==================== PARAMETROS CONFIGURAVEIS (NVS/BLE) ====================
int   numSensores   = 3;
int   minArquivo    = 20;      // padrao: 20 min por arquivo CSV
float bloqueioLed   = 0.80f;   // 80% de bloqueio -> luz <= 20% da base
float vbatCorte     = 3.30f;   // corte p/ deep sleep
float fatorVbat     = 2.00f;   // divisor 100k/100k
int   usarModulacao = 0;       // padrao: 0 (continuo)
int   autoGravar    = 0;       // padrao: 0 (inicia em standby)

VariableConfig configurableVariables[] = {
  {"num_sensores",   TYPE_INT,    3,   0.0f,  "", 1.0f,  3.0f,   true},
  {"min_arquivo",    TYPE_INT,   20,   0.0f,  "", 1.0f,  180.0f, true},
  {"bloqueio_led",   TYPE_FLOAT,  0,   0.80f, "", 0.10f, 0.95f,  true},
  {"vbat_corte",     TYPE_FLOAT,  0,   3.30f, "", 3.00f, 3.80f,  true},
  {"fator_vbat",     TYPE_FLOAT,  0,   2.00f, "", 1.50f, 2.50f,  true},
  {"usar_modulacao", TYPE_INT,    0,   0.0f,  "", 0.0f,  1.0f,   true},
  {"auto_gravar",    TYPE_INT,    0,   0.0f,  "", 0.0f,  1.0f,   true}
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
volatile bool reqIrChange   = false;
volatile bool reqIrState    = true;
volatile bool reqTimeSync   = false;
volatile int64_t reqLocalEpochMs = 0;

// Estado dos arquivos SD (1 arquivo de dados + 1 arquivo de log por trecho)
File arquivoDados;
File arquivoLog;
char nomeArquivoAtual[48] = "";
int64_t t0SessaoUs   = 0;
int64_t t0ArquivoUs  = 0;
bool    primeiroPontoSessao = true;
bool    primeiroPontoArquivo = true;

char     bufCsv[4096];
size_t   nbuf = 0;
uint32_t ultimoFlushMs  = 0;
uint32_t ultimoStreamMs = 0;
uint32_t ultimoVbatMs   = 0;
uint32_t ultimoLedIntMs = 0;
bool     ledIntEstado   = false;

float vbatAtualV    = 0.0f;
volatile bool vbatNovaLeitura = false;
int   contVbatBaixa = 0;
const int LEITURAS_CORTE_VBAT = 10; // 10 x 2 s = 20 s consecutivos abaixo do corte
uint32_t ultimoDiagMs = 0;
uint32_t amostrasGravadas = 0;

// =============================== UTILITARIOS ================================
void setLedInterno(bool aceso) {
  digitalWrite(PINO_LED_INT, aceso ? LOW : HIGH); // LOLIN32 Lite: ativo em LOW
}

// Formata hora local exata no padrao HH:MM:SS:mmm (e opcionalmente data DD/MM/AA)
void formatarHoraLocalMs(char* out, size_t n, bool incluirData) {
  if (!relogioSinc) {
    uint32_t ms = millis();
    uint32_t s = ms / 1000;
    snprintf(out, n, "%02lu:%02lu:%02lu:%03lu",
             (unsigned long)((s / 3600) % 24),
             (unsigned long)((s / 60) % 60),
             (unsigned long)(s % 60),
             (unsigned long)(ms % 1000));
    return;
  }
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  struct tm tmL;
  gmtime_r(&tv.tv_sec, &tmL); // tv_sec ja esta deslocado para hora local do celular
  int mmm = (int)(tv.tv_usec / 1000);
  if (incluirData) {
    snprintf(out, n, "%02d:%02d:%02d:%03d %02d/%02d/%02d",
             tmL.tm_hour, tmL.tm_min, tmL.tm_sec, mmm,
             tmL.tm_mday, tmL.tm_mon + 1, (tmL.tm_year + 1900) % 100);
  } else {
    snprintf(out, n, "%02d:%02d:%02d:%03d",
             tmL.tm_hour, tmL.tm_min, tmL.tm_sec, mmm);
  }
}

// Gera sufixo de nome de arquivo em hora local: HH-MM-SS_DD_MM_AA
// (FAT32 nao permite ':' em nomes de arquivo; usa '-' no lugar de ':')
void gerarSufixoArquivo(char* out, size_t n) {
  if (!relogioSinc) {
    for (int idx = 1; idx < 1000; idx++) {
      char teste[48];
      snprintf(teste, sizeof(teste), "/cont_semhora_%03d.csv", idx);
      if (!SD.exists(teste)) {
        snprintf(out, n, "semhora_%03d", idx);
        return;
      }
    }
    snprintf(out, n, "semhora_999");
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, nullptr);
  struct tm tmL;
  gmtime_r(&tv.tv_sec, &tmL);

  char base[32];
  snprintf(base, sizeof(base), "%02d-%02d-%02d_%02d_%02d_%02d",
           tmL.tm_hour, tmL.tm_min, tmL.tm_sec,
           tmL.tm_mday, tmL.tm_mon + 1, (tmL.tm_year + 1900) % 100);

  char teste[48];
  snprintf(teste, sizeof(teste), "/cont_%s.csv", base);
  if (!SD.exists(teste)) {
    snprintf(out, n, "%s", base);
    return;
  }
  for (int dup = 2; dup < 100; dup++) {
    snprintf(teste, sizeof(teste), "/cont_%s_%d.csv", base, dup);
    if (!SD.exists(teste)) {
      snprintf(out, n, "%s_%d", base, dup);
      return;
    }
  }
  snprintf(out, n, "%s", base);
}

float lerBateriaV() {
  uint32_t soma = 0;
  for (int i = 0; i < 8; i++) {
    soma += analogRead(PINO_BATERIA);
  }
  return ((soma / 8.0f) / 4095.0f) * 3.3f * fatorVbat;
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
  if (!usarModulacao && !ledsIrLigados) {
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
  configurableVariables[1].intValue   = minArquivo;
  configurableVariables[2].floatValue = bloqueioLed;
  configurableVariables[3].floatValue = vbatCorte;
  configurableVariables[4].floatValue = fatorVbat;
  configurableVariables[5].intValue   = usarModulacao;
  configurableVariables[6].intValue   = autoGravar;
}

void loadParamsFromFlash() {
  if (!preferences.begin(PREFS_NAMESPACE, true)) {
    syncConfigurableVariables();
    return;
  }
  numSensores   = preferences.getInt("num_sensores",   numSensores);
  minArquivo    = preferences.getInt("min_arquivo",    minArquivo);
  bloqueioLed   = preferences.getFloat("bloqueio_led", bloqueioLed);
  vbatCorte     = preferences.getFloat("vbat_corte",   vbatCorte);
  fatorVbat     = preferences.getFloat("fator_vbat",   fatorVbat);
  usarModulacao = preferences.getInt("usar_modulacao", usarModulacao);
  autoGravar    = preferences.getInt("auto_gravar",    autoGravar);
  preferences.end();

  numSensores = constrain(numSensores, 1, 3);
  minArquivo  = constrain(minArquivo, 1, 180);
  syncConfigurableVariables();
  Serial.println("NVS: parametros carregados.");
}

void saveParamToFlash(const char* varName) {
  if (!preferences.begin(PREFS_NAMESPACE, false)) return;
  if      (strcmp(varName, "num_sensores")   == 0) preferences.putInt("num_sensores", numSensores);
  else if (strcmp(varName, "min_arquivo")    == 0) preferences.putInt("min_arquivo", minArquivo);
  else if (strcmp(varName, "bloqueio_led")   == 0) preferences.putFloat("bloqueio_led", bloqueioLed);
  else if (strcmp(varName, "vbat_corte")     == 0) preferences.putFloat("vbat_corte", vbatCorte);
  else if (strcmp(varName, "fator_vbat")     == 0) preferences.putFloat("fator_vbat", fatorVbat);
  else if (strcmp(varName, "usar_modulacao") == 0) preferences.putInt("usar_modulacao", usarModulacao);
  else if (strcmp(varName, "auto_gravar")    == 0) preferences.putInt("auto_gravar", autoGravar);
  preferences.end();
}

// ============================= CALLBACKS BLE ================================
void onVariableChanged(const char* varName) {
  if      (strcmp(varName, "num_sensores")   == 0) numSensores   = configurableVariables[0].intValue;
  else if (strcmp(varName, "min_arquivo")    == 0) minArquivo    = configurableVariables[1].intValue;
  else if (strcmp(varName, "bloqueio_led")   == 0) bloqueioLed   = configurableVariables[2].floatValue;
  else if (strcmp(varName, "vbat_corte")     == 0) vbatCorte     = configurableVariables[3].floatValue;
  else if (strcmp(varName, "fator_vbat")     == 0) fatorVbat     = configurableVariables[4].floatValue;
  else if (strcmp(varName, "usar_modulacao") == 0) {
    usarModulacao = configurableVariables[5].intValue;
    reqIrState = ledsIrLigados;
    reqIrChange = true;
  }
  else if (strcmp(varName, "auto_gravar")    == 0) autoGravar    = configurableVariables[6].intValue;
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
  } else if (strcmp(cmd, "sync_time") == 0 && arg && strlen(arg) > 0) {
    reqLocalEpochMs = strtoll(arg, nullptr, 10);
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
  doc["lost"]  = (uint32_t)perdidas;
  doc["b1"]    = baseS[0];
  doc["b2"]    = baseS[1];
  doc["b3"]    = baseS[2];
  doc["file"]  = nomeArquivoAtual;
}

void onStreamStart() { streamAtivo = true; }
void onStreamStop()  { streamAtivo = false; }

// ======================== TAREFA 200 Hz (NUCLEO 1) ==========================
// IMPORTANTE: TODAS as leituras do ADC1 (S1, S2, S3 e VBAT) acontecem APENAS
// nesta tarefa, evitando concorrencia/deadlock no driver adc_oneshot (Core 3.x).
void tarefaAmostragem(void*) {
  const TickType_t periodo = pdMS_TO_TICKS(1000 / FS_HZ); // 5 ms
  TickType_t proximo = xTaskGetTickCount();

  uint16_t contTicksVbat = 0;
  uint32_t somaVbatRaw   = 0;
  uint8_t  amostrasVbat  = 0;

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

    // Mede VBAT (GPIO 33, ADC1) de forma serializada nesta mesma tarefa:
    // 1 amostra analogRead() a cada 50 ticks (250 ms) -> media de 8 amostras a cada 2,0 s
    // (Usa analogRead direto para evitar erro adc_cali em chips ESP32 sem Vref no eFuse)
    contTicksVbat++;
    if (contTicksVbat >= 50) {
      contTicksVbat = 0;
      somaVbatRaw += analogRead(PINO_BATERIA);
      amostrasVbat++;
      if (amostrasVbat >= 8) {
        vbatAtualV = ((somaVbatRaw / 8.0f) / 4095.0f) * 3.3f * fatorVbat;
        somaVbatRaw = 0;
        amostrasVbat = 0;
        vbatNovaLeitura = true;
      }
    }

    // Atualiza leituras recentes e LED externo de obstrucao (GPIO 2)
    // So indica obstrucao quando os LEDs IR estao ligados (evita falso aceso com IR desligado)
    bool bloqueado = false;
    float fatorRestante = 1.0f - bloqueioLed;
    for (int c = 0; c < 3; c++) {
      ultS[c] = a.v[c];
      if (ledsIrLigados && c < nSens && baseS[c] >= BASE_MINIMA) {
        if (a.v[c] <= (uint16_t)(baseS[c] * fatorRestante)) {
          bloqueado = true;
        }
      }
    }

    ultBloqueado = bloqueado;
    digitalWrite(PINO_LED_OBS, bloqueado ? HIGH : LOW);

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

void descarregarBuffer() {
  if (nbuf > 0 && arquivoDados) {
    arquivoDados.write((const uint8_t*)bufCsv, nbuf);
  }
  nbuf = 0;
}

void fecharParAtual() {
  descarregarBuffer();
  if (arquivoDados) {
    arquivoDados.flush();
    arquivoDados.close();
  }
  if (arquivoLog) {
    char fimStr[32];
    formatarHoraLocalMs(fimStr, sizeof(fimStr), false);
    arquivoLog.printf("Fim: %s\n", fimStr);
    arquivoLog.flush();
    arquivoLog.close();
  }
  nomeArquivoAtual[0] = '\0';
}

bool abrirNovoParArquivos() {
  fecharParAtual();

  char sufixo[36];
  gerarSufixoArquivo(sufixo, sizeof(sufixo));

  char pathDados[64];
  char pathLog[64];
  snprintf(pathDados, sizeof(pathDados), "/cont_%s.csv", sufixo);
  snprintf(pathLog,   sizeof(pathLog),   "/log_%s.txt",  sufixo);

  arquivoDados = SD.open(pathDados, FILE_WRITE);
  if (!arquivoDados) {
    Serial.printf("SD: erro ao criar %s\n", pathDados);
    sdOk = false;
    return false;
  }

  // Cabecalho simples: t,s1,s2,s3 (conforme numSensores)
  arquivoDados.print("t");
  for (int c = 0; c < numSensores; c++) {
    arquivoDados.printf(",s%d", c + 1);
  }
  arquivoDados.print("\n");
  arquivoDados.flush();

  // Arquivo de log correspondente com horario local exato (HH:MM:SS:mmm)
  arquivoLog = SD.open(pathLog, FILE_WRITE);
  if (arquivoLog) {
    char iniStr[32];
    formatarHoraLocalMs(iniStr, sizeof(iniStr), false);
    arquivoLog.printf("Inicio: %s\n", iniStr);
    arquivoLog.flush();
  }

  snprintf(nomeArquivoAtual, sizeof(nomeArquivoAtual), "cont_%s.csv", sufixo);
  primeiroPontoArquivo = true;
  Serial.printf("SD: gravando %s + %s\n", pathDados, pathLog);
  return true;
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

  if (fila) xQueueReset(fila);
  perdidas = 0;
  amostrasGravadas = 0;
  primeiroPontoSessao = true;

  if (!abrirNovoParArquivos()) {
    return false;
  }

  ultimoFlushMs = millis();
  gravando = true;
  Serial.println("Gravacao iniciada.");
  return true;
}

void gravarLinhaAmostra(const Amostra& a) {
  if (primeiroPontoSessao) {
    t0SessaoUs = a.t_us;
    primeiroPontoSessao = false;
  }
  if (primeiroPontoArquivo) {
    t0ArquivoUs = a.t_us;
    primeiroPontoArquivo = false;
  }

  uint32_t tMs = (uint32_t)((a.t_us - t0ArquivoUs) / 1000LL);
  nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, "%lu", (unsigned long)tMs);
  for (int c = 0; c < numSensores; c++) {
    nbuf += snprintf(bufCsv + nbuf, sizeof(bufCsv) - nbuf, ",%u", a.v[c]);
  }
  bufCsv[nbuf++] = '\n';
  amostrasGravadas++;
  if (nbuf > sizeof(bufCsv) - 64) {
    descarregarBuffer();
  }
}

void pararGravacao(const char* motivo) {
  if (!gravando) return;
  gravando = false;

  // Drena o restante da fila antes de fechar
  Amostra a;
  while (fila && xQueueReceive(fila, &a, 0) == pdTRUE) {
    gravarLinhaAmostra(a);
  }
  fecharParAtual();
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
  if (ewbServer.isClientConnected()) {
    char msg[96];
    snprintf(msg, sizeof(msg), "{\"type\":\"alert\",\"msg\":\"Deep sleep: %s (%.2f V)\"}", motivo, vbatAtualV);
    ewbServer.sendStreamData((const uint8_t*)msg, strlen(msg));
    delay(80);
  }
  pararGravacao(motivo);
  SD.end();

  ledsIrLigados = false;
  digitalWrite(PINO_LEDS_IR, LOW);
  gpio_hold_en((gpio_num_t)PINO_LEDS_IR);

  digitalWrite(PINO_LED_OBS, LOW);
  setLedInterno(false);
  delay(100);

  esp_deep_sleep_start();
}

// ============================= SETUP & LOOP =================================
void setup() {
  Serial.begin(115200);
  delay(200);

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

  analogReadResolution(12);
  for (int c = 0; c < 3; c++) analogSetPinAttenuation(PINO_SENSOR[c], ADC_11db);
  analogSetPinAttenuation(PINO_BATERIA, ADC_11db);

  loadParamsFromFlash();

  // Inicializa BLE primeiro (memoria contigua limpa para o Bluedroid no Nucleo 0)
  ewbServer.setPassword(AUTH_PASSWORD);
  ewbServer.setOnVariableChangeCallback(onVariableChanged);
  ewbServer.setOnCommandCallback(onBleCommand);
  ewbServer.setStatusFillCallback(onStatusFill);
  ewbServer.begin(DEVICE_NAME, configurableVariables, numConfigurableVariables);
  ewbServer.setStreamCallbacks(onStreamStart, onStreamStop);

  // Leitura inicial da bateria ANTES de iniciar a tarefa 200 Hz (zero concorrencia no ADC1)
  vbatAtualV = lerBateriaV();

  // Fila de amostras (6 s de folga = ~19 KB) e tarefa 200 Hz no Nucleo 1
  fila = xQueueCreate(FS_HZ * 6, sizeof(Amostra));
  if (!fila) {
    Serial.println("ERRO: memoria insuficiente para a fila de amostras!");
  }
  xTaskCreatePinnedToCore(tarefaAmostragem, "amostragem_200Hz", 4096, nullptr, 5, nullptr, 1);

  delay(150);
  recalibrarBase();

  inicializarSD();

  if (autoGravar && sdOk) {
    iniciarGravacao();
  }

  Serial.printf("TunelESP32BLE pronto. Heap livre: %lu bytes\n", (unsigned long)ESP.getFreeHeap());
}

void loop() {
  uint32_t agoraMs = millis();

  // 1. Comandos recebidos via BLE
  if (reqTimeSync) {
    reqTimeSync = false;
    struct timeval tv;
    tv.tv_sec  = (time_t)(reqLocalEpochMs / 1000LL);
    tv.tv_usec = (suseconds_t)((reqLocalEpochMs % 1000LL) * 1000LL);
    settimeofday(&tv, nullptr);
    relogioSinc = true;
    char hStr[32];
    formatarHoraLocalMs(hStr, sizeof(hStr), true);
    Serial.printf("Hora local sincronizada via BLE: %s\n", hStr);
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
    while (processadas < 80 && fila && xQueueReceive(fila, &a, 0) == pdTRUE) {
      processadas++;

      // Rotacao automatica de arquivo a cada min_arquivo minutos
      if (!primeiroPontoArquivo) {
        int64_t decorridoArqMs = (a.t_us - t0ArquivoUs) / 1000LL;
        if (decorridoArqMs >= (int64_t)minArquivo * 60000LL) {
          if (!abrirNovoParArquivos()) {
            pararGravacao("erro_sd");
            break;
          }
        }
      }

      gravarLinhaAmostra(a);
    }

    // Flush seguro a cada 5 s
    if (agoraMs - ultimoFlushMs >= 5000) {
      descarregarBuffer();
      if (arquivoDados) arquivoDados.flush();
      ultimoFlushMs = agoraMs;
    }
  }

  // 3. Protecao de bateria por deep sleep (usa vbatAtualV lida pela tarefa 200 Hz)
  if (vbatNovaLeitura) {
    vbatNovaLeitura = false;
    ultimoVbatMs = agoraMs;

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

  // 4. Telemetria em tempo real via BLE (~5 Hz — leve para o Bluedroid e fluido no grafico)
  if (streamAtivo && ewbServer.isClientConnected() && (agoraMs - ultimoStreamMs >= 200)) {
    ultimoStreamMs = agoraMs;
    int64_t tSec = (gravando && !primeiroPontoSessao)
                   ? ((esp_timer_get_time() - t0SessaoUs) / 1000000LL) : 0;
    char pkt[240];
    snprintf(pkt, sizeof(pkt),
      "{\"type\":\"tel\",\"s\":[%u,%u,%u],\"b\":[%u,%u,%u],\"obs\":%d,"
      "\"vbat\":%.2f,\"rec\":%d,\"sd\":%d,\"ir\":%d,\"t_s\":%ld,\"file\":\"%s\"}",
      ultS[0], ultS[1], ultS[2],
      baseS[0], baseS[1], baseS[2],
      ultBloqueado ? 1 : 0,
      vbatAtualV,
      gravando ? 1 : 0,
      sdOk ? 1 : 0,
      ledsIrLigados ? 1 : 0,
      (long)tSec,
      nomeArquivoAtual
    );
    ewbServer.sendStreamData((const uint8_t*)pkt, strlen(pkt));
  }

  // 4b. Diagnostico periodico no Serial (a cada 30 s — ajuda a detectar queda de heap/SD)
  if (agoraMs - ultimoDiagMs >= 30000) {
    ultimoDiagMs = agoraMs;
    Serial.printf("[DIAG] t=%lus heap=%lu minHeap=%lu rec=%d grav=%lu lost=%lu vbat=%.2fV ble=%d\n",
                  (unsigned long)(agoraMs / 1000),
                  (unsigned long)ESP.getFreeHeap(),
                  (unsigned long)ESP.getMinFreeHeap(),
                  gravando ? 1 : 0,
                  (unsigned long)amostrasGravadas,
                  (unsigned long)perdidas,
                  vbatAtualV,
                  ewbServer.isClientConnected() ? 1 : 0);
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
