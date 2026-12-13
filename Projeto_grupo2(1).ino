/*
  ====================================================================
  PROJETO: Walkie Talkie over ESP-NOW (WTOE)
  INSTITUIÇÃO: Faculdade de Americana (FAM) — Engenharia Elétrica
  DISCIPLINA: Tecnologias Convergentes e Redes de Comunicação de Dados
  PROFESSOR: Marcio Denadai
  GRUPO 2:
    - Erik Cini de Lima (RA 20241282)
    - Gustavo Vasconcelos da Silva (RA 20241155)
    - Lucas Romero Cia (RA 20241977)
    - Thiago da Silva Lima (RA 20241114)
  ====================================================================
  HARDWARE: Placa ESP32 AM-032 (OLED SSD1306 I2C integrado + suporte 18650)
  CORE ALVO: Arduino-ESP32 Core 3.x

  COMO GRAVAR NAS DUAS PLACAS:
    - Placa #1 (MAC 7C:9E:BD:F7:17:E0): manter #define DEVICE_ID 1
    - Placa #2 (MAC 84:CC:A8:5C:8C:80): alterar para #define DEVICE_ID 2
  ====================================================================
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <esp_wifi.h>
#include <Wire.h>
#include "SSD1306Wire.h"
#include "driver/i2s_std.h"
#include <math.h>

// ===================== CONFIGURAÇÃO DA PLACA =====================
// 1 = Placa #1 (Prioritária no PTT) | 2 = Placa #2
#define DEVICE_ID       1
#define ESPNOW_CHANNEL  1
#define MODO_MICROFONE  0   // 0 = Teste com botão (VU simulado) | 1 = Microfone INMP441 real

#if DEVICE_ID == 1
  // Destino: PLACA #2 (84:CC:A8:5C:8C:80)
  uint8_t peerMac[6] = {0x84, 0xCC, 0xA8, 0x5C, 0x8C, 0x80};
  const char* PEER_MAC_STR = "84:CC:A8:5C:8C:80";
  const int PEER_ID = 2;
#else
  // Destino: PLACA #1 (7C:9E:BD:F7:17:E0)
  uint8_t peerMac[6] = {0x7C, 0x9E, 0xBD, 0xF7, 0x17, 0xE0};
  const char* PEER_MAC_STR = "7C:9E:BD:F7:17:E0";
  const int PEER_ID = 1;
#endif

// ===================== PINAGEM (PLACA AM-032) =====================
#define OLED_SDA 5
#define OLED_SCL 4
#define PIN_BAT  34
#define PIN_PTT  25

// Pinos I2S do microfone digital INMP441 (usados quando MODO_MICROFONE == 1)
#define I2S_SCK  23
#define I2S_WS   18
#define I2S_SD   19

SSD1306Wire display(0x3c, OLED_SDA, OLED_SCL, GEOMETRY_128_64);
i2s_chan_handle_t rx_chan = nullptr;

// ===================== ESTRUTURA ESP-NOW =====================
enum MsgType : uint8_t {
  MSG_PING = 1,
  MSG_PONG = 2,
  MSG_PTT  = 3
};

typedef struct {
  uint8_t  senderId;
  uint8_t  type;
  uint32_t timestamp;
  bool     pttActive;
  uint8_t  vuLevel;
} RadioPacket;

// ===================== VARIÁVEIS DE ESTADO =====================
String myMacStr = "";

// Monitoramento de bateria 18650 (média móvel circular não bloqueante)
const int BAT_SAMPLES = 16;
float batBuf[BAT_SAMPLES];
int batIdx = 0;
bool batFilled = false;
float batVoltage = 0.0f;
int batPercent = 0;
unsigned long lastBatMs = 0;

// Controle PTT Half-Duplex (debounce + bloqueio mútuo)
bool localPttRaw = false;
bool localPttStable = false;
unsigned long lastDebounceMs = 0;
const unsigned long DEBOUNCE_MS = 30;

volatile bool isTransmitting = false;
volatile bool peerTalking    = false;
volatile unsigned long lastPeerPttMs = 0;
unsigned long lastTxKeepAliveMs = 0;
const unsigned long PEER_PTT_TIMEOUT_MS = 1000;

// Telemetria de rede: Ping/RTT, RSSI e distância estimada
unsigned long lastPingMs = 0;
volatile bool needPong = false;
volatile uint32_t pongTimestamp = 0;
volatile int lastRttMs   = -1;
volatile int lastRssi    = -120;
volatile bool linkOk     = false;
volatile unsigned long lastRxMs = 0;

// VU-Meter sincronizado
int vuLevel = 0;
volatile uint8_t peerVuLevel = 0;
unsigned long lastOledMs = 0;

// ===================== FUNÇÕES AUXILIARES =====================
void sendPacket(uint8_t type, uint32_t ts, bool pttState, uint8_t vu) {
  RadioPacket pkt;
  pkt.senderId  = DEVICE_ID;
  pkt.type      = type;
  pkt.timestamp = ts;
  pkt.pttActive = pttState;
  pkt.vuLevel   = vu;

  esp_err_t res = esp_now_send(peerMac, (uint8_t*)&pkt, sizeof(pkt));
  if (res != ESP_OK) {
    Serial.printf("[ESP-NOW] Erro no envio: %d\n", res);
  }
}

// Estimativa de distância via modelo Log-Distance Path Loss
float estimateDistanceMeters(int rssi) {
  const float txPowerAt1m = -45.0f;
  const float pathLossN   = 2.5f;
  float dist = pow(10.0f, (txPowerAt1m - (float)rssi) / (10.0f * pathLossN));
  return constrain(dist, 0.1f, 99.9f);
}

// Callback de recepção ESP-NOW (ESP32 Arduino Core 3.x)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(RadioPacket)) return;

  RadioPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.senderId == DEVICE_ID) return;

  lastRssi = info->rx_ctrl->rssi;
  lastRxMs = millis();
  linkOk   = true;

  if (pkt.type == MSG_PING) {
    pongTimestamp = pkt.timestamp;
    needPong = true;
  } else if (pkt.type == MSG_PONG) {
    lastRttMs = (int)(millis() - pkt.timestamp);
  }

  // Controle Walkie-Talkie Half-Duplex + sincronismo do VU-Meter
  if (pkt.pttActive) {
    // Em caso de acionamento simultâneo, DEVICE_ID == 1 mantém prioridade
    if (isTransmitting && DEVICE_ID > pkt.senderId) {
      isTransmitting = false;
    }
    if (!isTransmitting) {
      peerTalking   = true;
      peerVuLevel   = pkt.vuLevel;
      lastPeerPttMs = millis();
    }
  } else if (pkt.type == MSG_PTT) {
    peerTalking = false;
    peerVuLevel = 0;
  }
}

// Inicialização do barramento I2S (driver/i2s_std.h — Core 3.x)
void initI2SMic() {
#if MODO_MICROFONE == 1
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  if (i2s_new_channel(&chan_cfg, nullptr, &rx_chan) != ESP_OK) return;

  i2s_std_config_t std_cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(16000),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)I2S_SCK,
      .ws   = (gpio_num_t)I2S_WS,
      .dout = I2S_GPIO_UNUSED,
      .din  = (gpio_num_t)I2S_SD,
      .invert_flags = {false, false, false},
    },
  };
  i2s_channel_init_std_mode(rx_chan, &std_cfg);
  i2s_channel_enable(rx_chan);
#endif
}

// Leitura da bateria 18650 (divisor 100k/100k + cap 100 nF no GPIO 34)
void updateBattery() {
  if (millis() - lastBatMs < 200) return;
  lastBatMs = millis();

  float vPin = (analogReadMilliVolts(PIN_BAT) / 1000.0f) * 2.0f;
  batBuf[batIdx++] = vPin;
  if (batIdx >= BAT_SAMPLES) {
    batIdx = 0;
    batFilled = true;
  }

  int count = batFilled ? BAT_SAMPLES : batIdx;
  float sum = 0.0f;
  for (int i = 0; i < count; i++) sum += batBuf[i];
  batVoltage = sum / count;

  float pct = (batVoltage - 3.0f) / (4.2f - 3.0f) * 100.0f;
  batPercent = constrain((int)pct, 0, 100);
}

// Atualização do VU-Meter (captura I2S real ou simulação via PTT)
void updateVuMeter() {
  if (isTransmitting) {
#if MODO_MICROFONE == 1
    if (!rx_chan) return;
    int32_t samples[64];
    size_t bytesRead = 0;
    if (i2s_channel_read(rx_chan, samples, sizeof(samples), &bytesRead, 5) == ESP_OK && bytesRead > 0) {
      int n = bytesRead / sizeof(int32_t);
      double sumSq = 0;
      for (int i = 0; i < n; i++) {
        float s = (float)(samples[i] >> 14) / 131072.0f;
        sumSq += s * s;
      }
      vuLevel = constrain((int)(sqrt(sumSq / n) * 600.0f), 0, 124);
    }
#else
    int target = 75 + (int)(sin(millis() / 80.0f) * 40.0f);
    vuLevel = constrain(target, 20, 124);
#endif
  } else if (peerTalking) {
    vuLevel = constrain((int)peerVuLevel, 0, 124);
  } else if (vuLevel > 0) {
    vuLevel = max(0, vuLevel - 15);
  }
}

// Lógica do botão PTT Half-Duplex com bloqueio mútuo e keep-alive
void updatePtt() {
  if (peerTalking && (millis() - lastPeerPttMs > PEER_PTT_TIMEOUT_MS)) {
    peerTalking = false;
    peerVuLevel = 0;
  }

  bool reading = (digitalRead(PIN_PTT) == LOW);
  if (reading != localPttRaw) {
    lastDebounceMs = millis();
    localPttRaw = reading;
  }

  if ((millis() - lastDebounceMs) > DEBOUNCE_MS && reading != localPttStable) {
    localPttStable = reading;

    if (localPttStable) {
      if (!peerTalking) {
        isTransmitting = true;
        Serial.printf("[ESP32 #%d] PTT PRESSIONADO -> TX: FALANDO\n", DEVICE_ID);
        sendPacket(MSG_PTT, millis(), true, (uint8_t)vuLevel);
      } else {
        isTransmitting = false;
        Serial.printf("[ESP32 #%d] PTT BLOQUEADO -> RX: Escutando (ESP32 #%d)\n", DEVICE_ID, PEER_ID);
      }
    } else if (isTransmitting) {
      isTransmitting = false;
      Serial.printf("[ESP32 #%d] PTT LIBERADO -> AGUARDANDO\n", DEVICE_ID);
      sendPacket(MSG_PTT, millis(), false, 0);
      delay(10);
      sendPacket(MSG_PTT, millis(), false, 0);
    }
  }

  // Keep-alive do bloqueio e sincronismo da barra VU a cada 80 ms
  if (isTransmitting && (millis() - lastTxKeepAliveMs >= 80)) {
    lastTxKeepAliveMs = millis();
    sendPacket(MSG_PTT, millis(), true, (uint8_t)vuLevel);
  }
}

// Ícone gráfico de intensidade de sinal (4 barras)
void drawRssiBars(int x, int y, int rssi, bool connected) {
  int bars = 0;
  if (connected) {
    if (rssi >= -55) bars = 4;
    else if (rssi >= -68) bars = 3;
    else if (rssi >= -80) bars = 2;
    else bars = 1;
  }
  for (int i = 0; i < 4; i++) {
    int h = (i + 1) * 2 + 1;
    int bx = x + i * 4;
    int by = y + (9 - h);
    if (i < bars) display.fillRect(bx, by, 3, h);
    else display.drawRect(bx, by, 3, h);
  }
}

// Atualização da interface no display OLED 128x64
void updateDisplay() {
  if (millis() - lastOledMs < 80) return;
  lastOledMs = millis();

  if (millis() - lastRxMs > 3000) linkOk = false;

  display.clear();
  display.setColor(WHITE);
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // Linha 1: ID + Barras de RSSI
  display.drawString(0, 0, "ESP32 #" + String(DEVICE_ID));
  drawRssiBars(110, 0, lastRssi, linkOk);

  // Linha 2: Endereço MAC físico (eFuse)
  display.drawString(0, 11, myMacStr);

  // Linha 3: Status Half-Duplex (TX / RX / Bloqueio)
  String st = "ST: AGUARDANDO";
  if (isTransmitting) {
    st = "TX: FALANDO";
  } else if (peerTalking) {
    st = localPttStable ? "RX: Escutando (Bloqueado)" : "RX: ESCUTANDO";
  }
  display.drawString(0, 22, st);

  // Linha 4: Tensão e carga estimada da bateria
  char batLine[26];
  snprintf(batLine, sizeof(batLine), "Bat: %.2fV (%d%%)", batVoltage, batPercent);
  display.drawString(0, 33, batLine);

  // Linha 5: Ping (RTT), RSSI e distância estimada
  char linkLine[32];
  if (linkOk && lastRttMs >= 0) {
    snprintf(linkLine, sizeof(linkLine), "P:%dms %ddBm ~%.1fm",
             lastRttMs, lastRssi, estimateDistanceMeters(lastRssi));
  } else {
    snprintf(linkLine, sizeof(linkLine), "P:--  SEM SINAL");
  }
  display.drawString(0, 44, linkLine);

  // Linha 6: Barra VU-Meter sincronizada
  display.drawRect(0, 56, 128, 8);
  if (vuLevel > 0) {
    display.fillRect(2, 58, vuLevel, 4);
  }

  display.display();
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_PTT, INPUT_PULLUP);
  analogReadResolution(12);

  // Inicializa OLED com barramento I2C em 100 kHz (Standard Mode)
  display.init();
  Wire.setClock(100000);
  display.flipScreenVertically();
  display.clear();
  display.display();

  // Wi-Fi STA no Canal 1 fixo e sem modo sleep (estabilidade ESP-NOW)
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  // Leitura do MAC real diretamente da eFuse (compatível com Core 3.x)
  uint8_t myMac[6];
  esp_read_mac(myMac, ESP_MAC_WIFI_STA);
  char macBuf[18];
  snprintf(macBuf, sizeof(macBuf), "%02X:%02X:%02X:%02X:%02X:%02X",
           myMac[0], myMac[1], myMac[2], myMac[3], myMac[4], myMac[5]);
  myMacStr = String(macBuf);

  Serial.println("================================");
  Serial.printf("ESP32 #%d INICIADO (CANAL %d)\n", DEVICE_ID, ESPNOW_CHANNEL);
  Serial.print("MEU MAC: "); Serial.println(myMacStr);
  Serial.print("DESTINO: "); Serial.println(PEER_MAC_STR);
  Serial.println("================================");

  // Tela inicial com identificação e MAC por 2,5 s
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.drawString(64, 6,  "ESP32 #" + String(DEVICE_ID));
  display.drawString(64, 22, "MEU MAC ADDRESS:");
  display.drawString(64, 38, myMacStr);
  display.display();
  delay(2500);

  // Inicializa ESP-NOW e registra o peer de destino
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onDataRecv);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, peerMac, 6);
    peerInfo.channel = 0;
    peerInfo.ifidx   = WIFI_IF_STA;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("Erro ao adicionar peer ESP-NOW!");
    }
  } else {
    Serial.println("Erro ao iniciar ESP-NOW!");
  }

  initI2SMic();
}

void loop() {
  if (needPong) {
    needPong = false;
    sendPacket(MSG_PONG, pongTimestamp, isTransmitting, (uint8_t)vuLevel);
  }

  updatePtt();
  updateBattery();
  updateVuMeter();

  if (millis() - lastPingMs >= 1000) {
    lastPingMs = millis();
    sendPacket(MSG_PING, millis(), isTransmitting, (uint8_t)vuLevel);
  }

  updateDisplay();
}