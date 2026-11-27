#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LoRa.h>
#include <ESP_I2S.h>
#include <codec2.h>
#include <string.h>
#include "src/mlkem_native.h"
#include "esp_system.h"
#include "mbedtls/sha256.h"
#include "mbedtls/gcm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ============================================================
// ABHEDYA VOICE TX - ML-KEM-768 + AES-256-GCM
// Node A (ID 1) = ML-KEM keypair owner / KEM decapsulator
// Node B (ID 2) = KEM encapsulator / speaker receiver
// Existing mic, Codec2 and LoRa GPIO assignments are preserved.
// ============================================================

// ---------------- LORA PINS ----------------
#define LORA_SCK   12
#define LORA_MISO  13
#define LORA_MOSI  11
#define LORA_CS    10
#define LORA_RST    9
#define LORA_DIO0  14

// ---------------- AUDIO PINS ----------------
// Existing INMP441 remains on I2S0.
#define MIC_BCLK 16
#define MIC_WS   17
#define MIC_DIN  18
// New MAX98357A speaker uses I2S1.
#define SPK_BCLK 40
#define SPK_WS   41
#define SPK_DOUT 42
#define PTT_PIN  21

// ---------------- NODE IDS ----------------
#define NODE_ID  1
#define PEER_ID  2

// ============================================================
// OLED STATUS + NEIGHBOR DISPLAY (SSD1306 128x64, I2C)
// SDA=GPIO7, SCL=GPIO8, address=0x3C
// ============================================================
#define OLED_WIDTH  128
#define OLED_HEIGHT 64
#define OLED_SDA    7
#define OLED_SCL    8
#define OLED_ADDR   0x3C
#define MAX_TRACKED_NODES 4

#define TYPE_START_REQUEST   12
#define TYPE_NEIGHBOR_BEACON 13
#define BEACON_INTERVAL_MS  2800UL
#define NEIGHBOR_TIMEOUT_MS 12000UL

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
static bool oledReady = false;

struct NeighborInfo {
  bool seen;
  int16_t rssi;
  float snr;
  uint32_t lastSeen;
};

static NeighborInfo neighborInfo[MAX_TRACKED_NODES + 1] = {};
static char oledTitle[22] = "ABHEDYA";
static char oledLine1[22] = "";
static char oledLine2[22] = "";
static char oledLine3[22] = "";
static bool oledMessageActive = false;
static uint32_t oledMessageUntil = 0;
static uint32_t oledLastDraw = 0;

void oledBegin() {
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledReady) {
    Serial.println("[OLED] SSD1306 not found at 0x3C; continuing without display");
    return;
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("ABHEDYA");
  display.println("OLED INITIALIZED");
  display.display();
  Serial.println("[OLED] SSD1306 128x64 ready (SDA=7, SCL=8)");
}

void oledDrawMessageNow();

void oledSetMessage(const char *title, const char *line1,
                    const char *line2, const char *line3) {
  snprintf(oledTitle, sizeof(oledTitle), "%s", title ? title : "");
  snprintf(oledLine1, sizeof(oledLine1), "%s", line1 ? line1 : "");
  snprintf(oledLine2, sizeof(oledLine2), "%s", line2 ? line2 : "");
  snprintf(oledLine3, sizeof(oledLine3), "%s", line3 ? line3 : "");
  oledMessageActive = true;
  oledMessageUntil = millis() + 3500UL;
  oledLastDraw = 0;
  oledDrawMessageNow();
}

void oledSetIdle() {
  oledMessageActive = false;
  oledLastDraw = 0;
}

void rememberNeighbor(uint8_t nodeId, int16_t rssi, float snr) {
  if (nodeId == 0 || nodeId > MAX_TRACKED_NODES || nodeId == NODE_ID) return;
  NeighborInfo &n = neighborInfo[nodeId];
  if (!n.seen) {
    n.rssi = rssi;
    n.snr = snr;
  } else {
    // Smooth RSSI so the bars do not jump on every packet.
    n.rssi = (int16_t)((3 * n.rssi + rssi) / 4);
    n.snr = (3.0f * n.snr + snr) / 4.0f;
  }
  n.seen = true;
  n.lastSeen = millis();
}

void drawRssiBars(int x, int y, int16_t rssi) {
  int level = 0;
  if (rssi >= -55) level = 5;
  else if (rssi >= -67) level = 4;
  else if (rssi >= -79) level = 3;
  else if (rssi >= -91) level = 2;
  else if (rssi >= -105) level = 1;

  const int heights[5] = {3, 5, 7, 9, 11};
  for (int i = 0; i < 5; i++) {
    int h = heights[i];
    int bx = x + i * 6;
    int by = y + 11 - h;
    display.drawRect(bx, by, 4, h, SSD1306_WHITE);
    if (i < level) display.fillRect(bx + 1, by + 1, 2, h - 2, SSD1306_WHITE);
  }
}

void oledDrawMessageNow() {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(oledTitle);
  display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
  display.setCursor(0, 19);
  display.println(oledLine1);
  display.setCursor(0, 31);
  display.println(oledLine2);
  display.setCursor(0, 43);
  display.println(oledLine3);
  display.display();
}

void oledDrawIdleNow(bool secure, const char *footer) {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("ABHEDYA NODE ");
  display.println(NODE_ID);
  display.drawFastHLine(0, 10, 128, SSD1306_WHITE);
  display.setCursor(0, 13);
  display.print("LINK: ");
  display.println(secure ? "SECURE / AES-GCM" : "NOT CONNECTED");
  display.setCursor(0, 23);
  display.println("NEARBY LORA NODES");

  for (uint8_t id = 1; id <= MAX_TRACKED_NODES; id++) {
    if (id == NODE_ID) continue;
    uint8_t row = (id < NODE_ID) ? id - 1 : id - 2;
    int y = 33 + row * 10;
    if (y > 55) continue;

    display.setCursor(0, y);
    display.print("NODE ");
    display.print(id);

    NeighborInfo &n = neighborInfo[id];
    if (n.seen && (millis() - n.lastSeen <= NEIGHBOR_TIMEOUT_MS)) {
      display.setCursor(42, y);
      display.print(n.rssi);
      display.print("dBm");
      drawRssiBars(92, y - 1, n.rssi);
    } else {
      display.setCursor(48, y);
      display.print("--");
    }
  }

  display.display();
}

void oledRefresh(bool secure, bool txActive,
                 bool rxActive, uint16_t packetNumber,
                 int16_t lastRssi, const char *idleFooter) {
  if (!oledReady || millis() - oledLastDraw < 250) return;
  oledLastDraw = millis();

  if (oledMessageActive && (int32_t)(millis() - oledMessageUntil) < 0) {
    oledDrawMessageNow();
    return;
  }
  oledMessageActive = false;

  if (txActive) {
    char l1[22], l2[22], l3[22];
    snprintf(l1, sizeof(l1), "AES-256-GCM ACTIVE");
    snprintf(l2, sizeof(l2), "VOICE PACKET: %u", packetNumber);
    snprintf(l3, sizeof(l3), "PTT HELD - TX");
    oledSetMessage("SECURE VOICE TX", l1, l2, l3);
    oledDrawMessageNow();
    oledMessageActive = false; // dynamic page; refresh again next interval
    return;
  }

  if (rxActive) {
    char l1[22], l2[22], l3[22];
    snprintf(l1, sizeof(l1), "AES-256-GCM VERIFIED");
    snprintf(l2, sizeof(l2), "VOICE PACKET: %u", packetNumber);
    snprintf(l3, sizeof(l3), "RSSI: %d dBm", lastRssi);
    oledSetMessage("SECURE VOICE RX", l1, l2, l3);
    oledDrawMessageNow();
    oledMessageActive = false;
    return;
  }

  oledDrawIdleNow(secure, idleFooter);
}

// ---------------- RADIO CONFIG ----------------
#define LORA_FREQ 868E6
#define LORA_SYNC 0xA5

// ---------------- AUDIO CONFIG ----------------
#define MIC_RATE       16000
#define RAW_SAMPLES      640
#define PCM_SAMPLES      320
#define CODEC_BYTES        8
#define FRAMES_PER_PACKET  5
#define HEADER_SIZE        4
#define PLAIN_PACKET_SIZE 44
#define AUDIO_TASK_STACK 24576

// ---------------- ML-KEM-768 SIZES ----------------
#define PK_SIZE       1184
#define SK_SIZE       2400
#define CT_SIZE       1088
#define SS_SIZE       32
#define KEYGEN_COINS  64
#define ENC_COINS     32
#define KEM_TASK_STACK 32768

// ---------------- HANDSHAKE PACKET TYPES ----------------
#define TYPE_PUBLIC_KEY  1
#define TYPE_CIPHERTEXT  2
#define TYPE_CHUNK_ACK   3
#define TYPE_HELLO      10
#define TYPE_HELLO_ACK  11
#define PROTOCOL_VERSION 1

// Fragment frame: type, src, dst, sessionID[2], index, total, len, payload
#define FRAG_HEADER_SIZE 8
#define FRAG_DATA_SIZE 180
#define ACK_PACKET_SIZE 7
#define ACK_TIMEOUT_MS  3500
#define CHUNK_RETRIES   4
#define HANDSHAKE_TIMEOUT_MS 90000UL

// ---------------- SECURE VOICE PACKET ----------------
// 0..6 header/AAD, 7..18 nonce, 19..58 ciphertext, 59..74 tag
#define VOICE_TYPE       0x20
#define VOICE_HEADER_LEN 7
#define GCM_NONCE_SIZE   12
#define GCM_TAG_SIZE     16
#define VOICE_CIPHER_SIZE 40
#define SECURE_VOICE_SIZE (VOICE_HEADER_LEN + GCM_NONCE_SIZE + VOICE_CIPHER_SIZE + GCM_TAG_SIZE)

// ============================================================
// GLOBAL AUDIO STATE - same proven capture/encode path
// ============================================================
I2SClass microphone(I2S_NUM_0);
I2SClass speaker(I2S_NUM_1);
struct CODEC2 *codec = nullptr; // Codec2 encoder

#define CODEC_STACK_BYTES (48 * 1024)

struct VoiceAudioPacket {
  uint8_t compressed[VOICE_CIPHER_SIZE];
  uint16_t sequence;
};
static QueueHandle_t audioQueue = nullptr;
static volatile uint32_t receivedVoicePackets = 0;
static volatile uint32_t authFailures = 0;
static volatile uint32_t replayDrops = 0;
static volatile uint32_t queueDrops = 0;
static volatile uint32_t lastPlaybackAt = 0;
static volatile uint16_t lastPlaybackSequence = 0;
static volatile int16_t lastVoiceRSSI = -127;
static bool rxNoncePrefixReady = false;
static uint8_t rxNoncePrefix[4] = {};
static uint64_t rxLastNonceCounter = 0;

bool decryptVoicePayload(const uint8_t *packet, int length, uint8_t *plain40, uint16_t &sequence);

static int32_t rawSamples[RAW_SAMPLES];
static int16_t pcmSamples[PCM_SAMPLES];
static uint8_t plainVoicePacket[PLAIN_PACKET_SIZE];
static uint8_t secureVoicePacket[SECURE_VOICE_SIZE];
static volatile uint8_t frameIndex = 0;
static uint16_t sequenceNumber = 0;

volatile bool pttActive = false;
bool lastRawButton = HIGH;
bool stableButton = HIGH;
unsigned long debounceTime = 0;

// ============================================================
// PQC GLOBALS
// ============================================================
static uint8_t publicKey[PK_SIZE];
static uint8_t secretKey[SK_SIZE];
static uint8_t ciphertext[CT_SIZE];
static uint8_t sharedSecret[SS_SIZE];
static uint8_t sessionKey[32];
static uint8_t keygenCoins[KEYGEN_COINS];

volatile bool keypairReady = false;
volatile bool keygenFailed = false;
volatile bool decapDone = false;
volatile bool decapFailed = false;
volatile bool sessionKeyReady = false;
volatile bool handshakeRequested = false;
volatile bool handshakeInProgress = false;
static uint32_t nextBeaconAt = 0;
static uint16_t beaconSequence = 0;
static bool keyReadyScreenShown = false;
static volatile uint32_t txVoicePackets = 0;

static uint32_t helloNonce = 0;
static uint16_t sessionID = 0;
static uint8_t txNoncePrefix[4];
static uint64_t txNonceCounter = 0;

// ============================================================
// RANDOM / KEY DERIVATION
// Same KDF and native ML-KEM APIs as the existing Abhedya code.
// ============================================================
void getRandomBytes(uint8_t *buffer, size_t length) {
  for (size_t i = 0; i < length; i += 4) {
    uint32_t r = esp_random();
    size_t n = (length - i >= 4) ? 4 : (length - i);
    memcpy(buffer + i, &r, n);
  }
}

bool deriveSessionKey() {
  const char context[] = "PQC-LORA-SESSION-V1";
  uint8_t input[(sizeof(context) - 1) + SS_SIZE];
  memcpy(input, context, sizeof(context) - 1);
  memcpy(input + sizeof(context) - 1, sharedSecret, SS_SIZE);

  int rc = mbedtls_sha256(input, sizeof(input), sessionKey, 0);
  memset(input, 0, sizeof(input));
  if (rc != 0) {
    Serial.printf("[CRYPTO] SHA-256 KDF failed: %d\n", rc);
    return false;
  }
  return true;
}

// ============================================================
// ML-KEM KEY GENERATION - kept off the audio task
// ============================================================
void mlkemKeygenTask(void *parameter) {
  Serial.println("[PQC] ML-KEM-768 key generation started");
  getRandomBytes(keygenCoins, sizeof(keygenCoins));
  int rc = PQCP_MLKEM_NATIVE_MLKEM768_keypair_derand(
    publicKey, secretKey, keygenCoins
  );
  if (rc == 0) {
    keypairReady = true;
    Serial.println("[PQC] ML-KEM-768 keypair ready");
  } else {
    keygenFailed = true;
    Serial.printf("[PQC] Key generation failed: %d\n", rc);
  }
  vTaskDelete(nullptr);
}

void mlkemDecapTask(void *parameter) {
  Serial.println("[PQC] Decapsulation started");
  int rc = PQCP_MLKEM_NATIVE_MLKEM768_dec(
    sharedSecret, ciphertext, secretKey
  );
  if (rc != 0) {
    decapFailed = true;
    decapDone = true;
    Serial.printf("[PQC] Decapsulation failed: %d\n", rc);
    vTaskDelete(nullptr);
    return;
  }

  if (!deriveSessionKey()) {
    decapFailed = true;
    decapDone = true;
    vTaskDelete(nullptr);
    return;
  }

  // Direction byte prevents Node 1 and Node 2 nonce-domain collisions
  // while both directions intentionally share the same AES session key.
  txNoncePrefix[0] = NODE_ID;
  getRandomBytes(txNoncePrefix + 1, sizeof(txNoncePrefix) - 1);
  txNonceCounter = 0;
  decapFailed = false;
  decapDone = true;
  Serial.println("[PQC] Shared secret decapsulated");
  Serial.println("[CRYPTO] AES-256-GCM session key derived");
  vTaskDelete(nullptr);
}

// ============================================================
// LOW-LEVEL LORA HELPERS - only the main loop uses radio during
// handshake. Audio task uses radio only after session ready.
// ============================================================
bool sendRawPacket(const uint8_t *data, uint8_t length) {
  if (!LoRa.beginPacket()) return false;
  LoRa.write(data, length);
  return LoRa.endPacket(false) == 1; // synchronous during handshake
}

int readRawPacket(uint8_t *buffer, size_t capacity, int *actualSize = nullptr) {
  int packetSize = LoRa.parsePacket();
  if (packetSize <= 0) return 0;
  int16_t rxRssi = LoRa.packetRssi();
  float rxSnr = LoRa.packetSnr();

  int count = 0;
  while (LoRa.available()) {
    int value = LoRa.read();
    if (count < (int)capacity) buffer[count] = (uint8_t)value;
    count++;
  }
  if (actualSize) *actualSize = packetSize;
  if (count >= 2 && buffer[1] == PEER_ID) rememberNeighbor(PEER_ID, rxRssi, rxSnr);
  return count;
}

void serviceIdleRadio() {
  // Half-duplex: never parse RX while this node is transmitting.
  if (handshakeInProgress || pttActive) return;

  int packetSize = LoRa.parsePacket();
  if (packetSize > 0) {
    int16_t rssi = LoRa.packetRssi();
    float snr = LoRa.packetSnr();
    uint8_t rx[255];
    int count = 0;
    while (LoRa.available()) {
      int value = LoRa.read();
      if (count < (int)sizeof(rx)) rx[count] = (uint8_t)value;
      count++;
    }
    if (count > (int)sizeof(rx)) return;

    if (count == 8 && packetSize == 8 &&
        rx[0] == TYPE_START_REQUEST && rx[1] == PEER_ID &&
        rx[2] == NODE_ID && rx[3] == PROTOCOL_VERSION) {
      rememberNeighbor(PEER_ID, rssi, snr);
      if (!sessionKeyReady && !keygenFailed) {
        handshakeRequested = true;
        oledSetMessage("PQC REQUEST", "Node 2 requested link", "Preparing ML-KEM", "Keypair owner: Node 1");
        Serial.println("[PQC] Handshake requested by Node 2 button");
      }
    } else if (count == 5 && packetSize == 5 &&
               rx[0] == TYPE_NEIGHBOR_BEACON &&
               rx[1] != NODE_ID && rx[2] == 0xFF) {
      rememberNeighbor(rx[1], rssi, snr);
    } else if (sessionKeyReady && count == SECURE_VOICE_SIZE &&
               packetSize == SECURE_VOICE_SIZE && rx[0] == 0xAB &&
               rx[1] == 0xCD && rx[2] == VOICE_TYPE) {
      static uint8_t plaintext[VOICE_CIPHER_SIZE];
      uint16_t seq = 0;
      if (decryptVoicePayload(rx, packetSize, plaintext, seq)) {
        rememberNeighbor(rx[3], rssi, snr);
        lastVoiceRSSI = rssi;
        VoiceAudioPacket item;
        memcpy(item.compressed, plaintext, VOICE_CIPHER_SIZE);
        item.sequence = seq;
        if (xQueueSend(audioQueue, &item, 0) == pdTRUE) {
          receivedVoicePackets++;
          Serial.printf("[RX] Authenticated voice from Node 2 #%u | RSSI %d dBm | SNR %.1f dB\n",
                        seq, rssi, snr);
        } else {
          queueDrops++;
          Serial.println("[RX] Playback queue full; packet dropped");
        }
      }
    }
  }

  if (!handshakeRequested && millis() >= nextBeaconAt) {
    uint8_t beacon[5] = {
      TYPE_NEIGHBOR_BEACON, NODE_ID, 0xFF,
      (uint8_t)(beaconSequence >> 8), (uint8_t)beaconSequence
    };
    if (sendRawPacket(beacon, sizeof(beacon))) beaconSequence++;
    nextBeaconAt = millis() + BEACON_INTERVAL_MS;
  }
}

void sendHello() {
  oledSetMessage("PQC HANDSHAKE", "Sending HELLO", "Waiting for Node 2", "ML-KEM-768");
  uint8_t packet[8] = {
    TYPE_HELLO, NODE_ID, PEER_ID, PROTOCOL_VERSION,
    (uint8_t)(helloNonce >> 24),
    (uint8_t)(helloNonce >> 16),
    (uint8_t)(helloNonce >> 8),
    (uint8_t)helloNonce
  };
  sendRawPacket(packet, sizeof(packet));
  Serial.println("[PQC] HELLO sent; waiting for receiver");
}

void sendChunkAck(uint8_t chunk, uint8_t total) {
  uint8_t ack[ACK_PACKET_SIZE] = {
    TYPE_CHUNK_ACK, NODE_ID, PEER_ID,
    (uint8_t)(sessionID >> 8), (uint8_t)sessionID,
    chunk, total
  };
  sendRawPacket(ack, sizeof(ack));
}

bool waitForChunkAck(uint8_t expectedChunk, uint8_t total) {
  uint32_t start = millis();
  uint8_t rx[255];
  int actual = 0;

  while (millis() - start < ACK_TIMEOUT_MS) {
    int count = readRawPacket(rx, sizeof(rx), &actual);
    if (count > 0 && actual == ACK_PACKET_SIZE && count == ACK_PACKET_SIZE) {
      if (rx[0] == TYPE_CHUNK_ACK && rx[1] == PEER_ID &&
          rx[2] == NODE_ID &&
          (((uint16_t)rx[3] << 8) | rx[4]) == sessionID &&
          rx[5] == expectedChunk && rx[6] == total) {
        return true;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

bool sendOneFragment(uint8_t type, uint8_t index, uint8_t total,
                     const uint8_t *data, uint8_t length) {
  uint8_t packet[FRAG_HEADER_SIZE + FRAG_DATA_SIZE];
  packet[0] = type;
  packet[1] = NODE_ID;
  packet[2] = PEER_ID;
  packet[3] = (uint8_t)(sessionID >> 8);
  packet[4] = (uint8_t)sessionID;
  packet[5] = index;
  packet[6] = total;
  packet[7] = length;
  memcpy(packet + FRAG_HEADER_SIZE, data, length);

  for (uint8_t attempt = 1; attempt <= CHUNK_RETRIES; attempt++) {
    char progress1[22];
    snprintf(progress1, sizeof(progress1), "Fragment %u of %u", index + 1, total);
    oledSetMessage("SENDING PUBLIC KEY", progress1, "Waiting for ACK", "LoRa transfer");
    bool txOk = sendRawPacket(packet, FRAG_HEADER_SIZE + length);
    Serial.printf("[PQC] TX type=%u fragment %u/%u attempt %u/%u\n",
                  type, index + 1, total, attempt, CHUNK_RETRIES);
    if (txOk && waitForChunkAck(index, total)) return true;
    Serial.println("[PQC] Fragment ACK timeout; retrying");
  }
  return false;
}

bool sendFragmented(uint8_t type, const uint8_t *data, uint16_t length) {
  uint8_t total = (uint8_t)((length + FRAG_DATA_SIZE - 1) / FRAG_DATA_SIZE);
  if (total == 0 || total > 16) return false;

  for (uint8_t i = 0; i < total; i++) {
    uint16_t offset = (uint16_t)i * FRAG_DATA_SIZE;
    uint16_t remaining = length - offset;
    uint8_t part = (remaining > FRAG_DATA_SIZE) ? FRAG_DATA_SIZE : (uint8_t)remaining;
    if (!sendOneFragment(type, i, total, data + offset, part)) return false;
  }
  return true;
}

// Wait for responder's fragmented ML-KEM ciphertext and ACK each fragment.
bool receiveCiphertext() {
  bool seen[16] = {};
  uint8_t expectedTotal = 0;
  uint8_t received = 0;
  uint32_t start = millis();
  uint8_t rx[255];

  Serial.println("[PQC] Waiting for ML-KEM ciphertext fragments");
  oledSetMessage("ML-KEM-768", "Waiting ciphertext", "Node 2 encapsulates", "AES key pending");

  while (millis() - start < HANDSHAKE_TIMEOUT_MS) {
    int actual = 0;
    int count = readRawPacket(rx, sizeof(rx), &actual);
    if (count <= 0) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    if (actual < FRAG_HEADER_SIZE || count < FRAG_HEADER_SIZE) continue;
    if (rx[0] != TYPE_CIPHERTEXT || rx[1] != PEER_ID || rx[2] != NODE_ID) continue;

    uint16_t sid = ((uint16_t)rx[3] << 8) | rx[4];
    uint8_t index = rx[5];
    uint8_t total = rx[6];
    uint8_t partLength = rx[7];

    if (sid != sessionID || total == 0 || total > 16 || index >= total) continue;
    if (actual != FRAG_HEADER_SIZE + partLength || count != actual) continue;

    uint16_t offset = (uint16_t)index * FRAG_DATA_SIZE;
    uint16_t expectedPart = (offset + FRAG_DATA_SIZE <= CT_SIZE)
      ? FRAG_DATA_SIZE : (CT_SIZE - offset);
    if (offset >= CT_SIZE || partLength != expectedPart) continue;
    if (expectedTotal == 0) expectedTotal = total;
    if (total != expectedTotal || total != (CT_SIZE + FRAG_DATA_SIZE - 1) / FRAG_DATA_SIZE) continue;

    memcpy(ciphertext + offset, rx + FRAG_HEADER_SIZE, partLength);
    sendChunkAck(index, total);
    if (!seen[index]) {
      seen[index] = true;
      received++;
      Serial.printf("[PQC] CT fragment %u/%u received\n", index + 1, total);
      char progress1[22];
      snprintf(progress1, sizeof(progress1), "Ciphertext %u/%u", received, total);
      oledSetMessage("ML-KEM-768", "Receiving ciphertext", progress1, "Node 2 -> Node 1");
    }
    if (received == expectedTotal) return true;
  }
  Serial.println("[PQC] Ciphertext receive timeout");
  return false;
}

// ============================================================
// SECURE VOICE PACKET ENCRYPTION
// ============================================================
void writeU64BE(uint8_t *out, uint64_t value) {
  for (int i = 7; i >= 0; --i) {
    out[i] = (uint8_t)value;
    value >>= 8;
  }
}

bool encryptVoicePayload(const uint8_t *plain40, uint16_t seq,
                         uint8_t *outPacket) {
  outPacket[0] = 0xAB;
  outPacket[1] = 0xCD;
  outPacket[2] = VOICE_TYPE;
  outPacket[3] = NODE_ID;
  outPacket[4] = PEER_ID;
  outPacket[5] = (uint8_t)(seq >> 8);
  outPacket[6] = (uint8_t)seq;

  memcpy(outPacket + 7, txNoncePrefix, sizeof(txNoncePrefix));
  writeU64BE(outPacket + 11, ++txNonceCounter);

  mbedtls_gcm_context gcm;
  mbedtls_gcm_init(&gcm);
  int rc = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, sessionKey, 256);

  if (rc == 0) {
    rc = mbedtls_gcm_crypt_and_tag(
      &gcm,
      MBEDTLS_GCM_ENCRYPT,
      VOICE_CIPHER_SIZE,
      outPacket + 7,
      GCM_NONCE_SIZE,
      outPacket,
      VOICE_HEADER_LEN,
      plain40,
      outPacket + VOICE_HEADER_LEN + GCM_NONCE_SIZE,
      GCM_TAG_SIZE,
      outPacket + VOICE_HEADER_LEN + GCM_NONCE_SIZE + VOICE_CIPHER_SIZE
    );
  }
  mbedtls_gcm_free(&gcm);
  if (rc != 0) {
    Serial.printf("[CRYPTO] Voice encryption failed: %d\n", rc);
    return false;
  }
  return true;
}

// ============================================================
// SECURE VOICE RX (Node 2 -> Node 1)
// ============================================================
uint64_t readU64BE(const uint8_t *in) {
  uint64_t value = 0;
  for (int i = 0; i < 8; ++i) value = (value << 8) | in[i];
  return value;
}

bool decryptVoicePayload(const uint8_t *packet, int length,
                         uint8_t *plain40, uint16_t &sequence) {
  if (length != SECURE_VOICE_SIZE) return false;
  if (packet[0] != 0xAB || packet[1] != 0xCD || packet[2] != VOICE_TYPE ||
      packet[3] != PEER_ID || packet[4] != NODE_ID) return false;

  sequence = ((uint16_t)packet[5] << 8) | packet[6];
  const uint8_t *nonce = packet + VOICE_HEADER_LEN;
  const uint8_t *encrypted = nonce + GCM_NONCE_SIZE;
  const uint8_t *tag = encrypted + VOICE_CIPHER_SIZE;

  mbedtls_gcm_context gcm;
  mbedtls_gcm_init(&gcm);
  int rc = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, sessionKey, 256);
  if (rc == 0) {
    rc = mbedtls_gcm_auth_decrypt(
      &gcm, VOICE_CIPHER_SIZE, nonce, GCM_NONCE_SIZE,
      packet, VOICE_HEADER_LEN, tag, GCM_TAG_SIZE, encrypted, plain40
    );
  }
  mbedtls_gcm_free(&gcm);
  if (rc != 0) {
    authFailures++;
    Serial.println("[CRYPTO] AES-GCM authentication failed; RX packet dropped");
    return false;
  }

  uint64_t counter = readU64BE(nonce + 4);
  if (counter == 0) {
    replayDrops++;
    return false;
  }
  if (!rxNoncePrefixReady) {
    memcpy(rxNoncePrefix, nonce, 4);
    rxLastNonceCounter = counter;
    rxNoncePrefixReady = true;
  } else {
    if (memcmp(rxNoncePrefix, nonce, 4) != 0 || counter <= rxLastNonceCounter) {
      replayDrops++;
      Serial.println("[CRYPTO] Replay/out-of-session voice packet rejected");
      return false;
    }
    rxLastNonceCounter = counter;
  }
  return true;
}

void codecPlaybackTask(void *parameter) {
  Serial.println("[CODEC2] Creating Node 1 playback decoder");
  CODEC2 *decoder = codec2_create(CODEC2_MODE_1600);
  if (!decoder) {
    Serial.println("[FATAL] Node 1 Codec2 decoder creation failed");
    vTaskDelete(nullptr);
    return;
  }
  static int16_t pcm[PCM_SAMPLES];
  static uint8_t encoded[CODEC_BYTES];
  static VoiceAudioPacket packet;
  Serial.printf("[PLAYBACK] Decoder ready; free stack=%u bytes\n",
                (unsigned)uxTaskGetStackHighWaterMark(nullptr));

  while (true) {
    if (xQueueReceive(audioQueue, &packet, portMAX_DELAY) != pdTRUE) continue;
    for (int frame = 0; frame < FRAMES_PER_PACKET; ++frame) {
      memcpy(encoded, packet.compressed + frame * CODEC_BYTES, CODEC_BYTES);
      codec2_decode(decoder, pcm, encoded);
      size_t written = speaker.write((uint8_t *)pcm, sizeof(pcm));
      if (written != sizeof(pcm)) {
        Serial.printf("[SPEAKER] Node 1 partial write %u/640\n", (unsigned)written);
      }
    }
    lastPlaybackSequence = packet.sequence;
    lastPlaybackAt = millis();
    Serial.printf("[PLAYBACK] Node 1 RX packet #%u decoded | min free stack=%u bytes\n",
                  packet.sequence,
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  }
}

void speakerTestNode1() {
  static int16_t tone[800];
  for (int i = 0; i < 800; ++i)
    tone[i] = (int16_t)(5000.0f * sinf(2.0f * PI * 440.0f * i / 8000.0f));
  size_t n = speaker.write((uint8_t *)tone, sizeof(tone));
  Serial.printf("[SPEAKER] Node 1 test tone bytes=%u/%u\n",
                (unsigned)n, (unsigned)sizeof(tone));
  delay(250);
  memset(tone, 0, sizeof(tone));
  speaker.write((uint8_t *)tone, sizeof(tone));
}

// ============================================================
// PTT
// ============================================================
void updatePTT() {
  bool reading = digitalRead(PTT_PIN);
  if (reading != lastRawButton) {
    lastRawButton = reading;
    debounceTime = millis();
  }

  if (millis() - debounceTime >= 35 && reading != stableButton) {
    stableButton = reading;
    if (stableButton == LOW) {
      if (sessionKeyReady) {
        Serial.println("[PTT] SECURE TRANSMISSION STARTED");
        oledSetIdle();
      } else {
        Serial.println("[PTT] First press requests PQC handshake");
        handshakeRequested = true;
        oledSetMessage("CONNECT REQUEST", "Starting handshake", "ML-KEM-768", "Keep Node 2 on");
      }
      frameIndex = 0;
    } else {
      Serial.println("[PTT] TRANSMISSION STOPPED");
      frameIndex = 0;
    }
  }
  pttActive = sessionKeyReady && (stableButton == LOW);
}

// ============================================================
// CAPTURE 40 ms AND DOWNSAMPLE 16 kHz -> 8 kHz
// ============================================================
bool captureAudio() {
  size_t received = microphone.readBytes((char *)rawSamples, sizeof(rawSamples));
  if (received != sizeof(rawSamples)) {
    Serial.println("[MIC] Read error");
    return false;
  }

  int64_t sum = 0;
  for (int i = 0; i < PCM_SAMPLES; i++) {
    int32_t a = rawSamples[2 * i] >> 16;
    int32_t b = rawSamples[2 * i + 1] >> 16;
    int32_t sample = (a + b) / 2;
    pcmSamples[i] = (int16_t)sample;
    sum += sample;
  }

  int32_t dc = (int32_t)(sum / PCM_SAMPLES);
  for (int i = 0; i < PCM_SAMPLES; i++) {
    int32_t value = (int32_t)pcmSamples[i] - dc;
    if (value > 32767) value = 32767;
    if (value < -32768) value = -32768;
    pcmSamples[i] = (int16_t)value;
  }
  return true;
}

// ============================================================
// AUDIO TASK - retains the working Codec2 encoder pipeline.
// Radio is only used by this task after PQC sessionReady.
// ============================================================
void audioTask(void *parameter) {
  Serial.println("[CODEC2] Creating encoder");
  codec = codec2_create(CODEC2_MODE_1600);
  if (!codec) {
    Serial.println("[ERROR] Codec2 initialization failed");
    vTaskDelete(nullptr);
    return;
  }
  codec2_set_lpc_post_filter(codec, 1, 0, 0.8, 0.2);
  plainVoicePacket[0] = 0xAB;
  plainVoicePacket[1] = 0xCD;
  Serial.println("[CODEC2] Encoder ready; waiting for PQC session");

  while (true) {
    if (!sessionKeyReady || !pttActive) {
      frameIndex = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    if (!captureAudio()) continue;
    if (!pttActive || !sessionKeyReady) {
      frameIndex = 0;
      continue;
    }

    uint8_t *destination = &plainVoicePacket[HEADER_SIZE + frameIndex * CODEC_BYTES];
    codec2_encode(codec, destination, pcmSamples);
    frameIndex++;

    if (frameIndex == FRAMES_PER_PACKET) {
      plainVoicePacket[2] = (uint8_t)(sequenceNumber >> 8);
      plainVoicePacket[3] = (uint8_t)sequenceNumber;

      if (!encryptVoicePayload(
            plainVoicePacket + HEADER_SIZE,
            sequenceNumber,
            secureVoicePacket)) {
        frameIndex = 0;
        continue;
      }

      if (LoRa.beginPacket()) {
        LoRa.write(secureVoicePacket, SECURE_VOICE_SIZE);
        if (LoRa.endPacket(true)) {
          Serial.printf("[TX] SECURE packet #%u | %u bytes\n",
                        sequenceNumber, (unsigned)SECURE_VOICE_SIZE);
          sequenceNumber++;
          txVoicePackets++;
        } else {
          Serial.println("[LORA] Secure TX start failed");
        }
      } else {
        Serial.println("[LORA] Radio busy; voice packet skipped");
      }
      frameIndex = 0;
    }
  }
}

// ============================================================
// HANDSHAKE SERVICE - TX is initiator / keypair owner
// ============================================================
bool waitForHelloAck() {
  uint32_t start = millis();
  uint32_t lastHello = 0;
  uint8_t rx[255];

  while (millis() - start < HANDSHAKE_TIMEOUT_MS) {
    if (millis() - lastHello >= 600) {
      sendHello();
      lastHello = millis();
    }

    int actual = 0;
    int count = readRawPacket(rx, sizeof(rx), &actual);
    if (count == 8 && actual == 8 && rx[0] == TYPE_HELLO_ACK &&
        rx[1] == PEER_ID && rx[2] == NODE_ID && rx[3] == PROTOCOL_VERSION) {
      uint32_t echoed = ((uint32_t)rx[4] << 24) |
                        ((uint32_t)rx[5] << 16) |
                        ((uint32_t)rx[6] << 8) | rx[7];
      if (echoed == helloNonce) {
        Serial.println("[PQC] HELLO-ACK received");
        return true;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

bool runPQCHandshake() {
  Serial.println("\n[PQC] Waiting for ML-KEM keypair");
  oledSetMessage("PQC HANDSHAKE", "Waiting for ML-KEM", "keypair to finish", "Voice locked");
  while (!keypairReady && !keygenFailed) vTaskDelay(pdMS_TO_TICKS(20));
  if (keygenFailed) {
    Serial.println("[PQC] Key generation failed; voice remains locked");
    oledSetMessage("PQC FAILED", "ML-KEM keygen failed", "Voice remains locked", "Retry after reboot");
    return false;
  }

  helloNonce = esp_random();
  if ((helloNonce & 0xFFFF) == 0) helloNonce++;
  sessionID = (uint16_t)(helloNonce & 0xFFFF);

  Serial.println("[PQC] Initiating ML-KEM-768 handshake with Node 2");
  oledSetMessage("PQC HANDSHAKE", "Contacting Node 2", "HELLO / HELLO-ACK", "Waiting for peer");
  if (!waitForHelloAck()) {
    Serial.println("[PQC] No HELLO-ACK; reset both nodes and retry");
    oledSetMessage("PQC TIMEOUT", "Node 2 did not reply", "Check power / radio", "Press to retry");
    return false;
  }

  Serial.println("[PQC] Sending ML-KEM public key (1184 bytes)");
  oledSetMessage("ML-KEM-768", "Peer connected", "Sending public key", "1184 bytes");
  if (!sendFragmented(TYPE_PUBLIC_KEY, publicKey, PK_SIZE)) {
    Serial.println("[PQC] Public-key transfer failed");
    oledSetMessage("PQC FAILED", "Public key transfer", "failed / no ACK", "Restart and retry");
    return false;
  }
  Serial.println("[PQC] Public key delivered; waiting for ciphertext");

  if (!receiveCiphertext()) {
    Serial.println("[PQC] Ciphertext transfer failed");
    oledSetMessage("PQC FAILED", "Ciphertext timeout", "Voice remains locked", "Restart and retry");
    return false;
  }
  Serial.println("[PQC] Complete ML-KEM ciphertext received");

  oledSetMessage("ML-KEM-768", "Ciphertext received", "Decapsulating...", "Deriving AES key");
  BaseType_t result = xTaskCreatePinnedToCore(
    mlkemDecapTask, "MLKEM_DECAP", KEM_TASK_STACK,
    nullptr, 1, nullptr, 0
  );
  if (result != pdPASS) {
    Serial.println("[PQC] Decapsulation task creation failed");
    oledSetMessage("PQC FAILED", "Could not start", "decapsulation task", "Voice remains locked");
    return false;
  }

  while (!decapDone) vTaskDelay(pdMS_TO_TICKS(10));
  if (decapFailed) {
    Serial.println("[PQC] Decapsulation failed; voice remains locked");
    oledSetMessage("PQC FAILED", "Decapsulation error", "Voice remains locked", "Restart and retry");
    return false;
  }

  sessionKeyReady = true;
  rxNoncePrefixReady = false;
  rxLastNonceCounter = 0;
  Serial.println("========================================");
  Serial.println("[PQC] SESSION KEY ESTABLISHED");
  Serial.println("[CRYPTO] AES-256-GCM ENABLED");
  Serial.println("[SYSTEM] PTT UNLOCKED - SECURE VOICE READY");
  Serial.println("========================================");
  oledSetMessage("SECURE LINK READY", "ML-KEM-768: DONE", "AES-256-GCM: ON", "Press PTT to talk");
  return true;
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== ABHEDYA SECURE VOICE TX - NODE 1 ===");

  oledBegin();
  oledSetMessage("ABHEDYA NODE 1", "Starting hardware", "ML-KEM-768 keygen", "Handshake is manual");

  pinMode(PTT_PIN, INPUT_PULLUP);

  microphone.setPins(MIC_BCLK, MIC_WS, -1, MIC_DIN);
  if (!microphone.begin(
        I2S_MODE_STD,
        MIC_RATE,
        I2S_DATA_BIT_WIDTH_32BIT,
        I2S_SLOT_MODE_MONO,
        I2S_STD_SLOT_LEFT)) {
    Serial.println("[FATAL] Microphone initialization failed");
    while (true) delay(1000);
  }
  Serial.println("[MIC] INMP441 ready on I2S0 (GPIO16/17/18)");

  speaker.setPins(SPK_BCLK, SPK_WS, SPK_DOUT, -1);
  if (!speaker.begin(
        I2S_MODE_STD,
        8000,
        I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_MONO)) {
    Serial.println("[FATAL] Node 1 MAX98357A speaker initialization failed");
    while (true) delay(1000);
  }
  Serial.println("[SPEAKER] Node 1 MAX98357A ready on I2S1 (GPIO40/41/42)");
  speakerTestNode1();

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("[FATAL] LoRa initialization failed");
    while (true) delay(1000);
  }
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.setTxPower(2);
  Serial.println("[LORA] Ready: 868 MHz / SF7 / BW125 / CR4/5 / CRC");
  nextBeaconAt = millis() + 500;

  audioQueue = xQueueCreate(4, sizeof(VoiceAudioPacket));
  if (audioQueue == nullptr) {
    Serial.println("[FATAL] Node 1 playback queue creation failed");
    while (true) delay(1000);
  }

  BaseType_t playbackResult = xTaskCreatePinnedToCore(
    codecPlaybackTask, "VoicePlayback", CODEC_STACK_BYTES, nullptr, 2, nullptr, 1
  );
  if (playbackResult != pdPASS) {
    Serial.println("[FATAL] Node 1 playback task creation failed");
    while (true) delay(1000);
  }

  BaseType_t audioResult = xTaskCreatePinnedToCore(
    audioTask, "VoiceTX", AUDIO_TASK_STACK, nullptr, 2, nullptr, 0
  );
  if (audioResult != pdPASS) {
    Serial.println("[FATAL] Audio task creation failed");
    while (true) delay(1000);
  }

  BaseType_t keygenResult = xTaskCreatePinnedToCore(
    mlkemKeygenTask, "MLKEM_KEYGEN", KEM_TASK_STACK,
    nullptr, 1, nullptr, 0
  );
  if (keygenResult != pdPASS) {
    keygenFailed = true;
    Serial.println("[FATAL] ML-KEM keygen task creation failed");
  }
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  updatePTT();

  static bool keygenScreenShown = false;
  if (!keypairReady && !keygenFailed && !handshakeInProgress && !keygenScreenShown) {
    oledSetMessage("ABHEDYA NODE 1", "ML-KEM key generation", "in progress...", "Handshake is manual");
    keygenScreenShown = true;
  } else if (keypairReady && !sessionKeyReady && !handshakeInProgress &&
             !handshakeRequested && !keyReadyScreenShown) {
    keyReadyScreenShown = true;
    oledSetIdle();
    Serial.println("[PQC] Keypair ready. Handshake waits for a button press.");
  }

  if (!handshakeInProgress && !sessionKeyReady && !keygenFailed) {
    // Keep listening for Node 2's manual request even while ML-KEM keygen runs.
    serviceIdleRadio();
    if (handshakeRequested && keypairReady) {
      handshakeRequested = false;
      handshakeInProgress = true;
      bool ok = runPQCHandshake();
      handshakeInProgress = false;
      if (!ok) Serial.println("[PQC] Handshake did not complete; voice remains locked.");
      oledLastDraw = 0;
    }
  } else if (sessionKeyReady && !pttActive) {
    serviceIdleRadio();
  }

  bool txActive = sessionKeyReady && pttActive;
  bool rxActive = sessionKeyReady && (millis() - lastPlaybackAt < 1400);
  oledRefresh(sessionKeyReady, txActive, rxActive,
              txActive ? (uint16_t)txVoicePackets : (uint16_t)lastPlaybackSequence,
              lastVoiceRSSI,
              sessionKeyReady ? "PRESS PTT TO TALK" : "PRESS BUTTON TO LINK");

  delay(1);
}