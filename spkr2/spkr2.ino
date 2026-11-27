#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LoRa.h>
#include <ESP_I2S.h>
#include <codec2.h>
#include <string.h>
#include <math.h>
#include "src/mlkem_native.h"
#include "esp_system.h"
#include "mbedtls/sha256.h"
#include "mbedtls/gcm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ============================================================
// ABHEDYA VOICE RX - ML-KEM-768 + AES-256-GCM
// Node B (ID 2) = KEM encapsulator / speaker receiver
// Node A (ID 1) = ML-KEM keypair owner / voice transmitter
// Existing speaker, Codec2 and LoRa GPIO assignments preserved.
// ============================================================

// ---------------- LORA PINS ----------------
#define LORA_SCK   12
#define LORA_MISO  13
#define LORA_MOSI  11
#define LORA_CS    10
#define LORA_RST    9
#define LORA_DIO0  14

// ---------------- AUDIO PINS ----------------
// Existing MAX98357A remains on I2S0.
#define SPK_BCLK 16
#define SPK_WS   17
#define SPK_DOUT 18
// New INMP441 microphone uses I2S1.
#define MIC_BCLK 40
#define MIC_WS   41
#define MIC_DIN  42

// ---------------- NODE IDS ----------------
#define NODE_ID 2
#define PEER_ID 1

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

// ---------------- ML-KEM-768 SIZES ----------------
#define PK_SIZE        1184
#define CT_SIZE        1088
#define SS_SIZE          32
#define ENC_COINS        32
#define KEM_TASK_STACK 32768

// ---------------- HANDSHAKE PACKET TYPES ----------------
#define TYPE_PUBLIC_KEY  1
#define TYPE_CIPHERTEXT  2
#define TYPE_CHUNK_ACK   3
#define TYPE_HELLO      10
#define TYPE_HELLO_ACK  11
#define PROTOCOL_VERSION 1

#define FRAG_HEADER_SIZE 8
#define FRAG_DATA_SIZE 180
#define ACK_PACKET_SIZE 7
#define ACK_TIMEOUT_MS  3500
#define CHUNK_RETRIES   4

// ---------------- SECURE VOICE FRAME ----------------
#define VOICE_TYPE        0x20
#define VOICE_HEADER_LEN  7
#define GCM_NONCE_SIZE   12
#define GCM_TAG_SIZE     16
#define VOICE_CIPHER_SIZE 40
#define SECURE_VOICE_SIZE (VOICE_HEADER_LEN + GCM_NONCE_SIZE + VOICE_CIPHER_SIZE + GCM_TAG_SIZE)

// ---------------- CODEC2 PLAYBACK ----------------
#define CODEC_FRAMES 5
#define FRAME_BYTES  8
#define PCM_SAMPLES 320
#define CODEC_STACK_BYTES (48 * 1024)
#define AUDIO_TASK_STACK 24576
#define MIC_RATE 16000
#define RAW_SAMPLES 640
#define PLAIN_PACKET_SIZE 44
#define HEADER_SIZE 4

// ============================================================
// GLOBAL OBJECTS / QUEUE
// ============================================================
I2SClass speaker(I2S_NUM_0);
I2SClass microphone(I2S_NUM_1);
QueueHandle_t audioQueue = nullptr;

struct VoiceAudioPacket {
  uint8_t compressed[VOICE_CIPHER_SIZE];
  uint16_t sequence;
};

// Node 2 now also has an INMP441 -> Codec2 -> AES-GCM TX path.
static int32_t rawSamples[RAW_SAMPLES];
static int16_t pcmSamples[PCM_SAMPLES];
static uint8_t plainVoicePacket[PLAIN_PACKET_SIZE];
static uint8_t secureVoicePacket[SECURE_VOICE_SIZE];
static volatile uint8_t txFrameIndex = 0;
static uint16_t txSequenceNumber = 0;
static volatile bool pttActive = false;
static volatile uint32_t transmittedVoicePackets = 0;

// ============================================================
// PQC STATE
// ============================================================
static uint8_t publicKey[PK_SIZE];
static uint8_t ciphertext[CT_SIZE];
static uint8_t sharedSecret[SS_SIZE];
static uint8_t sessionKey[32];
static uint8_t encCoins[ENC_COINS];

volatile bool encapStarted = false;
volatile bool encapDone = false;
volatile bool encapFailed = false;
volatile bool sessionKeyReady = false;

static uint16_t sessionID = 0;
static uint32_t peerHelloNonce = 0;
static bool peerKnown = false;
static bool pkChunkSeen[16] = {};
static uint8_t pkExpectedChunks = 0;
static uint8_t pkReceivedChunks = 0;
static bool ciphertextSent = false;

// Independent nonce stream for Node 2 -> Node 1 direction.
static uint8_t txNoncePrefix[4] = {};
static uint64_t txNonceCounter = 0;

// Replay protection for incoming Node 1 -> Node 2 voice stream
static bool rxNoncePrefixReady = false;
static uint8_t rxNoncePrefix[4] = {};
static uint64_t rxLastNonceCounter = 0;

volatile uint32_t receivedVoicePackets = 0;
volatile uint32_t authFailures = 0;
volatile uint32_t replayDrops = 0;
volatile uint32_t queueDrops = 0;

// Manual handshake request + OLED/neighbor discovery state.
#define CONNECT_BUTTON 21
static bool buttonLastRaw = HIGH;
static bool buttonStable = HIGH;
static uint32_t buttonDebounceAt = 0;
static bool startRequestPending = false;
static uint32_t startRequestExpires = 0;
static uint32_t startRequestNonce = 0;
static uint32_t lastStartRequestAt = 0;
static uint32_t nextBeaconAt = 0;
static uint16_t beaconSequence = 0;
static uint32_t lastRadioActivityAt = 0;
static volatile uint32_t lastPlaybackAt = 0;
static volatile uint16_t lastPlaybackSequence = 0;
static volatile uint32_t lastVoicePacketAt = 0;
static volatile int16_t lastVoiceRSSI = -127;

// ============================================================
// RANDOM / KEY DERIVATION
// Same KDF and ML-KEM native API as the existing Abhedya code.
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
// KEM ENCAPSULATION TASK - runs away from Codec2 playback task
// ============================================================
void mlkemEncapTask(void *parameter) {
  Serial.println("[PQC] ML-KEM-768 encapsulation started");
  getRandomBytes(encCoins, sizeof(encCoins));

  int rc = PQCP_MLKEM_NATIVE_MLKEM768_enc_derand(
    ciphertext, sharedSecret, publicKey, encCoins
  );

  if (rc != 0) {
    encapFailed = true;
    encapDone = true;
    Serial.printf("[PQC] Encapsulation failed: %d\n", rc);
    vTaskDelete(nullptr);
    return;
  }

  if (!deriveSessionKey()) {
    encapFailed = true;
    encapDone = true;
    vTaskDelete(nullptr);
    return;
  }

  // Give Node 2 its own nonce namespace under the shared AES key.
  // Direction byte separates Node 2's nonce space from Node 1's under
  // the same AES key; the remaining bytes randomize this session's prefix.
  txNoncePrefix[0] = NODE_ID;
  getRandomBytes(txNoncePrefix + 1, sizeof(txNoncePrefix) - 1);
  txNonceCounter = 0;

  encapFailed = false;
  encapDone = true;
  Serial.println("[PQC] Shared secret generated");
  Serial.println("[CRYPTO] AES-256-GCM session key derived");
  vTaskDelete(nullptr);
}

void startEncapsulation() {
  if (encapStarted) return;
  oledSetMessage("ML-KEM-768", "Public key complete", "Encapsulating...", "Generating secret");
  encapStarted = true;
  encapDone = false;
  encapFailed = false;

  BaseType_t result = xTaskCreatePinnedToCore(
    mlkemEncapTask, "MLKEM_ENCAP", KEM_TASK_STACK,
    nullptr, 1, nullptr, 0
  );
  if (result != pdPASS) {
    encapStarted = false;
    encapFailed = true;
    encapDone = true;
    Serial.println("[PQC] Encapsulation task creation failed");
  }
}

// ============================================================
// LOW-LEVEL RADIO HELPERS
// ============================================================
bool sendRawPacket(const uint8_t *data, uint8_t length) {
  if (!LoRa.beginPacket()) return false;
  LoRa.write(data, length);
  return LoRa.endPacket(false) == 1;
}

void sendStartRequest() {
  uint8_t packet[8] = {
    TYPE_START_REQUEST, NODE_ID, PEER_ID, PROTOCOL_VERSION,
    (uint8_t)(startRequestNonce >> 24),
    (uint8_t)(startRequestNonce >> 16),
    (uint8_t)(startRequestNonce >> 8),
    (uint8_t)startRequestNonce
  };
  if (sendRawPacket(packet, sizeof(packet))) {
    Serial.println("[PQC] START_REQUEST sent to Node 1");
  }
}

void updateConnectButton() {
  bool reading = digitalRead(CONNECT_BUTTON);
  if (reading != buttonLastRaw) {
    buttonLastRaw = reading;
    buttonDebounceAt = millis();
  }

  if (millis() - buttonDebounceAt >= 35 && reading != buttonStable) {
    buttonStable = reading;
    if (buttonStable == LOW) {
      txFrameIndex = 0;
      if (!sessionKeyReady && !peerKnown) {
        startRequestPending = true;
        startRequestExpires = millis() + 90000UL;
        lastStartRequestAt = 0;
        startRequestNonce = esp_random();
        oledSetMessage("CONNECT REQUEST", "Requesting Node 1", "PQC handshake", "Hold or press again");
        Serial.println("[BUTTON] Node 2 requested PQC handshake");
      } else if (sessionKeyReady) {
        oledSetIdle();
        Serial.println("[PTT] Node 2 secure transmission STARTED");
      } else {
        Serial.println("[BUTTON] Handshake already in progress; voice remains locked");
      }
    } else {
      txFrameIndex = 0;
      Serial.println("[PTT] Node 2 released; returning to receive mode");
    }
  }

  // If the connect/PTT button is held through handshake completion,
  // TX starts only after the session becomes ready.
  pttActive = sessionKeyReady && (buttonStable == LOW);
}

void serviceStartRequest() {
  if (!startRequestPending || peerKnown || sessionKeyReady) return;
  if ((int32_t)(millis() - startRequestExpires) >= 0) {
    startRequestPending = false;
    oledSetMessage("REQUEST TIMEOUT", "Node 1 not found", "Check both radios", "Press button again");
    return;
  }
  if (millis() - lastStartRequestAt >= 700) {
    sendStartRequest();
    lastStartRequestAt = millis();
  }
}

void serviceNeighborBeacon() {
  if (pttActive || startRequestPending || (peerKnown && !sessionKeyReady)) return;
  if (millis() - lastRadioActivityAt < 1200) return;
  if (millis() < nextBeaconAt) return;

  uint8_t beacon[5] = {
    TYPE_NEIGHBOR_BEACON, NODE_ID, 0xFF,
    (uint8_t)(beaconSequence >> 8), (uint8_t)beaconSequence
  };
  if (sendRawPacket(beacon, sizeof(beacon))) beaconSequence++;
  nextBeaconAt = millis() + BEACON_INTERVAL_MS;
}

int readRawPacket(uint8_t *buffer, size_t capacity, int *actualSize = nullptr) {
  int packetSize = LoRa.parsePacket();
  if (packetSize <= 0) return 0;

  int count = 0;
  while (LoRa.available()) {
    int value = LoRa.read();
    if (count < (int)capacity) buffer[count] = (uint8_t)value;
    count++;
  }
  if (actualSize) *actualSize = packetSize;
  return count;
}

void sendHelloAck(uint32_t nonce) {
  uint8_t packet[8] = {
    TYPE_HELLO_ACK, NODE_ID, PEER_ID, PROTOCOL_VERSION,
    (uint8_t)(nonce >> 24),
    (uint8_t)(nonce >> 16),
    (uint8_t)(nonce >> 8),
    (uint8_t)nonce
  };
  sendRawPacket(packet, sizeof(packet));
  Serial.println("[PQC] HELLO-ACK sent");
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
    if (count == ACK_PACKET_SIZE && actual == ACK_PACKET_SIZE &&
        rx[0] == TYPE_CHUNK_ACK && rx[1] == PEER_ID &&
        rx[2] == NODE_ID &&
        (((uint16_t)rx[3] << 8) | rx[4]) == sessionID &&
        rx[5] == expectedChunk && rx[6] == total) {
      return true;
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
    snprintf(progress1, sizeof(progress1), "Ciphertext %u/%u", index + 1, total);
    oledSetMessage("ML-KEM-768", "Sending ciphertext", progress1, "Waiting for ACK");
    bool txOk = sendRawPacket(packet, FRAG_HEADER_SIZE + length);
    Serial.printf("[PQC] TX ciphertext fragment %u/%u attempt %u/%u\n",
                  index + 1, total, attempt, CHUNK_RETRIES);
    if (txOk && waitForChunkAck(index, total)) return true;
    Serial.println("[PQC] Ciphertext ACK timeout; retrying");
  }
  return false;
}

bool sendFragmentedCiphertext() {
  uint8_t total = (uint8_t)((CT_SIZE + FRAG_DATA_SIZE - 1) / FRAG_DATA_SIZE);
  for (uint8_t i = 0; i < total; i++) {
    uint16_t offset = (uint16_t)i * FRAG_DATA_SIZE;
    uint16_t remaining = CT_SIZE - offset;
    uint8_t part = (remaining > FRAG_DATA_SIZE) ? FRAG_DATA_SIZE : (uint8_t)remaining;
    if (!sendOneFragment(TYPE_CIPHERTEXT, i, total, ciphertext + offset, part)) {
      return false;
    }
  }
  return true;
}

// ============================================================
// ML-KEM PUBLIC KEY FRAGMENT REASSEMBLY
// ============================================================
void handlePublicKeyFragment(const uint8_t *rx, int actual, int count) {
  if (!peerKnown || actual < FRAG_HEADER_SIZE || count < FRAG_HEADER_SIZE) return;
  if (rx[0] != TYPE_PUBLIC_KEY || rx[1] != PEER_ID || rx[2] != NODE_ID) return;

  uint16_t sid = ((uint16_t)rx[3] << 8) | rx[4];
  uint8_t index = rx[5];
  uint8_t total = rx[6];
  uint8_t partLength = rx[7];

  if (sid != sessionID || total == 0 || total > 16 || index >= total) return;
  if (actual != FRAG_HEADER_SIZE + partLength || count != actual) return;
  if (total != (PK_SIZE + FRAG_DATA_SIZE - 1) / FRAG_DATA_SIZE) return;

  uint16_t offset = (uint16_t)index * FRAG_DATA_SIZE;
  if (offset >= PK_SIZE) return;
  uint16_t expectedPart = (offset + FRAG_DATA_SIZE <= PK_SIZE)
    ? FRAG_DATA_SIZE : (PK_SIZE - offset);
  if (partLength != expectedPart) return;

  memcpy(publicKey + offset, rx + FRAG_HEADER_SIZE, partLength);
  sendChunkAck(index, total); // ACK duplicates too, so lost ACKs can recover.

  if (!pkChunkSeen[index]) {
    pkChunkSeen[index] = true;
    pkReceivedChunks++;
    pkExpectedChunks = total;
    Serial.printf("[PQC] Public-key fragment %u/%u received\n", index + 1, total);
    char p[22];
    snprintf(p, sizeof(p), "Public key %u/%u", pkReceivedChunks, total);
    oledSetMessage("ML-KEM-768", "Receiving public key", p, "Node 1 -> Node 2");
  }

  if (pkReceivedChunks == pkExpectedChunks && !encapStarted) {
    Serial.println("[PQC] Full 1184-byte public key received");
    startEncapsulation();
  }
}

// ==================================================
// NODE 2 SECURE VOICE TRANSMITTER
// ==================================================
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
  if (txNonceCounter == UINT64_MAX) {
    Serial.println("[CRYPTO] Nonce counter exhausted; refusing encryption");
    return false;
  }
  writeU64BE(outPacket + 11, ++txNonceCounter);

  mbedtls_gcm_context gcm;
  mbedtls_gcm_init(&gcm);
  int rc = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, sessionKey, 256);
  if (rc == 0) {
    rc = mbedtls_gcm_crypt_and_tag(
      &gcm, MBEDTLS_GCM_ENCRYPT, VOICE_CIPHER_SIZE,
      outPacket + 7, GCM_NONCE_SIZE,
      outPacket, VOICE_HEADER_LEN,
      plain40,
      outPacket + VOICE_HEADER_LEN + GCM_NONCE_SIZE,
      GCM_TAG_SIZE,
      outPacket + VOICE_HEADER_LEN + GCM_NONCE_SIZE + VOICE_CIPHER_SIZE
    );
  }
  mbedtls_gcm_free(&gcm);
  if (rc != 0) {
    Serial.printf("[CRYPTO] Node 2 voice encryption failed: %d\n", rc);
    return false;
  }
  return true;
}

bool captureMicAudio() {
  size_t received = microphone.readBytes((char *)rawSamples, sizeof(rawSamples));
  if (received != sizeof(rawSamples)) {
    Serial.println("[MIC] Node 2 INMP441 read error");
    return false;
  }
  int64_t sum = 0;
  for (int i = 0; i < PCM_SAMPLES; ++i) {
    int32_t a = rawSamples[2 * i] >> 16;
    int32_t b = rawSamples[2 * i + 1] >> 16;
    int32_t sample = (a + b) / 2;
    pcmSamples[i] = (int16_t)sample;
    sum += sample;
  }
  int32_t dc = (int32_t)(sum / PCM_SAMPLES);
  for (int i = 0; i < PCM_SAMPLES; ++i) {
    int32_t value = (int32_t)pcmSamples[i] - dc;
    if (value > 32767) value = 32767;
    if (value < -32768) value = -32768;
    pcmSamples[i] = (int16_t)value;
  }
  return true;
}

void voiceTxTask(void *parameter) {
  Serial.println("[CODEC2] Creating Node 2 voice encoder");
  CODEC2 *encoder = codec2_create(CODEC2_MODE_1600);
  if (!encoder) {
    Serial.println("[FATAL] Node 2 Codec2 encoder creation failed");
    vTaskDelete(nullptr);
    return;
  }
  codec2_set_lpc_post_filter(encoder, 1, 0, 0.8, 0.2);
  plainVoicePacket[0] = 0xAB;
  plainVoicePacket[1] = 0xCD;
  Serial.println("[CODEC2] Node 2 encoder ready; waiting for secure PTT");

  while (true) {
    if (!sessionKeyReady || !pttActive) {
      txFrameIndex = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }
    if (!captureMicAudio()) continue;
    if (!sessionKeyReady || !pttActive) {
      txFrameIndex = 0;
      continue;
    }

    uint8_t *dst = &plainVoicePacket[HEADER_SIZE + txFrameIndex * FRAME_BYTES];
    codec2_encode(encoder, dst, pcmSamples);
    txFrameIndex++;

    if (txFrameIndex == CODEC_FRAMES) {
      if (!encryptVoicePayload(plainVoicePacket + HEADER_SIZE,
                               txSequenceNumber, secureVoicePacket)) {
        txFrameIndex = 0;
        continue;
      }

      if (LoRa.beginPacket()) {
        LoRa.write(secureVoicePacket, SECURE_VOICE_SIZE);
        if (LoRa.endPacket(true)) {
          transmittedVoicePackets++;
          Serial.printf("[TX] Node 2 secure voice #%u | %u bytes\n",
                        txSequenceNumber, (unsigned)SECURE_VOICE_SIZE);
          txSequenceNumber++;
        } else {
          Serial.println("[LORA] Node 2 secure TX start failed");
        }
      } else {
        Serial.println("[LORA] Node 2 radio busy; voice packet skipped");
      }
      txFrameIndex = 0;
    }
  }
}

// ============================================================
// AES-256-GCM DECRYPT + REPLAY CHECK
// ============================================================
uint64_t readU64BE(const uint8_t *in) {
  uint64_t value = 0;
  for (int i = 0; i < 8; i++) value = (value << 8) | in[i];
  return value;
}

bool decryptVoicePacket(const uint8_t *packet, int length,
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
      &gcm,
      VOICE_CIPHER_SIZE,
      nonce,
      GCM_NONCE_SIZE,
      packet,
      VOICE_HEADER_LEN,
      tag,
      GCM_TAG_SIZE,
      encrypted,
      plain40
    );
  }
  mbedtls_gcm_free(&gcm);

  if (rc != 0) {
    authFailures++;
    Serial.println("[CRYPTO] AES-GCM AUTH FAILED - packet rejected");
    return false;
  }

  // Counter is checked only after successful authentication.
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
      Serial.println("[CRYPTO] Replayed/out-of-session voice packet rejected");
      return false;
    }
    rxLastNonceCounter = counter;
  }

  return true;
}

// ============================================================
// CODEC2 DECODER TASK - stack/buffers isolated from LoRa loop
// ============================================================
void codecTask(void *parameter) {
  Serial.println("[CODEC2] Creating decoder");
  CODEC2 *codec = codec2_create(CODEC2_MODE_1600);
  if (codec == nullptr) {
    Serial.println("[FATAL] Codec2 decoder creation failed");
    vTaskDelete(nullptr);
    return;
  }

  static int16_t pcm[PCM_SAMPLES];
  static VoiceAudioPacket packet;
  static uint8_t encoded[FRAME_BYTES];

  Serial.println("[CODEC2] Decoder ready; waiting for authenticated audio");
  Serial.printf("[STACK] Decoder initial free stack: %u bytes\n",
                (unsigned)uxTaskGetStackHighWaterMark(nullptr));

  while (true) {
    if (xQueueReceive(audioQueue, &packet, portMAX_DELAY) != pdTRUE) continue;

    for (int frame = 0; frame < CODEC_FRAMES; frame++) {
      memcpy(encoded, packet.compressed + frame * FRAME_BYTES, FRAME_BYTES);
      codec2_decode(codec, pcm, encoded);
      size_t written = speaker.write((uint8_t *)pcm, sizeof(pcm));
      if (written != sizeof(pcm)) {
        Serial.printf("[SPEAKER] Partial write: %u/640 bytes\n", (unsigned)written);
      }
    }

    lastPlaybackSequence = packet.sequence;
    lastPlaybackAt = millis();
    Serial.printf("[PLAYBACK] Packet #%u decoded | min free stack: %u bytes\n",
                  packet.sequence,
                  (unsigned)uxTaskGetStackHighWaterMark(nullptr));
  }
}

// ============================================================
// SPEAKER TEST
// ============================================================
void speakerTest() {
  Serial.println("[SPEAKER] Playing 440 Hz test tone");
  static int16_t toneBuffer[800];
  for (int i = 0; i < 800; i++) {
    toneBuffer[i] = (int16_t)(7000.0f * sinf(2.0f * PI * 440.0f * i / 8000.0f));
  }
  size_t written = speaker.write((uint8_t *)toneBuffer, sizeof(toneBuffer));
  Serial.printf("[SPEAKER] Written %u/%u bytes\n", (unsigned)written, (unsigned)sizeof(toneBuffer));
  delay(300);
  memset(toneBuffer, 0, sizeof(toneBuffer));
  speaker.write((uint8_t *)toneBuffer, sizeof(toneBuffer));
}

// ============================================================
// LORA INITIALIZATION
// ============================================================
bool initializeLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) return false;
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  return true;
}

// ============================================================
// RECEIVE HANDSHAKE / VOICE PACKETS
// ============================================================
void handleHello(const uint8_t *rx, int actual, int count) {
  if (actual != 8 || count != 8 || rx[0] != TYPE_HELLO ||
      rx[1] != PEER_ID || rx[2] != NODE_ID || rx[3] != PROTOCOL_VERSION) return;

  uint32_t nonce = ((uint32_t)rx[4] << 24) |
                   ((uint32_t)rx[5] << 16) |
                   ((uint32_t)rx[6] << 8) | rx[7];
  uint16_t sid = (uint16_t)(nonce & 0xFFFF);
  if (sid == 0) return;

  // Same HELLO retransmission is safe; answer again if an ACK was lost.
  if (peerKnown && (nonce != peerHelloNonce)) {
    Serial.println("[PQC] New handshake requested; reboot RX and TX to reset this demo session");
    return;
  }

  peerKnown = true;
  startRequestPending = false;
  peerHelloNonce = nonce;
  sessionID = sid;
  sendHelloAck(nonce);
  oledSetMessage("PQC HANDSHAKE", "Node 1 identified", "HELLO-ACK sent", "Waiting public key");
  Serial.println("[PQC] Node 1 identified; waiting for ML-KEM public key");
}

void handleIncomingPacket() {
  int packetSize = LoRa.parsePacket();
  if (packetSize <= 0) return;

  // Capture radio metadata before reading the FIFO.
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
  lastRadioActivityAt = millis();

  if (count >= 3 && rx[0] == TYPE_NEIGHBOR_BEACON &&
      rx[1] != NODE_ID && rx[2] == 0xFF) {
    rememberNeighbor(rx[1], rssi, snr);
    return;
  }

  if (count >= 3 && (rx[0] == TYPE_HELLO || rx[0] == TYPE_PUBLIC_KEY ||
                     rx[0] == TYPE_CIPHERTEXT || rx[0] == TYPE_CHUNK_ACK)) {
    rememberNeighbor(rx[1], rssi, snr);
  }

  if (!sessionKeyReady) {
    if (count >= 1 && rx[0] == TYPE_HELLO) {
      handleHello(rx, packetSize, count);
      return;
    }

    if (count >= 1 && rx[0] == TYPE_PUBLIC_KEY) {
      handlePublicKeyFragment(rx, packetSize, count);
      return;
    }

    return;
  }

  if (count == SECURE_VOICE_SIZE && packetSize == SECURE_VOICE_SIZE &&
      rx[0] == 0xAB && rx[1] == 0xCD && rx[2] == VOICE_TYPE) {
    // Voice parser expects the complete packet; the radio FIFO has already
    // been read here, so decrypt directly from this local buffer.
    static uint8_t plaintext[VOICE_CIPHER_SIZE];
    uint16_t sequence = 0;
    if (!decryptVoicePacket(rx, packetSize, plaintext, sequence)) return;

    rememberNeighbor(rx[3], rssi, snr);
    lastVoiceRSSI = rssi;
    lastVoicePacketAt = millis();
    VoiceAudioPacket audioPacket;
    memcpy(audioPacket.compressed, plaintext, VOICE_CIPHER_SIZE);
    audioPacket.sequence = sequence;
    if (xQueueSend(audioQueue, &audioPacket, 0) == pdTRUE) {
      receivedVoicePackets++;
      if ((receivedVoicePackets % 5) == 1) {
        Serial.printf("[RX] Authenticated voice #%u | RSSI %d dBm | SNR %.1f dB\n",
                      sequence, rssi, snr);
      }
    } else {
      queueDrops++;
    }
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== ABHEDYA SECURE VOICE RX - NODE 2 ===");

  oledBegin();
  oledSetMessage("ABHEDYA NODE 2", "Starting hardware", "ML-KEM responder", "Press button to link");
  pinMode(CONNECT_BUTTON, INPUT_PULLUP);
  nextBeaconAt = millis() + 1900;
  lastRadioActivityAt = millis();

  speaker.setPins(SPK_BCLK, SPK_WS, SPK_DOUT, -1);
  if (!speaker.begin(
        I2S_MODE_STD,
        8000,
        I2S_DATA_BIT_WIDTH_16BIT,
        I2S_SLOT_MODE_MONO)) {
    Serial.println("[FATAL] MAX98357A initialization failed");
    while (true) delay(1000);
  }
  Serial.println("[SPEAKER] MAX98357A ready on I2S0 (GPIO16/17/18)");
  speakerTest();

  microphone.setPins(MIC_BCLK, MIC_WS, -1, MIC_DIN);
  if (!microphone.begin(
        I2S_MODE_STD,
        MIC_RATE,
        I2S_DATA_BIT_WIDTH_32BIT,
        I2S_SLOT_MODE_MONO,
        I2S_STD_SLOT_LEFT)) {
    Serial.println("[FATAL] Node 2 INMP441 microphone initialization failed");
    while (true) delay(1000);
  }
  Serial.println("[MIC] Node 2 INMP441 ready on I2S1 (GPIO40/41/42)");

  if (!initializeLoRa()) {
    Serial.println("[FATAL] LoRa initialization failed");
    while (true) delay(1000);
  }
  Serial.println("[LORA] Ready: 868 MHz / SF7 / BW125 / CR4/5 / CRC");

  audioQueue = xQueueCreate(4, sizeof(VoiceAudioPacket));
  if (audioQueue == nullptr) {
    Serial.println("[FATAL] Audio queue creation failed");
    while (true) delay(1000);
  }

  BaseType_t result = xTaskCreatePinnedToCore(
    codecTask, "Codec2Decoder", CODEC_STACK_BYTES,
    nullptr, 2, nullptr, 1
  );
  if (result != pdPASS) {
    Serial.println("[FATAL] Codec2 playback task creation failed");
    while (true) delay(1000);
  }

  BaseType_t txResult = xTaskCreatePinnedToCore(
    voiceTxTask, "VoiceTX_Node2", AUDIO_TASK_STACK,
    nullptr, 2, nullptr, 0
  );
  if (txResult != pdPASS) {
    Serial.println("[FATAL] Node 2 voice TX task creation failed");
    while (true) delay(1000);
  }

  Serial.println("[SYSTEM] Node 2 is now bidirectional: MIC + SPEAKER ready");
  Serial.println("[SYSTEM] Press GPIO21 to request handshake; after secure, hold to talk");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  updateConnectButton();

  if (!sessionKeyReady && encapStarted && !encapDone && !oledMessageActive) {
    oledSetMessage("ML-KEM-768", "Encapsulation running", "Generating shared", "secret for AES key");
  }

  if (!sessionKeyReady && encapDone && !ciphertextSent) {
    if (encapFailed) {
      Serial.println("[PQC] Encapsulation failed; restart both boards");
      oledSetMessage("PQC FAILED", "Encapsulation failed", "Voice remains locked", "Restart both nodes");
      ciphertextSent = true;
    } else {
      Serial.println("[PQC] Sending ML-KEM ciphertext (1088 bytes)");
      oledSetMessage("ML-KEM-768", "Encapsulation done", "Sending ciphertext", "1088 bytes");
      if (sendFragmentedCiphertext()) {
        ciphertextSent = true;
        sessionKeyReady = true;
        rxNoncePrefixReady = false;
        rxLastNonceCounter = 0;
        txNonceCounter = 0;
        Serial.println("========================================");
        Serial.println("[PQC] SESSION KEY ESTABLISHED");
        Serial.println("[CRYPTO] AES-256-GCM ENABLED");
        Serial.println("[SYSTEM] SECURE VOICE RECEIVER READY");
        Serial.println("========================================");
        oledSetMessage("SECURE LINK READY", "ML-KEM-768: DONE", "AES-256-GCM: ON", "Waiting secure voice");
      } else {
        Serial.println("[PQC] Ciphertext transfer failed; restart both boards");
        oledSetMessage("PQC FAILED", "Ciphertext transfer", "failed / no ACK", "Restart both nodes");
        ciphertextSent = true;
      }
    }
  }

  // Half-duplex radio ownership: while PTT is held, voiceTxTask owns LoRa TX.
  // Main loop resumes packet reception immediately after button release.
  if (!pttActive) {
    handleIncomingPacket();
    serviceStartRequest();
    serviceNeighborBeacon();
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 5000) {
    lastStatus = millis();
    Serial.printf(
      "[STATUS] Secure=%u | Voice RX=%lu | AuthFail=%lu | Replay=%lu | QueueDrop=%lu | Heap=%u\\n",
      sessionKeyReady ? 1 : 0,
      (unsigned long)receivedVoicePackets,
      (unsigned long)authFailures,
      (unsigned long)replayDrops,
      (unsigned long)queueDrops,
      (unsigned)ESP.getFreeHeap()
    );
  }

  bool txActive = sessionKeyReady && pttActive;
  bool rxActive = sessionKeyReady && (millis() - lastPlaybackAt < 1400);
  oledRefresh(sessionKeyReady, txActive, rxActive,
              txActive ? (uint16_t)transmittedVoicePackets : (uint16_t)lastPlaybackSequence,
              lastVoiceRSSI,
              sessionKeyReady ? "PRESS PTT TO TALK" : "PRESS BUTTON TO LINK");

  delay(1);
}