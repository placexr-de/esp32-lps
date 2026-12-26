/*
 * TWR for Makerfabs ESP32-UWB (DW1000) and Bitcraze LPS
 */
#include <SPI.h>
#include <DW1000.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

// Logging controls:
// FULL_DEBUG_LOG=0: suppress detailed radio/protocol diagnostics.
// FULL_DEBUG_LOG=1: print TX/RX, timeout, and radio state diagnostics.
// PRINT_ANCHOR_POSITIONS=1: print each newly received anchor position.
// Set PRINT_ANCHOR_POSITIONS=0 as well to show only refreshed ranges.
#define FULL_DEBUG_LOG 0
#define PRINT_ANCHOR_POSITIONS 1
#define ENABLE_UDP_TELEMETRY 1

// Configure these for the Wi-Fi network and computer running the Python display.
static const char *WIFI_SSID = "";
static const char *WIFI_PASSWORD = "";
static const char *UDP_HOST = "192.168.8.100";
static constexpr uint16_t UDP_PORT = 5005;
static constexpr uint32_t UDP_SEND_INTERVAL_MS = 10;

#if FULL_DEBUG_LOG
  #define DBG_PRINT(...) Serial.print(__VA_ARGS__)
  #define DBG_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
  #define DBG_PRINT(...) do {} while (0)
  #define DBG_PRINTLN(...) do {} while (0)
#endif

// Standard Makerfabs ESP32-UWB / ESP32-UWB Pro pinout
static constexpr uint8_t SPI_SCK_PIN  = 18;
static constexpr uint8_t SPI_MISO_PIN = 19;
static constexpr uint8_t SPI_MOSI_PIN = 23;
static constexpr uint8_t DW_CS_PIN    = 4;
static constexpr uint8_t DW_RST_PIN   = 27;
static constexpr uint8_t DW_IRQ_PIN   = 34;

// Bitcraze MAC/TWR framing
static constexpr uint8_t MAC_HEADER_LENGTH = 21;
static constexpr uint8_t TWR_POLL   = 0x01;
static constexpr uint8_t TWR_ANSWER = 0x02;
static constexpr uint8_t TWR_FINAL  = 0x03;
static constexpr uint8_t TWR_REPORT = 0x04;
static constexpr uint16_t PAN_ID = 0xBCCF;
static constexpr uint16_t MAC_FRAME_LENGTH = MAC_HEADER_LENGTH + 2;
static constexpr uint16_t REPORT_FRAME_MIN_LENGTH = MAC_HEADER_LENGTH + 2 + 28;

// Bitcraze timestamp frequency and speed-of-light conversion
static constexpr double TS_FREQ_HZ = 499.2e6 * 128.0;
static constexpr double SPEED_OF_LIGHT_M_S = 299792458.0;

// Bitcraze LPS default antenna offset is represented as equivalent radio ticks.
// Bitcraze adds half the delay to TX timestamps and subtracts half from RX
// timestamps on both tag and anchor.
static const uint64_t ANTENNA_DELAY_TICKS =
    (uint64_t)((154.6 * TS_FREQ_HZ) / SPEED_OF_LIGHT_M_S);
static const uint32_t ANTENNA_DELAY_HALF_TICKS =
    (uint32_t)(ANTENNA_DELAY_TICKS / 2ULL);

// Addresses are transmitted little-endian, matching Bitcraze's MAC packet.
// Anchor addresses are 0xBCCF000000000000 through 0xBCCF000000000007.
// The tag address is 0xBCCF000000000008.
static constexpr uint8_t NUM_ANCHORS = 8;
static const uint8_t ANCHOR_ADDRS[NUM_ANCHORS][8] = {
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC},
  {0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC}
};
static const uint8_t TAG_ADDR[8] = {
  0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCF, 0xBC
};

// LPP short-packet extension attached to TWR_ANSWER when an anchor has a
// configured position: header 0xF0, type 0x01, then x/y/z as little-endian
// IEEE-754 float32 values.
static constexpr uint8_t LPP_SHORT_PACKET_HEADER = 0xF0;
static constexpr uint8_t LPP_ANCHOR_POSITION_TYPE = 0x01;
static constexpr uint16_t ANSWER_POSITION_FRAME_LENGTH = MAC_HEADER_LENGTH + 2 + 14;
static constexpr uint64_t ANCHOR_ADDRESS_BASE = 0xBCCF000000000000ULL;

struct AnchorPosition {
  uint8_t id;
  uint64_t address;
  float x;
  float y;
  float z;
  uint32_t timestamp;
  bool hasPosition;
  float rangeM;
  uint32_t rangeTimestamp;
  bool hasRange;
};

static AnchorPosition anchorPositions[NUM_ANCHORS] = {};
static WiFiUDP udp;
static IPAddress udpHostAddress;
static uint32_t lastUdpSendMs = 0;
static uint8_t activeAnchorId = 0;

static constexpr uint8_t MAC_FCF_LO = 0x41;
static constexpr uint8_t MAC_FCF_HI = 0xDC;

static constexpr uint32_t POLL_INTERVAL_MS = 100;
static constexpr uint32_t ANSWER_TIMEOUT_MS = 100;
static constexpr uint32_t REPORT_TIMEOUT_MS = 100;

static uint8_t rxBuffer[127];
static volatile bool txCompleteFlag = false;
static volatile bool rxCompleteFlag = false;
static volatile bool rxFailedFlag = false;
static volatile bool rxTimeoutFlag = false;

enum class Phase : uint8_t {
  IDLE,
  WAIT_POLL_TX,
  WAIT_ANSWER,
  WAIT_FINAL_TX,
  WAIT_REPORT
};

enum class TxPurpose : uint8_t {
  NONE,
  POLL,
  FINAL
};

static Phase phase = Phase::IDLE;
static TxPurpose pendingTxPurpose = TxPurpose::NONE;
static uint8_t twrSequence = 0;
static uint8_t macSequence = 0;
static uint32_t phaseStartedMs = 0;
static uint32_t lastCycleFinishedMs = 0;

static uint32_t tagPollTx = 0;
static uint32_t tagAnswerRx = 0;
static uint32_t tagFinalTx = 0;

void onSent() {
  txCompleteFlag = true;
}

void onReceived() {
  rxCompleteFlag = true;
}

void onReceiveFailed() {
  rxFailedFlag = true;
}

void onRadioError() {
  rxFailedFlag = true;
}

void onReceiveTimeout() {
  rxTimeoutFlag = true;
}

static void startListening() {
  DW1000.newReceive();
  DW1000.setDefaults();
  DW1000.receivePermanently(true);
  DW1000.startReceive();
}

static void printBytes(const uint8_t *data, uint16_t length) {
  for (uint16_t i = 0; i < length; ++i) {
    if (data[i] < 0x10) DBG_PRINT('0');
    DBG_PRINT(data[i], HEX);
    if (i + 1 < length) DBG_PRINT(' ');
  }
  DBG_PRINTLN();
}

static uint64_t anchorAddressValue(uint8_t anchorId) {
  return ANCHOR_ADDRESS_BASE | (uint64_t)anchorId;
}

static void printAddress64(uint64_t address) {
  Serial.print(F("0x"));
  for (int8_t shift = 60; shift >= 0; shift -= 4) {
    Serial.print((uint8_t)((address >> shift) & 0x0F), HEX);
  }
}

static int8_t findAnchorIdFromAddress(const uint8_t *addressBytes) {
  for (uint8_t id = 0; id < NUM_ANCHORS; ++id) {
    if (memcmp(addressBytes, ANCHOR_ADDRS[id], 8) == 0) {
      return (int8_t)id;
    }
  }
  return -1;
}

static float readFloatLE(const uint8_t *bytes) {
  const uint32_t bits = (uint32_t)bytes[0]
                      | ((uint32_t)bytes[1] << 8)
                      | ((uint32_t)bytes[2] << 16)
                      | ((uint32_t)bytes[3] << 24);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static void updateAnchorPositionFromAnswer(const uint8_t *frame,
                                           uint16_t length,
                                           uint8_t anchorId) {

  if (length < ANSWER_POSITION_FRAME_LENGTH) return;

  const uint16_t lppOffset = MAC_HEADER_LENGTH + 2;
  if (frame[lppOffset] != LPP_SHORT_PACKET_HEADER
      || frame[lppOffset + 1] != LPP_ANCHOR_POSITION_TYPE) {
    return;
  }

  AnchorPosition &position = anchorPositions[anchorId];
  position.id = anchorId;
  position.address = anchorAddressValue(anchorId);
  position.x = readFloatLE(&frame[lppOffset + 2]);
  position.y = readFloatLE(&frame[lppOffset + 6]);
  position.z = readFloatLE(&frame[lppOffset + 10]);
  position.timestamp = millis();
  position.hasPosition = true;

#if PRINT_ANCHOR_POSITIONS
  Serial.print(F("[POS] id="));
  Serial.print(position.id);
  Serial.print(F(" address="));
  printAddress64(position.address);
  Serial.print(F(" x="));
  Serial.print(position.x, 3);
  Serial.print(F(" y="));
  Serial.print(position.y, 3);
  Serial.print(F(" z="));
  Serial.print(position.z, 3);
  Serial.print(F(" t_ms="));
  Serial.println(position.timestamp);
#endif
}

// Decode a DW1000/Bitcraze five-byte little-endian timestamp. The range
// calculation uses the low 32 bits, as Bitcraze's implementation does.
static uint32_t timestampLow32(const uint8_t raw[5]) {
  return (uint32_t)raw[0]
       | ((uint32_t)raw[1] << 8)
       | ((uint32_t)raw[2] << 16)
       | ((uint32_t)raw[3] << 24);
}

static uint32_t readBitcrazeCorrectedRxTimestampLow32() {
  // Bitcraze's dwGetReceiveTimestamp() applies the DW1000 receive-power range-
  // bias correction. The Makerfabs DW1000Time does the same.
  DW1000Time corrected;
  DW1000.getReceiveTimestamp(corrected);
  return (uint32_t)corrected.getTimestamp();
}

static uint32_t readRawTxTimestampLow32() {
  byte raw[5];
  DW1000.getTransmitTimestamp(raw);
  return timestampLow32(raw);
}

static uint32_t correctedTxTimestamp(uint32_t raw) {
  return raw + ANTENNA_DELAY_HALF_TICKS;
}

static uint32_t correctedRxTimestamp(uint32_t raw) {
  return raw - ANTENNA_DELAY_HALF_TICKS;
}

static void transmitTwrFrame(uint8_t type, uint8_t sequence) {
  uint8_t frame[MAC_FRAME_LENGTH] = {0};

  frame[0] = MAC_FCF_LO;
  frame[1] = MAC_FCF_HI;
  frame[2] = ++macSequence; // 802.15.4 MAC sequence number
  frame[3] = (uint8_t)(PAN_ID & 0xFF);
  frame[4] = (uint8_t)(PAN_ID >> 8);
  memcpy(&frame[5], ANCHOR_ADDRS[activeAnchorId], sizeof(ANCHOR_ADDRS[activeAnchorId]));
  memcpy(&frame[13], TAG_ADDR, sizeof(TAG_ADDR));
  frame[MAC_HEADER_LENGTH] = type;
  frame[MAC_HEADER_LENGTH + 1] = sequence; // Bitcraze TWR transaction sequence

  DBG_PRINT("[TX] type=0x");
  if (type < 0x10) DBG_PRINT('0');
  DBG_PRINT(type, HEX);
  DBG_PRINT(" anchor=");
  DBG_PRINT(activeAnchorId);
  DBG_PRINT(" TWR-seq=");
  DBG_PRINT(sequence);
  DBG_PRINT(" frame=");
  printBytes(frame, sizeof(frame));

  txCompleteFlag = false;
  DW1000.receivePermanently(false);
  DW1000.newTransmit();
  DW1000.setDefaults();
  DW1000.setData(frame, sizeof(frame));
  DW1000.startTransmit();
}

static void initiatePoll() {
  ++twrSequence;
  tagPollTx = 0;
  tagAnswerRx = 0;
  tagFinalTx = 0;
  pendingTxPurpose = TxPurpose::POLL;
  phase = Phase::WAIT_POLL_TX;
  phaseStartedMs = millis();
  transmitTwrFrame(TWR_POLL, twrSequence);
}

static bool frameAddressedToTagAndFromAnchor(const uint8_t *frame,
                                              uint8_t anchorId) {
  return memcmp(&frame[5], TAG_ADDR, sizeof(TAG_ADDR)) == 0
      && memcmp(&frame[13], ANCHOR_ADDRS[anchorId], sizeof(ANCHOR_ADDRS[anchorId])) == 0;
}

static void finishCycleAndScheduleNext() {
  phase = Phase::IDLE;
  pendingTxPurpose = TxPurpose::NONE;
  lastCycleFinishedMs = millis();
  activeAnchorId = (uint8_t)((activeAnchorId + 1) % NUM_ANCHORS);
}

static void handleReport(const uint8_t *frame, uint16_t length, uint8_t anchorId) {
  if (phase != Phase::WAIT_REPORT) {
    DBG_PRINTLN("[RX] REPORT ignored: tag is not waiting for a report.");
    return;
  }
  if (length < REPORT_FRAME_MIN_LENGTH) {
    DBG_PRINT("[RX] REPORT too short: ");
    DBG_PRINT(length);
    DBG_PRINT(" bytes; expected at least ");
    DBG_PRINTLN(REPORT_FRAME_MIN_LENGTH);
    return;
  }
  if (frame[MAC_HEADER_LENGTH] != TWR_REPORT
      || frame[MAC_HEADER_LENGTH + 1] != twrSequence
      || !frameAddressedToTagAndFromAnchor(frame, anchorId)) {
    DBG_PRINTLN("[RX] REPORT ignored: address/type/sequence mismatch.");
    return;
  }

  // Anchor report starts after MAC header + TWR type/sequence:
  // pollRx[5], answerTx[5], finalRx[5], pressure[4], temperature[4],
  // ASL[4], pressure_ok[1]. Anchor timestamps already include Bitcraze's
  // antenna-delay adjustment.
  const uint16_t reportOffset = MAC_HEADER_LENGTH + 2;
  const uint32_t anchorPollRx = timestampLow32(&frame[reportOffset]);
  const uint32_t anchorAnswerTx = timestampLow32(&frame[reportOffset + 5]);
  const uint32_t anchorFinalRx = timestampLow32(&frame[reportOffset + 10]);

  // Same interval definitions and double-sided TWR equation used by Bitcraze
  const uint32_t round1 = (uint32_t)(tagAnswerRx - tagPollTx);
  const uint32_t reply1 = (uint32_t)(anchorAnswerTx - anchorPollRx);
  const uint32_t round2 = (uint32_t)(anchorFinalRx - anchorAnswerTx);
  const uint32_t reply2 = (uint32_t)(tagFinalTx - tagAnswerRx);

  const double denominator = (double)round1 + (double)reply1
                           + (double)round2 + (double)reply2;
  if (denominator <= 0.0) {
    DBG_PRINTLN("[RANGE] Invalid timestamp intervals: denominator <= 0.");
    finishCycleAndScheduleNext();
    return;
  }

  const double tofTicks =
      (((double)round1 * (double)round2)
       - ((double)reply1 * (double)reply2)) / denominator;
  const double distanceM = tofTicks * SPEED_OF_LIGHT_M_S / TS_FREQ_HZ;

  // Store the latest successful range for this anchor for UDP telemetry.
  // Polls are addressed sequentially (no TDMA).
  if (isfinite(distanceM) && distanceM >= 0.0 && distanceM <= 200.0) {
    anchorPositions[anchorId].rangeM = (float)distanceM;
    anchorPositions[anchorId].rangeTimestamp = millis();
    anchorPositions[anchorId].hasRange = true;
    Serial.print(F("Range["));
    Serial.print(anchorId);
    Serial.print(F("]: "));
    Serial.print(distanceM, 4);
    Serial.println(F(" m"));
  }

  finishCycleAndScheduleNext();
}

static void handleReceivedFrame() {
  const uint16_t length = DW1000.getDataLength();
  if (length == 0 || length > sizeof(rxBuffer)) {
    DBG_PRINT("[RX] Invalid frame length: ");
    DBG_PRINTLN(length);
    return;
  }

  // Read the corrected RX timestamp before processing the received frame.
  // This matches Bitcraze's dwGetReceiveTimestamp().
  const uint32_t correctedRxTimestampLow = readBitcrazeCorrectedRxTimestampLow32();
  DW1000.getData(rxBuffer, length);

  if (length < MAC_HEADER_LENGTH + 2) {
    DBG_PRINT("[RX] Frame too short: ");
    DBG_PRINTLN(length);
    return;
  }

  const uint8_t type = rxBuffer[MAC_HEADER_LENGTH];
  const uint8_t sequence = rxBuffer[MAC_HEADER_LENGTH + 1];
  const bool addressedToTag = memcmp(&rxBuffer[5], TAG_ADDR, sizeof(TAG_ADDR)) == 0;
  const int8_t sourceAnchorId = findAnchorIdFromAddress(&rxBuffer[13]);

  if (!addressedToTag || sourceAnchorId < 0
      || (uint8_t)sourceAnchorId != activeAnchorId) {
    return;
  }

  if (type == TWR_ANSWER) {
    if (phase != Phase::WAIT_ANSWER || sequence != twrSequence) {
      DBG_PRINTLN("[RX] ANSWER ignored: phase or TWR sequence mismatch.");
      return;
    }

    updateAnchorPositionFromAnswer(rxBuffer, length, (uint8_t)sourceAnchorId);

    tagAnswerRx = correctedRxTimestamp(correctedRxTimestampLow);
    DBG_PRINT("[RX] Matching TWR_ANSWER from anchor ");
    DBG_PRINT((uint8_t)sourceAnchorId);
    DBG_PRINT("; seq=");
    DBG_PRINTLN(sequence);

    pendingTxPurpose = TxPurpose::FINAL;
    phase = Phase::WAIT_FINAL_TX;
    phaseStartedMs = millis();
    transmitTwrFrame(TWR_FINAL, twrSequence);
    return;
  }

  if (type == TWR_REPORT) {
    handleReport(rxBuffer, length, (uint8_t)sourceAnchorId);
  }
}

static void serviceTransmitComplete() {
  if (!txCompleteFlag) return;
  txCompleteFlag = false;

  const uint32_t rawTxTimestamp = readRawTxTimestampLow32();
  if (pendingTxPurpose == TxPurpose::POLL && phase == Phase::WAIT_POLL_TX) {
    tagPollTx = correctedTxTimestamp(rawTxTimestamp);
    phase = Phase::WAIT_ANSWER;
    phaseStartedMs = millis();
    startListening();
    DBG_PRINT("[RADIO] POLL TX timestamp captured; waiting for ANSWER, seq=");
    DBG_PRINTLN(twrSequence);
  } else if (pendingTxPurpose == TxPurpose::FINAL && phase == Phase::WAIT_FINAL_TX) {
    tagFinalTx = correctedTxTimestamp(rawTxTimestamp);
    phase = Phase::WAIT_REPORT;
    phaseStartedMs = millis();
    startListening();
    DBG_PRINT("[RADIO] FINAL TX timestamp captured; waiting for REPORT, seq=");
    DBG_PRINTLN(twrSequence);
  } else {
    startListening();
  }
}

static void connectWiFi() {
#if ENABLE_UDP_TELEMETRY
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && (uint32_t)(millis() - started) < 20000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("[NET] Wi-Fi connected; ESP32 IP="));
    Serial.println(WiFi.localIP());
    if (udpHostAddress.fromString(UDP_HOST)) {
      udp.begin(UDP_PORT);
      Serial.print(F("[NET] UDP telemetry target="));
      Serial.print(udpHostAddress);
      Serial.print(':');
      Serial.println(UDP_PORT);
    } else {
      Serial.println(F("[NET] Invalid UDP_HOST IPv4 address; UDP disabled."));
    }
  } else {
    Serial.println(F("[NET] Wi-Fi connection timed out; ranging continues without UDP."));
  }
#endif
}

static void sendUdpSnapshot() {
#if ENABLE_UDP_TELEMETRY
  if (WiFi.status() != WL_CONNECTED || udpHostAddress == IPAddress()) return;

  char json[1800];
  size_t used = (size_t)snprintf(json, sizeof(json), "{\"anchors\":[");
  for (uint8_t id = 0; id < NUM_ANCHORS; ++id) {
    const AnchorPosition &a = anchorPositions[id];
    const int written = snprintf(json + used, sizeof(json) - used,
      "%s{\"id\":%u,\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"has_position\":%s,\"position_timestamp_ms\":%lu,\"range_m\":%.3f,\"has_range\":%s,\"range_timestamp_ms\":%lu}",
      id ? "," : "", (unsigned) a.id,
      (double)a.x, (double)a.y, (double)a.z,
      a.hasPosition ? "true" : "false", (unsigned long)a.timestamp,
      (double)a.rangeM, a.hasRange ? "true" : "false",
      (unsigned long)a.rangeTimestamp);
    if (written < 0 || (size_t)written >= sizeof(json) - used) return;
    used += (size_t)written;
  }
  const int tail = snprintf(json + used, sizeof(json) - used, "],\"uptime_ms\":%lu}", (unsigned long)millis());
  if (tail < 0 || (size_t)tail >= sizeof(json) - used) return;
  used += (size_t)tail;

  if (udp.beginPacket(udpHostAddress, UDP_PORT)) {
    udp.write((const uint8_t *)json, used);
    udp.endPacket();
  }
#endif
}

void setup() {
  Serial.begin(115200);
  delay(1200);
  DBG_PRINTLN("\nMakerfabs ESP32-UWB / Bitcraze LPS TWR tag");
  DBG_PRINTLN("Sequential multi-anchor mode (anchors 0-7); no TDMA");
  DBG_PRINTLN("Protocol path: POLL -> ANSWER -> FINAL -> REPORT");

  connectWiFi();

  for (uint8_t id = 0; id < NUM_ANCHORS; ++id) {
    anchorPositions[id].id = id;
    anchorPositions[id].address = anchorAddressValue(id);
  }

  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  DW1000.begin(DW_IRQ_PIN, DW_RST_PIN);
  DW1000.select(DW_CS_PIN);

  DW1000.newConfiguration();
  DW1000.setDefaults();
  DW1000.setNetworkId(PAN_ID);
  DW1000.setDeviceAddress(0x0008); // Explicit packet uses the 64-bit tag address
  DW1000.enableMode(DW1000.MODE_SHORTDATA_FAST_ACCURACY);
  DW1000.setChannel(DW1000.CHANNEL_2);
  DW1000.setPreambleCode(DW1000.PREAMBLE_CODE_64MHZ_9);
  DW1000.useSmartPower(true);
  // Bitcraze sets the DW1000 hardware antenna-delay registers to zero and
  // applies its LPS antenna-delay correction in software to the timestamps
  DW1000.setAntennaDelay(0);
  DW1000.commitConfiguration();

  char modeText[128];
  DW1000.getPrintableDeviceIdentifier(modeText);
  DBG_PRINT("DW1000 device: ");
  DBG_PRINTLN(modeText);
  DW1000.getPrintableDeviceMode(modeText);
  DBG_PRINT("Radio mode: ");
  DBG_PRINTLN(modeText);
  DBG_PRINTLN("Radio parameters retained from the successful POLL/ANSWER probe.");
  DBG_PRINTLN("Polling anchors sequentially by address; no TDMA sync or slots.");
  DBG_PRINTLN("Hardware antenna delay=0; applying Bitcraze-style timestamp corrections in software.");

  DW1000.attachSentHandler(onSent);
  DW1000.attachReceivedHandler(onReceived);
  DW1000.attachReceiveFailedHandler(onReceiveFailed);
  DW1000.attachErrorHandler(onRadioError);
  DW1000.attachReceiveTimeoutHandler(onReceiveTimeout);

  startListening();
  lastCycleFinishedMs = millis() - POLL_INTERVAL_MS;
}

void loop() {
  serviceTransmitComplete();

  if (rxCompleteFlag) {
    rxCompleteFlag = false;
    handleReceivedFrame();
  }

  if (rxFailedFlag || rxTimeoutFlag) {
    const bool hadFailure = rxFailedFlag;
    const bool hadTimeout = rxTimeoutFlag;
    rxFailedFlag = false;
    rxTimeoutFlag = false;
    if (hadFailure) DBG_PRINTLN("[RADIO] Receive failure/error; receiver re-armed.");
    if (hadTimeout) DBG_PRINTLN("[RADIO] Receive timeout; receiver re-armed.");
    if (phase == Phase::WAIT_ANSWER || phase == Phase::WAIT_REPORT || phase == Phase::IDLE) {
      startListening();
    }
  }

  const uint32_t now = millis();
  if (phase == Phase::WAIT_ANSWER
      && (uint32_t)(now - phaseStartedMs) >= ANSWER_TIMEOUT_MS) {
    DBG_PRINT("[TIMEOUT] No matching ANSWER for seq=");
    DBG_PRINTLN(twrSequence);
    finishCycleAndScheduleNext();
    startListening();
  } else if (phase == Phase::WAIT_REPORT
             && (uint32_t)(now - phaseStartedMs) >= REPORT_TIMEOUT_MS) {
    DBG_PRINT("[TIMEOUT] No matching REPORT for seq=");
    DBG_PRINTLN(twrSequence);
    finishCycleAndScheduleNext();
    startListening();
  }

  if (phase == Phase::IDLE
      && (uint32_t)(now - lastCycleFinishedMs) >= POLL_INTERVAL_MS) {
    initiatePoll();
  }

  if ((uint32_t)(now - lastUdpSendMs) >= UDP_SEND_INTERVAL_MS) {
    sendUdpSnapshot();
    lastUdpSendMs = now;
  }
}
