#include <Arduino.h>
#include <BluetoothSerial.h>
#include <BLE2902.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string>
#include <string.h>

#if !defined(BENCH_ROLE_MASTER) && !defined(BENCH_ROLE_SLAVE)
#define BENCH_ROLE_SLAVE 1
#endif

#if defined(BENCH_ROLE_MASTER) && defined(BENCH_ROLE_SLAVE)
#error "Build either BENCH_ROLE_MASTER or BENCH_ROLE_SLAVE, not both."
#endif

static const char *ROLE_NAME =
#if defined(BENCH_ROLE_MASTER)
    "master";
#else
    "slave";
#endif

static const char *MASTER_BT_NAME = "ESP32_SIM_MASTER";
static const char *SLAVE_BT_NAME = "ESP32_SIM_SLAVE";
static const char *MASTER_BLE_NAME = "ESP32_SIM_MASTER-BLE";
static const char *SLAVE_BLE_NAME = "ESP32_SIM_SLAVE-BLE";
static const uint16_t BENCH_MAGIC = 0xB17E;
static const uint8_t BENCH_VERSION = 1;
static const uint8_t FLAG_ECHO_REQUEST = 0x01;
static const uint8_t FLAG_ECHO_RESPONSE = 0x02;
static const size_t MAX_PAYLOAD = 1024;
static const size_t RX_BUFFER_SIZE = 4096;
static const uint8_t MAX_ECHO_WINDOW = 64;
static const int UART2_RX_PIN = 16;
static const int UART2_TX_PIN = 17;

static const char *BLE_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *BLE_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *BLE_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

BluetoothSerial SerialBT;
static String usbLine;
static bool echoEnabled = true;
static bool uart2Active = false;
static uint32_t uart2Baud = 0;
static uint16_t bleChunkPayload = 180;

#if defined(BENCH_ROLE_SLAVE)
static BLECharacteristic *bleTx = nullptr;
static volatile bool bleConnected = false;
#endif

#if defined(BENCH_ROLE_MASTER)
static bool btMasterConnected = false;
static BLEClient *bleClient = nullptr;
static BLERemoteCharacteristic *bleRemoteRx = nullptr;
static BLERemoteCharacteristic *bleRemoteTx = nullptr;
static bool bleMasterConnected = false;
#endif

#pragma pack(push, 1)
struct BenchHeader {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;
  uint32_t seq;
  uint32_t hostTimeUs;
  uint16_t payloadLen;
  uint16_t crc;
};
#pragma pack(pop)

static_assert(sizeof(BenchHeader) == 16, "BenchHeader must stay 16 bytes");

struct EndpointStats {
  uint64_t rxPackets = 0;
  uint64_t rxBytes = 0;
  uint64_t txPackets = 0;
  uint64_t txBytes = 0;
  uint64_t crcErrors = 0;
  uint64_t seqLost = 0;
  uint64_t parseDrops = 0;
  uint32_t expectedSeq = 0;
  bool haveSeq = false;

  void reset() {
    rxPackets = 0;
    rxBytes = 0;
    txPackets = 0;
    txBytes = 0;
    crcErrors = 0;
    seqLost = 0;
    parseDrops = 0;
    expectedSeq = 0;
    haveSeq = false;
  }

  void noteSeq(uint32_t seq) {
    if (!haveSeq) {
      expectedSeq = seq + 1;
      haveSeq = true;
      return;
    }

    int32_t delta = (int32_t)(seq - expectedSeq);
    if (delta > 0) {
      seqLost += (uint32_t)delta;
    }
    expectedSeq = seq + 1;
  }
};

typedef bool (*SendFn)(const uint8_t *data, size_t len);
typedef void (*FrameFn)(const BenchHeader &header, const uint8_t *payload, size_t frameLen);
typedef void (*PumpFn)();

static bool sendBt(const uint8_t *data, size_t len);
static bool sendBle(const uint8_t *data, size_t len);
static bool sendUart2(const uint8_t *data, size_t len);
static void onMasterFrame(const BenchHeader &header, const uint8_t *payload, size_t frameLen);

static EndpointStats btStats;
static EndpointStats bleStats;
static EndpointStats uartStats;

static uint16_t crc16Update(uint16_t crc, uint8_t data) {
  crc ^= (uint16_t)data << 8;
  for (uint8_t i = 0; i < 8; i++) {
    if (crc & 0x8000) {
      crc = (uint16_t)((crc << 1) ^ 0x1021);
    } else {
      crc <<= 1;
    }
  }
  return crc;
}

static uint16_t frameCrc(const uint8_t *frame, size_t len) {
  uint16_t crc = 0xFFFF;
  const size_t crcOffset = offsetof(BenchHeader, crc);
  for (size_t i = 0; i < len; i++) {
    uint8_t b = frame[i];
    if (i == crcOffset || i == crcOffset + 1) {
      b = 0;
    }
    crc = crc16Update(crc, b);
  }
  return crc;
}

static size_t buildFrame(uint8_t *out, uint32_t seq, uint16_t payloadLen, uint8_t flags) {
  if (payloadLen > MAX_PAYLOAD) {
    payloadLen = MAX_PAYLOAD;
  }

  BenchHeader header;
  header.magic = BENCH_MAGIC;
  header.version = BENCH_VERSION;
  header.flags = flags;
  header.seq = seq;
  header.hostTimeUs = micros();
  header.payloadLen = payloadLen;
  header.crc = 0;

  memcpy(out, &header, sizeof(header));
  for (uint16_t i = 0; i < payloadLen; i++) {
    out[sizeof(BenchHeader) + i] = (uint8_t)((seq + i) & 0xFF);
  }

  uint16_t crc = frameCrc(out, sizeof(BenchHeader) + payloadLen);
  memcpy(out + offsetof(BenchHeader, crc), &crc, sizeof(crc));
  return sizeof(BenchHeader) + payloadLen;
}

struct StreamParser {
  const char *label;
  EndpointStats *stats;
  SendFn echoSend;
  bool allowEcho;
  FrameFn onFrame;
  uint8_t buf[RX_BUFFER_SIZE];
  size_t len;

  StreamParser(const char *name, EndpointStats *endpointStats, SendFn sendFn, bool echo, FrameFn frameFn)
      : label(name), stats(endpointStats), echoSend(sendFn), allowEcho(echo), onFrame(frameFn), len(0) {}

  void reset() {
    len = 0;
  }

  void push(const uint8_t *data, size_t dataLen) {
    if (dataLen > sizeof(buf) - len) {
      stats->parseDrops++;
      len = 0;
      if (dataLen > sizeof(buf)) {
        data += dataLen - sizeof(buf);
        dataLen = sizeof(buf);
      }
    }
    memcpy(buf + len, data, dataLen);
    len += dataLen;
    parse();
  }

  void drop(size_t n) {
    if (n >= len) {
      len = 0;
      return;
    }
    memmove(buf, buf + n, len - n);
    len -= n;
  }

  void parse() {
    const uint8_t magic0 = (uint8_t)(BENCH_MAGIC & 0xFF);
    const uint8_t magic1 = (uint8_t)(BENCH_MAGIC >> 8);

    while (len >= sizeof(BenchHeader)) {
      if (buf[0] != magic0 || buf[1] != magic1) {
        size_t next = 1;
        while (next + 1 < len && (buf[next] != magic0 || buf[next + 1] != magic1)) {
          next++;
        }
        stats->parseDrops++;
        drop(next);
        continue;
      }

      BenchHeader header;
      memcpy(&header, buf, sizeof(header));
      if (header.magic != BENCH_MAGIC || header.version != BENCH_VERSION || header.payloadLen > MAX_PAYLOAD) {
        stats->parseDrops++;
        drop(1);
        continue;
      }

      size_t frameLen = sizeof(BenchHeader) + header.payloadLen;
      if (len < frameLen) {
        return;
      }

      uint16_t expectedCrc = frameCrc(buf, frameLen);
      if (expectedCrc != header.crc) {
        stats->crcErrors++;
        drop(frameLen);
        continue;
      }

      stats->rxPackets++;
      stats->rxBytes += frameLen;
      stats->noteSeq(header.seq);

      if (onFrame != nullptr) {
        onFrame(header, buf + sizeof(BenchHeader), frameLen);
      }

      if (echoEnabled && allowEcho && echoSend != nullptr && (header.flags & FLAG_ECHO_REQUEST)) {
        uint8_t out[sizeof(BenchHeader) + MAX_PAYLOAD];
        memcpy(out, buf, frameLen);

        BenchHeader echoHeader;
        memcpy(&echoHeader, out, sizeof(echoHeader));
        echoHeader.flags = (uint8_t)((echoHeader.flags & ~FLAG_ECHO_REQUEST) | FLAG_ECHO_RESPONSE);
        echoHeader.crc = 0;
        memcpy(out, &echoHeader, sizeof(echoHeader));

        uint16_t crc = frameCrc(out, frameLen);
        memcpy(out + offsetof(BenchHeader, crc), &crc, sizeof(crc));

        if (echoSend(out, frameLen)) {
          stats->txPackets++;
          stats->txBytes += frameLen;
        }
      }

      drop(frameLen);
    }
  }
};

#if defined(BENCH_ROLE_MASTER)
static StreamParser btParser("BT", &btStats, nullptr, false, onMasterFrame);
static StreamParser bleParser("BLE", &bleStats, nullptr, false, onMasterFrame);
static StreamParser uartParser("UART2", &uartStats, nullptr, false, onMasterFrame);
#else
static StreamParser btParser("BT", &btStats, sendBt, true, nullptr);
static StreamParser bleParser("BLE", &bleStats, sendBle, true, nullptr);
static StreamParser uartParser("UART2", &uartStats, sendUart2, true, nullptr);
#endif

#if defined(BENCH_ROLE_MASTER)
struct PendingFrame {
  bool active = false;
  uint32_t seq = 0;
  uint32_t sentUs = 0;
};

struct MasterEchoState {
  bool active = false;
  uint32_t target = 0;
  uint32_t received = 0;
  uint32_t duplicateOrLate = 0;
  uint32_t inFlight = 0;
  uint32_t lastRxMs = 0;
  uint32_t minRttUs = 0xFFFFFFFFUL;
  uint32_t maxRttUs = 0;
  uint64_t sumRttUs = 0;
  PendingFrame pending[MAX_ECHO_WINDOW];

  void reset(uint32_t count) {
    active = true;
    target = count;
    received = 0;
    duplicateOrLate = 0;
    inFlight = 0;
    lastRxMs = millis();
    minRttUs = 0xFFFFFFFFUL;
    maxRttUs = 0;
    sumRttUs = 0;
    for (uint8_t i = 0; i < MAX_ECHO_WINDOW; i++) {
      pending[i].active = false;
      pending[i].seq = 0;
      pending[i].sentUs = 0;
    }
  }

  bool add(uint32_t seq, uint32_t sentUs) {
    for (uint8_t i = 0; i < MAX_ECHO_WINDOW; i++) {
      if (!pending[i].active) {
        pending[i].active = true;
        pending[i].seq = seq;
        pending[i].sentUs = sentUs;
        inFlight++;
        return true;
      }
    }
    return false;
  }

  void cancel(uint32_t seq) {
    for (uint8_t i = 0; i < MAX_ECHO_WINDOW; i++) {
      if (pending[i].active && pending[i].seq == seq) {
        pending[i].active = false;
        if (inFlight > 0) {
          inFlight--;
        }
        return;
      }
    }
  }

  void complete(uint32_t seq, uint32_t nowUs) {
    for (uint8_t i = 0; i < MAX_ECHO_WINDOW; i++) {
      if (pending[i].active && pending[i].seq == seq) {
        uint32_t rtt = nowUs - pending[i].sentUs;
        pending[i].active = false;
        if (inFlight > 0) {
          inFlight--;
        }
        received++;
        sumRttUs += rtt;
        if (rtt < minRttUs) {
          minRttUs = rtt;
        }
        if (rtt > maxRttUs) {
          maxRttUs = rtt;
        }
        lastRxMs = millis();
        return;
      }
    }
    duplicateOrLate++;
  }
};

static MasterEchoState echoState;
#endif

static void onMasterFrame(const BenchHeader &header, const uint8_t *payload, size_t frameLen) {
  (void)payload;
  (void)frameLen;
#if defined(BENCH_ROLE_MASTER)
  if (!echoState.active || !(header.flags & FLAG_ECHO_RESPONSE)) {
    return;
  }
  echoState.complete(header.seq, micros());
#else
  (void)header;
#endif
}

static bool sendBt(const uint8_t *data, size_t len) {
#if defined(BENCH_ROLE_MASTER)
  if (!btMasterConnected) {
    return false;
  }
  size_t written = SerialBT.write(data, len);
  if (written != len) {
    btMasterConnected = false;
    return false;
  }
  return true;
#else
  if (!SerialBT.hasClient()) {
    return false;
  }
  return SerialBT.write(data, len) == len;
#endif
}

static bool sendBle(const uint8_t *data, size_t len) {
#if defined(BENCH_ROLE_MASTER)
  if (!bleMasterConnected || bleClient == nullptr || !bleClient->isConnected() || bleRemoteRx == nullptr) {
    bleMasterConnected = false;
    return false;
  }

  size_t offset = 0;
  while (offset < len) {
    size_t chunk = len - offset;
    if (chunk > bleChunkPayload) {
      chunk = bleChunkPayload;
    }
    bleRemoteRx->writeValue((uint8_t *)(data + offset), chunk, false);
    offset += chunk;
    delay(2);
  }
  return true;
#else
  if (!bleConnected || bleTx == nullptr) {
    return false;
  }

  size_t offset = 0;
  while (offset < len) {
    size_t chunk = len - offset;
    if (chunk > bleChunkPayload) {
      chunk = bleChunkPayload;
    }
    bleTx->setValue((uint8_t *)(data + offset), chunk);
    bleTx->notify();
    offset += chunk;
    delay(2);
  }
  return true;
#endif
}

static bool sendUart2(const uint8_t *data, size_t len) {
  if (!uart2Active) {
    return false;
  }
  return Serial2.write(data, len) == len;
}

static void pumpBt() {
  uint8_t tmp[128];
  while (SerialBT.available() > 0) {
    size_t n = 0;
    while (n < sizeof(tmp) && SerialBT.available() > 0) {
      int v = SerialBT.read();
      if (v < 0) {
        break;
      }
      tmp[n++] = (uint8_t)v;
    }
    if (n > 0) {
      btParser.push(tmp, n);
    }
  }
}

static void pumpUart2() {
  if (!uart2Active) {
    return;
  }
  uint8_t tmp[128];
  while (Serial2.available() > 0) {
    size_t n = 0;
    while (n < sizeof(tmp) && Serial2.available() > 0) {
      int v = Serial2.read();
      if (v < 0) {
        break;
      }
      tmp[n++] = (uint8_t)v;
    }
    if (n > 0) {
      uartParser.push(tmp, n);
    }
  }
}

static void pumpNone() {
}

static void setupUart2(uint32_t baud) {
  Serial2.end();
  Serial2.setRxBufferSize(8192);
  Serial2.begin(baud, SERIAL_8N1, UART2_RX_PIN, UART2_TX_PIN);
  uart2Active = true;
  uart2Baud = baud;
  uartParser.reset();
  while (Serial2.available() > 0) {
    Serial2.read();
  }
}

#if defined(BENCH_ROLE_SLAVE)
class BenchServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    (void)server;
    bleConnected = true;
  }

  void onDisconnect(BLEServer *server) override {
    (void)server;
    bleConnected = false;
    BLEDevice::startAdvertising();
  }
};

class BenchRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    std::string value = characteristic->getValue();
    if (!value.empty()) {
      bleParser.push((const uint8_t *)value.data(), value.size());
    }
  }
};

static void setupBleSlave() {
  BLEDevice::init(SLAVE_BLE_NAME);
  BLEDevice::setMTU(517);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new BenchServerCallbacks());

  BLEService *service = server->createService(BLE_SERVICE_UUID);
  bleTx = service->createCharacteristic(BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());

  BLECharacteristic *rx = service->createCharacteristic(
      BLE_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new BenchRxCallbacks());

  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->setMinPreferred(0x06);
  advertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
}
#endif

#if defined(BENCH_ROLE_MASTER)
static void bleMasterNotify(BLERemoteCharacteristic *characteristic, uint8_t *data, size_t length, bool isNotify) {
  (void)characteristic;
  (void)isNotify;
  if (length > 0) {
    bleParser.push(data, length);
  }
}

static bool connectBleByName(const char *targetName, uint32_t scanSeconds) {
  bleMasterConnected = false;
  bleRemoteRx = nullptr;
  bleRemoteTx = nullptr;

  if (bleClient != nullptr && bleClient->isConnected()) {
    bleClient->disconnect();
    delay(200);
  }

  BLEScan *scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(80);

  Serial.printf("Scanning BLE for %s (%lu s)...\r\n", targetName, (unsigned long)scanSeconds);
  BLEScanResults results = scan->start(scanSeconds, false);
  BLEAddress targetAddress("00:00:00:00:00:00");
  bool found = false;

  for (int i = 0; i < results.getCount(); i++) {
    BLEAdvertisedDevice device = results.getDevice(i);
    if (device.haveName() && device.getName() == targetName) {
      targetAddress = device.getAddress();
      found = true;
      break;
    }
  }
  scan->clearResults();

  if (!found) {
    Serial.println("BLE slave not found");
    return false;
  }

  bleClient = BLEDevice::createClient();
  if (!bleClient->connect(targetAddress)) {
    Serial.println("BLE connect failed");
    return false;
  }

  BLERemoteService *service = bleClient->getService(BLEUUID(BLE_SERVICE_UUID));
  if (service == nullptr) {
    Serial.println("BLE UART service not found");
    bleClient->disconnect();
    return false;
  }

  bleRemoteRx = service->getCharacteristic(BLEUUID(BLE_RX_UUID));
  bleRemoteTx = service->getCharacteristic(BLEUUID(BLE_TX_UUID));
  if (bleRemoteRx == nullptr || bleRemoteTx == nullptr) {
    Serial.println("BLE UART characteristics not found");
    bleClient->disconnect();
    bleRemoteRx = nullptr;
    bleRemoteTx = nullptr;
    return false;
  }

  if (bleRemoteTx->canNotify()) {
    bleRemoteTx->registerForNotify(bleMasterNotify);
  } else {
    Serial.println("BLE TX characteristic cannot notify");
    bleClient->disconnect();
    bleRemoteRx = nullptr;
    bleRemoteTx = nullptr;
    return false;
  }

  bleMasterConnected = true;
  Serial.printf("BLE connected to %s\r\n", targetName);
  return true;
}

static bool connectBtByName(const char *targetName) {
  btMasterConnected = false;
  SerialBT.disconnect();
  delay(200);
  Serial.printf("Connecting BT SPP to %s...\r\n", targetName);
  btMasterConnected = SerialBT.connect(targetName);
  Serial.printf("BT SPP %s\r\n", btMasterConnected ? "connected" : "connect failed");
  return btMasterConnected;
}
#endif

static void printOneStats(const char *name, const EndpointStats &s) {
  Serial.printf(
      "%s rx_packets=%llu rx_bytes=%llu tx_packets=%llu tx_bytes=%llu crc_errors=%llu seq_lost=%llu parse_drops=%llu\r\n",
      name,
      (unsigned long long)s.rxPackets,
      (unsigned long long)s.rxBytes,
      (unsigned long long)s.txPackets,
      (unsigned long long)s.txBytes,
      (unsigned long long)s.crcErrors,
      (unsigned long long)s.seqLost,
      (unsigned long long)s.parseDrops);
}

static void printStatus() {
  Serial.printf("role=%s echo=%s uart2=%s uart2_baud=%lu ble_chunk=%u\r\n",
                ROLE_NAME,
                echoEnabled ? "on" : "off",
                uart2Active ? "on" : "off",
                (unsigned long)uart2Baud,
                (unsigned)bleChunkPayload);
#if defined(BENCH_ROLE_MASTER)
  Serial.printf("BT master connected=%s BLE master connected=%s\r\n",
                btMasterConnected ? "yes" : "no",
                (bleMasterConnected && bleClient != nullptr && bleClient->isConnected()) ? "yes" : "no");
#else
  Serial.printf("BT slave client=%s BLE slave client=%s\r\n",
                SerialBT.hasClient() ? "yes" : "no",
                bleConnected ? "yes" : "no");
#endif
  printOneStats("BT", btStats);
  printOneStats("BLE", bleStats);
  printOneStats("UART2", uartStats);
}

static void resetStats() {
  btStats.reset();
  bleStats.reset();
  uartStats.reset();
  btParser.reset();
  bleParser.reset();
  uartParser.reset();
}

static void runTx(const char *name, SendFn send, EndpointStats &stats, uint32_t count, uint16_t payloadLen, uint32_t gapUs, uint8_t flags) {
  if (payloadLen > MAX_PAYLOAD) {
    Serial.printf("payload_len max is %u\r\n", (unsigned)MAX_PAYLOAD);
    return;
  }

  uint8_t frame[sizeof(BenchHeader) + MAX_PAYLOAD];
  uint64_t bytes = 0;
  uint32_t failed = 0;
  uint32_t start = micros();

  for (uint32_t seq = 0; seq < count; seq++) {
    size_t frameLen = buildFrame(frame, seq, payloadLen, flags);
    if (send(frame, frameLen)) {
      bytes += frameLen;
      stats.txPackets++;
      stats.txBytes += frameLen;
    } else {
      failed++;
    }
    if (gapUs > 0) {
      delayMicroseconds(gapUs);
    }
    yield();
  }

  uint32_t elapsed = micros() - start;
  double seconds = elapsed / 1000000.0;
  double bitrate = seconds > 0.0 ? (double)bytes * 8.0 / seconds : 0.0;
  Serial.printf("%s tx_done count=%lu failed=%lu bytes=%llu elapsed_ms=%.2f bitrate_bps=%.1f\r\n",
                name,
                (unsigned long)count,
                (unsigned long)failed,
                (unsigned long long)bytes,
                seconds * 1000.0,
                bitrate);
}

#if defined(BENCH_ROLE_MASTER)
static void runEchoBenchmark(const char *name, SendFn send, PumpFn pump, StreamParser &parser, EndpointStats &stats,
                             uint32_t count, uint16_t payloadLen, uint8_t window, uint32_t gapUs, uint32_t timeoutMs) {
  if (payloadLen > MAX_PAYLOAD) {
    Serial.printf("payload_len max is %u\r\n", (unsigned)MAX_PAYLOAD);
    return;
  }
  if (window == 0) {
    window = 1;
  }
  if (window > MAX_ECHO_WINDOW) {
    window = MAX_ECHO_WINDOW;
  }

  stats.reset();
  parser.reset();
  echoState.reset(count);

  uint8_t frame[sizeof(BenchHeader) + MAX_PAYLOAD];
  uint32_t sent = 0;
  uint32_t failed = 0;
  uint64_t txBytes = 0;
  uint32_t startUs = micros();
  uint32_t startMs = millis();

  while (echoState.received < count) {
    while (sent < count && echoState.inFlight < window) {
      size_t frameLen = buildFrame(frame, sent, payloadLen, FLAG_ECHO_REQUEST);
      uint32_t sentUs = micros();
      if (!echoState.add(sent, sentUs)) {
        break;
      }
      if (send(frame, frameLen)) {
        stats.txPackets++;
        stats.txBytes += frameLen;
        txBytes += frameLen;
      } else {
        echoState.cancel(sent);
        failed++;
      }
      sent++;
      if (gapUs > 0) {
        delayMicroseconds(gapUs);
      }
      yield();
    }

    pump();
    if (sent >= count && echoState.inFlight == 0) {
      break;
    }
    if ((uint32_t)(millis() - echoState.lastRxMs) > timeoutMs) {
      break;
    }
    delay(1);
  }

  pump();
  uint32_t elapsedUs = micros() - startUs;
  double seconds = elapsedUs / 1000000.0;
  uint32_t lost = count > echoState.received ? count - echoState.received : 0;
  double payloadBps = seconds > 0.0 ? ((double)echoState.received * (double)payloadLen * 8.0) / seconds : 0.0;
  double txBps = seconds > 0.0 ? ((double)txBytes * 8.0) / seconds : 0.0;
  double avgRttMs = echoState.received > 0 ? ((double)echoState.sumRttUs / (double)echoState.received) / 1000.0 : 0.0;
  double minRttMs = echoState.received > 0 ? (double)echoState.minRttUs / 1000.0 : 0.0;
  double maxRttMs = echoState.received > 0 ? (double)echoState.maxRttUs / 1000.0 : 0.0;

  echoState.active = false;
  Serial.printf("%s_echo count=%lu payload_len=%u window=%u gap_us=%lu timeout_ms=%lu elapsed_ms=%.2f\r\n",
                name,
                (unsigned long)count,
                (unsigned)payloadLen,
                (unsigned)window,
                (unsigned long)gapUs,
                (unsigned long)timeoutMs,
                (double)(millis() - startMs));
  Serial.printf("%s_echo sent=%lu received=%lu lost=%lu failed_write=%lu duplicate_or_late=%lu payload_bps=%.1f tx_bps=%.1f\r\n",
                name,
                (unsigned long)sent,
                (unsigned long)echoState.received,
                (unsigned long)lost,
                (unsigned long)failed,
                (unsigned long)echoState.duplicateOrLate,
                payloadBps,
                txBps);
  Serial.printf("%s_echo rtt_ms min=%.3f avg=%.3f max=%.3f\r\n", name, minRttMs, avgRttMs, maxRttMs);
}

static void runSinkBenchmark(const char *name, SendFn send, EndpointStats &stats,
                             uint32_t count, uint16_t payloadLen, uint32_t gapUs) {
  stats.reset();
  runTx(name, send, stats, count, payloadLen, gapUs, 0);
  Serial.println("Check the slave 'status' command for rx packet loss and CRC counters.");
}
#endif

static void runUartLoop(uint32_t baud, uint16_t payloadLen, uint32_t count, uint32_t gapUs) {
  if (payloadLen > MAX_PAYLOAD) {
    Serial.printf("payload_len max is %u\r\n", (unsigned)MAX_PAYLOAD);
    return;
  }

  uartStats.reset();
  uartParser.reset();
  setupUart2(baud);
  delay(100);
  while (Serial2.available() > 0) {
    Serial2.read();
  }

  uint8_t frame[sizeof(BenchHeader) + MAX_PAYLOAD];
  uint64_t txBytes = 0;
  uint32_t start = micros();
  for (uint32_t seq = 0; seq < count; seq++) {
    size_t frameLen = buildFrame(frame, seq, payloadLen, 0);
    Serial2.write(frame, frameLen);
    txBytes += frameLen;
    pumpUart2();
    if (gapUs > 0) {
      delayMicroseconds(gapUs);
    }
    yield();
  }
  Serial2.flush();

  uint32_t waitMs = 1000;
  double wireMs = ((double)txBytes * 10.0 * 1000.0) / (double)baud;
  if (wireMs > waitMs) {
    waitMs = (uint32_t)wireMs + 500;
  }

  uint32_t deadline = millis() + waitMs;
  while ((int32_t)(millis() - deadline) < 0) {
    pumpUart2();
    if (uartStats.rxPackets >= count) {
      break;
    }
    delay(1);
  }

  uint32_t elapsed = micros() - start;
  double seconds = elapsed / 1000000.0;
  uint64_t missing = count > uartStats.rxPackets ? (uint64_t)count - uartStats.rxPackets : 0;
  double bitrate = seconds > 0.0 ? (double)uartStats.rxBytes * 8.0 / seconds : 0.0;

  Serial.printf("uart_loop baud=%lu payload_len=%u count=%lu gap_us=%lu\r\n",
                (unsigned long)baud,
                (unsigned)payloadLen,
                (unsigned long)count,
                (unsigned long)gapUs);
  Serial.printf("uart_loop rx_packets=%llu missing_or_bad=%llu crc_errors=%llu seq_lost=%llu elapsed_ms=%.2f rx_bitrate_bps=%.1f\r\n",
                (unsigned long long)uartStats.rxPackets,
                (unsigned long long)missing,
                (unsigned long long)uartStats.crcErrors,
                (unsigned long long)uartStats.seqLost,
                seconds * 1000.0,
                bitrate);
  Serial.println("Single-board loopback needs GPIO17(TX2) -> GPIO16(RX2).");
}

static uint32_t lcgNext(uint32_t &state) {
  state = state * 1664525UL + 1013904223UL;
  return state;
}

static void runUartSim(uint32_t baud, uint32_t payloadLen, double pps, uint32_t durationMs, uint32_t fifoBytes, uint32_t berPpm) {
  if (baud == 0 || pps <= 0.0 || durationMs == 0 || fifoBytes == 0) {
    Serial.println("uart_sim invalid argument");
    return;
  }

  const uint32_t frameBytes = payloadLen + sizeof(BenchHeader);
  const double bytesPerUs = ((double)baud / 10.0) / 1000000.0;
  const double intervalUs = 1000000.0 / pps;
  const double endUs = (double)durationMs * 1000.0;
  const double ber = (double)berPpm / 1000000.0;
  const double bitsPerFrame = (double)frameBytes * 10.0;
  double bitErrorProb = 0.0;
  if (ber > 0.0) {
    bitErrorProb = 1.0 - pow(1.0 - ber, bitsPerFrame);
  }

  uint64_t generated = 0;
  uint64_t delivered = 0;
  uint64_t overflowLost = 0;
  uint64_t corrupted = 0;
  double queueBytes = 0.0;
  double peakQueueBytes = 0.0;
  double lastUs = 0.0;
  uint32_t rng = 0xC0DEF00DUL;

  for (double t = 0.0; t < endUs; t += intervalUs) {
    double drained = (t - lastUs) * bytesPerUs;
    queueBytes -= drained;
    if (queueBytes < 0.0) {
      queueBytes = 0.0;
    }
    lastUs = t;

    generated++;
    if (queueBytes + frameBytes > fifoBytes) {
      overflowLost++;
      continue;
    }

    queueBytes += frameBytes;
    if (queueBytes > peakQueueBytes) {
      peakQueueBytes = queueBytes;
    }

    if (bitErrorProb > 0.0) {
      double r = (double)(lcgNext(rng) >> 8) / 16777216.0;
      if (r < bitErrorProb) {
        corrupted++;
        continue;
      }
    }
    delivered++;
  }

  double offeredBps = ((double)generated * (double)frameBytes * 10.0) / ((double)durationMs / 1000.0);
  double utilization = offeredBps / (double)baud;
  uint64_t lost = overflowLost + corrupted;
  double lossRate = generated > 0 ? (double)lost * 100.0 / (double)generated : 0.0;
  double wireTimeUs = ((double)frameBytes * 10.0 * 1000000.0) / (double)baud;

  Serial.printf("uart_sim baud=%lu payload_len=%lu frame_bytes=%lu pps=%.2f duration_ms=%lu fifo_bytes=%lu ber_ppm=%lu\r\n",
                (unsigned long)baud,
                (unsigned long)payloadLen,
                (unsigned long)frameBytes,
                pps,
                (unsigned long)durationMs,
                (unsigned long)fifoBytes,
                (unsigned long)berPpm);
  Serial.printf("uart_sim generated=%llu delivered=%llu overflow_lost=%llu corrupted=%llu loss_rate_percent=%.4f\r\n",
                (unsigned long long)generated,
                (unsigned long long)delivered,
                (unsigned long long)overflowLost,
                (unsigned long long)corrupted,
                lossRate);
  Serial.printf("uart_sim wire_time_us_per_packet=%.2f offered_bps=%.1f utilization=%.3f peak_queue_bytes=%.1f\r\n",
                wireTimeUs,
                offeredBps,
                utilization,
                peakQueueBytes);
}

static int splitArgs(char *line, char **argv, int maxArgs) {
  int argc = 0;
  char *token = strtok(line, " \t\r\n");
  while (token != nullptr && argc < maxArgs) {
    argv[argc++] = token;
    token = strtok(nullptr, " \t\r\n");
  }
  return argc;
}

static void printHelp() {
  Serial.println();
  Serial.printf("ESP32 SIM BENCH role=%s\r\n", ROLE_NAME);
  Serial.println("Common commands:");
  Serial.println("  help");
  Serial.println("  status");
  Serial.println("  reset");
  Serial.println("  uart_sim <baud> <payload_len> <pps> <duration_ms> [fifo_bytes] [ber_ppm]");
  Serial.println("  uart_loop <baud> <payload_len> <count> [gap_us]");
#if defined(BENCH_ROLE_MASTER)
  Serial.println("Master commands:");
  Serial.println("  bt_connect [slave_bt_name]");
  Serial.println("  bt_echo <count> <payload_len> [window] [gap_us] [timeout_ms]");
  Serial.println("  bt_sink <count> <payload_len> [gap_us]");
  Serial.println("  ble_connect [slave_ble_name] [scan_seconds]");
  Serial.println("  ble_echo <count> <payload_len> [window] [gap_us] [timeout_ms]");
  Serial.println("  ble_sink <count> <payload_len> [gap_us]");
  Serial.println("  uart_begin <baud>");
  Serial.println("  uart_echo <baud> <count> <payload_len> [window] [gap_us] [timeout_ms]");
  Serial.println("  uart_sink <baud> <count> <payload_len> [gap_us]");
#else
  Serial.println("Slave commands:");
  Serial.println("  echo on|off");
  Serial.println("  uart_listen <baud>");
  Serial.println("  bt_tx <count> <payload_len> [gap_us]");
  Serial.println("  ble_tx <count> <payload_len> [gap_us]");
#endif
  Serial.printf("BLE UART service: %s\r\n", BLE_SERVICE_UUID);
  Serial.printf("UART2 pins: RX GPIO%d, TX GPIO%d\r\n", UART2_RX_PIN, UART2_TX_PIN);
  Serial.println("Two-board UART: master TX2->slave RX2, slave TX2->master RX2, common GND.");
  Serial.println();
}

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  char raw[180];
  line.toCharArray(raw, sizeof(raw));
  char *argv[10];
  int argc = splitArgs(raw, argv, 10);
  if (argc == 0) {
    return;
  }

  for (char *p = argv[0]; *p; p++) {
    *p = (char)tolower(*p);
  }

  if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0) {
    printHelp();
  } else if (strcmp(argv[0], "status") == 0) {
    printStatus();
  } else if (strcmp(argv[0], "reset") == 0) {
    resetStats();
    Serial.println("stats reset");
  } else if (strcmp(argv[0], "uart_sim") == 0 && argc >= 5) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint32_t payloadLen = strtoul(argv[2], nullptr, 0);
    double pps = atof(argv[3]);
    uint32_t durationMs = strtoul(argv[4], nullptr, 0);
    uint32_t fifoBytes = argc >= 6 ? strtoul(argv[5], nullptr, 0) : 256;
    uint32_t berPpm = argc >= 7 ? strtoul(argv[6], nullptr, 0) : 0;
    runUartSim(baud, payloadLen, pps, durationMs, fifoBytes, berPpm);
  } else if (strcmp(argv[0], "uart_loop") == 0 && argc >= 4) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t count = strtoul(argv[3], nullptr, 0);
    uint32_t gapUs = argc >= 5 ? strtoul(argv[4], nullptr, 0) : 0;
    runUartLoop(baud, payloadLen, count, gapUs);
#if defined(BENCH_ROLE_MASTER)
  } else if (strcmp(argv[0], "bt_connect") == 0) {
    const char *name = argc >= 2 ? argv[1] : SLAVE_BT_NAME;
    connectBtByName(name);
  } else if (strcmp(argv[0], "bt_echo") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint8_t window = argc >= 4 ? (uint8_t)strtoul(argv[3], nullptr, 0) : 8;
    uint32_t gapUs = argc >= 5 ? strtoul(argv[4], nullptr, 0) : 0;
    uint32_t timeoutMs = argc >= 6 ? strtoul(argv[5], nullptr, 0) : 5000;
    runEchoBenchmark("bt", sendBt, pumpBt, btParser, btStats, count, payloadLen, window, gapUs, timeoutMs);
  } else if (strcmp(argv[0], "bt_sink") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runSinkBenchmark("bt", sendBt, btStats, count, payloadLen, gapUs);
  } else if (strcmp(argv[0], "ble_connect") == 0) {
    const char *name = argc >= 2 ? argv[1] : SLAVE_BLE_NAME;
    uint32_t scanSeconds = argc >= 3 ? strtoul(argv[2], nullptr, 0) : 5;
    connectBleByName(name, scanSeconds);
  } else if (strcmp(argv[0], "ble_echo") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint8_t window = argc >= 4 ? (uint8_t)strtoul(argv[3], nullptr, 0) : 4;
    uint32_t gapUs = argc >= 5 ? strtoul(argv[4], nullptr, 0) : 0;
    uint32_t timeoutMs = argc >= 6 ? strtoul(argv[5], nullptr, 0) : 10000;
    runEchoBenchmark("ble", sendBle, pumpNone, bleParser, bleStats, count, payloadLen, window, gapUs, timeoutMs);
  } else if (strcmp(argv[0], "ble_sink") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runSinkBenchmark("ble", sendBle, bleStats, count, payloadLen, gapUs);
  } else if (strcmp(argv[0], "uart_begin") == 0 && argc >= 2) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    setupUart2(baud);
    Serial.printf("UART2 master ready baud=%lu\r\n", (unsigned long)baud);
  } else if (strcmp(argv[0], "uart_echo") == 0 && argc >= 4) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint32_t count = strtoul(argv[2], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[3], nullptr, 0);
    uint8_t window = argc >= 5 ? (uint8_t)strtoul(argv[4], nullptr, 0) : 8;
    uint32_t gapUs = argc >= 6 ? strtoul(argv[5], nullptr, 0) : 0;
    uint32_t timeoutMs = argc >= 7 ? strtoul(argv[6], nullptr, 0) : 5000;
    setupUart2(baud);
    runEchoBenchmark("uart", sendUart2, pumpUart2, uartParser, uartStats, count, payloadLen, window, gapUs, timeoutMs);
  } else if (strcmp(argv[0], "uart_sink") == 0 && argc >= 4) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint32_t count = strtoul(argv[2], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[3], nullptr, 0);
    uint32_t gapUs = argc >= 5 ? strtoul(argv[4], nullptr, 0) : 0;
    setupUart2(baud);
    runSinkBenchmark("uart", sendUart2, uartStats, count, payloadLen, gapUs);
#else
  } else if (strcmp(argv[0], "echo") == 0 && argc >= 2) {
    for (char *p = argv[1]; *p; p++) {
      *p = (char)tolower(*p);
    }
    echoEnabled = strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0;
    Serial.printf("echo=%s\r\n", echoEnabled ? "on" : "off");
  } else if (strcmp(argv[0], "uart_listen") == 0 && argc >= 2) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    setupUart2(baud);
    Serial.printf("UART2 slave listening baud=%lu\r\n", (unsigned long)baud);
  } else if (strcmp(argv[0], "bt_tx") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runTx("BT", sendBt, btStats, count, payloadLen, gapUs, 0);
  } else if (strcmp(argv[0], "ble_tx") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runTx("BLE", sendBle, bleStats, count, payloadLen, gapUs, 0);
#endif
  } else {
    Serial.println("unknown command. type: help");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.printf("\r\nBooting ESP32 SIM BENCH role=%s\r\n", ROLE_NAME);
#if defined(BENCH_ROLE_MASTER)
  if (!SerialBT.begin(MASTER_BT_NAME, true)) {
    Serial.println("Bluetooth Classic SPP master start failed");
  } else {
    Serial.printf("Bluetooth Classic SPP master name: %s\r\n", MASTER_BT_NAME);
  }
  BLEDevice::init(MASTER_BLE_NAME);
  BLEDevice::setMTU(517);
  Serial.printf("BLE central name: %s\r\n", MASTER_BLE_NAME);
#else
  if (!SerialBT.begin(SLAVE_BT_NAME)) {
    Serial.println("Bluetooth Classic SPP slave start failed");
  } else {
    Serial.printf("Bluetooth Classic SPP slave name: %s\r\n", SLAVE_BT_NAME);
  }
  setupBleSlave();
  Serial.printf("BLE UART slave name: %s\r\n", SLAVE_BLE_NAME);
#endif
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (usbLine.length() > 0) {
        handleCommand(usbLine);
        usbLine = "";
      }
    } else if (usbLine.length() < 170) {
      usbLine += c;
    }
  }

  pumpBt();
  pumpUart2();
  delay(1);
}
