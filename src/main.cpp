#include <Arduino.h>
#include <BluetoothSerial.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <ctype.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string>
#include <string.h>

static const char *DEVICE_NAME = "ESP32_SIM_BENCH";
static const uint16_t BENCH_MAGIC = 0xB17E;
static const uint8_t BENCH_VERSION = 1;
static const uint8_t FLAG_ECHO_REQUEST = 0x01;
static const uint8_t FLAG_ECHO_RESPONSE = 0x02;
static const size_t MAX_PAYLOAD = 1024;
static const size_t RX_BUFFER_SIZE = 4096;
static const int UART2_RX_PIN = 16;
static const int UART2_TX_PIN = 17;

static const char *BLE_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *BLE_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char *BLE_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

BluetoothSerial SerialBT;
BLECharacteristic *bleTx = nullptr;
volatile bool bleConnected = false;
volatile uint16_t bleNotifyPayload = 180;
static bool echoEnabled = true;
static String usbLine;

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

static bool sendBt(const uint8_t *data, size_t len);
static bool sendBle(const uint8_t *data, size_t len);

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
  SendFn send;
  bool allowEcho;
  uint8_t buf[RX_BUFFER_SIZE];
  size_t len;

  StreamParser(const char *name, EndpointStats *endpointStats, SendFn sendFn, bool echo)
      : label(name), stats(endpointStats), send(sendFn), allowEcho(echo), len(0) {}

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

      if (echoEnabled && allowEcho && send != nullptr && (header.flags & FLAG_ECHO_REQUEST)) {
        uint8_t out[sizeof(BenchHeader) + MAX_PAYLOAD];
        memcpy(out, buf, frameLen);

        BenchHeader echoHeader;
        memcpy(&echoHeader, out, sizeof(echoHeader));
        echoHeader.flags = (uint8_t)((echoHeader.flags & ~FLAG_ECHO_REQUEST) | FLAG_ECHO_RESPONSE);
        echoHeader.crc = 0;
        memcpy(out, &echoHeader, sizeof(echoHeader));

        uint16_t crc = frameCrc(out, frameLen);
        memcpy(out + offsetof(BenchHeader, crc), &crc, sizeof(crc));

        if (send(out, frameLen)) {
          stats->txPackets++;
          stats->txBytes += frameLen;
        }
      }

      drop(frameLen);
    }
  }
};

static StreamParser btParser("BT", &btStats, sendBt, true);
static StreamParser bleParser("BLE", &bleStats, sendBle, true);
static StreamParser uartParser("UART2", &uartStats, nullptr, false);

static bool sendBt(const uint8_t *data, size_t len) {
  if (!SerialBT.hasClient()) {
    return false;
  }
  return SerialBT.write(data, len) == len;
}

static bool sendBle(const uint8_t *data, size_t len) {
  if (!bleConnected || bleTx == nullptr) {
    return false;
  }

  size_t offset = 0;
  while (offset < len) {
    size_t chunk = len - offset;
    uint16_t notifyMax = bleNotifyPayload;
    if (notifyMax < 20) {
      notifyMax = 20;
    }
    if (chunk > notifyMax) {
      chunk = notifyMax;
    }
    bleTx->setValue((uint8_t *)(data + offset), chunk);
    bleTx->notify();
    offset += chunk;
    delay(2);
  }
  return true;
}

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

static void printHelp() {
  Serial.println();
  Serial.println("ESP32 SIM BENCH");
  Serial.println("Commands:");
  Serial.println("  help");
  Serial.println("  status");
  Serial.println("  reset");
  Serial.println("  echo on|off");
  Serial.println("  bt_tx <count> <payload_len> [gap_us]");
  Serial.println("  ble_tx <count> <payload_len> [gap_us]");
  Serial.println("  uart_sim <baud> <payload_len> <pps> <duration_ms> [fifo_bytes] [ber_ppm]");
  Serial.println("  uart_loop <baud> <payload_len> <count> [gap_us]");
  Serial.println();
  Serial.printf("BLE UART service: %s\r\n", BLE_SERVICE_UUID);
  Serial.printf("UART2 loopback pins: TX GPIO%d -> RX GPIO%d\r\n", UART2_TX_PIN, UART2_RX_PIN);
  Serial.println("Binary frame: magic/version/flags/seq/host_time_us/payload_len/crc + payload");
  Serial.println();
}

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
  Serial.printf("BT connected=%s BLE connected=%s echo=%s ble_notify_payload=%u\r\n",
                SerialBT.hasClient() ? "yes" : "no",
                bleConnected ? "yes" : "no",
                echoEnabled ? "on" : "off",
                bleNotifyPayload);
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

static void runTx(const char *name, SendFn send, EndpointStats &stats, uint32_t count, uint16_t payloadLen, uint32_t gapUs) {
  if (payloadLen > MAX_PAYLOAD) {
    Serial.printf("payload_len max is %u\r\n", (unsigned)MAX_PAYLOAD);
    return;
  }

  uint8_t frame[sizeof(BenchHeader) + MAX_PAYLOAD];
  uint64_t bytes = 0;
  uint32_t failed = 0;
  uint32_t start = micros();

  for (uint32_t seq = 0; seq < count; seq++) {
    size_t frameLen = buildFrame(frame, seq, payloadLen, 0);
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

static void drainUart2() {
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

static void runUartLoop(uint32_t baud, uint16_t payloadLen, uint32_t count, uint32_t gapUs) {
  if (payloadLen > MAX_PAYLOAD) {
    Serial.printf("payload_len max is %u\r\n", (unsigned)MAX_PAYLOAD);
    return;
  }

  uartStats.reset();
  uartParser.reset();
  Serial2.end();
  Serial2.setRxBufferSize(8192);
  Serial2.begin(baud, SERIAL_8N1, UART2_RX_PIN, UART2_TX_PIN);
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
    drainUart2();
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
    drainUart2();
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
  Serial.println("Need physical jumper: GPIO17(TX2) -> GPIO16(RX2).");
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

static void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }

  char raw[160];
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
  } else if (strcmp(argv[0], "echo") == 0 && argc >= 2) {
    for (char *p = argv[1]; *p; p++) {
      *p = (char)tolower(*p);
    }
    echoEnabled = strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0;
    Serial.printf("echo=%s\r\n", echoEnabled ? "on" : "off");
  } else if (strcmp(argv[0], "bt_tx") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runTx("BT", sendBt, btStats, count, payloadLen, gapUs);
  } else if (strcmp(argv[0], "ble_tx") == 0 && argc >= 3) {
    uint32_t count = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t gapUs = argc >= 4 ? strtoul(argv[3], nullptr, 0) : 0;
    runTx("BLE", sendBle, bleStats, count, payloadLen, gapUs);
  } else if (strcmp(argv[0], "uart_loop") == 0 && argc >= 4) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint16_t payloadLen = (uint16_t)strtoul(argv[2], nullptr, 0);
    uint32_t count = strtoul(argv[3], nullptr, 0);
    uint32_t gapUs = argc >= 5 ? strtoul(argv[4], nullptr, 0) : 0;
    runUartLoop(baud, payloadLen, count, gapUs);
  } else if (strcmp(argv[0], "uart_sim") == 0 && argc >= 5) {
    uint32_t baud = strtoul(argv[1], nullptr, 0);
    uint32_t payloadLen = strtoul(argv[2], nullptr, 0);
    double pps = atof(argv[3]);
    uint32_t durationMs = strtoul(argv[4], nullptr, 0);
    uint32_t fifoBytes = argc >= 6 ? strtoul(argv[5], nullptr, 0) : 256;
    uint32_t berPpm = argc >= 7 ? strtoul(argv[6], nullptr, 0) : 0;
    runUartSim(baud, payloadLen, pps, durationMs, fifoBytes, berPpm);
  } else {
    Serial.println("unknown command. type: help");
  }
}

static void setupBle() {
  BLEDevice::init("ESP32_SIM_BENCH-BLE");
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

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.printf("\r\nBooting %s\r\n", DEVICE_NAME);
  if (!SerialBT.begin(DEVICE_NAME)) {
    Serial.println("Bluetooth Classic SPP start failed");
  } else {
    Serial.printf("Bluetooth Classic SPP name: %s\r\n", DEVICE_NAME);
  }

  setupBle();
  Serial.println("BLE UART name: ESP32_SIM_BENCH-BLE");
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
    } else if (usbLine.length() < 150) {
      usbLine += c;
    }
  }

  if (SerialBT.hasClient()) {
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

  delay(1);
}
