# ESP32_sim

ESP32 Arduino firmware for Bluetooth Classic SPP, BLE UART throughput/latency benchmarking, and UART baud-rate/packet-length loss simulation.

## Target

- Board: ESP32 DevKit / ESP32-WROOM class module
- Framework: Arduino on PlatformIO
- Bluetooth Classic SPP device name: `ESP32_SIM_BENCH`
- BLE UART device name: `ESP32_SIM_BENCH-BLE`
- BLE profile: Nordic UART style UUIDs

Important: ESP32-C3, ESP32-S3, and ESP32-C6 do not support Bluetooth Classic SPP. Use a classic ESP32 board when testing BT Classic. BLE UART still applies to BLE-capable ESP32 variants, but this firmware is configured for `esp32dev`.

## Build and Upload

```powershell
cd C:\Users\qhc\OneDrive\문서\할일\ESP32_sim
pio run -t upload -t monitor
```

If PlatformIO is not installed:

```powershell
python -m pip install platformio
```

## Serial Monitor Commands

Open the USB serial monitor at `115200` baud.

```text
help
status
reset
echo on
echo off
bt_tx <count> <payload_len> [gap_us]
ble_tx <count> <payload_len> [gap_us]
uart_sim <baud> <payload_len> <pps> <duration_ms> [fifo_bytes] [ber_ppm]
uart_loop <baud> <payload_len> <count> [gap_us]
```

Examples:

```text
status
uart_sim 115200 64 200 10000 256
uart_sim 921600 256 500 10000 512 0
uart_loop 921600 128 5000 0
```

`uart_sim` uses an 8N1 UART model, so one byte consumes 10 line bits. It estimates overflow loss from producer packet rate, frame length, baud rate, and FIFO capacity. `ber_ppm` optionally injects deterministic bit-error loss.

`uart_loop` is a real UART2 loopback test. Connect:

```text
GPIO17 TX2 -> GPIO16 RX2
GND common
```

Do not connect 5 V UART signals to ESP32 pins.

## PC Benchmark Scripts

Install dependencies:

```powershell
cd C:\Users\qhc\OneDrive\문서\할일\ESP32_sim
python -m pip install -r requirements.txt
```

Bluetooth Classic SPP echo benchmark:

```powershell
python scripts\bt_spp_bench.py --port COM7 --packet-len 128 --count 1000 --window 8
```

Bluetooth Classic SPP one-way write benchmark:

```powershell
python scripts\bt_spp_bench.py --port COM7 --packet-len 256 --count 5000 --mode sink
```

BLE scan:

```powershell
python scripts\ble_uart_bench.py --scan
```

BLE UART echo benchmark:

```powershell
python scripts\ble_uart_bench.py --name ESP32_SIM_BENCH-BLE --packet-len 128 --count 1000 --window 4
```

BLE UART one-way write benchmark:

```powershell
python scripts\ble_uart_bench.py --name ESP32_SIM_BENCH-BLE --packet-len 128 --count 5000 --mode sink
```

After a `sink` test, run `status` in the USB serial monitor to inspect ESP32-side packet counters, CRC errors, sequence loss, and parser drops.

## Binary Packet Protocol

All BT/BLE benchmark traffic uses this little-endian frame:

| Field | Size |
| --- | ---: |
| magic `0xB17E` | 2 |
| version `1` | 1 |
| flags | 1 |
| seq | 4 |
| host_time_us | 4 |
| payload_len | 2 |
| crc16_ccitt | 2 |
| payload | `payload_len` |

Flags:

- `0x01`: echo request
- `0x02`: echo response

CRC is CRC-16/CCITT with initial value `0xFFFF`; the CRC field itself is treated as zero while computing.

## What To Measure

- BT Classic SPP latency: run `bt_spp_bench.py` in echo mode and compare RTT percentiles.
- BT Classic SPP bitrate: use echo mode for round-trip bitrate, or sink mode plus ESP32 `status` for one-way receive counters.
- BLE UART latency: run `ble_uart_bench.py` in echo mode and vary `--packet-len`, `--window`, and `--ble-chunk`.
- BLE UART bitrate: use sink mode and ESP32 `status`.
- UART loss threshold: sweep `uart_sim` over baud, payload length, packet rate, FIFO size, and optional BER.
- Real UART robustness: use `uart_loop` with the GPIO17-to-GPIO16 jumper and sweep baud/payload/gap.
