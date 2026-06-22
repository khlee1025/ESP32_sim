# ESP32_sim

ESP32 Arduino firmware for two-board Bluetooth Classic SPP, BLE UART, and UART2 bitrate/latency benchmarking.

The project now builds two firmware roles:

- `esp32_slave`: advertises BT Classic SPP and BLE UART, receives benchmark frames, echoes echo-request packets, and counts packet/CRC/sequence loss.
- `esp32_master`: connects to the slave, generates benchmark traffic, measures echo RTT, and reports bitrate.

PC benchmark scripts are still included, so a PC can also act as the benchmark master against the `esp32_slave` firmware.

## Hardware Target

- Board: classic ESP32 DevKit / ESP32-WROOM class module
- Framework: Arduino on PlatformIO
- PlatformIO platform: `espressif32@6.9.0`
- BT Classic slave name: `ESP32_SIM_SLAVE`
- BLE UART slave name: `ESP32_SIM_SLAVE-BLE`
- BLE profile: Nordic UART style UUIDs

Important: ESP32-C3, ESP32-S3, and ESP32-C6 do not support Bluetooth Classic SPP. Use classic ESP32 boards when testing BT Classic. BLE-only testing can be adapted later for BLE-only ESP32 variants.

## Build and Upload

Install PlatformIO if needed:

```powershell
python -m pip install platformio
```

Flash the slave board:

```powershell
cd ESP32_sim
pio run -e esp32_slave -t upload -t monitor
```

Flash the master board:

```powershell
cd ESP32_sim
pio run -e esp32_master -t upload -t monitor
```

The default environment is `esp32_slave`, so `pio run -t upload` flashes the slave firmware unless `-e esp32_master` is specified.

## Two-Board UART Wiring

Use 3.3 V UART levels only.

```text
master GPIO17 TX2 -> slave GPIO16 RX2
slave  GPIO17 TX2 -> master GPIO16 RX2
master GND        -> slave GND
```

## Slave Commands

Open the slave USB serial monitor at `115200`.

```text
help
status
reset
echo on
echo off
uart_listen <baud>
uart_sim <baud> <payload_len> <pps> <duration_ms> [fifo_bytes] [ber_ppm]
uart_loop <baud> <payload_len> <count> [gap_us]
bt_tx <count> <payload_len> [gap_us]
ble_tx <count> <payload_len> [gap_us]
```

Typical slave setup:

```text
reset
echo on
uart_listen 921600
status
```

## Master Commands

Open the master USB serial monitor at `115200`.

```text
help
status
reset
bt_connect [slave_bt_name]
bt_echo <count> <payload_len> [window] [gap_us] [timeout_ms]
bt_sink <count> <payload_len> [gap_us]
ble_connect [slave_ble_name] [scan_seconds]
ble_echo <count> <payload_len> [window] [gap_us] [timeout_ms]
ble_sink <count> <payload_len> [gap_us]
uart_begin <baud>
uart_echo <baud> <count> <payload_len> [window] [gap_us] [timeout_ms]
uart_sink <baud> <count> <payload_len> [gap_us]
uart_sim <baud> <payload_len> <pps> <duration_ms> [fifo_bytes] [ber_ppm]
uart_loop <baud> <payload_len> <count> [gap_us]
```

BT Classic SPP benchmark:

```text
bt_connect
bt_echo 1000 128 8 0 5000
bt_sink 5000 256 0
```

BLE UART benchmark:

```text
ble_connect
ble_echo 1000 128 4 0 10000
ble_sink 5000 128 0
```

Two-board UART benchmark:

```text
uart_echo 921600 2000 128 8 0 5000
uart_sink 921600 5000 256 0
```

After a `sink` test, run `status` on the slave to inspect receive-side packet loss, CRC errors, sequence loss, and parser drops.

## UART Loss Simulation

`uart_sim` is a firmware-side model that does not require wiring. It uses an 8N1 UART model, so one byte consumes 10 line bits. It estimates overflow loss from producer packet rate, frame length, baud rate, and FIFO capacity. `ber_ppm` optionally injects deterministic bit-error loss.

Examples:

```text
uart_sim 115200 64 200 10000 256
uart_sim 921600 256 500 10000 512 0
```

## PC Benchmark Scripts

Install dependencies:

```powershell
cd ESP32_sim
python -m pip install -r requirements.txt
```

Bluetooth Classic SPP echo benchmark, with PC as master:

```powershell
python scripts\bt_spp_bench.py --port COM7 --packet-len 128 --count 1000 --window 8
```

BLE UART echo benchmark, with PC as master:

```powershell
python scripts\ble_uart_bench.py --name ESP32_SIM_SLAVE-BLE --packet-len 128 --count 1000 --window 4
```

## Binary Packet Protocol

All BT/BLE/UART benchmark traffic uses this little-endian frame:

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
