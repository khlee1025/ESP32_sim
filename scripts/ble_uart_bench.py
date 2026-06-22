#!/usr/bin/env python3
"""BLE UART benchmark client for ESP32_sim slave firmware."""

from __future__ import annotations

import argparse
import asyncio
import statistics
import struct
import sys
import time

try:
    from bleak import BleakClient, BleakScanner
except ImportError as exc:  # pragma: no cover
    raise SystemExit("Install dependencies first: python -m pip install -r requirements.txt") from exc


MAGIC = 0xB17E
VERSION = 1
FLAG_ECHO_REQUEST = 0x01
FLAG_ECHO_RESPONSE = 0x02
HEADER = struct.Struct("<HBBIIHH")
CRC_OFFSET = 14
MAX_PAYLOAD = 1024

BLE_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
BLE_RX_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
BLE_TX_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def frame_crc(frame: bytes) -> int:
    data = bytearray(frame)
    data[CRC_OFFSET] = 0
    data[CRC_OFFSET + 1] = 0
    return crc16_ccitt(data)


def build_frame(seq: int, payload_len: int, flags: int) -> bytes:
    payload = bytes(((seq + i) & 0xFF) for i in range(payload_len))
    host_time_us = (time.perf_counter_ns() // 1000) & 0xFFFFFFFF
    frame = bytearray(HEADER.pack(MAGIC, VERSION, flags, seq, host_time_us, payload_len, 0) + payload)
    crc = frame_crc(frame)
    frame[CRC_OFFSET : CRC_OFFSET + 2] = struct.pack("<H", crc)
    return bytes(frame)


def pop_frames(buffer: bytearray):
    magic_bytes = struct.pack("<H", MAGIC)
    while True:
        idx = buffer.find(magic_bytes)
        if idx < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            return
        if idx:
            del buffer[:idx]
        if len(buffer) < HEADER.size:
            return

        magic, version, flags, seq, host_time_us, payload_len, crc = HEADER.unpack(buffer[: HEADER.size])
        if magic != MAGIC or version != VERSION or payload_len > MAX_PAYLOAD:
            del buffer[0]
            continue

        total = HEADER.size + payload_len
        if len(buffer) < total:
            return

        frame = bytes(buffer[:total])
        del buffer[:total]
        if frame_crc(frame) != crc:
            continue
        yield {
            "flags": flags,
            "seq": seq,
            "host_time_us": host_time_us,
            "payload_len": payload_len,
            "frame_len": total,
        }


def percentile(values: list[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = min(len(ordered) - 1, int(round((pct / 100.0) * (len(ordered) - 1))))
    return ordered[idx]


async def find_device(args: argparse.Namespace) -> str:
    if args.address:
        return args.address

    devices = await BleakScanner.discover(timeout=args.scan_timeout)
    if args.scan:
        for device in devices:
            print(f"{device.address} {device.name}")
        raise SystemExit(0)

    for device in devices:
        if device.name == args.name:
            return device.address
    raise SystemExit(f"Could not find BLE device named {args.name!r}. Try --scan or --address.")


async def write_stream(client: BleakClient, frame: bytes, chunk_size: int) -> None:
    for offset in range(0, len(frame), chunk_size):
        await client.write_gatt_char(BLE_RX_UUID, frame[offset : offset + chunk_size], response=False)


async def run_echo(args: argparse.Namespace) -> None:
    if args.packet_len > MAX_PAYLOAD:
        raise SystemExit(f"packet length max is {MAX_PAYLOAD}")

    address = await find_device(args)
    rx_buffer = bytearray()
    pending: dict[int, int] = {}
    rtts_ms: list[float] = []
    sent = 0
    received = 0
    tx_bytes = 0
    rx_bytes = 0
    last_progress = time.perf_counter()

    def on_notify(_sender, data: bytearray) -> None:
        nonlocal received, rx_bytes, last_progress
        rx_buffer.extend(data)
        for frame in pop_frames(rx_buffer):
            rx_bytes += frame["frame_len"]
            seq = frame["seq"]
            if frame["flags"] & FLAG_ECHO_RESPONSE and seq in pending:
                rtt = (time.perf_counter_ns() - pending.pop(seq)) / 1_000_000.0
                rtts_ms.append(rtt)
                received += 1
                last_progress = time.perf_counter()

    async with BleakClient(address, timeout=args.timeout) as client:
        await client.start_notify(BLE_TX_UUID, on_notify)
        start = time.perf_counter()
        last_progress = start

        while received < args.count:
            while sent < args.count and len(pending) < args.window:
                frame = build_frame(sent, args.packet_len, FLAG_ECHO_REQUEST)
                pending[sent] = time.perf_counter_ns()
                await write_stream(client, frame, args.ble_chunk)
                tx_bytes += len(frame)
                sent += 1
                if args.gap_us:
                    await asyncio.sleep(args.gap_us / 1_000_000.0)

            await asyncio.sleep(0.001)
            if time.perf_counter() - last_progress > args.timeout:
                break

        elapsed = time.perf_counter() - start
        await client.stop_notify(BLE_TX_UUID)

    lost = args.count - received
    payload_bps = (received * args.packet_len * 8.0 / elapsed) if elapsed > 0 else 0.0
    wire_bps = ((tx_bytes + rx_bytes) * 8.0 / elapsed) if elapsed > 0 else 0.0
    print(f"mode=echo address={address} payload_len={args.packet_len} count={args.count} window={args.window}")
    print(f"sent={sent} received={received} lost={lost} elapsed_s={elapsed:.3f}")
    print(f"payload_bitrate_bps={payload_bps:.1f} roundtrip_wire_bitrate_bps={wire_bps:.1f}")
    if rtts_ms:
        print(
            "rtt_ms "
            f"min={min(rtts_ms):.3f} avg={statistics.fmean(rtts_ms):.3f} "
            f"p50={percentile(rtts_ms, 50):.3f} p95={percentile(rtts_ms, 95):.3f} "
            f"max={max(rtts_ms):.3f}"
        )


async def run_sink(args: argparse.Namespace) -> None:
    if args.packet_len > MAX_PAYLOAD:
        raise SystemExit(f"packet length max is {MAX_PAYLOAD}")

    address = await find_device(args)
    tx_bytes = 0
    async with BleakClient(address, timeout=args.timeout) as client:
        start = time.perf_counter()
        for seq in range(args.count):
            frame = build_frame(seq, args.packet_len, 0)
            await write_stream(client, frame, args.ble_chunk)
            tx_bytes += len(frame)
            if args.gap_us:
                await asyncio.sleep(args.gap_us / 1_000_000.0)
        elapsed = time.perf_counter() - start

    bitrate = (tx_bytes * 8.0 / elapsed) if elapsed > 0 else 0.0
    print(f"mode=sink address={address} payload_len={args.packet_len} count={args.count}")
    print(f"tx_bytes={tx_bytes} elapsed_s={elapsed:.3f} write_bitrate_bps={bitrate:.1f}")
    print("Run 'status' in the ESP32 USB serial monitor to inspect device-side loss counters.")


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address", help="BLE MAC/address. If omitted, scan by --name.")
    parser.add_argument("--name", default="ESP32_SIM_SLAVE-BLE", help="BLE advertised name")
    parser.add_argument("--scan", action="store_true", help="List nearby BLE devices and exit")
    parser.add_argument("--scan-timeout", type=float, default=5.0)
    parser.add_argument("--packet-len", type=int, default=128, help="Payload bytes per frame")
    parser.add_argument("--count", type=int, default=1000, help="Frame count")
    parser.add_argument("--window", type=int, default=4, help="Outstanding echo frames")
    parser.add_argument("--gap-us", type=int, default=0, help="Delay between writes")
    parser.add_argument("--timeout", type=float, default=10.0, help="No-progress timeout in seconds")
    parser.add_argument("--mode", choices=("echo", "sink"), default="echo")
    parser.add_argument("--ble-chunk", type=int, default=180, help="Write chunk size; lower if writes fail")
    return parser.parse_args(argv)


async def async_main(argv: list[str]) -> int:
    args = parse_args(argv)
    if args.mode == "echo":
        await run_echo(args)
    else:
        await run_sink(args)
    return 0


def main(argv: list[str]) -> int:
    return asyncio.run(async_main(argv))


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
