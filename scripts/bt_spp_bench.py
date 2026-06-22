#!/usr/bin/env python3
"""Bluetooth Classic SPP benchmark client for ESP32_sim slave firmware."""

from __future__ import annotations

import argparse
import statistics
import struct
import sys
import time

try:
    import serial
except ImportError as exc:  # pragma: no cover
    raise SystemExit("Install dependencies first: python -m pip install -r requirements.txt") from exc


MAGIC = 0xB17E
VERSION = 1
FLAG_ECHO_REQUEST = 0x01
FLAG_ECHO_RESPONSE = 0x02
HEADER = struct.Struct("<HBBIIHH")
CRC_OFFSET = 14
MAX_PAYLOAD = 1024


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


def run_echo(args: argparse.Namespace) -> None:
    payload_len = args.packet_len
    if payload_len > MAX_PAYLOAD:
        raise SystemExit(f"packet length max is {MAX_PAYLOAD}")

    rx_buffer = bytearray()
    pending: dict[int, int] = {}
    rtts_ms: list[float] = []
    sent = 0
    received = 0
    tx_bytes = 0
    rx_bytes = 0

    with serial.Serial(args.port, args.baudrate, timeout=0, write_timeout=args.timeout) as port:
        port.reset_input_buffer()
        port.reset_output_buffer()
        start = time.perf_counter()
        last_progress = start

        while received < args.count:
            while sent < args.count and len(pending) < args.window:
                frame = build_frame(sent, payload_len, FLAG_ECHO_REQUEST)
                pending[sent] = time.perf_counter_ns()
                port.write(frame)
                tx_bytes += len(frame)
                sent += 1
                if args.gap_us:
                    time.sleep(args.gap_us / 1_000_000.0)

            data = port.read(4096)
            if data:
                rx_buffer.extend(data)
                for frame in pop_frames(rx_buffer):
                    rx_bytes += frame["frame_len"]
                    seq = frame["seq"]
                    if frame["flags"] & FLAG_ECHO_RESPONSE and seq in pending:
                        rtt = (time.perf_counter_ns() - pending.pop(seq)) / 1_000_000.0
                        rtts_ms.append(rtt)
                        received += 1
                        last_progress = time.perf_counter()
            else:
                time.sleep(0.001)

            if time.perf_counter() - last_progress > args.timeout:
                break

        elapsed = time.perf_counter() - start

    lost = args.count - received
    payload_bps = (received * payload_len * 8.0 / elapsed) if elapsed > 0 else 0.0
    wire_bps = ((tx_bytes + rx_bytes) * 8.0 / elapsed) if elapsed > 0 else 0.0
    print(f"mode=echo port={args.port} payload_len={payload_len} count={args.count} window={args.window}")
    print(f"sent={sent} received={received} lost={lost} elapsed_s={elapsed:.3f}")
    print(f"payload_bitrate_bps={payload_bps:.1f} roundtrip_wire_bitrate_bps={wire_bps:.1f}")
    if rtts_ms:
        print(
            "rtt_ms "
            f"min={min(rtts_ms):.3f} avg={statistics.fmean(rtts_ms):.3f} "
            f"p50={percentile(rtts_ms, 50):.3f} p95={percentile(rtts_ms, 95):.3f} "
            f"max={max(rtts_ms):.3f}"
        )


def run_sink(args: argparse.Namespace) -> None:
    payload_len = args.packet_len
    if payload_len > MAX_PAYLOAD:
        raise SystemExit(f"packet length max is {MAX_PAYLOAD}")

    tx_bytes = 0
    with serial.Serial(args.port, args.baudrate, timeout=0, write_timeout=args.timeout) as port:
        port.reset_input_buffer()
        port.reset_output_buffer()
        start = time.perf_counter()
        for seq in range(args.count):
            frame = build_frame(seq, payload_len, 0)
            port.write(frame)
            tx_bytes += len(frame)
            if args.gap_us:
                time.sleep(args.gap_us / 1_000_000.0)
        port.flush()
        elapsed = time.perf_counter() - start

    bitrate = (tx_bytes * 8.0 / elapsed) if elapsed > 0 else 0.0
    print(f"mode=sink port={args.port} payload_len={payload_len} count={args.count}")
    print(f"tx_bytes={tx_bytes} elapsed_s={elapsed:.3f} write_bitrate_bps={bitrate:.1f}")
    print("Run 'status' in the ESP32 USB serial monitor to inspect device-side loss counters.")


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Bluetooth SPP COM port, for example COM7")
    parser.add_argument("--baudrate", type=int, default=115200, help="Virtual COM baudrate")
    parser.add_argument("--packet-len", type=int, default=128, help="Payload bytes per frame")
    parser.add_argument("--count", type=int, default=1000, help="Frame count")
    parser.add_argument("--window", type=int, default=8, help="Outstanding echo frames")
    parser.add_argument("--gap-us", type=int, default=0, help="Delay between writes")
    parser.add_argument("--timeout", type=float, default=5.0, help="No-progress timeout in seconds")
    parser.add_argument("--mode", choices=("echo", "sink"), default="echo")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    if args.mode == "echo":
        run_echo(args)
    else:
        run_sink(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
