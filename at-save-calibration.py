#!/usr/bin/env python3
"""
Usage: python at-calib.py -p COM3 -f <prefix>
"""

import argparse
import serial
import sys
import time

# ── Configuration ────────────────────────────────────────────────────────────

EXPECTED_DEVICE_ID = b"ID168UV\x00V100\x00\x00\x06"

READ_REGIONS = [
    (0x02F60000, 2048, 'calibration'),
    (0x02FA0000,  512, 'device-info'),
]

READ_CHUNK = 128
BAUD_RATE  = 921600
TIMEOUT    = 3.0

def send(port: serial.Serial, data: bytes) -> None:
    port.write(data)
    port.flush()


def recv_exact(port: serial.Serial, n: int) -> bytes:
    buf = b""
    deadline = time.monotonic() + TIMEOUT
    while len(buf) < n:
        if time.monotonic() > deadline:
            raise TimeoutError(
                f"Timeout waiting for {n} bytes; got {len(buf)}: {buf.hex()}"
            )
        chunk = port.read(n - len(buf))
        if chunk:
            buf += chunk
    return buf


def checksum(data: bytes) -> int:
    total = 0
    for b in data:
        total += b
    return total & 0xFF

def program(port: serial.Serial) -> None:
    print("  Starting programming mode … ", end="", flush=True)
    send(port, b"PROGRAM")
    ack = recv_exact(port, 3)
    if ack != bytes.fromhex("515806"):
        raise RuntimeError(f"Unexpected session-start response: {ack.hex()}")
    print("OK")


def read_device_id(port: serial.Serial) -> bytes:
    print("  Reading device ID … ", end="", flush=True)
    send(port, bytes([0x02]))
    buf = recv_exact(port, 16)
  
    print("OK")
    return buf[:8] + buf[9:]


def end_session(port: serial.Serial) -> None:
    print("  Ending programming mode … ", end="", flush=True)
    send(port, b"END")
    ack = recv_exact(port, 1)
    if ack != b"\x06":
        raise RuntimeError(f"Unexpected END response: {ack.hex()}")
    print("OK")


def read_block(port: serial.Serial, addr: int, length: int) -> bytes:
    cmd = bytes([
        0x52,
        (addr >> 24) & 0xFF,
        (addr >> 16) & 0xFF,
        (addr >>  8) & 0xFF,
        (addr      ) & 0xFF,
        length & 0xFF,
    ])
    send(port, cmd)

    resp = recv_exact(port, 8 + length)
    if resp[0] != 0x57:
        raise RuntimeError(f"Expected 'W' (0x57), got 0x{resp[0]:02X}")
    resp_addr = int.from_bytes(resp[1:5], "big")
    resp_len  = resp[5]
    if resp_addr != addr or resp_len != length:
        raise RuntimeError(
            f"Address/length mismatch: expected {addr:#010x}/{length}, "
            f"got {resp_addr:#010x}/{resp_len}"
        )

    data    = resp[6:6+length]

    if resp[-1] != 0x06:
        raise RuntimeError(f"Missing ACK after data block (got 0x{ack:02X})")

    cksum = checksum(resp[1:-2])
    if cksum != resp[-2]:
        raise RuntimeError(
            f"Checksum mismatch at {addr:#010x}: "
            f"got 0x{cksum:02X}, expected 0x{resp[-2]:02X}"
        )

    return data


def dump_region(port: serial.Serial, addr: int, size: int) -> bytes:
    result = bytearray()
    offset = 0
    while offset < size:
        chunk = min(READ_CHUNK, size - offset)
        data  = read_block(port, addr, chunk)
        result.extend(data)
        offset += chunk

        pct = (offset / size) * 100
        filled  = int(40 * offset / size)
        bar     = "█" * filled + "░" * (40 - filled)
        print(
            f"\r    [{bar}] {pct:5.1f}%",
            end="",
            flush=True,
        )
        addr += chunk

    print()

    return bytes(result)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Dump radio memory regions to a binary file."
    )
    parser.add_argument("-p", "--port",     required=True, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("-f", "--file",     required=True, help="Output file path")
    args = parser.parse_args()

    print(f"Opening {args.port} at {BAUD_RATE} baud …")
    try:
        port = serial.Serial(
            port=args.port,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
        )
    except serial.SerialException as e:
        print(f"ERROR: Could not open port: {e}", file=sys.stderr)
        sys.exit(1)

    try:
        program(port)

        device_id = read_device_id(port)
        if device_id != EXPECTED_DEVICE_ID:
            raise RuntimeError(
                f"Device ID mismatch: expected prefix {EXPECTED_DEVICE_ID!r}, "
                f"got {device_id!r}"
            )

        all_data = bytearray()
        for base, size, _ in READ_REGIONS:
            print(f"  Dumping region {base:#010x} ({size // 1024} KB) …")
            region = dump_region(port, base, size)
            all_data.extend(region)

        end_session(port)

    except (RuntimeError, TimeoutError, serial.SerialException) as e:
        print(f"\nERROR: {e}", file=sys.stderr)
        try:
            port.close()
        except Exception:
            pass
        sys.exit(1)

    port.close()

    for _, size, suffix in READ_REGIONS:
        name = args.file + '-' + suffix + '.bin'
        with open(name, "wb") as f:
            f.write(all_data[:size])
            all_data = all_data[size:]
            f.close()
            print(f"Wrote → {name}")


if __name__ == "__main__":
    main()

