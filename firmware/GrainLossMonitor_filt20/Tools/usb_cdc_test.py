#!/usr/bin/env python3
"""Validate the GrainLossMonitor 40 kHz USB CDC binary stream."""

import argparse
import struct
import sys
import time

try:
    import serial
except ImportError:
    print("pyserial is required: python -m pip install pyserial", file=sys.stderr)
    raise SystemExit(2)


SYNC = b"\xA5\x5A"
HEADER_FORMAT = "<2sBBIHHI"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)
SAMPLES_PER_PACKET = 64
EXPECTED_SAMPLE_RATE = 40000
PACKET_SIZE = HEADER_SIZE + SAMPLES_PER_PACKET * 4 + 2


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Check USB CDC packets and print one summary per second."
    )
    parser.add_argument("port", help="CDC virtual COM port, for example COM7")
    args = parser.parse_args()

    stream = serial.Serial(args.port, 115200, timeout=0.1)
    receive_buffer = bytearray()
    valid_packets = 0
    crc_errors = 0
    sequence_errors = 0
    expected_sequence = None
    last_report = time.monotonic()
    interval_samples = 0
    raw_min = 32767
    raw_max = -32768
    filtered_min = 32767
    filtered_max = -32768
    last_drop_count = 0

    print(f"Reading {args.port}; USB CDC baud setting is ignored by the device.")
    try:
        while True:
            receive_buffer.extend(stream.read(stream.in_waiting or 1))

            while len(receive_buffer) >= 2:
                sync_index = receive_buffer.find(SYNC)
                if sync_index < 0:
                    del receive_buffer[:-1]
                    break
                if sync_index > 0:
                    del receive_buffer[:sync_index]
                if len(receive_buffer) < PACKET_SIZE:
                    break

                packet = bytes(receive_buffer[:PACKET_SIZE])
                received_crc = struct.unpack_from("<H", packet, PACKET_SIZE - 2)[0]
                if crc16_ccitt(packet[:-2]) != received_crc:
                    crc_errors += 1
                    del receive_buffer[0]
                    continue

                sync, packet_type, version, sequence, sample_rate, sample_count, drop_count = (
                    struct.unpack_from(HEADER_FORMAT, packet)
                )
                if (
                    sync != SYNC
                    or packet_type != 1
                    or version != 1
                    or sample_rate != EXPECTED_SAMPLE_RATE
                    or sample_count != SAMPLES_PER_PACKET
                ):
                    del receive_buffer[0]
                    continue

                values = struct.unpack_from("<128h", packet, HEADER_SIZE)
                raw_values = values[0::2]
                filtered_values = values[1::2]
                raw_min = min(raw_min, min(raw_values))
                raw_max = max(raw_max, max(raw_values))
                filtered_min = min(filtered_min, min(filtered_values))
                filtered_max = max(filtered_max, max(filtered_values))
                interval_samples += sample_count
                valid_packets += 1
                last_drop_count = drop_count

                if expected_sequence is not None and sequence != expected_sequence:
                    sequence_errors += (sequence - expected_sequence) & 0xFFFFFFFF
                expected_sequence = (sequence + 1) & 0xFFFFFFFF
                del receive_buffer[:PACKET_SIZE]

            now = time.monotonic()
            elapsed = now - last_report
            if elapsed >= 1.0:
                measured_rate = interval_samples / elapsed
                print(
                    f"packets={valid_packets} rate={measured_rate:8.1f} sample/s "
                    f"raw=[{raw_min},{raw_max}]mV p-p={raw_max - raw_min}mV "
                    f"filtered=[{filtered_min},{filtered_max}]mV "
                    f"p-p={filtered_max - filtered_min}mV "
                    f"device_drop={last_drop_count} seq_drop={sequence_errors} "
                    f"crc_error={crc_errors}"
                )
                last_report = now
                interval_samples = 0
                raw_min = 32767
                raw_max = -32768
                filtered_min = 32767
                filtered_max = -32768
    except KeyboardInterrupt:
        return 0
    finally:
        stream.close()


if __name__ == "__main__":
    raise SystemExit(main())
