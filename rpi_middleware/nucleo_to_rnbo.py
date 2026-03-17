#!/usr/bin/env python3
"""
STM32 Nucleo → RNBO middleware for Raspberry Pi 5.

Reads binary packets from STM32 NUCLEO-H755ZI-Q over UART (USB VCP),
parses 10 slider + 10 rotary + 10 button values, and forwards them
as OSC messages to a locally running RNBO patch.

Binary packet format (45 bytes):
  [0xAA 0x55] [10×uint16 LE sliders] [10×uint16 LE rotaries] [uint16 LE buttons] [XOR checksum]

Usage:
  pip install pyserial python-osc
  python nucleo_to_rnbo.py [--port /dev/ttyACM0] [--baud 115200] [--osc-ip 127.0.0.1] [--osc-port 1234]
"""

import argparse
import struct
import sys
import time
import serial
from pythonosc import udp_client

# Protocol constants
HEADER = bytes([0xAA, 0x55])
PACKET_SIZE = 45
DATA_SIZE = 42  # 20 + 20 + 2 bytes of payload
NUM_SLIDERS = 10
NUM_ROTARIES = 10
NUM_BUTTONS = 10
ADC_MAX = 65535.0  # 16-bit ADC max value


def parse_packet(packet: bytes):
    """Parse a binary packet. Returns (sliders, rotaries, buttons) or None on error."""
    if len(packet) != PACKET_SIZE:
        return None

    if packet[0] != 0xAA or packet[1] != 0x55:
        return None

    # Verify checksum (XOR of bytes 2..43)
    checksum = 0
    for b in packet[2:44]:
        checksum ^= b
    if checksum != packet[44]:
        return None

    # Parse slider values (10 × uint16_t LE)
    sliders = struct.unpack_from('<10H', packet, 2)

    # Parse rotary values (10 × uint16_t LE)
    rotaries = struct.unpack_from('<10H', packet, 22)

    # Parse button bits (uint16_t LE)
    btn_packed = struct.unpack_from('<H', packet, 42)[0]
    buttons = tuple((btn_packed >> i) & 1 for i in range(NUM_BUTTONS))

    return sliders, rotaries, buttons


def find_header(ser: serial.Serial) -> bool:
    """Scan serial stream until we find the 0xAA 0x55 header."""
    prev = b'\x00'
    timeout_start = time.time()
    while time.time() - timeout_start < 2.0:
        b = ser.read(1)
        if not b:
            continue
        if prev == b'\xAA' and b == b'\x55':
            return True
        prev = b
    return False


def main():
    parser = argparse.ArgumentParser(description='STM32 Nucleo → RNBO OSC bridge')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port (default: /dev/ttyACM0)')
    parser.add_argument('--baud', type=int, default=115200, help='Baud rate (default: 115200)')
    parser.add_argument('--osc-ip', default='127.0.0.1', help='OSC destination IP (default: 127.0.0.1)')
    parser.add_argument('--osc-port', type=int, default=1234, help='OSC destination port (default: 1234)')
    parser.add_argument('--raw', action='store_true', help='Send raw 0-65535 values instead of 0.0-1.0')
    parser.add_argument('--verbose', action='store_true', help='Print parsed values to console')
    args = parser.parse_args()

    # Connect to OSC
    osc = udp_client.SimpleUDPClient(args.osc_ip, args.osc_port)
    print(f"OSC → {args.osc_ip}:{args.osc_port}")

    # Previous values for change detection
    prev_sliders = [None] * NUM_SLIDERS
    prev_rotaries = [None] * NUM_ROTARIES
    prev_buttons = [None] * NUM_BUTTONS

    # Stats
    packets_ok = 0
    packets_bad = 0
    last_stats = time.time()

    while True:
        try:
            print(f"Opening {args.port} @ {args.baud} baud...")
            ser = serial.Serial(args.port, args.baud, timeout=1)
            print("Connected. Waiting for data...")

            while True:
                # Sync to header
                if not find_header(ser):
                    continue

                # Read remaining bytes (we already consumed 2 header bytes)
                remaining = ser.read(PACKET_SIZE - 2)
                if len(remaining) != PACKET_SIZE - 2:
                    packets_bad += 1
                    continue

                packet = HEADER + remaining
                result = parse_packet(packet)

                if result is None:
                    packets_bad += 1
                    continue

                sliders, rotaries, buttons = result
                packets_ok += 1

                # Send OSC messages (only on change)
                for i in range(NUM_SLIDERS):
                    if sliders[i] != prev_sliders[i]:
                        val = sliders[i] if args.raw else sliders[i] / ADC_MAX
                        osc.send_message(f'/slider/{i}', val)
                        prev_sliders[i] = sliders[i]

                for i in range(NUM_ROTARIES):
                    if rotaries[i] != prev_rotaries[i]:
                        val = rotaries[i] if args.raw else rotaries[i] / ADC_MAX
                        osc.send_message(f'/rotary/{i}', val)
                        prev_rotaries[i] = rotaries[i]

                for i in range(NUM_BUTTONS):
                    if buttons[i] != prev_buttons[i]:
                        osc.send_message(f'/button/{i}', int(buttons[i]))
                        prev_buttons[i] = buttons[i]

                if args.verbose:
                    print(f"S:{list(sliders[:3])}... R:{list(rotaries[:3])}... B:{list(buttons[:3])}...")

                # Print stats every 5 seconds
                now = time.time()
                if now - last_stats >= 5.0:
                    rate = packets_ok / (now - last_stats) if (now - last_stats) > 0 else 0
                    print(f"[stats] ok={packets_ok} bad={packets_bad} rate={rate:.0f} pkt/s")
                    packets_ok = 0
                    packets_bad = 0
                    last_stats = now

        except serial.SerialException as e:
            print(f"Serial error: {e}. Reconnecting in 2s...")
            time.sleep(2)
        except KeyboardInterrupt:
            print("\nStopping.")
            sys.exit(0)


if __name__ == '__main__':
    main()
