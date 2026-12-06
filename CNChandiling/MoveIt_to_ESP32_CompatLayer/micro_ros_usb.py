"""Pass micro-ROS XRCE datagrams between the ESP32 USB cable and a local Agent."""

import argparse
import socket
import struct
import zlib

import serial

MAGIC = b"\xda\x7a\xc3\x01"
MAX_PACKET = 1024
HEADER_SIZE = 6
CRC_SIZE = 4


def frame(payload):
    if not 0 < len(payload) <= MAX_PACKET:
        raise ValueError("Invalid XRCE USB packet size")
    return MAGIC + struct.pack("<H", len(payload)) + payload + struct.pack("<I", zlib.crc32(payload))


class PacketReader:
    def __init__(self):
        self.pending = bytearray()

    def feed(self, chunk):
        self.pending.extend(chunk)
        while len(self.pending) >= HEADER_SIZE:
            start = self.pending.find(MAGIC)
            if start == -1:
                del self.pending[:-len(MAGIC) + 1]
                break
            del self.pending[:start]
            if len(self.pending) < HEADER_SIZE:
                break
            size = struct.unpack_from("<H", self.pending, 4)[0]
            if not 0 < size <= MAX_PACKET:
                del self.pending[0]
                continue
            total = HEADER_SIZE + size + CRC_SIZE
            if len(self.pending) < total:
                break
            payload = bytes(self.pending[HEADER_SIZE:HEADER_SIZE + size])
            crc = struct.unpack_from("<I", self.pending, HEADER_SIZE + size)[0]
            if zlib.crc32(payload) != crc:
                del self.pending[0]
                continue
            del self.pending[:total]
            yield payload


def relay(device, port):
    reader = PacketReader()
    with serial.Serial(port=None, baudrate=115200, timeout=0.01, write_timeout=0.25) as cable, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as agent:
        cable.dtr = False
        cable.rts = False
        cable.port = device
        cable.open()
        agent.connect(("127.0.0.1", port))
        agent.setblocking(False)
        print(f"micro-ROS USB on {device}, local Agent port {port}", flush=True)
        while True:
            chunk = cable.read(max(1, min(cable.in_waiting, 4096)))
            for packet in reader.feed(chunk):
                try:
                    agent.send(packet)
                except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
                    # The Agent may still be starting. XRCE retries discovery.
                    pass
            while True:
                try:
                    packet = agent.recv(MAX_PACKET + 1)
                except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
                    break
                if 0 < len(packet) <= MAX_PACKET:
                    cable.write(frame(packet))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device")
    parser.add_argument("--agent-port", type=int, default=8888)
    options = parser.parse_args()
    relay(options.device, options.agent_port)
