#!/usr/bin/env python3
"""Receive the MJPEG frames `usb_host_uvc_udp` sends over UDP.

Every datagram holds a 12-byte header, little-endian u32s: the frame number, the
offset of the payload in the frame, and the frame's length. Then the payload.

    python3 uvc-udp-recv.py      # print frame rate and losses
    python3 uvc-udp-recv.py --mjpeg | ffplay -fflags nobuffer -flags low_delay \
        -probesize 32 -analyzeduration 0 -framerate 60 -f mjpeg -i -   # watch it

Statistics go to stderr, frames (with --mjpeg) to stdout.

ffplay takes raw MJPEG to be 25 fps, and the camera sends 30: it would fall
further behind every second. At 60 fps, it shows a frame as soon as it comes.
"""

import argparse
import socket
import struct
import sys
import time

HEADER = struct.Struct("<III")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="0.0.0.0", help="address to listen on (default: all)")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--mjpeg", action="store_true", help="write the complete frames to stdout")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind((args.bind, args.port))
    out = sys.stdout.buffer if args.mjpeg else None

    number = None  # frame being assembled
    frame = bytearray()
    got = 0
    complete = incomplete = 0
    nbytes = 0
    last_len = 0
    t0 = time.monotonic()

    while True:
        data = sock.recv(2048)
        if len(data) < HEADER.size:
            continue
        n, offset, length = HEADER.unpack_from(data)
        payload = data[HEADER.size:]

        if n != number:
            if number is not None and got < len(frame):
                incomplete += 1
            number = n
            frame = bytearray(length)
            got = 0
        if offset + len(payload) > len(frame):
            continue
        frame[offset:offset + len(payload)] = payload
        got += len(payload)
        if got == len(frame):
            complete += 1
            nbytes += len(frame)
            last_len = len(frame)
            if out is not None:
                out.write(frame)
                out.flush()
            got = len(frame) + 1  # don't count it again

        now = time.monotonic()
        if now - t0 >= 1.0:
            rate = nbytes * 8 / (now - t0) / 1e6
            print(f"{complete} fps, {incomplete} incomplete, {rate:.1f} Mbit/s, last frame {last_len} B",
                  file=sys.stderr, flush=True)
            complete = incomplete = nbytes = 0
            t0 = now


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
