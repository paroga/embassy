#!/usr/bin/env python3
"""Read and set the rate control of camera_h264_usb / camera_usb_sim (see src/rate_control.rs).

The controls are those of a vendor-specific UVC Extension Unit, which this finds by its GUID in
the descriptors of the board's UVC camera, and queries with the UVCIOC_CTRL_QUERY ioctl of
uvcvideo on its video device: no Python package needed. The camera may stream meanwhile.

    python3 camera-controls.py                  # show them
    python3 camera-controls.py bitrate=8000     # aim for 8 Mbit/s
    python3 camera-controls.py qp=35            # a fixed QP, or 0 for the rate control
    python3 camera-controls.py gop=60           # an IDR frame every 60 frames
    python3 camera-controls.py idr=1            # an IDR frame next
    python3 camera-controls.py mb_qp_range=6    # and the encoder's options, see rate_control.rs

The encoder's options and reports are as in the table in src/rate_control.rs: signed values with
an offset, and areas as left, top, right and bottom bytes, 0x0b0a0201 for columns 1..10, rows 2..11.

The video device is the first of the board's, found by its name, or as given with --device.
"""

import argparse
import ctypes as C
import fcntl
import glob
import os
import struct
import sys

GUID = "041a2d9f-5f8c-4952-9c52-7eab4f67ae83"
CAMERA_NAME = "Camera H.264"

# (name, selector, writable)
CONTROLS = [
    ("bitrate", 1, True),
    ("qp", 2, True),
    ("qp_now", 3, False),
    ("bitrate_now", 4, False),
    ("gop", 5, True),
    ("idr", 6, True),
    ("gop_now", 7, False),
    ("entropy", 8, True),
    ("slice_rows", 9, True),
    ("transform8x8", 10, True),
    ("deblocking", 11, True),
    ("deblock_alpha", 12, True),
    ("deblock_beta", 13, True),
    ("chroma_qp", 14, True),
    ("constrained_intra", 15, True),
    ("quarter_pel", 16, True),
    ("mb_qp_range", 17, True),
    ("mad_qp", 18, True),
    ("mad_threshold", 19, True),
    ("cir_interval", 20, True),
    ("cir_start", 21, True),
    ("intra_area", 22, True),
    ("roi1", 23, True),
    ("roi2", 24, True),
    ("roi_qp", 25, True),
    ("hw_id", 26, False),
    ("hw_config1", 27, False),
    ("hw_config2", 28, False),
    ("mean_qp_x100", 29, False),
    ("squared_error", 30, False),
    ("frame_bytes", 31, False),
    ("encode_us", 32, False),
    ("moving", 33, True),
]
HEX = {"intra_area", "roi1", "roi2", "roi_qp", "hw_id", "hw_config1", "hw_config2"}
UNITS = {"bitrate": "kbit/s", "bitrate_now": "kbit/s", "gop": "frames", "gop_now": "frames", "encode_us": "µs"}
SETTABLE = "bitrate=<kbit/s>, qp=<0..51>, gop=<1..300>, idr=1, or an option of src/rate_control.rs"

CS_INTERFACE = 0x24
VC_EXTENSION_UNIT = 0x06

SET_CUR, GET_CUR, GET_MIN, GET_MAX, GET_LEN = 0x01, 0x81, 0x82, 0x83, 0x85

# struct uvc_xu_control_query { __u8 unit; __u8 selector; __u8 query; __u16 size; __u8 *data; }
QUERY = struct.Struct("@BBBHP")
# _IOWR('u', 0x21, struct uvc_xu_control_query)
UVCIOC_CTRL_QUERY = (3 << 30) | (QUERY.size << 16) | (ord("u") << 8) | 0x21


def guid_bytes(text):
    """The GUID as it is in a descriptor: its first three fields little-endian."""
    b = bytes.fromhex(text.replace("-", ""))
    return b[3::-1] + b[5:3:-1] + b[7:5:-1] + b[8:]


def find_device():
    """The first video device of the board's camera: the one with the lowest index."""
    found = []
    for path in glob.glob("/sys/class/video4linux/video*"):
        try:
            with open(os.path.join(path, "name")) as f:
                name = f.read().strip()
            with open(os.path.join(path, "index")) as f:
                index = int(f.read())
        except OSError:
            continue
        if name == CAMERA_NAME and index == 0:
            found.append(os.path.basename(path))
    if not found:
        sys.exit(f"no video device named {CAMERA_NAME!r}: is the board connected, as a camera?")
    return "/dev/" + sorted(found)[0]


def find_unit(device):
    """The ID of the Extension Unit, from the USB descriptors of `device`."""
    # The video device's interface, then the USB device with the descriptors.
    intf = os.path.realpath(f"/sys/class/video4linux/{os.path.basename(device)}/device")
    with open(os.path.join(os.path.dirname(intf), "descriptors"), "rb") as f:
        desc = f.read()
    want = guid_bytes(GUID)
    i = 0
    while i + 2 <= len(desc) and desc[i] >= 2:
        d = desc[i : i + desc[i]]
        if len(d) >= 20 and d[1] == CS_INTERFACE and d[2] == VC_EXTENSION_UNIT and d[4:20] == want:
            return d[3]
        i += desc[i]
    sys.exit(f"{device} has no extension unit {GUID}: is the firmware up to date?")


def query(fd, unit, selector, request, size, data=b""):
    buf = C.create_string_buffer(data, size)
    arg = bytearray(QUERY.pack(unit, selector, request, size, C.addressof(buf)))
    fcntl.ioctl(fd, UVCIOC_CTRL_QUERY, arg)
    return int.from_bytes(buf.raw[:size], "little")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", help="the video device, e.g. /dev/video2")
    parser.add_argument("set", nargs="*", metavar="name=value", help=SETTABLE)
    args = parser.parse_args()

    device = args.device or find_device()
    unit = find_unit(device)
    controls = {name: (sel, writable) for name, sel, writable in CONTROLS}
    fd = os.open(device, os.O_RDWR)
    try:
        lens = {name: query(fd, unit, sel, GET_LEN, 2) for name, sel, _ in CONTROLS}
        for item in args.set:
            name, _, value = item.partition("=")
            if name not in controls or not controls[name][1] or not value:
                sys.exit(f"can't set {item!r}: {SETTABLE}")
            sel = controls[name][0]
            size = lens[name]
            lo, hi = query(fd, unit, sel, GET_MIN, size), query(fd, unit, sel, GET_MAX, size)
            v = int(value, 0)
            if not lo <= v <= hi:
                sys.exit(f"{name} must be {lo} to {hi}")
            query(fd, unit, sel, SET_CUR, size, v.to_bytes(size, "little"))
        print(f"{device}, extension unit {unit}:")
        for name, sel, _ in CONTROLS:
            v = query(fd, unit, sel, GET_CUR, lens[name])
            note = " (rate control)" if name == "qp" and v == 0 else ""
            shown = f"0x{v:0{2 * lens[name]}x}" if name in HEX else v
            print(f"  {name:17} {shown} {UNITS.get(name, '')}{note}".rstrip())
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
