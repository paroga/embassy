#!/usr/bin/env python3
"""Print the USER button events of camera_h264_usb / camera_usb_sim (see src/button_events.rs).

Asks the control interface of the function for the clock frequency and the button state, selects
alternate setting 1 of its streaming interface, and receives the isochronous endpoint there, with
libusb-1.0, through ctypes: no Python package needed. Each event is a UVC payload header with a PTS (when the button changed) and an
SCR (device clock and USB frame number when it was sent), then the button state and the number
of presses so far.

The device must be accessible to the user, e.g. with a udev rule like
    SUBSYSTEM=="usb", ATTR{idVendor}=="c0de", ATTR{idProduct}=="cafe", TAG+="uaccess"
"""

import argparse
import ctypes as C
import glob
import os
import struct
import sys
import time

VID, PID = 0xC0DE, 0xCAFE
PACKET_LEN = 16
PACKETS = 8  # per transfer: 8 ms
GET_CLOCK_FREQUENCY = 1
GET_STATE = 2
TRANSFERS = 4


class IsoPacket(C.Structure):
    _fields_ = [("length", C.c_uint), ("actual_length", C.c_uint), ("status", C.c_int)]


CALLBACK = C.CFUNCTYPE(None, C.c_void_p)


class Transfer(C.Structure):
    _fields_ = [
        ("dev_handle", C.c_void_p),
        ("flags", C.c_uint8),
        ("endpoint", C.c_ubyte),
        ("type", C.c_ubyte),
        ("timeout", C.c_uint),
        ("status", C.c_int),
        ("length", C.c_int),
        ("actual_length", C.c_int),
        ("callback", CALLBACK),
        ("user_data", C.c_void_p),
        ("buffer", C.POINTER(C.c_ubyte)),
        ("num_iso_packets", C.c_int),
        ("iso_packet_desc", IsoPacket * PACKETS),
    ]


def find_interfaces():
    """The sysfs directories of the control and the streaming interface of the function."""
    for dev in glob.glob("/sys/bus/usb/devices/*"):
        try:
            if open(f"{dev}/idVendor").read().strip() != f"{VID:04x}":
                continue
            if open(f"{dev}/idProduct").read().strip() != f"{PID:04x}":
                continue
        except OSError:
            continue
        found = {}
        for intf in glob.glob(f"{dev}/{os.path.basename(dev)}:*"):
            if open(f"{intf}/bInterfaceClass").read().strip() == "ff":
                found[open(f"{intf}/bInterfaceSubClass").read().strip()] = intf
        if "01" in found and "02" in found:
            return found["01"], found["02"]
    sys.exit("no device with the button function")


def interface_number(intf):
    return int(open(f"{intf}/bInterfaceNumber").read(), 16)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.parse_args()

    control_dir, streaming_dir = find_interfaces()
    control, streaming = interface_number(control_dir), interface_number(streaming_dir)
    usb = C.CDLL("libusb-1.0.so.0")
    usb.libusb_open_device_with_vid_pid.restype = C.c_void_p
    usb.libusb_open_device_with_vid_pid.argtypes = [C.c_void_p, C.c_uint16, C.c_uint16]
    usb.libusb_alloc_transfer.restype = C.POINTER(Transfer)
    usb.libusb_submit_transfer.argtypes = [C.POINTER(Transfer)]
    for f in ("libusb_claim_interface", "libusb_release_interface"):
        getattr(usb, f).argtypes = [C.c_void_p, C.c_int]
    usb.libusb_set_interface_alt_setting.argtypes = [C.c_void_p, C.c_int, C.c_int]
    usb.libusb_control_transfer.argtypes = [
        C.c_void_p, C.c_uint8, C.c_uint8, C.c_uint16, C.c_uint16, C.c_void_p, C.c_uint16, C.c_uint,
    ]

    if usb.libusb_init(None) != 0:
        sys.exit("libusb_init failed")
    handle = usb.libusb_open_device_with_vid_pid(None, VID, PID)
    if not handle:
        sys.exit("can't open the device: no permission? See the udev rule at the top.")
    for number in (control, streaming):
        if usb.libusb_claim_interface(handle, number) != 0:
            sys.exit(f"can't claim interface {number}")

    def get(request):
        """A vendor request to the control interface: 4 bytes."""
        data = (C.c_ubyte * 4)()
        # Device to host, vendor, interface.
        n = usb.libusb_control_transfer(handle, 0xC1, request, 0, control, data, 4, 1000)
        if n != 4:
            sys.exit(f"vendor request {request} failed: {n}")
        return bytes(data)

    clock = struct.unpack("<I", get(GET_CLOCK_FREQUENCY))[0]
    pressed, _, presses = struct.unpack("<BBH", get(GET_STATE))
    print(
        f"control interface {control}: clock {clock} Hz; "
        f"button {'pressed' if pressed else 'released'}, {presses} presses so far",
        flush=True,
    )

    # Setting 1 of the streaming interface has the endpoint.
    if usb.libusb_set_interface_alt_setting(handle, streaming, 1) != 0:
        sys.exit("can't select alternate setting 1")
    endpoint = None
    for ep in glob.glob(f"{streaming_dir}/ep_*"):
        if open(f"{ep}/type").read().strip() == "Isoc":
            endpoint = int(os.path.basename(ep)[3:], 16)
    if endpoint is None:
        sys.exit("no isochronous endpoint")
    print(f"streaming interface {streaming}, endpoint 0x{endpoint:02x}; press the USER button", flush=True)

    last_fid = None

    def on_transfer(ptr):
        nonlocal last_fid
        tp = C.cast(ptr, C.POINTER(Transfer))
        t = tp.contents
        now = time.monotonic()
        for i in range(PACKETS):
            p = t.iso_packet_desc[i]
            if p.status != 0 or p.actual_length < PACKET_LEN:
                continue
            data = bytes(t.buffer[i * PACKET_LEN : i * PACKET_LEN + p.actual_length])
            hlen, flags, pts, stc, sof, pressed, _, presses = struct.unpack("<BBIIHBBH", data[:PACKET_LEN])
            fid = flags & 1
            if hlen != 12 or fid == last_fid:
                continue
            last_fid = fid
            delay = ((stc - pts) & 0xFFFFFFFF) / clock * 1e3
            print(
                f"{now:12.3f}  {'pressed ' if pressed else 'released'}  presses {presses:5}  "
                f"PTS {pts:10}  SCR {stc:10}/{sof:4}  sent {delay:6.2f} ms after the change",
                flush=True,
            )
        usb.libusb_submit_transfer(tp)

    callback = CALLBACK(on_transfer)
    keep = []
    for _ in range(TRANSFERS):
        buf = (C.c_ubyte * (PACKETS * PACKET_LEN))()
        t = usb.libusb_alloc_transfer(PACKETS)
        tr = t.contents
        tr.dev_handle = handle
        tr.endpoint = endpoint
        tr.type = 1  # LIBUSB_TRANSFER_TYPE_ISOCHRONOUS
        tr.timeout = 0
        tr.length = PACKETS * PACKET_LEN
        tr.callback = callback
        tr.buffer = C.cast(buf, C.POINTER(C.c_ubyte))
        tr.num_iso_packets = PACKETS
        for i in range(PACKETS):
            tr.iso_packet_desc[i].length = PACKET_LEN
        keep.append((buf, t))
        if usb.libusb_submit_transfer(t) != 0:
            sys.exit("can't submit a transfer")
    try:
        while True:
            usb.libusb_handle_events(None)
    except KeyboardInterrupt:
        usb.libusb_set_interface_alt_setting(handle, streaming, 0)
        for number in (streaming, control):
            usb.libusb_release_interface(handle, number)


if __name__ == "__main__":
    main()
