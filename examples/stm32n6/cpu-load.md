# CPU load of the USB host examples on the STM32N6

Measured on 2026-12-20 on a NUCLEO-N657X0-Q.

## Setup

- STM32N657, CPU at 800 MHz, buses at 200 MHz. I- and D-cache on.
- A UVC/UAC webcam (1b3f:1167, high speed) behind a USB 2.0 hub (05e3:0608) on USB1
  (Type-C CN8). Video: MJPEG 1920x1080 at 30 fps, frames of 380–435 KB. Audio: its
  microphone, 16 kHz mono.
- The OTG core in descriptor DMA mode. The isochronous video packets go to a ring in
  AXISRAM3..6; HPDMA1 gathers each good frame into a frame buffer.
- For `usb_host_uvc_udp`: Ethernet (LAN8742A over RMII, 100 Mbit/s full duplex) straight to
  a PC, which runs `uvc-udp-recv.py`.
- Release builds, `DEFMT_LOG=info`.

## Method

The idle time is measured with the executor's trace hooks (feature `trace` of
`embassy-executor`): `idle()` notes the cycle counter (DWT CYCCNT) when the executor goes
to sleep, and the next `poll_start()` adds the time asleep. The interrupt handlers of
USB1_OTG_HS (and ETH1 where used) are wrapped by handlers that time them, so that interrupts
taken while the executor sleeps count as busy too:

- **busy** = total − asleep + interrupt time spent while asleep
- **interrupts** = time in the timed interrupt handlers, and their rate
- **tasks** = busy − interrupts: the tasks, the executor and the other interrupts. "Wakes"
  are how often the executor woke up from sleep.

Every value is averaged over 1 s, the first 3 s after the stream starts are skipped, and each
line is stable over at least 4 reports. The measuring firmware is each example with these
hooks added; it isn't part of the tree.

## Results

| Firmware | Result | Busy | Interrupts | Tasks |
|---|---|---|---|---|
| Microphone only (`usb_host_uac_mic`) | 16,000 samples/s, 0 lost | **0.4%** | 0.2% (1,000/s) | 0.1% (2,000 wakes/s) |
| Video only (`usb_host_uvc`) | 31 fps, 0 bad | **3.2%** | 2.1% (1,030/s) | 1.0% (2,100 wakes/s) |
| Video + microphone (`usb_host_uvc_uac`) | 26–29 fps, 2–5 bad | **3.7%** | 2.4% (2,060/s) | 1.2% (4,100 wakes/s) |
| Video, frames copied into datagrams, not sent | 31 fps, 0 bad | 7.6% | 2.1% (1,030/s) | 5.5% (2,070 wakes/s) |
| Video sent over UDP (`usb_host_uvc_udp`) | ~19 fps sent (54–62 Mbit/s), ~12 bad | **~19%** | 2.3% (~5,900/s) | ~17% (~16,000 wakes/s) |

The interrupts column of the last two lines includes the Ethernet interrupt.

## Explanation

### Microphone only: 0.4%

The microphone sends a packet every 1 ms. The OTG interrupt handler retires each one from the
descriptor list and rearms it: 1,000 interrupts/s at well under a microsecond each. The task
then takes the samples out of the ring (here: peak and RMS of 16 samples per packet). Audio
is a tiny data rate, 32 KB/s, so nearly all of the cost is per packet.

### Video only: 3.2%

At 1080p the camera sends up to 3 × 1024 bytes per 125 µs microframe. The OTG core writes
them to the ring by DMA from a descriptor list; the interrupt handler refills the list every
8 microframes (1 ms), so there are about 1,000 interrupts/s however large the frames. That
handler is two thirds of the load (2.1%).

The CPU copies no video: the task reads only the 12-byte payload headers to find the frame
boundaries, then builds a linked list for HPDMA1, which gathers the ~130 payloads of a frame
into the frame buffer. That's the 1.0% of the tasks.

### Video + microphone: 3.7%

The two streams add up: +1,000 interrupts/s and +0.5% for the microphone, as when it is
alone. The video then loses 2–5 frames/s: the OTG core reports packet errors on the video
pipe, all in the microframe that also carries the audio packet. This happens independently of
the stream start order, the frame size and the RX FIFO size; its cause is still unknown (the
camera is suspected).

### Video copied into datagrams, not sent: 7.6%

This is `usb_host_uvc_udp` with the `send_slice` calls skipped: the frames are gathered as
before, then the sending task copies each one, 1460 bytes at a time, behind a 12-byte header
into a datagram buffer. That's 31 × ~420 KB ≈ 13 MB/s of `memcpy` from cacheable SRAM,
+4.4% over video only.

### Video sent over UDP: ~19%

Sending is by far the most expensive part, even though only ~19 of the 31 frames/s go out
(the 100 Mbit/s link can't carry more than ~60 Mbit/s of 1080p MJPEG here). For ~7.4 MB/s
in ~5,000 datagrams/s, the cost on top of the copy above is ~11%:

- `send_slice` copies every datagram a second time, into a packet buffer of the stack's pool.
- Each datagram goes through the UDP/IP stack and the Ethernet driver: headers, the D-cache
  clean of the buffer (the MAC computes the checksums), the descriptor, and later the
  reclaim of the descriptor.
- Every datagram makes a TX-complete interrupt and wakes the stack's runner task and the
  sending task: ~16,000 wakes/s instead of ~2,000.

The Ethernet interrupt itself is cheap: ~5,000 more interrupts/s add only ~0.2%.

Per byte, sending costs several times what receiving the video over USB does. Building each
datagram in place, in a buffer from the pool (`UdpSocket::try_alloc`, then `send`), would
remove one of the two copies.

### Bad frames while sending

While the board sends, the USB side loses ~12 frames/s (0 without sending): the OTG core
reports ~18 packet errors/s (`BadResponse`), plus ~2 overflows/s of the ring. Every frame
that follows a gathered frame is affected. This doesn't come from the CPU load:

- reading the frames at 13 MB/s with the CPU, without sending, causes no errors;
- HPDMA1 gathering at 34 MB/s alone causes none;
- none of these helped: a lower ETH1 interrupt priority, Ethernet DMA bursts of 4 beats, an
  OTG RX FIFO of 824 instead of 696 words, the OTG DMA buffer outside AXISRAM2, single-beat
  HPDMA bursts, copying the frames with the CPU instead of HPDMA.

The Ethernet DMA traffic, or the Ethernet line itself, disturbs the OTG transfers; whether
through a shared bus path or electrically is not known yet. The N6 has AXI QoS settings only
for the NPU and the CPU, not for the OTG.
