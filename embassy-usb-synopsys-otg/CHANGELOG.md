# Changelog for embassy-usb-synopsys-otg

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

<!-- next-header -->
## Unreleased - ReleaseDate

- Device: `into_reader()` returns an `OtgReader` and `into_writer()` an `OtgWriter`. In DMA mode, the core writes each OUT transfer straight to the reader's ring and is armed for the next one as soon as one completes, and sends IN transfers straight from the writer's ring, while the caller fills the other half. Otherwise they work like `EndpointRequestReader`/`EndpointRequestWriter`.
- Device: `Driver::with_dma` moves the data with the core's internal DMA, in buffer DMA mode, from and to endpoint buffers in the given memory. The CPU no longer reads and writes the FIFOs word by word, and a bulk transfer takes an interrupt per buffer, not per packet: on an STM32N6 at high speed, a CDC-NCM link went from 72 Mbit/s at 94% CPU to 89 Mbit/s at 69%. The driver cleans and invalidates the Cortex-M data cache around the transfers. Without an internal DMA, the CPU moves the data as before.
- Device, DMA mode: isochronous endpoints. The core fetches each IN packet from the endpoint's buffer, armed for the frame of the host's next poll as without DMA, and takes each OUT packet into its buffer, one packet per `read_transfer`. On an STM32N6 at high speed, a UVC camera streamed H.264 at 21 Mbit/s over 1024-byte isochronous packets.
- Device, DMA mode: an OUT endpoint is armed for as much as the buffer of the last `read_transfer` takes, up to its own buffer, instead of for one packet. The core receives a whole transfer without the software, and a read that gets less than a transfer leaves the rest for the next one. A CDC-NCM link on an STM32N6 went from 90 to 138 Mbit/s from the PC to the board.
- Device: writing to an IN endpoint no longer reads DTXFSTS unless the trace log is enabled.
- Device: high-bandwidth isochronous IN endpoints at high speed, with up to 2 additional transactions per microframe (`EndpointInfo::additional_transactions`). The FIFO and the buffer hold a whole microframe's packets, and the core sends a transfer of up to that many packets in one microframe.
- Device: an isochronous IN packet that the host does not collect in its interval is armed for later ones, up to 16 times, before it is dropped. Some hosts skip polls, and lost the packets of these.
- Device: when the host collects only some packets of a high-bandwidth isochronous IN transfer, the others are dropped at the start of the next microframe, and `EndpointIn::write_isochronous()` returns how much went out. The whole transfer was sent again, so the host got the first packets twice.
- Host: the RX FIFO gets the FIFO RAM the TX FIFOs don't need: they hold at most one 512-byte non-periodic packet and one 1024-byte periodic packet. Allocating an OUT pipe whose max packet size exceeds its TX FIFO fails instead of hanging.
- Fix: `Hcfg::frlistlen`/`set_frlistlen` used a 1-bit mask (and the getter shifted the wrong way), so only frame lists of 8 or 32 entries could be set; `Hctsiz::set_schedinfo` wrote bits 15:8 (the descriptor count) instead of bits 7:0.
- Fix: host full-speed frames lasted one PHY clock more than 1 ms (HFIR.FRIVL counts the clocks of a frame minus one). Adaptive audio devices, which take their sample clock from the frames, slipped samples and played clicks. A high-speed device that connects after a full-speed one gets microframes of 125 us again.
- Fix: host transfers in flight end with `PipeError::Disconnected` as soon as the device is gone. They waited until somebody called `wait_for_device_event()`, so a transfer on the same task hung forever.
- Host: `Channel::into_reader()` returns `OtgPipeReader`, which receives on an isochronous IN pipe from the interrupt handler: the channel is armed for every service interval while a slot of the caller's ring is free, so packets aren't lost while the caller is busy. On a bulk IN pipe it calls `request_in()` for each packet.
- Host: `Channel::into_writer()` returns `OtgPipeWriter`. In descriptor DMA mode, `write_with()` fills the packet in its ring slot, and the interrupt handler arms the queued packets of an isochronous OUT pipe in batches from a descriptor list, and sends an empty packet in a service interval for which nothing is queued. In the other modes, and on a bulk OUT pipe, it sends each packet as it's written. `flush()` starts sending what is queued, if it hasn't yet, and waits until it has gone out.
- Host: support high-speed, high-bandwidth isochronous IN endpoints (up to 3 transactions per microframe).
- Host: `OtgHost::with_dma` moves the data with the core's internal DMA. Cores with descriptor DMA (`GHWCFG4.DESC_DMA`) use descriptor (scatter/gather) DMA mode: the core retries NAKs and runs periodic transfers from a frame list, and isochronous IN streams run from a descriptor list that the interrupt handler refills in batches. Other cores with internal DMA use buffer DMA mode. Without DMA, or with a buffer that is too small, the driver stays in slave mode. In descriptor DMA mode, isochronous pipes only stream (`into_reader()`, `into_writer()`): `request_in()` and `request_out()` return `PipeError::Unsupported`. The driver cleans and invalidates the Cortex-M data cache around the transfers. In DMA mode, the periodic TX FIFO only holds 512-byte packets, which leaves the RX FIFO the room high-bandwidth isochronous IN needs.
- Host: the SOF interrupt is unmasked only while a transfer needs it: an isochronous pipe waiting for its service interval, or an isochronous IN stream outside descriptor DMA mode. At high speed it fired 8000 times a second, also while nothing used it.
- Host: `OtgPipeReader` holds the packets it returns until `UsbPipeReader::clear()`.
- Fix: at high speed, the service interval of periodic pipes was converted to frames, rounded up, but counted in microframes, so most pipes were serviced 8 times as often as their endpoint asks: a 1 ms isochronous audio endpoint was polled every microframe.
- Device: `frame_number()` of the endpoints reads the frame number from DSTS, in milliseconds also at high speed.
- Fix: writing to an IN endpoint before the bus was enabled read GHWCFG3 of a core that may not be clocked yet, which stalls the bus on the STM32N6. It now fails with `EndpointDisabledError` first, and so does a packet to an isochronous endpoint, which read DSTS.

## 0.5.0 - 2026-12-07

`embassy-usb-driver` 0.3 support, and many device and host fixes.

- Breaking: implement `embassy-usb-driver` 0.3. ([#7236](https://github.com/embassy-rs/embassy/pull/7236), [#7507](https://github.com/embassy-rs/embassy/pull/7507), [#7543](https://github.com/embassy-rs/embassy/pull/7543), [#7558](https://github.com/embassy-rs/embassy/pull/7558), [#7561](https://github.com/embassy-rs/embassy/pull/7561), [#7575](https://github.com/embassy-rs/embassy/pull/7575), [#7598](https://github.com/embassy-rs/embassy/pull/7598), [#7704](https://github.com/embassy-rs/embassy/pull/7704), [#7770](https://github.com/embassy-rs/embassy/pull/7770))

General:
- Breaking: the driver types are generic over a `SharedRawMutex`: `CriticalSectionRawMutex` by default, or a reference to any `embassy_sync` raw mutex, so the driver doesn't have to take a global critical section. `StateStorage::new()` and `HostStateStorage::new()` take the mutex, and `State`, `HostState`, `OtgInstance`, `OtgHostInstance` and `OtgHostAllocator` implement `Clone` instead of `Copy`. ([#6691](https://github.com/embassy-rs/embassy/pull/6691), [#7634](https://github.com/embassy-rs/embassy/pull/7634), [#7636](https://github.com/embassy-rs/embassy/pull/7636))
- Breaking: add `OtgInstance::tx_fifo_count`, the number of TX FIFOs of the core. Allocating an IN endpoint fails when none is free. ([#6843](https://github.com/embassy-rs/embassy/pull/6843))
- Breaking: add `OtgInstance::hclk_gating`. Set it to `true` only on high-speed cores that can detect a resume or a reset with HCLK gated, to also gate HCLK while the bus is suspended. ([#7656](https://github.com/embassy-rs/embassy/pull/7656), [#7724](https://github.com/embassy-rs/embassy/pull/7724))
- Breaking: `embassy-time` is an optional dependency, enabled by the new `embassy-time` feature and by `host`. Without it `Bus::remote_wakeup()` returns `Unsupported`, so enable `embassy-time` if you use remote wakeup. ([#6689](https://github.com/embassy-rs/embassy/pull/6689))
- Update to `embassy-sync` 0.9.

Device:
- Add `Config::vbus_valid_override`, to drive the VBUS-valid signal from the application, for VBUS detection without the chip's VBUS sensing circuit. ([#6889](https://github.com/embassy-rs/embassy/pull/6889))
- Stop the PHY clock while the bus is suspended, which lowers the suspend current. ([#7656](https://github.com/embassy-rs/embassy/pull/7656))
- `Bus::disable()` detaches the device from the bus and makes pending endpoint operations fail with `EndpointError::Disabled`, and `Bus::enable()` initializes the core again. ([#6817](https://github.com/embassy-rs/embassy/pull/6817), [#7701](https://github.com/embassy-rs/embassy/pull/7701))
- `write_transfer()` on an isochronous IN endpoint returns once the host has collected the data or it was dropped. ([#7696](https://github.com/embassy-rs/embassy/pull/7696))
- Fix the device becoming unresponsive until power was removed when a bus reset or a new SETUP arrived during a control transfer. ([#7442](https://github.com/embassy-rs/embassy/pull/7442))
- Fix control IN transfers hanging after the host abandoned one with a new SETUP. ([#7739](https://github.com/embassy-rs/embassy/pull/7739))
- Fix back-to-back control transfers when the USB task runs late, which made the interrupt handler panic or the host give up on the device. ([#7539](https://github.com/embassy-rs/embassy/pull/7539))
- Fix the device not enumerating again after it was disconnected during a control IN transfer. ([#6687](https://github.com/embassy-rs/embassy/pull/6687))
- Fix enumeration getting stuck when a suspend was latched before a bus reset. ([#6687](https://github.com/embassy-rs/embassy/pull/6687))
- Fix the host dropping the first packets after a clear-halt, `SET_CONFIGURATION` or `SET_INTERFACE` as retransmissions. ([#6687](https://github.com/embassy-rs/embassy/pull/6687))
- Fix stalling an IN endpoint with a transfer in flight leaving it permanently unusable. ([#6687](https://github.com/embassy-rs/embassy/pull/6687))
- Fix endpoint reads and writes not returning `EndpointError::Disabled` on a bus reset, and OUT data received before the reset being returned after it. ([#6687](https://github.com/embassy-rs/embassy/pull/6687))
- Fix a panic at start when a `Driver` is created again after the previous one was dropped, for example to restart USB after a low-power period. ([#7381](https://github.com/embassy-rs/embassy/pull/7381))
- Fix a panic when using the eighth IN endpoint on cores with 9 endpoints, such as STM32H7. ([#6492](https://github.com/embassy-rs/embassy/pull/6492))
- Fix endpoint allocation failing with "Not enough FIFO capacity" on cores with a small FIFO.
- Fix isochronous IN data that the host doesn't collect right away: it is sent at the host's next poll, and dropped if the host doesn't poll within a service interval. Before, writes could hang forever on some cores, such as STM32WBA. ([#7423](https://github.com/embassy-rs/embassy/pull/7423), [#7696](https://github.com/embassy-rs/embassy/pull/7696), [#7730](https://github.com/embassy-rs/embassy/pull/7730))
- Fix isochronous IN endpoints going silent while an isochronous OUT endpoint was streaming, e.g. a microphone while a speaker plays. ([#6798](https://github.com/embassy-rs/embassy/pull/6798))
- Fix isochronous OUT endpoints stopping after the first packet when the service interval is an even number of frames, and losing the first packet half of the time otherwise. ([#7701](https://github.com/embassy-rs/embassy/pull/7701))
- Fix OUT endpoints stopping after the first packet on nRF54LM20, and the chip hanging when endpoints were used without VBUS. ([#6450](https://github.com/embassy-rs/embassy/pull/6450))

Host:
- Fix host transfers failing with `PipeError::Disconnected`, or missing their completion, when the controller reported several channel events before the transfer handled them. ([#6416](https://github.com/embassy-rs/embassy/pull/6416))
- Fix host interrupt and isochronous IN transfers that could hang forever after the device NAKed. ([#6416](https://github.com/embassy-rs/embassy/pull/6416))
- Fix talking to low-speed devices behind a full-speed hub. Behind a hub on a high-speed root port, allocating a pipe for a full- or low-speed device fails with an error, since split transactions are not supported. ([#6601](https://github.com/embassy-rs/embassy/pull/6601))
- Fix host mode not starting on cores that take longer than 50 ms to switch to it, such as STM32F429 OTG_HS. ([#7325](https://github.com/embassy-rs/embassy/pull/7325))
- Fix host OUT transfers larger than the TX FIFO, and OUT transfers that the device NAKed partway, which restarted from the beginning. ([#7325](https://github.com/embassy-rs/embassy/pull/7325))
- Fix host IN transfers that the device NAKed partway losing the packets already received. ([#7325](https://github.com/embassy-rs/embassy/pull/7325))
- Fix a late channel-halt event stopping the next transfer on the same pipe. ([#7325](https://github.com/embassy-rs/embassy/pull/7325))
- Fix the host resetting a device that was still bouncing while being plugged in: it waits for the connection to be stable for 100 ms first. ([#7596](https://github.com/embassy-rs/embassy/pull/7596))
- Fix host transfers to a device that was removed from a hub waiting forever; they fail with `PipeError::Disconnected`. ([#7638](https://github.com/embassy-rs/embassy/pull/7638))
- Fix host control requests to a device that never answers hanging forever; they fail with `PipeError::Timeout` after the time set with `set_timeout()`. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host control IN requests with `wLength` 0 hanging. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host `request_out()` not sending a zero-length packet after a transfer that ends with a full packet when `ensure_transaction_end` is set, so the device didn't see the end of the transfer. ([#7718](https://github.com/embassy-rs/embassy/pull/7718), [#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix the next host transfer failing with `PipeError::DataToggleError` after an IN transfer that ended with a zero-length packet. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix dropping a host transfer before it completes corrupting the next transfer on the same pipe, and writing into the dropped buffer. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host transfers on several pipes at once hanging when the controller's request queue was full. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host IN transfers returning truncated data when a packet doesn't fit in the buffer; they fail with `PipeError::BufferOverflow`. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host transfers failing with `PipeError::BadResponse` on the first transaction error; they are retried up to three times. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix host isochronous pipes transferring in every frame instead of once per service interval. ([#7731](https://github.com/embassy-rs/embassy/pull/7731))
- Fix 2 ms full-speed frames on hosts with a 16-bit UTMI+ PHY interface, which ran interrupt and isochronous pipes at half rate. ([#7738](https://github.com/embassy-rs/embassy/pull/7738))

## 0.4.0 - 2026-05-28

- **Breaking:** type-erased `State`/`HostState`, non-generic `OtgInstance`/`OtgHostInstance`, endpoint allocation in `State`, const generics removed from device/host drivers. Static state now needs to be constructed as `StateStorage::new()`/`HostStateStorage::new()` and then `as_state()`/`as_host_state()` must be called to obtain the state reference.
- **Breaking:** type-erased `OtgState`/`OtgHostState`, non-generic `OtgInstance`/`OtgHostInstance`, endpoint allocation in `State`, const generics removed from device/host drivers.
- **Breaking:** `OtgInstance::endpoint_count`, `OtgHostInstance::channel_count` have been removed.
- **Breaking:** `endpoint_count`, and `channel_count` parameters have been removed from the interrupt handler functions.
- Allow using 16 host channels

## 0.3.3 - 2026-05-04

- New feature: "host" for embassy-usb-host support
- Implemented remote wakeup support

## 0.3.2 - 2026-03-10

- Disabling an OUT endpoint no longer flushes the TX FIFO of the corresponding IN endpoint
- Upgrade embassy-sync to 0.8.0

## 0.3.1 - 2025-08-26

- Improve receive performance, more efficient copy from FIFO

## 0.3.0 - 2025-07-22

- Bump `embassy-usb-driver` to v0.2.0

## 0.2.0 - 2024-12-06

- Fix corruption in CONTROL OUT transfers (and remove `quirk_setup_late_cnak`)
- Fix build with `defmt` enabled
- Add USBPHYC clock configuration for H7RS series
- Add support for ISO endpoints
- Add support for a full-speed ULPI mode
- Add OTG core DMA address registers
- Ensure endpoint allocation fails when `endpoint_count < MAX_EP_COUNT`.
- New configuration option: `xcvrdly` (transceiver delay).
- `EpState` now implements `Send` and `Sync`.
- The default value of `vbus_detection` is now `false`.

## 0.1.0 - 2024-04-30

Initial release.
