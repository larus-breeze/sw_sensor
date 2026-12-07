# WLAN Link (STM32 <-> ESP32) — Design Notes

The ESP32's WiFi access point gives access to the STM32's SD card without a
physical card swap: firmware update, `.lrsx` flight-log download/delete,
and SD card formatting.

## Requirements

1. **Firmware update** for the ESP32 itself (Arduino OTA, `/update_esp32`)
   and for the STM32F407 main sensor board. Updates for other devices
   reachable via CAN, with the STM32 as gateway, are deferred.
2. **Log file access**: list, download and delete the STM32's `*.lrsx`
   flight log files, and format the SD card — all without removing the
   card from the sensor.

Both share the same STM32 <-> ESP32 SPI2 link and the same logging-active
gating (don't touch the SD card while it's being actively logged to,
see "Logging pause").

## Hardware link ESP32 <-> STM32

* **UART**: already in use for NMEA/telemetry, not used for this link.
* **SPI2**:
  * IO5 (ESP32) <-> PB1 (STM32) — software chip-select/framing signal, not
    a hardware NSS (see "Framing without a hardware NSS pin")
  * IO18 (ESP32) <-> PB13 (STM32) — SCK
  * IO19 (ESP32) <-> PB14 (STM32) — MISO
  * IO23 (ESP32) <-> PB15 (STM32) — MOSI
  * IO27 (ESP32) <-> PA8 (STM32) — Ready/Busy handshake, STM32 -> ESP32

SPI2 runs with `SPI_NSS_SOFT` (PB1 is not the STM32F407's SPI2 hardware NSS
pin — that alternate function only exists on PB9/PB12).

## STM32 firmware update mechanism

Reuses the existing SD-card update mechanism, predating the WLAN feature —
the WLAN feature only gets the `.bin` file onto the SD card over SPI2
instead of a manual card swap.

`sw_stm32/scripts/pack.py` builds a `.bin` with a metadata header (magic
number, CRC32, hardware/software version, a pointer to a prebuilt copy
routine) in front of the app image. `uSD_helpers.cpp::read_software_update()`
runs on every SD mount: validates magic/hardware version/software version
against the running firmware, writes the file to the staging area
(`0x08060000`) if newer, then resets so `jump_to_pending_flash_update_if_any()`
(`uSD_handler.cpp`) can pick it up on the next boot, before the watchdog is
armed, and jump into the copy routine (source in the sibling
[`larus-breeze/sw_tools`](https://github.com/larus-breeze/sw_tools) repo).
The copy routine re-checks magic + CRC32 (via the STM32's hardware CRC
peripheral) and only then installs the app at `0x08000000` and resets —
**fail-closed**: a corrupted/truncated transfer can't result in a broken
app being installed. The SPI protocol below adds its own end-to-end CRC
check too, so a bad transfer is caught immediately rather than only on the
next boot.

Once a complete directory scan finds no image newer than the running
firmware (i.e. on the first boot after a successful install),
`read_software_update()` deletes all images for this sensor (magic number +
hardware version match) whose version is not newer than the running one -
re-checked per file, as a WLAN upload may add a newer image meanwhile.
The cleanup holds `fatfs_lock()` (bounded wait, skipped if busy) and is
skipped on builds without a version tag (`GIT_TAG_DEC` = `0xffffffff`). Not done right after staging: the staging area is erased on every
boot, so the `.bin` is the only copy left if the copy routine fails.

## Design decisions

* **Reboot after a WLAN-delivered update**: the codebase's existing idiom
  (`user_initiated_reset = true;` then `while(true);`, letting the window
  watchdog reset) is reused — no `NVIC_SystemReset()`.
* **Airborne accessor**: `state_vector.flight_mode != ON_GROUND` (already
  refreshed at 100Hz in `communicator.cpp`, sourced from
  `sw_algorithms_lib`'s hysteresis-debounced `airborne_detector_t`).
* **CAN device updates**: deferred — would relay chunks through the STM32
  as a CAN gateway.
* Reuses `Drivers/Custom/spi.cpp`'s existing DMA-driven,
  FreeRTOS-notification-based SPI transfer layer, configuring `hspi2` for
  slave mode (`SPI_NSS_SOFT`) — no new SPI driver.
* Firmware update writes to the SD card and lets the existing
  `read_software_update()`/copy-routine mechanism apply it, rather than
  writing directly into flash over SPI (would duplicate its erase/program
  logic, more safety-critical code on an avionics-adjacent device).

## SPI2 protocol

ESP32 is always SPI master; STM32 is SPI2 slave — the STM32 can never push
data unsolicited, every exchange is initiated by an ESP32 request, even
when the STM32 is logically "the sender" (e.g. a log file download).

### Framing

All multi-byte integers are little-endian. Every frame from the master
starts with a fixed 16-byte header, optionally followed by a payload:

```
Offset  Field           Size    Note
0x00    Frame Type      1 B     see below
0x01    Reserved        3 B     0x00, padding for alignment
0x04    Sequence No.    4 B     increasing, random start per ESP32 boot (`UPLOAD_CHUNK`: chunk index)
0x08    Payload Length  4 B     0 for control frames
0x0C    Header CRC16    2 B     CCITT, over bytes [0x00:0x0C)
0x0E    Reserved        2 B     0x00
0x10    Payload         N B     present where noted below
...     Payload CRC32   4 B     stm32_crc() as used by pack.py,
                                 present on all responses
```

| Value | Name                  | Direction     | Payload |
|-------|-----------------------|---------------|---------|
| 0x01  | UPLOAD_BEGIN          | ESP32 -> STM32| total file length (4 B) + filename (up to 32 B, NUL-padded) |
| 0x02  | UPLOAD_CHUNK          | ESP32 -> STM32| up to `CHUNK_SIZE` bytes of file data |
| 0x03  | UPLOAD_END            | ESP32 -> STM32| CRC32 of the whole file (4 B) |
| 0x04  | UPLOAD_ABORT          | ESP32 -> STM32| none |
| 0x10  | STATUS_REQUEST        | ESP32 -> STM32| none |
| 0x11  | LIST_REQUEST          | ESP32 -> STM32| continuation index (4 B, 0 for first request) |
| 0x12  | DOWNLOAD_BEGIN        | ESP32 -> STM32| filename (up to 32 B, NUL-padded) |
| 0x13  | DOWNLOAD_CHUNK_REQUEST| ESP32 -> STM32| chunk index (4 B) |
| 0x14  | DOWNLOAD_END          | ESP32 -> STM32| none (releases the STM32-side file handle) |
| 0x15  | DELETE_REQUEST        | ESP32 -> STM32| filename (up to 32 B, NUL-padded) |
| 0x16  | FORMAT_REQUEST        | ESP32 -> STM32| confirmation token (4 B) |
| 0x19  | MICROPHONE_REQUEST    | ESP32 -> STM32| none, see "Microphone levels" |
| 0x1A  | ROOT_LIST_REQUEST     | ESP32 -> STM32| entry index (4B), as LIST_REQUEST, see "Debug page" |
| 0x1B  | ROOT_DOWNLOAD_BEGIN   | ESP32 -> STM32| filename (48B), as DOWNLOAD_BEGIN |
| 0x1C  | ROOT_DELETE_REQUEST   | ESP32 -> STM32| filename (48B), as DELETE_REQUEST |
| 0x1D  | CAN_EXCHANGE          | ESP32 -> STM32| frames to send + CRC32, see "CAN bridge" |
| 0x81  | ACK                   | STM32 -> ESP32| sequence number being acknowledged (4 B) |
| 0x82  | NACK                  | STM32 -> ESP32| sequence number + reason code (5 B) |
| 0x83  | DATA                  | STM32 -> ESP32| payload depends on the request being answered |

`CHUNK_SIZE` (both directions): **4096 bytes**.

Because SPI cannot be "paused" mid-transaction, the STM32 must have a
`DATA` frame's payload fully staged before the ESP32 starts clocking it
out — this is what makes the PA8/IO27 handshake load-bearing for every
direction, not just upload.

NACK reason codes: `0x01` header CRC mismatch, `0x02` payload CRC
mismatch, `0x03` out-of-sequence, `0x04` SD card not available, `0x05`
file already exists with a version >= incoming, `0x06` rejected —
logging active (see "Logging pause"), `0x07` file not found, `0x08`
format confirmation token mismatch, `0x0D` SD card full (upload: no room
for the directory entry, or a short write), `0x0E` bad request (CAN_EXCHANGE
length doesn't match its frame count).

A failed upload chunk (or a browser that goes away mid-upload) makes the
ESP32 send `UPLOAD_ABORT` right away, so the STM32 deletes the partial
file and releases the SD card immediately instead of after its 30s
session idle timeout. Before uploading, the web UI also compares the
file size (plus a 256KB margin) with `memory.freeBytes` and refuses up front
if it can't fit; an older ESP32 shows `0x0D` as "unknown error".

Every frame carries a `Sequence No.`; upload chunks are idempotent
(STM32 writes at `f_lseek`'d offsets derived from `Sequence No. * CHUNK_SIZE`),
download chunk requests are idempotent by construction (pure reads, keyed
by chunk index). `Header CRC16` protects the header; every response also
carries a trailing payload `CRC32` (the header CRC alone doesn't cover the
payload). `UPLOAD_END` additionally carries a whole-file CRC32, checked
before ACKing — independent of, and in addition to, the copy routine's own
fail-closed check.

### Handshake (PA8/IO27)

STM32 drives PA8 **high** = ready for the next transaction, **low** =
busy. Every phase of an exchange (request-header receive, request-payload
receive if any, response send) gets its own explicit low-then-high
transition — there is no hardware NSS to mark a transaction boundary, so
PA8 is the only signal telling the ESP32 "the STM32 has actually armed its
DMA for the next phase". The ESP32 (`WlanLinkClient::waitForLinkReady()`)
polls IO27, does not clock while it reads low, and treats a timeout as a
transport failure to retry. IO27 is `INPUT_PULLDOWN`, not plain `INPUT`:
it floats during STM32 boot/reset before
`configure_wlan_link_gpio_and_spi()` has run, and the pulldown guarantees
it reads low (not a stray "go ahead") until the STM32 actively drives it.

### Framing without a hardware NSS pin

PB1 isn't wired to SPI2's hardware NSS input, so the slave peripheral has
no hardware notion of "a new transaction just started" — framing is done
entirely by convention:

1. The STM32 always first arms a DMA receive for exactly the 16-byte
   header (`arm_ready_for_header()`).
2. Once that completes, it parses `Frame Type`/`Payload Length`, then (if
   nonzero) arms a second DMA receive for exactly that many more bytes
   (`arm_ready_and_receive()`) — PA8/READY is announced only once that
   second DMA is armed.
3. Only after both phases complete does it validate `Header CRC16` and
   dispatch the frame, then re-arms the next header receive.

PB1 also carries a second, independent role: a **software chip-select**.
The ESP32 (`assertChipSelect()`/`deassertChipSelect()`) drives it low for
the duration of each SPI phase and releases it right after — this carries
no framing meaning of its own (the STM32 still frames purely by the
header-then-payload convention above), it only tells the STM32 "the
master has genuinely stopped clocking this phase", independent of the
STM32's own DMA byte count. The STM32 watches both edges of this line via
an EXTI interrupt, which is also how a stuck SPI2/DMA transfer is detected
and recovered without a multi-second timeout.

### SPI clock

STM32 SPI2 slave, clocked by the ESP32 master, at **15MHz**. Mode 1
(CPHA=1) gives the slave a half-clock-cycle of margin before the first
sample edge, instead of mode 0's zero-margin requirement.

### ESP32-side transport

`wlan_link_client.cpp` talks to the SPI bus via `driver/spi_master.h`
directly (not Arduino's `SPIClass`, whose non-DMA `transfer()` is limited
to the hardware FIFO's 64 bytes per transaction). `spiTransfer()` issues
DMA-backed transactions up to `WLAN_LINK_SPI_MAX_DMA_LEN` (4000 bytes)
each. PB1/PA8 are unaffected — both are plain GPIO (`spics_io_num = -1`,
no hardware-managed CS).

### Firmware upload

Filename pattern must match `????*.bin`. Written as received, no
transformation. Once `UPLOAD_END` is acknowledged, the STM32 gives the SD
card a moment to flush, then reboots.

## Logging pause

The STM32 writes a `.lrsx` log file (and holds the FatFs lock,
`uSD_handler.cpp`) whenever `is_airborne()` (`state_vector.flight_mode !=
ON_GROUND`) is true. `logging_active` (`uSD_handler.cpp`) is the actual
"is the SD card busy with logging right now" signal — true exactly while
a file is open and the lock held — and is what `UPLOAD_BEGIN`,
`DOWNLOAD_BEGIN`, `DELETE_REQUEST` and `FORMAT_REQUEST` gate on (NACK
reason `0x06`, named `WLAN_NACK_LOGGING_ACTIVE` on the wire), instead of
`is_airborne()` directly.

`STOP_LOGGING_REQUEST`/`START_LOGGING_REQUEST` (`wlan_link_handler.cpp`)
set/clear `logging_paused_by_user`, which the "wait for airborne" loop
treats the same as being grounded — it closes the current file (if any)
and stays out of `logging_active` regardless of `is_airborne()`. This
lets a user resume logging deliberately while still airborne.
`START_LOGGING_REQUEST` also sets `logging_force_start` (a one-shot flag
that exits the "wait for airborne" loop the same way `is_airborne()`
does), so a manual resume starts a file even on the ground. A log file is
therefore only opened at takeoff or by a manual resume. To guard against
a pause simply being forgotten before a flight, the loop clears
`logging_paused_by_user` on the ground -> airborne transition; there is
no time-based auto-resume, so a pause set on the ground never starts a
file on the ground. A pause set in flight lasts until the next takeoff.
Any landing reported while paused is discarded before the next file is
opened, so it can't close that file right away.

`status.airborne` still reports raw flight state for the web UI's info
display, but it's informational only — every actual gate uses
`logging_active`. The one exception is web-UI side: "Upload & install"
(STM32) stops logging by itself (`stopLoggingForUpdate()`,
`web_server.cpp`) — fresh `/status`, confirm dialog, `/logging/stop`, then
wait up to 15s for `loggingActive` to drop — but only while not
`airborne`, so an update can't cut a flight log and reboot the sensor
mid-flight by accident; a manual stop still works then. Once
`UPLOAD_BEGIN` succeeds, the upload holds the FatFs lock, so logging
can't restart until the STM32 reboots into the update.

## Log file download (STM32 -> ESP32)

`*.lrsx` log files are written hourly, roughly 25MB/hour — a 10-hour
flight is a plausible ~250MB file. The ESP32 cannot buffer a whole file:
downloads stream through RAM only, straight from SPI into the outgoing
HTTP response.

**Double buffering, both sides**: STM32 side, a dedicated `RestrictedTask`
(`download_prefetch_runnable`) owns the download `FIL` exclusively and
reads ahead into a two-slot double buffer — the SD read for chunk N+1
overlaps with the SPI send of chunk N, and each slot's CRC32 is
precomputed off the critical path. Only strictly sequential chunk
requests (plus an immediate retry of the just-delivered chunk, served
from a one-chunk cache) are served — a request for anything else gets
`WLAN_NACK_OUT_OF_SEQUENCE`. ESP32 side mirrors the pattern:
`downloadChunk()` requests chunks, `handleFileDownload()` streams each
into the chunked HTTP response as it arrives.

`web_server.cpp`'s `resyncDownloadSession()` handles an out-of-sequence
NACK by starting a fresh STM32-side session and re-requesting every chunk
already delivered to walk the STM32's cursor back up to the failed one,
bounded to `WLAN_LINK_DOWNLOAD_MAX_RESYNCS` (3) resyncs per download.

## Log file management (list, delete)

* `LIST_REQUEST`/`DATA` enumerates the `logger/` directory
  (`f_opendir`/`f_readdir`, filtering `*.lrsx`), one entry per round trip;
  the continuation index pages a large directory across multiple round
  trips. `handle_list_request()` caches the open `DIR` across requests
  when one continues sequentially right after the previous one — O(1)
  FatFs work per request. `WLAN_LINK_MAX_LISTED_FILES` (10000) bounds the
  loop as a safety net; if hit, the `/files` response carries an
  `X-Files-Truncated: true` header and the web UI shows a "more files
  than can be listed" banner.
* `DELETE_REQUEST` calls `f_unlink()`. Gated on flight state.

## SD card format

* `FORMAT_REQUEST` carries a confirmation token the ESP32 only sends after
  the web UI's own "are you sure" dialog. NACK `0x08` if the token doesn't
  match.
* After a successful format, the handler immediately `f_mkdir("logger")`
  — without it the logger task never starts writing `.lrsx` files.
* Gated on flight state, same as delete.

## SD card presence

`uSD_handler_runnable()` tracks whether a card is mounted, surfaced in
`STATUS_REQUEST` so the web UI can show "please insert an SD card"
instead of every request failing individually. Removing the card is
detected by polling `BSP_PlatformIsDetected()` in the "wait for airborne"
loop (grounded state, the only time `wlan_link_handler_task` can reach
the card anyway); detecting removal there resets the flag, unmounts, and
restarts the mount state machine so a later re-insertion is picked up
cleanly. That restart must run privileged (`HAL_SD_DeInit()`/`HAL_SD_Init()`
touch the NVIC) — the removal path used to jump there unprivileged, which
faulted, suspended `uSD_handler_task` and (via the crash-dump handover in
`wlan_link_handler_runnable()`) also parked the WLAN link until a reset.
A crash of `uSD_handler_task` itself now also forces a WWDG reset, since
nobody else would write the dump and reset.

`STATUS_REQUEST`'s response also carries `sd_free_bytes`/`sd_total_bytes`
(both `uint64_t`, so a card past 4GB doesn't overflow) via `f_getfree()`,
attempted only when a card is present **and** `logging_active` is false
(that lock is held for the whole logging session, so trying while it's
true would just block and fail). Both fields are 0 whenever they weren't
queried — the web UI shows a plain "present" then, rather than a
misleading "0% free".

## SD card full

A full card used to make the log writes fail mid-flight, ending in a reset
loop that left 0-byte `*.lrsx` and crash-dump files behind. Before opening
a new `*.lrsx` (and before the EEPROM dump that precedes it),
`uSD_handler_task` now checks `f_getfree()` against
`LOGGING_MIN_FREE_BYTES` (5 MB, `uSD_handler.h`). Below that, no file is
created, `logging_stopped_sd_full` is set and the check is repeated every
~10 s while the start condition holds. The flag is cleared by the next
successful check, a card swap, a WLAN format, or a WLAN delete that brings
free space back above the limit.

`STATUS_REQUEST` reports the flag as `logging_stopped_sd_full`, the last
byte of `wlan_link_status_payload_t`; the web UI shows a red banner and
"stopped - SD card full" in the Logging section. The ESP32 accepts the
shorter payload of an older STM32 build (flag reads 0), but an older ESP32
build rejects the longer one and shows "STM32 unreachable" — update the
ESP32 first (its self-update doesn't depend on the STM32 link).

Only the start of a new log file is guarded; a card that fills up during a
flight still hits the existing write-failure path.

## Firmware version reporting

`STATUS_REQUEST`'s response carries `stm32_git_tag_info` - the STM32's
`GIT_TAG_INFO` (`git describe --always --dirty --tags`, e.g.
`"0.7.6-150-ge720e17"`), generated at commit time by the STM32 project's
git hook into `Core/Inc/git-commit-version.h`. The ESP32 has its own,
analogous `GIT_TAG_INFO` (same format, own repo-wide `git describe`),
generated at *build* time instead: `sw_esp32/scripts/create-git-info-header.py`
writes `wlan_link/git-commit-version.h` (gitignored, like the STM32 one),
called automatically by `scripts/build_firmware.py` before compiling.
Both versions are shown in the web UI's "Info" section.

## ESP32 web UI

Single-page layout: an Info section (STM32/ESP32 firmware versions,
airborne state — informational only); status banner (SD-card/
logging-active, from periodic `STATUS_REQUEST` polling); a WiFi client
mode section (see below); a Logging section (Stop/Resume buttons, see
"Logging pause"); firmware update section (STM32 `.bin`, gated on
`logging_active`, and a separate ESP32-WiFi-module update section,
`/update_esp32`, Arduino `Update` library, no relaying to the STM32,
gated only on "not airborne" since it never touches the SD card), both
grouped under one "Larus Sensor" device group in anticipation of other
CAN-connected Larus devices eventually joining the same update mechanism;
log files section (list sorted by modification date descending, with
Download/Delete/Download-all, "Format flash storage" with its own
confirmation). The page says "flash storage" rather than "SD card":
future hardware may have a soldered flash chip instead of the card.

### Android: web UI not reachable after an automatic connection

(see #266) An Android phone that has the sensor's access point saved with
"connect automatically" joins it on its own when the sensor powers up -
but `http://192.168.4.1` and `http://larus.local` then don't load while
the phone also has mobile data.

Cause: after joining a WiFi network, Android checks whether it reaches the
internet (an HTTP request to a Google connectivity-check URL). The access
point has no internet, and the ESP32 runs no DNS server, so the check
fails and Android marks the network "no internet". It stays connected,
but keeps mobile data as the default network, and the browser sends the
request for `192.168.4.1` there. Apps connecting to the NMEA TCP bridge
are affected the same way, unless they bind to the WiFi network
themselves. When the user selects the network manually instead, Android
asks whether to stay connected without internet and then routes traffic
over the WiFi network - which is why reconnecting by hand works.

What helps (any one of them):

- Disconnect from `Larus_xxxx` and connect to it again manually; confirm
  "stay connected" if Android asks about the missing internet access.
- Turn off "connect automatically" for `Larus_xxxx` in Android's WiFi
  settings and always connect manually.
- Switch off mobile data while using the web UI.

Behaviour differs between Android versions. Tested on Android 12 (Pixel
3a): after the first failed internet check, Android marks the network as
permanently without internet (`NETWORK_SELECTION_DISABLED_NO_INTERNET_PERMANENT`
in `dumpsys wifi`) and never joins it automatically again - not even after
confirming "stay connected" with "don't ask again". There it has to be
selected manually every time. In #266 (Android 17) the phone does join
automatically, but doesn't use the network. In both cases, apps such as
XCSoar on the NMEA TCP bridge (port 8880) receive data after "stay
connected" was confirmed, or with mobile data switched off.

`http://larus.local` additionally needs mDNS (`.local`) support on the
phone, which not every Android version/browser has - `http://192.168.4.1`
always works once the WiFi network is used.

## Microphone levels

Test page `/audio` of the web UI for the microphone/ENL prototype
(documentation/microphone_ENL.md), linked from the debug page. It polls `/microphone` (JSON) every
250 ms; each poll is one `MICROPHONE_REQUEST`, answered with the latest
250 ms record (`wlan_link_microphone_payload_t`: ENL, status, ENL band,
broadband, peak and third-octave band levels). `available` is 0 when the firmware has
no microphone (`RUN_MICROPHONE` 0) or no record yet; `state` tells which
(0 not built, 1 detecting, 2 present, 3 none detected at start-up, see
documentation/microphone_ENL.md); `record_count` tells
a new record from a repeated one. An older STM32 build NACKs the frame
(`NOT_IMPLEMENTED`), which the page reports as "no microphone support".

## CAN bridge

WiFi clients see all CAN traffic and can send frames, e.g. with
python-can (`interface="slcan", channel="socket://192.168.4.1:3333"`) or
as a SocketCAN interface, so `sw_tools/can_sw_update` (`larus-fu`) can
run over it. `192.168.4.1` is the sensor's own access point; in WiFi
client mode use the IP shown in the web UI's Info table.

Reading the bus on Linux as `can0` (`socat`, `can-utils`):

```bash
# clean up an earlier session, its can0 hangs on a dead connection
sudo pkill slcand
pkill socat
sleep 1

socat pty,link=/tmp/ttyLarus,raw,echo=0 tcp:192.168.4.1:3333 &
# wait for the pty link, stop waiting if socat ended (no connection)
while [ ! -e /tmp/ttyLarus ] && kill -0 $! 2>/dev/null; do sleep 0.1; done
# slcand puts /dev/ in front of a path outside /dev, so pass the pty itself
sudo slcand -o -c -s8 $(readlink -f /tmp/ttyLarus) can0
sudo ip link set can0 up
candump -t a can0          # cansend can0 123#112233 sends a frame
```

Only 11-bit IDs, no RTR frames. 29-bit frames on the bus are dropped by
the STM32 CAN filter and never reach the bridge.

* **ESP32** (`can_bridge.cpp`): SLCAN (Lawicel ASCII) TCP server on port
  3333, up to 2 clients. Only the bus's own 1 Mbit/s is accepted (`S8`);
  29-bit and RTR frames are refused. While a client is connected it sends
  `CAN_EXCHANGE` every 10 ms, right away when frames are waiting to be
  sent or the STM32 reports more captured frames. Sending is refused only
  for a client opened with `L` (listen only). Output to each client goes
  through its own 16 KB buffer (heap) to ride out WiFi stalls; when it is
  full, received frames are dropped, the connection stays. 512 bytes of
  it are kept for command replies; a client that doesn't read while it
  keeps sending fills those too and is dropped. A client is also dropped
  on a socket error or after 5 s without taking any data. Each drop is
  logged on the serial console (`CAN bridge: client dropped, ...`).
* **STM32** (`CAN_bridge.cpp`): captures every frame received
  (`CAN_RX_task`) and every frame `CAN_send()` put on the bus, marked
  `WLAN_LINK_CAN_FLAG_TX`, timestamped with the 1 ms tick, into a queue
  of 128 frames - allocated on the first `CAN_EXCHANGE`, so the bridge
  costs no heap unless used. Lost frames are counted (`dropped`).
  Capturing stops 2 s after the last `CAN_EXCHANGE`; while stopped, the
  hooks only check a flag.
* **Sending** goes through `CAN_driver.send()`, not `CAN_send()`, so a
  client's frames aren't echoed back (SocketCAN echoes locally already;
  other clients don't see them). Each frame waits until all three
  transmit mailboxes are empty: bxCAN sends pending mailboxes by ID and
  equal IDs by mailbox number, which would reorder a sequence of frames
  with one ID, like a `can_sw_update` block. Refused: beyond the token bucket (burst 128, one
  `can_sw_update` block is 75 frames; 2000 frames/s), invalid ID/DLC,
  and when the mailboxes don't empty within 10 ms (no ACK, bus off).
  After the first refused frame the rest of the request is refused too -
  a gap in a sequence is worse than a shorter one. The response reports
  sent/refused counts and the reason. The ESP32 puts frames refused for
  the rate limit back into its send queue and sends them again 10 ms later
  (they never reached the CAN controller). It stops reading from the
  client while its send queue (160 frames) is full, so TCP flow control
  slows the sender down: SLCAN error replies don't help, slcand ignores
  them, and a refused frame would be lost silently.
* **Retries**: the ESP32 retries a failed exchange with the same
  sequence number. The STM32 answers a retry (same sequence number and
  request CRC) from the response still in `tx_frame_buffer`, so frames
  aren't sent twice and captured frames of a lost response aren't lost.
  If all retries fail the ESP32 drops the frames it tried to send.
  The cache is kept after the 2 s capture timeout, because a retry after a
  lost response comes only after the ESP32's 3 s response timeout. A
  restarted ESP32 starts at a random sequence number, so it does not hit
  the cached response of its previous session.

An older STM32 build NACKs `CAN_EXCHANGE`; the ESP32 then retries once
a second and clients see no frames.

## Debug page

`http://larus.local/debug` (linked as "Debug data" from the Info table
of the main page; below the file list it links the microphone page
`/audio` under "Audio levels")
lists every file in the root directory of the SD card: crash and reboot
reports (`*.CRASHDUMP`, `*.REBOOT`, `*.fNN`, trace `*.bin`), the
configuration file and
firmware images. Folders are skipped. Each file can be downloaded or
deleted, and there is "Download all" and "Delete all". It uses `/files`,
`/files/download` and `/files/delete` with `root=1`, which the ESP32 maps
to `ROOT_LIST_REQUEST`, `ROOT_DOWNLOAD_BEGIN` and `ROOT_DELETE_REQUEST`.
These take plain file names only (no `/`); names longer than the 47
characters of the wire format are not listed. Like the log files, the
page needs logging stopped. An older STM32 build NACKs the new frames, and
the page reports that the listing failed.

## WiFi client mode

`wifi_config.{h,cpp}`: lets the sensor join an existing WiFi network as a
client instead of only running its own access point - persisted in NVS
(`Preferences`), configured via the web UI's "WiFi client mode" section
(`POST /wifi/config`, `ssid`+`password` form fields; an empty `ssid`
disables it - "Forget network" in the UI). Both `setupWifi()` and the
periodic background retry in `handleWifiLoop()` bring the access point up
*first* and only hand over to the client connection once it actually
succeeds - `WiFi.mode(WIFI_AP_STA)` during the connection attempt keeps
serving any already-connected access point clients throughout, rather
than dropping them for the ultimately uncertain duration of a join
attempt. Falls back to (or stays on) the access point if the configured
network can't be reached at boot, is lost later for more than
`STA_LOST_GRACE_MS` (10s), or a background retry attempt
(`STA_RETRY_INTERVAL_MS`, 60s) times out (`STA_RETRY_CONNECT_TIMEOUT_MS`,
8s). Once connected as a client, the web UI and the NMEA TCP bridge move
to whatever IP that network assigns (`/status`'s `wifi.ip`) - no longer
the fixed `192.168.4.1`.

The web UI is also reachable as `http://larus.local`, on either the
access point or a joined client network - an mDNS responder
(`restartMdns()`, `wifi_config.cpp`) is (re)started on every AP<->STA
transition, since the underlying network interface changes and a
responder bound to the old one stops working. On a network shared by
several sensors, only one can hold that name at a time - client OS
support for mDNS (`.local` resolution) varies.

As a client, the sensor sends the AP SSID with `-` for `_` as its DHCP
hostname (`Larus_8948` -> `Larus-8948`, `setupWifi()`), so the router's
device list names each sensor the way its WiFi label does, instead of
the ESP32 core's default `esp32-<MAC>`.

### WiFi to Bluetooth handover

Restores the pre-WLAN-link default of Bluetooth for NMEA: in access point
mode, once `WiFi.softAPgetStationNum()` has been 0 for 5 minutes
(`AP_IDLE_TO_BLUETOOTH_MS`, `wifi_config.cpp`; counted from boot or from
the last station leaving), WiFi is switched off (`WIFI_OFF`, mode
`WIFI_CONFIG_MODE_OFF`) and the UART bridge continues over Bluetooth
Classic SPP (`BluetoothSerial`, `uart_bridge.cpp`), advertised under the
AP SSID. Any associated station keeps WiFi alive, whether or not it talks
to the web server or the TCP bridges. Never applies while joined to a
client network. Final until restart: no background client-network
retries while Bluetooth is active. The periodic retry of a
configured-but-absent client network deliberately doesn't reset the idle
timer.

A failed Bluetooth start is retried every 30 s. UART -> Bluetooth data
goes through a ring buffer drained by its own task (`btTxTask`, both
statically allocated, so they can't fail to be created), so a
peer that stops reading only loses Bluetooth data and never delays the
RS232 echo.

Optional "Keep WiFi on" (web UI "Bluetooth" section, `POST
/wifi/always_on`, `enabled` = 0/1, persisted in NVS as `wifialwayson`,
default off, applied immediately without a restart) disables the
handover.

Bluetooth data paths match the old sketch: received data goes to the
RS232 and STM32 UARTs (not the debug console), data from every UART goes
to the Bluetooth client. This replaces the former optional "Access point
auto-off" (radio off after the same idle time; `apautooff` NVS key is now
ignored).

Size: with `BluetoothSerial` the app is ~1.77 MB of the 1.9 MB
`min_spiffs` OTA slot (esp32 core 3.3.12). `BluetoothSerial` is deprecated
in the esp32 core and won't be enabled by default from core 4.0.

## AP identity: SSID and password

* SSID: `"Larus_<uid>"`, `<uid>` = the last two bytes of the chip's MAC
  as 4 hex digits (e.g. MAC `A0:B7:65:12:34:56` -> `Larus_3456`).
  `ESP.getEfuseMac()` packs MAC byte 0 into the least significant byte of
  its `uint64_t`, so the low 16 bits are the first two bytes of the
  Espressif OUI - an earlier version used those, giving every chip with
  the same OUI the same SSID (e.g. `Larus_B7A0` for `A0:B7:65`). A few
  collisions remain possible with 16 bits, but are rare.
* Password: a random 80-bit value from the ESP32's hardware RNG
  (`esp_random()`), Crockford base32-encoded, generated once on first boot
  and persisted in NVS (`ap_identity.cpp`, namespace `apident`) — printed
  over serial on every boot from then on. Deliberately not derived from
  the chip's MAC, since the AP's BSSID (a fixed, publicly documented
  offset from the same MAC) is broadcast in the clear in every beacon
  frame — a per-device random secret with no relationship to anything
  broadcast over the air avoids leaking anything through the SSID/password
  themselves. `sw_esp32/scripts/generate_ap_label.py` renders a printable
  QR-code label from the SSID/password the firmware itself printed over
  serial at boot.

## FatFs thread-safety

`_FS_REENTRANT` is `0` (`ffconf.h`) — not safe for concurrent access, and
both `uSD_handler_task` (flight logging) and `wlan_link_handler_task`
(upload/download/delete/format) need it. Resolved with two measures:

* `uSD_handler_task` only actively logs while airborne and not paused
  (see "Logging pause"), freeing the SD card for `wlan_link_handler_task`
  the rest of the time. `fatfs_lock()`ed for the whole logging session,
  not just per-write.
* A shared FatFs access layer (`Communication/fatfs_access.{h,cpp}`) owns
  the lock privately and is the only way to reach FatFs:
  `fatfs_lock()`/`fatfs_unlock()` (unbounded wait for `uSD_handler_task`;
  500ms timeout -> `WLAN_NACK_SD_CARD_BUSY` for `wlan_link_handler_task`,
  held for a whole session, not per-chunk).
* Crash dumps: `write_crash_dump()` no longer touches the SD card. It saves
  the crash information (cause, task, registers, state) in NoInit CCM RAM
  (`noinit_crash_report`, `STM32F407VGTX_FLASH.ld`) and resets at once. A
  WLAN session holds the FatFs lock for its whole duration, and writing
  the dump next to it left empty `*.RESET`/`*.CRASHDUMP` files. After the
  warm reset, `uSD_handler_task` writes the files right after mounting the
  card (`write_pending_crash_report()`), together with the trace buffer
  `myTraceBuffer`, which lives in the same NoInit section. Tracing stays
  stopped from the crash until then and restarts afterwards. A report
  carries a firmware ID and a checksum, so random RAM content after a power-on
  reset or a report from another firmware build is ignored.
  The files are named after the GNSS time of the crash. Without a fix
  (a crash shortly after a reset) the time is estimated from the previous
  report plus the uptime, and the report says so (`Time:` line); with no
  previous report it is `000000_000000`. A later report with the same time
  overwrites the earlier one.
  Intentional resets (firmware update via WLAN or from the SD card, SD
  card inserted, CAN reset command) go through `reset_by_watchdog()` or set
  `user_reset_reason` and are written as `*.REBOOT` with a `Reboot:` line
  naming the reason. `*.CRASHDUMP` is only written for a real fault
  (exception, failed assertion, watchdog timeout). Firmware before this
  change named intentional resets `*.CRASHDUMP` and crashes `*.RESET`.
  A firmware update writes its `*.REBOOT` (text only, no trace) before
  the reset, as the report in RAM is dropped by the new firmware (other
  firmware ID). The WLAN path writes it through `upload.file`: a `FIL` on
  the WLAN task stack would be in CCM RAM, which the SD DMA cannot read
  (the write hung for 30 s and left an empty file). A report that still waits for the SD card is not
  overwritten by a later reset: after a crash without a card, the reset
  on inserting it keeps the crash report.
  The report is saved in RAM right where the fault is detected: in the
  exception handler, the watchdog early-wakeup interrupt and `ASSERT()`
  (`secure_crash_report()`, some 20-30 us). So it survives the reset even
  if no task runs any more, e.g. after a fault in `uSD_handler_task`, with
  `uSD_handler_task` blocked or with the scheduler suspended. These paths
  call no MPU-wrapped FreeRTOS API: raising the privilege by SVC is not
  allowed in a HardFault. Interrupted data (state vector, observations)
  may be half updated. Not covered: a hang in an ISR or with interrupts
  masked (the WWDG interrupt has the lowest priority, so it never runs),
  a lockup, power loss.
  Each boot that starts writing a report counts an attempt in the report.
  If writing crashes or hangs the system, the next boot tries again, at
  most twice; then the report is dropped instead of looping through resets.

### SD card driver

`HAL_SD_ReadBlocks_DMA()` starts the DMA and the data path, sends the read
command and then polls for its response flag. If the calling task is
preempted for longer than the data transfer (about 1 ms for a 4 KB chunk),
the DMA completion interrupt runs first: it sends CMD12 and clears all
command flags, and the HAL polls on for up to `SDIO_CMDTIMEOUT` (5 s) at
the task's priority. With the download prefetch or WLAN task (above the
watchdog task) this starved the watchdog and reset the sensor, during long
downloads and, as the ESP32 retried, in a reset loop. Higher-priority
tasks such as the microphone task made the preemption more likely.
`bsp_driver_sd.c` therefore suspends the scheduler for the command phase
of a read (typically 20-50 us, interrupts stay enabled; the worst case is
in the comment there). Writes need no lock: `HAL_SD_WriteBlocks_DMA()`
reads the command response before it starts the DMA.

**Simplifying assumption**: the SD card stays inserted for the whole
session — `wlan_link_handler_task` degrades reasonably if not (checks
`sd_card_mounted`, `WLAN_NACK_NO_SD_CARD`), but a mid-session unmount
during an in-progress upload/format isn't specifically designed or tested.
