# esp32-ntp: a GPS Stratum 1 NTP server and PTP grandmaster on a bare ESP32

An ESP32, a GPS module with a PPS output and a WIZnet W5500, serving Stratum 1 NTP over
Ethernet and, if switched on, PTP as a grandmaster. The firmware is bare metal: no ESP-IDF,
no RTOS and no interrupts in the application, only one polling loop running from internal
RAM. Every timestamp it serves is a hardware capture.

The earlier ESP-IDF firmware, with its settings page, Wi-Fi and ESP32-S3 support, is on the
[`legacy` branch](https://github.com/dniminenn/esp32-ntp/tree/legacy). This one does less
and keeps better time.

**Writeup of the original build:** [Building a GPS stratum 1 NTP server on an ESP32](https://dnim.dev/blog/esp32-stratum-1-ntp)

## What it does

- **NTP**, Stratum 1 from GPS and PPS, with interleaved mode (RFC 9769).
- **PTP grandmaster**, optional: IEEE 1588 over UDP, two-step, on the same hardware
  timestamps (see [PTP](#ptp)).
- **Hardware timestamps both ways.** The MCPWM capture unit stamps the PPS edge and the
  W5500 interrupt edge at 80 MHz (12.5 ns). Replies leave at a planned tick, and the
  measured time of each one is what an interleaved client receives next.
- **Holdover** on a DS3231's 32 kHz output, with a model of how that chip really behaves
  (see [Holdover](#holdover)), learned while GPS is present and kept in flash.
- **Wall clock** on four MAX7219 8x8 matrices, local time with a daylight-saving rule.
- **Statistics** over UDP, and a small exporter that turns them into Prometheus metrics.
- A request that did not get a hardware receive stamp gets no answer rather than a worse one.

It has no settings page, no DHCP and no Wi-Fi. The address, pins, calibration and time zone
are compiled in; see [Configuration](#configuration).

## Accuracy

Measured over a 6.8 hour run by two NTP clients with NIC hardware timestamping, each with
its own GPS reference, using interleaved mode:

| Observer | Mean offset | Scatter of one-minute means | Range |
|---|---|---|---|
| Intel i226, one switch away | +0.5 ns | 11 ns | -30 to +42 ns |
| Intel i210 with a NEO-M9N | -6.6 ns | 16 ns | -55 to +42 ns |

Over the same hours the two observers read each other with 14 ns of scatter, so the clock is
about as steady as they can resolve.

What those numbers do and do not mean:

- The mean was calibrated against these same observers on this network (`CAL_RX_NS` and
  `CAL_TX_NS` in `config.h` are the W5500's receive and transmit latency). Another switch or
  cable needs its own calibration; the scatter does not depend on it.
- A client sees this only with hardware timestamping and interleaved mode. A basic-mode
  reply carries a predicted transmit time, good to about 100 ns, and a client stamping in
  software adds microseconds of its own.
- Samples that queue behind other traffic arrive late by microseconds. Their round-trip
  delay grows by twice the offset error, so a client that filters on delay drops them.

## The timed send

A reply is written into the W5500 whole, already carrying the transmit time it is about to
have, and only then told to go. The command that sends it is issued on a chosen CPU cycle by
[`fire.S`](fire.S), the one part of the firmware that has to be assembly.

- The CPU runs at 80 MHz, the clock the capture counter runs on, so a CPU cycle is a
  capture tick.
- `fire_at` waits in a zero-overhead loop of one-cycle instructions and then starts the SPI
  transfer. The write lands the same number of cycles after its target however early or late
  the routine was entered. A wait loop in C takes several cycles a pass, and how many
  depends on the compiler.
- The target is always on the same phase of the SPI clock divider, and chip select is
  released on a fixed cycle as well.
- Nothing can get in between, because the application has no interrupts.

On the clock in service the write has landed 12 cycles after its target on every send, with
no target missed (`fire_skew_min`, `fire_skew_max` and `fire_miss` on the statistics page).
What is left of the uncertainty in a predicted transmit time comes after the command, in the
W5500. Each send is timed by its SENDOK interrupt, and that delay is learned for the next
prediction.

The other two assembly files, `start.S` and `vectors.S`, are the startup code and exception
vectors that ESP-IDF would otherwise supply. They do not touch timekeeping.

## PTP

Off by default. With `CFG_PTP_DOMAIN` set to a domain number, the clock is also a PTP
grandmaster in that domain: IEEE 1588 over UDP/IPv4, two-step, end-to-end delay. It has
been checked against `ptp4l` with [`test/ptp_sim.c`](test/ptp_sim.c), which runs the same
message code on a Linux interface. In a first short run on the board, two `ptp4l` clients
with hardware timestamps each read it with 10 to 15 ns of scatter. Their means were about 20
and 45 ns from what the same hosts measured over NTP, in opposite directions, with only the
asymmetry below set and nothing calibrated for either path.

- Every second it sends a Sync, and a Follow_Up carrying the measured time that Sync left.
  A Sync whose departure could not be measured gets no Follow_Up. Every two seconds it
  sends an Announce: clock class 6 while locked to GPS, 7 in holdover. It sends nothing
  while it is not synchronised.
- A Delay_Req is answered, with its hardware receive time, only when it is sent to the
  clock's own address. Clients need hybrid mode for that (`hybrid_e2e 1` in `ptp4l`).
  The W5500 keeps filtering multicast, so other PTP traffic on the network never reaches
  the clock. The answer goes to the PTP group, as in plain end-to-end mode.
- Choose a domain no other grandmaster is in. A grandmaster locked to GPS wins the
  election in whatever domain it joins.
- PTP stamps the start of a frame in both directions, so an ordinary switch between the
  W5500's 100 Mb/s port and a faster client port makes the two directions unequal by the
  difference in frame time. For a 1 Gb/s client that is about 6.5 us, which a client reads
  as a 3.2 us offset unless it is told (`delayAsymmetry 3240` in `ptp4l`, which takes half
  the difference). NTP does not have this: it stamps the end of a received frame.

## Holdover

When the PPS stops, the clock coasts on the crystal, steered by a DS3231.

The DS3231 measures its temperature every 64 seconds and changes its tuning capacitance only
when the quarter-degree reading changes. Between changes its crystal drifts with temperature,
so its error against GPS is a sawtooth: about 0.15 ppm across each quarter degree near 6 C,
then a jump back. The firmware learns the error at both edges of every quarter degree, and
how much of a change in the crystal-to-DS3231 ratio belongs to the ESP32's crystal. In
holdover it tracks from the last GPS rate inside a step and takes a learned edge as a fresh
anchor whenever the reading crosses one.

- Two 10 minute tests with GPS ignored ended 0.2 us and 12.7 us off.
- Replaying one recorded night through the same code gave 15 us mean and 31 us worst after
  one hour, and 64 us mean and 183 us worst after four, with the edges already learned.
  Edges crossed for the first time during holdover cost several times that.
- Root dispersion grows by 0.15 ppm of the time coasted, or 0.5 ppm after a crossing whose
  edge was not yet learned.
- Holdover ends, and the clock stops claiming to be synchronised, after 72 hours or once the
  dispersion passes 10 ms. Without a DS3231 the limit is one hour.

Use a DS3231SN. The DS3231M's 32 kHz output is not temperature compensated; see
[DS3231 variants](https://github.com/dniminenn/esp32-ntp/blob/legacy/README.md#ds3231-variants-and-module-accuracy).

## Hardware

The original ESP32 only (WROOM-32 or DevKitC): the code drives its MCPWM capture unit and
SPI controllers by register. The GPS and W5500 connections are drawn in
[docs/esp32-ntp-wiring.svg](docs/esp32-ntp-wiring.svg); parts and prices are in the legacy
[bill of materials](https://github.com/dniminenn/esp32-ntp/blob/legacy/README.md#bill-of-materials).

| Signal | GPIO | | Signal | GPIO |
|---|---|---|---|---|
| W5500 SCLK | 32 | | GPS PPS | 19 |
| W5500 MOSI | 33 | | GPS TX to ESP32 RX | 16 |
| W5500 MISO | 35 | | DS3231 SDA | 21 |
| W5500 CS | 25 | | DS3231 SCL | 22 |
| W5500 RST | 26 | | DS3231 32K | 27 |
| W5500 INT | 34 | | MAX7219 CS / CLK / DIN | 5 / 18 / 23 |

The GPS must send RMC sentences at 9600 baud. The DS3231 and the display are optional.

## Build and flash

The build needs the `xtensa-esp32-elf` compiler and `esptool` and nothing else. `make` uses
the ones under `~/.espressif` if ESP-IDF is installed, otherwise the ones on `PATH`;
override `TC`, `ESPTOOL` and `PORT` if yours are elsewhere.

```bash
make          # build/bare.bin
make flash    # write it at 0x10000
make test     # host tests, needs only cc
```

`make flash` writes the application alone. The bootloader and partition table are the
legacy firmware's, so a blank board is flashed once from the `legacy` branch first:

```bash
git checkout legacy && make flash    # bootloader, partition table and the ESP-IDF firmware
git checkout main && make flash      # replace the application with this one
```

The learned holdover table lives in the last two 4 KB sectors of the application partition
(from `0x1FE000`), which the image never reaches.

## Configuration

Settings are in [`config.h`](config.h); change them and rebuild.

- `CFG_IP` and `CFG_MAC`: the clock's address. Define them in a `config.local.h` beside
  `config.h`, which git ignores, to keep a board's own values out of the repository.
  Replies go back to the Ethernet address a request came from, so there is no netmask or
  gateway to set.
- `CFG_PTP_DOMAIN`: the PTP domain, or -1 for no PTP; see [PTP](#ptp). `PTP_UTC_OFFSET`
  is TAI minus UTC and has to follow leap seconds by hand.
- `PIN_*`: wiring.
- `CAL_RX_NS`, `CAL_TX_NS`: W5500 latency, as above.
- `TZ_*`, `CFG_DISPLAY`: the wall clock's time zone and daylight-saving rule, or no display.

## Statistics and metrics

The clock answers a one-byte UDP datagram on port 9123 with lines of `key value` text:
`s` for the serving statistics, `t` for the clock, holdover, DS3231 and flash store.

[`exporter/ntpbare_exporter.py`](exporter/ntpbare_exporter.py) asks for both pages on each
scrape and serves them as Prometheus metrics, under `ntpbare_<key>` and under the legacy
firmware's metric names where there is an equivalent. A systemd unit is beside it.

Building with `make EXTRA=-DDEBUG_CMDS=1` adds commands on the same port that change the
running clock (calibration, ignoring GPS for a holdover test). Leave it out of a clock in
service.

## License

Unlicense. See [LICENSE](LICENSE).
