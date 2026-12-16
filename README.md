# esp32-ntp: a GPS Stratum 1 NTP server and PTP grandmaster on a bare ESP32

An ESP32, a GPS module with a PPS output and a WIZnet W5500, serving Stratum 1 NTP over
Ethernet and, if switched on, PTP as a grandmaster. The firmware is bare metal: no ESP-IDF,
no RTOS and no interrupts in the application, only one polling loop running from internal
RAM. Every timestamp it serves is a hardware capture.

The earlier ESP-IDF firmware, with its settings page, Wi-Fi and ESP32-S3 support, is on the
[`legacy` branch](https://github.com/dniminenn/esp32-ntp/tree/legacy). This one does less
and keeps better time.

**Writeup of the original build:** [Building a GPS stratum 1 NTP server on an ESP32](https://dnim.dev/blog/esp32-stratum-1-ntp)

**Side project:** [esp32p4-ptp](https://github.com/dniminenn/esp32p4-ptp), a test of the same
idea on the ESP32-P4, whose Ethernet MAC has its own IEEE 1588 clock that stamps every frame.
It is not a one-to-one port. Measured side by side by the same observer, this ESP32 with its
MCPWM capture was just as tight (10 ns scatter of one-minute means, against 15 ns), for less
money.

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
- **Updates over the network**, into a second slot that the bootloader tries once and
  gives up if the new image does not start (see [Updating](#updating-over-the-network)).
- **Measures other NTP servers** against its own clock, optional, with the same hardware
  timestamps (see [Measuring other servers](#measuring-other-servers)).
- A request that did not get a hardware receive stamp gets no answer rather than a worse one.

It has no settings page, no DHCP and no Wi-Fi. The address, pins, calibration and time zone
are compiled in; see [Configuration](#configuration).

## Accuracy

Measured over 15 hours, one request a second, by three NTP clients that stamp in hardware
and each have their own GPS reference, using interleaved mode:

| Observer | Mean offset | Scatter of one-minute means | 95% of minutes within | Range |
|---|---|---|---|---|
| Intel i226, one switch away | +11 ns | 11 ns | 21 ns of the mean | -29 to +47 ns |
| Intel i210 with a NEO-M9N | -10 ns | 15 ns | 31 ns of the mean | -58 to +57 ns |
| BeagleBone Black running [bbb-pps-pru](https://github.com/dniminenn/bbb-pps-pru) | +5 ns | 24 ns | 48 ns of the mean | -76 to +87 ns |

Over the same hours the first two observers read each other with 14 ns of scatter, and the
third read them with 19 and 24 ns, as much as it read this clock with, so the clock is
about as steady as they can resolve. Hour by hour the first observer's scatter ran from 6
to 12 ns.

- **Stability.** The error does not build up. The Allan deviation of the first observer's
  minute means, the observer's own noise included, falls from 1.5e-10 at one minute to
  1.6e-11 at 16 minutes, 4.6e-12 at one hour and 1.2e-12 at four hours.
- **Basic mode.** The second observer also asked in basic mode: -10 ns, 31 ns of scatter,
  -120 to +90 ns. The firmware scores each predicted transmit time against the measured
  one: over 167,000 sends the error was 94 ns RMS and never outside -213 to +225 ns.
- **The pulse fit** left a residual of 6.8 ns RMS at the median, 2.9 to 9.2 ns, over
  54,000 pulses with none rejected.
- **Requests.** 167,000 arrived. 86 of them, one in 2,000, got no hardware receive stamp
  and so no answer.
- **Conditions.** An unheated building cooling from 2.5 C to 0.5 C.

What those numbers do and do not mean:

- The mean was calibrated against these same observers on this network (`CAL_RX_NS` and
  `CAL_TX_NS` in `config.h` are the W5500's receive and transmit latency). Another switch or
  cable needs its own calibration; the scatter does not depend on it.
- A client sees this only with hardware timestamping and interleaved mode. A basic-mode
  reply carries a predicted transmit time, and a client stamping in software adds
  microseconds of its own.
- Samples that queue behind other traffic arrive late by microseconds. Their round-trip
  delay grows by twice the offset error, so a client that filters on delay drops them.
- The clock is a fit of the last 32 pulses that bends with a crystal whose rate is moving.
  A straight line trails such a crystal: in an unheated building, 2.5 C of warming in ten
  minutes moved the crystal 5.6 parts in 1e9 each second, and for those minutes the served
  time was 0.5 us behind, as two other GPS clocks saw it. That was before the fit could
  bend. Since then the crystal has moved 3.5 parts in 1e9 each second for
  over a minute, 0.3 parts in 1e6 in all, where a line would have trailed by 0.3 us. The
  three observers' one-minute readings moved by 20 to 40 ns for one minute. In the seconds
  the move began, single exchanges were up to 0.4 us off.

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
| GPS RX from ESP32 TX | 17 | | | |

The GPS must send RMC sentences at 9600 baud. The DS3231 and the display are optional.
The wire to the GPS's RX is optional too: over it the clock asks a u-blox receiver how far
off each pulse is (UBX-TIM-TP) and corrects for it. Without it, or with a receiver that does
not answer, the pulses are taken as they come.

## Build and flash

The build needs the `xtensa-esp32-elf` compiler and `esptool` and nothing else. `make` uses
the ones under `~/.espressif` if ESP-IDF is installed, otherwise the ones on `PATH`;
override `TC`, `ESPTOOL` and `PORT` if yours are elsewhere.

```bash
make          # build/bare.bin
make test     # host tests, needs only cc
make flash    # over the serial port: the first slot, at 0x10000
make update HOST=192.168.1.123    # over the network
```

A board is prepared once over the serial port. That writes a bootloader and a partition
table with two firmware slots:

```bash
(cd boot && idf.py bootloader)    # needs ESP-IDF; only the bootloader is taken from it
make flash-first
```

The bootloader is ESP-IDF's own, built with app rollback: without that a new image is
not tried but simply taken. [`tools/parttable.py`](tools/parttable.py) writes the table.
`make flash` afterwards writes the first slot and clears the choice of slot, so the board
starts what was just written.

The learned holdover table lives in the last two 4 KB sectors of the flash (from
`0x1FE000`), in a partition of its own. A board that ran this firmware with the single
application partition keeps its table through `make flash-first`.

## Updating over the network

With `CFG_UPDATE_KEY` set, the statistics port takes a new image:

```bash
python3 tools/update.py 192.168.1.123 push build/bare.bin
```

- The image goes into the slot that is not running, while the clock keeps serving time.
  It is then read back and compared with a SHA-256 that only the holder of the key can
  announce: every command carries an HMAC over a challenge the board hands out once.
- The board restarts into the new slot. The bootloader marks it as on trial; the tool
  waits for the clock to be valid and confirms it.
- An image that is not confirmed is given up at the next restart, whatever caused it. One
  that hangs is restarted by the watchdog after nine seconds, and the bootloader returns
  to the old slot. An image that arrives damaged, or a power cut during the transfer,
  leaves the running slot selected.
- While an image is on trial the board takes no other, so the slot to return to is never
  overwritten.

The firmware runs from RAM, so it writes the flash it was loaded from without stopping.
Measured on the board: 66 KB written, checked and started in five seconds; an image made
to hang at start was given up and the old one serving again 13 seconds after the push.

`update.py HOST status` shows the slot and whether it is confirmed; `restart` restarts
the board, which is also how an image on trial is refused.

## Configuration

Settings are in [`config.h`](config.h); change them and rebuild.

- `CFG_IP` and `CFG_MAC`: the clock's address. Define them in a `config.local.h` beside
  `config.h`, which git ignores, to keep a board's own values out of the repository.
  Replies go back to the Ethernet address a request came from, so there is no netmask or
  gateway to set.
- `CFG_UPDATE_KEY`: 64 hex digits, in `config.local.h`. Whoever holds it can replace the
  firmware over the network; without it the board takes no image that way.
- `CFG_PROBES`: up to four NTP servers on the same network to measure.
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

## Measuring other servers

With `CFG_PROBES` set the clock is also an NTP client of the servers listed. It sends each
one request a second, stamps both ends of the exchange with the capture unit and scores
it against its own time, in interleaved mode when the server offers it. Nothing it
measures steers the clock, and while it has no GPS it asks nothing.

Page `o` of the statistics port holds the last exchanges of each server, one line for
each second: `<server> <seq> <status> <mode> <offset_ns> <delay_ns> <stratum> <leap>
<precision> <root_delay> <root_disp> <refid>`. A collector that misses a few polls loses
nothing.

Building with `make EXTRA=-DDEBUG_CMDS=1` adds commands on the same port that change the
running clock (calibration, ignoring GPS for a holdover test). Leave it out of a clock in
service.

## License

Unlicense. See [LICENSE](LICENSE).
