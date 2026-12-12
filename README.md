# ironsight

[![CI](https://github.com/divotmaker/ironsight/actions/workflows/ci.yml/badge.svg)](https://github.com/divotmaker/ironsight/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/ironsight.svg)](https://crates.io/crates/ironsight)
[![docs.rs](https://docs.rs/ironsight/badge.svg)](https://docs.rs/ironsight)

## Disclaimer

This project is not affiliated with or endorsed by FlightScope (Pty) Ltd.
FlightScope and Mevo are trademarks of their respective owner.

## Description

Client library for the FlightScope Mevo+ / Mevo Gen2 / Xi / X2 protocol. Two
non-blocking clients share the same `poll()` pattern:

- **`BinaryClient`** — binary radar protocol (TCP port 5100). Handles
  handshake, configuration, arming, keepalives, and shot detection.
- **`GvpClient`** — GVP camera protocol (TCP port 1258, `gvp` feature). Handles
  trigger, trajectory hints, and ball tracker results. Work in progress:
  unstable and outside the semver promise.
- **`driver::Mevo`** — a device driver for the
  [Flight Relay Protocol](https://github.com/flightrelay/spec) SDK's driver
  contract (`driver` feature): connect, configure, arm, reconnect and report
  shots as FRP messages. The `ironsight-frp` binary (`frp` feature) runs it as
  a launch monitor actor on an FRP bus over WebSocket.
- **`feed::FeedClient`** — the device camera's live video (MJPEG over HTTP,
  port 8080, `feed` feature): hands out each frame as JPEG bytes, for an app
  that shows the picture while the device is aimed.

Both clients are generic over any `Read + Write` stream. No async runtime or
heavyweight dependencies.

## Legal Basis — DMCA Section 1201(f)

This project is an exercise of the interoperability exception under
[17 U.S.C. § 1201(f)](https://www.law.cornell.edu/uscode/text/17/1201):

> (f) Reverse Engineering.—
>
> (1) Notwithstanding the provisions of subsection (a)(1)(A), a person who has
> lawfully obtained the right to use a copy of a computer program may
> circumvent a technological measure that effectively controls access to a
> particular portion of that program for the sole purpose of identifying and
> analyzing those elements of the program that are necessary to achieve
> interoperability of an independently created computer program with other
> programs, and that have not previously been readily made available to the
> person engaging in the circumvention, to the extent any such acts of
> identification and analysis do not constitute infringement under this title.
>
> (2) Notwithstanding the provisions of subsections (a)(2) and (b), a person
> may develop and employ technological means to circumvent a technological
> measure, or to circumvent protection afforded by a technological measure, in
> order to enable the identification and analysis described in paragraph (1),
> or for the purpose of enabling interoperability of an independently created
> computer program with other programs, if such means are necessary to achieve
> such interoperability, to the extent that doing so does not constitute
> infringement under this title.

The FlightScope Mevo+ uses a proprietary binary protocol over TCP to
communicate shot data (ball speed, launch angle, spin, club data, etc.) to
companion software. FlightScope does not publish this protocol or provide an
SDK for third-party integration. This project exists solely to enable
interoperability with third-party golf simulation software.

No FlightScope code is reproduced here; the protocol is described and
implemented in our own words and names. No access controls are circumvented —
the device operates as an open WiFi access point.

## Acceptable Use

This project exists solely to enable interoperability between the FlightScope
Mevo+ / Mevo Gen2 and third-party golf simulation software.

**It must not be used to:**

- Circumvent licensing or subscription requirements on FlightScope products
- Unlock paid features (ProPackage, Fusion Tracking, etc.) without purchase
- Bypass any access controls on FlightScope software or services

The sensor activation exchange (`0x90`/`0x89`) is documented only to the extent
needed for device communication. The encrypted licensing certificate is opaque
to this library and is not decoded, forged, or tampered with.

Issues or discussions proposing circumvention of licensing will be closed and
the user blocked.

## License

Licensed under either of:

- MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)

at your option.

## Status

Pre-1.0 (`0.x`). The protocol is still being mapped —
some message types and modes aren't decoded yet, and the API may change as
that work continues. This crate follows [SemVer](https://semver.org/): while
the version is `0.x`, any minor release may contain breaking changes. Once the
API stabilizes it will move to `1.0`.

## Supported Devices

| Device       | SSID            | Status          |
| ------------ | --------------- | --------------- |
| Mevo+ (Gen1) | `FS M2-XXXXXX`  | Fully supported |
| Mevo Gen2    | `FS MG2-XXXXXX` | Fully supported |
| Xi           | &mdash;         | **Supported**   |
| X2           | &mdash;         | **Alpha**       |

The model family (`DeviceModel`) is detected during the handshake from the DSP
device info (`0xE7`): the Xi names itself `FS Xi` there, the X2 `FS X2`. Mevo
generation is detected from the `0xC8` DSP query response (`dspType`: `0x80` =
Mevo+, `0xC0` = Gen2); the X2 answers `0x80` too, so the device info decides.

### FlightScope Xi

The Xi speaks the same protocol on the same address and port
(`192.168.2.1:5100`), with the same framing and bus addresses. It has no camera
Pi, so `BinaryClient` adapts once the handshake has identified it:

- The PI handshake phase is skipped; `HandshakeOutcome::pi` is `None`.
- Nothing is ever sent to the PI bus address: no PI status polls in arming or
  keepalives, and `configure_cam()` sends nothing (it reports `Configured`
  straight away).
- ironsight does not rely on the DSP query (`0x48`): the Xi's DSP may not
  answer it, and without an answer the handshake moves on after
  2 s, leaving `DspSync::hw_info` as `None`.
- The DSP sync ends with a power-mode write to the DSP,
  `BF [06 00 00 01 00 00 01]` (DSP param `0x01` = 1, Normal; 4 is Standby),
  answered by `0x95 [02 40 3F]`. It wakes a DSP that was left in Standby,
  and changes nothing on one already in Normal. With no answer within
  2 s the handshake carries on and sets
  `DspSync::power_mode_unanswered`.
- The AVR sync stops after the IF calibration exchange (no factory
  calibration, hardware config query, param `0x64` or time sync). For a few
  seconds after power-on the Xi's AVR refuses status polls (`0x94
  [02 30 2A]`); the handshake re-sends a poll that is refused or
  unanswered every second until the AVR answers. This applies to every
  model, and changes nothing when the AVR answers the first poll.
- `BinaryClient::configure_xi(XiSettings)` sends the Xi its full parameter
  set, radar calibration and mode on the connection's first configuration
  (the connect-time block, with the radar calibration from
  `XiSettings::radar_cal`, followed by the mode block), then the mode block
  alone on a later call, disarming first if the Xi is armed. The mode block
  carries the detection mode and the shot type. Build the settings with
  `XiSettings::full_swing(mode, radar_cal)`, in `MODE_LIMITED_FLIGHT` (9) for
  nets and simulator screens or `MODE_FULL_OUTDOOR` (8), or
  `XiSettings::pitching(radar_cal)` for chips and pitches, which always runs
  in mode 9. `XiSettings::default()` is full swing in mode 9 with 2438 mm to
  the ball and a 25 mm surface height. Each frame waits for its reply. A `0x94` refusing a frame (or the DSP
  power-mode write) ends that step too: `BinaryClient` reports it as
  `BinaryEvent::StepRefused`, carrying the `0x94` frame, and carries on.
- Shot results (`E8`, `D4`, `ED`, `EF`) decode with the Mevo+ layouts.
  `BinaryClient` acks every `E8` and `D4` with `0x95` the moment it arrives
  (`[02 10 68]` / `[02 10 54]`).

It connects, arms and reports shots on a real Xi. Full swing and pitching in
mode 9 are tested; mode 8 sends the same frames with only the mode changed,
and is untested. ironsight has no putting configuration for the Xi. See
[SEQUENCE.md](docs/SEQUENCE.md#8-flightscope-xi).

### FlightScope X2 (alpha, untested)

The X2 speaks the same protocol on the same address and port
(`192.168.2.1:5100`). It is a radar-only unit like the Xi, with the Mevo+'s
AVR handshake, configuration and shot results:

- No camera Pi: as on the Xi, the PI phase is skipped, nothing is sent to the
  PI bus address and `configure_cam()` sends nothing.
- The DSP sync is the Mevo's (the X2 answers the DSP query). When the DSP's
  first status reports Standby (byte 27 = 1; 2 is Normal), the sync ends with
  the Xi's power-mode write, `BF [06 00 00 01 00 00 01]`; an X2 in Normal is
  not sent it. While the DSP is in Standby the AVR answers nothing, so the
  AVR sync re-sends its status poll every second until the AVR answers.
- The AVR sync is the Mevo's up to the hardware config query (`0x23`), then
  ends: the X2 refuses the param `0x64` read and does not answer the time
  sync, so neither is sent. It refuses the factory calibration request
  (`0x94 [02 30 52]`); the handshake moves on at once.
- Configure it like a Mevo+, with `MevoSettings` / `AvrSettings` through
  `BinaryClient::configure_avr` (the `MevoSettings` parameters, the mode and
  the radar calibration). A `0x94` refusing a frame ends that step:
  `BinaryClient` reports it as `BinaryEvent::StepRefused` and carries on.
  Only limited-flight mode (9) has been worked out for the X2; the other modes
  send the same frames with only the mode changed. What the X2 does
  with param `0x0F` (the track percentage on the Mevo+) is not known. It
  prints `INDOOR ONLY` when armed in mode 9.
- Shot results (`E8`, `D4`, `ED`, `EF`, `D9`, `E9`) decode with the Mevo+
  layouts; no result acks are sent. It also sends two short summary messages
  per shot, `0xE0` and `0xE1`, which ironsight passes on as
  `Message::Unknown`.
- Its DSP status is a 28-byte layout (version `0x1B`), decoded as the raw
  `DspStatus` variant: no battery, temperature or power values.

Alpha, untested on a real X2: ball speed, club speed, launch angles, total spin, attack angle, club
path and swing plane match the values FS Golf displays. On the driver, the
spin axis and the flight numbers (carry, apex, flight time) are the device's
own and can differ from what FS Golf displays. ironsight has not yet tracked
a shot on a real X2.

### Mevo+ and Mevo Gen2 configuration

`MevoSettings` holds a full configuration: detection mode, ball type
(param `0x06`), minimum track percentage as a fraction (written to param
`0x0F`, whose exact use by the device is not yet confirmed), tee height in
meters (param `0x26`), the club in hand (param `0x16`, when set) and the
radar calibration. Build it with `MevoSettings::new` and add the club with
`with_club`. It converts into
the `AvrSettings` that `BinaryClient::configure_avr` takes. For a mode change,
send `AvrSettings::mode_only(mode)`: the device re-arms sooner after the mode
alone than after a full parameter set. For a change of club, send
`BinaryClient::configure_club(club)`: the param `0x16` write alone, between
config gates.

Param `0x16` (INT24) is the category of the club in hand, which the device
uses when it measures club data. `MevoClub` names the values:

| Club | `MevoClub` | Param `0x16` |
|---|---|---|
| Driver | `Driver` | 0 |
| Fairway wood, hybrid or iron | `WoodOrIron` | 1 |
| Wedge | `Wedge` | 2 |
| Putter, or no club known | `Other` | -1 | A `0x94` refusing a frame of the
configuration ends that step: `BinaryClient` reports it as
`BinaryEvent::StepRefused`, carrying the `0x94` frame, and carries on.

Send `CamConfig::warmup_preset()` when the session starts. The camera accepts
a Fusion configuration (`CamConfig::fusion_preset()`,
`CamConfig::raw_fusion_preset()`) only after it has run in standard mode for
`camera::WARMUP` (15 s). A camera configuration the device refuses (0x94) or
does not finish within `CAMERA_SETUP_TIMEOUT` (8 s) ends with
`BinaryEvent::CameraSetupUnfinished`, which names the step it stopped at; the
session goes on with the next queued operation (the arm), and the camera stays
as the device has it. Each camera configuration sends the config (`0x82`),
reads it back (`0x83`), starts the camera with streaming (`0x81 [01 03]`) and
writes PI param `0x02` = 0.

### Sign convention

Shot results report directions as the device measures them: azimuth, lateral
distances, sidespin, club path, face angle and swing plane direction are
positive to the **left** of the target line and negative to the right. Positive
sidespin curves the ball left. The usual convention in golf software (and in
FRP) is positive to the right, so negate these when converting; the driver's
conversions (`driver::convert`) do. See the `protocol::shot` docs.

## Protocol Documentation

Detailed specs live in [`docs/`](docs/):

- **[WIRE.md](docs/WIRE.md)** — Frame format, byte stuffing, checksum, field
  encodings, and the complete message catalog (43 decoded message types).
- **[SEQUENCE.md](docs/SEQUENCE.md)** — Connection lifecycle, six handshake
  phases with timing, shot-to-shot message flow, re-arm logic.
- **[CAMERA.md](docs/CAMERA.md)** — Port 1258 JSON protocol (GVP camera API),
  port 8080 MJPEG stream, per-shot video pipeline.

## Quick Start

See [`examples/client.rs`](examples/client.rs) for a complete standalone
example: connect, handshake, configure, arm, and poll for shots.

`BinaryClient` wraps the connection and all protocol state machines behind a
single `poll()` call. Keepalives, operation sequencing, and shot detection are
handled automatically:

```rust
use ironsight::protocol::handshake::DeviceModel;
use ironsight::{BinaryClient, BinaryConnection, BinaryEvent, XiSettings};

let conn = BinaryConnection::connect("192.168.2.1:5100")?;
let mut client = BinaryClient::from_tcp(conn)?;

client.handshake();

loop {
    match client.poll()? {
        Some(BinaryEvent::Handshake(h)) => {
            println!("Connected to {}", h.model);
            if h.model == DeviceModel::Xi {
                client.configure_xi(XiSettings::default());
            } else {
                client.configure_avr(avr_settings.clone());
                client.configure_cam(cam_config.clone());
            }
            client.arm();
        }
        Some(BinaryEvent::Armed) => println!("Ready for shots"),
        Some(BinaryEvent::ShotComplete(data)) => println!("Shot! {data:?}"),
        _ => {}
    }
}
```

`poll()` reads the clock. `poll_at(now)` takes the time instead: every timer
of the client (operation deadlines, keepalives, the trigger watchdog, the
handshake's timed steps) compares against the `now` it is given, so a test
on an in-memory device steps time instead of waiting for it.

### Device driver and FRP binary

Three features build on the [flightrelay](https://crates.io/crates/flightrelay)
SDK (0.7, FRP 0.3.0):

- **`config`**: `ironsight::config::Config`, the driver's settings as a serde
  struct (flightrelay's `DriverConfig`), with `validate()` and the mapping to
  `MevoSettings` / `XiSettings`. It needs no device stack and builds for
  `wasm32-unknown-unknown`, so a settings form can use it.
- **`driver`**: `ironsight::driver::Mevo`, flightrelay's `FrpDriver` for the
  Mevo+, Gen2, Xi and X2, and `driver::convert` (shot results to FRP types).
- **`frp`**: the `ironsight-frp` binary.

The driver configures the device for the detected model in the mode of the
current `golfer.turn` (full swing before any turn or when the turn gives no
mode), and re-arms it when a new turn's mode changes what is sent to the
device (on the Xi, chipping and putting are one session). A turn without a
mode keeps the mode the device has. Full swing runs in mode 9 (limited
flight) or 8 (`environment = "outdoor"`); on the Xi, chipping and putting use
the pitching shot type. The device has no handedness setting.

On a Mevo+ or Mevo Gen2 the driver also sets the club in hand from the
turn's club (param `0x16`, see the table above): driver and mini driver 0,
fairway woods, hybrids and irons 1, wedges (pitching, gap, sand, lob) 2, and
the putter or no club -1. The connect writes it with the full settings; a
turn whose club is in another category disarms the device, writes param
`0x16` alone and re-arms it (a mode change in the same turn shares the disarm
and re-arm), and one in the same category sends nothing. A change while a
shot is open, or before the device is first armed, waits until the device is
armed again. The Xi's param `0x16` is its shot type and the X2 is sent no
param `0x16`; on those the turn's club does not apply.

What it sends:

- **Identity** (the `device` block of the actor's `bus.actor`):
  manufacturer `FlightScope`, model `Mevo+`, `Mevo Gen2`, `Xi` or `X2`, firmware
  from the AVR device info (version and build date). The device's own id,
  for the host's logs only, is the Mevo's WiFi SSID, or
  `FlightScope Xi (<address>)` or `FlightScope X2 (<address>)`
  (`FlightScope Mevo (<address>)` for a Mevo
  that reports no SSID); it never goes on the bus. No `label` is set, so the
  card text is manufacturer and model (`FlightScope Xi`).
- **Status** (`bus.actor`): the `not_armed` blocker until the device is
  armed and from each trigger until it re-arms (no blockers while armed),
  the `tilt` and `roll` telemetry keys (degrees with one decimal, e.g.
  `12.4°`), each flagged while its reading is outside FlightScope's
  recommended range for the model (below), and on the Mevo+ the battery
  charge and the `temp_c` and `external_power` telemetry keys (the Gen2's,
  Xi's and X2's status layout has no decoded values for them: no battery, and
  both keys `unknown`). A key with no reading is `unknown`.

  | Model | Tilt | Roll |
  |---|---|---|
  | Mevo+ | 10.5 to 13.5 | -1.5 to 1.5 |
  | Mevo Gen2 | 10.0 to 16.0 | -2.5 to 2.5 |
  | Xi | 8.5 to 11.5 | -1.5 to 1.5 |

  The ranges are in degrees, each including its ends. A Mevo whose generation
  the handshake does not identify has no ranges, and neither has the X2:
  neither key is flagged.
- **Shots:** `shot.trigger` with a timestamp, then `shot.launch` and
  `shot.flight` (`basis: modeled`: carry, offline, apex, flight time,
  descent, and total and roll when the device reports them) as soon as the
  full result (`D4`) arrives, `shot.club` once the shot has a ball, and
  `shot.finished` when the device is done. Each goes out once.
  - A launch-only full result (no spin and no flight, launched at 5° or more,
    as the Xi sends for very short chips) sends a `shot.launch` without spin
    and no `shot.flight`. Below 5° the same result is a ball that stayed on
    the ground, and goes out as measured (apex 0).
  - Without a full result, the early result (`E8`) makes the shot when
    `use_estimated = true`; a shot the device did not read raises a
    `bus.alert` and sends no ball.
  - Mevo+ and Mevo Gen2: `shot.launch` and `shot.club` carry only what the
    device measured. The launch, flight and club wait for the shot's spin
    result (`EF`), which follows the full result within a few milliseconds,
    and go out in the same order when it arrives; a shot that ends without
    one sends them then, with the full result's spin in the launch. When the
    spin result marks the spin as estimated, `shot.launch` carries no spin
    and `shot.flight` carries the full result's backspin and sidespin in
    `assumed`. When the club result marks the club angles as not measured,
    `shot.club` leaves out face angle, path, attack angle and dynamic loft.
  - Xi only, `spin_source`: `d4` (the default, the spin FS Golf displays),
    `e8` (the early result's total spin, split by the full result's axis when
    the shot has club data, otherwise sent alone with no axis) or `auto`
    (`e8` in full swing). It applies without a new session.
- **Alignment** (Mevo+ and Mevo Gen2, the Gen2 not yet confirmed on
  hardware; the driver's `MevoAction`): `StartAlignment`
  disarms the device and streams the camera at 20 fps
  (`CamConfig::alignment_preset()`) for aiming by its live video
  (`feed::FeedClient`); the status keeps the `not_armed` blocker and the
  device stays disarmed until `StopAlignment`, which puts back the camera
  configuration of `camera_mode` and arms. A Fusion camera mode keeps the
  15 s standard-mode warmup: a stop before the camera has streamed in
  standard mode for 15 s arms in standard mode, and the Fusion configuration
  follows once it has. Starting while aligning and stopping while not
  aligning do nothing; on an Xi or X2 an action logs that it doesn't
  apply.
- **Raw frames** (`shot.raw`) when the host's configuration turns them on
  (`frp.raw_frames = true` for `ironsight-frp`), once the handshake is
  done: one message each, the payload as `data` and `"<type> <src>><dst>"`
  as `label` (e.g. `"D4 AVR>APP"`). The handshake's messages, those that can
  identify the unit, its network or the host (`protocol::carries_identity`),
  and the device's free text (`0xE3`) and DSP debug output (`0xF0`) are never
  sent; they go to the host's log as hex trace lines.

A message the driver cannot decode raises a `bus.alert` naming the error (never
the message's bytes, which go to the trace log) and the session goes on.
A closed connection, an operation timeout or 10 s without a message ends the
session, and the host reconnects (1 s, growing by 1 s per failed attempt to
15 s, back to 1 s after a session that lasted 10 s).

The session follows the SDK's driver contract: the host calls
`step(now, out)`, which handles what the device sent and what is due at
`now` and returns at once, and every timer of the session (the 10 s stale
timeout, keepalives, the camera warmup, the operation deadlines) compares
against that `now`. The handshake waits through the host
(`ConnectCtx::now` / `ConnectCtx::wait`). So a test host, such as the SDK's
`flightrelay::testing::TestHost`, runs a whole session in virtual time.

#### `ironsight-frp`

```text
ironsight-frp [--config <path>] [--target <listen-addr | ws://host:port/frp>]
              [--set <key>=<value>]... [--log <info|debug|trace>] [--help]
```

- `--config`: a TOML file with the settings below at the top level, and the
  runner's own settings in an `[frp]` table: `actor_id` (the actor's id on
  the bus; generated and written into the file on the first run, so it stays
  the same across restarts) and `raw_frames` (default `false`).
- `--set key=value`: one setting, over the file; repeatable
  (`--set frp.raw_frames=true` for a runner setting).
- `--target`: an address to listen on for peers (default `0.0.0.0:5880`;
  several at once), or a `ws://` URL of a hub to dial, such as flighthook.
- `--log`: the lowest level of the driver's log lines on stderr (default
  `info`).
- `--help`: usage and every setting with its default.

| Key | Default | |
|---|---|---|
| `address` | `192.168.2.1:5100` | the device's IP address and port |
| `environment` | `limited_flight` | or `outdoor` (full flight, about 40 yd needed) |
| `range` | `8ft` | distance from the device to the ball |
| `surface_height` | `0in` | height of the hitting surface |
| `tee_height` | `1.5in` | Mevo+, Gen2 and X2 |
| `ball_type` | `1` | Mevo+, Gen2 and X2: 0 = standard, 1 = RCT |
| `track_pct` | `80` | Mevo+ and Gen2, 0 to 100 (the X2 is sent it too; its effect there is unknown) |
| `camera_mode` | `standard` | Mevo+ and Gen2: `fusion` or `raw_fusion` (Pro Package); a Fusion setup the device doesn't finish raises an alert and the camera stays in standard mode |
| `use_estimated` | `false` | send a shot from the early result when the full one is missing |
| `spin_source` | `d4` | Xi: `e8` or `auto` |

```sh
# Mevo+ at the default address, listen for peers on port 5880
cargo run --features frp --bin ironsight-frp

# Another address, bridged to flighthook
cargo run --features frp --bin ironsight-frp -- \
    --set address=10.0.0.20:5100 --target ws://flighthook:5880/frp
```

Pre-built binaries for Linux and Windows are attached to each
[GitHub release](https://github.com/divotmaker/ironsight/releases).

### Testing support

The `testing` feature (off by default) adds `ironsight::testing` for the
tests of applications built on ironsight:

- `FakeDevice`: a scripted in-memory device (`Read + Write`) to hand to
  `BinaryConnection::new`. It answers status polls, the arm and the
  shot-completion requests itself; `FakeDevice::xi()` also answers the Xi's
  handshake and configuration, `FakeDevice::mevo_plus()` /
  `FakeDevice::mevo_gen2()` the Mevo handshake, AVR and camera
  configuration, and `FakeDevice::x2()` the X2's handshake and AVR
  configuration (`with_ssid` sets the camera Pi's WiFi name,
  `set_dsp_status` the status it reports).
- `Shot`: one shot's frames (`Shot::xi_full_swing()`, `Shot::xi_chip()`,
  `Shot::xi_no_read()`, or your own results with
  `Shot::new`), queued with `FakeDevice::push_shot`.
- `fixtures`: result frames as an Xi sent them, none of which identifies a
  unit.
- Payload encoders for test frames: `avr_status`, `dev_info`, `shot_text`,
  `mevo_plus_dsp_status`.
- With the `driver` feature, `driver::Mevo::connect_with` runs a whole
  driver session (handshake, configuration, shots) on any of these fakes,
  and `MevoSession::step` drives it. With flightrelay's `testing` feature,
  its `TestHost` connects and steps the session in virtual time:
  `host.connect_with(|ctx| mevo.connect_with(ctx, device.clone()))`, then
  `host.run_for(d, |now, out| session.step(now, out))`.

```toml
[dev-dependencies]
ironsight = { version = "0.10.0", features = ["testing"] }
```

## Dependencies

Minimal by design:

- **`thiserror`** — error enum derives
- **`serde`** (optional, `serde` feature) — serialization support
- **`serde_json`** (optional, `gvp` feature) — camera protocol support
- **`flightrelay`** (optional, `config`, `driver` and `frp` features) — FRP
  driver contract, settings and launch monitor actor host

No async runtime. No logging framework. Standard library TCP only.
