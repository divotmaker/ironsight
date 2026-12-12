//! The FlightScope [`FrpDriver`]: Mevo, Mevo+, Mevo Gen2, Xi and X2.
//!
//! Requires the `driver` feature. [`Mevo`] plugs a FlightScope device into
//! any host of flightrelay's driver contract: flightrelay's `FrpServer` and
//! `run` (the `ironsight-frp` binary is `flightrelay::run::<Mevo>()`), or an
//! application with its own host loop.
//!
//! A session connects over TCP, runs the handshake, then configures and arms
//! the device for the detected model in the mode of the host's `golfer.turn`
//! hints (full swing when there is no mode hint). A later mode hint
//! reconfigures it; no mode hint keeps the mode it has. The device has no
//! handedness setting.
//!
//! On a Mevo+ or a Mevo Gen2 the session also sets the club in hand from
//! the hints' club: param 0x16, the club category the device uses when it
//! measures club data ([`MevoClub`]):
//!
//! | Club | Param 0x16 |
//! |---|---|
//! | Driver, mini driver | 0 |
//! | Fairway woods, hybrids, irons | 1 |
//! | Wedges: pitching, gap, sand, lob | 2 |
//! | Putter, or no club | -1 |
//!
//! The connect writes it with the full settings. A club in another category
//! disarms the device, writes param 0x16 alone and re-arms it (with a mode
//! change of the same hints, after one disarm and before one arm); a club in
//! the same category sends nothing. A change while a shot is open, while
//! aligning or before the first arm waits, like a mode change, until the
//! device is armed again. The Xi (whose param 0x16 is its shot type) and
//! the X2 take no club. The camera starts with streaming (0x81 `[01 03]`)
//! and PI param 0x02 is written as 0 after each camera configuration.
//!
//! It sends:
//!
//! - status for its `bus.actor`: the `not_armed` blocker until it is armed
//!   and from each trigger until it re-arms; the `tilt` and `roll`
//!   telemetry keys, in degrees with one decimal (`"12.4°"`), each flagged
//!   while its reading is outside FlightScope's recommended range for the
//!   model (below) and unflagged once back inside; and on a Mevo+ the
//!   battery charge and the `temp_c` and `external_power` telemetry keys. A
//!   key with no reading is `"unknown"`;
//! - for each shot: `shot.trigger` (with the host's clock), `shot.launch` and
//!   `shot.flight` as soon as the full result arrives, `shot.club` once the
//!   shot has a ball result, and `shot.finished` when the device is done.
//!   A launch-only full result (see [`convert::launch_only`]) sends a launch
//!   without spin and no flight result. Without a full result, the early
//!   result makes the shot when [`Config::use_estimated`] is on. The launch
//!   and club data carry only what the device measured; on a Mevo+ or a Mevo
//!   Gen2:
//!   - the launch, flight and club data of a full result wait for the shot's
//!     spin result (0xEF), which follows the full result within a few
//!     milliseconds, and go out when it arrives, in the same order. A shot
//!     that finishes (or is ended by a new trigger) without one sends them
//!     then, with the full result's spin in the launch;
//!   - when the spin result marks the spin as estimated
//!     ([`SpinResult::spin_estimated`](crate::protocol::shot::SpinResult::spin_estimated)),
//!     the launch carries no backspin, sidespin, total spin or spin axis,
//!     and the flight result carries the full result's backspin and
//!     sidespin in `assumed`. A measured spin goes out in the launch;
//!   - when the club result's angles were not measured
//!     ([`ClubResult::club_angles_measured`](crate::protocol::shot::ClubResult::club_angles_measured)),
//!     the club data leaves out face angle, path, attack angle and dynamic
//!     loft; club speed and the rest go out as measured;
//! - a `bus.alert` for a shot the device did not read, for a message it could
//!   not decode (the session carries on; the alert names the error, never
//!   the message's bytes), and for a camera setup it refused or did not
//!   finish within [`CAMERA_SETUP_TIMEOUT`](crate::client::CAMERA_SETUP_TIMEOUT)
//!   (the session arms anyway; the camera stays as it was, in standard mode
//!   for a Fusion setup, and the Fusion setup is not retried);
//! - `shot.raw` frames while the host's configuration turns them on, once the handshake is done: one
//!   framed message each, `data` the payload, `label` `"<type> <src>><dst>"`
//!   (e.g. `"D4 AVR>APP"`). The handshake's messages, those that can
//!   identify the unit, its network or the host ([`carries_identity`]), and
//!   the device's free text (0xE3) and DSP debug output (0xF0) never become
//!   raw frames; they go to the host's audit log as hex trace lines.
//!
//! On a Mevo+ or a Mevo Gen2, the host can aim the device by its camera's
//! live video ([`MevoAction`], handled by [`FrpSession::action`]); the Gen2
//! hasn't yet been confirmed on hardware:
//!
//! - [`MevoAction::StartAlignment`] disarms the device (the `not_armed`
//!   blocker) and sends [`CamConfig::alignment_preset`], which streams the
//!   camera at 20 fps; read the stream with `ironsight::feed` (feature
//!   `feed`). The device stays disarmed while aligning, and a mode change
//!   waits for the arm that ends it. Status polls keep the session alive.
//! - [`MevoAction::StopAlignment`] sends the camera config of the camera
//!   mode and arms: [`CamConfig::warmup_preset`] in standard mode; in a
//!   Fusion mode the Fusion config once the camera has run in standard mode
//!   for [`camera::WARMUP`] (counted from the session start, or from the
//!   alignment start when the camera was in Fusion), and before then the
//!   warmup config, with the Fusion config following once the warmup is
//!   over.
//!
//! Starting while aligning and stopping while not aligning do nothing. On a
//! Xi or an X2 an action logs that alignment doesn't apply.
//!
//! The session ends with an error when the device closes the connection, an
//! operation times out, or no message arrives for 10 seconds. The host
//! reconnects with the driver's advised delay.
//!
//! The recommended ranges, in degrees, each including its ends:
//!
//! | Model | Tilt | Roll |
//! |---|---|---|
//! | Mevo+ | 10.5 to 13.5 | -1.5 to 1.5 |
//! | Mevo Gen2 | 10.0 to 16.0 | -2.5 to 2.5 |
//! | Xi | 8.5 to 11.5 | -1.5 to 1.5 |
//!
//! A reading is compared at the device's single precision, not as rounded
//! for the telemetry text, so a tilt of 13.54 reads `"13.5°"` and is
//! flagged; a reading that is not a number is flagged. A Mevo whose
//! generation the handshake does not identify has no ranges, and neither
//! has an X2: neither key is flagged.
//!
//! [`MevoSession`] is generic over its stream; [`Mevo::connect`] builds it on
//! a `TcpStream`, and with the `testing` feature `Mevo::connect_with` runs a
//! whole session on `ironsight::testing::FakeDevice`.
// "FlightScope" and "WiFi" in the docs are names, not code.
#![allow(clippy::doc_markdown)]

pub mod convert;

use std::fmt::Write as _;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use flightrelay::config::{ConfigError, DriverConfig};
use flightrelay::driver::{
    Activity, ConnectCtx, DeviceIdentity, DeviceStatus, DriverInfo, Events, FrpDriver, FrpSession,
    IDLE, Level, Live, RawProfile, ShotIds, Stopped, TurnHints,
};
use flightrelay::{Club, ClubData, Launch, blockers};
use flightrelay::{Mode, RawDir, RawFrame, Severity, ShotKey, Source};

use crate::addr::BusAddr;
use crate::client::{BinaryClient, BinaryEvent, HandshakeOutcome};
use crate::config::{CameraMode, Config, SpinSource};
use crate::conn::{BinaryConnection, ConnError, Envelope};
use crate::protocol::camera::{self, CamConfig};
use crate::protocol::handshake::{DeviceGen, DeviceModel};
use crate::protocol::shot::{FlightResult, FlightResultV1};
use crate::protocol::status::{AvrStatus, DspStatus};
use crate::protocol::{
    Message, TYPE_DSP_DEBUG, TYPE_FLIGHT_RESULT, TYPE_FLIGHT_RESULT_V1, TYPE_TEXT,
    carries_identity, is_bulk_shot_data,
};
use crate::seq::{MevoClub, ShotDatum};

/// How long the TCP connect may take.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(5);
/// No message for this long ends the session.
const STALE_TIMEOUT: Duration = Duration::from_secs(10);
/// Keepalive cadence.
const KEEPALIVE_INTERVAL: Duration = Duration::from_secs(3);
/// Frame types besides [`carries_identity`]'s that go only to the audit log:
/// the device's free text (0xE3) and DSP debug output (0xF0).
const AUDIT_ONLY: [u8; 2] = [TYPE_TEXT, TYPE_DSP_DEBUG];

/// Why a FlightScope connect or session ended.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// The host stopped.
    #[error("stopped")]
    Stopped,
    /// The TCP connect failed.
    #[error("could not connect to {addr}: {source}")]
    Connect {
        /// The device address.
        addr: SocketAddr,
        /// The connect error.
        #[source]
        source: std::io::Error,
    },
    /// The connection failed: closed by the device, an operation timed out,
    /// or an I/O error. The message leaves out payload bytes
    /// ([`ConnError::describe`]).
    #[error("{}", .0.describe())]
    Connection(#[from] ConnError),
    /// Nothing arrived from the device for 10 seconds.
    #[error("no message from the device for {} s", STALE_TIMEOUT.as_secs())]
    Stale,
    /// The config can't be used: [`connect`](FrpDriver::connect) found
    /// an address that doesn't parse (a host applied a config without
    /// validating it).
    #[error("{0}")]
    Config(#[from] ConfigError),
}

impl From<Stopped> for Error {
    fn from(_: Stopped) -> Self {
        Self::Stopped
    }
}

/// The driver's device-specific operations ([`FrpDriver::Action`]): aiming
/// a Mevo+ or a Mevo Gen2 by its camera's live video. See the
/// [module docs](self).
///
/// Alignment applies to the Mevo+ and the Mevo Gen2 (not yet confirmed on a
/// Gen2); on any other model an action logs that it doesn't apply and does
/// nothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum MevoAction {
    /// Disarm the device and stream the camera at 20 fps
    /// ([`CamConfig::alignment_preset`]). The device stays disarmed until
    /// [`StopAlignment`](Self::StopAlignment). Does nothing while aligning.
    StartAlignment,
    /// Put back the camera configuration the session's camera mode calls
    /// for, then arm. Does nothing while not aligning.
    StopAlignment,
}

/// The FlightScope driver. See the [module docs](self).
#[derive(Debug)]
pub struct Mevo {
    config: Config,
    ids: ShotIds,
    spin_source: Live<SpinSource>,
}

impl FrpDriver for Mevo {
    type Config = Config;
    type Error = Error;
    type Action = MevoAction;
    type Session = MevoSession<TcpStream>;

    // The default STOP_WAIT holds: the TCP connect gives up at once on a
    // stop and the handshake checks for one on every pass; closing sends
    // nothing.

    fn info(_: &Config) -> DriverInfo {
        DriverInfo::new("ironsight", "FlightScope Mevo+ / Xi", Source::Measured)
            .with_manufacturer("FlightScope")
            .with_raw(raw_profile())
            .with_telemetry(&[
                ("temp_c", "unknown"),
                ("external_power", "unknown"),
                ("tilt", "unknown"),
                ("roll", "unknown"),
            ])
    }

    fn new(config: Config) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            spin_source: Live::new(config.spin_source),
            config,
            ids: ShotIds::new(),
        })
    }

    fn config(&self) -> &Config {
        &self.config
    }

    fn connect(&mut self, ctx: &mut ConnectCtx<'_>) -> Result<MevoSession<TcpStream>, Error> {
        let addr = self.config.socket_addr()?;
        ctx.out.phase("connecting");
        ctx.out.log(Level::Info, format!("connecting to {addr}"));
        let stream = ctx
            .connect_tcp(addr, CONNECT_TIMEOUT)?
            .map_err(|source| Error::Connect { addr, source })?;
        let _ = stream.set_nodelay(true);
        stream.set_nonblocking(true).map_err(ConnError::Io)?;
        self.open(ctx, stream, addr)
    }

    fn apply_config(&mut self, new: &Config) {
        self.spin_source.set(new.spin_source);
        self.config = new.clone();
    }
}

impl Mevo {
    /// Run a whole session on `stream` instead of a TCP connection: the
    /// handshake, then [`MevoSession`] as [`connect`](FrpDriver::connect)
    /// returns it. `stream` must not block on reads (return `WouldBlock` when
    /// it has nothing). The handshake's timers run on the host's time
    /// ([`ConnectCtx::now`]), so a test host steps them. The Xi's identity
    /// uses the configured address.
    ///
    /// # Errors
    ///
    /// As [`connect`](FrpDriver::connect), without the TCP connect.
    #[cfg(any(test, feature = "testing"))]
    pub fn connect_with<S: Read + Write>(
        &mut self,
        ctx: &mut ConnectCtx<'_>,
        stream: S,
    ) -> Result<MevoSession<S>, Error> {
        let addr = self.config.socket_addr()?;
        self.open(ctx, stream, addr)
    }

    /// Handshake on `stream` and build the session. Each pass ticks the
    /// host; one that brought no event waits [`IDLE`]. The handshake is
    /// stale [`STALE_TIMEOUT`] after it began or after its last message, on
    /// the host's time.
    fn open<S: Read + Write>(
        &mut self,
        ctx: &mut ConnectCtx<'_>,
        stream: S,
        addr: SocketAddr,
    ) -> Result<MevoSession<S>, Error> {
        let mut conn = BinaryConnection::new(stream);
        let wire = Wire::attach(&mut conn);
        let mut client = BinaryClient::new(conn);
        client.set_keepalive_interval(KEEPALIVE_INTERVAL);
        client.handshake();
        ctx.out.phase("handshaking");

        let mut last_event = ctx.now();
        let mut results = LastResults::default();
        let handshake = loop {
            ctx.tick()?;
            let now = ctx.now();
            let polled = client.poll_at(now);
            // Nothing of the handshake leaves the driver as a raw frame.
            if wire.emit(&mut ctx.out, &mut results, false) {
                last_event = now;
            }
            let idle = match polled {
                Ok(Some(BinaryEvent::Handshake(h))) => break h,
                Ok(Some(BinaryEvent::StepRefused(env))) => {
                    last_event = now;
                    ctx.out.log(
                        Level::Warn,
                        format!(
                            "device refused a step, continuing: {} 0x{:02X} {}",
                            env.src,
                            env.type_id,
                            hex(&env.raw)
                        ),
                    );
                    false
                }
                Ok(Some(_)) => {
                    last_event = now;
                    false
                }
                Ok(None) => true,
                Err(e @ (ConnError::Wire(_) | ConnError::Protocol(_))) => {
                    could_not_process(&mut ctx.out, &e);
                    true
                }
                Err(e) => return Err(e.into()),
            };
            if now.saturating_duration_since(last_event) >= STALE_TIMEOUT {
                return Err(Error::Stale);
            }
            if idle {
                ctx.wait(IDLE)?;
            }
        };
        let now = ctx.now();

        let identity = identity(&handshake, addr);
        let model = handshake.model;
        let gen_ = handshake
            .dsp
            .hw_info
            .as_ref()
            .map(crate::protocol::handshake::DspQueryResp::device_gen);
        let level = LevelLimits::for_device(model, gen_);
        let mode = ctx.hints().mode.unwrap_or(Mode::Full);
        let club = mevo_club(ctx.hints().club);
        let mut session = MevoSession {
            client,
            identity,
            model,
            gen_,
            level,
            config: self.config.clone(),
            spin_source: self.spin_source.clone(),
            ids: self.ids.clone(),
            wire,
            results,
            mode,
            pending_mode: None,
            club,
            pending_club: None,
            shot: None,
            fusion_cam: None,
            fusion_on: false,
            standard_since: now,
            align_wanted: false,
            aligning: false,
            last_event: now,
            status: DeviceStatus::not_armed(),
        };
        session.handshake_done(&handshake, &mut ctx.out);
        Ok(session)
    }
}

/// The raw-frame profile: frames between a shot's trigger and its re-arm,
/// both directions, with the bulk per-shot data charged to a byte budget.
fn raw_profile() -> RawProfile {
    RawProfile::new("flightscope-tcp", 8, 256, 128 * 1024, is_bulk_frame, false)
}

/// Whether a raw frame is bulk per-shot data ([`is_bulk_shot_data`]), from
/// the type at the start of its label.
fn is_bulk_frame(frame: &RawFrame) -> bool {
    frame
        .label
        .as_deref()
        .and_then(|l| l.split(' ').next())
        .and_then(|t| u8::from_str_radix(t, 16).ok())
        .is_some_and(is_bulk_shot_data)
}

/// Who the device is: the camera Pi's WiFi SSID, or the model and address
/// on a model without one (the Xi, the X2). The model is `"Mevo+"`,
/// `"Mevo Gen2"`, `"Mevo"`, `"Xi"` or `"X2"`; the firmware is the AVR device info's version and
/// build date, `"1.23 (Feb 3 2024)"`. Nothing else of the device info is
/// used: the DSP's carries the serial number. No label is set, so the card
/// text is manufacturer and model for every model (`"FlightScope Xi"`).
fn identity(h: &HandshakeOutcome, addr: SocketAddr) -> DeviceIdentity {
    let device = match &h.pi {
        Some(pi) if !pi.ssid.is_empty() => pi.ssid.clone(),
        _ => format!("{} ({addr})", h.model),
    };
    let model = match (
        h.model,
        h.dsp
            .hw_info
            .as_ref()
            .map(crate::protocol::handshake::DspQueryResp::device_gen),
    ) {
        (DeviceModel::Xi, _) => "Xi",
        (DeviceModel::X2, _) => "X2",
        (DeviceModel::Mevo, Some(g @ (DeviceGen::MevoPlus | DeviceGen::Gen2))) => g.label(),
        (DeviceModel::Mevo, _) => DeviceModel::Mevo.label(),
    };
    let info = &h.avr.dev_info;
    let firmware = match (info.version(), info.build_date()) {
        (Some(v), Some(d)) => Some(format!("{v} ({d})")),
        (Some(v), None) => Some(v.to_owned()),
        (None, Some(d)) => Some(format!("built {d}")),
        (None, None) => None,
    };
    let identity = DeviceIdentity::new(device)
        .with_manufacturer("FlightScope")
        .with_model(model);
    match firmware {
        Some(f) => identity.with_firmware(f),
        None => identity,
    }
}

/// One frame as the connection's hooks saw it.
struct Frame {
    dir: RawDir,
    type_id: u8,
    src: BusAddr,
    dst: BusAddr,
    payload: Vec<u8>,
    at_ms: Option<u64>,
}

/// The frames the connection's hooks collected since the last drain.
#[derive(Clone, Default)]
struct Wire(Arc<Mutex<Vec<Frame>>>);

impl Wire {
    /// Install the send and receive hooks on `conn`.
    fn attach<S: Read + Write>(conn: &mut BinaryConnection<S>) -> Self {
        let wire = Self::default();
        let tx = wire.clone();
        conn.set_on_send(move |cmd, dest| {
            let frame = cmd.encode(dest);
            tx.push(Frame {
                dir: RawDir::Tx,
                type_id: frame.type_id,
                src: frame.src,
                dst: dest,
                payload: frame.payload,
                at_ms: flightrelay::utc_ms(),
            });
        });
        let rx = wire.clone();
        conn.set_on_recv(move |env| {
            rx.push(Frame {
                dir: RawDir::Rx,
                type_id: env.type_id,
                src: env.src,
                dst: BusAddr::App,
                payload: env.raw.clone(),
                at_ms: flightrelay::utc_ms(),
            });
        });
        wire
    }

    fn push(&self, frame: Frame) {
        self.0
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(frame);
    }

    /// Emit the collected frames: as `shot.raw` frames once the handshake is
    /// done (`after_handshake`), except a frame that is audit-only
    /// ([`audit_only`]), and as audit lines before then. Keeps the latest full and early result payloads in
    /// `results`. Returns whether a frame from the device was among them.
    fn emit(&self, out: &mut Events<'_>, results: &mut LastResults, after_handshake: bool) -> bool {
        let frames = std::mem::take(&mut *self.0.lock().unwrap_or_else(PoisonError::into_inner));
        let mut received = false;
        for f in frames {
            if f.dir == RawDir::Rx {
                received = true;
                match f.type_id {
                    TYPE_FLIGHT_RESULT => results.d4.clone_from(&f.payload),
                    TYPE_FLIGHT_RESULT_V1 => results.e8.clone_from(&f.payload),
                    _ => {}
                }
            }
            let label = format!("{:02X} {}>{}", f.type_id, f.src, f.dst);
            out.wire(
                f.dir,
                label,
                f.payload,
                f.at_ms,
                !after_handshake || audit_only(f.type_id),
            );
        }
        received
    }
}

/// Whether frames of `type_id` go only to the audit log, never out as raw
/// frames: those that carry identity ([`carries_identity`]), the device's
/// free text (0xE3) and its DSP debug output (0xF0).
fn audit_only(type_id: u8) -> bool {
    carries_identity(type_id) || AUDIT_ONLY.contains(&type_id)
}

/// The latest full (0xD4) and early (0xE8) result payloads, for the log
/// line of a result that is dropped.
#[derive(Default)]
struct LastResults {
    d4: Vec<u8>,
    e8: Vec<u8>,
}

/// The shot in progress.
struct Shot {
    key: ShotKey,
    /// The mode at the trigger.
    mode: Mode,
    /// A full result was accepted: its launch sent, or held in
    /// [`held`](Self::held).
    had_d4: bool,
    /// A Mevo+ or Mevo Gen2 full result waiting for the shot's spin result
    /// (0xEF), which says whether its spin was measured.
    held: Option<FlightResult>,
    /// Whether the shot's spin result marks the spin as estimated; `None`
    /// until a spin result arrives. Read on a Mevo+ or a Mevo Gen2 only.
    spin_estimated: Option<bool>,
    /// The latest early result.
    e8: Option<FlightResultV1>,
    /// Club data waiting for the shot's ball result.
    club: Option<ClubData>,
    /// The shot's club data was sent.
    club_sent: bool,
}

/// One connection to a FlightScope device. See the [module docs](self).
///
/// Generic over the stream so a test can run it on an in-memory device.
pub struct MevoSession<S: Read + Write> {
    client: BinaryClient<S>,
    identity: DeviceIdentity,
    model: DeviceModel,
    /// A Mevo's generation, when the handshake identifies it.
    gen_: Option<DeviceGen>,
    /// The model's tilt and roll ranges, when the model has known ones.
    level: Option<LevelLimits>,
    config: Config,
    spin_source: Live<SpinSource>,
    ids: ShotIds,
    wire: Wire,
    results: LastResults,
    /// The mode the device is set to (or being set to).
    mode: Mode,
    /// A mode change waiting for the device to be idle.
    pending_mode: Option<Mode>,
    /// The club category the device is set to (or being set to); written
    /// on a Mevo only.
    club: MevoClub,
    /// A club category change waiting for the device to be idle.
    pending_club: Option<MevoClub>,
    shot: Option<Shot>,
    /// The Fusion camera config the camera mode calls for: `None` in
    /// standard mode, and once the device did not finish a Fusion setup
    /// (it is not retried).
    fusion_cam: Option<CamConfig>,
    /// The Fusion config is applied (or being applied).
    fusion_on: bool,
    /// When the camera last went into standard mode: the session start,
    /// or the start of an alignment that took it out of Fusion.
    standard_since: Instant,
    /// Alignment as the host last asked for it ([`MevoAction`]).
    align_wanted: bool,
    /// Alignment as the session has applied it: the alignment config is
    /// queued or sent, and the device is kept disarmed.
    aligning: bool,
    last_event: Instant,
    /// The status: blockers, battery and telemetry.
    status: DeviceStatus,
}

impl<S: Read + Write> std::fmt::Debug for MevoSession<S> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MevoSession")
            .field("identity", &self.identity)
            .field("model", &self.model)
            .field("mode", &self.mode)
            .finish_non_exhaustive()
    }
}

impl<S: Read + Write> MevoSession<S> {
    /// The model the handshake detected.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn model(&self) -> DeviceModel {
        self.model
    }

    /// The mode the device is set to, or being set to.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn mode(&self) -> Mode {
        self.mode
    }

    /// The club category the device is set to, or being set to.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn club(&self) -> MevoClub {
        self.club
    }

    /// Whether the device takes the club in hand (param 0x16): a Mevo+ or
    /// a Mevo Gen2, not the Xi or the X2.
    fn takes_club(&self) -> bool {
        self.model == DeviceModel::Mevo
    }

    /// Whether a change can be configured at once: the device is armed
    /// (no shot open) and no alignment is under way or asked for.
    fn can_reconfigure(&self) -> bool {
        self.client.is_armed() && !self.aligning && !self.align_wanted
    }

    fn take_hints(&mut self, hints: TurnHints, out: &mut Events<'_>) {
        let takes_club = self.takes_club();
        if hints.handedness.is_some() || (hints.club.is_some() && !takes_club) {
            out.log(
                Level::Debug,
                if takes_club {
                    format!(
                        "handedness {:?} doesn't apply to the device",
                        hints.handedness
                    )
                } else {
                    format!(
                        "handedness {:?} and club {:?} don't apply to the device",
                        hints.handedness, hints.club
                    )
                },
            );
        }
        let mode_now = hints.mode.is_some_and(|new| self.take_mode(new, out));
        let club_now = takes_club && self.take_club(hints.club, out);
        if mode_now || club_now {
            self.queue_change(mode_now, club_now, out);
        }
    }

    /// Take a mode hint. Returns whether the mode is to be configured now;
    /// a change that has to wait is kept in `pending_mode`.
    fn take_mode(&mut self, new: Mode, out: &mut Events<'_>) -> bool {
        if new == self.mode && self.pending_mode.is_none() {
            return false;
        }
        let label = self.config.wire_label(self.model, new);
        if !self.config.changes_wire(self.model, self.mode, new) {
            out.log(
                Level::Info,
                format!(
                    "mode change: {} -> {new} -- device stays in {label}",
                    self.mode
                ),
            );
            self.mode = new;
            self.pending_mode = None;
            false
        } else if self.can_reconfigure() {
            out.log(
                Level::Info,
                format!("mode change: {} -> {new} wire={label}", self.mode),
            );
            self.mode = new;
            self.pending_mode = None;
            true
        } else {
            out.log(
                Level::Info,
                format!("deferred mode change to {new} (operation in progress)"),
            );
            self.pending_mode = Some(new);
            false
        }
    }

    /// Take the club of a hint (`None`: no club known). Returns whether the
    /// club category is to be written now; a change that has to wait is
    /// kept in `pending_club`. A club in the category the device has sends
    /// nothing and drops a waiting change.
    fn take_club(&mut self, club: Option<Club>, out: &mut Events<'_>) -> bool {
        let new = mevo_club(club);
        if new == self.club {
            if self.pending_club.take().is_some() {
                out.log(
                    Level::Debug,
                    format!("club {}: deferred club change dropped", club_name(club)),
                );
            }
            return false;
        }
        if self.pending_club == Some(new) {
            return false;
        }
        if self.can_reconfigure() {
            out.log(
                Level::Info,
                format!(
                    "club change: {} -> {} ({}) param 0x16={}",
                    club_label(self.club),
                    club_label(new),
                    club_name(club),
                    new.param_value()
                ),
            );
            self.club = new;
            self.pending_club = None;
            true
        } else {
            out.log(
                Level::Info,
                format!(
                    "deferred club change to {} ({}) (operation in progress)",
                    club_label(new),
                    club_name(club)
                ),
            );
            self.pending_club = Some(new);
            false
        }
    }

    // -- Connect -------------------------------------------------------------

    /// Report the handshake, then queue the configuration and arm for the
    /// detected model.
    fn handshake_done(&mut self, h: &HandshakeOutcome, out: &mut Events<'_>) {
        let dsp = &h.dsp.status;
        let battery = if dsp.is_decoded() {
            format!("{}%", dsp.battery_percent())
        } else {
            "unknown".to_owned()
        };
        let charging = dsp.is_decoded() && dsp.external_power();
        out.log(
            Level::Info,
            format!(
                "handshake complete: {} firmware {} | battery {battery}{} | tilt {:.1} roll {:.1}",
                self.identity.model.as_deref().unwrap_or("unknown model"),
                self.identity.firmware.as_deref().unwrap_or("unknown"),
                if charging { " (charging)" } else { "" },
                round_tenth(h.avr.status.tilt),
                round_tenth(-h.avr.status.roll),
            ),
        );
        // The whole device info text carries more than the firmware.
        out.log(
            Level::Trace,
            format!("AVR device info: {}", h.avr.dev_info.text),
        );
        let level = self.level;
        self.update_status(out, |s| {
            set_avr(s, &h.avr.status, level);
            set_dsp(s, dsp);
            set_ready(s, false);
        });

        if self.model == DeviceModel::Xi {
            out.log(
                Level::Info,
                format!(
                    "FlightScope Xi: configured for {}; ball type, tee height, track % and camera mode do not apply",
                    self.config.wire_label(self.model, self.mode)
                ),
            );
            self.queue_configure(out);
        } else if self.model == DeviceModel::X2 {
            out.log(
                Level::Info,
                format!(
                    "FlightScope X2: configured for {}; camera mode does not apply",
                    self.config.wire_label(self.model, self.mode)
                ),
            );
            self.queue_configure(out);
        } else {
            self.fusion_cam = match self.config.camera_mode() {
                CameraMode::Standard => None,
                CameraMode::Fusion => Some(CamConfig::fusion_preset()),
                CameraMode::RawFusion => Some(CamConfig::raw_fusion_preset()),
            };
            out.log(
                Level::Info,
                format!(
                    "club in hand: {} param 0x16={}",
                    club_label(self.club),
                    self.club.param_value()
                ),
            );
            out.phase("configuring");
            self.client.configure_avr(self.mevo_full_settings());
            self.client.configure_cam(CamConfig::warmup_preset());
            self.client.arm();
        }
    }

    // -- Poll ----------------------------------------------------------------

    /// The full settings for the current mode: on a Mevo with the club
    /// category, on an X2 without.
    fn mevo_full_settings(&self) -> crate::AvrSettings {
        let settings = self.config.mevo_full_settings(self.mode);
        if self.takes_club() {
            settings.with_club(self.club).into()
        } else {
            settings.into()
        }
    }

    /// Queue the connect configuration of an Xi or an X2, then an arm: the
    /// Xi's configuration (the full set on the connection's first one), the
    /// X2's full settings.
    fn queue_configure(&mut self, out: &mut Events<'_>) {
        out.phase("configuring");
        match self.model {
            DeviceModel::Xi => self.client.configure_xi(self.config.xi_settings(self.mode)),
            DeviceModel::Mevo | DeviceModel::X2 => {
                let settings = self.mevo_full_settings();
                self.client.configure_avr(settings);
            }
        }
        self.client.arm();
        self.update_status(out, |s| set_ready(s, false));
    }

    /// Queue a change, then an arm: the mode (`mode`; the Xi's mode block,
    /// a Mevo's or X2's mode alone) and the club category (`club`; the
    /// param 0x16 write alone). The client disarms an armed device before
    /// the first.
    fn queue_change(&mut self, mode: bool, club: bool, out: &mut Events<'_>) {
        out.phase("configuring");
        if mode {
            match self.model {
                DeviceModel::Xi => self.client.configure_xi(self.config.xi_settings(self.mode)),
                DeviceModel::Mevo | DeviceModel::X2 => self
                    .client
                    .configure_avr(self.config.mevo_mode_settings(self.mode)),
            }
        }
        if club {
            self.client.configure_club(self.club);
        }
        self.client.arm();
        self.update_status(out, |s| set_ready(s, false));
    }

    /// Apply a mode or club change that waited for the device to be idle.
    /// While aligning it keeps waiting, for the arm that ends the
    /// alignment.
    fn apply_pending(&mut self, out: &mut Events<'_>) {
        if self.aligning {
            return;
        }
        let mode = self.apply_pending_mode(out);
        let club = self.apply_pending_club(out);
        if mode || club {
            self.queue_change(mode, club, out);
        }
    }

    /// Take the mode change that waited, if any. Returns whether it changes
    /// what is sent.
    fn apply_pending_mode(&mut self, out: &mut Events<'_>) -> bool {
        let Some(target) = self.pending_mode.take() else {
            return false;
        };
        let label = self.config.wire_label(self.model, target);
        let changes = self.config.changes_wire(self.model, self.mode, target);
        self.mode = target;
        if !changes {
            out.log(
                Level::Info,
                format!("deferred mode change to {target} -- device stays in {label}"),
            );
            return false;
        }
        out.log(
            Level::Info,
            format!("applying deferred mode change to {target} wire={label}"),
        );
        true
    }

    /// Take the club category change that waited, if any. Returns whether
    /// it is to be written.
    fn apply_pending_club(&mut self, out: &mut Events<'_>) -> bool {
        let Some(target) = self.pending_club.take() else {
            return false;
        };
        if target == self.club {
            return false;
        }
        out.log(
            Level::Info,
            format!(
                "applying deferred club change to {} param 0x16={}",
                club_label(target),
                target.param_value()
            ),
        );
        self.club = target;
        true
    }

    /// Apply the Fusion camera config once the camera has warmed up, between
    /// shots and not while aligning.
    fn apply_fusion_cam(&mut self, now: Instant, out: &mut Events<'_>) {
        if self.fusion_on || self.aligning || self.shot.is_some() || !self.warmed_up(now) {
            return;
        }
        if let Some(cam) = self.fusion_cam.clone() {
            out.log(
                Level::Info,
                "camera warmup complete -- applying the Fusion config",
            );
            out.phase("configuring");
            self.fusion_on = true;
            self.client.configure_cam(cam);
            self.client.arm();
            self.update_status(out, |s| set_ready(s, false));
        }
    }

    /// Whether the camera has run in standard mode for [`camera::WARMUP`]
    /// at `now`, so it accepts a Fusion config.
    fn warmed_up(&self, now: Instant) -> bool {
        now.saturating_duration_since(self.standard_since) >= camera::WARMUP
    }

    /// Whether alignment applies to the device: a Mevo+ or a Mevo Gen2.
    fn aligns(&self) -> bool {
        self.mevo_plus_or_gen2()
    }

    /// Whether the device is a Mevo+ or a Mevo Gen2: alignment applies, and
    /// the measured flags of its spin and club results are read.
    fn mevo_plus_or_gen2(&self) -> bool {
        self.model == DeviceModel::Mevo
            && matches!(self.gen_, Some(DeviceGen::MevoPlus | DeviceGen::Gen2))
    }

    /// Bring the device to the alignment the host last asked for. Starting
    /// queues the alignment config (the client disarms an armed device
    /// first) and no arm; a camera in Fusion goes into standard mode, so
    /// its warmup starts again at `now`. Stopping queues the camera config
    /// the camera mode calls for and an arm: the standard config, or the
    /// Fusion config once the camera is warmed up at `now` (before then,
    /// the standard config, and the Fusion config follows once it is).
    /// A start waits while a shot is open, so the disarm does not land
    /// mid-shot and the shot's own re-arm does not follow it. While
    /// aligning, the client keeps polling status on the disarmed device so
    /// the session does not go stale.
    fn apply_alignment(&mut self, now: Instant, out: &mut Events<'_>) {
        if self.align_wanted == self.aligning || (self.align_wanted && self.shot.is_some()) {
            return;
        }
        self.aligning = self.align_wanted;
        if self.aligning {
            if self.fusion_on {
                self.fusion_on = false;
                self.standard_since = now;
            }
            out.log(
                Level::Info,
                "alignment started -- camera streaming at 20 fps, device disarmed",
            );
            out.phase("aligning");
            self.client.configure_cam(CamConfig::alignment_preset());
        } else {
            let fusion = self.fusion_cam.clone().filter(|_| self.warmed_up(now));
            self.fusion_on = fusion.is_some();
            out.log(
                Level::Info,
                format!(
                    "alignment stopped -- applying the {} camera config",
                    if self.fusion_on { "Fusion" } else { "standard" }
                ),
            );
            out.phase("configuring");
            self.client
                .configure_cam(fusion.unwrap_or_else(CamConfig::warmup_preset));
            self.client.arm();
        }
        self.update_status(out, |s| set_ready(s, false));
    }

    fn on_event(&mut self, event: BinaryEvent, out: &mut Events<'_>) {
        match event {
            BinaryEvent::Handshake(_) => {}
            BinaryEvent::Disarmed => {
                out.log(Level::Info, "device disarmed (preparing for reconfigure)");
            }
            BinaryEvent::Configured => {
                let wire = self.config.wire_label(self.model, self.mode);
                out.log(Level::Info, format!("device configured (mode={wire})"));
            }
            // An arm queued before an alignment started: the alignment
            // config that follows disarms the device again.
            BinaryEvent::Armed if self.aligning => {
                out.log(Level::Info, "armed -- disarming again for alignment");
            }
            BinaryEvent::Armed => {
                let wire = self.config.wire_label(self.model, self.mode);
                out.log(
                    Level::Info,
                    format!("armed -- mode={wire} -- waiting for shots"),
                );
                out.phase("measuring");
                self.update_status(out, |s| set_ready(s, true));
                self.apply_pending(out);
            }
            BinaryEvent::Trigger => self.on_trigger(out),
            BinaryEvent::ShotDatum(datum) => self.on_datum(datum, out),
            BinaryEvent::ShotComplete(_) => {
                self.finish_shot(out);
                // The client re-arms after a shot and reports the completed
                // shot rather than an `Armed` event. While aligning, the
                // alignment config that follows disarms it again.
                let ready = !self.aligning;
                self.update_status(out, |s| set_ready(s, ready));
                self.apply_pending(out);
            }
            BinaryEvent::Keepalive(status) => {
                let level = self.level;
                self.update_status(out, |s| {
                    if let Some(avr) = &status.avr {
                        set_avr(s, avr, level);
                    }
                    if let Some(dsp) = &status.dsp {
                        set_dsp(s, dsp);
                    }
                });
            }
            BinaryEvent::StepRefused(env) => {
                out.log(
                    Level::Warn,
                    format!(
                        "device refused a step, continuing: {} 0x{:02X} {}",
                        env.src,
                        env.type_id,
                        hex(&env.raw)
                    ),
                );
            }
            BinaryEvent::CameraSetupUnfinished {
                step,
                fusion,
                refused,
            } => self.camera_setup_unfinished(step, fusion, refused.as_ref(), out),
            BinaryEvent::Message(env) => match &env.message {
                Message::DspStatus(dsp) => self.update_status(out, |s| set_dsp(s, dsp)),
                Message::AvrStatus(avr) => {
                    let level = self.level;
                    self.update_status(out, |s| set_avr(s, avr, level));
                }
                _ => {}
            },
        }
    }

    /// The device did not finish a camera setup: the session carries on
    /// (the arm that follows it runs), with the camera as the device has it.
    /// Neither Fusion mode is retried in this session.
    fn camera_setup_unfinished(
        &mut self,
        step: &str,
        fusion: bool,
        refused: Option<&Envelope>,
        out: &mut Events<'_>,
    ) {
        let how = refused.map_or_else(
            || "no answer".to_owned(),
            |env| {
                format!(
                    "refused: {} 0x{:02X} {}",
                    env.src,
                    env.type_id,
                    hex(&env.raw)
                )
            },
        );
        if fusion {
            self.fusion_cam = None;
            self.fusion_on = false;
        }
        let kind = if fusion { "Fusion camera" } else { "camera" };
        out.log(
            Level::Warn,
            format!("device did not finish the {kind} setup at {step} ({how}), continuing"),
        );
        let device = self.identity.model.as_deref().unwrap_or("device");
        let text = if fusion {
            format!(
                "The {device} didn't finish the Fusion camera setup, so it stays in standard camera mode. Check that the Pro Package is on, or try the other Fusion camera mode."
            )
        } else {
            format!(
                "The {device} didn't finish the camera setup, so the camera stays as it started."
            )
        };
        out.alert(Severity::Warn, text);
    }

    fn on_trigger(&mut self, out: &mut Events<'_>) {
        // The device triggered again before it finished the open shot: that
        // shot ends here, with what it already sent and a full result still
        // waiting for its spin result.
        if let Some(mut open) = self.shot.take() {
            out.log(
                Level::Debug,
                format!(
                    "shot #{} ended by a new trigger before the device finished it",
                    open.key.shot_number
                ),
            );
            self.release_held(&mut open, out);
            out.shot_finished(open.key);
        }
        let key = self.ids.next_key();
        out.log(
            Level::Debug,
            format!("ball trigger detected -- shot #{}", key.shot_number),
        );
        out.shot_trigger(key.clone(), flightrelay::utc_ms());
        self.shot = Some(Shot {
            key,
            mode: self.mode,
            had_d4: false,
            held: None,
            spin_estimated: None,
            e8: None,
            club: None,
            club_sent: false,
        });
        self.update_status(out, |s| set_ready(s, false));
    }

    fn on_datum(&mut self, datum: ShotDatum, out: &mut Events<'_>) {
        let spin_source = self.spin_source.get();
        let model = self.model;
        let flags = self.mevo_plus_or_gen2();
        let Some(shot) = self.shot.as_mut() else {
            return;
        };
        match datum {
            ShotDatum::Flight(d4) if d4.is_model_failure() => {
                // The device's distance model failed (e.g. an outdoor
                // full-flight shot into a screen): treat the shot as having
                // no full result, so the early result can stand in.
                out.log(
                    Level::Warn,
                    format!(
                        "shot #{} D4 dropped: launch speed {} (distance model failed) -- 0x{:02X} {}",
                        shot.key.shot_number,
                        d4.launch_speed,
                        TYPE_FLIGHT_RESULT,
                        hex(&self.results.d4),
                    ),
                );
            }
            // Each lifecycle event goes out once: a later full result of
            // the same shot is not sent.
            ShotDatum::Flight(_) if shot.had_d4 => {}
            ShotDatum::Flight(d4) => {
                shot.had_d4 = true;
                match shot.spin_estimated {
                    // A Mevo+ or Gen2 sends the spin result right after the
                    // full result; it says whether the spin is measured.
                    None if flags => shot.held = Some(d4),
                    estimated => {
                        send_full(shot, &d4, model, spin_source, estimated == Some(true), out)
                    }
                }
            }
            ShotDatum::FlightV1(e8) => shot.e8 = Some(e8),
            ShotDatum::Club(_) if shot.club_sent => {}
            ShotDatum::Club(ed) => {
                let mut club = convert::club_data(&ed);
                if flags && !ed.club_angles_measured() {
                    drop_club_angles(&mut club);
                }
                if shot.had_d4 && shot.held.is_none() {
                    shot.club_sent = true;
                    out.club(shot.key.clone(), club);
                } else {
                    shot.club = Some(club);
                }
            }
            // The shot's first spin result decides; a later one changes
            // nothing.
            ShotDatum::Spin(ef) if flags && shot.spin_estimated.is_none() => {
                let estimated = ef.spin_estimated();
                shot.spin_estimated = Some(estimated);
                if let Some(d4) = shot.held.take() {
                    send_full(shot, &d4, model, spin_source, estimated, out);
                }
            }
            ShotDatum::Spin(_) => {}
        }
    }

    /// Send the full result `shot` holds, if any, with its spin as measured:
    /// the shot ended before its spin result arrived.
    fn release_held(&self, shot: &mut Shot, out: &mut Events<'_>) {
        if let Some(d4) = shot.held.take() {
            send_full(shot, &d4, self.model, self.spin_source.get(), false, out);
        }
    }

    /// Send what the finished shot still sends (a full result still waiting
    /// for its spin result, the early result's ball, the club data held
    /// back, or an alert), then `shot.finished`.
    fn finish_shot(&mut self, out: &mut Events<'_>) {
        let Some(mut shot) = self.shot.take() else {
            return;
        };
        self.release_held(&mut shot, out);
        let n = shot.key.shot_number;
        let mut club = shot.club;
        if !shot.had_d4 {
            match shot.e8 {
                Some(e8) if e8.is_no_read() => {
                    club = None;
                    out.log(
                        Level::Warn,
                        format!(
                            "shot #{n} not read: E8 ball speed {} and no D4 -- 0x{:02X} {}",
                            e8.ball_velocity,
                            TYPE_FLIGHT_RESULT_V1,
                            hex(&self.results.e8),
                        ),
                    );
                    out.alert(
                        Severity::Warn,
                        format!(
                            "Shot #{n}: {} didn't track the ball (no read)",
                            self.model.label()
                        ),
                    );
                }
                _ if !self.config.use_estimated() => {
                    out.log(
                        Level::Info,
                        format!(
                            "shot #{n} had only E8 (estimated) -- skipped (use_estimated=false)"
                        ),
                    );
                }
                Some(e8) => {
                    let launch = convert::early_launch(&e8);
                    let flight = convert::early_flight_result(&e8);
                    out.log(
                        Level::Info,
                        format!(
                            "shot #{n} (E8): ball={:.1}mph VLA={:.1} HLA={:.1} carry={:.1}yd",
                            launch
                                .launch_speed
                                .map_or(0.0, flightrelay::Velocity::as_mph),
                            launch.launch_elevation.unwrap_or(0.0),
                            launch.launch_azimuth.unwrap_or(0.0),
                            flight
                                .carry_distance
                                .map_or(0.0, flightrelay::Distance::as_yards),
                        ),
                    );
                    out.launch(shot.key.clone(), launch);
                    out.flight(shot.key.clone(), flight);
                }
                None => {
                    out.log(
                        Level::Warn,
                        format!("shot #{n} processed but no flight result (D4 or E8)"),
                    );
                    out.alert(
                        Severity::Warn,
                        format!("Shot #{n} triggered but no flight result produced"),
                    );
                }
            }
        }
        if let Some(club) = club {
            out.club(shot.key.clone(), club);
        }
        out.shot_finished(shot.key);
    }

    /// Change the status and send the whole of it.
    fn update_status(&mut self, out: &mut Events<'_>, change: impl FnOnce(&mut DeviceStatus)) {
        change(&mut self.status);
        out.status(self.status.clone());
    }
}

impl<S: Read + Write> FrpSession for MevoSession<S> {
    type Error = Error;
    type Action = MevoAction;

    /// Handle what the device sent and what is due at `now`: one poll of the
    /// client, whose event (if any) goes out as FRP events. Returns
    /// [`Activity::Active`] after an event, [`Activity::Idle`] when there was
    /// none. The session ends with [`Error::Stale`] once nothing has arrived
    /// for 10 seconds before `now`.
    fn step(&mut self, now: Instant, out: &mut Events<'_>) -> Result<Activity, Error> {
        self.apply_alignment(now, out);
        self.apply_fusion_cam(now, out);
        let polled = self.client.poll_at(now);
        if self.wire.emit(out, &mut self.results, true) {
            self.last_event = now;
        }
        let next = match polled {
            Ok(Some(event)) => {
                self.last_event = now;
                self.on_event(event, out);
                Activity::Active
            }
            Ok(None) => Activity::Idle,
            Err(e @ (ConnError::Wire(_) | ConnError::Protocol(_))) => {
                could_not_process(out, &e);
                Activity::Idle
            }
            Err(e) => return Err(e.into()),
        };
        if now.saturating_duration_since(self.last_event) >= STALE_TIMEOUT {
            return Err(Error::Stale);
        }
        Ok(next)
    }

    /// Take the mode and club of a new `golfer.turn`'s hints. A mode that
    /// changes what is sent to the device reconfigures and re-arms it (at
    /// once when it is armed, else once it is idle); one that does not (Xi
    /// chipping and putting) is only recorded. No mode hint keeps the mode
    /// the device has. On a Mevo+ or a Mevo Gen2, a club in another
    /// category writes param 0x16 the same way. The device has no
    /// handedness setting.
    fn hints(&mut self, hints: &TurnHints, out: &mut Events<'_>) -> Result<(), Error> {
        self.take_hints(*hints, out);
        Ok(())
    }

    /// Start or stop alignment ([`MevoAction`]) on a Mevo+ or a Mevo Gen2
    /// (not yet confirmed on a Gen2); the next
    /// [`step`](Self::step) sends what it takes. Starting while aligning
    /// and stopping while not aligning do nothing. On any other model it
    /// logs that alignment doesn't apply.
    fn action(&mut self, action: &MevoAction, out: &mut Events<'_>) -> Result<(), Error> {
        if !self.aligns() {
            let device = self.identity.model.as_deref().unwrap_or("device");
            out.log(
                Level::Info,
                format!("{action:?}: alignment doesn't apply to the {device}"),
            );
            return Ok(());
        }
        let wanted = match action {
            MevoAction::StartAlignment => true,
            MevoAction::StopAlignment => false,
        };
        if wanted == self.align_wanted {
            out.log(
                Level::Debug,
                format!(
                    "{action:?}: already {}",
                    if wanted { "aligning" } else { "not aligning" }
                ),
            );
        }
        self.align_wanted = wanted;
        Ok(())
    }

    fn identity(&self) -> &DeviceIdentity {
        &self.identity
    }

    /// Send the frames still collected, then drop the connection.
    fn close(mut self, out: &mut Events<'_>) {
        self.wire.emit(out, &mut self.results, true);
    }
}

/// The Mevo club category of the club in hand (`None`: no club known): the
/// driver (and mini driver), the fairway woods, hybrids and irons, the
/// wedges (pitching, gap, sand and lob), and the putter or any other club.
fn mevo_club(club: Option<Club>) -> MevoClub {
    match club {
        Some(Club::Driver | Club::MiniDriver) => MevoClub::Driver,
        Some(
            Club::Wood2
            | Club::Wood3
            | Club::Wood4
            | Club::Wood5
            | Club::Wood6
            | Club::Wood7
            | Club::Wood8
            | Club::Wood9
            | Club::Hybrid1
            | Club::Hybrid2
            | Club::Hybrid3
            | Club::Hybrid4
            | Club::Hybrid5
            | Club::Hybrid6
            | Club::Hybrid7
            | Club::Hybrid8
            | Club::Hybrid9
            | Club::Iron1
            | Club::Iron2
            | Club::Iron3
            | Club::Iron4
            | Club::Iron5
            | Club::Iron6
            | Club::Iron7
            | Club::Iron8
            | Club::Iron9,
        ) => MevoClub::WoodOrIron,
        Some(Club::PitchingWedge | Club::GapWedge | Club::SandWedge | Club::LobWedge) => {
            MevoClub::Wedge
        }
        _ => MevoClub::Other,
    }
}

/// A club category for log lines.
fn club_label(club: MevoClub) -> &'static str {
    match club {
        MevoClub::Driver => "driver",
        MevoClub::WoodOrIron => "wood/hybrid/iron",
        MevoClub::Wedge => "wedge",
        _ => "putter/none",
    }
}

/// A club hint for log lines: its code, or `none`.
fn club_name(club: Option<Club>) -> String {
    club.map_or_else(|| "none".to_owned(), |c| c.to_string())
}

/// `v` as printed with one decimal, the device's resolution, so a change
/// below it leaves the status as it was; `+ 0.0` turns a negative zero into
/// zero.
fn round_tenth(v: f64) -> f64 {
    format!("{v:.1}").parse().unwrap_or(v) + 0.0
}

/// The blockers: none when ready, `not_armed` otherwise.
fn set_ready(status: &mut DeviceStatus, ready: bool) {
    status.blockers = if ready {
        Vec::new()
    } else {
        vec![blockers::NOT_ARMED.to_owned()]
    };
}

/// The tilt and roll ranges a FlightScope model should be set up within,
/// in degrees, each including its ends (the table in the [module
/// docs](self)).
#[derive(Debug, Clone, Copy, PartialEq)]
struct LevelLimits {
    /// Lowest and highest tilt.
    tilt: (f32, f32),
    /// Lowest and highest roll.
    roll: (f32, f32),
}

impl LevelLimits {
    /// The ranges for a Mevo+.
    const MEVO_PLUS: Self = Self {
        tilt: (10.5, 13.5),
        roll: (-1.5, 1.5),
    };
    /// The ranges for a Mevo Gen2.
    const GEN2: Self = Self {
        tilt: (10.0, 16.0),
        roll: (-2.5, 2.5),
    };
    /// The ranges for an Xi.
    const XI: Self = Self {
        tilt: (8.5, 11.5),
        roll: (-1.5, 1.5),
    };

    /// The ranges for a detected model and, on a Mevo, its generation;
    /// `None` for a Mevo of another or unknown generation.
    #[must_use]
    fn for_device(model: DeviceModel, gen_: Option<DeviceGen>) -> Option<Self> {
        match (model, gen_) {
            (DeviceModel::Xi, _) => Some(Self::XI),
            (DeviceModel::Mevo, Some(DeviceGen::MevoPlus)) => Some(Self::MEVO_PLUS),
            (DeviceModel::Mevo, Some(DeviceGen::Gen2)) => Some(Self::GEN2),
            (DeviceModel::Mevo | DeviceModel::X2, _) => None,
        }
    }

    /// Whether `tilt` (degrees) is outside the tilt range.
    #[must_use]
    fn tilt_out_of_range(&self, tilt: f64) -> bool {
        !within(tilt, self.tilt)
    }

    /// Whether `roll` (degrees, positive as the telemetry shows it) is
    /// outside the roll range.
    #[must_use]
    fn roll_out_of_range(&self, roll: f64) -> bool {
        !within(roll, self.roll)
    }
}

/// Whether `v`, at single precision, is within `lo..=hi`; never for NaN.
fn within(v: f64, (lo, hi): (f32, f32)) -> bool {
    // The device's angles are single precision; comparing at that precision
    // keeps a reading that only rounds onto an end inside the range.
    #[allow(clippy::cast_possible_truncation)]
    let v = v as f32;
    lo <= v && v <= hi
}

/// The `tilt` and `roll` telemetry from an AVR status: degrees, one
/// decimal, e.g. `"12.4°"` (the device reports roll with the opposite
/// sign). With `level`, each is flagged while outside its range and
/// unflagged once back inside; without, neither is flagged.
fn set_avr(status: &mut DeviceStatus, avr: &AvrStatus, level: Option<LevelLimits>) {
    let degrees = |v: f64| format!("{:.1}°", round_tenth(v));
    let roll = -avr.roll;
    status
        .telemetry
        .insert("tilt".to_owned(), degrees(avr.tilt));
    status.telemetry.insert("roll".to_owned(), degrees(roll));
    let flag = |status: &mut DeviceStatus, key: &str, out: bool| {
        if out {
            status.flagged.insert(key.to_owned());
        } else {
            status.flagged.remove(key);
        }
    };
    flag(
        status,
        "tilt",
        level.is_some_and(|l| l.tilt_out_of_range(avr.tilt)),
    );
    flag(
        status,
        "roll",
        level.is_some_and(|l| l.roll_out_of_range(roll)),
    );
}

/// The battery charge, `temp_c` and `external_power` from a DSP status
/// whose layout is decoded; for a status that is not decoded, no battery
/// and `"unknown"` for both keys.
fn set_dsp(status: &mut DeviceStatus, dsp: &DspStatus) {
    let (temp_c, external_power) = if dsp.is_decoded() {
        status.battery_pct = Some(dsp.battery_percent());
        (
            format!("{:.1}", dsp.temperature_c()),
            dsp.external_power().to_string(),
        )
    } else {
        status.battery_pct = None;
        ("unknown".to_owned(), "unknown".to_owned())
    };
    status.telemetry.insert("temp_c".to_owned(), temp_c);
    status
        .telemetry
        .insert("external_power".to_owned(), external_power);
}

/// Log a message the session could not process and raise an alert; the
/// session carries on. The alert and the warning name the error without its
/// bytes, which can carry identity (a short status or device info frame);
/// the bytes go to the audit log only.
fn could_not_process(out: &mut Events<'_>, e: &ConnError) {
    let text = e.describe();
    out.log(Level::Warn, format!("could not process message: {text}"));
    out.alert(Severity::Warn, format!("Could not process message: {text}"));
    match e {
        ConnError::Wire(w) => {
            if let Some(payload) = w.payload() {
                out.audit(RawDir::Rx, "undecoded", payload);
            }
        }
        e => out.log(Level::Trace, format!("could not process message: {e}")),
    }
}

/// Send a full result's launch, its flight result (unless the result is
/// launch-only) and the club data `shot` holds. With `estimated` the launch
/// carries no spin and the flight result carries the full result's spin in
/// `assumed`.
fn send_full(
    shot: &mut Shot,
    d4: &FlightResult,
    model: DeviceModel,
    spin_source: SpinSource,
    estimated: bool,
    out: &mut Events<'_>,
) {
    let only = convert::launch_only(d4);
    let mut launch = convert::launch(d4);
    if only || estimated {
        launch.backspin_rpm = None;
        launch.sidespin_rpm = None;
        launch.total_spin_rpm = None;
        launch.spin_axis = None;
    }
    let mut label = if only {
        "none (launch only)"
    } else if estimated {
        "estimated (in the flight's assumed)"
    } else {
        "D4"
    };
    if model == DeviceModel::Xi {
        let (spin, l) = xi_spin(spin_source, shot.mode, d4, shot.e8.as_ref());
        if let Some(spin) = spin {
            spin.apply(&mut launch);
            label = l;
        } else if !only {
            label = l;
        }
    }
    out.log(Level::Info, shot_line(&shot.key, "D4", &launch, d4, label));
    out.launch(shot.key.clone(), launch);
    if !only {
        let mut flight = convert::flight_result(d4);
        if estimated {
            flight.assumed = Some(convert::assumed_spin(d4));
        }
        out.flight(shot.key.clone(), flight);
    }
    if let Some(club) = shot.club.take() {
        shot.club_sent = true;
        out.club(shot.key.clone(), club);
    }
}

/// Leave out of `club` the angles the device did not measure: face angle,
/// path, attack angle and dynamic loft.
fn drop_club_angles(club: &mut ClubData) {
    club.face_angle = None;
    club.path = None;
    club.attack_angle = None;
    club.dynamic_loft = None;
}

/// The info log line of a shot's full result.
fn shot_line(key: &ShotKey, kind: &str, launch: &Launch, d4: &FlightResult, spin: &str) -> String {
    format!(
        "shot #{} ({kind}): ball={:.1}mph VLA={:.1} HLA={:.1} carry={:.1}yd back={} side={} total={} spin={spin}",
        key.shot_number,
        launch
            .launch_speed
            .map_or(0.0, flightrelay::Velocity::as_mph),
        launch.launch_elevation.unwrap_or(0.0),
        launch.launch_azimuth.unwrap_or(0.0),
        flightrelay::Distance::Meters(d4.carry_distance).as_yards(),
        rpm(launch.backspin_rpm),
        rpm(launch.sidespin_rpm),
        rpm(launch.total_spin_rpm),
    )
}

fn rpm(v: Option<i32>) -> String {
    v.map_or_else(|| "-".to_owned(), |v| format!("{v}rpm"))
}

/// The spin an Xi shot sends in place of the full result's ([`xi_spin`]).
/// Both are the device's readings: splitting the early-result total by the
/// full result's axis only expresses it as the other spin pair.
#[derive(Debug, Clone, Copy, PartialEq)]
enum XiSpin {
    /// The early-result total and the full result's axis (FRP sign,
    /// degrees), with the backspin and FRP sidespin they split into.
    Components {
        back: i32,
        side: i32,
        total: i32,
        axis: f64,
    },
    /// The early-result total alone: the shot has no axis to split it by.
    Total(i32),
}

impl XiSpin {
    /// Put this spin on `launch` in place of the full result's.
    fn apply(self, launch: &mut Launch) {
        launch.total_spin_rpm = None;
        launch.spin_axis = None;
        match self {
            Self::Components {
                back,
                side,
                total,
                axis,
            } => {
                launch.backspin_rpm = Some(back);
                launch.sidespin_rpm = Some(side);
                launch.total_spin_rpm = Some(total);
                launch.spin_axis = Some(axis);
            }
            Self::Total(total) => {
                launch.backspin_rpm = None;
                launch.sidespin_rpm = None;
                launch.total_spin_rpm = Some(total);
            }
        }
    }
}

/// Xi spin for `source`: the spin to use instead of the full result's, or
/// `None` to keep it, and a label naming the source for the log line.
///
/// `D4` keeps the full result's. `E8` takes the total from the early
/// result's backspin; when the shot has club data (club speed plus attack
/// angle or path) and a full-result backspin, the total is split by the full
/// result's spin axis (clamped to ±90° so backspin never turns negative),
/// otherwise it goes out alone. `E8` keeps the full result's spin when there
/// is no early-result backspin, a missing value. `Auto` is `E8` when `mode`
/// (the mode at the trigger) is full swing, else `D4`.
fn xi_spin(
    source: SpinSource,
    mode: Mode,
    d4: &FlightResult,
    e8: Option<&FlightResultV1>,
) -> (Option<XiSpin>, &'static str) {
    match source {
        SpinSource::D4 => (None, "D4"),
        SpinSource::E8 => xi_spin_e8(d4, e8),
        SpinSource::Auto if mode == Mode::Full => {
            let (spin, label) = xi_spin_e8(d4, e8);
            let label = match label {
                "D4 (no E8 spin)" => "D4 (no E8 spin) (auto)",
                "E8 total, no axis" => "E8 total, no axis (auto)",
                _ => "E8 total, D4 axis (auto)",
            };
            (spin, label)
        }
        SpinSource::Auto => (None, "D4 (auto)"),
    }
}

/// The `E8` rule of [`xi_spin`].
#[allow(clippy::cast_possible_truncation)] // |total| fits an i32, so its parts do
fn xi_spin_e8(d4: &FlightResult, e8: Option<&FlightResultV1>) -> (Option<XiSpin>, &'static str) {
    let Some(e8) = e8.filter(|e8| e8.backspin_rpm > 0) else {
        return (None, "D4 (no E8 spin)");
    };
    let has_club_data =
        d4.clubhead_speed > 0.0 && (d4.club_attack_angle != 0.0 || d4.club_strike_direction != 0.0);
    if !(has_club_data && d4.backspin_rpm > 0) {
        return (Some(XiSpin::Total(e8.backspin_rpm)), "E8 total, no axis");
    }
    let total = f64::from(e8.backspin_rpm);
    let axis = f64::from(d4.sidespin_rpm)
        .atan2(f64::from(d4.backspin_rpm))
        .clamp(-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2);
    let back = (total * axis.cos()).round() as i32;
    let side = -(total * axis.sin()).round() as i32;
    let spin = XiSpin::Components {
        back,
        side,
        total: e8.backspin_rpm,
        // The device's axis is positive to the left; FRP's to the right.
        axis: -axis.to_degrees(),
    };
    (Some(spin), "E8 total, D4 axis")
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .fold(String::with_capacity(bytes.len() * 2), |mut s, b| {
            let _ = write!(s, "{b:02X}");
            s
        })
}

#[cfg(test)]
mod tests;
