//! Whole driver sessions on [`FakeDevice`], through
//! [`Mevo::connect_with`].

use std::cell::Cell;
use std::io;
use std::rc::Rc;
use std::time::Duration;

use flightrelay::Basis;
use flightrelay::config::DriverConfig;
use flightrelay::driver::{DeviceEvent, FrpDriver, Level, TurnHints};
use flightrelay::testing::{
    TestHost, alerts, clubs, flights, kinds, launches, raw_frames, status, statuses,
};
use flightrelay::{FrpBody, Mode, RawDir, Severity, Source};

use super::*;
use crate::addr::BusAddr;
use crate::client::CAMERA_SETUP_TIMEOUT;
use crate::config::{Config, SpinSource};
use crate::protocol::{
    TYPE_CLUB_RESULT, TYPE_FLIGHT_RESULT, TYPE_FLIGHT_RESULT_V1, TYPE_SHOT_TEXT, TYPE_SPIN_RESULT,
};
use crate::testing::{CameraFault, FakeDevice, Shot as FakeShot, fixtures};

/// A host for one test: the SDK's test host (its clock moves only when a
/// test steps it), and every event the driver emitted.
struct Run {
    host: TestHost,
    events: Vec<DeviceEvent>,
}

/// How much host time [`Run::poll_until`] steps through before it gives up.
const GIVE_UP: Duration = Duration::from_secs(10);

impl Run {
    fn new() -> Self {
        Self::on(TestHost::new())
    }

    fn on(host: TestHost) -> Self {
        host.flags.set_wants_raw(true);
        Self {
            host,
            events: Vec::new(),
        }
    }

    /// Move what the host collected into `events`.
    fn collect(&mut self) {
        self.events.extend(self.host.take());
    }

    fn connect<S: Read + Write>(
        &mut self,
        driver: &mut Mevo,
        stream: S,
        hints: TurnHints,
    ) -> Result<MevoSession<S>, Error> {
        self.host = std::mem::take(&mut self.host).with_hints(hints);
        let session = self
            .host
            .connect_with(|ctx| driver.connect_with(ctx, stream));
        self.collect();
        session
    }

    /// One step at the host's time.
    fn step<S: Read + Write>(&mut self, session: &mut MevoSession<S>) -> Result<Activity, Error> {
        let next = self.host.with(|now, out| session.step(now, out));
        self.collect();
        next
    }

    /// Step through 10 ms of host time.
    fn poll<S: Read + Write>(&mut self, session: &mut MevoSession<S>) -> Result<(), Error> {
        self.poll_for(session, Duration::from_millis(10))
    }

    /// Step through `d` of host time.
    fn poll_for<S: Read + Write>(
        &mut self,
        session: &mut MevoSession<S>,
        d: Duration,
    ) -> Result<(), Error> {
        let done = self.host.run_for(d, |now, out| session.step(now, out));
        self.collect();
        done
    }

    /// Step until an event matching `pred` arrives ([`GIVE_UP`] of host time
    /// at most).
    fn poll_until<S: Read + Write>(
        &mut self,
        session: &mut MevoSession<S>,
        pred: impl Fn(&DeviceEvent) -> bool,
    ) {
        let start = self.events.len();
        let give_up = self.host.now() + GIVE_UP;
        while self.host.now() < give_up {
            let next = self.step(session).expect("step");
            if self.events[start..].iter().any(&pred) {
                return;
            }
            if next == Activity::Idle {
                self.host.advance(IDLE);
            }
        }
        panic!("event not seen; got {:#?}", &self.events[start..]);
    }

    /// Step until the device is armed and ready.
    fn armed<S: Read + Write>(&mut self, session: &mut MevoSession<S>) {
        self.poll_until(session, is_ready);
    }

    /// Push `shot` and step until it has finished; return the shot's
    /// events.
    fn shot(
        &mut self,
        device: &FakeDevice,
        session: &mut MevoSession<impl Read + Write>,
        shot: &FakeShot,
    ) -> Vec<DeviceEvent> {
        let start = self.events.len();
        device.push_shot(shot);
        self.poll_until(session, |e| {
            matches!(e, DeviceEvent::Frp(FrpBody::ShotFinished(_)))
        });
        // The device is ready again once the shot is done.
        let finished = start
            + self.events[start..]
                .iter()
                .position(|e| matches!(e, DeviceEvent::Frp(FrpBody::ShotFinished(_))))
                .expect("finished");
        if !self.events[finished..].iter().any(is_ready) {
            self.poll_until(session, is_ready);
        }
        self.events[start..].to_vec()
    }

    /// Hand `session` the hints of a new turn.
    fn hints<S: Read + Write>(&mut self, session: &mut MevoSession<S>, hints: &TurnHints) {
        self.host
            .with(|_, out| session.hints(hints, out))
            .expect("hints");
        self.collect();
    }

    /// Hand `session` a device-specific operation.
    fn action<S: Read + Write>(&mut self, session: &mut MevoSession<S>, action: MevoAction) {
        self.host
            .with(|_, out| session.action(&action, out))
            .expect("action");
        self.collect();
    }

    fn close<S: Read + Write>(&mut self, session: MevoSession<S>) {
        self.host.with(|_, out| session.close(out));
        self.collect();
    }
}

/// The kinds of what the driver sent, without its raw frames.
fn lifecycle(events: &[DeviceEvent]) -> Vec<&str> {
    let mut kinds = kinds(events);
    kinds.retain(|k| *k != "shot.raw");
    kinds
}

/// Whether `e` is a status with no blockers: armed and ready.
fn is_ready(e: &DeviceEvent) -> bool {
    matches!(e, DeviceEvent::Status(s) if s.blockers.is_empty())
}

fn driver(config: Config) -> Mevo {
    Mevo::new(config).expect("valid config")
}

fn full() -> TurnHints {
    TurnHints::default().with_mode(Mode::Full)
}

/// `payload` with the big-endian INT24 at `offset` set to `value`.
fn set_i24(payload: &mut [u8], offset: usize, value: i32) {
    let b = value.to_be_bytes();
    payload[offset..offset + 3].copy_from_slice(&b[1..]);
}

/// The Xi full swing's full result with no spin and no flight (carry,
/// flight time, apex, landing and spin all 0), launched at `elevation`
/// degrees.
fn d4_without_flight(elevation: f64) -> Vec<u8> {
    let mut d4 = fixtures::XI_SHOT_D4.to_vec();
    for offset in (25..70).step_by(3) {
        set_i24(&mut d4, offset, 0);
    }
    #[allow(clippy::cast_possible_truncation)]
    set_i24(&mut d4, 22, (elevation * 1000.0).round() as i32);
    d4
}

/// A shot whose only results are `d4` and the club result.
fn shot_with_d4(d4: Vec<u8>) -> FakeShot {
    FakeShot::new(
        40,
        BusAddr::Avr,
        [
            (TYPE_FLIGHT_RESULT, d4),
            (TYPE_CLUB_RESULT, fixtures::XI_SHOT_ED.to_vec()),
        ],
        fixtures::XI_SHOT_ED.to_vec(),
    )
}

/// The drawn Xi shot without club data: early and full result.
fn xi_draw() -> FakeShot {
    FakeShot::new(
        50,
        BusAddr::Avr,
        [
            (TYPE_FLIGHT_RESULT_V1, fixtures::XI_DRAW_E8.to_vec()),
            (TYPE_FLIGHT_RESULT, fixtures::XI_DRAW_D4.to_vec()),
        ],
        fixtures::XI_NO_READ_ED.to_vec(),
    )
}

/// An X2 is identified by its DSP device info (not as the Mevo+ its DSP
/// query reply suggests), gets the Mevo configuration without the camera,
/// and reports a shot; its `INDOOR ONLY` text and the shot's 0xE0 and 0xE1
/// summary frames change nothing.
#[test]
fn a_whole_x2_session_identifies_arms_and_reports_a_shot() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::x2();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");

    let id = session.identity().clone();
    assert_eq!(id.device, "FlightScope X2 (192.168.2.1:5100)");
    assert_eq!(id.model.as_deref(), Some("X2"));
    assert_eq!(id.label(), "FlightScope X2");
    assert_eq!(session.model(), DeviceModel::X2);

    run.armed(&mut session);
    assert!(device.sent().iter().all(|f| f.dest != BusAddr::Pi));
    let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    let pushed: Vec<u8> = device.pushed().iter().map(|f| f.type_id).collect();
    assert!(pushed.contains(&0xE0) && pushed.contains(&0xE1));
    assert!(
        device
            .pushed()
            .iter()
            .any(|f| f.type_id == 0xE3 && f.payload.ends_with(b"INDOOR ONLY\0"))
    );
}

#[test]
fn a_whole_xi_session_identifies_arms_and_reports_a_shot_once() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");

    let id = session.identity().clone();
    assert_eq!(id.device, "FlightScope Xi (192.168.2.1:5100)");
    assert_eq!(id.manufacturer.as_deref(), Some("FlightScope"));
    assert_eq!(id.model.as_deref(), Some("Xi"));
    assert_eq!(id.label, None);
    assert_eq!(id.label(), "FlightScope Xi");
    // The AVR's firmware, never the DSP device info.
    assert_eq!(id.firmware.as_deref(), Some("3.18 (Jan 1 2020)"));
    assert_eq!(session.model(), DeviceModel::Xi);
    assert_eq!(session.mode(), Mode::Full);

    run.armed(&mut session);
    let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    let key = match &shot
        .iter()
        .find(|e| matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_))))
    {
        Some(DeviceEvent::Frp(FrpBody::ShotTrigger(t))) => {
            assert!(t.timestamp.is_some_and(|t| t > 1_600_000_000_000));
            t.key.clone()
        }
        _ => unreachable!(),
    };
    assert_eq!(key.shot_number, 1);

    let launch = launches(&shot)[0].clone();
    assert_eq!(launch.backspin_rpm, Some(7127));
    assert_eq!(launch.sidespin_rpm, Some(652)); // curving right: FRP positive
    assert!(
        launch
            .launch_azimuth
            .is_some_and(|a| (a + 8.141).abs() < 1e-9)
    );
    assert!(launch.total_spin_rpm.is_some() && launch.spin_axis.is_some());
    let flight = flights(&shot).first().copied().expect("a flight result");
    assert_eq!(flight.basis, Basis::Modeled);
    // Landing 10.756 m left of the origin: FRP negative.
    assert!(
        flight
            .carry_offline
            .is_some_and(|d| (d.as_meters() + 10.756).abs() < 1e-9)
    );
    assert!(flight.descent_angle.is_some());
    let club = clubs(&shot).first().copied().expect("club data");
    assert!(club.path.is_some_and(|p| (p + 11.40).abs() < 0.01));

    // Ready drops at the trigger and comes back after the shot.
    let mut ready: Vec<bool> = statuses(&shot)
        .iter()
        .map(|s| s.blockers.is_empty())
        .collect();
    ready.dedup();
    assert_eq!(ready, [false, true]);

    // Going back to `not_armed` at the close is the host's.
    let before = run.events.len();
    run.close(session);
    assert!(statuses(&run.events[before..]).is_empty());
}

#[test]
fn the_identity_status_comes_before_the_first_shot_and_has_no_placeholders() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let statuses = statuses(&run.events);
    let first = &statuses[0];
    assert_eq!(first.blockers, [blockers::NOT_ARMED]);
    assert_eq!(first.telemetry["tilt"], "0.0°");
    assert!(first.telemetry.contains_key("roll"));
    // The Xi's status layout has no decoded battery, temperature or power.
    for s in &statuses {
        assert_eq!(s.battery_pct, None);
        assert_eq!(s.telemetry["temp_c"], "unknown");
        assert_eq!(s.telemetry["external_power"], "unknown");
    }
}

#[test]
fn club_data_waits_for_the_ball_and_the_launch_goes_out_at_the_full_result() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let club_first = FakeShot::new(
        60,
        BusAddr::Avr,
        [
            (TYPE_CLUB_RESULT, fixtures::XI_SHOT_ED.to_vec()),
            (TYPE_FLIGHT_RESULT_V1, fixtures::XI_SHOT_E8.to_vec()),
            (TYPE_FLIGHT_RESULT, fixtures::XI_SHOT_D4.to_vec()),
        ],
        fixtures::XI_SHOT_ED.to_vec(),
    );
    let shot = run.shot(&device, &mut session, &club_first);
    // The club result came first; it goes out after the ball.
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
}

#[test]
fn xi_acks_and_results_are_raw_frames_and_identity_frames_only_audit_lines() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    run.shot(&device, &mut session, &FakeShot::xi_full_swing());

    let frames = raw_frames(&run.events);
    for f in &frames {
        let label = f.label.as_deref().expect("label");
        let t = u8::from_str_radix(&label[..2], 16).expect("type");
        assert!(!carries_identity(t), "{label}");
        assert_eq!(f.seq, 0, "the host numbers frames");
        assert!(f.timestamp.is_some());
        assert_eq!(f.key, None);
    }
    let find = |label: &str, data: &[u8]| {
        frames
            .iter()
            .any(|f| f.label.as_deref() == Some(label) && f.data == data)
    };
    assert!(find("D4 AVR>APP", fixtures::XI_SHOT_D4));
    assert!(find("E8 AVR>APP", fixtures::XI_SHOT_E8));
    assert!(find("95 APP>AVR", &[0x02, 0x10, 0x54]), "D4 ack");
    assert!(find("95 APP>AVR", &[0x02, 0x10, 0x68]), "E8 ack");
    let ack = frames
        .iter()
        .find(|f| f.label.as_deref() == Some("95 APP>AVR"))
        .expect("an ack");
    assert_eq!(ack.dir, RawDir::Tx);
    // Shot texts go out; the device's free text and debug output, and every
    // frame of the handshake (its config queries and the DSP power-mode
    // write here), only to the audit log.
    assert!(
        frames
            .iter()
            .any(|f| f.label.as_deref() == Some("E5 AVR>APP"))
    );
    for f in &frames {
        let label = f.label.as_deref().expect("label");
        assert!(
            !label.starts_with("E3 ") && !label.starts_with("F0 "),
            "{label}"
        );
        assert!(
            !label.starts_with("21 ") && !label.starts_with("A0 "),
            "{label}"
        );
        assert!(label != "BF APP>DSP", "{label}");
    }

    // Status polls and device info carry the serial: audit lines with hex.
    let audit: Vec<&str> = run
        .events
        .iter()
        .filter_map(|e| match e {
            DeviceEvent::Log(Level::Trace, line) => Some(line.as_str()),
            _ => None,
        })
        .collect();
    assert!(audit.iter().any(|l| l.starts_with("rx E7 AVR>APP ")));
    assert!(audit.iter().any(|l| l.starts_with("tx AA APP>DSP ")));
    assert!(audit.iter().any(|l| l.starts_with("rx AA DSP>APP 1c00")));
    assert!(audit.iter().any(|l| l.starts_with("tx 21 APP>AVR ")));
    assert!(audit.iter().any(|l| l.starts_with("rx E3 AVR>APP ")));

    // Raw frames are built only while someone wants them.
    let mut quiet = Run::new();
    quiet.host.flags.set_wants_raw(false);
    let device = FakeDevice::xi();
    let mut session = quiet
        .connect(&mut driver(Config::default()), device.clone(), full())
        .expect("connect");
    quiet.armed(&mut session);
    quiet.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert!(raw_frames(&quiet.events).is_empty());
}

#[test]
fn raw_frames_of_bulk_shot_data_are_bulk() {
    let info = Mevo::info(&Config::default());
    assert_eq!(info.source, Source::Measured);
    assert_eq!(info.kind, "ironsight");
    assert!(!info.exclusive);
    let raw = info.raw.expect("a raw profile");
    assert_eq!(raw.transport, "flightscope-tcp");
    assert!(!raw.text);
    for t in 0..=255u8 {
        let frame = flightrelay::RawFrame {
            label: Some(format!("{t:02X} AVR>APP")),
            ..flightrelay::RawFrame::new(RawDir::Rx, 0, vec![])
        };
        assert_eq!((raw.is_bulk)(&frame), is_bulk_shot_data(t), "{t:02X}");
    }
    assert!(!(raw.is_bulk)(&flightrelay::RawFrame::new(
        RawDir::Rx,
        0,
        vec![]
    )));
}

/// The launch-only full result here is synthesized: the recorded Xi full
/// swing with every flight and spin value zeroed and the launch raised to
/// 30°.
#[test]
fn a_launch_only_chip_sends_no_spin_and_no_flight_result() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let shot = run.shot(
        &device,
        &mut session,
        &shot_with_d4(d4_without_flight(30.0)),
    );
    assert_eq!(
        lifecycle(&shot),
        ["shot.trigger", "shot.launch", "shot.club", "shot.finished"]
    );
    let launch = launches(&shot)[0].clone();
    assert!(launch.launch_speed.is_some());
    assert_eq!(launch.launch_elevation, Some(30.0));
    assert!(launch.launch_azimuth.is_some());
    assert_eq!(
        (
            launch.backspin_rpm,
            launch.sidespin_rpm,
            launch.total_spin_rpm,
            launch.spin_axis
        ),
        (None, None, None, None)
    );
    assert_eq!(flights(&shot).first().copied(), None);
}

#[test]
fn a_low_launch_without_flight_is_a_measured_ground_ball() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let shot = run.shot(&device, &mut session, &shot_with_d4(d4_without_flight(2.0)));
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    let launch = launches(&shot)[0].clone();
    assert_eq!(
        (launch.backspin_rpm, launch.sidespin_rpm),
        (Some(0), Some(0))
    );
    assert_eq!(launch.spin_axis, None);
    let flight = flights(&shot).first().copied().expect("a flight result");
    assert_eq!(
        flight.max_height.map(flightrelay::Distance::as_meters),
        Some(0.0)
    );
    assert_eq!(
        flight.carry_distance.map(flightrelay::Distance::as_meters),
        Some(0.0)
    );
    assert_eq!(flight.carry_offline, None);
}

#[test]
fn the_xi_spin_source_applies_live_and_an_e8_total_without_an_axis_goes_out_alone() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);

    let d4 = launches(&run.shot(&device, &mut session, &xi_draw()))[0].clone();
    assert_eq!(
        (d4.backspin_rpm, d4.sidespin_rpm),
        (Some(2756), Some(-1464))
    );

    let e8 = Config {
        spin_source: SpinSource::E8,
        ..Config::default()
    };
    assert!(!Config::restart_needed(mevo.config(), &e8));
    mevo.apply_config(&e8);
    assert_eq!(mevo.config().spin_source, SpinSource::E8);

    // No club data: the early-result total alone, with no axis.
    let total = launches(&run.shot(&device, &mut session, &xi_draw()))[0].clone();
    assert_eq!(
        (
            total.backspin_rpm,
            total.sidespin_rpm,
            total.total_spin_rpm,
            total.spin_axis
        ),
        (None, None, Some(6897), None)
    );
    // Club data: the total split by the full result's axis.
    let split = launches(&run.shot(&device, &mut session, &FakeShot::xi_full_swing()))[0].clone();
    assert_eq!(
        (split.backspin_rpm, split.sidespin_rpm),
        (Some(7127), Some(652))
    );
    // The measured early-result total and the full result's axis, as
    // measured, not recomputed from the rounded parts.
    assert_eq!(split.total_spin_rpm, Some(7157));
    let d4 = FlightResult::decode(fixtures::XI_SHOT_D4).expect("D4");
    let axis = -f64::from(d4.sidespin_rpm)
        .atan2(f64::from(d4.backspin_rpm))
        .to_degrees();
    assert_eq!(split.spin_axis, Some(axis));

    // Auto: the E8 rule in full swing only.
    mevo.apply_config(&Config {
        spin_source: SpinSource::Auto,
        ..Config::default()
    });
    run.hints(
        &mut session,
        &TurnHints::default().with_mode(Mode::Chipping),
    );
    run.armed(&mut session);
    let chip = launches(&run.shot(&device, &mut session, &xi_draw()))[0].clone();
    assert_eq!(chip.backspin_rpm, Some(2756));
}

#[test]
fn the_session_starts_in_the_hinted_mode_and_reconfigures_only_when_the_wire_changes() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let chipping = TurnHints::default().with_mode(Mode::Chipping);
    let mut session = run
        .connect(&mut mevo, device.clone(), chipping)
        .expect("connect");
    assert_eq!(session.mode(), Mode::Chipping);
    run.armed(&mut session);

    // The Xi's club type parameter (0x16): 2 = pitching, 1 = full swing.
    let club_type = |device: &FakeDevice| {
        device
            .sent()
            .iter()
            .rev()
            .find(|f| {
                f.dest == BusAddr::Avr && f.type_id == 0xBF && f.payload.get(3) == Some(&0x16)
            })
            .map(|f| f.payload[6])
    };
    let arms = |device: &FakeDevice| {
        device
            .sent()
            .iter()
            .filter(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x01])
            .count()
    };
    assert_eq!(club_type(&device), Some(2));
    let armed_once = arms(&device);

    // Chipping to putting: the same session on the Xi, nothing is sent.
    run.hints(&mut session, &TurnHints::default().with_mode(Mode::Putting));
    for _ in 0..20 {
        run.poll(&mut session).expect("poll");
    }
    assert_eq!(session.mode(), Mode::Putting);
    assert_eq!(arms(&device), armed_once);

    // Putting to full swing: reconfigured and re-armed.
    let before = run.events.len();
    run.hints(&mut session, &full());
    run.poll_until(&mut session, is_ready);
    assert_eq!(session.mode(), Mode::Full);
    assert_eq!(club_type(&device), Some(1));
    assert_eq!(arms(&device), armed_once + 1);
    let ready: Vec<bool> = statuses(&run.events[before..])
        .iter()
        .map(|s| s.blockers.is_empty())
        .collect();
    assert_eq!(ready, [false, true]);
    assert!(run.events[before..].iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Info, l) if l.starts_with("mode change: putting -> full")
    )));

    // A handedness or club is not a device setting, and no mode hint keeps
    // the mode: nothing is configured or armed after it.
    let sent = device.sent().len();
    run.hints(
        &mut session,
        &TurnHints::default()
            .with_club(flightrelay::Club::Driver)
            .with_handedness(flightrelay::Handedness::Left),
    );
    for _ in 0..5 {
        run.poll(&mut session).expect("poll");
    }
    assert_eq!(session.mode(), Mode::Full);
    let after = device.sent();
    assert!(
        !after[sent..]
            .iter()
            .any(|f| matches!(f.type_id, 0xBF | 0xA5 | 0xB0)),
        "{:?}",
        &after[sent..]
    );
}

#[test]
fn a_wire_error_raises_an_alert_and_the_session_continues() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let before = run.events.len();
    device.push(BusAddr::Avr, TYPE_FLIGHT_RESULT, vec![0x9E, 0x00]);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::BusAlert(_)))
    });
    let alert = alerts(&run.events[before..]);
    assert_eq!(alert.len(), 1);
    assert!(
        alert[0].message.starts_with("Could not process message"),
        "{alert:?}"
    );
    let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
}

#[test]
fn a_shot_the_device_did_not_read_alerts_and_sends_no_ball() {
    let mut run = Run::new();
    let mut mevo = driver(Config {
        use_estimated: Some(true),
        ..Config::default()
    });
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let shot = run.shot(&device, &mut session, &FakeShot::xi_no_read());
    assert_eq!(
        lifecycle(&shot),
        ["shot.trigger", "bus.alert", "shot.finished"]
    );
    assert_eq!(
        alerts(&shot)[0].message,
        "Shot #1: Xi didn't track the ball (no read)"
    );
    assert_eq!(alerts(&shot).len(), 1);
    assert_eq!(alerts(&shot)[0].severity, Severity::Warn);
}

#[test]
fn an_early_result_makes_the_shot_only_with_use_estimated() {
    for (use_estimated, want) in [
        (None, &["shot.trigger", "shot.club", "shot.finished"][..]),
        (
            Some(true),
            &[
                "shot.trigger",
                "shot.launch",
                "shot.flight",
                "shot.club",
                "shot.finished",
            ][..],
        ),
    ] {
        let mut run = Run::new();
        let mut mevo = driver(Config {
            use_estimated,
            ..Config::default()
        });
        let device = FakeDevice::xi();
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let shot = run.shot(&device, &mut session, &FakeShot::xi_chip());
        assert_eq!(lifecycle(&shot), want, "{use_estimated:?}");
        if use_estimated.is_some() {
            let launch = launches(&shot)[0].clone();
            assert_eq!(launch.backspin_rpm, Some(4037));
            assert_eq!(launch.sidespin_rpm, None);
            assert_eq!(
                flights(&shot).first().copied().map(|f| f.basis),
                Some(Basis::Modeled)
            );
        }
    }
}

#[test]
fn shot_numbers_keep_counting_across_sessions() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    for n in 1..=2 {
        let device = FakeDevice::xi();
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
        let number = shot.iter().find_map(|e| match e {
            DeviceEvent::Frp(FrpBody::ShotTrigger(m)) => Some(m.key.shot_number),
            _ => None,
        });
        assert_eq!(number, Some(n));
        run.close(session);
    }
}

/// A stream over a [`FakeDevice`] that can go silent (reads find nothing,
/// writes vanish) or closed (reads return 0 bytes).
struct Line {
    device: FakeDevice,
    silent: Rc<Cell<bool>>,
    closed: Rc<Cell<bool>>,
}

impl Line {
    fn new(device: &FakeDevice) -> (Self, Rc<Cell<bool>>, Rc<Cell<bool>>) {
        let silent = Rc::new(Cell::new(false));
        let closed = Rc::new(Cell::new(false));
        let line = Self {
            device: device.clone(),
            silent: Rc::clone(&silent),
            closed: Rc::clone(&closed),
        };
        (line, silent, closed)
    }
}

impl Read for Line {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.closed.get() {
            return Ok(0);
        }
        if self.silent.get() {
            return Err(io::ErrorKind::WouldBlock.into());
        }
        self.device.read(buf)
    }
}

impl Write for Line {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if self.silent.get() {
            return Ok(buf.len());
        }
        self.device.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_closed_connection_ends_the_session() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let (line, _, closed) = Line::new(&device);
    let mut session = run.connect(&mut mevo, line, full()).expect("connect");
    run.armed(&mut session);
    closed.set(true);
    let err = run.poll(&mut session).expect_err("closed");
    assert!(
        matches!(err, Error::Connection(ConnError::Disconnected)),
        "{err:?}"
    );
}

/// Silence alone keeps the session until ten seconds have passed since the
/// last message; the step at ten seconds ends it.
#[test]
fn a_silent_device_ends_the_session_after_ten_seconds() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let (line, silent, _) = Line::new(&device);
    let mut session = run.connect(&mut mevo, line, full()).expect("connect");
    run.armed(&mut session);
    silent.set(true);
    let last = session.last_event;
    let ms = Duration::from_millis(1);
    // `run_for` may end up to one idle step past its end.
    run.poll_for(
        &mut session,
        last + STALE_TIMEOUT - IDLE * 2 - run.host.now(),
    )
    .expect("not stale yet");
    run.host.advance(last + STALE_TIMEOUT - ms - run.host.now());
    run.step(&mut session).expect("not stale yet");
    run.host.advance(ms);
    let err = run.step(&mut session).expect_err("stale");
    assert!(matches!(err, Error::Stale), "{err:?}");
}

/// A stream over a [`FakeDevice`] whose reads find nothing once `muted` is
/// set; writes still reach the device.
struct Muted {
    device: FakeDevice,
    muted: Rc<Cell<bool>>,
}

impl Read for Muted {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.muted.get() {
            return Err(io::ErrorKind::WouldBlock.into());
        }
        self.device.read(buf)
    }
}

impl Write for Muted {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.device.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// A keepalive the device never answers times out after three seconds, and
/// the next one goes out a full interval after that: at 3 s and 9 s after
/// arming, none in between.
#[test]
fn an_unanswered_keepalive_is_followed_by_the_next_one_an_interval_later() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let muted = Rc::new(Cell::new(false));
    let line = Muted {
        device: device.clone(),
        muted: Rc::clone(&muted),
    };
    let mut session = run.connect(&mut mevo, line, full()).expect("connect");
    run.armed(&mut session);
    muted.set(true);
    let armed = run.host.now();
    let polls = |device: &FakeDevice| {
        device
            .sent()
            .iter()
            .filter(|f| f.dest == BusAddr::Dsp && f.type_id == 0xAA)
            .count()
    };
    let mut seen = polls(&device);
    let mut sends = Vec::new();
    while run.host.now() < armed + Duration::from_millis(9_500) {
        let next = run.step(&mut session).expect("step");
        let now = polls(&device);
        if now > seen {
            sends.push(run.host.now() - armed);
            seen = now;
        }
        if next == Activity::Idle {
            run.host.advance(IDLE);
        }
    }
    assert_eq!(sends.len(), 2, "{sends:?}");
    let slack = IDLE * 4;
    assert!(
        sends[0] >= Duration::from_secs(3) && sends[0] <= Duration::from_secs(3) + slack,
        "{sends:?}"
    );
    assert!(
        sends[1] >= Duration::from_secs(9) && sends[1] <= Duration::from_secs(9) + slack,
        "{sends:?}"
    );
}

#[test]
fn a_stop_ends_the_handshake() {
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let (line, silent, _) = Line::new(&device);
    silent.set(true);
    let mut run = Run::on(TestHost::new().stop_after_ticks(20));
    let start = run.host.now();
    let err = run.connect(&mut mevo, line, full()).expect_err("stopped");
    assert!(matches!(err, Error::Stopped), "{err:?}");
    assert_eq!(run.host.ticks(), 20);
    assert!(run.host.now() - start < Mevo::STOP_WAIT);
}

#[test]
fn a_stop_before_the_tcp_connect_returns_at_once() {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
    let addr = listener.local_addr().expect("addr");
    let mut mevo = driver(Config {
        address: Some(addr.to_string()),
        ..Config::default()
    });
    let mut host = TestHost::new();
    host.stop().stop();
    let err = host.connect(&mut mevo).expect_err("stopped");
    assert!(matches!(err, Error::Stopped), "{err:?}");
}

#[test]
fn a_connect_error_names_the_address() {
    let addr: SocketAddr = "192.168.2.1:5100".parse().expect("addr");
    let err = Error::Connect {
        addr,
        source: io::ErrorKind::ConnectionRefused.into(),
    };
    assert!(err.to_string().contains("192.168.2.1:5100"), "{err}");
}

#[test]
fn new_refuses_an_invalid_config() {
    let err = Mevo::new(Config {
        address: Some("192.168.2.1".into()),
        ..Config::default()
    })
    .expect_err("no port");
    assert_eq!(err.field.as_deref(), Some("address"));
    let err = Mevo::new(Config {
        track_pct: Some(f64::NAN),
        ..Config::default()
    })
    .expect_err("not a number");
    assert_eq!(err.field.as_deref(), Some("track_pct"));
}

/// What `--set key=value` does to the config: the value read as TOML (or
/// taken as text) over the defaults, then read and validated.
#[test]
fn optional_keys_are_settable_like_the_command_line_sets_them() {
    let mut map = Config::default().to_map();
    map.insert("address".into(), "10.0.0.9:5100".into());
    map.insert("range".into(), "10ft".into());
    map.insert("use_estimated".into(), true.into());
    let config = Config::from_map(map).expect("valid");
    assert_eq!(config.address.as_deref(), Some("10.0.0.9:5100"));
    assert_eq!(config.range, Some(flightrelay::Distance::Feet(10.0)));
    assert!(config.use_estimated());
    // Every key, the optional ones included, is in the listed config.
    let listed = serde_json::to_value(Config::example()).expect("json");
    for key in ["address", "range", "use_estimated", "environment"] {
        assert!(listed.get(key).is_some(), "{key}");
    }
}

#[cfg(feature = "frp")]
#[test]
fn the_command_line_refuses_bad_settings_before_connecting() {
    use std::process::ExitCode;
    let run = |args: &[&str]| {
        flightrelay::run_args::<Mevo>(
            args.iter().map(|a| (*a).to_owned()),
            flightrelay::RunOptions::default(),
        )
    };
    assert_eq!(run(&["--set", "track_pct=150"]), ExitCode::from(2));
    assert_eq!(run(&["--set", "address=mevo"]), ExitCode::from(2));
    assert_eq!(run(&["--set", "no_such_key=1"]), ExitCode::from(2));
    assert_eq!(run(&["mevo-addr"]), ExitCode::from(2));
    assert_eq!(run(&["--help"]), ExitCode::SUCCESS);
}

#[test]
fn mevo_plus_status_gives_battery_temperature_and_power_and_others_give_none() {
    let mut p = vec![0u8; 129];
    p[0] = 0x80;
    p[40..42].copy_from_slice(&2345i16.to_be_bytes()); // 23.45 °C
    p[61] = 87; // power level high byte
    p[63] = 1; // external power
    let v80 = DspStatus::decode(&p).expect("Mevo+ status");
    let mut got = DeviceStatus::new();
    set_dsp(&mut got, &v80);
    assert_eq!(
        got.telemetry.get("temp_c").map(String::as_str),
        Some("23.4")
    );
    assert_eq!(
        got.telemetry.get("external_power").map(String::as_str),
        Some("true")
    );
    assert_eq!(got.battery_pct, Some(v80.battery_percent()));
    let mut p = vec![0u8; 71];
    p[0] = 0x46;
    let v46 = DspStatus::decode(&p).expect("Gen2 status");
    // A status that is not decoded: no battery, both keys unknown.
    set_dsp(&mut got, &v46);
    assert_eq!(
        got,
        DeviceStatus::new()
            .with_telemetry("temp_c", "unknown")
            .with_telemetry("external_power", "unknown")
    );

    let mut avr = crate::testing::avr_status([0, 0]);
    let mut angles = Vec::new();
    crate::codec::write_float40(&mut angles, 1.5); // tilt
    crate::codec::write_float40(&mut angles, 2.25); // roll
    avr[15..25].copy_from_slice(&angles);
    let avr = AvrStatus::decode(&avr).expect("AVR status");
    let mut got = DeviceStatus::new();
    set_avr(&mut got, &avr, None);
    assert_eq!(got.telemetry["tilt"], "1.5°");
    assert_eq!(got.telemetry["roll"], "-2.2°", "roll negated");
    assert!(got.flagged.is_empty());
    // A roll that rounds to zero reads as zero, never negative zero.
    let mut avr = crate::testing::avr_status([0, 0]);
    let mut angles = Vec::new();
    crate::codec::write_float40(&mut angles, 12.0);
    crate::codec::write_float40(&mut angles, 0.04);
    avr[15..25].copy_from_slice(&angles);
    set_avr(
        &mut got,
        &AvrStatus::decode(&avr).expect("AVR status"),
        None,
    );
    assert_eq!(got.telemetry["tilt"], "12.0°");
    assert_eq!(got.telemetry["roll"], "0.0°");
}

/// An AVR status payload reporting `tilt` and `roll` as the device sends
/// them (roll with the opposite sign to the telemetry).
fn avr_angles(tilt: f64, wire_roll: f64) -> Vec<u8> {
    let mut avr = crate::testing::avr_status([0, 0]);
    let mut angles = Vec::new();
    crate::codec::write_float40(&mut angles, tilt);
    crate::codec::write_float40(&mut angles, wire_roll);
    avr[15..25].copy_from_slice(&angles);
    avr
}

/// The flagged keys after an AVR status with `tilt` and telemetry `roll`.
fn flags_after(status: &mut DeviceStatus, level: LevelLimits, tilt: f64, roll: f64) -> Vec<String> {
    let avr = AvrStatus::decode(&avr_angles(tilt, -roll)).expect("AVR status");
    set_avr(status, &avr, Some(level));
    status.flagged.iter().cloned().collect()
}

#[test]
fn tilt_and_roll_are_flagged_outside_the_recommended_range_and_unflagged_back_inside() {
    let level = LevelLimits::MEVO_PLUS;
    let mut s = DeviceStatus::new();
    assert!(flags_after(&mut s, level, 12.0, 0.0).is_empty());
    assert_eq!(flags_after(&mut s, level, 13.6, 0.0), ["tilt"]);
    assert_eq!(flags_after(&mut s, level, 10.4, 1.6), ["roll", "tilt"]);
    assert_eq!(flags_after(&mut s, level, 12.0, -1.6), ["roll"]);
    assert!(flags_after(&mut s, level, 12.0, 0.3).is_empty());
    assert_eq!(s.telemetry["tilt"], "12.0°");
}

#[test]
fn each_end_of_a_range_is_inside_it() {
    let mut s = DeviceStatus::new();
    for (level, tilt, roll) in [
        (LevelLimits::MEVO_PLUS, 10.5, -1.5),
        (LevelLimits::MEVO_PLUS, 13.5, 1.5),
        (LevelLimits::GEN2, 10.0, -2.5),
        (LevelLimits::GEN2, 16.0, 2.5),
        (LevelLimits::XI, 8.5, -1.5),
        (LevelLimits::XI, 11.5, 1.5),
    ] {
        assert!(
            flags_after(&mut s, level, tilt, roll).is_empty(),
            "{tilt} {roll}"
        );
    }
    // Compared at the device's single precision: a reading that only rounds
    // onto an end is inside, one a hundredth past it is outside, even though
    // both read "13.5°".
    let level = LevelLimits::MEVO_PLUS;
    assert!(flags_after(&mut s, level, 13.500_000_1, 1.500_000_1).is_empty());
    assert_eq!(flags_after(&mut s, level, 13.51, 1.51), ["roll", "tilt"]);
    assert_eq!(s.telemetry["tilt"], "13.5°");
    assert_eq!(
        flags_after(&mut s, LevelLimits::GEN2, 16.01, -2.51),
        ["roll", "tilt"]
    );
    assert_eq!(flags_after(&mut s, LevelLimits::XI, 8.49, 0.0), ["tilt"]);
    // A reading that is not a number is outside.
    assert!(level.tilt_out_of_range(f64::NAN));
    assert!(level.roll_out_of_range(f64::NAN));
}

#[test]
fn each_model_has_its_own_ranges_and_an_unknown_mevo_none() {
    assert_eq!(
        LevelLimits::for_device(DeviceModel::Mevo, Some(DeviceGen::MevoPlus)),
        Some(LevelLimits::MEVO_PLUS)
    );
    assert_eq!(
        LevelLimits::for_device(DeviceModel::Mevo, Some(DeviceGen::Gen2)),
        Some(LevelLimits::GEN2)
    );
    assert_eq!(
        LevelLimits::for_device(DeviceModel::Xi, None),
        Some(LevelLimits::XI)
    );
    assert_eq!(
        LevelLimits::for_device(DeviceModel::Mevo, Some(DeviceGen::Unknown(0x40))),
        None
    );
    assert_eq!(LevelLimits::for_device(DeviceModel::Mevo, None), None);
    // A tilt the Mevo+ flags is inside the Gen2's range.
    let mut s = DeviceStatus::new();
    assert_eq!(
        flags_after(&mut s, LevelLimits::MEVO_PLUS, 15.0, 2.0),
        ["roll", "tilt"]
    );
    assert!(flags_after(&mut s, LevelLimits::GEN2, 15.0, 2.0).is_empty());
    // Without ranges nothing is flagged, and a flag already set comes off.
    let avr = AvrStatus::decode(&avr_angles(0.0, 9.0)).expect("AVR status");
    set_avr(&mut s, &avr, None);
    assert!(s.flagged.is_empty());
}

#[test]
fn a_mevo_plus_session_flags_its_tilt_until_the_device_is_level() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    // The fake device reports a tilt and roll of zero.
    let first = &statuses(&run.events)[0];
    assert_eq!(first.telemetry["tilt"], "0.0°");
    assert_eq!(
        first.flagged,
        std::collections::BTreeSet::from(["tilt".to_owned()])
    );
    device.push(
        BusAddr::Avr,
        crate::protocol::TYPE_STATUS,
        avr_angles(12.0, 0.0),
    );
    let before = run.events.len();
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Status(s) if s.telemetry["tilt"] == "12.0°"),
    );
    let level = statuses(&run.events[before..])
        .into_iter()
        .find(|s| s.telemetry["tilt"] == "12.0°")
        .expect("level status");
    assert!(level.flagged.is_empty());
}

// -- Decode errors carry no payload bytes out ---------------------------------

/// Every way a test checks for `payload` in a line: hex in either case,
/// `Debug`'s decimal list, and the ASCII it spells.
fn mentions(line: &str, payload: &[u8], ascii: &str) -> bool {
    let upper = hex(payload);
    let decimal = payload
        .iter()
        .take(6)
        .map(u8::to_string)
        .collect::<Vec<_>>()
        .join(", ");
    line.contains(&upper)
        || line.contains(&upper.to_lowercase())
        || line.contains(&decimal)
        || line.contains(ascii)
}

#[test]
fn a_short_identity_frame_raises_an_alert_without_its_bytes() {
    let mut run = Run::new();
    run.host.flags.set_min_level(Level::Trace);
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let before = run.events.len();
    // A 20-byte AVR status (it needs 25) with a serial number in it.
    let mut status = vec![0x01];
    status.extend_from_slice(b"SERIAL-1234");
    status.resize(20, 0x55);
    device.push(BusAddr::Avr, 0xAA, status.clone());
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::BusAlert(_)))
    });
    for _ in 0..3 {
        run.poll(&mut session).expect("poll");
    }
    let events = &run.events[before..];
    let alert: Vec<&str> = alerts(events).iter().map(|a| a.message.as_str()).collect();
    assert_eq!(
        alert,
        [
            "Could not process message: wire error: payload too short for AvrStatus: need 25 bytes, got 20"
        ]
    );
    for e in events {
        match e {
            DeviceEvent::Log(level, line) if *level >= Level::Debug => {
                assert!(!mentions(line, &status, "SERIAL"), "{level:?} {line}");
            }
            DeviceEvent::Frp(FrpBody::ShotRaw(f)) => assert_ne!(f.data, status),
            _ => {}
        }
    }
    // The bytes are in the audit log, as hex.
    assert!(events.iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Trace, l) if l.starts_with("rx undecoded ") && mentions(l, &status, "-")
    )));

    // An error that ends a session names no bytes either.
    let err = Error::Connection(ConnError::Wire(
        crate::error::WireError::payload_too_short("AvrStatus", 25, 20).with_raw(&status),
    ));
    assert!(!mentions(&err.to_string(), &status, "SERIAL"), "{err}");
}

// -- Staleness ---------------------------------------------------------------

/// A stream that answers every read with one frame that does not decode (a
/// 3-byte AVR status) and swallows writes; counts the reads.
struct Garbage {
    frame: Vec<u8>,
    reads: Rc<Cell<usize>>,
}

impl Read for Garbage {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.reads.set(self.reads.get() + 1);
        let n = self.frame.len().min(buf.len());
        buf[..n].copy_from_slice(&self.frame[..n]);
        Ok(n)
    }
}

impl Write for Garbage {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_handshake_that_gets_only_undecodable_frames_goes_stale_without_spinning() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let reads = Rc::new(Cell::new(0));
    let frame = crate::frame::RawFrame {
        dest: BusAddr::App,
        src: BusAddr::Avr,
        type_id: 0xAA,
        payload: vec![0x18, 0x00, 0x00],
    }
    .encode();
    let garbage = Garbage {
        frame,
        reads: Rc::clone(&reads),
    };
    let start = run.host.now();
    let err = run.connect(&mut mevo, garbage, full()).expect_err("stale");
    assert!(matches!(err, Error::Stale), "{err:?}");
    assert_eq!(run.host.now() - start, STALE_TIMEOUT);
    // One bad frame per pass, and each pass waits: not a busy loop.
    let passes = usize::try_from(STALE_TIMEOUT.as_millis() / IDLE.as_millis()).expect("passes") + 1;
    assert!(reads.get() <= passes, "{} reads", reads.get());
    assert!(alerts(&run.events).len() <= passes);
}

// -- A trigger while a shot is open ------------------------------------------

#[test]
fn a_second_trigger_finishes_the_open_shot_before_the_next_one_starts() {
    let mut run = Run::new();
    run.host.flags.set_min_level(Level::Debug);
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    device.push(
        BusAddr::Avr,
        crate::protocol::TYPE_SHOT_TEXT,
        crate::testing::shot_text("BALL TRIGGER: 20 ms"),
    );
    let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.finished",
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    let keys: Vec<(&str, u32)> = shot
        .iter()
        .filter_map(|e| match e {
            DeviceEvent::Frp(FrpBody::ShotTrigger(m)) => Some(("trigger", m.key.shot_number)),
            DeviceEvent::Frp(FrpBody::ShotFinished(m)) => Some(("finished", m.key.shot_number)),
            DeviceEvent::Frp(FrpBody::ShotLaunch(m)) => Some(("launch", m.key.shot_number)),
            _ => None,
        })
        .collect();
    assert_eq!(
        keys,
        [
            ("trigger", 1),
            ("finished", 1),
            ("trigger", 2),
            ("launch", 2),
            ("finished", 2)
        ]
    );
    assert!(shot.iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Debug, l) if l.starts_with("shot #1 ended by a new trigger")
    )));
}

// -- Xi: deferred mode changes, one D4 per shot, launch-only with E8 spin ----

/// The Xi's latest club type parameter (0x16): 2 = pitching, 1 = full swing.
fn xi_club_type(device: &FakeDevice) -> Option<u8> {
    device
        .sent()
        .iter()
        .rev()
        .find(|f| f.dest == BusAddr::Avr && f.type_id == 0xBF && f.payload.get(3) == Some(&0x16))
        .map(|f| f.payload[6])
}

/// How many arms (B0 `[01 01]`) the client sent.
fn arms(device: &FakeDevice) -> usize {
    device
        .sent()
        .iter()
        .filter(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x01])
        .count()
}

/// `shot` split into its trigger text and the rest.
fn split_trigger(shot: &FakeShot) -> (crate::frame::RawFrame, FakeShot) {
    let mut rest = shot.clone();
    let trigger = rest.frames.remove(0);
    (trigger, rest)
}

#[test]
fn a_mode_change_during_a_shot_is_applied_when_the_shot_completes() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let armed = arms(&device);

    let (trigger, rest) = split_trigger(&FakeShot::xi_full_swing());
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    let before = run.events.len();
    let sent = device.sent().len();
    run.hints(
        &mut session,
        &TurnHints::default().with_mode(Mode::Chipping),
    );
    for _ in 0..5 {
        run.poll(&mut session).expect("poll");
    }
    // Deferred: nothing is sent while the shot is open.
    assert_eq!(device.sent().len(), sent);
    assert_eq!(session.mode(), Mode::Full);
    assert!(run.events[before..].iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Info, l) if l.starts_with("deferred mode change to chipping")
    )));

    let shot = run.shot(&device, &mut session, &rest);
    assert_eq!(
        lifecycle(&shot),
        ["shot.launch", "shot.flight", "shot.club", "shot.finished"]
    );
    run.poll_until(&mut session, |_| arms(&device) == armed + 2);
    run.armed(&mut session);
    assert_eq!(session.mode(), Mode::Chipping);
    assert_eq!(xi_club_type(&device), Some(2));
    // Configured after the shot's own re-arm.
    let sent = device.sent();
    let result_request = sent.iter().position(|f| f.type_id == 0x6D).expect("0x6D");
    let reconfigure = sent
        .iter()
        .rposition(|f| f.type_id == 0xBF && f.payload.get(3) == Some(&0x16))
        .expect("club type");
    assert!(reconfigure > result_request);
}

#[test]
fn a_mode_change_before_the_first_arm_is_applied_once_armed() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    // The connect queued the configuration and the arm; nothing is armed yet.
    run.hints(
        &mut session,
        &TurnHints::default().with_mode(Mode::Chipping),
    );
    run.poll_until(&mut session, |_| arms(&device) == 2);
    run.armed(&mut session);
    assert_eq!(session.mode(), Mode::Chipping);
    assert_eq!(xi_club_type(&device), Some(2));
    assert!(run.events.iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Info, l) if l.starts_with("applying deferred mode change to chipping")
    )));
}

#[test]
fn a_hint_back_to_the_current_mode_drops_the_deferred_change() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let (trigger, rest) = split_trigger(&FakeShot::xi_full_swing());
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    let sent = device.sent().len();
    run.hints(
        &mut session,
        &TurnHints::default().with_mode(Mode::Chipping),
    );
    run.hints(&mut session, &full());
    run.shot(&device, &mut session, &rest);
    for _ in 0..20 {
        run.poll(&mut session).expect("poll");
    }
    assert_eq!(session.mode(), Mode::Full);
    // No configuration after the hints: only the shot's own traffic.
    assert!(
        !device.sent()[sent..]
            .iter()
            .any(|f| matches!(f.type_id, 0xBF | 0xA5)),
        "{:?}",
        &device.sent()[sent..]
    );
    assert_eq!(xi_club_type(&device), Some(1));
}

#[test]
fn a_second_full_result_in_the_same_shot_is_ignored() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let second = d4_without_flight(12.0);
    let shot = FakeShot::new(
        70,
        BusAddr::Avr,
        [
            (TYPE_FLIGHT_RESULT, fixtures::XI_SHOT_D4.to_vec()),
            (TYPE_FLIGHT_RESULT, second),
            (TYPE_CLUB_RESULT, fixtures::XI_SHOT_ED.to_vec()),
        ],
        fixtures::XI_SHOT_ED.to_vec(),
    );
    let events = run.shot(&device, &mut session, &shot);
    assert_eq!(
        lifecycle(&events),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    assert_eq!(launches(&events)[0].clone().backspin_rpm, Some(7127));
}

/// The launch-only full result is synthesized, as in
/// [`a_launch_only_chip_sends_no_spin_and_no_flight_result`].
#[test]
fn a_launch_only_chip_with_the_e8_spin_source_sends_the_e8_total_and_no_flight() {
    let mut run = Run::new();
    let mut mevo = driver(Config {
        spin_source: SpinSource::E8,
        ..Config::default()
    });
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let shot = FakeShot::new(
        80,
        BusAddr::Avr,
        [
            (TYPE_FLIGHT_RESULT_V1, fixtures::XI_SHOT_E8.to_vec()),
            (TYPE_FLIGHT_RESULT, d4_without_flight(30.0)),
            (TYPE_CLUB_RESULT, fixtures::XI_SHOT_ED.to_vec()),
        ],
        fixtures::XI_SHOT_ED.to_vec(),
    );
    let events = run.shot(&device, &mut session, &shot);
    assert_eq!(
        lifecycle(&events),
        ["shot.trigger", "shot.launch", "shot.club", "shot.finished"]
    );
    let launch = launches(&events)[0].clone();
    assert_eq!(launch.launch_elevation, Some(30.0));
    assert_eq!(
        (
            launch.backspin_rpm,
            launch.sidespin_rpm,
            launch.total_spin_rpm,
            launch.spin_axis
        ),
        (None, None, Some(7157), None)
    );
}

// -- Mevo+ and Mevo Gen2 sessions ----------------------------------------------

/// Index of the first frame the client sent matching `pred`.
fn sent_index(
    device: &FakeDevice,
    pred: impl Fn(&crate::frame::RawFrame) -> bool,
) -> Option<usize> {
    device.sent().iter().position(pred)
}

#[test]
fn a_whole_mevo_plus_session_identifies_configures_arms_and_reports_a_shot() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");

    let id = session.identity().clone();
    assert_eq!(id.device, "FS M2-TEST01");
    assert_eq!(id.manufacturer.as_deref(), Some("FlightScope"));
    assert_eq!(id.model.as_deref(), Some("Mevo+"));
    assert_eq!(id.firmware.as_deref(), Some("1.23 (Feb 3 2024)"));
    assert_eq!(id.label, None);
    assert_eq!(session.model(), DeviceModel::Mevo);

    run.armed(&mut session);
    // AVR configuration (full settings, ending with the radar calibration),
    // then the camera's warmup config, then the arm.
    let handshake_end = sent_index(&device, |f| f.dest == BusAddr::Pi && f.type_id == 0xDE)
        .expect("Pi network query");
    let params =
        sent_index(&device, |f| f.dest == BusAddr::Avr && f.type_id == 0xBF).expect("AVR params");
    let radar_cal =
        sent_index(&device, |f| f.dest == BusAddr::Avr && f.type_id == 0xA4).expect("radar cal");
    let warmup = CamConfig::warmup_preset().encode();
    let cam = sent_index(&device, |f| {
        f.dest == BusAddr::Pi && f.type_id == 0x82 && f.payload == warmup
    })
    .expect("warmup cam config");
    let arm = sent_index(&device, |f| f.type_id == 0xB0 && f.payload == [0x01, 0x01]).expect("arm");
    assert!(
        handshake_end < params && params < radar_cal,
        "{params} {radar_cal}"
    );
    assert!(radar_cal < cam && cam < arm, "{radar_cal} {cam} {arm}");

    // The Mevo+ DSP status gives battery, temperature and power at once.
    let first = &statuses(&run.events)[0];
    assert_eq!(first.battery_pct, Some(87));
    assert_eq!(first.telemetry["temp_c"], "31.0");
    assert_eq!(first.telemetry["external_power"], "false");

    // The Xi's result frames: the Mevo sends the same layout from the AVR.
    let shot = run.shot(&device, &mut session, &mevo_swing(false, true));
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    assert_eq!(launches(&shot)[0].clone().backspin_rpm, Some(7127));
    // A Mevo's results are not acked.
    assert!(!device.sent().iter().any(|f| f.type_id == 0x95));
    // The handshake (Pi network config included) left only as audit lines.
    assert!(raw_frames(&run.events).iter().all(|f| {
        let label = f.label.as_deref().unwrap_or_default();
        !label.starts_with("DE ") && !label.starts_with("E7 ") && !label.starts_with("E3 ")
    }));
    run.close(session);
}

/// The Xi full swing's frames as a Mevo+ or a Mevo Gen2 sends them (early,
/// full, club and spin result), with the spin result's estimate bit (0x04)
/// and the club result's measured-angles bit (0x2000) as given.
fn mevo_swing(spin_estimated: bool, club_angles_measured: bool) -> FakeShot {
    let mut ef = fixtures::XI_SHOT_EF.to_vec();
    if spin_estimated {
        ef[125] |= 0x04;
    } else {
        ef[125] &= !0x04;
    }
    let mut ed = fixtures::XI_SHOT_ED.to_vec();
    if club_angles_measured {
        ed[3] |= 0x20;
    } else {
        ed[3] &= !0x20;
    }
    FakeShot::new(
        63,
        BusAddr::Avr,
        [
            (TYPE_FLIGHT_RESULT_V1, fixtures::XI_SHOT_E8.to_vec()),
            (TYPE_FLIGHT_RESULT, fixtures::XI_SHOT_D4.to_vec()),
            (TYPE_CLUB_RESULT, ed.clone()),
            (TYPE_SPIN_RESULT, ef),
        ],
        ed,
    )
}

/// Push the frames of `shot` before its first frame matching `pred`, step
/// through 100 ms of host time, and return the shot's events so far; then
/// push the rest and step until the shot has finished. Returns the events
/// before and after the split.
fn shot_in_two(
    run: &mut Run,
    device: &FakeDevice,
    session: &mut MevoSession<FakeDevice>,
    shot: &FakeShot,
    pred: impl Fn(&crate::frame::RawFrame) -> bool,
) -> (Vec<DeviceEvent>, Vec<DeviceEvent>) {
    let at = shot.frames.iter().position(pred).expect("split frame");
    let mut first = shot.clone();
    let rest = first.frames.split_off(at);
    let start = run.events.len();
    device.push_shot(&first);
    run.poll_for(session, Duration::from_millis(100))
        .expect("poll");
    let before = run.events[start..].to_vec();
    let rest = FakeShot {
        frames: rest,
        club_reply: Vec::new(),
    };
    for f in &rest.frames {
        device.push(f.src, f.type_id, f.payload.clone());
    }
    run.poll_until(session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotFinished(_)))
    });
    let after = run.events[start + before.len()..].to_vec();
    (before, after)
}

/// On a Mevo+ and a Mevo Gen2 the launch waits for the spin result. An
/// estimated spin stays out of the launch and goes in the flight result's
/// `assumed`, with the launch's signs.
#[test]
fn a_mevo_estimated_spin_goes_in_the_flight_assumed_not_the_launch() {
    let d4 = crate::protocol::shot::FlightResult::decode(fixtures::XI_SHOT_D4).expect("D4");
    for device in [FakeDevice::mevo_plus(), FakeDevice::mevo_gen2()] {
        let mut run = Run::new();
        let mut mevo = driver(Config::default());
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let (before, after) = shot_in_two(
            &mut run,
            &device,
            &mut session,
            &mevo_swing(true, true),
            |f| f.type_id == TYPE_SPIN_RESULT,
        );
        // Full and club result are in; the spin result is not.
        assert_eq!(lifecycle(&before), ["shot.trigger"]);
        assert_eq!(
            lifecycle(&after),
            ["shot.launch", "shot.flight", "shot.club", "shot.finished"]
        );
        let launch = launches(&after)[0].clone();
        assert_eq!(
            launch.launch_speed,
            Some(flightrelay::Velocity::MetersPerSecond(d4.launch_speed))
        );
        assert_eq!(
            (
                launch.backspin_rpm,
                launch.sidespin_rpm,
                launch.total_spin_rpm,
                launch.spin_axis
            ),
            (None, None, None, None)
        );
        let flight = flights(&after)[0].clone();
        assert_eq!(flight.basis, Basis::Modeled);
        assert_eq!(
            flight.assumed,
            Some(flightrelay::AssumedLaunch {
                backspin_rpm: Some(7127),
                sidespin_rpm: Some(652),
                ..flightrelay::AssumedLaunch::default()
            })
        );
        assert_eq!(
            flight.carry_distance,
            convert::flight_result(&d4).carry_distance
        );
    }
}

#[test]
fn a_mevo_measured_spin_goes_out_in_the_launch() {
    let d4 = crate::protocol::shot::FlightResult::decode(fixtures::XI_SHOT_D4).expect("D4");
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let shot = run.shot(&device, &mut session, &mevo_swing(false, true));
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    assert_eq!(*launches(&shot)[0], convert::launch(&d4));
    assert_eq!(*flights(&shot)[0], convert::flight_result(&d4));
    assert_eq!(flights(&shot)[0].assumed, None);
}

/// A shot whose spin result never comes sends its launch (spin as
/// measured), flight and club when it finishes.
#[test]
fn a_mevo_shot_without_a_spin_result_sends_everything_when_it_finishes() {
    let d4 = crate::protocol::shot::FlightResult::decode(fixtures::XI_SHOT_D4).expect("D4");
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let mut shot = mevo_swing(true, true);
    shot.frames.retain(|f| f.type_id != TYPE_SPIN_RESULT);
    let processed = crate::testing::shot_text("PROCESSED");
    let (before, after) = shot_in_two(&mut run, &device, &mut session, &shot, |f| {
        f.type_id == TYPE_SHOT_TEXT && f.payload == processed
    });
    assert_eq!(lifecycle(&before), ["shot.trigger"]);
    assert_eq!(
        lifecycle(&after),
        ["shot.launch", "shot.flight", "shot.club", "shot.finished"]
    );
    assert_eq!(*launches(&after)[0], convert::launch(&d4));
    assert_eq!(flights(&after)[0].assumed, None);
}

/// On a Mevo+ the club data leaves out the angles the club result marks as
/// not measured; an Xi sends them all.
#[test]
fn unmeasured_club_angles_are_left_out_on_a_mevo() {
    let ed = crate::protocol::shot::ClubResult::decode(fixtures::XI_SHOT_ED).expect("ED");
    let full_club = convert::club_data(&ed);
    for (device, measured) in [
        (FakeDevice::mevo_plus(), false),
        (FakeDevice::mevo_plus(), true),
        (FakeDevice::xi(), false),
    ] {
        let mut run = Run::new();
        let mut mevo = driver(Config::default());
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let shot = run.shot(&device, &mut session, &mevo_swing(false, measured));
        let club = clubs(&shot)[0].clone();
        if measured || session.model() == DeviceModel::Xi {
            assert_eq!(club, full_club, "measured {measured}");
        } else {
            assert_eq!(
                (
                    club.face_angle,
                    club.path,
                    club.attack_angle,
                    club.dynamic_loft
                ),
                (None, None, None, None)
            );
            assert_eq!(
                ClubData {
                    face_angle: full_club.face_angle,
                    path: full_club.path,
                    attack_angle: full_club.attack_angle,
                    dynamic_loft: full_club.dynamic_loft,
                    ..club
                },
                full_club
            );
        }
    }
}

#[test]
fn a_mevo_without_a_wifi_name_is_named_by_model_and_address() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus().with_ssid("");
    let session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    assert_eq!(
        session.identity().device,
        "FlightScope Mevo (192.168.2.1:5100)"
    );
}

#[test]
fn mevo_plus_keepalives_send_battery_temperature_and_power_when_they_change() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    device.set_dsp_status(crate::testing::mevo_plus_dsp_status(55, 35.5, true));
    let before = run.events.len();
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Status(s) if s.battery_pct == Some(55)),
    );
    let changed = &statuses(&run.events[before..])[0];
    assert_eq!(changed.telemetry["temp_c"], "35.5");
    assert_eq!(changed.telemetry["external_power"], "true");
    // The status is complete: tilt is still there.
    assert!(changed.telemetry.contains_key("tilt"));
}

#[test]
fn a_dsp_status_that_is_not_decoded_takes_the_battery_off_the_actor() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    assert_eq!(session.status.battery_pct, Some(87));
    let mut gen2 = vec![0u8; 71];
    gen2[0] = 0x46;
    device.set_dsp_status(gen2);
    let before = run.events.len();
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Status(s) if s.battery_pct.is_none()),
    );
    let cleared = run.events[before..]
        .iter()
        .find_map(|e| match e {
            DeviceEvent::Status(s) => Some(s),
            _ => None,
        })
        .expect("status");
    assert_eq!(cleared.battery_pct, None);
    assert_eq!(cleared.telemetry["temp_c"], "unknown");
    assert_eq!(cleared.telemetry["external_power"], "unknown");
    // Tilt is still reported.
    assert!(cleared.telemetry.contains_key("tilt"));

    // Every state's actor carries the same, declared keys.
    let info = Mevo::info(&Config::default());
    for status in statuses(&run.events) {
        let actor = info.bus_actor("x", Duration::from_secs(2), None, &status);
        let keys: Vec<String> = actor.telemetry.expect("telemetry").into_keys().collect();
        assert_eq!(keys, ["external_power", "roll", "temp_c", "tilt"]);
    }
}

#[test]
fn a_mevo_gen2_session_sends_no_battery_temperature_or_power() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_gen2();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    assert_eq!(session.identity().device, "FS MG2-TEST01");
    assert_eq!(session.identity().model.as_deref(), Some("Mevo Gen2"));
    assert_eq!(
        session.identity().firmware.as_deref(),
        Some("4.56 (Feb 3 2024)")
    );
    run.armed(&mut session);
    let polls = |device: &FakeDevice| {
        device
            .sent()
            .iter()
            .filter(|f| f.dest == BusAddr::Dsp && f.type_id == 0xAA)
            .count()
    };
    let before = polls(&device);
    run.poll_until(&mut session, |_| polls(&device) >= before + 2);
    let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
    assert_eq!(
        lifecycle(&shot),
        [
            "shot.trigger",
            "shot.launch",
            "shot.flight",
            "shot.club",
            "shot.finished"
        ]
    );
    for s in statuses(&run.events) {
        assert_eq!(s.battery_pct, None);
        assert_eq!(s.telemetry["temp_c"], "unknown");
        assert_eq!(s.telemetry["external_power"], "unknown");
    }
    assert!(!device.sent().iter().any(|f| f.type_id == 0x95));
}

#[test]
fn the_fusion_camera_config_follows_the_warmup_and_waits_for_an_open_shot() {
    let mut run = Run::new();
    let mut mevo = driver(Config {
        camera_mode: Some(CameraMode::Fusion),
        ..Config::default()
    });
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let fusion = CamConfig::fusion_preset().encode();
    let fusion_sent = |device: &FakeDevice| {
        sent_index(device, |f| {
            f.dest == BusAddr::Pi && f.type_id == 0x82 && f.payload == fusion
        })
    };
    // Still warming up: a shot triggers just before the warmup ends.
    let almost = session.standard_since + camera::WARMUP - Duration::from_millis(50);
    run.poll_for(&mut session, almost - run.host.now())
        .expect("poll");
    assert_eq!(fusion_sent(&device), None);

    // Warmed up, but a shot is open: held.
    let (trigger, rest) = split_trigger(&FakeShot::xi_full_swing());
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    run.poll_for(&mut session, Duration::from_millis(100))
        .expect("poll");
    assert!(run.host.now() >= session.standard_since + camera::WARMUP);
    assert_eq!(fusion_sent(&device), None);

    // Applied once the shot is done, then re-armed.
    let armed = arms(&device);
    run.shot(&device, &mut session, &rest);
    run.poll_until(&mut session, |_| arms(&device) == armed + 2);
    run.armed(&mut session);
    let cam = fusion_sent(&device).expect("fusion config");
    let result_request = sent_index(&device, |f| f.type_id == 0x6D).expect("0x6D");
    let rearm = device
        .sent()
        .iter()
        .rposition(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x01])
        .expect("arm");
    let disarm = device.sent()[..cam]
        .iter()
        .rposition(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x00])
        .expect("disarm");
    assert!(
        result_request < disarm && disarm < cam && cam < rearm,
        "{result_request} {disarm} {cam} {rearm}"
    );
    assert!(run.events.iter().any(|e| matches!(
        e,
        DeviceEvent::Log(Level::Info, l) if l.starts_with("camera warmup complete")
    )));
}

/// The armed device is disarmed before the raw Fusion config and armed again
/// after it.
#[test]
fn the_raw_fusion_camera_config_is_sent_disarmed() {
    let mut run = Run::new();
    let mut mevo = driver(Config {
        camera_mode: Some(CameraMode::RawFusion),
        ..Config::default()
    });
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let armed = arms(&device);
    // The warmup, then the config and its re-arm.
    run.poll_for(&mut session, camera::WARMUP + Duration::from_secs(1))
        .expect("warmup");
    assert_eq!(arms(&device), armed + 1);
    assert!(status(&run.events).blockers.is_empty());
    let raw = CamConfig::raw_fusion_preset().encode();
    let sent = device.sent();
    let cam = sent
        .iter()
        .position(|f| f.dest == BusAddr::Pi && f.type_id == 0x82 && f.payload == raw)
        .expect("raw fusion config");
    let disarm = sent[..cam]
        .iter()
        .rposition(|f| f.type_id == 0xB0)
        .expect("B0 before the config");
    assert_eq!(sent[disarm].payload, [0x01, 0x00]);
    assert!(
        sent[cam..]
            .iter()
            .any(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x01])
    );
    assert_eq!(warns(&run.events, "camera"), Vec::<&str>::new());
}

fn warns<'a>(events: &'a [DeviceEvent], needle: &str) -> Vec<&'a str> {
    events
        .iter()
        .filter_map(|e| match e {
            DeviceEvent::Log(Level::Warn, l) if l.contains(needle) => Some(l.as_str()),
            _ => None,
        })
        .collect()
}

fn phases(events: &[DeviceEvent]) -> Vec<&'static str> {
    events
        .iter()
        .filter_map(|e| match e {
            DeviceEvent::Phase(p) => Some(*p),
            _ => None,
        })
        .collect()
}

/// A Fusion setup the device never finishes, or refuses, raises one alert
/// and one warning with the step; the session carries on armed and ready,
/// the Fusion config is not sent again, and the next shot is reported.
/// Each step's name is covered by the client tests; here one unanswered and
/// one refused step, one in each Fusion mode.
#[test]
fn a_fusion_camera_setup_the_device_does_not_finish_alerts_and_the_session_carries_on() {
    let cases = [
        (
            CameraMode::Fusion,
            CameraFault::Ignore(0x83),
            "camera config readback",
            "no answer",
        ),
        (
            CameraMode::RawFusion,
            CameraFault::Refuse(0x81),
            "camera start ack",
            "refused: PI 0x94 021201",
        ),
    ];
    for (mode, fault, step, how) in cases {
        let mut run = Run::new();
        let mut mevo = driver(Config {
            camera_mode: Some(mode),
            ..Config::default()
        });
        let device = FakeDevice::mevo_plus();
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let cam = match mode {
            CameraMode::Fusion => CamConfig::fusion_preset(),
            _ => CamConfig::raw_fusion_preset(),
        }
        .encode();
        let fusion_configs = |device: &FakeDevice| {
            device
                .sent()
                .iter()
                .filter(|f| f.dest == BusAddr::Pi && f.type_id == 0x82 && f.payload == cam)
                .count()
        };

        device.set_camera_fault(Some(fault));
        let start = run.events.len();
        // The warmup, then the setup the device does not finish.
        run.poll_for(
            &mut session,
            camera::WARMUP + CAMERA_SETUP_TIMEOUT + Duration::from_secs(1),
        )
        .expect("carries on");
        assert!(
            status(&run.events).blockers.is_empty(),
            "{mode:?} {fault:?}"
        );

        let events = &run.events[start..];
        assert_eq!(
            alerts(events)
                .iter()
                .map(|a| a.message.as_str())
                .collect::<Vec<_>>(),
            [
                "The Mevo+ didn't finish the Fusion camera setup, so it stays in standard camera mode. Check that the Pro Package is on, or try the other Fusion camera mode."
            ],
            "{mode:?} {fault:?}"
        );
        let warned = warns(events, "did not finish");
        assert_eq!(warned.len(), 1, "{mode:?} {fault:?}");
        assert!(warned[0].contains(step), "{}", warned[0]);
        assert!(warned[0].contains(how), "{}", warned[0]);
        assert_eq!(
            phases(events),
            ["configuring", "measuring"],
            "{mode:?} {fault:?}"
        );
        assert_eq!(fusion_configs(&device), 1);
        assert!(!device.sent().is_empty() && arms(&device) == 2);

        // No retry, no error, and a shot still goes through.
        for _ in 0..10 {
            run.poll(&mut session).expect("poll");
        }
        assert_eq!(fusion_configs(&device), 1);
        device.set_camera_fault(None);
        let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
        assert_eq!(
            lifecycle(&shot),
            [
                "shot.trigger",
                "shot.launch",
                "shot.flight",
                "shot.club",
                "shot.finished"
            ],
            "{mode:?} {fault:?}"
        );
        assert_eq!(alerts(&run.events[start..]).len(), 1);
    }
}

/// The warmup config the device does not finish: an alert that says the
/// camera stays as it started, and the arm follows.
#[test]
fn a_camera_warmup_the_device_does_not_finish_alerts_and_arms() {
    for fault in [CameraFault::Ignore(0x82), CameraFault::Refuse(0x82)] {
        for mode in [CameraMode::Standard, CameraMode::Fusion] {
            let mut run = Run::new();
            let mut mevo = driver(Config {
                camera_mode: Some(mode),
                ..Config::default()
            });
            let device = FakeDevice::mevo_plus();
            device.set_camera_fault(Some(fault));
            let mut session = run
                .connect(&mut mevo, device.clone(), full())
                .expect("connect");
            run.armed(&mut session);
            assert!(session.client.is_armed());
            // The Fusion config, when configured, follows the warmup.
            run.poll_for(&mut session, camera::WARMUP).expect("warmup");
            let warned = warns(&run.events, "did not finish the camera setup");
            assert_eq!(warned.len(), 1, "{fault:?} {mode:?}");
            assert!(warned[0].contains("camera config ack"), "{}", warned[0]);
            assert_eq!(
                alerts(&run.events)[0].message,
                "The Mevo+ didn't finish the camera setup, so the camera stays as it started.",
                "{fault:?} {mode:?}"
            );
        }
    }
}

/// A device that finishes the camera setup raises nothing, in every camera
/// mode.
#[test]
fn a_camera_setup_the_device_finishes_raises_no_alert() {
    for mode in [
        CameraMode::Standard,
        CameraMode::Fusion,
        CameraMode::RawFusion,
    ] {
        let mut run = Run::new();
        let mut mevo = driver(Config {
            camera_mode: Some(mode),
            ..Config::default()
        });
        let device = FakeDevice::mevo_plus();
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        run.poll_for(&mut session, camera::WARMUP).expect("warmup");
        // The Fusion config and its re-arm.
        let wanted_arms = if mode == CameraMode::Standard { 1 } else { 2 };
        let give_up = run.host.now() + GIVE_UP;
        while run.host.now() < give_up
            && (arms(&device) < wanted_arms || !status(&run.events).blockers.is_empty())
        {
            run.poll(&mut session).expect("poll");
        }
        assert_eq!(arms(&device), wanted_arms, "{mode:?}");
        assert!(status(&run.events).blockers.is_empty(), "{mode:?}");
        assert!(alerts(&run.events).is_empty(), "{mode:?}");
        assert!(warns(&run.events, "did not finish").is_empty(), "{mode:?}");
        let shot = run.shot(&device, &mut session, &FakeShot::xi_full_swing());
        assert_eq!(
            lifecycle(&shot),
            [
                "shot.trigger",
                "shot.launch",
                "shot.flight",
                "shot.club",
                "shot.finished"
            ]
        );
    }
}

#[test]
fn a_mevo_mode_change_sends_only_the_mode_and_re_arms() {
    let mut run = Run::new();
    let config = Config::default();
    let mut mevo = driver(config.clone());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    let armed = arms(&device);
    let sent = device.sent().len();
    run.hints(
        &mut session,
        &TurnHints::default().with_mode(Mode::Chipping),
    );
    run.poll_until(&mut session, |_| arms(&device) == armed + 1);
    run.armed(&mut session);
    assert_eq!(session.mode(), Mode::Chipping);
    let after: Vec<(u8, Vec<u8>)> = device.sent()[sent..]
        .iter()
        .filter(|f| f.dest == BusAddr::Avr && f.type_id != 0xAA)
        .map(|f| (f.type_id, f.payload.clone()))
        .collect();
    let chipping = config.mevo_mode(Mode::Chipping);
    // Disarm, config gate, the mode and its commit, then the arm: no
    // parameters and no radar calibration.
    assert_eq!(
        after.iter().map(|(t, _)| *t).collect::<Vec<_>>(),
        [0xB0, 0xB0, 0xA5, 0xB0, 0xB0]
    );
    assert_eq!(after[2].1.last(), Some(&chipping));
    assert_eq!(after[4].1, [0x01, 0x01]);
}

/// The camera configs (0x82 payloads) sent to the Pi from frame `from` on.
fn cam_configs(device: &FakeDevice, from: usize) -> Vec<Vec<u8>> {
    device.sent()[from..]
        .iter()
        .filter(|f| f.dest == BusAddr::Pi && f.type_id == 0x82)
        .map(|f| f.payload.clone())
        .collect()
}

/// The arms and disarms (0xB0 payloads `01 01` and `01 00`) sent from
/// frame `from` on.
fn arm_states(device: &FakeDevice, from: usize) -> Vec<Vec<u8>> {
    device.sent()[from..]
        .iter()
        .filter(|f| f.type_id == 0xB0)
        .map(|f| f.payload.clone())
        .collect()
}

/// Whether the driver logged a line at `level` containing `needle`.
fn logged(events: &[DeviceEvent], level: Level, needle: &str) -> bool {
    events
        .iter()
        .any(|e| matches!(e, DeviceEvent::Log(l, t) if *l == level && t.contains(needle)))
}

/// On a Mevo+ in standard camera mode, starting alignment disarms the
/// device and sends the alignment config; the device stays disarmed, and
/// the session alive on status polls, for as long as alignment lasts.
/// Stopping sends the warmup config and arms. Stopping while not aligning
/// and starting while aligning do nothing.
#[test]
fn alignment_on_a_standard_mevo_plus_streams_disarmed_then_restores_and_arms() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);

    let mark = device.sent().len();
    run.action(&mut session, MevoAction::StopAlignment);
    run.poll_for(&mut session, Duration::from_secs(1))
        .expect("poll");
    assert!(logged(&run.events, Level::Debug, "already not aligning"));
    assert_eq!(cam_configs(&device, mark), Vec::<Vec<u8>>::new());
    assert_eq!(arm_states(&device, mark), Vec::<Vec<u8>>::new());

    let mark = device.sent().len();
    let events = run.events.len();
    run.action(&mut session, MevoAction::StartAlignment);
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Log(Level::Info, l) if l.starts_with("device configured")),
    );
    assert_eq!(
        cam_configs(&device, mark),
        [CamConfig::alignment_preset().encode()]
    );
    assert_eq!(arm_states(&device, mark), [vec![0x01, 0x00]]);
    assert!(phases(&run.events[events..]).contains(&"aligning"));
    assert_eq!(status(&run.events).blockers, ["not_armed"]);

    // Longer than the stale timeout: status polls keep the session alive,
    // and nothing arms the device.
    let polls = device.sent().len();
    run.action(&mut session, MevoAction::StartAlignment);
    run.poll_for(&mut session, STALE_TIMEOUT * 3)
        .expect("aligning");
    assert!(logged(&run.events, Level::Debug, "already aligning"));
    assert!(
        device.sent()[polls..]
            .iter()
            .any(|f| f.dest == BusAddr::Dsp && f.type_id == 0xAA)
    );
    assert_eq!(cam_configs(&device, mark).len(), 1);
    assert_eq!(arm_states(&device, mark), [vec![0x01, 0x00]]);
    assert_eq!(status(&run.events).blockers, ["not_armed"]);

    let mark = device.sent().len();
    run.action(&mut session, MevoAction::StopAlignment);
    run.armed(&mut session);
    assert_eq!(
        cam_configs(&device, mark),
        [CamConfig::warmup_preset().encode()]
    );
    assert_eq!(arm_states(&device, mark), [vec![0x01, 0x01]]);
    let sent = &device.sent()[mark..];
    let cam = sent.iter().position(|f| f.type_id == 0x82).expect("0x82");
    let arm = sent.iter().position(|f| f.type_id == 0xB0).expect("arm");
    assert!(cam < arm, "{cam} {arm}");
    assert_eq!(warns(&run.events, "camera"), Vec::<&str>::new());
}

/// In a Fusion camera mode, alignment takes the camera out of Fusion. A
/// stop before the camera has run in standard mode for the warmup sends the
/// warmup config and arms, and the Fusion config follows once the warmup
/// since the alignment started has passed; a stop after that sends the
/// Fusion config at once.
#[test]
fn alignment_in_fusion_mode_keeps_the_standard_mode_warmup() {
    for (mode, fusion) in [
        (CameraMode::Fusion, CamConfig::fusion_preset()),
        (CameraMode::RawFusion, CamConfig::raw_fusion_preset()),
    ] {
        let mut run = Run::new();
        let mut mevo = driver(Config {
            camera_mode: Some(mode),
            ..Config::default()
        });
        let device = FakeDevice::mevo_plus();
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let fusion = fusion.encode();
        run.poll_for(&mut session, camera::WARMUP + Duration::from_secs(1))
            .expect("warmup");
        run.armed(&mut session);
        assert_eq!(cam_configs(&device, 0).last(), Some(&fusion));

        // A short alignment: the warmup config, the arm, then the Fusion
        // config once the camera has warmed up again.
        let mark = device.sent().len();
        let started = run.host.now();
        run.action(&mut session, MevoAction::StartAlignment);
        run.poll_for(&mut session, Duration::from_secs(2))
            .expect("aligning");
        assert_eq!(
            cam_configs(&device, mark),
            [CamConfig::alignment_preset().encode()]
        );
        run.action(&mut session, MevoAction::StopAlignment);
        run.armed(&mut session);
        assert_eq!(
            cam_configs(&device, mark),
            [
                CamConfig::alignment_preset().encode(),
                CamConfig::warmup_preset().encode()
            ]
        );
        assert_eq!(
            arm_states(&device, mark),
            [vec![0x01, 0x00], vec![0x01, 0x01]]
        );
        let almost = started + camera::WARMUP - Duration::from_millis(100);
        run.poll_for(&mut session, almost - run.host.now())
            .expect("poll");
        assert_eq!(cam_configs(&device, mark).len(), 2);
        run.poll_for(&mut session, Duration::from_secs(1))
            .expect("poll");
        run.armed(&mut session);
        assert_eq!(cam_configs(&device, mark).last(), Some(&fusion));
        assert_eq!(
            arm_states(&device, mark),
            [
                vec![0x01, 0x00],
                vec![0x01, 0x01],
                vec![0x01, 0x00],
                vec![0x01, 0x01]
            ]
        );

        // A long alignment: the Fusion config at once on stop.
        let mark = device.sent().len();
        run.action(&mut session, MevoAction::StartAlignment);
        run.poll_for(&mut session, camera::WARMUP + Duration::from_secs(1))
            .expect("aligning");
        run.action(&mut session, MevoAction::StopAlignment);
        run.armed(&mut session);
        assert_eq!(
            cam_configs(&device, mark),
            [CamConfig::alignment_preset().encode(), fusion.clone()]
        );
        assert_eq!(
            arm_states(&device, mark),
            [vec![0x01, 0x00], vec![0x01, 0x01]]
        );
        assert_eq!(warns(&run.events, "camera"), Vec::<&str>::new());
    }
}

/// A Mevo Gen2 aligns like a Mevo+: starting sends the alignment config and
/// leaves the device disarmed; stopping sends the standard config and arms.
#[test]
fn alignment_on_a_mevo_gen2_streams_disarmed_then_restores_and_arms() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_gen2();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);

    let mark = device.sent().len();
    run.action(&mut session, MevoAction::StartAlignment);
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Log(Level::Info, l) if l.starts_with("device configured")),
    );
    assert_eq!(
        cam_configs(&device, mark),
        [CamConfig::alignment_preset().encode()]
    );
    assert_eq!(arm_states(&device, mark), [vec![0x01, 0x00]]);
    assert_eq!(status(&run.events).blockers, ["not_armed"]);

    let mark = device.sent().len();
    run.action(&mut session, MevoAction::StopAlignment);
    run.armed(&mut session);
    assert_eq!(
        cam_configs(&device, mark),
        [CamConfig::warmup_preset().encode()]
    );
    assert_eq!(arm_states(&device, mark), [vec![0x01, 0x01]]);
    assert_eq!(warns(&run.events, "camera"), Vec::<&str>::new());
}

/// A start that arrives while a shot is open waits for the shot to finish:
/// the device is disarmed, and only then sent the alignment config, so it
/// ends disarmed while aligning and nothing arms it again.
#[test]
fn alignment_started_during_a_shot_waits_for_the_shot_then_disarms() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);

    let (trigger, rest) = split_trigger(&FakeShot::xi_full_swing());
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    let mark = device.sent().len();
    run.action(&mut session, MevoAction::StartAlignment);
    for _ in 0..5 {
        run.poll(&mut session).expect("poll");
    }
    // Held: nothing is sent while the shot is open.
    assert_eq!(cam_configs(&device, mark), Vec::<Vec<u8>>::new());
    assert_eq!(arm_states(&device, mark), Vec::<Vec<u8>>::new());

    run.shot(&device, &mut session, &rest);
    run.poll_until(
        &mut session,
        |e| matches!(e, DeviceEvent::Log(Level::Info, l) if l.starts_with("device configured")),
    );
    run.poll_for(&mut session, Duration::from_secs(5))
        .expect("aligning");
    assert_eq!(
        cam_configs(&device, mark),
        [CamConfig::alignment_preset().encode()]
    );
    let sent = &device.sent()[mark..];
    let disarm = sent
        .iter()
        .rposition(|f| f.type_id == 0xB0 && f.payload == [0x01, 0x00])
        .expect("disarm");
    let cam = sent.iter().position(|f| f.type_id == 0x82).expect("0x82");
    assert!(disarm < cam, "{disarm} {cam}");
    assert!(
        sent[disarm..]
            .iter()
            .all(|f| !(f.type_id == 0xB0 && f.payload == [0x01, 0x01])),
        "armed again while aligning"
    );
    assert_eq!(status(&run.events).blockers, ["not_armed"]);
}

/// Alignment doesn't apply to an Xi or an X2: an action logs so and sends
/// nothing.
#[test]
fn alignment_does_not_apply_to_other_models() {
    for (device, name) in [(FakeDevice::xi(), "Xi"), (FakeDevice::x2(), "X2")] {
        let mut run = Run::new();
        let mut mevo = driver(Config::default());
        let mut session = run
            .connect(&mut mevo, device.clone(), full())
            .expect("connect");
        run.armed(&mut session);
        let mark = device.sent().len();
        run.action(&mut session, MevoAction::StartAlignment);
        run.poll_for(&mut session, Duration::from_secs(1))
            .expect("poll");
        assert!(
            logged(
                &run.events,
                Level::Info,
                &format!("alignment doesn't apply to the {name}")
            ),
            "{name}"
        );
        assert_eq!(cam_configs(&device, mark), Vec::<Vec<u8>>::new(), "{name}");
        assert_eq!(arm_states(&device, mark), Vec::<Vec<u8>>::new(), "{name}");
        assert!(status(&run.events).blockers.is_empty(), "{name}");
    }
}

// -- Mevo: the club in hand (param 0x16) and the camera start --------------

/// The param 0x16 writes to the AVR from frame `from` on, as signed values.
fn club_writes(device: &FakeDevice, from: usize) -> Vec<i32> {
    device.sent()[from..]
        .iter()
        .filter(|f| f.dest == BusAddr::Avr && f.type_id == 0xBF && f.payload.get(3) == Some(&0x16))
        .map(|f| crate::codec::read_int24(&f.payload, 4).expect("INT24"))
        .collect()
}

/// The AVR frames sent from frame `from` on, without status polls.
fn avr_frames(device: &FakeDevice, from: usize) -> Vec<(u8, Vec<u8>)> {
    device.sent()[from..]
        .iter()
        .filter(|f| f.dest == BusAddr::Avr && f.type_id != 0xAA)
        .map(|f| (f.type_id, f.payload.clone()))
        .collect()
}

fn club(club: flightrelay::Club) -> TurnHints {
    full().with_club(club)
}

#[test]
fn the_club_category_of_each_club() {
    use flightrelay::Club;
    for c in Club::ALL {
        let want = match c {
            Club::Driver | Club::MiniDriver => 0,
            Club::PitchingWedge | Club::GapWedge | Club::SandWedge | Club::LobWedge => 2,
            Club::Putter => -1,
            _ => 1,
        };
        assert_eq!(mevo_club(Some(*c)).param_value(), want, "{c}");
    }
    assert_eq!(mevo_club(None).param_value(), -1);
}

/// A Mevo+ and a Mevo Gen2 connect with the club category in the full
/// settings, after the tee height and before the mode: the hinted club's,
/// or -1 with no club. The X2 gets no param 0x16.
#[test]
fn a_mevo_connect_writes_the_club_category_and_an_x2_connect_does_not() {
    use flightrelay::Club;
    for (device, hints, want) in [
        (FakeDevice::mevo_plus(), club(Club::Driver), vec![0]),
        (FakeDevice::mevo_plus(), club(Club::Iron7), vec![1]),
        (FakeDevice::mevo_gen2(), club(Club::SandWedge), vec![2]),
        (FakeDevice::mevo_plus(), club(Club::Putter), vec![-1]),
        (FakeDevice::mevo_gen2(), full(), vec![-1]),
        (FakeDevice::x2(), club(Club::Driver), vec![]),
    ] {
        let mut run = Run::new();
        let mut mevo = driver(Config::default());
        let mut session = run
            .connect(&mut mevo, device.clone(), hints)
            .expect("connect");
        run.armed(&mut session);
        assert_eq!(club_writes(&device, 0), want, "{hints:?}");
        if want.is_empty() {
            continue;
        }
        let params: Vec<u8> = avr_frames(&device, 0)
            .iter()
            .filter(|(t, _)| *t == 0xBF)
            .map(|(_, p)| p[3])
            .collect();
        assert_eq!(params, [0x06, 0x0F, 0x26, 0x16], "{hints:?}");
    }
}

/// A club change to another category disarms, writes param 0x16 alone
/// between two config gates and re-arms; a club in the same category
/// sends nothing.
#[test]
fn a_mevo_club_change_writes_the_category_alone_and_one_in_the_same_category_nothing() {
    use flightrelay::Club;
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), club(Club::Iron7))
        .expect("connect");
    run.armed(&mut session);

    // Same category: nothing is sent.
    let mark = device.sent().len();
    for c in [Club::Iron5, Club::Wood3, Club::Hybrid4] {
        run.hints(&mut session, &club(c));
    }
    run.poll_for(&mut session, Duration::from_secs(1))
        .expect("poll");
    assert_eq!(avr_frames(&device, mark), Vec::new());
    assert_eq!(session.club(), MevoClub::WoodOrIron);

    // Another category: disarm, gate, the write and its commit, arm.
    let armed = arms(&device);
    let mark = device.sent().len();
    run.hints(&mut session, &club(Club::Driver));
    run.poll_until(&mut session, |_| arms(&device) == armed + 1);
    run.armed(&mut session);
    assert_eq!(
        avr_frames(&device, mark),
        [
            (0xB0, vec![0x01, 0x00]),
            (0xB0, vec![0x01, 0x00]),
            (0xBF, vec![0x06, 0x00, 0x00, 0x16, 0x00, 0x00, 0x00]),
            (0xB0, vec![0x01, 0x00]),
            (0xB0, vec![0x01, 0x01]),
        ]
    );
    assert_eq!(session.club(), MevoClub::Driver);
    assert!(logged(
        &run.events,
        Level::Info,
        "club change: wood/hybrid/iron -> driver (DR) param 0x16=0"
    ));

    // No club: -1.
    let armed = arms(&device);
    let mark = device.sent().len();
    run.hints(&mut session, &full());
    run.poll_until(&mut session, |_| arms(&device) == armed + 1);
    assert_eq!(club_writes(&device, mark), [-1]);
}

/// A mode and a club change in one turn go out together: one disarm, the
/// mode, the club category, one arm.
#[test]
fn a_mevo_mode_and_club_change_together_share_one_disarm_and_arm() {
    use flightrelay::Club;
    let mut run = Run::new();
    let config = Config::default();
    let mut mevo = driver(config.clone());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), club(Club::Iron7))
        .expect("connect");
    run.armed(&mut session);
    let armed = arms(&device);
    let mark = device.sent().len();
    run.hints(
        &mut session,
        &TurnHints::default()
            .with_mode(Mode::Chipping)
            .with_club(Club::LobWedge),
    );
    run.poll_until(&mut session, |_| arms(&device) == armed + 1);
    run.armed(&mut session);
    let types: Vec<u8> = avr_frames(&device, mark).iter().map(|(t, _)| *t).collect();
    assert_eq!(types, [0xB0, 0xB0, 0xA5, 0xB0, 0xB0, 0xBF, 0xB0, 0xB0]);
    assert_eq!(club_writes(&device, mark), [2]);
    assert_eq!(session.mode(), Mode::Chipping);
}

/// A club change while a shot is open waits for the shot to finish, then
/// writes param 0x16 after the shot's own re-arm. A change back to the
/// category the device has drops it.
#[test]
fn a_mevo_club_change_during_a_shot_is_applied_when_the_shot_completes() {
    use flightrelay::Club;
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), club(Club::Driver))
        .expect("connect");
    run.armed(&mut session);
    let armed = arms(&device);

    let (trigger, rest) = split_trigger(&mevo_swing(false, true));
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    let mark = device.sent().len();
    run.hints(&mut session, &club(Club::GapWedge));
    for _ in 0..5 {
        run.poll(&mut session).expect("poll");
    }
    // Deferred: nothing is sent while the shot is open.
    assert_eq!(device.sent().len(), mark);
    assert_eq!(session.club(), MevoClub::Driver);
    assert!(logged(
        &run.events,
        Level::Info,
        "deferred club change to wedge (GW)"
    ));

    run.shot(&device, &mut session, &rest);
    run.poll_until(&mut session, |_| arms(&device) == armed + 2);
    run.armed(&mut session);
    assert_eq!(session.club(), MevoClub::Wedge);
    assert_eq!(club_writes(&device, mark), [2]);
    // Written after the shot's own re-arm.
    let sent = device.sent();
    let result_request = sent[mark..]
        .iter()
        .position(|f| f.type_id == 0x6D)
        .expect("0x6D");
    let write = sent[mark..]
        .iter()
        .position(|f| f.type_id == 0xBF && f.payload.get(3) == Some(&0x16))
        .expect("club write");
    assert!(write > result_request);

    // A change back to the current category during a shot is dropped.
    let (trigger, rest) = split_trigger(&mevo_swing(false, true));
    device.push(trigger.src, trigger.type_id, trigger.payload);
    run.poll_until(&mut session, |e| {
        matches!(e, DeviceEvent::Frp(FrpBody::ShotTrigger(_)))
    });
    let mark = device.sent().len();
    run.hints(&mut session, &club(Club::Iron9));
    run.hints(&mut session, &club(Club::SandWedge));
    run.shot(&device, &mut session, &rest);
    run.poll_for(&mut session, Duration::from_secs(1))
        .expect("poll");
    assert_eq!(club_writes(&device, mark), Vec::<i32>::new());
    assert_eq!(session.club(), MevoClub::Wedge);
}

/// The Xi takes no club hint: its param 0x16 stays the shot type, and a
/// club change sends nothing.
#[test]
fn a_club_hint_changes_nothing_on_an_xi() {
    use flightrelay::Club;
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::xi();
    let mut session = run
        .connect(&mut mevo, device.clone(), club(Club::SandWedge))
        .expect("connect");
    run.armed(&mut session);
    assert_eq!(xi_club_type(&device), Some(1));
    let mark = device.sent().len();
    run.hints(&mut session, &club(Club::Driver));
    run.poll_for(&mut session, Duration::from_secs(1))
        .expect("poll");
    assert!(
        !device.sent()[mark..]
            .iter()
            .any(|f| matches!(f.type_id, 0xBF | 0xA5 | 0xB0)),
        "{:?}",
        &device.sent()[mark..]
    );
    assert!(logged(
        &run.events,
        Level::Debug,
        "don't apply to the device"
    ));
}

/// On a Mevo the camera starts with streaming (0x81 `[01 03]`) and PI
/// param 0x02 is written as 0, for every camera config.
#[test]
fn a_mevo_starts_the_camera_streaming_and_writes_pi_param_2_as_zero() {
    let mut run = Run::new();
    let mut mevo = driver(Config::default());
    let device = FakeDevice::mevo_plus();
    let mut session = run
        .connect(&mut mevo, device.clone(), full())
        .expect("connect");
    run.armed(&mut session);
    run.action(&mut session, MevoAction::StartAlignment);
    run.poll_for(&mut session, Duration::from_secs(1))
        .expect("poll");
    run.action(&mut session, MevoAction::StopAlignment);
    run.armed(&mut session);
    let sent = device.sent();
    let to_pi = |t: u8| -> Vec<Vec<u8>> {
        sent.iter()
            .filter(|f| f.dest == BusAddr::Pi && f.type_id == t)
            .map(|f| f.payload.clone())
            .collect()
    };
    // Warmup, alignment and the warmup again.
    assert_eq!(to_pi(0x82).len(), 3);
    assert_eq!(to_pi(0x81), vec![vec![0x01, 0x03]; 3]);
    assert_eq!(
        to_pi(0xBF),
        vec![vec![0x06, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00]; 3]
    );
}
