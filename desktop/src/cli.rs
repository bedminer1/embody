//! One-shot commands for LLMs and scripts: `embody-desktop rover <command>`.
//!
//! Each call connects, does one bounded thing, stops the rover, and prints
//! exactly one JSON object on stdout. The exit code is 0 for ok, 1 for a
//! failure and 2 for a bad request. `rover help` describes the commands.
use crate::nav::{self, Executor, Skill, Step};
use crate::protocol::{Pose, Telemetry};
use crate::transport::Connection;
use serde_json::{json, Value};
use std::thread;
use std::time::{Duration, Instant};

const MAX_METERS: f64 = 3.0;
const MAX_DEGREES: f64 = 180.0;
/// Turns and drives smaller than these are skipped.
const MIN_DEGREES: f64 = 1.0;
const MIN_METERS: f64 = 0.01;
const DEFAULT_WAIT_SECONDS: f64 = 10.0;
const TICK: Duration = Duration::from_millis(100);
/// Telemetry is normally 4-20 Hz, so this long without any means the link stalled.
const STALL: Duration = Duration::from_millis(1500);
const FIRST_TELEMETRY: Duration = Duration::from_secs(4);
const SETTLE: Duration = Duration::from_millis(500);
const SKILL_LIMIT: Duration = Duration::from_secs(60);

#[derive(Debug, PartialEq)]
enum Request {
    Help,
    Status,
    Stop,
    ResetPose,
    Look(String),
    /// Turn by `degrees` (positive is left), then drive `meters` straight
    /// along the new heading (negative reverses).
    Move { degrees: f64, meters: f64, speed: f64 },
}

/// Where pose estimates come from. Only the RVR's own locator exists today:
/// wheel encoders for distance and the IMU for heading. A visual odometry
/// source can be added as another variant without changing the commands.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Odometry {
    RoverLocator,
}

impl Odometry {
    fn parse(name: &str) -> Result<Self, String> {
        match name {
            "rover" => Ok(Self::RoverLocator),
            other => Err(format!("Unknown odometry {other:?}; only \"rover\" exists")),
        }
    }

    fn describe(self) -> &'static str {
        match self {
            Self::RoverLocator => "rover locator: wheel encoders for distance, IMU for heading; drifts with distance and slip",
        }
    }

    fn pose(self, session: &Session) -> Option<Pose> {
        match self {
            Self::RoverLocator => session.telemetry.as_ref().and_then(|data| data.pose),
        }
    }
}

struct Args {
    rover: Option<String>,
    target: Option<String>,
    wait: f64,
    odometry: Odometry,
    name: String,
    request: Request,
}

struct Failure {
    code: &'static str,
    message: String,
    hint: &'static str,
    retryable: bool,
    /// What finished before the failure, if anything.
    partial: Value,
}

const LINK_HINT: &str = "The rover stops by itself within 0.5 s of losing the link. \
The board resets itself if the link stays down; retry in about 30 s, and check the pose \
before moving again because the move may be incomplete.";
const NOT_LINKED_HINT: &str = "The board is online but the rover is not answering. Ask a \
human to check that the rover is on and wired. The board keeps retrying every 5 s.";

fn number(text: Option<&String>, name: &str, low: f64, high: f64) -> Result<f64, String> {
    let text = text.ok_or_else(|| format!("{name} is required"))?;
    let value: f64 = text
        .parse()
        .map_err(|_| format!("{name} must be a number, got {text:?}"))?;
    if !value.is_finite() || value < low || value > high {
        return Err(format!("{name} must be between {low} and {high}, got {value}"));
    }
    Ok(value)
}

fn parse(args: &[String]) -> Result<Args, String> {
    let mut rover = None;
    let mut target = None;
    let mut wait = DEFAULT_WAIT_SECONDS;
    let mut speed = None;
    let mut odometry = Odometry::RoverLocator;
    let mut words = Vec::new();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--rover" => rover = Some(iter.next().ok_or("--rover needs HOST[:PORT]")?.clone()),
            "--target" => target = Some(iter.next().ok_or("--target needs an SSH host")?.clone()),
            "--wait" => wait = number(iter.next(), "--wait", 0.0, 120.0)?,
            "--speed" => speed = Some(number(iter.next(), "--speed", nav::MIN_SPEED, nav::MAX_SPEED)?),
            "--odometry" => odometry = Odometry::parse(iter.next().ok_or("--odometry needs a source")?)?,
            "--help" | "-h" => words.push("help".to_string()),
            _ if arg.starts_with("--") => return Err(format!("Unknown option {arg}")),
            _ => words.push(arg.clone()),
        }
    }
    let name = words.first().cloned().unwrap_or_else(|| "help".to_string());
    let value = words.get(1);
    let request = match name.as_str() {
        "help" => Request::Help,
        "status" => Request::Status,
        "stop" => Request::Stop,
        "reset-pose" => Request::ResetPose,
        "move" => {
            let degrees = number(value, "degrees", -MAX_DEGREES, MAX_DEGREES)?;
            let meters = number(words.get(2), "meters", -MAX_METERS, MAX_METERS)?;
            let speed = match (words.get(3), speed) {
                (Some(_), Some(_)) => return Err("give the speed once, as SPEED or --speed".into()),
                (Some(text), None) => number(Some(text), "speed", nav::MIN_SPEED, nav::MAX_SPEED)?,
                (None, given) => given.unwrap_or(nav::DEFAULT_SPEED),
            };
            if words.len() > 4 {
                return Err("move takes DEGREES METERS [SPEED]".into());
            }
            if degrees.abs() < MIN_DEGREES && meters.abs() < MIN_METERS {
                return Err("move needs a turn of at least 1 degree or a drive of at least 0.01 m".into());
            }
            Request::Move { degrees, meters, speed }
        }
        "look" => Request::Look(value.ok_or("look needs a file path for the JPEG")?.clone()),
        other => return Err(format!("Unknown command {other:?}; run `rover help`")),
    };
    Ok(Args {
        rover,
        target,
        wait,
        odometry,
        name,
        request,
    })
}

fn help() -> Value {
    json!({
        "summary": "Controls a Sphero RVR. Each call does one bounded action, stops the rover, and prints one JSON object. Check `ok`, then read `result` or `error`.",
        "connect": "Set EMBODY_ROVER=HOST[:PORT], or pass --rover HOST[:PORT]. Only one client can connect at a time.",
        "safety": "No obstacle sensing. Move in short steps and check `result` after each. Only move when a human has confirmed the area is clear. Every move ends stopped, and the rover stops by itself if the link is lost.",
        "commands": {
            "move DEGREES METERS [SPEED]": format!("Turn on the spot by DEGREES (positive is left/counter-clockwise, -{MAX_DEGREES} to {MAX_DEGREES}), then drive METERS straight along the new heading (negative reverses, up to {MAX_METERS}). Either may be 0 to skip it. SPEED is the drive speed in m/s, {} to {}, default {}.", nav::MIN_SPEED, nav::MAX_SPEED, nav::DEFAULT_SPEED),
            "status": "Link, battery, pose and any error. Does not move.",
            "stop": "Stop the motors now.",
            "reset-pose": "Make the current position (0, 0) and the current heading yaw 0.",
            "look PATH": "Save a camera JPEG to PATH. Fails with no_camera on boards without one.",
            "help": "This text. Does not connect."
        },
        "examples": {"move 45 1": "turn 45 degrees left, then drive 1 m forward", "move -90 0": "turn 90 degrees right only", "move 0 -0.5": "back up 0.5 m", "move 30 0.5 0.2": "turn 30 degrees left, then drive 0.5 m at 0.2 m/s", "triangle": "move 0 0.5; move 120 0.5; move 120 0.5; move 120 0 traces an equilateral triangle and ends facing the start heading"},
        "options": {"--rover HOST[:PORT]": "Rover address.", "--target SSH_HOST": "Reach a Pi agent through SSH instead.", "--wait SECONDS": format!("How long to keep trying to connect, default {DEFAULT_WAIT_SECONDS}."), "--odometry rover": "Pose source; `rover` is the only one for now."},
        "pose": "x and y in metres from the last reset, +y is the heading at reset. yaw in degrees, positive is left. Distance comes from wheel encoders, so slipping tracks still count as movement, and errors grow with every move.",
        "turning": "Turning on the spot is unreliable on the ground on this rover. A failed turn returns move_failed and skips the drive.",
        "errors": {"retryable true": "Worth retrying after a wait.", "retryable false": "Retrying as is will not help; read `hint`. `partial` shows what finished first."},
        "exit_codes": {"0": "ok", "1": "failure", "2": "bad request"}
    })
}

fn rover_json(telemetry: Option<&Telemetry>) -> Value {
    match telemetry {
        Some(data) => json!({
            "linked": data.rvr_connected,
            "battery_percent": data.battery.as_ref().and_then(|b| b["percentage"].as_u64()),
            "pose": data.pose,
            "tracks": data.tracks,
            "error": data.error,
        }),
        None => Value::Null,
    }
}

fn connect(args: &Args) -> Result<Connection, Failure> {
    if let Some(target) = &args.target {
        return Connection::connect(target).map_err(|message| Failure {
            code: "unreachable",
            message,
            hint: "Check the SSH host and that the Pi agent is running.",
            retryable: true,
            partial: Value::Null,
        });
    }
    let address = args
        .rover
        .clone()
        .or_else(|| std::env::var("EMBODY_ROVER").ok())
        .filter(|address| !address.is_empty())
        .ok_or(Failure {
            code: "no_address",
            message: "No rover address given".into(),
            hint: "Set EMBODY_ROVER=HOST[:PORT] or pass --rover HOST[:PORT]. The firmware logs it as `Listening on`.",
            retryable: false,
            partial: Value::Null,
        })?;
    let started = Instant::now();
    loop {
        match Connection::connect_direct(&address) {
            Ok(link) => return Ok(link),
            Err(message) => {
                if started.elapsed().as_secs_f64() >= args.wait {
                    let lower = message.to_lowercase();
                    return Err(if lower.contains("refused") {
                        Failure {
                            code: "busy",
                            message,
                            hint: "Connection refused. The board allows one client, so close any other, such as the desktop dashboard, and retry. If none is open, check the address.",
                            retryable: true,
                            partial: Value::Null,
                        }
                    } else {
                        Failure {
                            code: "unreachable",
                            message,
                            hint: "The board may be restarting (allow about 30 s), unpowered, on another network, or at a new address.",
                            retryable: true,
                            partial: Value::Null,
                        }
                    });
                }
                thread::sleep(Duration::from_secs(1));
            }
        }
    }
}

fn link_lost(message: String) -> Failure {
    Failure {
        code: "link_lost",
        message,
        hint: LINK_HINT,
        retryable: true,
        partial: Value::Null,
    }
}

/// Tracks the link while a command runs.
struct Session {
    link: Connection,
    telemetry: Option<Telemetry>,
    heard: Instant,
}

impl Session {
    fn poll(&mut self) -> Result<(), Failure> {
        let update = self.link.update();
        if let Some(reason) = update.disconnected {
            return Err(link_lost(format!("Connection closed: {reason}")));
        }
        if let Some(telemetry) = update.telemetry {
            self.telemetry = Some(telemetry);
            self.heard = Instant::now();
        }
        if self.heard.elapsed() > STALL {
            return Err(link_lost(format!(
                "No telemetry for {} ms",
                self.heard.elapsed().as_millis()
            )));
        }
        Ok(())
    }

    fn keys(&mut self, keys: &str) -> Result<(), Failure> {
        self.link
            .send_keys(keys)
            .map_err(|error| link_lost(format!("Send failed: {error}")))
    }

    /// Stop and give the rover a moment, so the reported pose is final.
    fn stop_and_settle(&mut self) -> Result<(), Failure> {
        let started = Instant::now();
        while started.elapsed() < SETTLE {
            self.keys("")?;
            thread::sleep(TICK);
            self.poll()?;
        }
        Ok(())
    }

    fn require_linked(&self) -> Result<(), Failure> {
        match &self.telemetry {
            Some(data) if data.rvr_connected => Ok(()),
            data => Err(Failure {
                code: "rover_not_linked",
                message: data
                    .as_ref()
                    .and_then(|data| data.error.clone())
                    .unwrap_or_else(|| "The rover is not linked".into()),
                hint: NOT_LINKED_HINT,
                retryable: true,
                partial: Value::Null,
            }),
        }
    }
}

fn open(args: &Args) -> Result<Session, Failure> {
    let link = connect(args)?;
    let mut session = Session {
        link,
        telemetry: None,
        heard: Instant::now(),
    };
    let started = Instant::now();
    while session.telemetry.is_none() {
        if started.elapsed() > FIRST_TELEMETRY {
            return Err(link_lost("Connected, but no telemetry arrived".into()));
        }
        session.keys("")?;
        thread::sleep(TICK);
        let update = session.link.update();
        if let Some(reason) = update.disconnected {
            return Err(link_lost(format!("Connection closed: {reason}")));
        }
        if let Some(telemetry) = update.telemetry {
            session.telemetry = Some(telemetry);
            session.heard = Instant::now();
        }
    }
    Ok(session)
}

fn round(value: f64, places: i32) -> f64 {
    let scale = 10f64.powi(places);
    (value * scale).round() / scale
}

fn rounded(pose: Option<Pose>) -> Value {
    pose.map_or(Value::Null, |p| json!({"x": round(p.x, 3), "y": round(p.y, 3), "yaw": round(p.yaw, 1)}))
}

/// Run one closed-loop skill to the end. Ok carries the skill's message.
fn run_skill(session: &mut Session, odometry: Odometry, skill: Skill) -> Result<String, String> {
    let start = odometry.pose(session).ok_or("No pose from the odometry source")?;
    let clock = Instant::now();
    let mut executor = Executor::new(skill, start, 0.0)?;
    loop {
        if clock.elapsed() > SKILL_LIMIT {
            return Err("took too long".into());
        }
        let pose = odometry.pose(session).unwrap_or(start);
        match executor.step(pose, clock.elapsed().as_secs_f64()) {
            Step::Drive { linear, yaw_rate } => {
                if session.link.send_velocity(linear, yaw_rate).is_err() {
                    return Err("send failed".into());
                }
            }
            Step::Done(result) => return result,
        }
        thread::sleep(TICK);
        if session.poll().is_err() || session.require_linked().is_err() {
            return Err("lost the link".into());
        }
    }
}

/// A drive that stalls this close to its target counts as arrived, with the
/// shortfall reported: odometry drifts more than this anyway.
const NEAR_ENOUGH_M: f64 = 0.15;

/// Signed distance from `a` to `b` along the heading `yaw` (forward positive).
fn along(a: Pose, b: Pose, yaw: f64) -> f64 {
    let radians = yaw.to_radians();
    (b.x - a.x) * -radians.sin() + (b.y - a.y) * radians.cos()
}

fn move_by(session: &mut Session, odometry: Odometry, degrees: f64, meters: f64, speed: f64) -> Result<Value, Failure> {
    session.require_linked()?;
    let begin = odometry.pose(session).ok_or(Failure {
        code: "no_pose",
        message: "The odometry source has no pose".into(),
        hint: "Check `status`; the rover must be linked and streaming its pose.",
        retryable: true,
        partial: Value::Null,
    })?;
    let mut done = json!({"turn": null, "drive": null});
    let failed = |session: &mut Session, done: &Value, phase: &str, message: String| {
        let _ = session.stop_and_settle();
        Failure {
            code: "move_failed",
            message: format!("{phase} failed: {message}"),
            hint: "The rover has stopped. It may be blocked, slipping, or unable to turn on the spot. `partial` shows what finished; check `status` before moving again.",
            retryable: false,
            partial: json!({"done": done, "pose": rounded(odometry.pose(session))}),
        }
    };

    if degrees.abs() >= MIN_DEGREES {
        let before = odometry.pose(session).unwrap_or(begin);
        let outcome = run_skill(session, odometry, Skill::Turn { degrees });
        let after = odometry.pose(session);
        let turned = after.map(|after| round(nav::wrap(after.yaw - before.yaw), 1));
        if let Err(message) = outcome {
            if message == "lost the link" {
                return Err(link_lost("Lost the link while turning".into()));
            }
            return Err(failed(session, &done, "turn", message));
        }
        done["turn"] = json!({"target_deg": degrees, "turned_deg": turned});
    }

    if meters.abs() >= MIN_METERS {
        let before = odometry.pose(session).unwrap_or(begin);
        let outcome = run_skill(session, odometry, Skill::Drive { distance_m: meters, speed_mps: speed });
        let after = odometry.pose(session);
        let driven = after.map(|after| round(along(before, after, before.yaw), 3));
        match outcome {
            Ok(_) => done["drive"] = json!({"target_m": meters, "driven_m": driven}),
            Err(message) if message == "lost the link" => {
                return Err(link_lost("Lost the link while driving".into()));
            }
            Err(message) => {
                // A stall close to the target is arrival, not failure.
                let short = driven.map(|driven| meters.abs() - driven * meters.signum());
                match short {
                    Some(short) if message.starts_with("no progress") && short > 0.0 && short <= NEAR_ENOUGH_M => {
                        done["drive"] = json!({
                            "target_m": meters,
                            "driven_m": driven,
                            "short_by_m": round(short, 3),
                            "warning": "Stalled within 15 cm of the target and counted as arrived."
                        });
                    }
                    _ => return Err(failed(session, &done, "drive", message)),
                }
            }
        }
    }

    session.stop_and_settle()?;
    let end = odometry.pose(session);
    Ok(json!({
        "turn": done["turn"],
        "drive": done["drive"],
        "pose_before": rounded(Some(begin)),
        "pose_after": rounded(end),
        "odometry": odometry.describe(),
    }))
}

fn execute(args: &Args, session: &mut Session) -> Result<Value, Failure> {
    match &args.request {
        Request::Help => Ok(help()),
        Request::Status => Ok(json!({})),
        Request::Stop => {
            session.stop_and_settle()?;
            Ok(json!({"stopped": true}))
        }
        Request::ResetPose => {
            session
                .link
                .reset_pose()
                .map_err(|error| link_lost(format!("Send failed: {error}")))?;
            session.stop_and_settle()?;
            Ok(json!({"reset": true}))
        }
        Request::Look(path) => {
            let started = Instant::now();
            loop {
                if let Some(jpeg) = session.link.snapshot() {
                    return std::fs::write(path, &jpeg)
                        .map(|()| json!({"path": path, "bytes": jpeg.len()}))
                        .map_err(|error| Failure {
                            code: "write_failed",
                            message: error.to_string(),
                            hint: "Pass a writable file path.",
                            retryable: false,
                            partial: Value::Null,
                        });
                }
                if started.elapsed() > Duration::from_secs(2) {
                    return Err(Failure {
                        code: "no_camera",
                        message: "No camera frame arrived".into(),
                        hint: "This board may have no camera, such as the DevKit V1.",
                        retryable: false,
                        partial: Value::Null,
                    });
                }
                session.keys("")?;
                thread::sleep(TICK);
                session.poll()?;
            }
        }
        Request::Move { degrees, meters, speed } => move_by(session, args.odometry, *degrees, *meters, *speed),
    }
}

/// Run one command and return the process exit code.
pub fn main(raw: &[String]) -> i32 {
    let args = match parse(raw) {
        Ok(args) => args,
        Err(message) => {
            println!(
                "{}",
                json!({"ok": false, "error": {"code": "invalid_arguments", "message": message,
                    "hint": "Run `rover help` for the commands and limits.", "retryable": false}})
            );
            return 2;
        }
    };
    if args.request == Request::Help {
        println!("{}", json!({"ok": true, "command": "help", "result": help()}));
        return 0;
    }
    let mut session = None;
    let outcome = open(&args).and_then(|mut opened| {
        let result = execute(&args, &mut opened);
        session = Some(opened);
        result
    });
    let rover = rover_json(session.as_ref().and_then(|s| s.telemetry.as_ref()));
    // Dropping the session sends a final stop.
    drop(session);
    match outcome {
        Ok(result) => {
            println!(
                "{}",
                json!({"ok": true, "command": args.name, "result": result, "rover": rover})
            );
            0
        }
        Err(failure) => {
            println!(
                "{}",
                json!({"ok": false, "command": args.name, "rover": rover, "error": {
                    "code": failure.code, "message": failure.message,
                    "hint": failure.hint, "retryable": failure.retryable,
                    "partial": failure.partial}})
            );
            1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(line: &str) -> Vec<String> {
        line.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn parses_move_as_angle_then_distance() {
        assert_eq!(
            parse(&words("move 45 1")).unwrap().request,
            Request::Move { degrees: 45.0, meters: 1.0, speed: nav::DEFAULT_SPEED }
        );
        assert_eq!(
            parse(&words("move -90 0 0.2")).unwrap().request,
            Request::Move { degrees: -90.0, meters: 0.0, speed: 0.2 }
        );
        assert_eq!(
            parse(&words("move 10 1 --speed 0.4")).unwrap().request,
            Request::Move { degrees: 10.0, meters: 1.0, speed: 0.4 }
        );
    }

    #[test]
    fn rejects_unbounded_or_bad_moves() {
        for line in [
            "move", "move 45", "move 0 0", "move 181 1", "move 0 4", "move NaN 1",
            "move 0 inf", "move 0 1 --speed 99", "move 0 1 0.01", "move 0 1 0.2 --speed 0.2",
            "move 0 1 0.2 9", "forward 1", "move 0 1 --odometry vo",
            "status --nope",
        ] {
            assert!(parse(&words(line)).is_err(), "{line} should be rejected");
        }
    }

    #[test]
    fn parses_options_anywhere() {
        let args = parse(&words("--rover 1.2.3.4 move -90 0.5 --wait 0")).unwrap();
        assert_eq!(args.rover.as_deref(), Some("1.2.3.4"));
        assert_eq!(args.wait, 0.0);
        assert_eq!(args.odometry, Odometry::RoverLocator);
    }

    #[test]
    fn near_enough_is_a_small_shortfall() {
        assert!(NEAR_ENOUGH_M < 0.2);
    }

    #[test]
    fn along_is_signed_by_heading() {
        let start = Pose { x: 0.0, y: 0.0, yaw: 0.0 };
        assert!((along(start, Pose { x: 0.0, y: 1.0, yaw: 0.0 }, 0.0) - 1.0).abs() < 1e-9);
        assert!((along(start, Pose { x: 0.0, y: -0.5, yaw: 0.0 }, 0.0) + 0.5).abs() < 1e-9);
        // yaw 90 faces -x.
        assert!((along(start, Pose { x: -2.0, y: 0.0, yaw: 90.0 }, 90.0) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn no_command_means_help() {
        assert_eq!(parse(&[]).unwrap().request, Request::Help);
    }
}
