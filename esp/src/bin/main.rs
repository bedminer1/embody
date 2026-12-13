//! Embody rover agent for an ESP32-S3 camera board or a classic ESP32
//! DevKit V1 (chosen by Cargo feature, see `BOARD_MODEL`): replaces `pi/agent.py`.
//!
//! The desktop app connects over TCP (port 8765) and sends WASD key frames
//! or closed-loop velocity commands; this firmware turns them into Sphero RVR
//! UART packets and reports telemetry, including the RVR's own locator pose,
//! back, along with JPEG frames from the board's OV2640 camera. Wi-Fi credentials come from the build environment
//! (`EMBODY_WIFI_SSID`, `EMBODY_WIFI_PASSWORD`), never from tracked files.
#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![allow(
    clippy::large_stack_frames,
    reason = "embassy task futures (socket buffers etc.) live in static task storage, not on the stack"
)]

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_net::tcp::{TcpReader, TcpSocket, TcpWriter};
use embassy_net::{Runner, Stack, StackResources};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer, with_timeout};
use embody_proto::drive;
use embody_proto::sphero::{self, Decoder, Frame, Packet};
use embody_proto::stream::{self, Sample};
use embody_proto::wire::{self, Command, Pose, Telemetry};
use esp_backtrace as _;
use esp_hal::Async;
use esp_hal::clock::CpuClock;
#[cfg(feature = "camera")]
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
#[cfg(feature = "camera")]
use esp_hal::lcd_cam::LcdCam;
#[cfg(feature = "camera")]
use esp_hal::lcd_cam::cam::{Camera, Config as CameraConfig, VsyncFilterThreshold};
use esp_hal::rng::Rng;
#[cfg(feature = "camera")]
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, Uart, UartRx, UartTx};
use esp_radio::wifi::{
    ClientConfig, ModeConfig, PowerSaveMode, WifiController, WifiDevice, WifiEvent,
};
use log::{info, warn};
use static_cell::StaticCell;

extern crate alloc;

#[cfg(feature = "camera")]
mod camera;

/// Which board this firmware was built for (a Cargo feature, because the
/// chip differs and its HAL features cannot change at runtime).
#[cfg(feature = "board-s3-cam")]
const BOARD_MODEL: &str = "ESP32-S3 CAM (OV2640)";
#[cfg(feature = "board-devkit-v1")]
const BOARD_MODEL: &str = "ESP32 DevKit V1 (no camera)";

#[cfg(not(any(feature = "board-s3-cam", feature = "board-devkit-v1")))]
compile_error!("enable exactly one board feature: board-s3-cam or board-devkit-v1");
#[cfg(all(feature = "board-s3-cam", feature = "board-devkit-v1"))]
compile_error!("board-s3-cam and board-devkit-v1 are mutually exclusive");

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

// ---- configuration -------------------------------------------------------

/// Same port the Pi agent serves, so the desktop only needs a new host.
const TCP_PORT: u16 = 8765;
/// Full-speed duty, 255 by default (the maximum; the right side of this rover
/// stalled at the Pi agent's default of 70). Build with `EMBODY_SPEED=180` for a
/// quieter test build; the left-track scaling below was tuned at 255.
const SPEED: u8 = match option_env!("EMBODY_SPEED") {
    Some(text) => parse_duty(text),
    None => 255,
};

/// Parse a duty from the build environment, failing the build if it is not 1..=255.
const fn parse_duty(text: &str) -> u8 {
    let bytes = text.as_bytes();
    assert!(!bytes.is_empty() && bytes.len() <= 3, "EMBODY_SPEED must be 1 to 255");
    let mut value: u32 = 0;
    let mut i = 0;
    while i < bytes.len() {
        assert!(bytes[i].is_ascii_digit(), "EMBODY_SPEED must be 1 to 255");
        value = value * 10 + (bytes[i] - b'0') as u32;
        i += 1;
    }
    assert!(value >= 1 && value <= 255, "EMBODY_SPEED must be 1 to 255");
    value as u8
}
/// Left-track scale so both sides travel about equally on this rover, whose
/// right side is weaker. Set from encoder counts with the tracks lifted, at
/// full duty; re-measure if the tracks change.
const LEFT_FORWARD_PERCENT: i16 = 81;
const LEFT_REVERSE_PERCENT: i16 = 85;
/// Inner-track forward duty while pivoting, percent. Pivoting on the ground
/// needs both sides at full strength; the Pi agent uses 60.
const PIVOT_FORWARD_PERCENT: u8 = 100;
/// Keys older than this count as released (matches the Pi agent).
const COMMAND_TIMEOUT: Duration = Duration::from_millis(500);
/// The RVR stops by itself if no drive command arrives for this long.
const RVR_CONTROL_TIMEOUT_MS: u16 = 750;
/// Re-send a held, unchanged motor command this often.
const MOTOR_REFRESH: Duration = Duration::from_millis(200);
/// Longest the rover task sleeps without a key change (stale-key detection).
const LOOP_POLL: Duration = Duration::from_millis(20);
/// Telemetry carries the pose the desktop's controller closes its loop on.
#[cfg(feature = "camera")]
const TELEMETRY_PERIOD: Duration = Duration::from_millis(50);
/// The DevKit's Wi-Fi link has held up best at this rate; 50 ms stalled it.
#[cfg(not(feature = "camera"))]
const TELEMETRY_PERIOD: Duration = Duration::from_millis(250);
/// RVR sensor streaming period (the SDK's minimum is 33 ms).
const STREAM_PERIOD_MS: u16 = 50;
/// A pose older than this is reported as unavailable.
const POSE_STALE: Duration = Duration::from_millis(300);
/// Velocity command limits; the RVR saturates near 2 m/s and 624 deg/s.
const MAX_LINEAR: f32 = 1.0;
const MAX_YAW_RATE: f32 = 360.0;
const REPLY_TIMEOUT: Duration = Duration::from_millis(1500);
/// No packet from the RVR for this long means it went quiet. The stream sends
/// one every 50 ms when it is running; otherwise only battery replies arrive.
const RVR_SILENCE_STREAMING: Duration = Duration::from_millis(1500);
const RVR_SILENCE_NO_STREAM: Duration = Duration::from_secs(25);
/// How often the firmware checks that it can still reach the router.
const NET_CHECK_PERIOD: Duration = Duration::from_secs(3);
const NET_CHECK_TIMEOUT: Duration = Duration::from_secs(2);
/// Consecutive failed checks before the board resets itself.
const NET_CHECK_FAILURES: u8 = 3;
/// Port probed on the router. Any answer counts, even a refusal.
const NET_CHECK_PORT: u16 = 80;
/// Reset if nothing has proven the link works this long after it came up.
const NET_UNPROVEN_LIMIT: Duration = Duration::from_secs(45);
/// Reset if Wi-Fi plus DHCP has not come up this long after boot.
const NET_BOOT_LIMIT: Duration = Duration::from_secs(60);

const WIFI_SSID: &str = match option_env!("EMBODY_WIFI_SSID") {
    Some(value) => value,
    None => "",
};
const WIFI_PASSWORD: &str = match option_env!("EMBODY_WIFI_PASSWORD") {
    Some(value) => value,
    None => "",
};

// RVR UART: UART1 on GPIO21 (TX) and GPIO14 (RX). The pins are chosen in
// `main` (`with_tx` / `with_rx`); any free GPIO works because the ESP32-S3
// routes UART signals through its GPIO matrix. Avoid the camera pins (below),
// the strapping pins (GPIO0/3/45/46), native USB (GPIO19/20), the console
// UART0 (GPIO43/44), octal PSRAM (GPIO35-37) and the RGB LED (GPIO48 on most
// boards). Cross the wires: ESP TX -> RVR RX, ESP RX <- RVR TX.
//
// Camera: the pin map shared by the common "ESP32-S3 CAM" / ESP32-S3-WROOM
// camera boards (Freenove and its clones; `CAMERA_MODEL_ESP32S3_EYE` in the
// Arduino examples): XCLK 15, SIOD 4, SIOC 5, VSYNC 6, HREF 7, PCLK 13,
// D0-D7 = 11, 9, 8, 10, 12, 18, 17, 16, no PWDN or RESET line. Check your
// board's schematic; other boards (e.g. the XIAO ESP32S3 Sense) differ.

/// RVR UART pins per board. Cross the wires: ESP TX -> RVR RX.
/// DevKit V1: GPIO18 (D18, TX -> RVR RX) / GPIO19 (D19, RX <- RVR TX); free
/// pins that are not flash, strapping or input-only.
#[cfg(feature = "board-s3-cam")]
macro_rules! rvr_tx_pin {
    ($p:ident) => {
        $p.GPIO21
    };
}
#[cfg(feature = "board-s3-cam")]
macro_rules! rvr_rx_pin {
    ($p:ident) => {
        $p.GPIO14
    };
}
#[cfg(feature = "board-devkit-v1")]
macro_rules! rvr_tx_pin {
    ($p:ident) => {
        $p.GPIO18
    };
}
#[cfg(feature = "board-devkit-v1")]
macro_rules! rvr_rx_pin {
    ($p:ident) => {
        $p.GPIO19
    };
}

// ---- counters ------------------------------------------------------------

/// Desktop commands received; a change proves the Wi-Fi link is working.
static COMMANDS_RX: AtomicU32 = AtomicU32::new(0);
/// UART read errors, so only some of them are logged.
static UART_ERRORS: AtomicU32 = AtomicU32::new(0);

// ---- state shared between tasks ------------------------------------------

/// What the desktop last asked for.
#[derive(Clone, Copy, PartialEq)]
enum Motion {
    Keys(u8),
    /// m/s forward, degrees/s counter-clockwise.
    Velocity(f32, f32),
}

/// What the rover task should send to the RVR right now.
#[derive(Clone, Copy, PartialEq)]
enum Drive {
    Tracks(i16, i16),
    Velocity(f32, f32),
}

struct Shared {
    motion: Motion,
    last_command: Option<Instant>,
    /// True only after the RVR has answered a battery query.
    rvr_connected: bool,
    battery: Option<u8>,
    /// When a valid packet last arrived from the RVR.
    last_packet: Option<Instant>,
    /// Why the RVR link is down (cleared once it connects).
    link_error: Option<&'static str>,
    /// Most recent error the RVR reported for a command.
    fault: Option<(&'static str, Instant)>,
    /// Why pose streaming is unavailable, if it is.
    pose_error: Option<&'static str>,
    /// Why the camera is not streaming, if it is not.
    camera_error: Option<&'static str>,
    /// Latest yaw (degrees) and locator sample, with arrival time.
    yaw: Option<(f32, Instant)>,
    position: Option<(Locator, Instant)>,
}

/// Locator position (m) and velocity (m/s).
#[derive(Clone, Copy)]
struct Locator {
    position: (f32, f32),
    velocity: (f32, f32),
}

impl Shared {
    const fn new() -> Self {
        Self {
            motion: Motion::Keys(0),
            last_command: None,
            rvr_connected: false,
            last_packet: None,
            battery: None,
            link_error: None,
            fault: None,
            pose_error: None,
            camera_error: None,
            yaw: None,
            position: None,
        }
    }

    /// The current command, or a stop once it has gone stale.
    fn drive(&self) -> Drive {
        match (self.motion, self.last_command) {
            (_, Some(at)) if at.elapsed() > COMMAND_TIMEOUT => Drive::Tracks(0, 0),
            (_, None) => Drive::Tracks(0, 0),
            (Motion::Keys(keys), _) => {
                let (left, right) = drive::tracks(keys, SPEED.into(), PIVOT_FORWARD_PERCENT.into());
                let left = drive::trim_left(left, LEFT_FORWARD_PERCENT, LEFT_REVERSE_PERCENT);
                Drive::Tracks(left, right)
            }
            (Motion::Velocity(linear, yaw_rate), _) => Drive::Velocity(linear, yaw_rate),
        }
    }

    fn tracks(&self) -> (i16, i16) {
        match self.drive() {
            Drive::Tracks(left, right) => (left, right),
            Drive::Velocity(..) => (0, 0),
        }
    }

    fn command_velocity(&self) -> Option<(f32, f32)> {
        match self.drive() {
            Drive::Velocity(linear, yaw_rate) => Some((linear, yaw_rate)),
            Drive::Tracks(..) => None,
        }
    }

    fn locator(&self) -> Option<Locator> {
        self.position
            .filter(|(_, at)| at.elapsed() <= POSE_STALE)
            .map(|(locator, _)| locator)
    }

    fn pose(&self) -> Option<Pose> {
        let (x, y) = self.locator()?.position;
        let (yaw, at) = self.yaw?;
        (at.elapsed() <= POSE_STALE).then_some(Pose { x, y, yaw })
    }

    fn error(&self) -> Option<&'static str> {
        self.link_error
            .or(match self.fault {
                Some((message, at)) if at.elapsed() < Duration::from_secs(3) => Some(message),
                _ => None,
            })
            .or(self.pose_error)
            .or(self.camera_error)
    }
}

static SHARED: Mutex<CriticalSectionRawMutex, RefCell<Shared>> =
    Mutex::new(RefCell::new(Shared::new()));
/// RVR response packets, from the UART reader to whoever awaits a reply.
static REPLIES: Channel<CriticalSectionRawMutex, Packet, 4> = Channel::new();
/// Raised whenever the desired motion may have changed, so the rover task
/// reacts immediately instead of waiting for its next poll.
static MOTION_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Raised when the desktop asks to zero the locator pose.
static RESET_POSE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn with_shared<R>(f: impl FnOnce(&mut Shared) -> R) -> R {
    SHARED.lock(|shared| f(&mut shared.borrow_mut()))
}

fn set_motion(motion: Motion) {
    with_shared(|s| {
        s.motion = motion;
        s.last_command = Some(Instant::now());
    });
    MOTION_CHANGED.signal(());
}

#[cfg(feature = "camera")]
fn report_camera(error: Option<&'static str>) {
    with_shared(|s| s.camera_error = error);
}

/// Drop any command (link lost or desktop gone) and wake the rover task.
fn clear_keys() {
    with_shared(|s| s.motion = Motion::Keys(0));
    MOTION_CHANGED.signal(());
}

// ---- entry point ---------------------------------------------------------

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 65536);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    if WIFI_SSID.is_empty() {
        panic!("EMBODY_WIFI_SSID was not set when this firmware was built");
    }

    // RVR link. Task order matters little, but the reader must run before the
    // rover task starts waiting for replies.
    let (rx, tx) = Uart::new(
        peripherals.UART1,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("invalid UART config")
    .with_rx(rvr_rx_pin!(peripherals))
    .with_tx(rvr_tx_pin!(peripherals))
    .into_async()
    .split();
    spawner
        .spawn(uart_reader(rx))
        .expect("failed to spawn task");
    spawner.spawn(rover(tx)).expect("failed to spawn task");

    #[cfg(feature = "camera")]
    {
        // Camera: 20 MHz XCLK, as in Espressif's driver. A missing or failed
        // camera only disables video; driving does not depend on it.
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let camera_config = CameraConfig::default()
            .with_frequency(Rate::from_mhz(20))
            .with_vsync_filter_threshold(VsyncFilterThreshold::Four);
        let camera = Camera::new(lcd_cam.cam, peripherals.DMA_CH0, camera_config)
            .expect("invalid camera config")
            .with_master_clock(peripherals.GPIO15)
            .with_pixel_clock(peripherals.GPIO13)
            .with_vsync(peripherals.GPIO6)
            .with_h_enable(peripherals.GPIO7)
            .with_data0(peripherals.GPIO11)
            .with_data1(peripherals.GPIO9)
            .with_data2(peripherals.GPIO8)
            .with_data3(peripherals.GPIO10)
            .with_data4(peripherals.GPIO12)
            .with_data5(peripherals.GPIO18)
            .with_data6(peripherals.GPIO17)
            .with_data7(peripherals.GPIO16);
        let sccb = I2c::new(
            peripherals.I2C0,
            I2cConfig::default().with_frequency(Rate::from_khz(100)),
        )
        .expect("invalid I2C config")
        .with_sda(peripherals.GPIO4)
        .with_scl(peripherals.GPIO5);
        // A ring of DMA descriptors with about 50 ms of headroom at VGA.
        let stream = esp_hal::dma_rx_stream_buffer!(40_000, 4000);
        spawner
            .spawn(camera::run(camera, sccb, stream, report_camera))
            .expect("failed to spawn task");
    }

    // Wi-Fi + network stack.
    static RADIO: StaticCell<esp_radio::Controller<'static>> = StaticCell::new();
    let radio = RADIO.init(esp_radio::init().expect("Failed to initialize Wi-Fi controller"));
    let (controller, interfaces) =
        esp_radio::wifi::new(
            radio,
            peripherals.WIFI,
            // Experiment against the Wi-Fi link stalling under steady traffic;
            // neither setting is proven to help. Send slots also gate receiving,
            // and frame aggregation may delay the callback that frees them.
            esp_radio::wifi::Config::default()
                .with_tx_queue_size(30)
                .with_ampdu_tx_enable(false),
        )
            .expect("Failed to initialize Wi-Fi controller");

    let rng = Rng::new();
    let seed = (u64::from(rng.random()) << 32) | u64::from(rng.random());
    static RESOURCES: StaticCell<StackResources<4>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        interfaces.sta,
        embassy_net::Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner
        .spawn(wifi_connection(controller))
        .expect("failed to spawn task");
    spawner
        .spawn(net_runner(runner))
        .expect("failed to spawn task");
    spawner
        .spawn(tcp_server(stack))
        .expect("failed to spawn task");
    spawner
        .spawn(network_watchdog(stack))
        .expect("failed to spawn task");

    info!("Embody agent started on {BOARD_MODEL}");
    loop {
        Timer::after(Duration::from_secs(3600)).await;
    }
}

// ---- Wi-Fi ---------------------------------------------------------------

#[embassy_executor::task]
async fn wifi_connection(mut controller: WifiController<'static>) {
    loop {
        if !matches!(controller.is_started(), Ok(true)) {
            let client = ClientConfig::default()
                .with_ssid(WIFI_SSID.into())
                .with_password(WIFI_PASSWORD.into());
            controller
                .set_config(&ModeConfig::Client(client))
                .expect("invalid Wi-Fi config");
            controller.start_async().await.expect("Wi-Fi start failed");
            // Latency matters more than power for a driving rover.
            if controller.set_power_saving(PowerSaveMode::None).is_err() {
                warn!("Could not disable Wi-Fi power saving");
            }
        }
        info!("Connecting to Wi-Fi...");
        match controller.connect_async().await {
            Ok(()) => {
                info!("Wi-Fi connected");
                controller.wait_for_event(WifiEvent::StaDisconnected).await;
                warn!("Wi-Fi disconnected");
                // Never keep driving without a link.
                clear_keys();
                Timer::after(Duration::from_secs(1)).await;
            }
            Err(error) => {
                warn!("Wi-Fi connect failed: {error:?}");
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    }
}

#[embassy_executor::task]
async fn net_runner(mut runner: Runner<'static, WifiDevice<'static>>) {
    runner.run().await
}

// ---- network self-recovery -----------------------------------------------

/// True if the router answered a TCP connection attempt in any way. A refusal
/// proves the link works just as well as an accepted connection.
async fn router_answers(stack: Stack<'static>, router: embassy_net::Ipv4Address) -> bool {
    let mut rx_buffer = [0u8; 64];
    let mut tx_buffer = [0u8; 64];
    let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
    let answered = matches!(
        with_timeout(
            NET_CHECK_TIMEOUT,
            socket.connect((router, NET_CHECK_PORT))
        )
        .await,
        Ok(Ok(())) | Ok(Err(embassy_net::tcp::ConnectError::ConnectionReset))
    );
    socket.abort();
    let _ = with_timeout(Duration::from_millis(100), socket.flush()).await;
    answered
}

/// The Wi-Fi link can go deaf while the firmware keeps running and without any
/// disconnect event, and only a reset brings it back. Reset when the path stops
/// working. A router answering or a desktop command arriving proves the link.
/// Once proven, 3 failed checks reset the board; before that, a longer limit
/// applies, so the link dying early cannot leave the board stuck for good.
#[embassy_executor::task]
async fn network_watchdog(stack: Stack<'static>) {
    if with_timeout(NET_BOOT_LIMIT, stack.wait_config_up())
        .await
        .is_err()
    {
        warn!("No network {}s after boot; resetting", NET_BOOT_LIMIT.as_secs());
        reset_board().await;
    }
    let up_at = Instant::now();
    let mut proven = false;
    let mut failures = 0;
    let mut commands = COMMANDS_RX.load(Ordering::Relaxed);
    loop {
        Timer::after(NET_CHECK_PERIOD).await;
        let Some(router) = stack.config_v4().and_then(|config| config.gateway) else {
            continue;
        };
        let answered = router_answers(stack, router).await;
        let received = COMMANDS_RX.load(Ordering::Relaxed);
        if answered || received != commands {
            if !proven {
                info!("Network link proven; auto-reset uses the short limit");
            }
            proven = true;
            failures = 0;
        } else if proven {
            failures += 1;
            warn!("Router check failed ({failures}/{NET_CHECK_FAILURES})");
            if failures >= NET_CHECK_FAILURES {
                warn!("Network path is dead; resetting");
                reset_board().await;
            }
        } else if up_at.elapsed() >= NET_UNPROVEN_LIMIT {
            warn!("Link never proven after {}s; resetting", NET_UNPROVEN_LIMIT.as_secs());
            reset_board().await;
        }
        commands = received;
    }
}

async fn reset_board() {
    // Never keep driving: stop first and give the rover task time to send it.
    // If the reset beat it, the RVR's own control timeout would still stop it.
    clear_keys();
    Timer::after(Duration::from_millis(200)).await;
    esp_hal::system::software_reset();
}

// ---- desktop connection --------------------------------------------------

#[embassy_executor::task]
async fn tcp_server(stack: Stack<'static>) {
    let mut rx_buffer = [0u8; 1024];
    // Room for a good part of a JPEG frame, so video keeps the link busy.
    #[cfg(feature = "camera")]
    let mut tx_buffer = [0u8; 16 * 1024];
    // Telemetry only: the size the DevKit build used before video existed.
    #[cfg(not(feature = "camera"))]
    let mut tx_buffer = [0u8; 1024];
    loop {
        stack.wait_config_up().await;
        if let Some(config) = stack.config_v4() {
            info!("Listening on {}:{TCP_PORT}", config.address.address());
        }
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        socket.set_timeout(Some(Duration::from_secs(10)));
        socket.set_keep_alive(Some(Duration::from_secs(2)));
        if let Err(error) = socket.accept(TCP_PORT).await {
            warn!("Accept failed: {error:?}");
            continue;
        }
        info!("Desktop connected: {:?}", socket.remote_endpoint());
        let (mut reader, mut writer) = socket.split();
        // Whichever side fails first ends the session.
        select(read_commands(&mut reader), send_updates(&mut writer)).await;
        // Stopping is the fail-safe: drop the keys even if the link died.
        clear_keys();
        socket.abort();
        info!("Desktop disconnected; motors stopping");
    }
}

async fn read_exact(reader: &mut TcpReader<'_>, mut buf: &mut [u8]) -> Result<(), ()> {
    while !buf.is_empty() {
        match reader.read(buf).await {
            Ok(0) | Err(_) => return Err(()),
            Ok(n) => buf = &mut buf[n..],
        }
    }
    Ok(())
}

async fn read_commands(reader: &mut TcpReader<'_>) {
    let mut payload = [0u8; wire::MAX_CONTROL];
    loop {
        let mut header = [0u8; wire::HEADER_LEN];
        if read_exact(reader, &mut header).await.is_err() {
            return;
        }
        let header = wire::parse_header(header);
        if header.kind != wire::CONTROL || header.len > wire::MAX_CONTROL {
            warn!("Invalid control frame; dropping connection");
            return;
        }
        if read_exact(reader, &mut payload[..header.len])
            .await
            .is_err()
        {
            return;
        }
        COMMANDS_RX.fetch_add(1, Ordering::Relaxed);
        match wire::parse_command(&payload[..header.len]) {
            Some(Command::Keys(keys)) => set_motion(Motion::Keys(keys)),
            Some(Command::Velocity { linear, yaw_rate }) => set_motion(Motion::Velocity(
                linear.clamp(-MAX_LINEAR, MAX_LINEAR),
                yaw_rate.clamp(-MAX_YAW_RATE, MAX_YAW_RATE),
            )),
            Some(Command::ResetPose) => {
                RESET_POSE.signal(());
                MOTION_CHANGED.signal(());
            }
            None => {}
        }
    }
}

async fn write_all(writer: &mut TcpWriter<'_>, mut bytes: &[u8]) -> Result<(), ()> {
    while !bytes.is_empty() {
        let written = writer
            .write_with(|buf| {
                let n = buf.len().min(bytes.len());
                buf[..n].copy_from_slice(&bytes[..n]);
                (n, n)
            })
            .await;
        match written {
            Ok(0) | Err(_) => return Err(()),
            Ok(n) => bytes = &bytes[n..],
        }
    }
    Ok(())
}

/// Telemetry every tick, plus the newest camera frame whenever there is one
/// the desktop has not had yet.
async fn send_updates(writer: &mut TcpWriter<'_>) {
    let mut ticker = Ticker::every(TELEMETRY_PERIOD);
    let mut frame = [0u8; 512];
    #[allow(unused_mut)]
    let mut sent_frame: Option<u32> = None;
    loop {
        let len = with_shared(|s| {
            wire::encode_telemetry(
                &mut frame,
                &Telemetry {
                    rvr_connected: s.rvr_connected,
                    tracks: s.tracks(),
                    speed_limit: SPEED,
                    pivot_forward_percent: PIVOT_FORWARD_PERCENT,
                    battery_percentage: s.battery,
                    pose: s.pose(),
                    velocity: s.locator().map(|locator| locator.velocity),
                    command_velocity: s.command_velocity(),
                    error: s.error(),
                },
            )
        });
        let Some(len) = len else { return };
        if write_all(writer, &frame[..len]).await.is_err() {
            return;
        }
        // Holding the lock while sending makes the camera skip frames
        // instead of overwriting the one in flight.
        #[cfg(feature = "camera")]
        if let Ok(video) = camera::LATEST.try_lock()
            && video.len > 0
            && sent_frame != Some(video.seq)
        {
            let jpeg = &video.data[..video.len];
            if write_all(writer, &wire::header(wire::VIDEO, jpeg.len()))
                .await
                .is_err()
                || write_all(writer, jpeg).await.is_err()
            {
                return;
            }
            sent_frame = Some(video.seq);
        }
        #[cfg(not(feature = "camera"))]
        let _ = &mut sent_frame;
        ticker.next().await;
    }
}

// ---- RVR UART ------------------------------------------------------------

#[embassy_executor::task]
async fn uart_reader(mut rx: UartRx<'static, Async>) {
    let mut decoder = Decoder::new();
    let mut buf = [0u8; 64];
    loop {
        match rx.read_async(&mut buf).await {
            Ok(n) => {
                for &byte in &buf[..n] {
                    if let Some(packet) = decoder.push(byte) {
                        with_shared(|s| s.last_packet = Some(Instant::now()));
                        if packet.is_response() && packet.error != 0 {
                            warn!(
                                "RVR error 0x{:02x} for did 0x{:02x} cid 0x{:02x}",
                                packet.error, packet.did, packet.cid
                            );
                            with_shared(|s| {
                                s.fault = Some(("RVR rejected a command", Instant::now()))
                            });
                        }
                        if packet.is_response()
                            && packet.error == 0
                            && packet.did == sphero::DID_POWER
                            && packet.cid == sphero::CID_BATTERY_PERCENTAGE
                            && let Some(&percentage) = packet.data().first()
                        {
                            with_shared(|s| s.battery = Some(percentage));
                        }
                        log_motor_report(&packet);
                        if !packet.is_response() {
                            if packet.did == sphero::DID_SENSOR
                                && packet.cid == sphero::CID_STREAMING_DATA
                            {
                                store_sample(stream::parse(packet.data()));
                            }
                            // Notifications never answer a request.
                            continue;
                        }
                        // Full queue means nobody is waiting; drop the packet.
                        let _ = REPLIES.try_send(packet);
                    }
                }
            }
            Err(error) => {
                // Errors can repeat as fast as they are read (motor noise on
                // the line). Pause and limit logging: printing blocks the chip,
                // so an unthrottled loop starves Wi-Fi and the other tasks.
                let errors = UART_ERRORS.fetch_add(1, Ordering::Relaxed);
                if errors % 100 == 0 {
                    warn!("UART read error: {error:?} (total {})", errors + 1);
                }
                decoder.reset();
                Timer::after(Duration::from_millis(5)).await;
            }
        }
    }
}

/// Motor health from the RVR: stall, fault and thermal reports, and encoders.
fn log_motor_report(packet: &Packet) {
    let be_f32 = |at: usize, data: &[u8]| {
        data.get(at..at + 4)
            .map(|b| f32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    };
    let data = packet.data();
    match (packet.did, packet.cid) {
        (sphero::DID_DRIVE, sphero::CID_MOTOR_STALL_NOTIFY) => {
            warn!("RVR motor stall report: motor {:?} triggered {:?}", data.first(), data.get(1));
        }
        (sphero::DID_DRIVE, sphero::CID_MOTOR_FAULT_NOTIFY) => {
            warn!("RVR motor fault report: {:?}", data.first());
        }
        (sphero::DID_SENSOR, sphero::CID_MOTOR_THERMAL_NOTIFY | sphero::CID_MOTOR_THERMAL_STATUS) => {
            info!(
                "RVR motor temps: left {:?} status {:?}, right {:?} status {:?}",
                be_f32(0, data),
                data.get(4),
                be_f32(5, data),
                data.get(9)
            );
        }
        (sphero::DID_SENSOR, sphero::CID_ENCODER_COUNTS) if packet.is_response() => {
            if let Some(b) = data.get(..8) {
                info!(
                    "RVR encoders: {} {}",
                    i32::from_be_bytes([b[0], b[1], b[2], b[3]]),
                    i32::from_be_bytes([b[4], b[5], b[6], b[7]])
                );
            }
        }
        _ => {}
    }
}

fn store_sample(sample: Option<Sample>) {
    let now = Instant::now();
    with_shared(|s| match sample {
        Some(Sample::Attitude { yaw, .. }) => s.yaw = Some((yaw, now)),
        Some(Sample::Motion { x, y, vx, vy }) => {
            let locator = Locator {
                position: (x, y),
                velocity: (vx, vy),
            };
            s.position = Some((locator, now));
        }
        None => {}
    });
}

struct Rvr {
    tx: UartTx<'static, Async>,
    seq: u8,
}

impl Rvr {
    fn next_seq(&mut self) -> u8 {
        self.seq = self.seq.wrapping_add(1);
        self.seq
    }

    async fn send(&mut self, frame: Frame) {
        let mut bytes = frame.as_bytes();
        while !bytes.is_empty() {
            match self.tx.write_async(bytes).await {
                Ok(n) => bytes = &bytes[n..],
                Err(error) => {
                    warn!("UART write error: {error:?}");
                    return;
                }
            }
        }
        let _ = self.tx.flush_async().await;
    }

    /// Send a command built from a sequence number and wait for its response.
    async fn request(&mut self, build: impl FnOnce(u8) -> Frame) -> Option<Packet> {
        let seq = self.next_seq();
        REPLIES.clear();
        self.send(build(seq)).await;
        with_timeout(REPLY_TIMEOUT, async {
            loop {
                let packet = REPLIES.receive().await;
                if packet.is_response() && packet.seq == seq {
                    return packet;
                }
            }
        })
        .await
        .ok()
    }

    /// Wake the RVR and confirm it talks back. The link only counts as up
    /// after a successful battery reply, never merely from an open port.
    async fn connect(&mut self) -> Result<u8, &'static str> {
        // The wake acknowledgement is informative only: some firmware stays
        // silent while waking, and the battery query below is the real proof.
        let _ = self.request(sphero::wake).await;
        Timer::after(Duration::from_secs(2)).await;
        let reply = self
            .request(sphero::battery_percentage)
            .await
            .ok_or("RVR did not answer battery query")?;
        if reply.error != 0 {
            return Err("RVR rejected battery query");
        }
        let percentage = *reply
            .data()
            .first()
            .ok_or("RVR sent an empty battery reply")?;
        self.request(|seq| sphero::set_control_timeout(seq, RVR_CONTROL_TIMEOUT_MS))
            .await
            .filter(|reply| reply.error == 0)
            .ok_or("RVR did not accept the control timeout")?;
        Ok(percentage)
    }

    /// Send a command that must be acknowledged without error.
    async fn confirm(&mut self, build: impl FnOnce(u8) -> Frame) -> bool {
        self.request(build)
            .await
            .is_some_and(|reply| reply.error == 0)
    }

    /// Subscribe to attitude, locator and velocity on the ST processor.
    /// Driving still works without these; only pose-based skills need them.
    async fn start_streaming(&mut self) -> Result<(), &'static str> {
        // Clearing an empty configuration may be rejected; that is harmless.
        let _ = self.request(sphero::clear_streaming).await;
        let configured = self
            .confirm(|seq| {
                sphero::configure_streaming(seq, stream::TOKEN_ATTITUDE, stream::ATTITUDE_SERVICES)
            })
            .await
            && self
                .confirm(|seq| {
                    sphero::configure_streaming(seq, stream::TOKEN_MOTION, stream::MOTION_SERVICES)
                })
                .await;
        if !configured {
            return Err("RVR rejected the pose stream configuration");
        }
        if !self
            .confirm(|seq| sphero::start_streaming(seq, STREAM_PERIOD_MS))
            .await
        {
            return Err("RVR did not start pose streaming");
        }
        Ok(())
    }

    /// Make the current position (0, 0) and the current heading yaw 0.
    async fn reset_pose(&mut self) {
        let ok = self.confirm(sphero::reset_yaw).await && self.confirm(sphero::reset_locator).await;
        if ok {
            info!("Pose reset");
            with_shared(|s| {
                s.yaw = None;
                s.position = None;
            });
        } else {
            warn!("Pose reset failed");
            with_shared(|s| s.fault = Some(("RVR rejected the pose reset", Instant::now())));
        }
    }
}

#[embassy_executor::task]
async fn rover(tx: UartTx<'static, Async>) {
    let mut rvr = Rvr { tx, seq: 0 };

    // Runs again whenever the rover goes quiet, so a rover that was off or
    // asleep comes back without restarting anything.
    loop {
        loop {
            match rvr.connect().await {
                Ok(percentage) => {
                    info!("RVR connected, battery {percentage}%");
                    with_shared(|s| {
                        s.rvr_connected = true;
                        s.battery = Some(percentage);
                        s.link_error = None;
                        s.last_packet = Some(Instant::now());
                    });
                    break;
                }
                Err(message) => {
                    warn!("RVR link check failed: {message}");
                    with_shared(|s| s.link_error = Some(message));
                    Timer::after(Duration::from_secs(5)).await;
                }
            }
        }

        // The stream normally proves the rover is alive. Without it, only the
        // battery reply every 10 s does, so allow much longer.
        let silence_limit = match rvr.start_streaming().await {
            Ok(()) => {
                info!("RVR pose streaming every {STREAM_PERIOD_MS} ms");
                with_shared(|s| s.pose_error = None);
                RVR_SILENCE_STREAMING
            }
            Err(message) => {
                warn!("{message}");
                with_shared(|s| s.pose_error = Some(message));
                RVR_SILENCE_NO_STREAM
            }
        };
        for (name, enabled) in [
            ("stall", rvr.confirm(sphero::enable_motor_stall_notify).await),
            ("fault", rvr.confirm(sphero::enable_motor_fault_notify).await),
            ("thermal", rvr.confirm(sphero::enable_motor_thermal_notify).await),
        ] {
            info!("RVR motor {name} reports enabled: {enabled}");
        }
        with_shared(|s| s.last_packet = Some(Instant::now()));

        let mut motor_report = Instant::now();
        let mut thermal_report = Instant::now();
        let mut last_moving = None;
        let mut last_sent: Option<Drive> = None;
        let mut last_write = Instant::now();
        let mut battery_poll = Instant::now();
        loop {
            let silent = with_shared(|s| s.last_packet.is_none_or(|at| at.elapsed() > silence_limit));
            if silent {
                warn!("RVR went quiet; re-linking");
                with_shared(|s| {
                    s.rvr_connected = false;
                    s.link_error = Some("RVR stopped answering; re-linking");
                    s.yaw = None;
                    s.position = None;
                });
                break;
            }
            if RESET_POSE.try_take().is_some() {
                rvr.reset_pose().await;
            }
            let command = with_shared(|s| s.drive());
            let moving = command != Drive::Tracks(0, 0);
            if moving {
                last_moving = Some(Instant::now());
            }
            // Report while moving and briefly after, to see how each side ended.
            if last_moving.is_some_and(|at: Instant| at.elapsed() < Duration::from_secs(1))
                && motor_report.elapsed() >= Duration::from_millis(500)
            {
                motor_report = Instant::now();
                let seq = rvr.next_seq();
                rvr.send(sphero::encoder_counts(seq)).await;
                if thermal_report.elapsed() >= Duration::from_secs(2) {
                    thermal_report = Instant::now();
                    let seq = rvr.next_seq();
                    rvr.send(sphero::motor_thermal_status(seq)).await;
                }
            }
            if last_sent != Some(command) || (moving && last_write.elapsed() >= MOTOR_REFRESH) {
                let seq = rvr.next_seq();
                let frame = match command {
                    Drive::Tracks(left, right) => sphero::raw_motors(seq, left, right),
                    Drive::Velocity(linear, yaw_rate) => sphero::drive_rc_si(seq, linear, yaw_rate),
                };
                rvr.send(frame).await;
                last_sent = Some(command);
                last_write = Instant::now();
            } else if battery_poll.elapsed() >= Duration::from_secs(10) {
                // Fire and forget: `uart_reader` stores the answer, so a slow or
                // missing reply never delays a drive command.
                battery_poll = Instant::now();
                let seq = rvr.next_seq();
                rvr.send(sphero::battery_percentage(seq)).await;
            }
            // Wake immediately on a key change; otherwise poll often enough to
            // notice stale keys and to refresh a held command.
            let _ = with_timeout(LOOP_POLL, MOTION_CHANGED.wait()).await;
        }
    }
}

