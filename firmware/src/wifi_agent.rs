//! Agent link over WiFi (feature `wifi-agent`): HTTP `POST /v1/decide`.
//!
//! Layout (see SOFTWARE.md, "WiFi agent"):
//! - core 0 (PRO CPU): the existing blocking 50 ms control loop. It only
//!   touches two `Signal`s: [`WifiAgent::send`] stores the newest
//!   `CarState` (never waits), [`WifiAgent::poll`] takes the newest
//!   `Command` if one arrived.
//! - core 1 (APP CPU): esp-radio WiFi driver, embassy-net TCP/IP stack and
//!   an embassy executor with the link, network, HTTP and status tasks.
//!
//! esp-rtos runs on both cores (`esp_rtos::start` on core 0, then
//! `esp_rtos::start_second_core`): esp-rtos documents that its
//! "second core only" mode does not support the esp-radio WiFi driver. The
//! control loop therefore becomes the esp-rtos main task of core 0; it is
//! raised to the top priority so unpinned RTOS threads (the esp-radio timer
//! thread) are placed on core 1. The WiFi MAC interrupt is still bound to
//! core 0 by esp-radio (`os_adapter/esp32s3.rs`, `intr_matrix_set(0, ..)`),
//! so core 0 also runs that short ISR. The `overruns` counter in the status
//! line is the proof that the 50 ms budget still holds.
//!
//! Build-time settings, read with `option_env!` (never stored in the repo,
//! see `firmware/.env.example`): `WIFI_SSID`, `WIFI_PASSWORD`,
//! `AGENT_API_ADDR` (`ip:port`), `CAR_TOKEN` (optional). They end up in
//! plain text inside the firmware image: do not share the ELF/BIN. The
//! password and the token are never printed.
//!
//! Without `WIFI_SSID` the radio does not connect: it scans every
//! [`SCAN_PERIOD`] and prints `wifi: scan found <n> networks`, so the radio
//! can be checked on the bench without credentials. The car then never gets
//! a command and the core watchdog keeps the motor stopped.

use core::net::SocketAddrV4;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use circuit_race_core::control::MAX_CMD_AGE;
use circuit_race_core::http::{parse_response, write_decide_request, HttpError};
use circuit_race_core::protocol::{
    decode_command, encode_state, CarState, Command, RunState, MAX_STATE_JSON_LEN,
};
use embassy_executor::Spawner;
use embassy_net::tcp::TcpSocket;
use embassy_net::{Runner, Stack, StackResources};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Duration, Instant, Timer};
use esp_hal::system::Stack as CoreStack;
use esp_hal::timer::timg::TimerGroup;
use esp_println::println;
use esp_radio::wifi::scan::ScanConfig;
use esp_radio::wifi::sta::StationConfig;
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config, ConnectionError, ControllerConfig, Interface,
    PowerSaveMode, WifiController,
};
use static_cell::{ConstStaticCell, StaticCell};

use crate::agent_client::AgentClient;
use crate::pins::WifiPeripherals;

// ---------------------------------------------------------------------------
// Build-time settings (empty counts as unset).
// ---------------------------------------------------------------------------

/// `Some(v)` if `v` is set and not empty.
const fn non_empty(v: Option<&'static str>) -> Option<&'static str> {
    match v {
        Some(s) if !s.is_empty() => Some(s),
        _ => None,
    }
}

/// Network name; `None` selects the scan-only mode.
const WIFI_SSID: Option<&str> = non_empty(option_env!("WIFI_SSID"));
/// WPA2 passphrase; `None` means an open network. Never printed.
const WIFI_PASSWORD: Option<&str> = non_empty(option_env!("WIFI_PASSWORD"));
/// Decision API address, `ip:port` (no DNS on the car).
const AGENT_API_ADDR: Option<&str> = non_empty(option_env!("AGENT_API_ADDR"));
/// Sent as `Authorization: Bearer <token>` when set. Never printed.
const CAR_TOKEN: Option<&str> = non_empty(option_env!("CAR_TOKEN"));

// ---------------------------------------------------------------------------
// Sizes and timings. Every number is documented here and in SOFTWARE.md.
// ---------------------------------------------------------------------------

/// Heap for esp-radio (WiFi blob buffers, RTOS task stacks and queues):
/// 64 KiB in the RAM the 2nd-stage bootloader used (`#[ram(reclaimed)]`,
/// free after boot) plus 36 KiB in normal DRAM, 100 KiB in total. These are
/// the sizes of the esp-radio 1.0.0-beta.1 quick start (src/lib.rs).
const HEAP_RECLAIMED_BYTES: usize = 64 * 1024;
/// See [`HEAP_RECLAIMED_BYTES`].
const HEAP_DRAM_BYTES: usize = 36 * 1024;

/// Stack of the core-1 main thread, which runs the embassy executor. The
/// esp-radio docs warn that 8 KiB is often not enough on the second core;
/// task futures live in static task pools, buffers in `StaticCell`s.
const CORE1_STACK_BYTES: usize = 16 * 1024;

/// esp-rtos priority of the control loop (core-0 main task): 31 is the
/// highest esp-rtos priority, so the loop is never time-sliced with an RTOS
/// thread and unpinned threads are placed on core 1.
const CONTROL_TASK_PRIORITY: usize = 31;

/// How long core 0 waits at boot for core 1 to bring the radio up before it
/// arms the motor watchdog and starts the control loop anyway.
const RADIO_INIT_TIMEOUT_MS: u64 = 5_000;

/// Whole request/reply exchange budget: under one 50 ms control period, so
/// a reply is never older than the next snapshot. On timeout the socket is
/// aborted: a late reply must never be read as the answer to a newer state.
const REPLY_TIMEOUT: Duration = Duration::from_millis(40);
/// TCP connect budget.
const CONNECT_TIMEOUT: Duration = Duration::from_millis(1_000);
/// Idle TCP timeout (no ACK from the server for this long resets the socket).
const SOCKET_TIMEOUT: Duration = Duration::from_secs(5);
/// Reconnect backoff after an error: starts here, doubles, capped below.
/// The first retry is deliberately quick: the speed watchdog holds the last
/// speed for 300 ms, so a single hiccup (one 40 ms exchange timeout, the
/// socket reset, a fast TCP reconnect) must fit well inside that hold or
/// every glitch ends the run. Repeated failures still back off to seconds.
const BACKOFF_MIN_MS: u64 = 10;
/// See [`BACKOFF_MIN_MS`].
const BACKOFF_MAX_MS: u64 = 2_000;
/// WiFi association retry period after a failed connect.
const JOIN_RETRY: Duration = Duration::from_secs(5);
/// Pause before re-associating after a disconnect, so a flapping access
/// point cannot spin the link task (and its log lines) at full speed.
const REJOIN_DELAY: Duration = Duration::from_secs(1);
/// Link status line period (logs share UART0 with the control loop).
const STATUS_PERIOD: Duration = Duration::from_secs(5);
/// Scan period in scan-only mode.
const SCAN_PERIOD: Duration = Duration::from_secs(10);

/// TCP buffers: one request is under 600 bytes, one reply under 300.
const TCP_RX_BYTES: usize = 1024;
/// See [`TCP_RX_BYTES`].
const TCP_TX_BYTES: usize = 1024;
/// Request buffer: headers (~150 bytes + token) plus the state JSON.
const REQUEST_BYTES: usize = 384 + MAX_STATE_JSON_LEN;
/// Reply buffer: axum headers (~120 bytes) plus a command (<= 64 bytes).
const REPLY_BYTES: usize = 512;
/// Sockets in the stack: DHCP + one TCP connection + one spare.
const STACK_SOCKETS: usize = 3;

// ---------------------------------------------------------------------------
// Cross-core exchange.
// ---------------------------------------------------------------------------

/// Newest car state from the control loop (latest wins).
static STATE: Signal<CriticalSectionRawMutex, CarState> = Signal::new();
/// Newest command from the API (latest wins).
static CMD: Signal<CriticalSectionRawMutex, Command> = Signal::new();

/// Radio bring-up result on core 1: 0 pending, 1 ready, 2 failed.
static RADIO: AtomicU8 = AtomicU8::new(RADIO_PENDING);
const RADIO_PENDING: u8 = 0;
const RADIO_READY: u8 = 1;
const RADIO_FAILED: u8 = 2;

/// Valid commands received since boot.
static RX_OK: AtomicU32 = AtomicU32::new(0);
/// Failed exchanges or connects since boot.
static RX_ERR: AtomicU32 = AtomicU32::new(0);
/// Last and worst round-trip time (microseconds) since the last status line.
static RTT_LAST_US: AtomicU32 = AtomicU32::new(0);
static RTT_MAX_US: AtomicU32 = AtomicU32::new(0);
/// WiFi associated / TCP connection to the API open.
static LINK_UP: AtomicBool = AtomicBool::new(false);
static API_UP: AtomicBool = AtomicBool::new(false);

/// Non-blocking agent client backed by the core-1 network stack.
pub struct WifiAgent {
    _private: (),
}

impl AgentClient for WifiAgent {
    fn send(&mut self, state: &CarState) {
        STATE.signal(*state);
    }

    fn poll(&mut self) -> Option<Command> {
        CMD.try_take()
    }

    fn rx_counts(&self) -> (u32, u32) {
        (
            RX_OK.load(Ordering::Relaxed),
            RX_ERR.load(Ordering::Relaxed),
        )
    }
}

impl WifiAgent {
    /// Set up the heap and esp-rtos, start core 1 with the network stack and
    /// wait (at most [`RADIO_INIT_TIMEOUT_MS`]) until the radio is up. Call
    /// once, on core 0, before the motor watchdog is armed.
    pub fn start(p: WifiPeripherals) -> Self {
        esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: HEAP_RECLAIMED_BYTES);
        esp_alloc::heap_allocator!(size: HEAP_DRAM_BYTES);

        // Timer: TIMG1 timer 0. TIMG0 is the motor watchdog (main.rs).
        let timg1 = TimerGroup::new(p.timg1);
        esp_rtos::start(timg1.timer0, p.sw_int0);
        esp_rtos::CurrentThreadHandle::get().set_priority(CONTROL_TASK_PRIORITY);

        static CORE1_STACK: ConstStaticCell<CoreStack<CORE1_STACK_BYTES>> =
            ConstStaticCell::new(CoreStack::new());
        let radio = p.radio;
        esp_rtos::start_second_core(p.cpu_ctrl, p.sw_int1, CORE1_STACK.take(), move || {
            core1_main(radio)
        });

        let t0 = esp_hal::time::Instant::now();
        loop {
            let ms = t0.elapsed().as_millis();
            match RADIO.load(Ordering::Acquire) {
                RADIO_READY => {
                    println!("wifi: radio ready on core 1 after {} ms", ms);
                    break;
                }
                RADIO_FAILED => {
                    println!("wifi: radio init failed: no agent, car stays stopped");
                    break;
                }
                _ if ms >= RADIO_INIT_TIMEOUT_MS => {
                    println!("wifi: radio init timeout: no agent yet");
                    break;
                }
                _ => core::hint::spin_loop(),
            }
        }
        Self { _private: () }
    }
}

/// Main function of core 1: bring the radio up, then run the executor.
fn core1_main(radio: esp_hal::peripherals::WIFI<'static>) {
    let station = match WIFI_SSID {
        Some(ssid) => match station_config(ssid) {
            Some(cfg) => cfg,
            None => {
                println!("wifi: WIFI_SSID or WIFI_PASSWORD too long");
                RADIO.store(RADIO_FAILED, Ordering::Release);
                return;
            }
        },
        None => StationConfig::default(),
    };
    let config = ControllerConfig::default().with_initial_config(Config::Station(station));
    let mut controller = match WifiController::new(radio, config) {
        Ok(c) => c,
        Err(e) => {
            println!("wifi: controller init: {:?}", e);
            RADIO.store(RADIO_FAILED, Ordering::Release);
            return;
        }
    };
    // Lowest latency: the radio never sleeps between beacons.
    if let Err(e) = controller.set_power_saving(PowerSaveMode::None) {
        println!("wifi: power saving off failed: {:?}", e);
    }

    static EXECUTOR: StaticCell<esp_rtos::embassy::Executor> = StaticCell::new();
    let executor = EXECUTOR.init(esp_rtos::embassy::Executor::new());
    executor.run(move |spawner| {
        // Publish readiness only after the tasks are actually spawned:
        // core 0 stops waiting on RADIO_READY and starts the control
        // loop, so reporting ready before the spawns could arm the motor
        // watchdog while no link/http task exists yet (or ever will, if a
        // spawn fails).
        let spawned = spawn_tasks(spawner, controller);
        RADIO.store(
            if spawned { RADIO_READY } else { RADIO_FAILED },
            Ordering::Release,
        );
    });
}

/// Station configuration from the build-time settings; `None` if a value
/// is too long for the driver.
fn station_config(ssid: &'static str) -> Option<StationConfig> {
    let auth = match WIFI_PASSWORD {
        Some(pw) => AuthenticationMethodConfig::Wpa2Personal(pw.try_into().ok()?),
        None => AuthenticationMethodConfig::Open,
    };
    Some(
        StationConfig::default()
            .with_ssid(ssid.try_into().ok()?)
            .with_authentication(auth),
    )
}

/// Spawn the core-1 tasks for the selected mode. Returns `true` if every
/// task that should run was spawned (a missing `AGENT_API_ADDR` spawns no
/// http task by configuration, not by failure, and still counts).
fn spawn_tasks(spawner: Spawner, controller: WifiController<'static>) -> bool {
    let Some(ssid) = WIFI_SSID else {
        println!(
            "wifi: WIFI_SSID not set at build time: scan-only mode, no agent (car stays stopped)"
        );
        return spawn_or_log(spawner.spawn_token(scan_task(controller)), "scan");
    };
    let api = AGENT_API_ADDR.and_then(|a| a.parse::<SocketAddrV4>().ok());
    println!(
        "wifi: station ssid=\"{}\" api={} token={}",
        ssid,
        AGENT_API_ADDR.unwrap_or("-"),
        if CAR_TOKEN.is_some() { "set" } else { "unset" }
    );
    warn_about_settings();

    let seed = u64::from(esp_hal::rng::Rng::new().random()) << 32
        | u64::from(esp_hal::rng::Rng::new().random());
    static RESOURCES: StaticCell<StackResources<STACK_SOCKETS>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        Interface::station(),
        embassy_net::Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );

    let mut spawned = true;
    spawned &= spawn_or_log(spawner.spawn_token(link_task(controller)), "link");
    spawned &= spawn_or_log(spawner.spawn_token(net_task(runner)), "net");
    spawned &= spawn_or_log(spawner.spawn_token(status_task(stack)), "status");
    match api {
        Some(api) => spawned &= spawn_or_log(spawner.spawn_token(http_task(stack, api)), "http"),
        None => {
            println!("wifi: AGENT_API_ADDR missing or not ip:port: no agent (car stays stopped)")
        }
    }
    spawned
}

/// One-time boot warnings for build-time settings that would otherwise fail
/// silently at run time. Values themselves are never printed.
fn warn_about_settings() {
    if WIFI_PASSWORD.is_some_and(|password| password.len() < 8) {
        // WPA2 passphrases are 8..=63 characters; the driver would accept
        // the config and then never associate.
        println!("wifi: warning: WIFI_PASSWORD is shorter than 8 characters (WPA2 minimum)");
    }
    if let Some(token) = CAR_TOKEN {
        if token.len() < 16 {
            println!(
                "wifi: warning: CAR_TOKEN is shorter than 16 bytes; \
                 the Decision API refuses to start with such a token"
            );
        }
        // Probe with a worst-case body: if the request does not fit the
        // fixed buffer, every exchange would fail the same silent way.
        let host = AGENT_API_ADDR.unwrap_or_default();
        if host.is_empty() {
            return;
        }
        let mut req = [0u8; REQUEST_BYTES];
        let body = [0u8; MAX_STATE_JSON_LEN];
        match write_decide_request(&mut req, host, Some(token), &body) {
            Ok(_) => {}
            Err(HttpError::BufferFull) => println!(
                "wifi: warning: CAR_TOKEN is too long for the {}-byte request buffer; \
                 every exchange will fail",
                REQUEST_BYTES
            ),
            Err(_) => println!("wifi: warning: CAR_TOKEN is not a valid header value"),
        }
    }
}

/// Small extension so a task that cannot be spawned is reported, not a panic.
trait SpawnExt {
    fn spawn_token<S>(
        &self,
        token: Result<embassy_executor::SpawnToken<S>, embassy_executor::SpawnError>,
    ) -> Result<(), embassy_executor::SpawnError>;
}

impl SpawnExt for Spawner {
    fn spawn_token<S>(
        &self,
        token: Result<embassy_executor::SpawnToken<S>, embassy_executor::SpawnError>,
    ) -> Result<(), embassy_executor::SpawnError> {
        self.spawn(token?);
        Ok(())
    }
}

/// Spawn one task; log and return `false` on failure.
fn spawn_or_log(result: Result<(), embassy_executor::SpawnError>, name: &str) -> bool {
    match result {
        Ok(()) => true,
        Err(e) => {
            println!("wifi: cannot spawn {} task: {:?}", name, e);
            false
        }
    }
}

/// Scan-only mode: count the visible networks every [`SCAN_PERIOD`].
#[embassy_executor::task]
async fn scan_task(mut controller: WifiController<'static>) {
    loop {
        match controller.scan_async(&ScanConfig::default()).await {
            Ok(aps) => println!("wifi: scan found {} networks", aps.len()),
            Err(e) => println!("wifi: scan failed: {:?}", e),
        }
        Timer::after(SCAN_PERIOD).await;
    }
}

/// Keep the station associated: connect, wait for a disconnect, retry.
#[embassy_executor::task]
async fn link_task(mut controller: WifiController<'static>) {
    loop {
        match controller.connect_async().await {
            Ok(_) => {
                LINK_UP.store(true, Ordering::Relaxed);
                println!("wifi: associated");
                let reason = controller
                    .wait_for_disconnect_async()
                    .await
                    .map(|d| d.reason);
                LINK_UP.store(false, Ordering::Relaxed);
                println!("wifi: disconnected: {:?}", reason);
                Timer::after(REJOIN_DELAY).await;
            }
            // Print the reason only (short line, the UART is shared).
            Err(ConnectionError::Failed(info)) => {
                println!("wifi: connect failed: {:?}", info.reason);
                Timer::after(JOIN_RETRY).await;
            }
            Err(e) => {
                println!("wifi: connect failed: {:?}", e);
                Timer::after(JOIN_RETRY).await;
            }
        }
    }
}

/// embassy-net packet pump.
#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}

/// One status line every [`STATUS_PERIOD`] (connect mode only).
#[embassy_executor::task]
async fn status_task(stack: Stack<'static>) {
    loop {
        Timer::after(STATUS_PERIOD).await;
        let link = if LINK_UP.load(Ordering::Relaxed) {
            "up"
        } else {
            "down"
        };
        let api = if API_UP.load(Ordering::Relaxed) {
            "up"
        } else {
            "down"
        };
        let last = RTT_LAST_US.load(Ordering::Relaxed) / 1000;
        let max = RTT_MAX_US.swap(0, Ordering::Relaxed) / 1000;
        match stack.config_v4() {
            Some(cfg) => println!(
                "wifi: link={} ip={} api={} ok={} err={} rtt_ms={}/{}",
                link,
                cfg.address.address(),
                api,
                RX_OK.load(Ordering::Relaxed),
                RX_ERR.load(Ordering::Relaxed),
                last,
                max
            ),
            None => println!(
                "wifi: link={} ip=- api={} ok={} err={}",
                link,
                api,
                RX_OK.load(Ordering::Relaxed),
                RX_ERR.load(Ordering::Relaxed)
            ),
        }
    }
}

/// Why an exchange failed. Kept distinct so the log can tell a wrong token
/// (401) from a timeout or a malformed reply; see [`log_failure`].
#[derive(Clone, Copy, PartialEq, Eq)]
enum ExchangeError {
    /// Encoding the state JSON failed.
    EncodeState,
    /// The request does not fit [`REQUEST_BYTES`] (token too long).
    RequestTooLarge,
    /// Host or token is not a valid header value.
    InvalidHeader,
    /// Socket error or the server closed the connection.
    Io,
    /// The API answered with a non-200 status (401: token mismatch).
    HttpStatus(u16),
    /// The reply is not valid HTTP framing for this client.
    MalformedReply,
    /// The reply uses an unsupported framing (e.g. chunked).
    UnsupportedReply,
    /// The reply body is not a valid command.
    BadCommand,
    /// The command does not echo the sent state's `seq`: the reply stream
    /// is desynchronized (e.g. a late answer to an earlier state), so the
    /// connection is dropped like on any other exchange error.
    SeqMismatch,
    /// The reply does not fit [`REPLY_BYTES`].
    ReplyTooLarge,
}

/// Why the HTTP task dropped (or could not open) the connection.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Failure {
    /// TCP connect failed or timed out.
    Connect,
    /// The exchange did not finish within [`REPLY_TIMEOUT`].
    Timeout,
    /// The exchange failed; see [`ExchangeError`].
    Exchange(ExchangeError),
}

/// Print why the link failed, but only when the cause changes: a
/// misconfigured car reconnects forever, and the UART is shared with the
/// control loop, so one line per cause (reset by the next success) is the
/// most that may be printed. The token is never part of the message.
fn log_failure(last: &mut Option<Failure>, failure: Failure) {
    if *last == Some(failure) {
        return;
    }
    *last = Some(failure);
    match failure {
        Failure::Connect => println!("wifi: cannot connect to the Decision API"),
        Failure::Timeout => println!(
            "wifi: exchange timed out ({} ms)",
            REPLY_TIMEOUT.as_millis()
        ),
        Failure::Exchange(ExchangeError::EncodeState) => {
            println!("wifi: cannot encode the car state")
        }
        Failure::Exchange(ExchangeError::RequestTooLarge) => {
            println!("wifi: request does not fit the buffer (CAR_TOKEN too long?)")
        }
        Failure::Exchange(ExchangeError::InvalidHeader) => {
            println!("wifi: AGENT_API_ADDR or CAR_TOKEN is not a valid header value")
        }
        Failure::Exchange(ExchangeError::Io) => println!("wifi: socket error or connection closed"),
        Failure::Exchange(ExchangeError::HttpStatus(401)) => {
            println!("wifi: API answered 401: CAR_TOKEN does not match DECISION_API_TOKEN")
        }
        Failure::Exchange(ExchangeError::HttpStatus(status)) => {
            println!("wifi: API answered HTTP {}", status)
        }
        Failure::Exchange(ExchangeError::MalformedReply) => {
            println!("wifi: malformed HTTP reply from the API")
        }
        Failure::Exchange(ExchangeError::UnsupportedReply) => {
            println!("wifi: unsupported HTTP reply framing (chunked?)")
        }
        Failure::Exchange(ExchangeError::BadCommand) => {
            println!("wifi: reply body is not a valid command")
        }
        Failure::Exchange(ExchangeError::SeqMismatch) => {
            println!("wifi: reply does not echo the state seq")
        }
        Failure::Exchange(ExchangeError::ReplyTooLarge) => {
            println!("wifi: reply does not fit the {}-byte buffer", REPLY_BYTES)
        }
    }
}

/// Keep one keep-alive connection to the API and answer every new state.
#[embassy_executor::task]
async fn http_task(stack: Stack<'static>, api: SocketAddrV4) {
    static RX: ConstStaticCell<[u8; TCP_RX_BYTES]> = ConstStaticCell::new([0; TCP_RX_BYTES]);
    static TX: ConstStaticCell<[u8; TCP_TX_BYTES]> = ConstStaticCell::new([0; TCP_TX_BYTES]);
    static REQ: ConstStaticCell<[u8; REQUEST_BYTES]> = ConstStaticCell::new([0; REQUEST_BYTES]);
    static REPLY: ConstStaticCell<[u8; REPLY_BYTES]> = ConstStaticCell::new([0; REPLY_BYTES]);
    let (rx, tx, req, reply) = (RX.take(), TX.take(), REQ.take(), REPLY.take());
    let host = AGENT_API_ADDR.unwrap_or_default();
    let mut backoff_ms = BACKOFF_MIN_MS;
    let mut last_failure: Option<Failure> = None;
    // STOP latch. `CMD` is a latest-wins Signal: a STOP signaled during
    // one cycle could be overwritten by the next exchange's speed command
    // before the control loop's next poll takes it, and the STOP would be
    // lost. The latch therefore lives here, where commands are produced
    // (poll-side it would be too late: the overwrite already happened).
    // While latched, speed commands are suppressed, not signaled. It
    // clears when a non-RUNNING state shows the STOP took effect, or when
    // the state seq has moved `MAX_CMD_AGE` cycles past the STOP's
    // snapshot: by then the control loop has certainly polled the STOP,
    // and clearing also covers a Stopped snapshot coalesced away in the
    // STATE Signal during a reconnect, which must not block a restart.
    let mut stop_latch: Option<Command> = None;

    loop {
        stack.wait_config_up().await;
        let mut socket = TcpSocket::new(stack, &mut rx[..], &mut tx[..]);
        socket.set_timeout(Some(SOCKET_TIMEOUT));
        socket.set_nagle_enabled(false);
        let connected = matches!(
            with_timeout(CONNECT_TIMEOUT, socket.connect(api)).await,
            Ok(Ok(()))
        );
        if connected {
            API_UP.store(true, Ordering::Relaxed);
            // A state stored while the link was down may be old: answer
            // only snapshots taken from now on.
            STATE.reset();
            loop {
                let state = STATE.wait().await;
                if state.state != RunState::Running
                    || stop_latch.is_some_and(|stop| {
                        let distance = state.seq.wrapping_sub(stop.seq);
                        (MAX_CMD_AGE..=u32::MAX / 2).contains(&distance)
                    })
                {
                    stop_latch = None;
                }
                let t0 = Instant::now();
                let result = with_timeout(
                    REPLY_TIMEOUT,
                    exchange(&mut socket, &state, host, req, reply),
                )
                .await;
                match result {
                    Ok(Ok((cmd, close))) => {
                        if cmd.is_stop() {
                            stop_latch = Some(cmd);
                            CMD.signal(cmd);
                        } else if stop_latch.is_none() {
                            CMD.signal(cmd);
                        }
                        // Else: speed suppressed by the STOP latch (the
                        // exchange itself succeeded and still counts).
                        RX_OK.fetch_add(1, Ordering::Relaxed);
                        let rtt = u32::try_from(t0.elapsed().as_micros()).unwrap_or(u32::MAX);
                        RTT_LAST_US.store(rtt, Ordering::Relaxed);
                        RTT_MAX_US.fetch_max(rtt, Ordering::Relaxed);
                        backoff_ms = BACKOFF_MIN_MS;
                        last_failure = None;
                        if close {
                            break;
                        }
                    }
                    // Timeout or error: the connection state is unknown
                    // (a late reply may still come), so drop it.
                    Ok(Err(e)) => {
                        RX_ERR.fetch_add(1, Ordering::Relaxed);
                        log_failure(&mut last_failure, Failure::Exchange(e));
                        break;
                    }
                    Err(_) => {
                        RX_ERR.fetch_add(1, Ordering::Relaxed);
                        log_failure(&mut last_failure, Failure::Timeout);
                        break;
                    }
                }
            }
            API_UP.store(false, Ordering::Relaxed);
        } else {
            RX_ERR.fetch_add(1, Ordering::Relaxed);
            log_failure(&mut last_failure, Failure::Connect);
        }
        // Reset (RST) rather than a graceful close: nothing more is wanted
        // from this connection. Give the stack a moment to send the RST.
        socket.abort();
        let _ = with_timeout(Duration::from_millis(50), socket.flush()).await;
        drop(socket);
        Timer::after(Duration::from_millis(backoff_ms)).await;
        backoff_ms = (backoff_ms * 2).min(BACKOFF_MAX_MS);
    }
}

/// Send one state and read one reply. Returns the command and whether the
/// server asked to close the connection.
async fn exchange(
    socket: &mut TcpSocket<'_>,
    state: &CarState,
    host: &str,
    req: &mut [u8],
    reply: &mut [u8],
) -> Result<(Command, bool), ExchangeError> {
    let mut body = [0u8; MAX_STATE_JSON_LEN];
    let body_len = encode_state(state, &mut body).map_err(|_| ExchangeError::EncodeState)?;
    let req_len =
        write_decide_request(req, host, CAR_TOKEN, &body[..body_len]).map_err(|e| match e {
            HttpError::BufferFull => ExchangeError::RequestTooLarge,
            HttpError::InvalidHeaderValue => ExchangeError::InvalidHeader,
            HttpError::Malformed | HttpError::Unsupported => ExchangeError::MalformedReply,
        })?;

    let mut sent = 0;
    while sent < req_len {
        match socket.write(&req[sent..req_len]).await {
            Ok(0) | Err(_) => return Err(ExchangeError::Io),
            Ok(n) => sent += n,
        }
    }
    socket.flush().await.map_err(|_| ExchangeError::Io)?;

    let mut filled = 0;
    loop {
        let free = reply.get_mut(filled..).filter(|f| !f.is_empty());
        let Some(free) = free else {
            return Err(ExchangeError::ReplyTooLarge);
        };
        match socket.read(free).await {
            Ok(0) | Err(_) => return Err(ExchangeError::Io),
            Ok(n) => filled += n,
        }
        match parse_response(&reply[..filled]) {
            Ok(None) => continue,
            Ok(Some(r)) if r.status == 200 => {
                let cmd = decode_command(r.body(&reply[..filled]))
                    .map_err(|_| ExchangeError::BadCommand)?;
                if cmd.seq != state.seq {
                    return Err(ExchangeError::SeqMismatch);
                }
                return Ok((cmd, r.close));
            }
            Ok(Some(r)) => return Err(ExchangeError::HttpStatus(r.status)),
            Err(HttpError::Unsupported) => return Err(ExchangeError::UnsupportedReply),
            Err(_) => return Err(ExchangeError::MalformedReply),
        }
    }
}
