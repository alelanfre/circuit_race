//! Link to the Decision API.
//!
//! Three implementations of [`AgentClient`], one per build:
//! - default: [`LocalStubAgent`], offline, for bench M1/M2 tests without any
//!   network or credentials;
//! - feature `serial-agent`: `SerialAgent`, UART0 to the PC bridge;
//! - feature `wifi-agent`: `crate::wifi_agent::WifiAgent`, HTTP over WiFi
//!   to `POST /v1/decide` (Milestone 4).
//!
//! [`LocalStubAgent`] drives at [`STUB_SPEED`] (300/1000) while the car is
//! RUNNING and sees the line. Like the Decision API policy it answers speed 0
//! while the line is lost and adds the STOP flag after
//! [`STUB_LOST_LINE_STOP_AFTER`] consecutive RUNNING snapshots without it, so
//! the car never keeps driving off the track. Meant for bench M1/M2 tests.

use circuit_race_core::protocol::{flags, CarState, Command, RunState};

#[cfg(feature = "serial-agent")]
#[allow(unused_imports)] // the bench examples include this module but use only the stub
pub use serial::SerialAgent;

/// Non-blocking link to the agent. The control loop calls [`poll`] at the
/// start of a cycle (latest reply received so far, usually to the previous
/// snapshot) and [`send`] at the end (this cycle's snapshot). Neither call
/// may wait on the network or the serial port: a slow agent shows up as
/// missed cycles for the core watchdog, never as a stalled loop (which the
/// 200 ms hardware watchdog would turn into a chip reset).
///
/// [`poll`]: AgentClient::poll
/// [`send`]: AgentClient::send
pub trait AgentClient {
    /// Queue `state` for the agent without waiting.
    fn send(&mut self, state: &CarState);
    /// Take the newest command received since the last call, if any.
    fn poll(&mut self) -> Option<Command>;
    /// `(valid commands received, bad lines)` since boot, for the status log.
    fn rx_counts(&self) -> (u32, u32) {
        (0, 0)
    }
}

/// Fixed low speed used by the stub: 300/1000 = 30 % duty, slow enough for
/// bench tests with the wheels in the air.
#[cfg_attr(
    any(feature = "serial-agent", feature = "wifi-agent"),
    allow(dead_code)
)] // unused with the serial or WiFi agent
pub const STUB_SPEED: u16 = 300;

/// Consecutive RUNNING snapshots without the line before the stub sends STOP:
/// 3 x 50 ms = 150 ms, the same value as the Decision API's
/// `LOST_LINE_STOP_AFTER` (decision-api/src/policy.rs).
#[cfg_attr(
    any(feature = "serial-agent", feature = "wifi-agent"),
    allow(dead_code)
)] // unused with the serial or WiFi agent
pub const STUB_LOST_LINE_STOP_AFTER: u16 = 3;

/// Offline stand-in for the Decision API.
#[cfg_attr(
    any(feature = "serial-agent", feature = "wifi-agent"),
    allow(dead_code)
)] // unused with the serial or WiFi agent
#[derive(Debug, Default)]
pub struct LocalStubAgent {
    /// Consecutive RUNNING snapshots without the line.
    lost: u16,
    /// Reply to the last snapshot sent, handed out by the next `poll`.
    reply: Option<Command>,
}

impl AgentClient for LocalStubAgent {
    fn send(&mut self, state: &CarState) {
        self.reply = Some(self.decide(state));
    }

    fn poll(&mut self) -> Option<Command> {
        self.reply.take()
    }
}

#[cfg_attr(
    any(feature = "serial-agent", feature = "wifi-agent"),
    allow(dead_code)
)] // unused with the serial or WiFi agent
impl LocalStubAgent {
    fn decide(&mut self, state: &CarState) -> Command {
        let line_lost = state.state == RunState::Running && state.line_position.is_none();
        self.lost = if line_lost {
            self.lost.saturating_add(1)
        } else {
            0
        };
        let (speed, flags) = if self.lost >= STUB_LOST_LINE_STOP_AFTER {
            (0, flags::STOP)
        } else if line_lost {
            (0, 0)
        } else {
            (STUB_SPEED, 0)
        };
        Command {
            seq: state.seq,
            speed,
            flags,
        }
    }
}

/// Agent link over UART0 to the PC bridge (`tools/serial-bridge`).
///
/// Wire format, one line per message, 115200 8N1 on the CP210x port:
/// - car to PC: `S {CarState json}\n` (printed with the logs on UART0 TX);
/// - PC to car: `C {Command json}\n` (read from UART0 RX, GPIO44).
///
/// Lines without the `S ` prefix are human logs; the bridge prints them.
#[cfg(feature = "serial-agent")]
mod serial {
    use super::AgentClient;
    use circuit_race_core::control::MAX_CMD_AGE;
    use circuit_race_core::protocol::{
        decode_command, encode_state, CarState, Command, MAX_COMMAND_JSON_LEN, MAX_STATE_JSON_LEN,
    };
    use esp_hal::peripherals::{GPIO44, UART0};
    use esp_hal::uart::{Config, UartRx};
    use esp_hal::Blocking;
    use esp_println::println;

    /// Longest accepted input line: `C ` + a command + margin. Longer lines
    /// are dropped whole (they cannot be a valid command).
    const LINE_MAX: usize = MAX_COMMAND_JSON_LEN + 16;

    /// Non-blocking serial agent: `send` prints an `S` line, `poll` drains
    /// the RX FIFO and returns the newest valid `C` line.
    pub struct SerialAgent<'d> {
        rx: UartRx<'d, Blocking>,
        line: [u8; LINE_MAX],
        len: usize,
        /// The current line overflowed `LINE_MAX`: drop it up to `\n`.
        discarding: bool,
        latest: Option<Command>,
        /// `seq` of the newest state handed to [`AgentClient::send`]; a
        /// command is accepted only as a recent echo of a sent state.
        last_sent_seq: Option<u32>,
        /// Valid `C` lines decoded since boot (including ones suppressed
        /// by the STOP latch below).
        received: u32,
        /// Received lines that were not valid commands.
        bad_lines: u32,
    }

    impl<'d> SerialAgent<'d> {
        /// Take UART0 for RX on GPIO44 (115200 8N1, same as the ROM/log
        /// setting, so the TX side used by esp-println keeps working).
        pub fn new(
            uart: UART0<'d>,
            rx_pin: GPIO44<'d>,
        ) -> Result<Self, esp_hal::uart::ConfigError> {
            let rx = UartRx::new(uart, Config::default().with_baudrate(115_200))?.with_rx(rx_pin);
            Ok(Self {
                rx,
                line: [0; LINE_MAX],
                len: 0,
                discarding: false,
                latest: None,
                last_sent_seq: None,
                received: 0,
                bad_lines: 0,
            })
        }

        /// `true` if `cmd` echoes a state this agent actually sent,
        /// recently: a speed at most [`MAX_CMD_AGE`] cycles behind the
        /// newest sent state (the core's own age bound, applied here so a
        /// backed-up bridge cannot keep the watchdog fresh with stale
        /// speeds). A STOP is exempt from the age bound, like in the
        /// core, but must not answer a state from the future. Before the
        /// first `send` nothing can be verified, so nothing is accepted.
        fn echo_recent(&self, cmd: &Command) -> bool {
            let Some(last_sent) = self.last_sent_seq else {
                return false;
            };
            let age = last_sent.wrapping_sub(cmd.seq);
            if cmd.is_stop() {
                age <= u32::MAX / 2
            } else {
                age <= MAX_CMD_AGE
            }
        }

        fn end_line(&mut self) {
            let line = &self.line[..self.len];
            let line = line.strip_suffix(b"\r").unwrap_or(line);
            if let Some(json) = line.strip_prefix(b"C ") {
                match decode_command(json) {
                    Ok(cmd) if self.echo_recent(&cmd) => {
                        self.received = self.received.wrapping_add(1);
                        // STOP latch: a pending STOP is never overwritten
                        // by a speed command drained in the same poll,
                        // however new its seq. `poll` takes `latest`
                        // every cycle, so the latch holds for less than
                        // one cycle and cannot block a later restart.
                        // Otherwise the newer seq wins (a STOP always
                        // wins: the core honors it out of order).
                        let keep_pending = match self.latest {
                            Some(pending) if pending.is_stop() && !cmd.is_stop() => true,
                            Some(pending) if !cmd.is_stop() => !seq_newer(cmd.seq, pending.seq),
                            _ => false,
                        };
                        if !keep_pending {
                            self.latest = Some(cmd);
                        }
                    }
                    Ok(_) => self.bad_lines = self.bad_lines.wrapping_add(1),
                    Err(_) => self.bad_lines = self.bad_lines.wrapping_add(1),
                }
            } else if !line.is_empty() {
                self.bad_lines = self.bad_lines.wrapping_add(1);
            }
            self.len = 0;
        }

        fn push(&mut self, byte: u8) {
            if byte == b'\n' {
                if self.discarding {
                    self.discarding = false;
                    self.len = 0;
                } else {
                    self.end_line();
                }
            } else if self.discarding {
            } else if self.len < LINE_MAX {
                self.line[self.len] = byte;
                self.len += 1;
            } else {
                self.discarding = true;
                self.bad_lines = self.bad_lines.wrapping_add(1);
            }
        }
    }

    /// `true` if `seq` is newer than `than` in wrapping serial-number
    /// arithmetic (forward distance `1..=2^31 - 1`, like the core).
    fn seq_newer(seq: u32, than: u32) -> bool {
        let distance = seq.wrapping_sub(than);
        distance != 0 && distance <= u32::MAX / 2
    }

    impl AgentClient for SerialAgent<'_> {
        fn send(&mut self, state: &CarState) {
            self.last_sent_seq = Some(state.seq);
            let mut buf = [0u8; MAX_STATE_JSON_LEN];
            if let Ok(n) = encode_state(state, &mut buf) {
                // serde-json-core output is ASCII JSON.
                if let Ok(text) = core::str::from_utf8(&buf[..n]) {
                    println!("S {}", text);
                }
            }
        }

        fn poll(&mut self) -> Option<Command> {
            let mut chunk = [0u8; 64];
            loop {
                match self.rx.read_buffered(&mut chunk) {
                    Ok(0) => break,
                    Ok(n) => {
                        for &b in &chunk[..n] {
                            self.push(b);
                        }
                    }
                    // FIFO overflow or framing error: drop the partial line.
                    Err(_) => {
                        self.len = 0;
                        self.discarding = true;
                        self.bad_lines = self.bad_lines.wrapping_add(1);
                        break;
                    }
                }
            }
            self.latest.take()
        }

        fn rx_counts(&self) -> (u32, u32) {
            (self.received, self.bad_lines)
        }
    }
}
