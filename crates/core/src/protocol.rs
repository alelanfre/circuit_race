//! Wire protocol between the car and the Decision API (JSON).
//!
//! The car POSTs a [`CarState`] to `/v1/decide` every control cycle and the API
//! answers with a [`Command`]. Integers only (no floats) so that the device
//! side stays cheap with `serde-json-core`; the host side may use `serde_json`
//! with the same types.
//!
//! Example `CarState`:
//! `{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}`
//!
//! Example `Command`: `{"seq":42,"speed":700,"flags":0}`

use serde::{Deserialize, Serialize};

pub use crate::line::MAX_SENSORS;
pub use crate::state::{RunState, StopReason};
use crate::watchdog::WatchdogStatus;

/// Protocol version carried in every [`CarState`]. Bump on breaking changes.
/// v2 added `car_id`, `uptime_ms`, `stop_reason`, `watchdog`, `calibrated`,
/// `last_cmd_seq` and made `battery_mv` nullable. v3 added the nullable
/// `distance_mm` and the `obstacle` stop reason.
pub const PROTOCOL_VERSION: u16 = 3;

/// Upper bound of an encoded [`CarState`] in bytes (worst case is 328 bytes:
/// all numeric fields at their maximum width, longest enum names). Size
/// device buffers with this.
pub const MAX_STATE_JSON_LEN: usize = 384;

/// Upper bound of an encoded [`Command`] in bytes (worst case 44 bytes).
pub const MAX_COMMAND_JSON_LEN: usize = 64;

/// Command flag bits.
pub mod flags {
    /// Agent requests an orderly stop: motor cut, state -> STOPPED.
    pub const STOP: u8 = 0b0000_0001;
}

/// Software watchdog state as sent to the agent (`"fresh"`, `"holding"`,
/// `"ramping"`, `"expired"`), without the cycle counters of
/// [`WatchdogStatus`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WatchdogState {
    /// A fresh command drove this cycle.
    Fresh,
    /// Commands missed, last speed held.
    Holding,
    /// Commands missed, speed ramping to zero.
    Ramping,
    /// Motor cut; a physical START is needed.
    #[default]
    Expired,
}

impl From<WatchdogStatus> for WatchdogState {
    fn from(status: WatchdogStatus) -> Self {
        match status {
            WatchdogStatus::Fresh => Self::Fresh,
            WatchdogStatus::Holding { .. } => Self::Holding,
            WatchdogStatus::Ramping { .. } => Self::Ramping,
            WatchdogStatus::Expired => Self::Expired,
        }
    }
}

/// Telemetry snapshot sent by the car every control cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CarState {
    /// Always [`PROTOCOL_VERSION`] when produced by this crate.
    pub version: u16,
    /// Identifier of the car (from the chip MAC); the agent keeps per-car
    /// state with it.
    pub car_id: u32,
    /// Monotonic sequence number of this snapshot (wraps at `u32::MAX`).
    pub seq: u32,
    /// Milliseconds since boot (wraps after ~49 days).
    pub uptime_ms: u32,
    /// Current run state.
    pub state: RunState,
    /// Why the car is stopped, `None` unless `state` is `stopped`.
    pub stop_reason: Option<StopReason>,
    /// Software watchdog state after this cycle.
    pub watchdog: WatchdogState,
    /// `true` once every IR sensor is calibrated. While `false` the car
    /// refuses START, sends `sensors` all 0 and `line_position: null`.
    pub calibrated: bool,
    /// Line position in `-1000..=1000` (0 = centered), `None` if the line is
    /// lost or the sensors are not calibrated (see `calibrated`).
    pub line_position: Option<i16>,
    /// Normalized sensor readings `0..=1000`, left to right; entries at index
    /// `>= sensor_count` are 0.
    pub sensors: [u16; MAX_SENSORS],
    /// Number of meaningful entries in `sensors`.
    pub sensor_count: u8,
    /// Speed currently applied (after the watchdog and throttle shaping, so
    /// it may lag the commanded speed while accelerating), `0..=1000`.
    pub speed: u16,
    /// `seq` of the last speed command accepted in the current RUNNING
    /// session, `None` before the first one (or while not running a session).
    pub last_cmd_seq: Option<u32>,
    /// Logic battery voltage in millivolts, `None` if not measured.
    pub battery_mv: Option<u16>,
    /// Distance to the nearest obstacle ahead in millimetres, `None` when
    /// there is no echo in range or the ultrasonic sensor is not fitted.
    pub distance_mm: Option<u16>,
}

impl Default for CarState {
    fn default() -> Self {
        Self {
            version: PROTOCOL_VERSION,
            car_id: 0,
            seq: 0,
            uptime_ms: 0,
            state: RunState::Idle,
            stop_reason: None,
            watchdog: WatchdogState::Expired,
            calibrated: false,
            line_position: None,
            sensors: [0; MAX_SENSORS],
            sensor_count: 0,
            speed: 0,
            last_cmd_seq: None,
            battery_mv: None,
            distance_mm: None,
        }
    }
}

/// Decision returned by the agent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Command {
    /// `seq` of the [`CarState`] this command answers; the agent must echo it.
    /// Replies to snapshots from before the last START are ignored. A speed
    /// whose seq is not newer than the last accepted one is treated as late;
    /// a STOP flag from the current session is honored regardless of order.
    pub seq: u32,
    /// Target speed `0..=1000` (values above are clamped).
    pub speed: u16,
    /// Bit set of [`flags`].
    pub flags: u8,
}

impl Command {
    /// `true` if the [`flags::STOP`] bit is set.
    pub const fn is_stop(&self) -> bool {
        self.flags & flags::STOP != 0
    }
}

/// Encoding / decoding failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtocolError {
    /// Output buffer too small.
    BufferFull,
    /// Malformed or mismatching JSON.
    Invalid,
}

/// Serialize a [`CarState`] as JSON into `buf`; returns the byte length.
pub fn encode_state(state: &CarState, buf: &mut [u8]) -> Result<usize, ProtocolError> {
    serde_json_core::to_slice(state, buf).map_err(|_| ProtocolError::BufferFull)
}

/// Parse a [`CarState`] from JSON.
pub fn decode_state(json: &[u8]) -> Result<CarState, ProtocolError> {
    serde_json_core::from_slice::<CarState>(json)
        .map(|(s, _)| s)
        .map_err(|_| ProtocolError::Invalid)
}

/// Serialize a [`Command`] as JSON into `buf`; returns the byte length.
pub fn encode_command(cmd: &Command, buf: &mut [u8]) -> Result<usize, ProtocolError> {
    serde_json_core::to_slice(cmd, buf).map_err(|_| ProtocolError::BufferFull)
}

/// Parse a [`Command`] from JSON.
pub fn decode_command(json: &[u8]) -> Result<Command, ProtocolError> {
    serde_json_core::from_slice::<Command>(json)
        .map(|(c, _)| c)
        .map_err(|_| ProtocolError::Invalid)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> CarState {
        CarState {
            version: PROTOCOL_VERSION,
            car_id: 7,
            seq: 42,
            uptime_ms: 12_345,
            state: RunState::Running,
            stop_reason: None,
            watchdog: WatchdogState::Fresh,
            calibrated: true,
            line_position: Some(-250),
            sensors: [0, 120, 900, 40, 0],
            sensor_count: 5,
            speed: 600,
            last_cmd_seq: Some(41),
            battery_mv: Some(3900),
            distance_mm: Some(1250),
        }
    }

    #[test]
    fn state_device_to_host() {
        let mut buf = [0u8; MAX_STATE_JSON_LEN];
        let n = encode_state(&sample(), &mut buf).unwrap();
        let host: CarState = serde_json::from_slice(&buf[..n]).unwrap();
        assert_eq!(host, sample());
        let text = core::str::from_utf8(&buf[..n]).unwrap();
        assert!(text.contains("\"state\":\"running\""), "{text}");
    }

    #[test]
    fn state_host_to_device_with_lost_line() {
        let s = CarState {
            line_position: None,
            ..sample()
        };
        let json = serde_json::to_vec(&s).unwrap();
        assert!(json.len() <= MAX_STATE_JSON_LEN);
        assert_eq!(decode_state(&json).unwrap(), s);
    }

    #[test]
    fn worst_case_state_fits_buffer() {
        let s = worst_state(i16::MIN);
        let mut buf = [0u8; MAX_STATE_JSON_LEN];
        assert!(encode_state(&s, &mut buf).is_ok());
        let c = Command {
            seq: u32::MAX,
            speed: u16::MAX,
            flags: u8::MAX,
        };
        let mut cbuf = [0u8; MAX_COMMAND_JSON_LEN];
        assert!(encode_command(&c, &mut cbuf).is_ok());
    }

    #[test]
    fn command_round_trips_both_ways() {
        let c = Command {
            seq: 7,
            speed: 300,
            flags: flags::STOP,
        };
        let json = serde_json::to_vec(&c).unwrap();
        let dev = decode_command(&json).unwrap();
        assert_eq!(dev, c);
        assert!(dev.is_stop());
        let mut buf = [0u8; MAX_COMMAND_JSON_LEN];
        let n = encode_command(&c, &mut buf).unwrap();
        assert_eq!(serde_json::from_slice::<Command>(&buf[..n]).unwrap(), c);
    }

    #[test]
    fn garbage_is_rejected() {
        assert_eq!(decode_command(b"{nope"), Err(ProtocolError::Invalid));
        let mut tiny = [0u8; 4];
        assert_eq!(
            encode_command(&Command::default(), &mut tiny),
            Err(ProtocolError::BufferFull)
        );
    }

    /// Canonical CarState JSON from the protocol documentation (byte-for-byte).
    const CANONICAL_STATE: &str = r#"{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}"#;
    /// Canonical Command JSON from the protocol documentation (byte-for-byte).
    const CANONICAL_COMMAND: &str = r#"{"seq":42,"speed":700,"flags":0}"#;

    fn encode_state_to_string(s: &CarState) -> std::string::String {
        let mut buf = [0u8; MAX_STATE_JSON_LEN];
        let n = encode_state(s, &mut buf).unwrap();
        std::string::String::from_utf8(buf[..n].to_vec()).unwrap()
    }

    fn encode_command_to_string(c: &Command) -> std::string::String {
        let mut buf = [0u8; MAX_COMMAND_JSON_LEN];
        let n = encode_command(c, &mut buf).unwrap();
        std::string::String::from_utf8(buf[..n].to_vec()).unwrap()
    }

    // (1) Exact wire format.

    #[test]
    fn canonical_state_encodes_byte_for_byte() {
        assert_eq!(encode_state_to_string(&sample()), CANONICAL_STATE);
    }

    #[test]
    fn canonical_command_encodes_byte_for_byte() {
        let c = Command {
            seq: 42,
            speed: 700,
            flags: 0,
        };
        assert_eq!(encode_command_to_string(&c), CANONICAL_COMMAND);
    }

    #[test]
    fn lost_line_encodes_as_null() {
        let s = CarState {
            line_position: None,
            ..sample()
        };
        let text = encode_state_to_string(&s);
        assert!(text.contains(r#""line_position":null"#), "{text}");
        assert!(!text.contains("line_position\":-"), "{text}");
    }

    // (2) Worst-case sizes. Measured with serde-json-core 0.6:
    //   worst-case CarState  (Some(i16::MIN)) = 328 bytes
    //   worst-case CarState  (Some(-1000))    = 327 bytes
    //   worst-case Command   (u32::MAX, u16::MAX, u8::MAX) = 44 bytes
    // All fit inside MAX_STATE_JSON_LEN (384) and MAX_COMMAND_JSON_LEN (64).

    fn worst_state(line: i16) -> CarState {
        CarState {
            version: u16::MAX,
            car_id: u32::MAX,
            seq: u32::MAX,
            uptime_ms: u32::MAX,
            state: RunState::Stopped,
            stop_reason: Some(StopReason::AgentTimeout),
            watchdog: WatchdogState::Expired,
            calibrated: false,
            line_position: Some(line),
            sensors: [u16::MAX; MAX_SENSORS],
            sensor_count: u8::MAX,
            speed: u16::MAX,
            last_cmd_seq: Some(u32::MAX),
            battery_mv: Some(u16::MAX),
            distance_mm: Some(u16::MAX),
        }
    }

    #[test]
    fn worst_case_state_length_is_measured_and_fits() {
        let min_line = encode_state_to_string(&worst_state(i16::MIN));
        assert_eq!(min_line.len(), 328, "{min_line}");
        assert!(min_line.len() <= MAX_STATE_JSON_LEN);

        let neg_1000 = encode_state_to_string(&worst_state(-1000));
        assert_eq!(neg_1000.len(), 327, "{neg_1000}");
        assert!(neg_1000.len() <= MAX_STATE_JSON_LEN);
    }

    #[test]
    fn worst_case_command_length_is_measured_and_fits() {
        let c = Command {
            seq: u32::MAX,
            speed: u16::MAX,
            flags: u8::MAX,
        };
        let text = encode_command_to_string(&c);
        assert_eq!(text.len(), 44, "{text}");
        assert!(text.len() <= MAX_COMMAND_JSON_LEN);
    }

    // (3) Buffer boundaries.

    #[test]
    fn state_encode_exact_size_buffer_succeeds_one_less_fails() {
        let n = CANONICAL_STATE.len();
        let mut exact = std::vec![0u8; n];
        assert_eq!(encode_state(&sample(), &mut exact), Ok(n));
        assert_eq!(&exact[..], CANONICAL_STATE.as_bytes());

        let mut short = std::vec![0u8; n - 1];
        assert_eq!(
            encode_state(&sample(), &mut short),
            Err(ProtocolError::BufferFull)
        );
    }

    #[test]
    fn command_encode_exact_size_buffer_succeeds_one_less_fails() {
        let c = Command {
            seq: 42,
            speed: 700,
            flags: 0,
        };
        let n = CANONICAL_COMMAND.len();
        let mut exact = std::vec![0u8; n];
        assert_eq!(encode_command(&c, &mut exact), Ok(n));

        let mut short = std::vec![0u8; n - 1];
        assert_eq!(
            encode_command(&c, &mut short),
            Err(ProtocolError::BufferFull)
        );
    }

    #[test]
    fn empty_buffer_is_buffer_full() {
        assert_eq!(
            encode_state(&sample(), &mut []),
            Err(ProtocolError::BufferFull)
        );
        assert_eq!(
            encode_command(&Command::default(), &mut []),
            Err(ProtocolError::BufferFull)
        );
    }

    // (4) Lenient decoding of commands (serde-json-core behavior, pinned).

    #[test]
    fn decode_command_tolerates_whitespace_and_key_order() {
        let pretty = b"{\n  \"flags\": 0,\n  \"speed\": 700,\n\t\"seq\" : 42\n}\n";
        assert_eq!(
            decode_command(pretty),
            Ok(Command {
                seq: 42,
                speed: 700,
                flags: 0
            })
        );
    }

    #[test]
    fn decode_command_accepts_speed_above_1000() {
        // Clamping is the controller's job; the protocol only checks the u16 range.
        let c = decode_command(br#"{"seq":1,"speed":1500,"flags":0}"#).unwrap();
        assert_eq!(c.speed, 1500);
    }

    #[test]
    fn stop_flag_is_tested_by_bit_not_value() {
        let with_other_bits = decode_command(br#"{"seq":1,"speed":0,"flags":3}"#).unwrap();
        assert!(with_other_bits.is_stop());
        let no_stop = decode_command(br#"{"seq":1,"speed":0,"flags":2}"#).unwrap();
        assert!(!no_stop.is_stop());
        let all_but_stop = Command {
            seq: 0,
            speed: 0,
            flags: 0xFE,
        };
        assert!(!all_but_stop.is_stop());
    }

    /// Observed behavior: serde-json-core IGNORES unknown fields (the same
    /// default as serde_json). The decision-api must still never send extra
    /// fields, because a future firmware could reject them.
    #[test]
    fn decode_command_ignores_unknown_extra_field() {
        let json = br#"{"seq":42,"speed":700,"flags":0,"debug":1}"#;
        assert_eq!(
            decode_command(json),
            Ok(Command {
                seq: 42,
                speed: 700,
                flags: 0
            })
        );
        // Host side agrees.
        assert!(serde_json::from_slice::<Command>(json).is_ok());
    }

    // (5) Rejections.

    #[test]
    fn decode_rejects_empty_and_truncated_input() {
        assert_eq!(decode_command(b""), Err(ProtocolError::Invalid));
        assert_eq!(decode_command(b"   "), Err(ProtocolError::Invalid));
        assert_eq!(
            decode_command(br#"{"seq":42,"speed":7"#),
            Err(ProtocolError::Invalid)
        );
        assert_eq!(decode_state(b""), Err(ProtocolError::Invalid));
        assert_eq!(
            decode_state(&CANONICAL_STATE.as_bytes()[..40]),
            Err(ProtocolError::Invalid)
        );
    }

    #[test]
    fn decode_rejects_missing_required_field() {
        // `flags` is a plain u8, not an Option, so it is required.
        assert_eq!(
            decode_command(br#"{"seq":42,"speed":700}"#),
            Err(ProtocolError::Invalid)
        );
    }

    #[test]
    fn decode_rejects_negative_seq_and_out_of_range_speed() {
        assert_eq!(
            decode_command(br#"{"seq":-1,"speed":700,"flags":0}"#),
            Err(ProtocolError::Invalid)
        );
        assert_eq!(
            decode_command(br#"{"seq":42,"speed":70000,"flags":0}"#),
            Err(ProtocolError::Invalid)
        );
    }

    #[test]
    fn decode_rejects_wrong_type() {
        assert_eq!(
            decode_command(br#"{"seq":42,"speed":"700","flags":0}"#),
            Err(ProtocolError::Invalid)
        );
    }

    #[test]
    fn decode_rejects_unknown_state_string() {
        let json = CANONICAL_STATE.replace("\"running\"", "\"flying\"");
        assert_eq!(decode_state(json.as_bytes()), Err(ProtocolError::Invalid));
    }

    #[test]
    fn decode_rejects_sensor_array_of_wrong_length() {
        let four = CANONICAL_STATE.replace("[0,120,900,40,0]", "[0,120,900,40]");
        assert_eq!(decode_state(four.as_bytes()), Err(ProtocolError::Invalid));
        let six = CANONICAL_STATE.replace("[0,120,900,40,0]", "[0,120,900,40,0,0]");
        assert_eq!(decode_state(six.as_bytes()), Err(ProtocolError::Invalid));
    }

    // (6) Extra fields on CarState are ignored, like serde_json does.
    #[test]
    fn decode_state_ignores_unknown_extra_field() {
        let json = CANONICAL_STATE.replacen('{', "{\"debug\":1,", 1);
        assert_eq!(decode_state(json.as_bytes()), Ok(sample()));
    }

    // (7) Host (serde_json) <-> device (serde-json-core) interop for several states.

    #[test]
    fn host_serialized_states_decode_on_device() {
        let cases = [
            CarState::default(),
            CarState {
                state: RunState::Running,
                ..sample()
            },
            CarState {
                state: RunState::Stopped,
                line_position: None,
                ..sample()
            },
            CarState {
                line_position: Some(1000),
                ..sample()
            },
        ];
        for s in cases {
            let json = serde_json::to_vec(&s).unwrap();
            assert_eq!(
                decode_state(&json),
                Ok(s),
                "{}",
                std::string::String::from_utf8_lossy(&json)
            );
        }
    }

    #[test]
    fn device_encoded_states_decode_on_host() {
        let cases = [
            CarState::default(),
            sample(),
            CarState {
                state: RunState::Stopped,
                line_position: None,
                ..sample()
            },
        ];
        for s in cases {
            let text = encode_state_to_string(&s);
            let host: CarState = serde_json::from_str(&text).unwrap();
            assert_eq!(host, s, "{text}");
        }
    }

    #[test]
    fn host_and_device_commands_agree() {
        for c in [
            Command::default(),
            Command {
                seq: 42,
                speed: 700,
                flags: flags::STOP,
            },
            Command {
                seq: u32::MAX,
                speed: u16::MAX,
                flags: u8::MAX,
            },
        ] {
            let host_json = serde_json::to_vec(&c).unwrap();
            assert_eq!(decode_command(&host_json), Ok(c));
            let dev_text = encode_command_to_string(&c);
            assert_eq!(serde_json::from_str::<Command>(&dev_text).unwrap(), c);
        }
    }

    // (8) Defaults.

    #[test]
    fn defaults_are_safe() {
        assert!(!Command::default().is_stop());
        assert_eq!(CarState::default().version, PROTOCOL_VERSION);
        assert_eq!(CarState::default().state, RunState::Idle);
        assert_eq!(CarState::default().speed, 0);
    }
}
