//! Opt-in persistent session log: one JSON Lines record per decision, so
//! policy, watchdog and latency tuning can be done on recorded data instead
//! of feel. Off by default; the binary enables it only when
//! [`SESSION_LOG_ENV`] names a path (see `main.rs`).
//!
//! Each line is a [`SessionRecord`]: when the snapshot arrived, the fields
//! of the [`CarState`] that matter for tuning, the [`Command`] answered and
//! the [`PolicyParams`] in force. The car token and the `Authorization`
//! header are never written: the record is built from the parsed state and
//! the command only, after authentication has already happened.
//!
//! Fail-open: the log is a tuning aid, never part of the safety path. A
//! write error is logged (rate-limited) and swallowed; it never changes or
//! delays the `/v1/decide` answer beyond the write itself. Every record is
//! flushed: at 20 Hz per car that is cheap, and a crash then loses at most
//! the record being written. There is deliberately no `fsync` per record
//! (latency and flash wear); an OS crash can still lose the tail.
//!
//! [`summarize`] reads a log back for the offline `session-replay` binary.

use std::collections::BTreeMap;
use std::fs::OpenOptions;
use std::io::{self, BufRead, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{mpsc, Arc};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use circuit_race_core::protocol::{
    flags, CarState, Command, RunState, StopReason, WatchdogState, MAX_SENSORS,
};
use serde::{Deserialize, Serialize};

use crate::policy::{PolicyParams, DERIVATIVE_GAIN};

/// Environment variable naming the session log path. Unset or blank disables
/// the log (the default): no file is created and behaviour is unchanged.
pub const SESSION_LOG_ENV: &str = "DECISION_API_SESSION_LOG";

/// Version of the [`SessionRecord`] JSON shape, for future format changes.
const LOG_VERSION: u32 = 1;

/// Snapshot gap above which [`summarize`] counts a gap as late: two control
/// cycles at 20 Hz, so one missed cycle is already visible.
pub const GAP_WARN_MS: u64 = 100;

/// Longest line [`summarize`] will parse, in bytes. A record the writer
/// produces is well under 1 KiB; a longer line is counted malformed and
/// skipped to its newline instead of being buffered whole, so a corrupt
/// or hostile log cannot make the replay allocate without bound.
const MAX_LINE_BYTES: usize = 64 * 1024;

/// Minimum time between two session-log write warnings (others are dropped),
/// so a full disk cannot flood the server log at 20 Hz.
const WARN_INTERVAL: Duration = Duration::from_secs(60);

/// The command answered to a snapshot, as recorded in the session log.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CommandRecord {
    /// `seq` echoed from the snapshot.
    pub seq: u32,
    /// Commanded speed, `0..=1000`.
    pub speed: u16,
    /// Command flag bits (see `circuit_race_core::protocol::flags`).
    pub flags: u8,
}

/// The policy parameters in force for one decision.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ParamsRecord {
    /// Speed at the center and throughout the center band.
    pub fast_speed: u16,
    /// Speed at the edge of the position scale; derivative floor.
    pub slow_speed: u16,
    /// Half-width of the centered band, line-position units.
    pub center_band: i16,
    /// Consecutive RUNNING snapshots without the line before STOP.
    pub lost_line_stop_after: u16,
    /// Derivative penalty gain in force. Defaulted when reading logs
    /// written before the continuous policy, so old session logs still
    /// replay.
    #[serde(default = "default_derivative_gain")]
    pub derivative_gain: u16,
}

/// Gain assumed for session logs written before `derivative_gain` existed.
fn default_derivative_gain() -> u16 {
    DERIVATIVE_GAIN
}

impl From<&PolicyParams> for ParamsRecord {
    fn from(params: &PolicyParams) -> Self {
        Self {
            fast_speed: params.fast_speed,
            slow_speed: params.slow_speed,
            center_band: params.center_band,
            lost_line_stop_after: params.lost_line_stop_after,
            derivative_gain: params.derivative_gain,
        }
    }
}

/// One line of the session log: a snapshot, the command answered to it and
/// the parameters that produced the command.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SessionRecord {
    /// Shape version of this record ([`LOG_VERSION`] when written).
    pub log_version: u32,
    /// When the API received the snapshot, milliseconds since the Unix
    /// epoch (wall clock of the API host, for gap and duration analysis).
    pub ts_unix_ms: u64,
    /// Car identifier from the snapshot.
    pub car_id: u32,
    /// Snapshot sequence number.
    pub seq: u32,
    /// Car uptime at the snapshot, milliseconds since boot.
    pub uptime_ms: u32,
    /// Run state at the snapshot.
    pub state: RunState,
    /// Why the car is stopped, `None` unless stopped.
    pub stop_reason: Option<StopReason>,
    /// Onboard watchdog state at the snapshot.
    pub watchdog: WatchdogState,
    /// Whether the IR calibration was valid.
    pub calibrated: bool,
    /// Line position `-1000..=1000`, `None` when lost or uncalibrated.
    pub line_position: Option<i16>,
    /// Normalized sensor readings, left to right.
    pub sensors: [u16; MAX_SENSORS],
    /// Number of meaningful entries in `sensors`.
    pub sensor_count: u8,
    /// Speed the car reported applying (lags the command while ramping).
    pub speed: u16,
    /// `seq` of the last command the car had accepted, if any.
    pub last_cmd_seq: Option<u32>,
    /// Logic battery in millivolts, `None` when not measured.
    pub battery_mv: Option<u16>,
    /// Line-lost streak the decision used (0 when the line was seen).
    pub lost_streak: u16,
    /// Command returned for this snapshot.
    pub command: CommandRecord,
    /// Policy parameters in force for this decision.
    pub params: ParamsRecord,
}

impl SessionRecord {
    /// Build the record for one decision taken at `ts_unix_ms`.
    pub fn new(
        ts_unix_ms: u64,
        state: &CarState,
        cmd: &Command,
        params: &PolicyParams,
        lost_streak: u16,
    ) -> Self {
        Self {
            log_version: LOG_VERSION,
            ts_unix_ms,
            car_id: state.car_id,
            seq: state.seq,
            uptime_ms: state.uptime_ms,
            state: state.state,
            stop_reason: state.stop_reason,
            watchdog: state.watchdog,
            calibrated: state.calibrated,
            line_position: state.line_position,
            sensors: state.sensors,
            sensor_count: state.sensor_count,
            speed: state.speed,
            last_cmd_seq: state.last_cmd_seq,
            battery_mv: state.battery_mv,
            lost_streak,
            command: CommandRecord {
                seq: cmd.seq,
                speed: cmd.speed,
                flags: cmd.flags,
            },
            params: ParamsRecord::from(params),
        }
    }
}

/// Milliseconds since the Unix epoch now; 0 if the clock is before it.
fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
        .unwrap_or(0)
}

/// Largest session log file the writer appends to, in bytes (256 MiB). At
/// roughly 500 bytes per record and 20 Hz, that is more than an hour of one
/// car. Past it the writer stops and warns once; the file is never rotated
/// or truncated, so recorded data is not overwritten.
pub const MAX_LOG_BYTES: u64 = 256 * 1024 * 1024;

/// Records queued between the request path and the writer thread (about 50 s
/// of one car at 20 Hz). A full queue drops the record and counts it, so a
/// slow disk never delays an answer.
const QUEUE_CAPACITY: usize = 1024;

/// What the request path hands to the writer thread.
enum Message {
    Record(Box<SessionRecord>),
    /// Acknowledged once every record queued before it has been written.
    Flush(mpsc::SyncSender<()>),
}

/// Writer-thread state: the sink, the byte budget and the warn throttle.
struct Writer {
    sink: BufWriter<Box<dyn Write + Send>>,
    /// Bytes in the file so far (the existing length when appending).
    bytes: u64,
    max_bytes: u64,
    /// The size cap was reached: nothing more is written.
    capped: bool,
    last_warn: Option<Instant>,
    dropped: Arc<AtomicU64>,
}

impl Writer {
    /// Serialize and write one record as a JSON line, flushed at once.
    fn write_line(&mut self, record: &SessionRecord) {
        let line = match serde_json::to_string(record) {
            Ok(line) => line,
            Err(err) => {
                self.fail(&err);
                return;
            }
        };
        let len = line.len() as u64 + 1;
        if self.capped || self.bytes.saturating_add(len) > self.max_bytes {
            if !self.capped {
                self.capped = true;
                tracing::warn!(
                    max_bytes = self.max_bytes,
                    "session log reached its size cap; further records are not written"
                );
            }
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let result = self
            .sink
            .write_all(line.as_bytes())
            .and_then(|()| self.sink.write_all(b"\n"))
            .and_then(|()| self.sink.flush());
        match result {
            Ok(()) => self.bytes += len,
            Err(err) => self.fail(&err),
        }
    }

    /// Count a dropped record and warn about it at most once per
    /// [`WARN_INTERVAL`].
    fn fail(&mut self, err: &dyn std::fmt::Display) {
        self.dropped.fetch_add(1, Ordering::Relaxed);
        let now = Instant::now();
        if self
            .last_warn
            .is_some_and(|t| now.duration_since(t) < WARN_INTERVAL)
        {
            return;
        }
        self.last_warn = Some(now);
        tracing::warn!(
            %err,
            "session log write failed; decisions continue without recording \
             (repeats within 60 s suppressed)"
        );
    }
}

/// Writer thread body: owns the sink and exits once every sender is gone.
fn run_writer(rx: mpsc::Receiver<Message>, mut writer: Writer) {
    for message in rx {
        match message {
            Message::Record(record) => writer.write_line(&record),
            Message::Flush(ack) => {
                // The receiver may have gone away; nothing else to do then.
                let _ = ack.send(());
            }
        }
    }
}

/// Append-only JSON Lines writer for session records. Records are queued to
/// a dedicated writer thread, so [`SessionLog::record`] never blocks on the
/// disk: a full queue drops the record instead. Shared behind an `Arc` in
/// the router state; [`SessionLog::record`] is fail-open.
pub struct SessionLog {
    path: Option<PathBuf>,
    tx: mpsc::SyncSender<Message>,
    /// Records not written: queue full, write or serialization failure, or
    /// past the size cap. Exposed through [`SessionLog::dropped_records`].
    dropped: Arc<AtomicU64>,
}

impl SessionLog {
    /// Open `path` for appending, creating it if needed. The parent
    /// directory must already exist; a missing one is an error the caller
    /// reports while continuing without a log (fail-open at startup too).
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let path = path.as_ref();
        let file = OpenOptions::new().create(true).append(true).open(path)?;
        let bytes = file.metadata()?.len();
        Self::spawn(
            Some(path.to_path_buf()),
            Box::new(file),
            bytes,
            MAX_LOG_BYTES,
        )
    }

    fn spawn(
        path: Option<PathBuf>,
        sink: Box<dyn Write + Send>,
        bytes: u64,
        max_bytes: u64,
    ) -> io::Result<Self> {
        let dropped = Arc::new(AtomicU64::new(0));
        let (tx, rx) = mpsc::sync_channel(QUEUE_CAPACITY);
        let writer = Writer {
            sink: BufWriter::new(sink),
            bytes,
            max_bytes,
            capped: false,
            last_warn: None,
            dropped: Arc::clone(&dropped),
        };
        thread::Builder::new()
            .name("session-log".into())
            .spawn(move || run_writer(rx, writer))?;
        Ok(Self { path, tx, dropped })
    }

    /// A log writing to an arbitrary sink (tests: in-memory or failing).
    #[cfg(test)]
    pub(crate) fn from_writer(writer: impl Write + Send + 'static) -> Self {
        Self::from_writer_with_limit(writer, MAX_LOG_BYTES)
    }

    /// Like [`SessionLog::from_writer`], with a small byte cap (tests).
    #[cfg(test)]
    pub(crate) fn from_writer_with_limit(writer: impl Write + Send + 'static, max: u64) -> Self {
        Self::spawn(None, Box::new(writer), 0, max).expect("spawn session log writer")
    }

    /// Path being appended to, when opened from a file.
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// Number of records not written so far (see the `dropped` field).
    pub fn dropped_records(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Block until every record queued so far is written. For tests and
    /// orderly shutdown only: never call it on the request path.
    pub fn flush(&self) {
        let (ack_tx, ack_rx) = mpsc::sync_channel(1);
        if self.tx.send(Message::Flush(ack_tx)).is_ok() {
            let _ = ack_rx.recv();
        }
    }

    /// Record one decision, timestamped now. Never blocks and never fails
    /// the caller: a full queue or a dead writer drops the record and counts
    /// it.
    pub fn record(&self, state: &CarState, cmd: &Command, params: &PolicyParams, lost_streak: u16) {
        self.send(SessionRecord::new(
            now_unix_ms(),
            state,
            cmd,
            params,
            lost_streak,
        ));
    }

    /// Queue one already-built record for the writer thread. Non-blocking;
    /// see [`SessionLog::record`].
    pub fn write_record(&self, record: &SessionRecord) {
        self.send(record.clone());
    }

    fn send(&self, record: SessionRecord) {
        if self.tx.try_send(Message::Record(Box::new(record))).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl std::fmt::Debug for SessionLog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SessionLog")
            .field("path", &self.path)
            .finish_non_exhaustive()
    }
}

/// Gap statistics between successive snapshots of one car.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct GapStats {
    /// Gaps measured.
    pub count: u64,
    /// Smallest gap, milliseconds.
    pub min_ms: Option<u64>,
    /// Largest gap, milliseconds.
    pub max_ms: u64,
    /// Sum of gaps, milliseconds (for the mean).
    pub total_ms: u64,
    /// Gaps longer than [`GAP_WARN_MS`].
    pub over_threshold: u64,
}

impl GapStats {
    /// Mean gap in milliseconds, `None` when no gap was measured.
    pub fn mean_ms(&self) -> Option<f64> {
        (self.count > 0).then(|| self.total_ms as f64 / self.count as f64)
    }

    fn add(&mut self, gap_ms: u64) {
        // Saturating: timestamps come from the file, so a crafted log can
        // present gaps near u64::MAX; the summary must not overflow.
        self.count = self.count.saturating_add(1);
        self.min_ms = Some(self.min_ms.map_or(gap_ms, |min| min.min(gap_ms)));
        self.max_ms = self.max_ms.max(gap_ms);
        self.total_ms = self.total_ms.saturating_add(gap_ms);
        if gap_ms > GAP_WARN_MS {
            self.over_threshold = self.over_threshold.saturating_add(1);
        }
    }
}

/// Per-car summary of a session log, for tuning.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CarSummary {
    /// Records for this car.
    pub records: u64,
    /// Timestamp of the first record, Unix milliseconds.
    pub first_ts_unix_ms: Option<u64>,
    /// Timestamp of the last record, Unix milliseconds.
    pub last_ts_unix_ms: Option<u64>,
    /// Snapshots in RUNNING state.
    pub running_snapshots: u64,
    /// RUNNING snapshots without the line.
    pub line_lost_snapshots: u64,
    /// Maximal runs of consecutive RUNNING snapshots without the line.
    pub line_lost_episodes: u64,
    /// Commands sent with the STOP flag.
    pub stop_commands: u64,
    /// Stop episodes by reason (a new episode when the reason appears or
    /// changes; repeated stopped snapshots count once).
    pub stop_episodes: BTreeMap<String, u64>,
    /// Commanded speed histogram: speed -> commands.
    pub commanded_speed_counts: BTreeMap<u16, u64>,
    /// Sum of commanded speeds (for the mean).
    pub commanded_speed_sum: u64,
    /// Gaps between successive snapshots of this car.
    pub gaps: GapStats,
    /// Records whose timestamp went backwards (skipped for gap statistics).
    pub out_of_order: u64,
}

impl CarSummary {
    /// First-to-last record span in milliseconds (0 for a single record).
    pub fn duration_ms(&self) -> u64 {
        match (self.first_ts_unix_ms, self.last_ts_unix_ms) {
            (Some(first), Some(last)) => last.saturating_sub(first),
            _ => 0,
        }
    }

    /// Mean commanded speed, `None` when there are no records.
    pub fn mean_commanded_speed(&self) -> Option<f64> {
        (self.records > 0).then(|| self.commanded_speed_sum as f64 / self.records as f64)
    }
}

/// Whole-file summary of a session log.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct SessionSummary {
    /// Well-formed records read.
    pub records: u64,
    /// Non-blank lines that did not parse as a [`SessionRecord`].
    pub malformed_lines: u64,
    /// 1-based line numbers of the malformed lines.
    pub malformed_line_numbers: Vec<usize>,
    /// Per-car summaries by `car_id`.
    pub cars: BTreeMap<u32, CarSummary>,
}

/// Streaming state for one car while summarizing (not part of the result).
#[derive(Default)]
struct Prev {
    last_ts_unix_ms: Option<u64>,
    in_line_lost: bool,
    stop_reason: Option<StopReason>,
}

fn stop_reason_name(reason: StopReason) -> &'static str {
    match reason {
        StopReason::Button => "button",
        StopReason::AgentStop => "agent_stop",
        StopReason::AgentTimeout => "agent_timeout",
        StopReason::Brownout => "brownout",
        StopReason::Obstacle => "obstacle",
    }
}

/// Read a JSON Lines session log and summarize it per car. Malformed
/// non-blank lines are counted and skipped, never abort the summary; only
/// an I/O error reading `reader` fails. Lines are read as bytes (a
/// non-UTF-8 line is malformed, not fatal), each capped at
/// [`MAX_LINE_BYTES`], and a record whose `log_version` is not
/// [`LOG_VERSION`] is malformed: its fields cannot be trusted to mean
/// what this reader thinks they mean.
pub fn summarize(mut reader: impl BufRead) -> io::Result<SessionSummary> {
    let mut summary = SessionSummary::default();
    let mut prev: BTreeMap<u32, Prev> = BTreeMap::new();
    let mut line: Vec<u8> = Vec::new();
    let mut too_long = false;
    let mut line_number = 0usize;
    loop {
        let chunk = reader.fill_buf()?;
        if chunk.is_empty() {
            // EOF: a final line without a trailing newline still counts.
            if too_long || !line.is_empty() {
                line_number += 1;
                summarize_line(&line, too_long, line_number, &mut summary, &mut prev);
            }
            break;
        }
        let (segment, consumed, complete) = match chunk.iter().position(|&b| b == b'\n') {
            Some(pos) => (&chunk[..pos], pos + 1, true),
            None => (chunk, chunk.len(), false),
        };
        if !too_long {
            if line.len() + segment.len() > MAX_LINE_BYTES {
                too_long = true;
                line.clear();
                line.shrink_to_fit();
            } else {
                line.extend_from_slice(segment);
            }
        }
        reader.consume(consumed);
        if complete {
            line_number += 1;
            summarize_line(&line, too_long, line_number, &mut summary, &mut prev);
            line.clear();
            too_long = false;
        }
    }
    Ok(summary)
}

/// Fold one raw log line into the summary (see [`summarize`]).
fn summarize_line(
    line: &[u8],
    too_long: bool,
    line_number: usize,
    summary: &mut SessionSummary,
    prev: &mut BTreeMap<u32, Prev>,
) {
    if !too_long && line.iter().all(|b| b.is_ascii_whitespace()) {
        return; // blank line: not a record, not malformed
    }
    let record: SessionRecord = match serde_json::from_slice::<SessionRecord>(line) {
        Ok(record) if !too_long && record.log_version == LOG_VERSION => record,
        _ => {
            summary.malformed_lines = summary.malformed_lines.saturating_add(1);
            summary.malformed_line_numbers.push(line_number);
            return;
        }
    };
    summary.records = summary.records.saturating_add(1);
    let car = summary.cars.entry(record.car_id).or_default();
    let prev = prev.entry(record.car_id).or_default();
    car.records = car.records.saturating_add(1);
    if car.first_ts_unix_ms.is_none() {
        car.first_ts_unix_ms = Some(record.ts_unix_ms);
    }
    car.last_ts_unix_ms = Some(record.ts_unix_ms);
    if let Some(last) = prev.last_ts_unix_ms {
        if record.ts_unix_ms >= last {
            car.gaps.add(record.ts_unix_ms - last);
        } else {
            car.out_of_order = car.out_of_order.saturating_add(1);
        }
    }
    prev.last_ts_unix_ms = Some(record.ts_unix_ms);

    let line_lost = record.state == RunState::Running && record.line_position.is_none();
    if record.state == RunState::Running {
        car.running_snapshots = car.running_snapshots.saturating_add(1);
        if line_lost {
            car.line_lost_snapshots = car.line_lost_snapshots.saturating_add(1);
            if !prev.in_line_lost {
                car.line_lost_episodes = car.line_lost_episodes.saturating_add(1);
            }
        }
    }
    prev.in_line_lost = line_lost;

    if record.command.flags & flags::STOP != 0 {
        car.stop_commands = car.stop_commands.saturating_add(1);
    }
    if let Some(reason) = record.stop_reason {
        if prev.stop_reason != Some(reason) {
            let episodes = car
                .stop_episodes
                .entry(stop_reason_name(reason).to_owned())
                .or_insert(0);
            *episodes = episodes.saturating_add(1);
        }
    }
    prev.stop_reason = record.stop_reason;

    let count = car
        .commanded_speed_counts
        .entry(record.command.speed)
        .or_insert(0);
    *count = count.saturating_add(1);
    car.commanded_speed_sum = car
        .commanded_speed_sum
        .saturating_add(u64::from(record.command.speed));
}

/// Render a [`SessionSummary`] as plain text for the `session-replay`
/// binary: one block per car with the numbers tuning needs.
pub fn format_summary(summary: &SessionSummary) -> String {
    use std::fmt::Write as _;

    let mut out = String::new();
    let _ = writeln!(
        out,
        "records: {} ({} car(s)), malformed lines: {}",
        summary.records,
        summary.cars.len(),
        summary.malformed_lines
    );
    if !summary.malformed_line_numbers.is_empty() {
        let shown: Vec<String> = summary
            .malformed_line_numbers
            .iter()
            .take(20)
            .map(usize::to_string)
            .collect();
        let more = summary.malformed_line_numbers.len().saturating_sub(20);
        let _ = write!(out, "  malformed at line(s): {}", shown.join(", "));
        if more > 0 {
            let _ = write!(out, " (+{more} more)");
        }
        let _ = writeln!(out);
    }
    for (car_id, car) in &summary.cars {
        let _ = writeln!(out, "car {car_id}:");
        let _ = writeln!(
            out,
            "  records {} over {:.1} s (running {}, line lost {} in {} episode(s))",
            car.records,
            car.duration_ms() as f64 / 1000.0,
            car.running_snapshots,
            car.line_lost_snapshots,
            car.line_lost_episodes
        );
        let speeds: Vec<String> = car
            .commanded_speed_counts
            .iter()
            .map(|(speed, count)| format!("{speed}x{count}"))
            .collect();
        let _ = writeln!(
            out,
            "  commanded speed: mean {:.0}, distribution {}",
            car.mean_commanded_speed().unwrap_or(0.0),
            if speeds.is_empty() {
                "-".to_owned()
            } else {
                speeds.join(" ")
            }
        );
        let stops: Vec<String> = car
            .stop_episodes
            .iter()
            .map(|(reason, count)| format!("{reason}x{count}"))
            .collect();
        let _ = writeln!(
            out,
            "  STOP commands {}, stop episodes: {}",
            car.stop_commands,
            if stops.is_empty() {
                "none".to_owned()
            } else {
                stops.join(" ")
            }
        );
        match car.gaps.mean_ms() {
            Some(mean) => {
                let _ = writeln!(
                    out,
                    "  snapshot gaps ms: min {} mean {:.1} max {}, {} over {} ms",
                    car.gaps.min_ms.unwrap_or(0),
                    mean,
                    car.gaps.max_ms,
                    car.gaps.over_threshold,
                    GAP_WARN_MS
                );
            }
            None => {
                let _ = writeln!(out, "  snapshot gaps ms: none (single record)");
            }
        }
        if car.out_of_order > 0 {
            let _ = writeln!(
                out,
                "  out-of-order timestamps: {} (skipped for gaps)",
                car.out_of_order
            );
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    use std::sync::{Arc, Mutex};

    fn state() -> CarState {
        CarState {
            car_id: 7,
            seq: 42,
            calibrated: true,
            line_position: Some(-250),
            state: RunState::Running,
            ..CarState::default()
        }
    }

    fn cmd() -> Command {
        Command {
            seq: 42,
            speed: 800,
            flags: 0,
        }
    }

    /// A writer that always fails, like a full disk.
    struct FailingWriter;

    impl Write for FailingWriter {
        fn write(&mut self, _buf: &[u8]) -> io::Result<usize> {
            Err(io::Error::new(io::ErrorKind::StorageFull, "disk full"))
        }

        fn flush(&mut self) -> io::Result<()> {
            Err(io::Error::new(io::ErrorKind::StorageFull, "disk full"))
        }
    }

    #[test]
    fn record_carries_state_command_and_params() {
        let record = SessionRecord::new(
            1_700_000_000_000,
            &state(),
            &cmd(),
            &PolicyParams::default(),
            0,
        );
        assert_eq!(record.log_version, LOG_VERSION);
        assert_eq!(record.car_id, 7);
        assert_eq!(record.command.speed, 800);
        assert_eq!(record.params.fast_speed, 800);
        let line = serde_json::to_string(&record).unwrap();
        let back: SessionRecord = serde_json::from_str(&line).unwrap();
        assert_eq!(back, record);
    }

    #[test]
    fn failing_writer_never_panics() {
        let log = SessionLog::from_writer(FailingWriter);
        // Fail-open: repeated failures are swallowed (and rate-limited).
        for _ in 0..3 {
            log.record(&state(), &cmd(), &PolicyParams::default(), 0);
        }
    }

    #[test]
    fn writes_one_json_line_per_record() {
        let sink = Arc::new(Mutex::new(Vec::new()));
        #[derive(Clone)]
        struct SharedSink(Arc<Mutex<Vec<u8>>>);
        impl Write for SharedSink {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.0.lock().unwrap().extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let log = SessionLog::from_writer(SharedSink(Arc::clone(&sink)));
        log.record(&state(), &cmd(), &PolicyParams::default(), 0);
        log.record(&state(), &cmd(), &PolicyParams::default(), 1);
        log.flush();
        let bytes = sink.lock().unwrap().clone();
        let text = String::from_utf8(bytes).unwrap();
        assert_eq!(text.lines().count(), 2);
        for line in text.lines() {
            let record: SessionRecord = serde_json::from_str(line).unwrap();
            assert_eq!(record.car_id, 7);
        }
    }

    /// In-memory sink whose contents the test can read back.
    #[derive(Clone, Default)]
    struct MemSink(Arc<Mutex<Vec<u8>>>);

    impl MemSink {
        fn text(&self) -> String {
            String::from_utf8(self.0.lock().unwrap().clone()).unwrap()
        }
    }

    impl Write for MemSink {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn failed_writes_are_counted() {
        let log = SessionLog::from_writer(FailingWriter);
        for _ in 0..3 {
            log.record(&state(), &cmd(), &PolicyParams::default(), 0);
        }
        log.flush();
        assert_eq!(log.dropped_records(), 3);
    }

    #[test]
    fn size_cap_stops_writing_and_counts_the_rest() {
        let record = SessionRecord::new(
            1_700_000_000_000,
            &state(),
            &cmd(),
            &PolicyParams::default(),
            0,
        );
        // Room for exactly two lines (each with its newline).
        let line_len = serde_json::to_string(&record).unwrap().len() as u64 + 1;
        let sink = MemSink::default();
        let log = SessionLog::from_writer_with_limit(sink.clone(), 2 * line_len);
        for _ in 0..5 {
            log.write_record(&record);
        }
        log.flush();
        assert_eq!(sink.text().lines().count(), 2);
        assert_eq!(log.dropped_records(), 3);
    }

    #[test]
    fn record_never_blocks_when_the_queue_is_full() {
        /// Sink whose writes wait until the test releases the gate.
        struct GatedSink(Arc<Mutex<()>>);

        impl Write for GatedSink {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                let _open = self.0.lock().unwrap();
                Ok(buf.len())
            }

            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let gate = Arc::new(Mutex::new(()));
        let held = gate.lock().unwrap();
        let log = SessionLog::from_writer(GatedSink(Arc::clone(&gate)));
        // The stalled writer holds at most one record; the queue holds
        // QUEUE_CAPACITY more. Everything beyond that must be dropped.
        let total = QUEUE_CAPACITY + 100;
        let started = Instant::now();
        for _ in 0..total {
            log.record(&state(), &cmd(), &PolicyParams::default(), 0);
        }
        assert!(
            started.elapsed() < Duration::from_secs(5),
            "record blocked on a full queue"
        );
        assert!(log.dropped_records() >= 99, "{}", log.dropped_records());
        drop(held);
    }

    #[test]
    fn summarize_counts_episodes_gaps_and_malformed() {
        let mk = |ts: u64, line: Option<i16>, speed: u16, stop: bool| {
            let mut s = state();
            s.line_position = line;
            let c = Command {
                seq: s.seq,
                speed,
                flags: if stop { flags::STOP } else { 0 },
            };
            serde_json::to_string(&SessionRecord::new(ts, &s, &c, &PolicyParams::default(), 0))
                .unwrap()
        };
        let text = [
            mk(1_000, Some(0), 800, false),
            mk(1_050, None, 0, false),
            mk(1_100, None, 0, true),
            "not json".to_owned(),
            mk(1_400, Some(10), 800, false),
        ]
        .join("\n");
        let summary = summarize(Cursor::new(text)).unwrap();
        assert_eq!(summary.records, 4);
        assert_eq!(summary.malformed_lines, 1);
        assert_eq!(summary.malformed_line_numbers, vec![4]);
        let car = &summary.cars[&7];
        assert_eq!(car.duration_ms(), 400);
        assert_eq!(car.line_lost_snapshots, 2);
        assert_eq!(car.line_lost_episodes, 1);
        assert_eq!(car.stop_commands, 1);
        assert_eq!(car.gaps.count, 3);
        assert_eq!(car.gaps.min_ms, Some(50));
        assert_eq!(car.gaps.max_ms, 300);
        assert_eq!(car.gaps.over_threshold, 1);
        let rendered = format_summary(&summary);
        assert!(rendered.contains("car 7:"), "{rendered}");
        assert!(rendered.contains("800x2"), "{rendered}");
    }

    fn record_line(ts: u64) -> String {
        serde_json::to_string(&SessionRecord::new(
            ts,
            &state(),
            &cmd(),
            &PolicyParams::default(),
            0,
        ))
        .unwrap()
    }

    #[test]
    fn summarize_skips_non_utf8_and_unknown_version_lines() {
        // Regression: one non-UTF-8 line used to abort the whole summary
        // (BufRead::lines errors), and log_version was never checked.
        let mut bytes = record_line(1_000).into_bytes();
        bytes.push(b'\n');
        bytes.extend_from_slice(b"\xff\xfe not utf-8\n");
        let unknown = record_line(1_050).replace(
            &format!("\"log_version\":{LOG_VERSION}"),
            "\"log_version\":999",
        );
        assert!(unknown.contains("999"), "{unknown}");
        bytes.extend_from_slice(unknown.as_bytes());
        bytes.push(b'\n');
        bytes.extend_from_slice(record_line(1_100).as_bytes());
        bytes.push(b'\n');
        let summary = summarize(Cursor::new(bytes)).unwrap();
        assert_eq!(summary.records, 2);
        assert_eq!(summary.malformed_lines, 2);
        assert_eq!(summary.malformed_line_numbers, vec![2, 3]);
        assert_eq!(summary.cars[&7].records, 2);
    }

    #[test]
    fn summarize_caps_overlong_lines_and_continues() {
        let mut bytes = record_line(1_000).into_bytes();
        bytes.push(b'\n');
        bytes.extend_from_slice(&vec![b'x'; MAX_LINE_BYTES + 1]);
        bytes.push(b'\n');
        bytes.extend_from_slice(record_line(1_050).as_bytes());
        // No trailing newline on the last record: still counted.
        let summary = summarize(Cursor::new(bytes)).unwrap();
        assert_eq!(summary.records, 2);
        assert_eq!(summary.malformed_lines, 1);
        assert_eq!(summary.malformed_line_numbers, vec![2]);
    }

    #[test]
    fn gap_total_saturates_instead_of_overflowing() {
        let mut gaps = GapStats::default();
        gaps.add(u64::MAX);
        gaps.add(u64::MAX);
        assert_eq!(gaps.total_ms, u64::MAX);
        assert_eq!(gaps.count, 2);
        // Same through summarize: crafted timestamps near u64::MAX.
        let text = [record_line(0), record_line(u64::MAX), record_line(u64::MAX)].join("\n");
        let summary = summarize(Cursor::new(text)).unwrap();
        assert_eq!(summary.cars[&7].gaps.total_ms, u64::MAX);
    }
}
