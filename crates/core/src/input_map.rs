//! Physical input mapping: pin-to-ground button -> debounced application events.
//!
//! The START/STOP button is a single momentary switch between a GPIO (internal
//! pull-up enabled) and ground, so the pin reads LOW while pressed.
//!
//! While the car is not running, a press is judged on release:
//! - short press (debounced press, then debounced release before
//!   [`LONG_PRESS_MS`]): [`InputEvent::Start`] on the release;
//! - long press (held [`LONG_PRESS_MS`]): [`InputEvent::CalibrationReset`]
//!   once, while still held (or on the release, if no held sample observed
//!   the full hold); the release then emits nothing else.
//!
//! While the car is running a press is always [`InputEvent::Stop`], at once.
//!
//! STOP fast path: while the car is RUNNING and the debounced level is
//! "released", the first LOW sample emits [`InputEvent::Stop`] at once, with
//! no debounce wait. The firmware samples the button once per 50 ms control
//! cycle, so a debounced STOP would need two LOW samples (a ~100 ms hold) and
//! could miss short taps. Skipping the debounce for STOP is fail-safe: the
//! worst a noise glitch can do is stop the car. START stays fully debounced.
//!
//! The debouncer boots in the "pressed" state, so a button held (or a pin
//! shorted to ground) at power-on never starts the car: a release must be seen
//! before the first press counts.

/// Minimum time the raw level must stay unchanged before it is accepted (ms).
/// 30 ms covers typical tactile-switch bounce (5-20 ms) with margin and is
/// still below one 50 ms control period.
pub const DEBOUNCE_MS: u64 = 30;

/// Application events produced by physical inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InputEvent {
    /// Arm the car (IDLE/STOPPED -> RUNNING).
    Start,
    /// Immediate motor cut (RUNNING -> STOPPED).
    Stop,
    /// Forget the IR calibration and go back to IDLE to learn it again
    /// (long press while not running).
    CalibrationReset,
}

/// Hold time that turns a press (while not running) into a calibration reset
/// instead of a START: 2 s is far longer than a normal tap (~0.1-0.5 s) and
/// short enough to be practical on the bench.
pub const LONG_PRESS_MS: u64 = 2_000;

/// Time-based debouncer for an active-low input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Debouncer {
    debounce_ms: u64,
    stable_low: bool,
    candidate_low: bool,
    candidate_since_ms: u64,
}

impl Debouncer {
    /// New debouncer using `debounce_ms`. Starts as "pressed" so that a level
    /// that is already low at boot does not produce a press.
    pub const fn new(debounce_ms: u64) -> Self {
        Self {
            debounce_ms,
            stable_low: true,
            candidate_low: true,
            candidate_since_ms: 0,
        }
    }

    /// Feed a raw sample. Returns `true` exactly once per debounced press
    /// (stable transition released -> low).
    pub fn update(&mut self, raw_low: bool, now_ms: u64) -> bool {
        if raw_low != self.candidate_low {
            self.candidate_low = raw_low;
            self.candidate_since_ms = now_ms;
        }
        let settled = now_ms.saturating_sub(self.candidate_since_ms) >= self.debounce_ms;
        if settled && self.candidate_low != self.stable_low {
            self.stable_low = self.candidate_low;
            return self.stable_low;
        }
        false
    }

    /// Current debounced level (`true` = pressed).
    pub const fn is_pressed(&self) -> bool {
        self.stable_low
    }

    /// Accept "pressed" immediately (used by the STOP fast path). A release
    /// must then stay stable for the debounce time before the next press
    /// counts, so the rest of the same press and its release bounce emit
    /// nothing.
    pub const fn force_pressed(&mut self, now_ms: u64) {
        self.stable_low = true;
        self.candidate_low = true;
        self.candidate_since_ms = now_ms;
    }
}

impl Default for Debouncer {
    fn default() -> Self {
        Self::new(DEBOUNCE_MS)
    }
}

/// Maps the single START/STOP button to [`InputEvent`]s.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputMapper {
    button: Debouncer,
    long_press_ms: u64,
    /// When the current press was debounced, if it began while not running
    /// (only such a press can become a START or a calibration reset).
    press_since_ms: Option<u64>,
    /// The current press already emitted [`InputEvent::CalibrationReset`].
    long_fired: bool,
}

impl InputMapper {
    /// New mapper with the default [`DEBOUNCE_MS`] and [`LONG_PRESS_MS`].
    pub const fn new() -> Self {
        Self::with_debounce(DEBOUNCE_MS)
    }

    /// New mapper with a custom debounce time (ms) and [`LONG_PRESS_MS`].
    pub const fn with_debounce(debounce_ms: u64) -> Self {
        Self {
            button: Debouncer::new(debounce_ms),
            long_press_ms: LONG_PRESS_MS,
            press_since_ms: None,
            long_fired: false,
        }
    }

    /// Feed the raw button level. `running` is whether the car is currently
    /// RUNNING; it decides whether a press means STOP or START/reset.
    ///
    /// While running, the first LOW sample after a debounced release emits
    /// [`InputEvent::Stop`] immediately (STOP fast path, see module docs).
    /// While not running, a short press emits [`InputEvent::Start`] on its
    /// debounced release and a press held [`LONG_PRESS_MS`] emits
    /// [`InputEvent::CalibrationReset`] once. A press that was held at boot,
    /// or that was a STOP, never becomes a START or a reset.
    pub fn update(&mut self, raw_low: bool, now_ms: u64, running: bool) -> Option<InputEvent> {
        if running && raw_low && !self.button.is_pressed() {
            self.button.force_pressed(now_ms);
            self.press_since_ms = None;
            return Some(InputEvent::Stop);
        }
        let was_pressed = self.button.is_pressed();
        self.button.update(raw_low, now_ms);
        match (was_pressed, self.button.is_pressed()) {
            // Debounced press.
            (false, true) => {
                if running {
                    return Some(InputEvent::Stop);
                }
                self.press_since_ms = Some(now_ms);
                self.long_fired = false;
                None
            }
            // Debounced release: a short press that began while not running.
            // A press that reached the long-press time but whose held samples
            // never showed it (e.g. the release settled in the same step the
            // hold crossed LONG_PRESS_MS) is a calibration reset, never a
            // START: the duration is judged here too, not only while held.
            (true, false) => {
                let since = self.press_since_ms.take()?;
                if running || self.long_fired {
                    return None;
                }
                if now_ms.saturating_sub(since) >= self.long_press_ms {
                    self.long_fired = true;
                    Some(InputEvent::CalibrationReset)
                } else {
                    Some(InputEvent::Start)
                }
            }
            // Still held: long press -> calibration reset, once.
            (true, true) => {
                let since = self.press_since_ms?;
                if !self.long_fired
                    && !running
                    && now_ms.saturating_sub(since) >= self.long_press_ms
                {
                    self.long_fired = true;
                    return Some(InputEvent::CalibrationReset);
                }
                None
            }
            (false, false) => None,
        }
    }
}

impl Default for InputMapper {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounce_shorter_than_debounce_is_ignored() {
        let mut m = InputMapper::new();
        m.update(false, 0, false);
        m.update(false, 100, false);
        assert_eq!(m.update(true, 200, false), None);
        assert_eq!(m.update(false, 210, false), None);
        assert_eq!(m.update(false, 300, false), None);
    }

    #[test]
    fn held_at_boot_does_not_start() {
        let mut m = InputMapper::new();
        assert_eq!(m.update(true, 0, false), None);
        assert_eq!(m.update(true, 1000, false), None);
        assert_eq!(m.update(false, 1100, false), None);
        assert_eq!(m.update(false, 1200, false), None);
        assert_eq!(m.update(true, 1300, false), None);
        assert_eq!(m.update(true, 1400, false), None, "press debounced");
        assert_eq!(m.update(false, 1500, false), None);
        assert_eq!(
            m.update(false, 1600, false),
            Some(InputEvent::Start),
            "START on release"
        );
    }

    #[test]
    fn press_emits_start_then_stop() {
        let mut m = InputMapper::new();
        assert_eq!(m.update(false, 0, false), None);
        assert_eq!(m.update(false, DEBOUNCE_MS, false), None, "boot release");
        assert_eq!(m.update(true, 100, false), None);
        assert_eq!(m.update(true, 100 + DEBOUNCE_MS, false), None, "pressed");
        assert_eq!(m.update(true, 200, false), None, "held: nothing yet");
        assert_eq!(m.update(false, 300, false), None);
        assert_eq!(
            m.update(false, 300 + DEBOUNCE_MS, false),
            Some(InputEvent::Start),
            "START on the debounced release"
        );
        assert_eq!(m.update(false, 400, true), None, "released while running");
        // STOP fast path: the first LOW sample while running stops.
        assert_eq!(m.update(true, 500, true), Some(InputEvent::Stop));
        assert_eq!(m.update(true, 540, true), None, "held: no repeat");
    }

    /// Mapper that has seen a clean release at boot.
    fn released_mapper() -> InputMapper {
        let mut m = InputMapper::new();
        assert_eq!(m.update(false, 0, false), None);
        assert_eq!(m.update(false, DEBOUNCE_MS, false), None);
        m
    }

    #[test]
    fn single_low_sample_while_running_stops() {
        let mut m = released_mapper();
        assert_eq!(m.update(true, 100, true), Some(InputEvent::Stop));
    }

    #[test]
    fn long_press_emits_calibration_reset_once_and_no_start() {
        let mut m = released_mapper();
        assert_eq!(m.update(true, 100, false), None);
        assert_eq!(m.update(true, 130, false), None, "pressed at 130");
        for t in (150..130 + LONG_PRESS_MS).step_by(50) {
            assert_eq!(m.update(true, t, false), None, "held at {t} ms");
        }
        assert_eq!(
            m.update(true, 130 + LONG_PRESS_MS, false),
            Some(InputEvent::CalibrationReset)
        );
        for t in (2200..3000).step_by(50) {
            assert_eq!(m.update(true, t, false), None, "no repeat at {t} ms");
        }
        assert_eq!(m.update(false, 3000, false), None);
        assert_eq!(m.update(false, 3100, false), None, "release: no START");
        // The next short press starts normally.
        assert_eq!(m.update(true, 3200, false), None);
        assert_eq!(m.update(true, 3250, false), None);
        assert_eq!(m.update(false, 3300, false), None);
        assert_eq!(m.update(false, 3350, false), Some(InputEvent::Start));
    }

    #[test]
    fn hold_crossing_long_press_as_it_releases_resets_never_starts() {
        // Regression: raw press at t=100, raw release at t=2100, sampled
        // every 50 ms. The debounced press starts at t=150 and the debounced
        // release lands at t=2150, exactly LONG_PRESS_MS later, so no held
        // sample ever observes the full hold. The release must still be a
        // calibration reset, not a START.
        let mut m = released_mapper();
        let mut events = Vec::new();
        for t in (100..=2100).step_by(50) {
            if let Some(event) = m.update(t < 2100, t, false) {
                events.push((t, event));
            }
        }
        assert_eq!(
            m.update(false, 2150, false),
            Some(InputEvent::CalibrationReset)
        );
        assert!(
            events.is_empty(),
            "no event (and no START) before the release: {events:?}"
        );
    }

    #[test]
    fn long_hold_while_running_is_just_one_stop() {
        let mut m = released_mapper();
        assert_eq!(m.update(true, 100, true), Some(InputEvent::Stop));
        // Car now stopped, button still held for long: never a reset.
        for t in (150..=4000).step_by(50) {
            assert_eq!(m.update(true, t, false), None, "held at {t} ms");
        }
        assert_eq!(m.update(false, 4100, false), None);
        assert_eq!(m.update(false, 4200, false), None, "release: no START");
    }

    #[test]
    fn release_bounce_after_fast_stop_emits_nothing() {
        let mut m = released_mapper();
        assert_eq!(m.update(true, 100, true), Some(InputEvent::Stop));
        // Car is now stopped; bouncing release must not START it.
        for (t, low) in [
            (150, false),
            (155, true),
            (160, false),
            (165, true),
            (170, false),
        ] {
            assert_eq!(m.update(low, t, false), None, "bounce at {t} ms");
        }
        assert_eq!(m.update(false, 250, false), None, "release settles");
        // A real short press afterwards starts again, on its release.
        assert_eq!(m.update(true, 300, false), None);
        assert_eq!(m.update(true, 350, false), None);
        assert_eq!(m.update(false, 400, false), None);
        assert_eq!(m.update(false, 450, false), Some(InputEvent::Start));
    }

    #[test]
    fn held_at_boot_never_stops_or_starts_even_if_running_flag_set() {
        let mut m = InputMapper::new();
        for t in (0..=1000).step_by(50) {
            assert_eq!(m.update(true, t, true), None);
            assert_eq!(m.update(true, t + 1, false), None);
        }
    }

    /// Feeds `(now_ms, raw_low)` samples to `d` and returns the timestamps at
    /// which a press was emitted.
    fn press_times(d: &mut Debouncer, samples: &[(u64, bool)]) -> Vec<u64> {
        samples
            .iter()
            .filter(|&&(t, low)| d.update(low, t))
            .map(|&(t, _)| t)
            .collect()
    }

    /// Debouncer that has seen a clean release at boot, so presses can count.
    fn released_debouncer() -> Debouncer {
        let mut d = Debouncer::new(DEBOUNCE_MS);
        assert!(!d.update(false, 0));
        assert!(!d.update(false, DEBOUNCE_MS));
        d
    }

    #[test]
    fn contact_bounce_emits_one_press_once_low_is_stable() {
        let mut d = released_debouncer();
        // Low/high toggling every 5 ms for 25 ms, then steady low from 130 ms.
        let mut samples: Vec<(u64, bool)> = (0..6).map(|i| (100 + 5 * i, i % 2 == 0)).collect();
        samples.extend((130..=170).map(|t| (t, true)));
        assert_eq!(press_times(&mut d, &samples), vec![160]);
        assert!(d.is_pressed());
    }

    #[test]
    fn press_is_emitted_exactly_at_debounce_boundary() {
        let mut d = released_debouncer();
        assert!(!d.update(true, 100));
        assert!(!d.update(true, 100 + DEBOUNCE_MS - 1), "1 ms early");
        assert!(d.update(true, 100 + DEBOUNCE_MS), "exactly at the boundary");
    }

    #[test]
    fn long_hold_emits_only_one_press() {
        let mut d = released_debouncer();
        let samples: Vec<(u64, bool)> =
            (0..=1000u64).step_by(10).map(|t| (100 + t, true)).collect();
        assert_eq!(press_times(&mut d, &samples), vec![130]);
    }

    #[test]
    fn release_bounce_is_silent_and_next_clean_press_emits_again() {
        let mut d = released_debouncer();
        let samples = [
            (100, true),
            (130, true), // first press
            (200, false),
            (205, true),
            (210, false),
            (215, true),
            (220, false),
            (225, true), // release bounce
            (230, false),
            (260, false), // release settles: no press
            (300, true),
            (330, true), // second clean press
        ];
        assert_eq!(press_times(&mut d, &samples), vec![130, 330]);
    }

    #[test]
    fn held_at_boot_then_released_then_pressed_counts_only_the_last_press() {
        let mut d = Debouncer::new(DEBOUNCE_MS);
        let held: Vec<(u64, bool)> = (0..=1000u64).step_by(100).map(|t| (t, true)).collect();
        let release_and_press = [(1100, false), (1130, false), (1200, true), (1230, true)];
        let all: Vec<(u64, bool)> = held.into_iter().chain(release_and_press).collect();
        assert_eq!(press_times(&mut d, &all), vec![1230]);
    }

    #[test]
    fn is_pressed_follows_the_debounced_level() {
        let mut d = Debouncer::new(DEBOUNCE_MS);
        assert!(d.is_pressed(), "held low at boot reads as pressed");
        d.update(false, 0);
        assert!(d.is_pressed(), "a release that has not settled yet");
        d.update(false, DEBOUNCE_MS);
        assert!(!d.is_pressed(), "released after debounce");
        d.update(true, 100);
        d.update(true, 100 + DEBOUNCE_MS);
        assert!(d.is_pressed(), "pressed after debounce");
    }

    #[test]
    fn time_going_backwards_does_not_panic_or_emit_spurious_presses() {
        let mut d = released_debouncer();
        // Low change recorded at t = 1000 ms.
        assert!(!d.update(true, 1000));
        // Clock jumps back: no press, no panic.
        assert!(!d.update(true, 500));
        assert!(!d.update(true, 0));
        assert!(!d.update(true, 1029));
        assert!(d.update(true, 1030));
        // Release recorded at t = 2000 ms, then clock goes back again.
        assert!(!d.update(false, 2000));
        assert!(!d.update(false, 1500));
        assert!(d.is_pressed(), "backwards clock must not release");
        assert!(!d.update(false, 2029));
        assert!(
            !d.update(false, 2030),
            "release settles without a press event"
        );
        assert!(!d.is_pressed());
    }

    #[test]
    fn zero_debounce_reacts_on_the_first_sample() {
        let mut m = InputMapper::with_debounce(0);
        assert_eq!(m.update(false, 0, false), None, "boot release");
        assert_eq!(m.update(true, 5, false), None, "pressed");
        assert_eq!(m.update(false, 10, false), Some(InputEvent::Start));
        assert_eq!(m.update(true, 15, true), Some(InputEvent::Stop));
    }

    #[test]
    fn mapper_emits_stop_when_running_and_start_when_not() {
        let mut m = InputMapper::new();
        assert_eq!(m.update(false, 0, false), None);
        assert_eq!(m.update(false, DEBOUNCE_MS, false), None, "boot release");
        assert_eq!(m.update(true, 100, false), None);
        assert_eq!(m.update(true, 130, false), None);
        assert_eq!(m.update(false, 200, false), None);
        assert_eq!(m.update(false, 230, false), Some(InputEvent::Start));
        // STOP fast path: first LOW sample while running.
        assert_eq!(m.update(true, 300, true), Some(InputEvent::Stop));
        assert_eq!(m.update(true, 330, true), None, "held: no repeat");
        assert_eq!(m.update(false, 400, false), None, "release while stopped");
        assert_eq!(m.update(false, 430, false), None);
        assert_eq!(m.update(true, 500, false), None);
        assert_eq!(m.update(true, 530, false), None);
        assert_eq!(m.update(false, 600, false), None);
        assert_eq!(m.update(false, 630, false), Some(InputEvent::Start));
    }

    #[test]
    fn default_matches_new_with_default_debounce() {
        assert_eq!(Debouncer::default(), Debouncer::new(DEBOUNCE_MS));
        assert_eq!(InputMapper::default(), InputMapper::new());
        let mut from_default = InputMapper::default();
        let mut from_new = InputMapper::new();
        let samples = [
            (0, false),
            (DEBOUNCE_MS, false),
            (100, true),
            (100 + DEBOUNCE_MS, true),
        ];
        for (t, low) in samples {
            assert_eq!(
                from_default.update(low, t, false),
                from_new.update(low, t, false)
            );
        }
    }
}
