//! Agent-command watchdog (resolves the watchdog item in `issues.md`).
//!
//! Behavior on a missed or late agent command, evaluated once per control
//! cycle:
//! 1. Cycles `1..=hold_cycles` without a fresh command: hold the last valid speed.
//! 2. The next `ramp_cycles` cycles: ramp linearly from that speed to zero.
//! 3. Afterwards: [`WatchdogStatus::Expired`], speed 0. The controller then
//!    moves to STOPPED with `AgentTimeout`.
//!
//! A fresh command at any point before expiry resets the watchdog. The physical
//! STOP button and brownout bypass all of this through [`SpeedWatchdog::cut`].

/// Default number of 50 ms cycles (20 Hz) to hold the last valid speed:
/// 6 cycles = 300 ms, enough to ride out one or two lost WiFi packets.
pub const HOLD_CYCLES: u16 = 6;

/// Default number of cycles for the linear ramp to zero after the hold:
/// 10 cycles = 500 ms at 20 Hz, gentle enough not to unsettle the car mid-corner.
pub const RAMP_CYCLES: u16 = 10;

/// Watchdog state, for logs and the status display.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchdogStatus {
    /// Last cycle delivered a fresh command.
    Fresh,
    /// Holding the last valid speed; `missed` consecutive cycles so far.
    Holding { missed: u16 },
    /// Ramping down; `step` of `ramp_cycles` done.
    Ramping { step: u16 },
    /// Hold and ramp elapsed (or cut): speed is 0 until reset.
    Expired,
}

/// Hold-then-ramp watchdog over the commanded speed (0..=1000).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpeedWatchdog {
    hold_cycles: u16,
    ramp_cycles: u16,
    last_speed: u16,
    missed: u16,
    expired: bool,
}

impl SpeedWatchdog {
    /// Watchdog with [`HOLD_CYCLES`] and [`RAMP_CYCLES`], last speed 0.
    pub const fn new() -> Self {
        Self::with_limits(HOLD_CYCLES, RAMP_CYCLES)
    }

    /// Watchdog with custom limits. `ramp_cycles == 0` means "cut after hold".
    ///
    /// `hold_cycles` is clamped to `u16::MAX - max(ramp_cycles, 1)` so that the
    /// missed counter (a saturating u16) can always get past the hold and
    /// reach `hold + ramp`, i.e. the watchdog is guaranteed to expire; without
    /// the clamp a hold of `u16::MAX` would hold the last speed forever.
    pub const fn with_limits(hold_cycles: u16, ramp_cycles: u16) -> Self {
        // Expiry needs missed > hold AND missed - hold >= ramp, with missed <= u16::MAX.
        let min_gap = if ramp_cycles == 0 { 1 } else { ramp_cycles };
        let max_hold = u16::MAX - min_gap;
        let hold_cycles = if hold_cycles > max_hold {
            max_hold
        } else {
            hold_cycles
        };
        Self {
            hold_cycles,
            ramp_cycles,
            last_speed: 0,
            missed: 0,
            expired: false,
        }
    }

    /// Advance one control cycle. `fresh` is the speed of a fresh, valid agent
    /// command received this cycle, or `None` if it was missed / late.
    /// Returns the speed to apply this cycle.
    pub fn tick(&mut self, fresh: Option<u16>) -> u16 {
        if let Some(speed) = fresh {
            if !self.expired {
                self.last_speed = speed;
                self.missed = 0;
                return speed;
            }
        }
        if self.expired {
            return 0;
        }
        self.missed = self.missed.saturating_add(1);
        if self.missed <= self.hold_cycles {
            return self.last_speed;
        }
        let step = self.missed - self.hold_cycles;
        if step >= self.ramp_cycles {
            self.expired = true;
            self.last_speed = 0;
            return 0;
        }
        let remaining = u32::from(self.ramp_cycles - step);
        // Linear ramp: last_speed * remaining / ramp_cycles, in u32 to avoid overflow.
        (u32::from(self.last_speed) * remaining / u32::from(self.ramp_cycles)) as u16
    }

    /// Immediate cut (physical STOP, brownout): speed 0 and expired.
    pub const fn cut(&mut self) {
        self.last_speed = 0;
        self.expired = true;
    }

    /// Re-arm after START: fresh state with last speed 0.
    pub const fn reset(&mut self) {
        self.last_speed = 0;
        self.missed = 0;
        self.expired = false;
    }

    /// `true` once hold and ramp have elapsed or after [`SpeedWatchdog::cut`].
    pub const fn is_expired(&self) -> bool {
        self.expired
    }

    /// Current status for logging / display.
    pub const fn status(&self) -> WatchdogStatus {
        if self.expired {
            WatchdogStatus::Expired
        } else if self.missed == 0 {
            WatchdogStatus::Fresh
        } else if self.missed <= self.hold_cycles {
            WatchdogStatus::Holding {
                missed: self.missed,
            }
        } else {
            WatchdogStatus::Ramping {
                step: self.missed - self.hold_cycles,
            }
        }
    }
}

impl Default for SpeedWatchdog {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_then_ramps_then_expires() {
        let mut wd = SpeedWatchdog::with_limits(2, 4);
        assert_eq!(wd.tick(Some(800)), 800);
        assert_eq!(wd.tick(None), 800);
        assert_eq!(wd.tick(None), 800);
        assert_eq!(wd.tick(None), 600);
        assert_eq!(wd.tick(None), 400);
        assert_eq!(wd.tick(None), 200);
        assert!(!wd.is_expired());
        assert_eq!(wd.tick(None), 0);
        assert!(wd.is_expired());
        assert_eq!(
            wd.tick(Some(900)),
            0,
            "expired ignores commands until reset"
        );
        wd.reset();
        assert_eq!(wd.tick(Some(900)), 900);
    }

    #[test]
    fn fresh_command_recovers_during_hold() {
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(500));
        wd.tick(None);
        assert_eq!(wd.status(), WatchdogStatus::Holding { missed: 1 });
        assert_eq!(wd.tick(Some(700)), 700);
        assert_eq!(wd.status(), WatchdogStatus::Fresh);
    }

    #[test]
    fn cut_is_immediate() {
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        wd.cut();
        assert_eq!(wd.tick(None), 0);
        assert_eq!(wd.status(), WatchdogStatus::Expired);
    }

    #[test]
    fn default_sequence_from_full_speed() {
        // 6 hold cycles at 1000, then 9 ramp cycles (900..100), then expiry at 0.
        const EXPECTED: [u16; 16] = [
            1000, 1000, 1000, 1000, 1000, 1000, 900, 800, 700, 600, 500, 400, 300, 200, 100, 0,
        ];
        let mut wd = SpeedWatchdog::new();
        assert_eq!(wd.tick(Some(1000)), 1000);
        assert_eq!(wd.status(), WatchdogStatus::Fresh);
        for (i, &expected) in EXPECTED.iter().enumerate() {
            let got = wd.tick(None);
            assert_eq!(got, expected, "cycle {}", i + 1);
            let status = if i < 6 {
                WatchdogStatus::Holding {
                    missed: (i + 1) as u16,
                }
            } else if i < 15 {
                WatchdogStatus::Ramping {
                    step: (i - 5) as u16,
                }
            } else {
                WatchdogStatus::Expired
            };
            assert_eq!(wd.status(), status, "status after cycle {}", i + 1);
        }
        assert!(wd.is_expired());
    }

    #[test]
    fn ramp_is_monotonic_and_never_exceeds_last_speed() {
        for &start in &[1u16, 7, 999, 1000, u16::MAX] {
            let mut wd = SpeedWatchdog::new();
            wd.tick(Some(start));
            let mut prev = start;
            let mut ticks = 0u32;
            while !wd.is_expired() {
                let v = wd.tick(None);
                assert!(v <= prev, "start {start}: {v} rose above {prev}");
                assert!(v <= start, "start {start}: {v} exceeds last speed");
                prev = v;
                ticks += 1;
                assert!(ticks < 100, "watchdog must expire");
            }
            assert_eq!(prev, 0, "start {start}: final output must be 0");
        }
    }

    #[test]
    fn max_speed_does_not_overflow() {
        let mut wd = SpeedWatchdog::new();
        assert_eq!(wd.tick(Some(u16::MAX)), u16::MAX);
        for _ in 0..HOLD_CYCLES {
            assert_eq!(wd.tick(None), u16::MAX);
        }
        // First ramp step: 65535 * 9 / 10 = 58981.5, rounded down.
        assert_eq!(wd.tick(None), 58981);
    }

    #[test]
    fn fresh_command_during_ramp_recovers() {
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        for _ in 0..(HOLD_CYCLES + 2) {
            wd.tick(None);
        }
        assert_eq!(wd.status(), WatchdogStatus::Ramping { step: 2 });
        assert_eq!(wd.tick(Some(400)), 400);
        assert_eq!(wd.status(), WatchdogStatus::Fresh);
        // A new hold starts from the new speed.
        assert_eq!(wd.tick(None), 400);
        assert_eq!(wd.status(), WatchdogStatus::Holding { missed: 1 });
    }

    #[test]
    fn expired_ignores_commands_until_reset() {
        let mut wd = SpeedWatchdog::with_limits(1, 2);
        wd.tick(Some(800));
        assert_eq!(wd.tick(None), 800); // hold
        assert_eq!(wd.tick(None), 400); // ramp step 1
        assert_eq!(wd.tick(None), 0); // ramp step 2 -> expired
        assert!(wd.is_expired());
        assert_eq!(wd.tick(Some(800)), 0);
        assert!(wd.is_expired());
        assert_eq!(wd.status(), WatchdogStatus::Expired);
        wd.reset();
        assert!(!wd.is_expired());
        assert_eq!(wd.tick(Some(800)), 800);
    }

    #[test]
    fn cut_while_holding_ramping_or_fresh() {
        // Holding.
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        wd.tick(None);
        wd.cut();
        assert_eq!(wd.tick(None), 0);
        assert_eq!(wd.tick(Some(500)), 0);
        assert_eq!(wd.status(), WatchdogStatus::Expired);

        // Fresh.
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(900));
        wd.cut();
        assert_eq!(wd.tick(Some(300)), 0);
        assert_eq!(wd.tick(None), 0);
        assert!(wd.is_expired());

        // Ramping.
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        for _ in 0..(HOLD_CYCLES + 3) {
            wd.tick(None);
        }
        wd.cut();
        assert_eq!(wd.tick(None), 0);
        assert_eq!(wd.tick(Some(1000)), 0);
        assert!(wd.is_expired());
    }

    #[test]
    fn custom_limits_edge_cases() {
        // Zero hold and zero ramp: the first missed cycle cuts immediately.
        let mut wd = SpeedWatchdog::with_limits(0, 0);
        wd.tick(Some(800));
        assert_eq!(wd.tick(None), 0);
        assert!(wd.is_expired());

        // Zero hold, four ramp cycles: the ramp starts on the first missed cycle.
        let mut wd = SpeedWatchdog::with_limits(0, 4);
        wd.tick(Some(800));
        assert_eq!(wd.tick(None), 600);
        assert_eq!(wd.tick(None), 400);
        assert_eq!(wd.tick(None), 200);
        assert_eq!(wd.tick(None), 0);
        assert!(wd.is_expired());

        // Three hold cycles, no ramp: holds 3 times, then expires at 0.
        let mut wd = SpeedWatchdog::with_limits(3, 1);
        wd.tick(Some(900));
        assert_eq!(wd.tick(None), 900);
        assert_eq!(wd.tick(None), 900);
        assert_eq!(wd.tick(None), 900);
        assert_eq!(wd.tick(None), 0);
        assert!(wd.is_expired());
    }

    #[test]
    fn reset_after_cut_holds_zero_not_pre_cut_speed() {
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        wd.cut();
        wd.reset();
        assert_eq!(wd.tick(None), 0);
        assert_eq!(wd.status(), WatchdogStatus::Holding { missed: 1 });
    }

    #[test]
    fn default_equals_new_and_is_armed() {
        assert_eq!(SpeedWatchdog::default(), SpeedWatchdog::new());
        let wd = SpeedWatchdog::default();
        assert!(!wd.is_expired());
        assert_eq!(wd.status(), WatchdogStatus::Fresh);
    }

    #[test]
    fn long_missed_run_does_not_panic() {
        let mut wd = SpeedWatchdog::new();
        wd.tick(Some(1000));
        let mut last = 1;
        for _ in 0..100_000 {
            last = wd.tick(None);
        }
        assert_eq!(last, 0);
        assert!(wd.is_expired());
        assert_eq!(wd.status(), WatchdogStatus::Expired);
    }

    #[test]
    fn maximal_hold_still_expires() {
        // Without the clamp in with_limits a hold of u16::MAX never expired,
        // because the saturating missed counter could not exceed it.
        for &(hold, ramp) in &[(u16::MAX, 0u16), (u16::MAX, 10), (u16::MAX, u16::MAX)] {
            let mut wd = SpeedWatchdog::with_limits(hold, ramp);
            wd.tick(Some(1000));
            let mut last = 1;
            for _ in 0..u32::from(u16::MAX) + 1 {
                last = wd.tick(None);
            }
            assert_eq!(last, 0, "hold={hold} ramp={ramp}");
            assert!(wd.is_expired(), "hold={hold} ramp={ramp}");
        }
    }
}
