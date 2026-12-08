# Open Issues

## Watchdog: hold last valid command, no hard cut

**Status:** open
**Priority:** high

Docs disagree on failure behavior:

- SOFTWARE.md: hold last known-safe command for bounded cycles, then stop.
- HARDWARE.md / README: hard motor cut if agent unreachable.

Hard cut is unsafe mid-corner or mid-pack. Adopt SOFTWARE.md behavior:

1. On API timeout, hold last valid speed for N cycles (tune, e.g. 5-10 at 20 Hz).
2. Ramp duty to zero gradually, not instant.
3. Brownout path stays immediate (separate, correct).
4. Physical START/STOP always overrides with instant cut.

**Files to update:** HARDWARE.md Layer 4, README safety bullet, SOFTWARE.md safety rules.

**Open:** exact hold count, ramp profile (linear vs stepped), faster ramp in multi-car.
