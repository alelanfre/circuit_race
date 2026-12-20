# Contributing

## Prerequisites

Upstream names only; install them yourself.

- Rust stable (host crates and Decision API).
- Espressif Rust toolchain, installed with `espup` (toolchain channel `esp`). Load it per shell: `. $HOME/export-esp.ps1` on Windows, `. ~/export-esp.sh` on Linux/macOS.
- `espflash` for flashing and serial monitor.

## Repository layout

- `Cargo.toml` (root): workspace with members `crates/core`, `decision-api` and `tools/serial-bridge`.
- `crates/core` (`circuit-race-core`): `no_std`, zero-heap, host-testable logic (state machine, watchdog, line, protocol, controller).
- `decision-api`: axum server, the "brain" (rule-based policy, optional LLM strategist, optional shared-token auth via `DECISION_API_TOKEN`).
- `tools/serial-bridge`: relays car states/commands between USB serial and the Decision API for bench runs without WiFi.
- `firmware/`: excluded from the workspace. Own `Cargo.toml`, `Cargo.lock`, `rust-toolchain.toml` and `.cargo/config.toml` targeting `xtensa-esp32s3-none-elf`.

See [SOFTWARE.md](SOFTWARE.md) for architecture and [pins.md](pins.md) for wiring.

## Host checks (repo root)

```
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build -p circuit-race-core
```

The last command builds the core without the `std` feature. The strict `no_std` guard (as run in CI) builds it for a bare-metal target, which has no `std` at all:

```
rustup target add thumbv7em-none-eabihf
cargo build -p circuit-race-core --target thumbv7em-none-eabihf
```

CI (`.github/workflows/ci.yml`) runs these host checks with `--locked`, plus a firmware job on esp toolchain `1.97.0.0` that lints and builds the default, `serial-agent` and `wifi-agent` variants (examples included for the default and WiFi builds). The WiFi build is checked only and never uploaded; CI verifies the uploaded artifact is the default build by checking it contains no WiFi-only log strings.

## Firmware build

PowerShell:

```
. $HOME/export-esp.ps1; cd firmware; cargo build --release
```

Inside `firmware/` (with the esp environment loaded) also run `cargo clippy --release -- -D warnings` and `cargo fmt -- --check`.

Artifact: `firmware/target/xtensa-esp32s3-none-elf/release/circuit-race-firmware`.

## Flash and monitor

Inside `firmware/`: `cargo run --release` (the runner is `espflash flash --monitor`). The board appears as a serial port such as COM4.

Safety:

- Flash with the wheels off the ground.
- The firmware boots in IDLE with motor duty 0 and starts only after a button press. A button held at power-on is ignored until released.
- With `LocalStubAgent` the car drives at 300/1000 while RUNNING and the line is seen; it stops (STOP flag) after 3 snapshots without the line.

Bench checks over serial (status line about once per second):

- `raw=[..]` shows the IR readings left to right, after `IR_INVERT_RAW` and before calibration. Hold a sensor over the black line and then over the background. The core expects the value to rise over the line. If it drops instead, set `IR_INVERT_RAW = true` in `firmware/src/hal_adapters.rs`.
- `cal=true|false` shows whether the line calibration is valid. Calibration learns min and max only while IDLE: sweep every sensor across line and background until `cal=true`. Until then `line=None`. To start over (e.g. after a reflection skewed it), hold the button 2 s while the car is not running: the log shows `event CalibrationReset -> Idle`. START is a short press and fires on release.
- Verified on hardware with the self-tests (SOFTWARE.md, "Hardware self-tests"): boot in IDLE with duty 0, PWM duty on GPIO11, a loop stall over 200 ms resets the chip, a panic resets the chip. Still unverified: a button press gives speed 300 and STOP cuts the motor (needs the button and IR sensors wired).

## Toolchain pins

The firmware pins `esp-hal =1.2.0`, `esp-println =0.18.0`, `esp-backtrace =0.20.0` and `esp-bootloader-esp-idf =0.6.0`. Newer releases need rustc 1.100, while the installed esp toolchain is rustc 1.97. Bump them only after `espup update`. `esp-println` is deprecated upstream in favor of `esp-log`; fine for v0.

## Running the Decision API

```
cargo run -p decision-api
```

- Bind address from env `DECISION_API_ADDR` (default `127.0.0.1:8080`).
- The default is loopback only. To let the car reach the API over WiFi, set `DECISION_API_ADDR=0.0.0.0:8080` and `DECISION_API_TOKEN` (at least 16 bytes; the server refuses to start with a shorter one) to the same value as `CAR_TOKEN` in the firmware. It is one shared secret over plain HTTP, so use it only on a trusted LAN; see SOFTWARE.md, "WiFi agent".
- Log level via `RUST_LOG` (default `info`).
- Optional LLM strategist: set `OPENROUTER_API_KEY` (and optionally `OPENROUTER_MODEL`, default `perplexity/sonar`) to let an LLM retune the policy every 5 s within fixed safety limits; `OPENROUTER_STRATEGIST=decisions` selects the opt-in alpha Decisions backend instead of chat (see SOFTWARE.md); unset, the API runs the default policy. See `decision-api/.env.example` and SOFTWARE.md, "LLM strategist (OpenRouter)". Keep the key in your shell or an untracked `.env`.
- Optional session log: set `DECISION_API_SESSION_LOG` to a path to append one JSON Lines record per decision (never the token); unset, no file is created. Summarize a log offline with `cargo run -p decision-api --bin session-replay -- session.jsonl`. See SOFTWARE.md, "Session log and replay".
- `GET /health` returns `{"status":"ok","session_log_dropped":N}`, where `N` counts session-log records not written (0 when the log is off).
- `POST /v1/decide` takes a car state and returns a command.

Policy (`decision-api/src/policy.rs`): continuous in the line position. `|line_position| <= 250` gives speed 800, then the speed falls linearly to 400 at `|line_position| = 1000` (625 gives 600, 900 gives 453), minus a derivative penalty while the line is moving away from the center (`derivative_gain` 100 per 1000 position units/s, floored at 400; returning is never penalized). Line lost (`null`) gives 0; after `LOST_LINE_STOP_AFTER` (3) consecutive RUNNING snapshots without the line it adds the STOP flag (the car goes to STOPPED and needs a physical START). The count and the derivative history are kept per `car_id` and only snapshots with a newer `seq` count (retries and late snapshots are ignored); see SOFTWARE.md, "Driving policy", for the formula, the reboot and 64-client rules.

bash (Linux, macOS, Git Bash):

```bash
curl http://127.0.0.1:8080/health
curl -X POST http://127.0.0.1:8080/v1/decide -H "Content-Type: application/json" -d '{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}'
```

Windows PowerShell 5.1 (there `curl` is an alias for `Invoke-WebRequest`, so use `curl.exe` or `Invoke-RestMethod`):

```powershell
curl.exe http://127.0.0.1:8080/health
Invoke-RestMethod -Method Post -Uri http://127.0.0.1:8080/v1/decide -ContentType 'application/json' -Body '{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}'
```

Expected response: `{"seq":42,"speed":800,"flags":0}` (position -250 is inside the center band).

## Licensing of contributions

Circuit Race is GPL-3.0-only, with the additional permission in
[LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md) (GPL section 7) that allows
conveying a `wifi-agent` build linked with Espressif's binary-only Wi-Fi
libraries. By contributing, you agree that your contribution is licensed
under GPL-3.0-only and that the same additional permission applies to it;
without that, a combined WiFi firmware containing your code could not be
conveyed. If you cannot grant this, say so in the pull request before the
code is merged.

## Secrets

Never commit API keys, tokens or WiFi passwords. Use environment variables or an untracked `.env` file (listed in `.gitignore`).

## Git workflow

- Conventional commits (`feat:`, `fix:`, `docs:`, `chore:`), in English, one logical change per commit.
- Work on `feature/<name>` branches; `main` stays buildable.
- Commit both `Cargo.lock` (root) and `firmware/Cargo.lock`.
