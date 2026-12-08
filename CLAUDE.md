# CLAUDE.md

Guidance for AI assistants working on this repository.

## Project summary

Circuit Race: autonomous miniature race cars driven by an AI agent. Onboard controller (ESP32-S3 in v0, bare-metal esp-hal; RP2040 a possible alternative) acts as handler; remote Decision API acts as the brain. Target platform: Mini 4WD-scale chassis.

## Security rules (non-negotiable)

- **Never** commit API keys, tokens, passwords, or credentials in any file, commit message, or branch.
- Secrets live only in environment variables / a local untracked `.env` file. Note: firmware build-time values (`WIFI_PASSWORD`, `CAR_TOKEN`) end up in plain text inside the firmware image, so never share an ELF/BIN built with real values.
- The `.env` file must be listed in `.gitignore`.
- If a secret is accidentally committed, rotate it immediately and purge it from git history.
- Do not log raw sensor dumps or personal data to the repository.

## Code conventions

- Keep the firmware lean: the controller is an executor, not a thinker. Business logic belongs to the agent.
- Every physical input (GPIO pin to ground) must be mapped through the input mapping layer before becoming an application event.
- All actuator commands must pass through a safety watchdog with a timeout.
- Prefer small, testable modules over monolithic files.
- Document every pin and every magic number in a `pins.md` or inline comments.

## Commit style

- Use conventional commits: `feat:`, `fix:`, `docs:`, `chore:`.
- One logical change per commit.
- Write commit messages in English.

## Branching

- `main` is always stable and buildable.
- Feature work happens on short-lived branches named `feature/<name>`.
- Pull requests require a short description of what changed and why.

## Language

- Talk to the project owner in Italian (chat replies, questions, summaries).
- Write every file in English: code, comments, docs, commit messages, PR descriptions.
- Italian is fine for personal notes outside the repo.
