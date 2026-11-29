# Contributing

ParallaxSense is developed by a team working on firmware, the laptop AI, hardware, and documentation. Keep changes small enough to review and preserve each contributor's commits so individual work remains visible in the project history.

## Start a change

```bash
git pull --rebase
git switch -c feat/short-description
```

Use a branch name that describes the work, such as `docs/setup-guide` or `fix/gateway-timeout`.

## Check changes before committing

- Firmware changes: run `pio test -e native` and build the affected environment with `pio run -e gateway`, `pio run -e node_a`, or `pio run -e node_b`.
- AI or dashboard changes: use the environment and commands in [README.md](README.md), and describe any hardware or camera setup needed to reproduce the result.
- Hardware changes: include the editable source (`.scad`) when available, and update the assembly or wiring documentation if it changes.
- Review `git diff` and `git status` so generated files and unrelated changes do not enter the commit.

## Keep credentials local

Never commit `include/secrets.h`, `ai/.env`, Wi-Fi passwords, NETPIE credentials, Discord webhook URLs, or other private keys. Use `include/secrets.h.example` and `ai/.env.example` for configuration templates. Generated AI models and the MediaPipe task file are local artifacts and are ignored by Git.

## Contribute training data

Follow the AI data collection section in [README.md](README.md). Commit only the CSV sessions you collected, in your own folder under `ai/data/`; do not add camera images or video.

## Commit and share

Use a short message with a clear area and action, for example:

```text
feat: add gateway sensor timeout
docs: explain AI data collection
AI data: <your name>
```

Keep each commit focused and authored by the person who made the change. Push your branch and open a pull request when the team uses review branches. Avoid squashing away teammates' commits when the project needs to show each member's contribution (`git shortlog -sn`).
