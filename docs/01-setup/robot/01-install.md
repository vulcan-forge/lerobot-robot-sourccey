# Install the robot

## Requirements

- Python 3.12 or 3.13
- LeRobot 0.6.x or 0.7.x (validated with 0.6.1, 0.7.0, and Vulcan's 0.7.1 source)
- `uv`
- Linux with access to Sourccey's USB, GPIO, I2C, and camera devices

## Install a released package

```bash
uv pip install "lerobot-robot-sourccey[robot] @ git+https://github.com/vulcan-forge/lerobot-robot-sourccey.git@VERSION_TAG"
```

Replace `VERSION_TAG` with the release used by the controller computer.

For a PyPI release:

```bash
uv pip install "lerobot-robot-sourccey[robot]"
```

## Install from a source checkout

The setup script creates `.venv`, installs the robot profile, prepares audio
utilities and a disabled audio configuration, installs udev aliases, and performs
read-only hardware checks:

```bash
python setup/setup.py robot
```

Preview the setup without changing the environment or hardware:

```bash
python setup/setup.py robot --dry-run
```

After installation, the equivalent packaged command is:

```bash
uv run sourccey-setup robot
```

Next, verify the [robot devices](02-devices.md).

## Install beside a Vulcan checkout

For a Sourccey desktop development checkout, keep both repositories under its
`modules` directory and install them into Vulcan's existing environment:

```bash
cd ~/Desktop/Projects/sourccey-desktop/modules
git clone https://github.com/vulcan-forge/lerobot-robot-sourccey.git
uv pip install --python lerobot-vulcan/.venv/bin/python \
  -e ./lerobot-vulcan -e './lerobot-robot-sourccey[robot]'
uv pip check --python lerobot-vulcan/.venv/bin/python
```

Specifying both editable repositories keeps the selected Vulcan source as the
LeRobot implementation and refreshes its installed version metadata after a
branch update. Re-run the install after pulling dependency or entry-point changes.
For other checkout locations, adjust the paths. This installs Python packages;
it does not run setup scripts, change calibration, or start motors/audio.

## Audio prerequisites

Both robot setup entry points install the Debian/Raspberry Pi OS packages
`alsa-utils` (`aplay`, `arecord`, `amixer`, `alsactl`) and `espeak-ng` when their commands are missing.
System package installation uses `sudo` when needed. If the tools are already
available, setup skips the package-manager step. Other Linux distributions need
the equivalent tools installed with their own package manager.

Setup creates a private `~/.config/sourccey/audio-service.json` only if no file
already exists, with state under `~/.local/state/sourccey/audio`. Existing audio
configuration is preserved. The generated service, playback permission, and
microphone permission all start disabled, and device mappings use `default` until
you select the intended speaker/microphone. Setup does not start a service, open
a playback/recording stream, play a test sound, or record anything.

Setup sets supported speaker/output mixers to **100%**, unmutes playback, and
saves their ALSA state with `alsactl store` (using `sudo` when required). Capture,
microphone-monitor, sidetone, and microphone-boost controls are excluded. If no
speaker is attached, setup reports that hardware volume must be applied after
connecting it and rerunning audio setup.

When WirePlumber is installed, setup also sets the active default output to 100%
without software boost. On WirePlumber 0.5+, it writes the invoking user's
`~/.config/wireplumber/wireplumber.conf.d/60-sourccey-playback-volume.conf` and
saves the output default for future device routes. Existing stored routes are
updated by changing the active sink during setup. Input defaults are unchanged.
See [WirePlumber's default sink volume setting](https://pipewire.pages.freedesktop.org/wireplumber/daemon/configuration/settings.html#device-routes-default-sink-volume).
Sourccey Desktop kiosk setup delegates this work to the same robot setup helper.

When desktop kiosk setup invokes this under `sudo`, the audio configuration and
state belong to the invoking robot user (`SUDO_USER`), so that user's audio
service can read the private configuration and write its ledger and recordings.

To prepare only audio on a robot whose Python environment is already installed:

```bash
python setup/setup.py robot --audio-only --dry-run
python setup/setup.py robot --audio-only
```

The installed-package equivalent is `sourccey-setup robot --audio-only`. From the
desktop's `modules` directory, use its existing environment explicitly:

```bash
lerobot-vulcan/.venv/bin/sourccey-setup robot --audio-only
```

`--audio-only` skips Python environment installation, udev, and battery setup.
`--skip-audio` skips audio preparation during full robot setup. Desktop setup does
not install these robot audio prerequisites. See the
[audio event guide](../../02-control-systems/05-events.md) for selecting devices,
enabling the service, and sending events on 5557. Coordinate with an existing
listener before starting another service on that port.

Return to the [robot setup index](README.md).
