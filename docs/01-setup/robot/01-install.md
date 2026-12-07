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

The setup script creates `.venv`, installs the robot profile, installs udev
aliases, and performs read-only hardware checks:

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

Return to the [robot setup index](README.md).
