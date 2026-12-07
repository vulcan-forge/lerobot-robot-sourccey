"""Robot audio prerequisites. Stdlib only so the source bootstrap can load it."""

from __future__ import annotations

import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
from typing import Callable
import uuid


def configure_robot_audio(*, print_status: Callable[[str], None], dry_run: bool = False) -> bool:
    """Install Debian audio utilities and create a disabled per-user configuration.

    Never probe audio devices, start a service, play sound, or record. Existing
    configuration is preserved verbatim. Only package-manager commands use sudo.
    """
    if platform.system() != "Linux" and not dry_run:
        print_status("ERROR: robot audio setup requires Linux.")
        return False

    target_home = Path.home()
    owner = None
    sudo_user = os.environ.get("SUDO_USER")
    if hasattr(os, "geteuid") and os.geteuid() == 0 and sudo_user and sudo_user != "root":
        # Kiosk setup delegates privileged post-install work to us. Configuration
        # and state still belong to the account that will run the audio service.
        import pwd

        try:
            account = pwd.getpwnam(sudo_user)
        except KeyError:
            print_status(f"ERROR: cannot resolve the invoking robot user {sudo_user!r}.")
            return False
        target_home = Path(account.pw_dir)
        owner = (account.pw_uid, account.pw_gid)

    missing = []
    if shutil.which("aplay") is None or shutil.which("arecord") is None:
        missing.append("alsa-utils")
    if shutil.which("espeak-ng") is None:
        missing.append("espeak-ng")
    if missing:
        if not dry_run and shutil.which("apt-get") is None:
            print_status("ERROR: install alsa-utils and espeak-ng using this Linux distribution's package manager.")
            return False
        use_sudo = hasattr(os, "geteuid") and os.geteuid() != 0
        if use_sudo and not dry_run and shutil.which("sudo") is None:
            print_status("ERROR: sudo is required to install robot audio packages.")
            return False
        prefix = ["sudo"] if use_sudo else []
        commands = [prefix + ["apt-get", "update"],
                    prefix + ["apt-get", "install", "-y", "--no-install-recommends", *missing]]
        for command in commands:
            print_status(("DRY RUN: " if dry_run else "Installing audio prerequisites: ") + " ".join(command))
            if not dry_run:
                try:
                    subprocess.run(command, check=True)
                except (OSError, subprocess.CalledProcessError) as exc:
                    print_status(f"ERROR: robot audio package installation failed: {exc}")
                    return False
        if not dry_run and any(shutil.which(name) is None for name in ("aplay", "arecord", "espeak-ng")):
            print_status("ERROR: audio utilities are still unavailable after installation.")
            return False
    else:
        print_status("Audio prerequisites already available: alsa-utils and espeak-ng.")

    config_path = target_home / ".config/sourccey/audio-service.json"
    state_root = target_home / ".local/state/sourccey/audio"
    if config_path.exists() or config_path.is_symlink():
        print_status(f"Preserving existing audio configuration: {config_path}")
    elif dry_run:
        print_status(f"DRY RUN: create disabled audio configuration at {config_path}")
        print_status(f"DRY RUN: create private audio state directory at {state_root}")
    else:
        config = {
            "enabled": False,
            "bind_host": "127.0.0.1",
            "port": 5557,
            "session_id": uuid.uuid4().hex,
            "robot_id": "sourccey",
            "profile_id": "sourccey-audio-v3",
            "text_to_speech_speakers": ["speaker"],
            "max_duration_ms": 15000,
            "max_recording_ms": 10000,
            "queue_size": 4,
            "ledger_path": str(state_root / "requests.sqlite"),
            "local_audio": {
                "playback_allowed": False,
                "microphone_allowed": False,
                "speaker_devices": {"speaker": "default"},
                "microphone_devices": {"microphone": "default"},
                "playback_files": {},
                "tts_voice": "en-us",
                "recording_root": str(state_root),
            },
        }
        try:
            for directory in (config_path.parent, state_root):
                missing = []
                parent = directory
                while parent != target_home and not parent.exists():
                    missing.append(parent)
                    parent = parent.parent
                directory.mkdir(parents=True, exist_ok=True, mode=0o700)
                if owner:
                    for created in reversed(missing):
                        os.chown(created, *owner)
            if config_path.parent.is_symlink() or state_root.is_symlink():
                raise ValueError("Audio configuration/state directories cannot be symlinks")
            state_root.chmod(0o700)
            if owner:
                os.chown(state_root, *owner)
            # Reserve the file exclusively with private permissions before writing.
            fd = os.open(config_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(fd, "w", encoding="utf-8") as output:
                output.write(json.dumps(config, indent=2) + "\n")
            if owner:
                os.chown(config_path, *owner)
        except (OSError, ValueError) as exc:
            print_status(f"ERROR: could not create audio configuration: {exc}")
            return False
        print_status(f"Created disabled audio configuration: {config_path}")

    print_status("Audio setup complete. Select the speaker/microphone devices before enabling audio.")
    print_status(f"Start explicitly with: sourccey-audio --config {config_path}")
    print_status("Audio service, playback, and microphone remain unchanged; setup does not start them.")
    return True
