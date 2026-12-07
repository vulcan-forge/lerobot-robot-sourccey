"""Robot audio prerequisites. Stdlib only so the source bootstrap can load it."""

from __future__ import annotations

import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import time
from typing import Callable
import uuid


DEFAULT_PLAYBACK_VOLUME = 100


def _audio_binary(name):
    path = shutil.which(name)
    if path or name != "alsactl":
        return path
    return shutil.which("/usr/sbin/alsactl") or shutil.which("/sbin/alsactl")


def _set_session_output_volume(target_home, owner, print_status):
    """Prepare WirePlumber defaults and update an existing user playback sink."""
    wpctl = shutil.which("wpctl")
    if not wpctl:
        return True  # Direct ALSA playback does not require a desktop audio server.
    uid = owner[0] if owner else os.getuid()
    env = os.environ.copy()
    env["XDG_RUNTIME_DIR"] = f"/run/user/{uid}"
    options = dict(capture_output=True, text=True, timeout=10, env=env)
    if owner:
        options.update(user=owner[0], group=owner[1], extra_groups=[])
    try:
        settings = subprocess.run([wpctl, "settings", "device.routes.default-sink-volume"], **options)
        supports_defaults = settings.returncode == 0
        if not supports_defaults and (wireplumber := shutil.which("wireplumber")):
            # A headless install may not have a running user audio session yet.
            version = subprocess.run([wireplumber, "--version"], **options)
            match = re.search(r"\b(\d+)\.(\d+)(?:\.\d+)?\b", version.stdout + "\n" + version.stderr)
            supports_defaults = version.returncode == 0 and match is not None and tuple(map(int, match.groups())) >= (0, 5)
        if supports_defaults:
            path = target_home / ".config/wireplumber/wireplumber.conf.d/60-sourccey-playback-volume.conf"
            missing = []
            parent = path.parent
            while parent != target_home and not parent.exists():
                missing.append(parent)
                parent = parent.parent
            if path.is_symlink() or any(parent.is_symlink() for parent in path.parents if parent != target_home):
                raise ValueError("WirePlumber configuration cannot use symlinks")
            path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
            if owner:
                for directory in reversed(missing):
                    os.chown(directory, *owner)
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(fd, "w") as output:
                output.write("# Managed by sourccey-setup: playback only.\nwireplumber.settings = {\n  device.routes.default-sink-volume = 1.0\n}\n")
            if owner:
                os.chown(path, *owner)
            print_status("WirePlumber default speaker output set to 100%.")
        probe = subprocess.run([wpctl, "get-volume", "@DEFAULT_AUDIO_SINK@"], **options)
        if probe.returncode:
            print_status("No active desktop audio sink; ALSA volume and saved defaults will apply when available.")
            return True
        for args in (["set-volume", "--limit", "1.0", "@DEFAULT_AUDIO_SINK@", "1.0"],
                     ["set-mute", "@DEFAULT_AUDIO_SINK@", "0"]):
            subprocess.run([wpctl, *args], check=True, **options)
        # Save the default in an already-running 0.5+ session as well.
        if settings.returncode == 0:
            key = "device.routes.default-sink-volume"
            # On older wpctl versions, combining set+save can save the previous
            # value. Set, wait for the daemon, then save and verify separately.
            for arguments, field in ((["settings", key, "1.0"], "Value"),
                                     (["settings", "--save", key], "Saved")):
                subprocess.run([wpctl, *arguments], check=True, **options)
                for _ in range(20):
                    observed = subprocess.run([wpctl, "settings", key], **options)
                    value = re.search(rf"\b{field}:\s*([0-9.]+)", observed.stdout)
                    if observed.returncode == 0 and value and float(value.group(1)) == 1.0:
                        break
                    time.sleep(0.1)
                else:
                    raise ValueError(f"WirePlumber did not confirm 100% output default ({field})")
        print_status("Active desktop speaker output is 100% and unmuted.")
        return True
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        print_status(f"ERROR: could not configure desktop speaker volume: {exc}")
        return False


def set_robot_playback_volume(*, print_status, dry_run=False, target_home=None, owner=None):
    """Set output mixers to 100%; never touch microphone or sidetone controls."""
    if dry_run:
        print_status("DRY RUN: set speaker playback volume to 100%, unmute output, and save ALSA state.")
        print_status("DRY RUN: set WirePlumber speaker defaults to 100% when available; leave microphone controls unchanged.")
        return True
    aplay, amixer, alsactl = (_audio_binary(name) for name in ("aplay", "amixer", "alsactl"))
    if not all((aplay, amixer, alsactl)):
        print_status("ERROR: alsa-utils is required to configure and save speaker volume.")
        return False
    target_home = Path(target_home) if target_home is not None else Path.home()
    if not _set_session_output_volume(target_home, owner, print_status):
        return False
    try:
        result = subprocess.run([aplay, "-l"], capture_output=True, text=True, timeout=10)
        cards = list(dict.fromkeys(re.findall(r"^card \d+: ([A-Za-z0-9_][A-Za-z0-9_-]*) \[", result.stdout, re.MULTILINE)))
        if not cards:
            print_status("No ALSA playback card detected; connect the speaker and rerun audio setup to set its hardware volume.")
            return True
        configured = 0
        for card in cards:
            controls = subprocess.run([amixer, "-c", card, "controls"], check=True, capture_output=True, text=True, timeout=10)
            selected = []
            for line in controls.stdout.splitlines():
                match = re.fullmatch(r"numid=(\d+),iface=MIXER,name='(.*)'", line)
                if not match:
                    continue
                number, name = match.groups()
                if re.search(r"\b(mic|microphone|capture|input|boost|loopback|sidetone)\b", name, re.I):
                    continue
                if not re.match(r"^(Master|PCM|Speaker|Headphone|Headset|Front|Digital|Line Out)\b", name, re.I):
                    continue
                if name.endswith(" Playback Volume"):
                    selected.append((number, f"{DEFAULT_PLAYBACK_VOLUME}%"))
                elif name.endswith(" Playback Switch"):
                    selected.append((number, "on"))
            if not selected:
                continue
            prefix = [] if os.geteuid() == 0 else ["sudo"]
            if prefix and not shutil.which("sudo"):
                raise ValueError("sudo is required to persist speaker mixer state")
            for number, value in selected:
                subprocess.run([amixer, "-c", card, "cset", f"numid={number}", value], check=True, capture_output=True, text=True, timeout=10)
            subprocess.run([*prefix, alsactl, "store", card], check=True, capture_output=True, text=True, timeout=15)
            configured += 1
            print_status(f"Speaker output on ALSA card {card}: 100%, unmuted, and saved.")
        if not configured:
            print_status("Playback cards have no supported output-volume controls; no hardware mixer was changed.")
        return True
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        print_status(f"ERROR: could not configure or persist speaker volume: {exc}")
        return False


def configure_robot_audio(*, print_status: Callable[[str], None], dry_run: bool = False) -> bool:
    """Install Debian audio utilities and create a disabled per-user configuration.

    Preserve existing service configuration. Set playback mixers/defaults to
    100% without playing sound, recording, or changing microphone controls.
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
    if any(_audio_binary(name) is None for name in ("aplay", "arecord", "amixer", "alsactl")):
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
        if not dry_run and any(_audio_binary(name) is None for name in ("aplay", "arecord", "amixer", "alsactl", "espeak-ng")):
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
            "max_duration_ms": 60000,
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
                "tts_words_per_minute": 115,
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

    if not set_robot_playback_volume(print_status=print_status, dry_run=dry_run, target_home=target_home, owner=owner):
        return False
    print_status("Audio setup complete. Speaker volume defaults to 100%. Select devices before enabling audio.")
    print_status(f"Start explicitly with: sourccey-audio --config {config_path}")
    print_status("Audio enable switches remain unchanged; setup does not start playback or recording.")
    return True
