"""System/mixer commands are mocked; no installation, playback or recording occurs."""

from pathlib import Path
import stat
import subprocess
from types import SimpleNamespace

import pytest

from lerobot_robot_sourccey import setup as installed_setup
from lerobot_robot_sourccey import setup_audio
from lerobot_robot_sourccey.robots.sourccey.modules.events.service import load_config


@pytest.fixture
def audio_home(tmp_path, monkeypatch):
    monkeypatch.setattr(Path, "home", lambda: tmp_path)
    monkeypatch.setattr(setup_audio.platform, "system", lambda: "Linux")
    monkeypatch.setattr(setup_audio.os, "geteuid", lambda: 1000)
    monkeypatch.setattr(setup_audio.shutil, "which", lambda name: "/usr/bin/" + name)
    monkeypatch.setattr(setup_audio.subprocess, "run", lambda *_a, **_k: pytest.fail("unexpected subprocess"))
    monkeypatch.setattr(setup_audio, "set_robot_playback_volume", lambda **_: True)
    return tmp_path


def test_existing_utilities_generate_private_disabled_valid_configuration(audio_home):
    assert setup_audio.configure_robot_audio(print_status=lambda _: None)
    path = audio_home / ".config/sourccey/audio-service.json"
    config, port = load_config(path)
    assert port == 5557
    assert not config.enabled
    assert not config.local_audio.playback_allowed
    assert not config.local_audio.microphone_allowed
    assert config.local_audio.recording_root == str(audio_home / ".local/state/sourccey/audio")
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    assert stat.S_IMODE(Path(config.local_audio.recording_root).stat().st_mode) == 0o700


def test_existing_configuration_is_preserved_verbatim(audio_home):
    path = audio_home / ".config/sourccey/audio-service.json"
    path.parent.mkdir(parents=True)
    original = '{"enabled": true, "speaker": "custom device"}\n'
    path.write_text(original)
    assert setup_audio.configure_robot_audio(print_status=lambda _: None)
    assert path.read_text() == original


def test_dry_run_never_installs_or_creates_files(audio_home, monkeypatch):
    monkeypatch.setattr(setup_audio.shutil, "which", lambda _: None)
    messages = []
    assert setup_audio.configure_robot_audio(print_status=messages.append, dry_run=True)
    assert any("apt-get install -y --no-install-recommends alsa-utils espeak-ng" in message for message in messages)
    assert not list(audio_home.iterdir())


def test_missing_utilities_install_before_config_creation(audio_home, monkeypatch):
    available = {"sudo", "apt-get"}
    monkeypatch.setattr(setup_audio.shutil, "which", lambda name: "/usr/bin/" + name if name in available else None)
    commands = []

    def run(command, **kwargs):
        commands.append(command)
        assert not (audio_home / ".config/sourccey/audio-service.json").exists()
        if "install" in command:
            available.update({"aplay", "arecord", "amixer", "alsactl", "espeak-ng"})

    monkeypatch.setattr(setup_audio.subprocess, "run", run)
    assert setup_audio.configure_robot_audio(print_status=lambda _: None)
    assert commands == [["sudo", "apt-get", "update"],
                        ["sudo", "apt-get", "install", "-y", "--no-install-recommends", "alsa-utils", "espeak-ng"]]


@pytest.mark.parametrize("missing", ["apt-get", "sudo"])
def test_missing_system_installer_fails_without_writing_configuration(audio_home, monkeypatch, missing):
    available = {"sudo", "apt-get"} - {missing}
    monkeypatch.setattr(setup_audio.shutil, "which", lambda name: "/usr/bin/" + name if name in available else None)
    assert not setup_audio.configure_robot_audio(print_status=lambda _: None)
    assert not list(audio_home.iterdir())


def test_failed_package_install_does_not_claim_success(audio_home, monkeypatch):
    monkeypatch.setattr(setup_audio.shutil, "which", lambda name: None if name == "espeak-ng" else "/usr/bin/" + name)

    def fail(command, **kwargs):
        raise subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(setup_audio.subprocess, "run", fail)
    assert not setup_audio.configure_robot_audio(print_status=lambda _: None)
    assert not list(audio_home.iterdir())


def test_missing_binary_after_package_install_fails(audio_home, monkeypatch):
    monkeypatch.setattr(setup_audio.shutil, "which", lambda name: None if name == "espeak-ng" else "/usr/bin/" + name)
    monkeypatch.setattr(setup_audio.subprocess, "run", lambda *_a, **_k: None)
    assert not setup_audio.configure_robot_audio(print_status=lambda _: None)
    assert not list(audio_home.iterdir())


def test_installed_audio_only_runs_same_helper_without_udev_or_battery(audio_home, monkeypatch):
    monkeypatch.setattr(installed_setup, "_install_udev_rules", lambda **_: pytest.fail("udev must not run"))
    monkeypatch.setattr(installed_setup, "_verify_battery", lambda **_: pytest.fail("battery must not run"))
    args = installed_setup.build_parser().parse_args(["robot", "--audio-only"])
    assert installed_setup._run_installed(args) == 0
    assert (audio_home / ".config/sourccey/audio-service.json").is_file()


def test_installed_desktop_setup_never_prepares_audio(audio_home, monkeypatch):
    monkeypatch.setattr(installed_setup, "configure_robot_audio", lambda **_: pytest.fail("desktop must not install robot audio"))
    assert installed_setup._run_installed(installed_setup.build_parser().parse_args(["desktop"])) == 0
    assert not list(audio_home.iterdir())


def test_audio_only_setup_applies_the_shared_playback_default(audio_home, monkeypatch):
    calls = []
    monkeypatch.setattr(setup_audio, "set_robot_playback_volume", lambda **kwargs: calls.append(kwargs) or True)
    assert installed_setup._run_installed(installed_setup.build_parser().parse_args(["robot", "--audio-only"])) == 0
    assert len(calls) == 1
    assert calls[0]["target_home"] == audio_home
    assert not calls[0]["dry_run"]


def test_sudo_kiosk_setup_creates_configuration_for_robot_user(audio_home, monkeypatch):
    import pwd

    robot_home = audio_home / "robot"
    robot_home.mkdir()
    monkeypatch.setattr(setup_audio.os, "geteuid", lambda: 0)
    monkeypatch.setenv("SUDO_USER", "robot")
    monkeypatch.setattr(pwd, "getpwnam", lambda _: SimpleNamespace(pw_dir=str(robot_home), pw_uid=1234, pw_gid=1234))
    ownership = []
    monkeypatch.setattr(setup_audio.os, "chown", lambda path, uid, gid: ownership.append((Path(path), uid, gid)))
    assert setup_audio.configure_robot_audio(print_status=lambda _: None)
    path = robot_home / ".config/sourccey/audio-service.json"
    assert path.is_file()
    assert (path, 1234, 1234) in ownership
    assert (robot_home / ".local/state/sourccey/audio", 1234, 1234) in ownership
    assert (robot_home / ".config", 1234, 1234) in ownership
    assert not (audio_home / ".config").exists()


def test_editable_entry_point_never_bootstraps_another_environment(audio_home, monkeypatch):
    monkeypatch.setattr("sys.argv", ["sourccey-setup", "robot", "--audio-only"])
    assert installed_setup.main() == 0
    assert (audio_home / ".config/sourccey/audio-service.json").is_file()
