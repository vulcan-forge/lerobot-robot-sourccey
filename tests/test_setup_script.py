from pathlib import Path
import subprocess
import sys
import tomllib


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SETUP_SCRIPT = PROJECT_ROOT / "setup" / "setup.py"


def test_packaged_setup_entry_point() -> None:
    project = tomllib.loads((PROJECT_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert project["project"]["scripts"]["sourccey-setup"] == "lerobot_robot_sourccey.setup:main"


def run_setup(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SETUP_SCRIPT), *args],
        cwd=PROJECT_ROOT,
        capture_output=True,
        text=True,
    )


def test_desktop_setup_dry_run_uses_desktop_profile() -> None:
    result = run_setup("desktop", "--dry-run")
    assert result.returncode == 0, result.stderr
    assert ".[desktop]" in result.stdout
    assert "Desktop setup complete" in result.stdout
    assert "apt-get" not in result.stdout
    assert "audio-service.json" not in result.stdout


def test_robot_setup_dry_run_does_not_write_battery_by_default() -> None:
    result = run_setup("robot", "--dry-run")
    assert result.returncode == 0, result.stderr
    assert ".[robot]" in result.stdout
    assert "setup-4s-lifepo4" not in result.stdout
    assert "--profile df" not in result.stdout
    assert "--profile bq" not in result.stdout


def test_robot_setup_requires_explicit_flash_profile() -> None:
    result = run_setup("robot", "--dry-run", "--flash-battery", "bq")
    assert result.returncode == 0, result.stderr
    assert "flash_bq34z100 --profile bq" in result.stdout


def test_battery_write_modes_are_mutually_exclusive() -> None:
    result = run_setup(
        "robot",
        "--dry-run",
        "--configure-battery",
        "--flash-battery",
        "df",
    )
    assert result.returncode != 0
    assert "not allowed with argument" in result.stderr


def test_robot_audio_only_preview_skips_environment_and_hardware_setup() -> None:
    result = run_setup("robot", "--audio-only", "--dry-run")
    assert result.returncode == 0, result.stderr
    assert "audio-service.json" in result.stdout
    assert "100%" in result.stdout
    assert "uv pip install" not in result.stdout
    assert "udev rules" not in result.stdout
    assert "Checking battery" not in result.stdout


def test_robot_skip_audio_omits_audio_configuration() -> None:
    result = run_setup("robot", "--skip-audio", "--dry-run")
    assert result.returncode == 0, result.stderr
    assert "audio-service.json" not in result.stdout
    assert "apt-get" not in result.stdout


def test_audio_only_cannot_hide_explicit_battery_write() -> None:
    result = run_setup("robot", "--audio-only", "--flash-battery", "bq", "--dry-run")
    assert result.returncode != 0
    assert "cannot be combined with battery writes" in result.stderr


def test_audio_only_is_robot_specific() -> None:
    result = run_setup("desktop", "--audio-only", "--dry-run")
    assert result.returncode != 0
    assert "requires the robot profile" in result.stderr
