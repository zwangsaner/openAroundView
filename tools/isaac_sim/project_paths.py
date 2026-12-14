from pathlib import Path

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
DEMO_RESOURCES = REPOSITORY_ROOT / "demos/cockpit"
DEMO_CALIBRATION = DEMO_RESOURCES / "captures/tokyo-street/calibration.json"
DEMO_SURFACE = DEMO_RESOURCES / "surface_maps/tokyo-street.bin.z"
