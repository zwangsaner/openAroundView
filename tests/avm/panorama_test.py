"""Exercise both wall profiles on a synthetic rig without a running simulator."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def main(exporter):
    try:
        import numpy as np
        from tools.avm.prepare_surface import sampling_map
        from tools.avm.surface_assets import CAMERA_ORDER, export_bowl
    except ModuleNotFoundError as exc:
        if exc.name not in ("cv2", "numpy", "PIL"):
            raise
        print(f"Offline projection tools require {exc.name}")
        return 77

    rig = json.loads((ROOT / "simulation/isaac/quad-1080p/calibration.json").read_text())
    cameras = {name: rig["cameras"][name] for name in CAMERA_ORDER}
    with TemporaryDirectory() as directory:
        work = Path(directory)
        calibration = work / "calibration.json"
        for profile in ("raised", "extended"):
            if profile == "extended":
                # Preserve the uncropped vertical extent of the original 4:3 rig.
                for camera in cameras.values():
                    camera["intrinsics"][1] *= .75
            calibration.write_text(json.dumps(rig))
            base = export_bowl(exporter, calibration, profile, work)
            result = export_bowl(exporter, calibration, "panorama", work)
            np.testing.assert_array_equal(result.vertices, base.vertices)
            rows = np.linspace(0, len(result.vertices) - 1, len(result.atlas))
            floor = rows <= result.first_wall_ring
            np.testing.assert_array_equal(result.atlas[floor], base.atlas[floor])
            maps, _ = sampling_map(result, cameras, None, None)
            covered = np.any(maps[..., 2] != 0, axis=0)
            if not covered[~floor].all():
                raise AssertionError(f"Unmapped {profile} wall samples")
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1])))
