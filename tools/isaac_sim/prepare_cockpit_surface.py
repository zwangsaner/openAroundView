"""Prepare the GPU bowl for an Isaac Sim capture using the AVM asset generator."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from avm.prepare_surface import main


if __name__ == "__main__":
    main()
