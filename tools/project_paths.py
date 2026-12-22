from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
FROZEN = ROOT / "baselines" / "fpga" / "V6_1_WARMUP_FROZEN"
TRAINING_BASELINE = ROOT / "training" / "baseline_from_V6_1"
NEW_EXPERIMENTS = ROOT / "training" / "new_experiments"
NEW_CHECKPOINTS = ROOT / "training" / "new_checkpoints"
