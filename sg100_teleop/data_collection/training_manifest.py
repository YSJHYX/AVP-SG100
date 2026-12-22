"""External training importer interface: emit one JSON object per curated episode."""
import argparse
import json
from pathlib import Path

import numpy as np

from .vla_curated_validator import validate_curated_episode


def episode_manifest(directory: Path, horizon: int) -> dict:
    if horizon < 1:
        raise ValueError("action horizon must be positive")
    metadata = json.loads((directory / "metadata.json").read_text())
    report = json.loads((directory / "cleaning_report.json").read_text())
    with np.load(directory / "trajectory.npz", allow_pickle=False) as trajectory:
        validation = validate_curated_episode(metadata, trajectory, media_root=directory / "media")
    if validation.errors:
        raise ValueError(", ".join(validation.errors))
    offsets = metadata["segment_offsets"]
    eligible = (metadata["training_ready"] is True and metadata["hardware_execution"] is True
                and report.get("training_blockers") == [])
    # Half-open ranges of eligible starting rows. Never pad across segments.
    ranges = [[a, b - horizon + 1] for a, b in zip(offsets, offsets[1:]) if b - a >= horizon]
    return {"episode_id": metadata["episode_id"], "curated_dir": str(directory.resolve()),
            "episode_source": metadata.get("episode_source", "unknown"), "training_ready": eligible,
            "action_horizon": horizon, "window_start_ranges": ranges if eligible else [],
            "label_contract": metadata.get("label_contract", "unspecified"),
            "expert_action_mask_key": metadata.get("expert_action_mask_key"),
            "requires_mask_aware_loader": metadata.get("requires_mask_aware_loader", False)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path)
    parser.add_argument("--horizon", required=True, type=int)
    args = parser.parse_args()
    for episode in args.episodes:
        print(json.dumps(episode_manifest(episode, args.horizon), ensure_ascii=False))
