"""Join a local vla_data LeRobot export to its episode sources without touching training data."""
import argparse
import json
from pathlib import Path


def episode_sources(export_root):
    seen = set()
    for line in (Path(export_root) / "export_provenance.jsonl").read_text().splitlines():
        run = json.loads(line)
        metadata = json.loads((Path(run["curated_path"]) / "metadata.json").read_text())
        source = metadata.get("episode_source", "unknown")
        key = (run["split"], run["lerobot_episode_index"])
        if (source not in ("clean_demo", "online_takeover", "reconstructed_recovery", "unknown")
                or metadata["episode_id"] != run["source_episode_id"] or key in seen):
            raise ValueError("ambiguous episode provenance")
        first, stop = run["source_curated_start"], run["source_curated_end"] + 1
        offsets = metadata["segment_offsets"]
        if not any(a <= first < stop <= b for a, b in zip(offsets, offsets[1:])):
            raise ValueError("export crosses curated segment")
        seen.add(key)
        yield {"split": key[0], "episode_index": key[1], "episode_source": source,
               "source_episode": metadata["episode_id"], "source_rows": [first, stop]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export_root", type=Path)
    for row in episode_sources(parser.parse_args().export_root):
        print(json.dumps(row))
