#!/usr/bin/env python3
"""Pack the simulation output into one self-contained offline HTML viewer."""
import argparse
import base64
import gzip
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("run", type=Path, help="Directory with replay.json")
args = parser.parse_args()
template = (Path(__file__).parent / "viewer.html").read_text(encoding="utf-8")
data = base64.b64encode(gzip.compress((args.run / "replay.json").read_bytes(), mtime=0)).decode()
out = args.run / "index.html"
out.write_text(template.replace("__REPLAY_DATA__", data), encoding="utf-8")
print(f"Interactive viewer: {out.resolve()} ({out.stat().st_size / 1024**2:.1f} MiB)")
