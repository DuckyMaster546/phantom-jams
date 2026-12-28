"""Download the NGSIM US-101 vehicle trajectories from data.transportation.gov.

Source
------
U.S. DOT / FHWA, "Next Generation Simulation (NGSIM) Vehicle Trajectories and
Supporting Data", Socrata dataset ``8ect-6jqj`` on data.transportation.gov.
License listed on the dataset page: Creative Commons Attribution-ShareAlike
3.0 Unported (CC BY-SA 3.0). Recommended citation from the dataset metadata:
"U.S. Department of Transportation Federal Highway Administration. (2016).
Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data.
[Dataset]. Provided by ITS DataHub through Data.transportation.gov."
DOI: 10.21949/1504477.

Only rows with ``location = 'us-101'`` (southbound US-101, Los Angeles,
June 15, 2005) are requested. The file is written to
``data/raw/ngsim_us101.csv``, which is git-ignored. Raw trajectories are never
committed.

Usage
-----
    python phase5_trajectories/download_ngsim.py            # download if missing, then verify
    python phase5_trajectories/download_ngsim.py --verify   # verify the local file only
    python phase5_trajectories/download_ngsim.py --force    # download again, then verify
    python phase5_trajectories/download_ngsim.py --record   # download and rewrite checksums.json

Verification compares the SHA-256 of the file and its row count with
``phase5_trajectories/checksums.json``. A mismatch exits with status 1.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import sys
import urllib.parse
import urllib.request
from pathlib import Path

DATASET_ID = "8ect-6jqj"
DATASET_NAME = "Next Generation Simulation (NGSIM) Vehicle Trajectories and Supporting Data"
BASE_URL = f"https://data.transportation.gov/resource/{DATASET_ID}.csv"
LOCATION = "us-101"
QUERY = {"$where": f"location='{LOCATION}'", "$limit": "10000000", "$order": ":id"}

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUT = REPO_ROOT / "data" / "raw" / "ngsim_us101.csv"
CHECKSUMS_PATH = Path(__file__).resolve().parent / "checksums.json"


def download_url() -> str:
    return BASE_URL + "?" + urllib.parse.urlencode(QUERY)


def sha256_file(path: Path, chunk_size: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(chunk_size), b""):
            h.update(chunk)
    return h.hexdigest()


def count_rows(path: Path) -> int:
    """Number of data rows (excluding the header), using the CSV parser."""
    with open(path, newline="") as fh:
        reader = csv.reader(fh)
        next(reader, None)
        return sum(1 for _ in reader)


def download(out: Path, timeout: float = 1800.0) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(out.suffix + ".part")
    req = urllib.request.Request(download_url(), headers={"User-Agent": "phantom-jams-405"})
    with urllib.request.urlopen(req, timeout=timeout) as resp, open(tmp, "wb") as fh:
        while True:
            chunk = resp.read(1 << 20)
            if not chunk:
                break
            fh.write(chunk)
    tmp.replace(out)


def load_expected(path: Path = CHECKSUMS_PATH) -> dict:
    with open(path) as fh:
        return json.load(fh)["ngsim_us101"]


def verify(path: Path, expected: dict) -> tuple[bool, dict]:
    actual = {
        "sha256": sha256_file(path),
        "bytes": path.stat().st_size,
        "rows": count_rows(path),
    }
    ok = actual["sha256"] == expected["sha256"] and actual["rows"] == expected["rows"]
    return ok, actual


def record(path: Path) -> dict:
    """Compute checksum metadata for a downloaded file (used with --record)."""
    import pandas as pd

    df = pd.read_csv(path)
    dedup = df.drop_duplicates()
    clock = dedup["global_time"] - 100 * dedup["frame_id"]
    periods = []
    for value, grp in dedup.groupby(clock):
        periods.append(
            {
                "frame_clock_origin_ms": int(value),
                "rows": int(len(grp)),
                "vehicle_ids": int(grp["vehicle_id"].nunique()),
            }
        )
    return {
        "dataset_id": DATASET_ID,
        "dataset_name": DATASET_NAME,
        "download_url": download_url(),
        "location_filter": LOCATION,
        "locations_in_file": sorted(df["location"].astype(str).unique()),
        "file": "data/raw/ngsim_us101.csv",
        "sha256": sha256_file(path),
        "bytes": int(path.stat().st_size),
        "rows": int(len(df)),
        "exact_duplicate_rows": int(len(df) - len(dedup)),
        "rows_after_dropping_exact_duplicates": int(len(dedup)),
        "unique_vehicle_ids": int(dedup["vehicle_id"].nunique()),
        "recording_periods": periods,
        "license": "CC BY-SA 3.0 (as listed on the data.transportation.gov dataset page)",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--verify", action="store_true", help="verify the local file only")
    parser.add_argument("--force", action="store_true", help="download again even if present")
    parser.add_argument("--record", action="store_true", help="rewrite checksums.json from the file")
    args = parser.parse_args(argv)

    if args.record:
        if not args.out.exists() or args.force:
            print(f"Downloading {download_url()}")
            download(args.out)
        meta = record(args.out)
        existing = {}
        if CHECKSUMS_PATH.exists():
            existing = json.loads(CHECKSUMS_PATH.read_text())
        existing["ngsim_us101"] = meta
        CHECKSUMS_PATH.write_text(json.dumps(existing, indent=2) + "\n")
        print(json.dumps(meta, indent=2))
        return 0

    if not args.verify and (args.force or not args.out.exists()):
        print(f"Downloading {download_url()}")
        download(args.out)

    if not args.out.exists():
        print(f"Missing {args.out}. Run without --verify to download it.", file=sys.stderr)
        return 1

    expected = load_expected()
    ok, actual = verify(args.out, expected)
    print(f"file:     {args.out}")
    print(f"sha256:   {actual['sha256']} (expected {expected['sha256']})")
    print(f"rows:     {actual['rows']} (expected {expected['rows']})")
    print(f"bytes:    {actual['bytes']}")
    if ok:
        print("checksum OK")
        return 0
    print("checksum MISMATCH", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
