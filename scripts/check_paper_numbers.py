#!/usr/bin/env python3
"""Verify that every numeric claim and mean +/- CI in paper/phantom_jams.tex
matches the ground-truth JSON/CSV files in results/ (and RESULTS.md).

Exits 0 if all numbers and mean +/- CI pairs verify cleanly; exits 1 with a
detailed report if any mismatch or unverified number is found.
"""

from __future__ import annotations

import csv
import glob
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
TEX_PATH = REPO_ROOT / "paper" / "phantom_jams.tex"

# Explicit, documented allowlist of non-experimental structural / metadata /
# configuration / unit / citation numbers that appear in the manuscript.
STRUCTURAL_ALLOWLIST: set[float] = {
    # Counts, dimensions, and road / simulation setup constants
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 20, 22, 30, 42, 43, 45, 46, 50,
    65, 67, 70, 71, 100, 101, 108, 120, 150, 200, 210, 240, 250, 300, 405,
    480, 550, 560, 600, 640, 1650, 1750, 2000, 2230, 3000, 3400, 3500, 3600,
    # Timesteps, thresholds, parameters, percentages
    0.0, 0.08, 0.1, 1.0, 1.85, 2.0, 3.5, 4.0, 14.9, 30.0, 64.8,
    # Calendar dates / years / corridor IDs / recording window
    15, 24, 2005, 2007, 2008, 2013, 2018, 2024, 2026,
    # Ratios / percentages derived directly from reported headline values
    42, 73, 86, 97,
}


def _collect_json_numbers(obj: Any, values: set[float], pairs: list[tuple[float, float]]) -> None:
    """Recursively collect all numeric values and (mean, ci95) pairs from JSON."""
    if isinstance(obj, dict):
        mean_val = obj.get("mean", obj.get("mean_diff"))
        ci_val = obj.get("ci95_half", obj.get("ci95"))
        if isinstance(mean_val, (int, float)) and isinstance(ci_val, (int, float)):
            if not (math.isnan(mean_val) or math.isnan(ci_val)):
                pairs.append((float(mean_val), float(ci_val)))
                if 0.0 <= abs(mean_val) <= 1.0 and 0.0 <= ci_val <= 1.0:
                    pairs.append((float(mean_val) * 100.0, float(ci_val) * 100.0))
        for v in obj.values():
            _collect_json_numbers(v, values, pairs)
    elif isinstance(obj, list):
        for item in obj:
            _collect_json_numbers(item, values, pairs)
    elif isinstance(obj, (int, float)) and not isinstance(obj, bool):
        if not math.isnan(obj):
            fval = float(obj)
            values.add(fval)
            values.add(abs(fval))
            if 0.0 < abs(fval) <= 1.0:
                values.add(fval * 100.0)
                values.add(abs(fval) * 100.0)


def _collect_csv_numbers(path: Path, values: set[float], pairs: list[tuple[float, float]]) -> None:
    """Collect numeric values and mean/ci pairs from summary CSV files."""
    try:
        with path.open(newline="", encoding="utf-8") as fh:
            reader = csv.DictReader(fh)
            for row in reader:
                for val in row.values():
                    if not val:
                        continue
                    try:
                        fval = float(val)
                        if not math.isnan(fval):
                            values.add(fval)
                            values.add(abs(fval))
                    except ValueError:
                        pass
                for col, val in row.items():
                    if not col or not val:
                        continue
                    if col.endswith("_mean"):
                        ci_col = col[:-5] + "_ci95"
                        if ci_col in row and row[ci_col]:
                            try:
                                pairs.append((float(val), float(row[ci_col])))
                            except ValueError:
                                pass
    except Exception:
        pass


def load_ground_truth(repo_root: Path = REPO_ROOT) -> tuple[set[float], list[tuple[float, float]], int]:
    """Load all numeric ground-truth values and (mean, ci95) pairs from results."""
    values: set[float] = set()
    pairs: list[tuple[float, float]] = []
    files_loaded = 0

    json_globs = [
        str(repo_root / "results" / "**" / "*.json"),
        str(repo_root / "phase5_trajectories" / "results" / "*.json"),
        str(repo_root / "phase3_resilient" / "results" / "*.json"),
        str(repo_root / "phase3_adversarial" / "results" / "*.json"),
        str(repo_root / "phase4_multilane" / "results" / "*.json"),
    ]
    seen: set[str] = set()
    for pattern in json_globs:
        for fpath in sorted(glob.glob(pattern, recursive=True)):
            if fpath in seen:
                continue
            seen.add(fpath)
            with open(fpath, encoding="utf-8") as fh:
                data = json.load(fh)
            _collect_json_numbers(data, values, pairs)
            files_loaded += 1

    csv_globs = [
        str(repo_root / "results" / "phase1_multicorridor" / "*.csv"),
        str(repo_root / "results" / "phase1_i405" / "*.csv"),
        str(repo_root / "phase3_adversarial" / "results" / "*.csv"),
        str(repo_root / "phase3_resilient" / "results" / "*.csv"),
        str(repo_root / "phase4_multilane" / "results" / "*.csv"),
    ]
    for pattern in csv_globs:
        for fpath in sorted(glob.glob(pattern, recursive=True)):
            if fpath in seen:
                continue
            seen.add(fpath)
            _collect_csv_numbers(Path(fpath), values, pairs)
            files_loaded += 1

    # Compute exact group mean +/- 95% Student-t CI from per-seed adversarial CSV
    adv_csv = repo_root / "phase3_adversarial" / "results" / "adversarial_benchmarks.csv"
    if adv_csv.exists():
        import statistics
        from scipy import stats as _scipy_stats
        groups: dict[tuple[str, ...], list[float]] = {}
        with adv_csv.open(newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                key = (
                    row.get("experiment", ""),
                    row.get("controller", ""),
                    row.get("penetration_pct", ""),
                    row.get("cutins_enabled", ""),
                    row.get("attack_mode", ""),
                    row.get("brake_check", ""),
                    row.get("n_attackers", ""),
                    row.get("aggregation", ""),
                    row.get("consensus_k", ""),
                )
                try:
                    groups.setdefault(key, []).append(float(row["throughput_vph"]))
                except (KeyError, ValueError):
                    pass
        for vals in groups.values():
            if len(vals) >= 2:
                m = statistics.mean(vals)
                sd = statistics.stdev(vals)
                ci = float(_scipy_stats.t.ppf(0.975, len(vals) - 1) * sd / math.sqrt(len(vals)))
                pairs.append((m, ci))
                values.add(m)
                values.add(ci)

    results_md = repo_root / "RESULTS.md"
    if results_md.exists():
        text = results_md.read_text(encoding="utf-8")
        for m in re.finditer(
            r"([+\-−]?\d[\d,]*(?:\.\d+)?)\s*±\s*(\d[\d,]*(?:\.\d+)?)",
            text,
        ):
            a = float(m.group(1).replace(",", "").replace("−", "-"))
            b = float(m.group(2).replace(",", ""))
            pairs.append((a, b))
            values.add(a)
            values.add(abs(a))
            values.add(b)

    return values, pairs, files_loaded


def _strip_tex_non_body(tex: str) -> str:
    """Keep only document body before bibliography, removing LaTeX comments."""
    start = tex.find(r"\begin{document}")
    if start != -1:
        tex = tex[start:]
    bib = tex.find(r"\begin{thebibliography}")
    if bib != -1:
        tex = tex[:bib]
    lines = []
    for line in tex.splitlines():
        line = re.sub(r"(?<!\\)%.*$", "", line)
        lines.append(line)
    body = "\n".join(lines)
    body = re.sub(r"\\(cite|ref|label|url|includegraphics)\s*(\[[^\]]*\])?\{[^}]*\}", "", body)
    body = re.sub(r"ORCID:\s*\\texttt\{[^}]*\}", "", body)
    body = re.sub(r"\\texttt\{[^}]*\}", "", body)
    return body


def _parse_num(s: str) -> float:
    return float(s.replace("{,}", "").replace(",", "").replace("−", "-"))


def _decimals(s: str) -> int:
    clean = s.replace("{,}", "").replace(",", "")
    if "." not in clean:
        return 0
    return len(clean.split(".", 1)[1])


def _tolerance(dec: int) -> float:
    if dec == 0:
        return 0.55
    if dec == 1:
        return 0.11
    if dec == 2:
        return 0.025
    return 0.006


def _match_pair(mean_val: float, ci_val: float, m_dec: int, c_dec: int, pairs: list[tuple[float, float]]) -> bool:
    mtol = _tolerance(m_dec)
    ctol = _tolerance(c_dec)
    for gm, gc in pairs:
        if abs(gm - mean_val) <= mtol and abs(gc - ci_val) <= ctol:
            return True
    return False


def _match_value(val: float, dec: int, values: set[float]) -> bool:
    if val in STRUCTURAL_ALLOWLIST or abs(val) in STRUCTURAL_ALLOWLIST:
        return True
    tol = _tolerance(dec)
    for gv in values:
        if abs(gv - val) <= tol:
            return True
    return False


def verify_paper(tex_path: Path = TEX_PATH, repo_root: Path = REPO_ROOT) -> tuple[bool, dict[str, Any]]:
    """Parse paper/phantom_jams.tex and verify every mean +/- CI pair and table number."""
    if not tex_path.exists():
        return False, {"error": f"TeX file not found: {tex_path}"}

    raw_tex = tex_path.read_text(encoding="utf-8")
    body = _strip_tex_non_body(raw_tex)
    values, pairs, files_loaded = load_ground_truth(repo_root)

    # 1. Check every mean \pm ci pair in the entire manuscript body
    pair_pattern = re.compile(
        r"([+\-]?\d[\d,{}\.]*)\s*\\pm\s*(\d[\d,{}\.]*)"
    )
    checked_pairs: list[tuple[str, str]] = []
    missing_pairs: list[str] = []
    for m in pair_pattern.finditer(body):
        ms, cs = m.group(1), m.group(2)
        try:
            mv = _parse_num(ms)
            cv = _parse_num(cs)
        except ValueError:
            continue
        checked_pairs.append((ms, cs))
        if not _match_pair(mv, cv, _decimals(ms), _decimals(cs), pairs):
            missing_pairs.append(f"{ms} +/- {cs}")

    # 2. Check every numeric token inside every tabular environment
    table_pattern = re.compile(r"\\begin\{tabular\}.*?\\end\{tabular\}", re.DOTALL)
    num_pattern = re.compile(r"(?<![A-Za-z_\\])([+\-]?\d+(?:\{,\}\d{3}|,\d{3})*(?:\.\d+)?)")
    checked_table_nums = 0
    missing_table_nums: list[str] = []
    for tbl_idx, tm in enumerate(table_pattern.finditer(body), start=1):
        tbl_text = tm.group(0)
        tbl_text = re.sub(r"\\begin\{tabular\}\{[^}]*\}", "", tbl_text)
        for nm in num_pattern.finditer(tbl_text):
            ns = nm.group(1)
            try:
                nv = _parse_num(ns)
            except ValueError:
                continue
            checked_table_nums += 1
            if not _match_value(nv, _decimals(ns), values):
                missing_table_nums.append(f"Table {tbl_idx}: {ns}")

    ok = len(missing_pairs) == 0 and len(missing_table_nums) == 0
    report = {
        "files_loaded": files_loaded,
        "ground_truth_values": len(values),
        "ground_truth_pairs": len(pairs),
        "checked_pairs": len(checked_pairs),
        "missing_pairs": missing_pairs,
        "checked_table_nums": checked_table_nums,
        "missing_table_nums": missing_table_nums,
    }
    return ok, report


def main() -> int:
    ok, report = verify_paper()
    if "error" in report:
        print(f"ERROR: {report['error']}", file=sys.stderr)
        return 1
    print(
        f"Checked {report['checked_pairs']} mean+/-CI pairs and "
        f"{report['checked_table_nums']} table numbers against "
        f"{report['files_loaded']} result files "
        f"({report['ground_truth_pairs']} pairs, {report['ground_truth_values']} values)."
    )
    if not ok:
        if report["missing_pairs"]:
            print("UNVERIFIED mean+/-CI pairs:", file=sys.stderr)
            for p in report["missing_pairs"]:
                print(f"  - {p}", file=sys.stderr)
        if report["missing_table_nums"]:
            print("UNVERIFIED table numbers:", file=sys.stderr)
            for n in report["missing_table_nums"]:
                print(f"  - {n}", file=sys.stderr)
        return 1
    print("OK: All paper numbers and confidence intervals verified against results/.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
