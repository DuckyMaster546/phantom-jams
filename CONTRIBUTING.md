# Contributing

Contributions, bug reports, and replication checks are welcome.

## Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pytest -q
```

## Standards for Pull Requests

1. **Feature branches & focused commits:** Open PRs from a feature branch using conventional commit prefixes (`feat:`, `fix:`, `docs:`, `test:`, `refactor:`).
2. **Reproducibility & statistical rigor:** Any new simulation benchmark must use paired random seeds, report 95% Student-*t* confidence intervals via `bench_stats.py`, verify **0 collisions**, and never overwrite earlier milestone outputs in `results/`.
3. **Report negative results honestly:** Do not cherry-pick seeds or omit configurations where a controller underperforms all-human traffic.
4. **Tests & paper number verification:** Keep the full `pytest` suite green, including `scripts/check_paper_numbers.py` whenever `paper/phantom_jams.tex` or `RESULTS.md` is updated.
