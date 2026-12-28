"""Tests for the workshop LaTeX paper, PDF page count, and number verification."""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
import zlib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
TEX_PATH = REPO_ROOT / "paper" / "phantom_jams.tex"
PDF_PATH = REPO_ROOT / "paper" / "phantom_jams.pdf"
CHECKER_SCRIPT = REPO_ROOT / "scripts" / "check_paper_numbers.py"


def _count_pdf_pages_pure_python(pdf_path: Path) -> int:
    """Count PDF pages in pure Python, including PDF 1.5 FlateDecode object streams."""
    raw = pdf_path.read_bytes()
    blobs = [raw]
    for m in re.finditer(rb"stream\r?\n(.*?)\r?\nendstream", raw, re.DOTALL):
        try:
            blobs.append(zlib.decompress(m.group(1)))
        except zlib.error:
            pass
    counts: list[int] = []
    for blob in blobs:
        for cm in re.finditer(rb"/Type\s*/Pages\b[^>]{0,200}/Count\s+(\d+)", blob):
            counts.append(int(cm.group(1)))
        for cm in re.finditer(rb"/Count\s+(\d+)[^>]{0,200}/Type\s*/Pages\b", blob):
            counts.append(int(cm.group(1)))
    if counts:
        return max(counts)
    return sum(len(re.findall(rb"/Type\s*/Page\b(?!s)", b)) for b in blobs)


def _count_pdf_pages(pdf_path: Path) -> int:
    """Count PDF pages using pdfinfo if available, else pure-Python parser."""
    if shutil.which("pdfinfo"):
        out = subprocess.check_output(["pdfinfo", str(pdf_path)], text=True)
        m = re.search(r"^Pages:\s+(\d+)", out, re.MULTILINE)
        if m:
            return int(m.group(1))
    return _count_pdf_pages_pure_python(pdf_path)


def test_paper_files_exist_and_page_count() -> None:
    assert TEX_PATH.exists(), f"Missing LaTeX source: {TEX_PATH}"
    assert PDF_PATH.exists(), f"Missing compiled PDF: {PDF_PATH}"
    pages = _count_pdf_pages(PDF_PATH)
    assert 6 <= pages <= 8, f"Expected 6-8 pages in workshop paper, got {pages}"
    assert _count_pdf_pages_pure_python(PDF_PATH) == pages


def test_paper_has_no_unverified_cite_markers() -> None:
    tex = TEX_PATH.read_text(encoding="utf-8")
    assert "[CITE?]" not in tex, "Paper still contains [CITE?] placeholder(s)"


def test_check_paper_numbers_script_passes() -> None:
    assert CHECKER_SCRIPT.exists(), f"Missing checker script: {CHECKER_SCRIPT}"
    proc = subprocess.run(
        [sys.executable, str(CHECKER_SCRIPT)],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, (
        f"check_paper_numbers.py failed (rc={proc.returncode}):\n"
        f"STDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    )
