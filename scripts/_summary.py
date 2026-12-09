"""Helpers shared by scripts/build_{kdtree,ompl,envs}_summary.py.

Each builder reads the CSVs of one part (reports/<part>/tables), copies the hand-written
reports/<part>/theory.md verbatim and writes reports/<part>/summary.md.
"""

from __future__ import annotations

import csv
import datetime as dt
import subprocess

from sbp import config


class Part:
    def __init__(self, name: str, producer: str) -> None:
        self.name = name
        self.producer = producer                 # script that writes the tables
        self.dir = config.REPORTS_DIR / name
        self.tables = self.dir / "tables"

    def read(self, table: str) -> list[dict[str, str]]:
        path = self.tables / table
        if not path.is_file():
            raise FileNotFoundError(f"{path} missing: run {self.producer} first")
        with path.open(encoding="utf-8") as fh:
            return list(csv.DictReader(fh))

    def theory(self) -> str:
        return (self.dir / "theory.md").read_text(encoding="utf-8").strip()

    def git_hash(self) -> str:
        try:
            h = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=config.ROOT,
                               capture_output=True, text=True, check=True).stdout.strip()
            dirty = subprocess.run(["git", "status", "--porcelain", "--", ".",
                                    ":(exclude,glob)reports/*/summary.md"], cwd=config.ROOT,
                                   capture_output=True, text=True).stdout.strip()
            return h + (" (+ thay đổi chưa commit)" if dirty else "")
        except (OSError, subprocess.CalledProcessError):
            return "không rõ"

    def header(self, title: str, builder: str, generated: str, written: str) -> str:
        return (f"# {title} — {dt.date.today().isoformat()}, commit {self.git_hash()}\n\n"
                f"> Mọi con số ở mục {generated} được sinh bởi `scripts/{builder}` từ "
                f"`reports/{self.name}/tables/*.csv` (do {self.producer} tạo ra). "
                f"Mục {written} viết tay ở `reports/{self.name}/theory.md`.")

    def write(self, sections: list[str]) -> None:
        out = self.dir / "summary.md"
        out.write_text("\n\n".join(s.strip() for s in sections) + "\n", encoding="utf-8",
                       newline="\n")
        print(f"  wrote {out.relative_to(config.ROOT)}")


def md_table(header: list[str], rows: list[list[object]]) -> str:
    esc = lambda v: str(v).replace("|", "\\|")              # noqa: E731
    lines = ["| " + " | ".join(esc(h) for h in header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(esc(v) for v in row) + " |" for row in rows]
    return "\n".join(lines)
