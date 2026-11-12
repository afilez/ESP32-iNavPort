#!/usr/bin/env python3
"""Reject duplicate magnetometer LSB/G literals in built driver sources.

The single source of LSB/G and axis metadata is the table in
main/sensors/mag.c.  Every other built magnetometer driver must consume that
metadata instead of carrying its own copy.  qmc5883l.c and hmc5883l.c are
bench-only sources for bench/i2c_probe and are intentionally excluded.
"""

from pathlib import Path
import re
import sys

REPO = Path(__file__).resolve().parent.parent
SENSOR_DIR = REPO / "main" / "sensors"

BUILT_SOURCES = (
    "mag.c",
    "compass_qmc5883l.c",
    "compass_qmc5883p.c",
    "compass_hmc5883l.c",
    "compass_ak8963.c",
)

LSB_LITERALS = ("15000", "3000", "1090", "667")

TABLE_BEGIN = "BEGIN mag type metadata table"
TABLE_END = "END mag type metadata table"

BLOCK_COMMENT = re.compile(r"/\*.*?\*/", re.DOTALL)
LINE_COMMENT = re.compile(r"//[^\n]*")
STRING_LITERAL = re.compile(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'')
TABLE_BLOCK = re.compile(
    r"/\* " + TABLE_BEGIN + r".*?/\* " + TABLE_END + r"[^\n]*\*/", re.DOTALL
)
NUMBER = re.compile(
    r"(?<![\w.])(15000|3000|1090|667)(?![\d.])"
)


def blank(match: "re.Match[str]") -> str:
    """Replace a match with spaces while preserving line breaks."""
    return re.sub(r"[^\n]", " ", match.group(0))


def strip_comments(text: str) -> str:
    text = BLOCK_COMMENT.sub(blank, text)
    text = LINE_COMMENT.sub(blank, text)
    return STRING_LITERAL.sub(blank, text)


def main() -> int:
    failures = []

    for name in BUILT_SOURCES:
        path = SENSOR_DIR / name
        if not path.is_file():
            failures.append(f"{path}: missing built magnetometer source")
            continue

        text = path.read_text(encoding="utf-8")
        if name == "mag.c":
            if TABLE_BEGIN not in text or TABLE_END not in text:
                failures.append(
                    f"{path}: metadata table markers missing "
                    f"({TABLE_BEGIN!r} / {TABLE_END!r})"
                )
                continue
            text = TABLE_BLOCK.sub(blank, text)

        text = strip_comments(text)
        for lineno, line in enumerate(text.splitlines(), 1):
            for match in NUMBER.finditer(line):
                rel = path.relative_to(REPO)
                failures.append(
                    f"{rel}:{lineno}: duplicate LSB/G literal "
                    f"{match.group(1)!r}; use magTypeMetadata()"
                )

    if failures:
        print("check_mag_metadata: FAIL")
        for failure in failures:
            print(f"  {failure}")
        return 1

    print("check_mag_metadata: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
