"""Assemble README.md from the hand-written parts and the generated tables.

    python3 analysis/tables.py results > results/tables.md
    python3 analysis/readme.py

docs/README.head.md and docs/README.results.md hold the prose. A line of the
form `{{table: Heading prefix}}` in either is replaced by the table from
results/tables.md whose `###` heading starts with that prefix, so the numbers
in the README are the ones the sweep wrote. Standard library only.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def sections(text):
    """Map each `### heading` in tables.md to (heading, table body)."""
    out = {}
    for block in re.split(r"^### ", text, flags=re.M)[1:]:
        heading, _, body = block.partition("\n")
        out[heading.strip()] = body.strip()
    return out


def main():
    tables = sections((ROOT / "results" / "tables.md").read_text())
    used = set()

    def fill(match):
        prefix = match.group(1).strip()
        hits = [h for h in tables if h.startswith(prefix)]
        if len(hits) != 1:
            sys.exit(f"table '{prefix}': {len(hits)} matching headings in results/tables.md")
        used.add(hits[0])
        return f"**{hits[0]}**\n\n{tables[hits[0]]}"

    parts = [(ROOT / "docs" / name).read_text().strip()
             for name in ("README.head.md", "README.results.md")]
    text = re.sub(r"^\{\{table:([^}]+)\}\}$", fill, "\n\n".join(parts), flags=re.M)
    unused = sorted(set(tables) - used)
    if unused:
        sys.exit("tables not placed in the README: " + "; ".join(unused))
    (ROOT / "README.md").write_text(text + "\n")
    print(f"README.md: {len(text.splitlines())} lines, {len(used)} tables")


if __name__ == "__main__":
    main()
