"""Size of a publish folder: python bench/app_size.py FOLDER [--budget FILE]

Prints a Markdown table of the total size and the 8 largest files (MB). --budget FILE is JSON {"total_mb": x}:
the exit code is 1 when the total is more than 10 % over x."""
import json
import sys
from pathlib import Path


def main(argv):
    args = argv[1:]
    budget = None
    if "--budget" in args:
        i = args.index("--budget")
        budget = json.loads(Path(args[i + 1]).read_text())["total_mb"]
        del args[i:i + 2]
    if len(args) != 1 or not Path(args[0]).is_dir():
        sys.exit(__doc__)
    root = Path(args[0])
    files = sorted(((p.stat().st_size, p.relative_to(root).as_posix()) for p in root.rglob("*") if p.is_file()), reverse=True)
    total = sum(n for n, _ in files) / 1e6
    print("| File | MB |\n|---|---|")
    print(f"| **total, {len(files)} files** | **{total:.2f}** |")
    for n, name in files[:8]:
        print(f"| {name} | {n / 1e6:.2f} |")
    zips = [(n, name) for n, name in files[8:] if name.endswith("ardumorph.zip")]  # the Python package of the browser app
    for n, name in zips:
        print(f"| {name} | {n / 1e6:.2f} |")
    if budget is not None and total > 1.1 * budget:
        print(f"\nThe total {total:.2f} MB is more than 10 % over the budget {budget} MB.")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
