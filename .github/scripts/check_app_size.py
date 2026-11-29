"""Fail if the app binary uses more than a set share of its smallest app partition.

Run inside an ESP-IDF environment after `idf.py build`:
    python .github/scripts/check_app_size.py --max-percent 90
"""

import argparse
import json
import os
import sys


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--build-dir", default="build")
    parser.add_argument("--max-percent", type=float, default=90.0)
    args = parser.parse_args()

    # Read the partition table the same way ESP-IDF's own check_sizes.py does
    sys.path.insert(0, os.path.join(os.environ["IDF_PATH"], "components", "partition_table"))
    from gen_esp32part import APP_TYPE, PartitionTable

    with open(os.path.join(args.build_dir, "project_description.json"), encoding="utf-8") as f:
        app_bin = json.load(f)["app_bin"]
    with open(os.path.join(args.build_dir, "partition_table", "partition-table.bin"), "rb") as f:
        table, _ = PartitionTable.from_file(f)

    partition_size = min(p.size for p in table if p.type == APP_TYPE)
    app_size = os.path.getsize(os.path.join(args.build_dir, app_bin))
    used = 100.0 * app_size / partition_size

    print(f"{app_bin}: {app_size} of {partition_size} bytes ({used:.1f}%), limit {args.max_percent:g}%")
    if used > args.max_percent:
        print(f"::error::The app uses {used:.1f}% of its partition, over the {args.max_percent:g}% limit")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
