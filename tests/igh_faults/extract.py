# SPDX-License-Identifier: GPL-2.0-only
"""Build a fixture input from an explicitly supported IgH source snapshot."""

import argparse
import hashlib
from pathlib import Path
import re

# Full-file hashes pin the function bodies and the source layout.
SNAPSHOT = {
    "include/ecrt.h": (
        "3e3729a7afe96cbc249a16c995d4d0e313a77ff0da5be9e6aaf6b87dd3245fdf", (),
    ),
    "master/master.c": (
        "ba96d7bd8d589bc9e77f4068e90990ecaedb58157bc1984ef4586085b0a20a92",
        ("ec_master_init_static", "ec_master_queue_datagram",
         "ec_master_send_datagrams", "ec_master_receive_datagrams",
         "ecrt_master_send", "ecrt_master_receive"),
    ),
    "master/datagram_pair.c": (
        "6e608fa24768ee49df0e55e9e7de0bf2b38f43fdc55a9a9010e94c4cb4939d13",
        ("ec_datagram_pair_process",),
    ),
    "master/domain.c": (
        "270d5ca02ad53e273b4bdccfcf0c882f98a84c009e0e78357ec50330943243e3",
        ("ecrt_domain_process", "ecrt_domain_queue", "ecrt_domain_state"),
    ),
}


def extract_function(source, name):
    pattern = rf"^(?:void|int|uint16_t) {name}\([^;{{]*^\{{\n.*?^\}}"
    match = re.search(pattern, source, re.MULTILINE | re.DOTALL)
    if match is None:
        raise ValueError(f"function not found: {name}")
    return source.count("\n", 0, match.start()) + 1, match.group()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    code = ["/* SPDX-License-Identifier: GPL-2.0-only",
            " * IgH EtherCAT Master excerpts. Automated build input.",
            " * Copyright (C) Florian Pose, Ingenieurgemeinschaft IgH.",
            " */"]
    try:
        for filename, (expected, names) in SNAPSHOT.items():
            original = (args.source_dir / filename).read_bytes()
            actual = hashlib.sha256(original).hexdigest()
            if actual != expected:
                raise ValueError(f"{filename} does not match audited IgH 1.6.9"
                                 f" (SHA-256 {actual}, expected {expected})")
            for name in names:
                line, function = extract_function(original.decode("utf-8"), name)
                code.extend((f'#line {line} "{filename}"', function, ""))
    except (OSError, ValueError) as exc:
        parser.exit(1, f"IgH source verification failed: {exc}\n")

    args.output.write_text("\n".join(code), encoding="utf-8")


if __name__ == "__main__":
    main()
