"""Inspect the real Teensy ELF, including FlexCAN's per-translation-unit state.

Host queue mocks cannot detect a constructor writing one _CAN1 while the
installed interrupt handler reads another. A single retained _CAN1 and ISR
are required for this project's single CAN1 bus.
"""

import argparse
import os
from pathlib import Path
import re
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    parser.add_argument("--nm", type=Path, help="Path to arm-none-eabi-nm")
    args = parser.parse_args()
    nm = args.nm or (
        Path(os.environ["USERPROFILE"])
        / ".platformio/packages/toolchain-gccarmnoneeabi-teensy/bin/arm-none-eabi-nm.exe"
    )
    result = subprocess.run(
        [str(nm), "-C", "--defined-only", str(args.elf)],
        check=True, capture_output=True, text=True,
    )
    pointers = []
    handlers = []
    for line in result.stdout.splitlines():
        match = re.match(r"^([0-9a-fA-F]+)\s+\w\s+(.+)$", line)
        if not match:
            continue
        address, name = match.groups()
        if name == "_CAN1":
            pointers.append(address)
        elif name == "flexcan_isr_can1()":
            handlers.append(address)
    print("CAN1 state addresses: " + (", ".join(pointers) or "none"))
    print("CAN1 ISR addresses: " + (", ".join(handlers) or "none"))
    if len(pointers) != 1 or len(handlers) != 1:
        print("FAIL: expected one linked CAN1 driver pointer and one CAN1 ISR")
        return 1
    print("PASS: actual Teensy ELF has one CAN1 driver pointer and one ISR")
    print("This checks linked ownership, not physical CAN timing or motor operation.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
