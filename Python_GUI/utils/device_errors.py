"""Decode the firmware ErrorChar payload: decimal error code:joint ID."""

from dataclasses import dataclass
import re


# Match src/src/error_codes.h. Driver faults have a separate ID range.
ERROR_NAMES = {
    1: "Test error",
    2: "Poor state variance",
    3: "Poor transmission efficiency",
    4: "Torque out of bounds",
    5: "Torque variance error",
    6: "Force variance error",
    7: "Tracking error",
    8: "Motor feedback timeout",
    257: "Motor over-temperature",
    258: "Motor over-current",
    259: "Motor over-voltage",
    260: "Motor under-voltage",
    261: "Motor encoder fault",
    262: "Motor MOSFET over-temperature",
    263: "Motor stall",
    271: "Unknown motor driver fault",
}

# Use firmware IDs, not the legacy GUI joint-number mapping.
JOINT_NAMES = {
    0: "System",
    65: "Hip(L)", 33: "Hip(R)",
    66: "Knee(L)", 34: "Knee(R)",
    68: "Ankle(L)", 36: "Ankle(R)",
    72: "Elbow(L)", 40: "Elbow(R)",
    80: "Arm1(L)", 48: "Arm1(R)",
    192: "Arm2(L)", 160: "Arm2(R)",
}


@dataclass(frozen=True)
class DeviceFault:
    code: int
    joint_id: int

    @property
    def message(self) -> str:
        joint = JOINT_NAMES.get(self.joint_id, "Unknown joint")
        name = "No error" if self.code == 0 else ERROR_NAMES.get(self.code, "Unknown device fault")
        return f"{joint}: {name} [code={self.code}, joint={self.joint_id}]"


def parse_device_error(payload: str) -> DeviceFault:
    if not isinstance(payload, str) or len(payload) > 64:
        raise ValueError("Invalid device error payload")
    text = payload.strip().strip("\x00").strip()
    if re.fullmatch(r"[0-9]+:[0-9]+", text) is None:
        raise ValueError("Expected error_code:joint_id")
    code, joint_id = (int(part) for part in text.split(":"))
    if code > 65535 or joint_id > 255:
        raise ValueError("Device error fields out of range")
    return DeviceFault(code, joint_id)
