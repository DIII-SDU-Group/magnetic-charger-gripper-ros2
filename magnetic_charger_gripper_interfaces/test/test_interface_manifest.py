"""Every interface file is generated, with the fields consumers rely on."""

from pathlib import Path
import re

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _cmake_list(name: str) -> set[str]:
    content = (PACKAGE_ROOT / "CMakeLists.txt").read_text()
    match = re.search(rf"set\({name}\s+(.*?)\)", content, re.DOTALL)
    assert match, f"no CMake list {name}"
    return {line.strip() for line in match.group(1).splitlines() if line.strip()}


def test_all_interface_files_are_declared():
    declared = _cmake_list("msgs") | _cmake_list("srvs")
    on_disk = {str(p.relative_to(PACKAGE_ROOT)) for pattern in ("msg/*.msg", "srv/*.srv")
               for p in PACKAGE_ROOT.glob(pattern)}
    assert declared == on_disk


def test_package_is_an_interface_package():
    package_xml = (PACKAGE_ROOT / "package.xml").read_text()
    assert "<member_of_group>rosidl_interface_packages</member_of_group>" in package_xml


def _fields(path: str) -> list[str]:
    lines = (PACKAGE_ROOT / path).read_text().splitlines()
    return [line.split("#")[0].strip() for line in lines if line.split("#")[0].strip()]


def test_wire_layouts_are_unchanged():
    # Recordings made before the move carry the same layouts under the old
    # package name; changing a field breaks reading them.
    assert _fields("msg/GripperStatus.msg") == [
        "uint8 GRIPPER_STATUS_OPEN = 0", "uint8 GRIPPER_STATUS_CLOSED = 1", "uint8 gripper_status"]
    assert _fields("msg/ChargerStatus.msg") == [
        "uint8 CHARGER_STATUS_DISABLED = 0", "uint8 CHARGER_STATUS_CHARGING = 1",
        "uint8 CHARGER_STATUS_FULLY_CHARGED = 2", "uint8 charger_status"]
    assert _fields("msg/ChargerOperatingMode.msg")[-1] == "uint8 operating_mode"
    assert [f for f in _fields("msg/GripperCommandState.msg") if not f.startswith("uint8 COMMAND")
            and "BOARD_STATUS_UNKNOWN" not in f] == [
        "builtin_interfaces/Time stamp", "uint8 command", "builtin_interfaces/Time last_command_time",
        "uint8 board_status", "float32 board_frame_age_s", "string last_refusal_reason"]
    command = _fields("srv/GripperCommand.srv")
    assert command[command.index("---") - 2:command.index("---")] == [
        "uint8 gripper_command", "bool operator_override"]
    assert command[-2:] == ["uint8 gripper_command_response", "string message"]
    bench = _fields("srv/GripperBenchOpen.srv")
    assert bench[:3] == ['string CONFIRMATION="BENCH OPEN: the aircraft is disarmed on the ground"',
                         "string confirmation", "string requested_by"]
    assert bench[-2:] == ["uint8 response", "string message"]
