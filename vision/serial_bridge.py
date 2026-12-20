"""Serial communication bridge between the vision pipeline and ESP32."""

import time
from typing import Optional
import serial


def format_serial_command(err_x: int, err_y: int, in_zone: bool) -> str:
    """Format an error signal line: ERR,<err_x>,<err_y>,<in_zone>."""
    return f"ERR,{err_x},{err_y},{1 if in_zone else 0}"


def format_center_command(yaw_offset: float = 0.0, pitch_offset: float = 0.0) -> str:
    """Format a center command with displacement from 90 deg: CENTER,<dyaw>,<dpitch>."""
    return f"CENTER,{yaw_offset:.1f},{pitch_offset:.1f}"


class SerialBridge:
    """Manages an optional PySerial connection with safe fallback."""

    def __init__(
        self,
        enabled: bool,
        port: str,
        baud: int,
        yaw_offset: float = 0.0,
        pitch_offset: float = 0.0,
    ) -> None:
        self._ser: Optional[serial.Serial] = None
        if not enabled:
            return
        try:
            self._ser = serial.Serial(port, baud, timeout=0.05)
            time.sleep(2.0)  # allow ESP32 reset on serial open
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
            self.send(format_center_command(yaw_offset, pitch_offset))
            time.sleep(0.5)  # give servos time to settle before tracking
            print(
                f"[INFO] Serial connected on {port} @ {baud} baud "
                f"(center=90+({yaw_offset:+.1f},{pitch_offset:+.1f}))"
            )
        except serial.SerialException as exc:
            print(f"[WARN] Could not open {port}: {exc}")
            print("[WARN] Running in vision-only mode (no serial output).")

    def send(self, command: str) -> None:
        """Send a newline-terminated command if serial is connected."""
        if self._ser is None:
            return
        try:
            self._ser.write((command + "\n").encode("utf-8"))
        except serial.SerialException as exc:
            print(f"[WARN] Serial write failed: {exc}")

    def close(self) -> None:
        """Turn off laser/tracking and close the serial port."""
        if self._ser is not None:
            self.send("NO_DETECT")
            self._ser.close()
            self._ser = None
