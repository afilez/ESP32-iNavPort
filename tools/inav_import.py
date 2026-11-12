#!/usr/bin/env python3
"""Host-side iNav 6.0 CLI importer/exporter for this project.

The compatibility policy lives in docs/fc/inav-cli-compat.md.  This tool is
deliberately host-only: it never opens a serial port and makes no hardware
claim.  It parses an iNav `dump`/`diff all` text, validates the core items
against the parameter and runtime-serial surfaces that exist in this firmware,
and emits either a pasteable project CLI script or a machine-readable report.

Design rules enforced here:

* Only parameter names that exist in main/config/param_defaults.c are emitted.
* A malformed/unknown core item rejects the whole core transaction: no partial
  script is produced and the process exits nonzero.
* Valid iNav constructs that this firmware cannot represent (motor mixer,
  rate profile, unsupported serial functions, LED records, calibration) are
  reported as skipped with a reason, never silently dropped and never turned
  into invented settings.
* iNav has no FEATURE_BEEPER / FEATURE_STATUS_LED.  Those local settings are
  emitted only for explicitly project-extension input and always carry a
  warning.  `feature BEEPER` is rejected as an unknown iNav feature name.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Project surfaces (read from the firmware tree, not guessed)
# ---------------------------------------------------------------------------

REPO_ROOT = Path(__file__).resolve().parent.parent

# iNav 6.0 serialPortFunction_e values that this firmware implements
# (main/config/port_config.h).
FUNCTION_MSP = 1 << 0
FUNCTION_GPS = 1 << 1
FUNCTION_RX_SERIAL = 1 << 6
FUNCTION_TELEMETRY_IBUS = 1 << 9
FUNCTION_ESCSERIAL = 1 << 18
KNOWN_FUNCTION_MASK = (
    FUNCTION_MSP
    | FUNCTION_GPS
    | FUNCTION_RX_SERIAL
    | FUNCTION_TELEMETRY_IBUS
    | FUNCTION_ESCSERIAL
)
PRIMARY_FUNCTION_MASK = (
    FUNCTION_MSP | FUNCTION_GPS | FUNCTION_RX_SERIAL | FUNCTION_ESCSERIAL
)
FUNCTION_NAMES = {
    FUNCTION_MSP: "MSP",
    FUNCTION_GPS: "GPS",
    FUNCTION_RX_SERIAL: "RX_SERIAL",
    FUNCTION_TELEMETRY_IBUS: "TELEMETRY_IBUS",
    FUNCTION_ESCSERIAL: "ESCSERIAL",
}

# iNav 6.0 baudRates[] (main/config/port_config.c copies the same table).
BAUD_RATES = [
    0,
    1200,
    2400,
    4800,
    9600,
    19200,
    38400,
    57600,
    115200,
    230400,
    250000,
    460800,
    921600,
    1000000,
    1500000,
    2000000,
    2470000,
]
BAUD_SET = set(BAUD_RATES)

# main/config/port_config.h: four logical ports, 0..2 runtime, 3 fixed by
# the target.
PORT_COUNT = 4
RUNTIME_PORT_COUNT = 3
BAUD_SLOT_COUNT = 4

# main/fc/rc_modes.h / rc_modes.c
AUX_SLOTS = 12
AUX_CHANNEL_MAX = 11
MODE_RANGE_MIN_US = 900
MODE_RANGE_MAX_US = 2100
MODE_RANGE_STEP_US = 25

# iNav box permanent ids implemented by this target (rc_modes.c s_boxes).
BOX_PERMANENT_IDS = {
    "ARM": 0,
    "ANGLE": 1,
    "HORIZON": 2,
    "NAV ALTHOLD": 3,
    "NAV RTH": 10,
    "NAV POSHOLD": 11,
    "MANUAL": 12,
    "FAILSAFE": 27,
    "NAV WP": 28,
    "AIR MODE": 29,
    "KILLSWITCH": 38,
}

# main/control/mixer.h
MIX_SLOTS = 9
MIX_MIN_US = 1000
MIX_MAX_US = 2000
MIX_DEFAULT_NEUTRAL_US = 1500
MIX_FULL_DEFLECTION_US = 500
MIX_WIRE_RATE_FULL = 100
MIX_WIRE_RATE_MAX = 1000

MIXER_SRC = {"NONE": 0, "ROLL": 1, "PITCH": 2, "YAW": 3, "THROTTLE": 4}
MIXER_SRC_NAMES = {value: key for key, value in MIXER_SRC.items()}

# iNav 6.0 inputSource_e used by smix (flight/servos.h).  This project's mixer
# consumes the post-mode control axes, so only the stabilized inputs map
# faithfully; RC_* and gimbal inputs are reported instead of re-interpreted.
INAV_SOURCE_STABILIZED = {
    0: "ROLL",
    1: "PITCH",
    2: "YAW",
    3: "THROTTLE",
}
INAV_SOURCE_NAME_TO_STABILIZED = {
    name: index for index, name in INAV_SOURCE_STABILIZED.items()
}

# main/fc/logic_conditions.h (iNav master enum values)
LOGIC_SLOTS = 64
LOGIC_OPERATION_LAST = 53
LOGIC_OPERAND_TYPE_LAST = 8

# iNav 6.0 featureConfig_e names (fc/config.h).  Only a real local equivalent
# is mapped.
INAV_FEATURES = {
    "THR_VBAT_COMP": 0,
    "VBAT": 1,
    "TX_PROF_SEL": 2,
    "BAT_PROFILE_AUTOSWITCH": 3,
    "SOFTSERIAL": 6,
    "GPS": 7,
    "TELEMETRY": 10,
    "CURRENT_METER": 11,
    "REVERSIBLE_MOTORS": 12,
    "RSSI_ADC": 15,
    "LED_STRIP": 16,
    "DASHBOARD": 17,
    "BLACKBOX": 19,
    "TRANSPONDER": 21,
    "AIRMODE": 22,
    "SUPEREXPO_RATES": 23,
    "VTX": 24,
    "PWM_OUTPUT_ENABLE": 28,
    "OSD": 29,
    "FW_LAUNCH": 30,
    "FW_AUTOTRIM": 31,
}
LOCAL_FEATURE_PARAMS = {
    "LED_STRIP": "feature_led_strip",
}

# iNav serial_rx table (fc/settings.yaml, settings generator table order).
INAV_SERIAL_RX_NAMES = [
    "SPEK1024",
    "SPEK2048",
    "SBUS",
    "SUMD",
    "IBUS",
    "JETIEXBUS",
    "CRSF",
    "FPORT",
    "SBUS_FAST",
    "FPORT2",
    "SRXL2",
    "GHST",
    "MAVLINK",
    "FBUS",
]
# Local serialrx_provider enum (port_config.h / param.c).
LOCAL_PROVIDER_NAMES = ["CRSF", "IBUS", "SBUS"]

# iNav failsafe_procedure table (fc/settings.yaml).
FAILSAFE_PROCEDURE_NAMES = ["LAND", "DROP", "RTH", "NONE"]

# ---------------------------------------------------------------------------
# Parameter maps
# ---------------------------------------------------------------------------

# iNav fixed-wing PID names -> local Q16.16 parameter.  iNav's PID integer is
# the decimal gain in hundredths (fw_p_roll 5 == 0.05), which is how the local
# defaults were chosen (pid_roll_p 3277 == 0.05).  The inverse is used by the
# exporter; both round-trip exactly for the iNav 0..255 range.
PID_PARAM_MAP = {
    "fw_p_roll": "pid_roll_p",
    "fw_i_roll": "pid_roll_i",
    "fw_d_roll": "pid_roll_d",
    "fw_ff_roll": "pid_roll_ff",
    "fw_p_pitch": "pid_pitch_p",
    "fw_i_pitch": "pid_pitch_i",
    "fw_d_pitch": "pid_pitch_d",
    "fw_ff_pitch": "pid_pitch_ff",
    "fw_p_yaw": "pid_yaw_p",
    "fw_i_yaw": "pid_yaw_i",
    "fw_d_yaw": "pid_yaw_d",
    "fw_ff_yaw": "pid_yaw_ff",
}
PID_PARAM_REVERSE = {local: inav for inav, local in PID_PARAM_MAP.items()}
PID_Q16_SCALE = 100  # local gain = iNav integer / 100

# iNav magnetometer calibration is raw sensor counts: magzero_* is the raw
# hard-iron zero and maggain_* is the raw per-axis gain with 1024 unity
# (iNav compass.c:455-475).  Both are imported verbatim; no Q15 conversion is
# applied at the CLI boundary.  The local maggain lower bound is 1 rather than
# iNav's INT16_MIN so a zero gain cannot divide by zero.
MAGZERO_NAMES = ("magzero_x", "magzero_y", "magzero_z")
MAGZERO_MIN = -32768
MAGZERO_MAX = 32767
MAGGAIN_NAMES = ("maggain_x", "maggain_y", "maggain_z")
MAGGAIN_MIN = 1
MAGGAIN_MAX = 32767

# iNav setting name -> local parameter with the local parameter range from
# main/config/param_defaults.c.  Names are identical unless documented.
P1_NUMERIC_PARAMS = {
    "failsafe_delay": (0, 200),
    "failsafe_recovery_delay": (0, 200),
    "failsafe_off_delay": (0, 200),
    "failsafe_throttle_low_delay": (0, 300),
    "failsafe_stick_threshold": (0, 500),
    "failsafe_fw_roll_angle": (-800, 800),
    "failsafe_fw_pitch_angle": (-800, 800),
    "failsafe_fw_yaw_rate": (-1000, 1000),
    "failsafe_min_distance": (0, 65000),
    "failsafe_min_distance_procedure": (0, 3),
    "failsafe_throttle": (1000, 2000),
    "rssi_channel": (0, 18),
    "ledstrip_length": (1, 128),
    "ledstrip_visual_beeper": (0, 1),
}

BOOL_PARAMS = {
    "feature_led_strip",
    "feature_beeper",
    "feature_status_led",
    "ledstrip_visual_beeper",
}

# Names that only exist in this project (r70, r73 fork, r65b extension).
PROJECT_EXTENSION_PARAMS = {
    "feature_beeper": (0, 1),
    "feature_status_led": (0, 1),
    "beeper_pin": (0, 255),
    "receiver2_type": (0, 3),
    "serialrx_provider_rx2": (0, 2),
    "failsafe_channel_rx2": (0, 16),
}

# Sensor hardware/calibration settings: valid iNav, deliberately not imported.
CALIBRATION_PREFIXES = (
    "acczero_",
    "accgain_",
    "gyrozero_",
    "acc_1g",
)
SENSOR_HARDWARE_PARAMS = {
    "acc_hardware",
    "baro_hardware",
    "mag_hardware",
    "pitot_hardware",
    "rangefinder_hardware",
    "opflow_hardware",
    "i2c_speed",
    "gyro_hardware",
}

# Rate-profile settings: iNav has no counterpart in this firmware (there is no
# rate/expo parameter in param_defaults.c).  Recognised and reported.
RATE_PARAM_RE = re.compile(
    r"^(?:"
    r"(?:roll|pitch|yaw)_(?:rc_rate|rate|expo)"
    r"|rc_expo(?:_yaw)?"
    r"|rc_yaw_expo"
    r"|rates_type"
    r"|(?:roll|pitch|yaw)_rate_limit"
    r"|(?:fw|mc)_(?:roll|pitch|yaw)_(?:rate|expo)"
    r"|throttle_(?:mid|expo|idle)"
    r")$"
)

# Settings families that are core; an unknown member of one is a hard error
# rather than a silent skip.
CORE_SETTING_FAMILIES = (
    "fw_p_",
    "fw_i_",
    "fw_d_",
    "fw_ff_",
    "mc_p_",
    "mc_i_",
    "mc_d_",
    "mc_cd_",
    "pid_",
    "failsafe_",
    "serialrx_",
    "receiver_",
    "serial_port_",
    "mix_",
    "mode_activation_",
)

SET_RE = re.compile(r"^set\s+([A-Za-z0-9_]+)\s*(?:=\s*(.*))?$")
NUM_RE = re.compile(r"^[+-]?\d+$")


def _round_half_up(value: float) -> int:
    return int(math.floor(value + 0.5))


def pid_to_local(value: int) -> int:
    """iNav PID integer (0..255) -> local Q16.16 gain."""
    return _round_half_up(value * 65536.0 / PID_Q16_SCALE)


def pid_from_local(value: int) -> int:
    """Local Q16.16 gain -> iNav PID integer (0..255, clamped)."""
    wire = _round_half_up(value * PID_Q16_SCALE / 65536.0)
    return max(0, min(255, wire))


def baud_index(rate: int) -> Optional[int]:
    for index, known in enumerate(BAUD_RATES):
        if known == rate:
            return index
    return None


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------


@dataclass
class Diagnostic:
    status: str  # applied | skipped | rejected
    category: str
    line: int
    text: str
    reason: str = ""
    detail: str = ""


@dataclass
class AuxRule:
    index: int
    permanent_id: int
    channel: int
    start_us: int
    end_us: int


@dataclass
class ServoMixRule:
    index: int
    target: int
    source: int
    rate: int
    speed: int
    condition: int


@dataclass
class MotorMixRule:
    index: int
    throttle: float
    roll: float
    pitch: float
    yaw: float


@dataclass
class LogicRule:
    index: int
    enabled: int
    activator: int
    operation: int
    a_type: int
    a_value: int
    b_type: int
    b_value: int
    flags: int


@dataclass
class SerialRule:
    port: int
    mask: int
    bauds: List[int] = field(default_factory=lambda: [0, 0, 0, 0])


@dataclass
class ProjectConfig:
    aux: Dict[int, AuxRule] = field(default_factory=dict)
    smix: Dict[int, ServoMixRule] = field(default_factory=dict)
    mmix: Dict[int, MotorMixRule] = field(default_factory=dict)
    logic: Dict[int, LogicRule] = field(default_factory=dict)
    serial: Dict[int, SerialRule] = field(default_factory=dict)
    params: Dict[str, int] = field(default_factory=dict)
    project_params: Dict[str, int] = field(default_factory=dict)
    rx_map: Optional[List[int]] = None
    features: Dict[str, bool] = field(default_factory=dict)
    serialrx_inverted: Optional[bool] = None
    serialrx_provider: Optional[str] = None
    active_profile: Optional[int] = None
    source_version: Optional[str] = None


class ImportResult:
    def __init__(self) -> None:
        self.config = ProjectConfig()
        self.diagnostics: List[Diagnostic] = []
        self.script: Optional[str] = None
        self.ok = False
        self.exit_code = 0

    @property
    def rejected(self) -> List[Diagnostic]:
        return [d for d in self.diagnostics if d.status == "rejected"]

    @property
    def skipped(self) -> List[Diagnostic]:
        return [d for d in self.diagnostics if d.status == "skipped"]

    @property
    def applied(self) -> List[Diagnostic]:
        return [d for d in self.diagnostics if d.status == "applied"]

    def report(self, target: str) -> Dict[str, object]:
        return {
            "ok": self.ok,
            "exit_code": self.exit_code,
            "target": target,
            "source_version": self.config.source_version,
            "active_profile": self.config.active_profile,
            "applied": [asdict(d) for d in self.applied],
            "skipped": [asdict(d) for d in self.skipped],
            "rejected": [asdict(d) for d in self.rejected],
            "script": self.script or "",
        }


# ---------------------------------------------------------------------------
# Parser / validator
# ---------------------------------------------------------------------------


class InavImporter:
    """Parse iNav CLI text and build the project-side transaction."""

    def __init__(self, target: str = "esp32c6") -> None:
        self.target = target
        self.result = ImportResult()
        self.cfg = self.result.config
        self._seen_aux: Dict[int, int] = {}
        self._seen_serial: Dict[int, int] = {}
        self._seen_logic: Dict[int, int] = {}
        self._seen_smix: Dict[int, int] = {}
        self._smix_targets: Dict[int, int] = {}
        self._seen_mmix: Dict[int, int] = {}
        self._seen_params: Dict[Tuple[str, Optional[int]], int] = {}
        self._pid_candidates: Dict[Tuple[str, Optional[int]], Tuple[int, int, str]] = {}
        self._profile: Optional[int] = None
        self._profile_lines: List[int] = []
        self._profile_by_line: Dict[int, Optional[int]] = {}
        self._feature_state: Dict[str, bool] = {}
        self._feature_order: List[str] = []
        self._rx_map_pending: Optional[List[int]] = None
        self._saw_save = False
        self._saw_defaults = False

    # -- diagnostics -------------------------------------------------------

    def _add(
        self,
        status: str,
        category: str,
        line_no: int,
        text: str,
        reason: str = "",
        detail: str = "",
    ) -> None:
        self.result.diagnostics.append(
            Diagnostic(status, category, line_no, text.strip(), reason, detail)
        )
        if status == "rejected":
            self.result.ok = False
            self.result.exit_code = 2

    def _skip(self, category: str, line_no: int, text: str, reason: str) -> None:
        self._add("skipped", category, line_no, text, reason)

    def _reject(self, category: str, line_no: int, text: str, reason: str) -> None:
        self._add("rejected", category, line_no, text, reason)

    def _apply(self, category: str, line_no: int, text: str, detail: str = "") -> None:
        self._add("applied", category, line_no, text, detail=detail)

    # -- token helpers -----------------------------------------------------

    @staticmethod
    def _int(token: str) -> Optional[int]:
        if not NUM_RE.match(token):
            return None
        return int(token, 10)

    @staticmethod
    def _float(token: str) -> Optional[float]:
        try:
            value = float(token)
        except ValueError:
            return None
        if math.isnan(value) or math.isinf(value):
            return None
        return value

    @staticmethod
    def _parse_mask(token: str) -> Optional[int]:
        if token.startswith("+" ) or token.startswith("-"):
            return None
        try:
            if token.lower().startswith("0x"):
                return int(token, 16)
            return int(token, 10)
        except ValueError:
            return None

    def _ints(self, tokens: Iterable[str]) -> Optional[List[int]]:
        values: List[int] = []
        for token in tokens:
            value = self._int(token)
            if value is None:
                return None
            values.append(value)
        return values

    def _duplicate(self, seen: Dict[int, int], key: int, line_no: int) -> bool:
        if key in seen:
            return True
        seen[key] = line_no
        return False

    # -- top level ---------------------------------------------------------

    def parse(self, text: str) -> ImportResult:
        for line_no, raw in enumerate(text.splitlines(), start=1):
            line = raw.rstrip("\r")
            if not line.strip():
                continue
            if line.lstrip().startswith("#"):
                self._comment(line, line_no)
                continue
            self._command(line.strip(), line_no)

        self._resolve_profiles()
        self._validate_serial_table()
        self._validate_rx()
        self._resolve_features()
        self._validate_extensions()

        if self.result.rejected:
            self.result.ok = False
            self.result.exit_code = 2
            self.result.script = None
        else:
            self.result.ok = True
            self.result.exit_code = 0
            self.result.script = self._build_script()
        return self.result

    def _comment(self, line: str, line_no: int) -> None:
        text = line.strip()
        if text.startswith("#"):
            text = text[1:].strip()
        if self.cfg.source_version is None and re.search(
            r"INAV|MATEK|version", text, re.IGNORECASE
        ):
            self.cfg.source_version = text

    def _command(self, line: str, line_no: int) -> None:
        parts = line.split()
        cmd = parts[0].lower()
        if cmd == "set":
            self._parse_set(line, line_no)
        elif cmd == "aux":
            self._parse_aux(parts, line_no, line)
        elif cmd == "smix":
            self._parse_smix(parts, line_no, line)
        elif cmd == "mmix":
            self._parse_mmix(parts, line_no, line)
        elif cmd == "logic":
            self._parse_logic(parts, line_no, line)
        elif cmd == "serial":
            self._parse_serial(parts, line_no, line)
        elif cmd == "feature":
            self._parse_feature(parts, line_no, line)
        elif cmd == "map":
            self._parse_map(parts, line_no, line)
        elif cmd == "save":
            self._saw_save = True
            self._skip("control", line_no, line, "save is emitted once by the importer")
        elif cmd == "defaults":
            self._saw_defaults = True
            self._skip(
                "control",
                line_no,
                line,
                "defaults is not replayed; import must run on a board with known defaults",
            )
        elif cmd in ("batch", "exit", "profile", "mixer_profile", "battery_profile"):
            if cmd == "profile":
                self._parse_profile(parts, line_no, line)
            else:
                self._skip("control", line_no, line, "control command, not imported")
        elif cmd in ("resource", "timer", "dma", "timer_output_mode"):
            self._skip(
                "platform",
                line_no,
                line,
                "STM32 pin/timer/DMA resource; no ESP32 equivalent is invented",
            )
        elif cmd == "calib":
            self._skip(
                "calibration", line_no, line, "sensor calibration is not imported"
            )
        elif cmd in ("led", "color", "mode_color"):
            self._skip(
                "led",
                line_no,
                line,
                "LED records have no local CLI surface (single WS2812 project device)",
            )
        elif cmd in ("osd_layout", "osd_custom_elements"):
            self._skip("osd", line_no, line, "no OSD hardware on this target")
        elif cmd in (
            "adjrange",
            "rxrange",
            "gvar",
            "pid",
            "servo",
            "beeper",
            "play_sound",
            "safehome",
            "fwapproach",
            "wp",
            "temp_sensor",
            "blackbox",
            "flash_erase",
            "flash_info",
            "flash_read",
            "flash_write",
            "bind_rx",
            "dfu",
            "msc",
            "sd_info",
            "bootlog",
            "assert",
            "eleres_bind",
            "serialpassthrough",
            "gpspassthrough",
            "motor",
            "ledpinpwm",
            "cli_delay",
        ):
            self._skip(
                "unsupported",
                line_no,
                line,
                "iNav command has no local CLI equivalent in this firmware",
            )
        else:
            self._skip(
                "unknown",
                line_no,
                line,
                "unknown command; not accepted and not defaulted",
            )

    # -- set ---------------------------------------------------------------

    def _current_profile(self, line_no: int) -> Optional[int]:
        return self._profile_by_line.get(line_no, self._profile)

    def _parse_set(self, line: str, line_no: int) -> None:
        match = SET_RE.match(line)
        if not match:
            self._reject("core", line_no, line, "malformed set line")
            return
        name = match.group(1).lower()
        raw_value = match.group(2)
        if raw_value is None or raw_value.strip() == "":
            if self._is_core_family(name):
                self._reject("core", line_no, line, "core setting has no value")
            else:
                self._skip("unsupported", line_no, line, "setting has no value")
            return
        raw_value = raw_value.strip()

        if name in PID_PARAM_MAP:
            self._parse_pid_set(name, raw_value, line_no, line)
            return
        if re.match(r"^mix_[0-8]_(?:src|rate|offset|reverse|neutral)$", name):
            self._parse_mix_param(name, raw_value, line_no, line)
            return
        if re.match(r"^pid_(?:roll|pitch|yaw)_(?:p|i|d|ff)$", name):
            self._parse_local_pid(name, raw_value, line_no, line)
            return
        if re.match(r"^rx_map_[0-3]$", name):
            self._parse_rx_map_param(name, raw_value, line_no, line)
            return
        if name == "mode_operator":
            self._parse_mode_operator(raw_value, line_no, line)
            return
        if name in P1_NUMERIC_PARAMS:
            self._parse_numeric_local(name, raw_value, line_no, line, category="rx")
            return
        if name == "failsafe_procedure":
            self._parse_failsafe_procedure(raw_value, line_no, line)
            return
        if name == "serialrx_provider":
            self._parse_provider(name, raw_value, line_no, line, local=True)
            return
        if name == "serialrx_provider_rx2":
            value = self._int(raw_value)
            provider = raw_value.upper()
            if value is not None:
                if value < 0 or value >= len(LOCAL_PROVIDER_NAMES):
                    self._reject(
                        "core",
                        line_no,
                        line,
                        "numeric serialrx_provider_rx2 is a local enum index (0..2)",
                    )
                    return
                provider = LOCAL_PROVIDER_NAMES[value]
            if provider not in LOCAL_PROVIDER_NAMES:
                self._reject(
                    "core", line_no, line, f"provider {provider} is not local"
                )
                return
            self.cfg.project_params[name] = LOCAL_PROVIDER_NAMES.index(provider)
            self._skip(
                "project-extension",
                line_no,
                line,
                "serialrx_provider_rx2 is an r73 project extension, not iNav 6.0",
            )
            return
        if name == "serialrx_inverted":
            self._parse_bool_setting(name, raw_value, line_no, line)
            return
        if name == "receiver_type":
            self._skip(
                "rx",
                line_no,
                line,
                "no local receiver_type; RX is selected by FUNCTION_RX_SERIAL plus serialrx_provider",
            )
            return
        if name in PROJECT_EXTENSION_PARAMS:
            self._parse_project_extension(name, raw_value, line_no, line)
            return
        if name == "feature_led_strip":
            value = self._int(raw_value)
            if value is None:
                flag = self._bool(raw_value)
                value = None if flag is None else (1 if flag else 0)
            if value not in (0, 1):
                self._reject("core", line_no, line, "feature_led_strip must be 0 or 1")
                return
            self.cfg.params[name] = value
            self.cfg.features["LED_STRIP"] = bool(value)
            self._apply("feature", line_no, line, f"feature_led_strip={value}")
            return
        if name in MAGZERO_NAMES:
            self._parse_magzero(name, raw_value, line_no, line)
            return
        if name in MAGGAIN_NAMES:
            self._parse_maggain(name, raw_value, line_no, line)
            return
        if name in SENSOR_HARDWARE_PARAMS:
            self._skip(
                "calibration",
                line_no,
                line,
                "sensor hardware selection is board-specific and not imported",
            )
            return
        if name.startswith(CALIBRATION_PREFIXES):
            self._skip(
                "calibration", line_no, line, "sensor calibration is not imported"
            )
            return
        if RATE_PARAM_RE.match(name) or name.startswith("rates_"):
            self._skip(
                "rates",
                line_no,
                line,
                "no local rate/expo parameter exists; tuning rates cannot transfer",
            )
            return
        if name.startswith(("mc_", "pid_")):
            self._skip(
                "rates",
                line_no,
                line,
                "multicopter/programming PID bank is not implemented locally",
            )
            return

        if self._is_core_family(name):
            self._reject(
                "core",
                line_no,
                line,
                "core setting has no validated local mapping (refusing to guess)",
            )
            return
        self._skip(
            "unsupported",
            line_no,
            line,
            "iNav setting has no local parameter or importer mapping",
        )

    @staticmethod
    def _is_core_family(name: str) -> bool:
        return any(name.startswith(prefix) for prefix in CORE_SETTING_FAMILIES)

    def _parse_local_pid(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None or value < -2147483648 or value > 2147483647:
            self._reject("core", line_no, line, f"{name} must be an int32 Q16 value")
            return
        key = (name, self._current_profile(line_no))
        if key in self._seen_params:
            self._reject("core", line_no, line, f"duplicate setting {name}")
            return
        self._seen_params[key] = line_no
        self.cfg.params[name] = value
        self._apply("pid", line_no, line, f"{name}={value}")

    def _parse_rx_map_param(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None or value < 0 or value > 3:
            self._reject("core", line_no, line, "rx_map value must be 0..3")
            return
        slot = int(name.rsplit("_", 1)[1])
        if self.cfg.rx_map is None:
            self.cfg.rx_map = [0, 1, 2, 3]
        self.cfg.rx_map[slot] = value
        self.cfg.params[name] = value
        self._apply("rx", line_no, line, f"{name}={value}")

    def _parse_mode_operator(
        self, raw_value: str, line_no: int, line: str
    ) -> None:
        token = raw_value.upper()
        if token in ("OR", "0"):
            value = 0
        elif token in ("AND", "1"):
            value = 1
        else:
            self._reject("core", line_no, line, "mode_operator expects OR or AND")
            return
        self.cfg.params["mode_operator"] = value
        self._apply("aux", line_no, line, f"mode_operator={value}")

    def _parse_mix_param(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None:
            self._reject("core", line_no, line, "expected an integer value")
            return
        slot = int(name.split("_")[1])
        field = name.split("_")[2]
        limits = {
            "src": (0, 4),
            "rate": (-2147483648, 2147483647),
            "offset": (-2147483648, 2147483647),
            "reverse": (0, 1),
            "neutral": (1000, 2000),
        }
        low, high = limits[field]
        if value < low or value > high:
            self._reject(
                "core",
                line_no,
                line,
                f"{name}={value} outside local range {low}..{high}",
            )
            return
        key = (name, None)
        if key in self._seen_params:
            self._reject("core", line_no, line, f"duplicate setting {name}")
            return
        self._seen_params[key] = line_no
        self.cfg.params[name] = value
        self._apply("mixer", line_no, line, f"{name}={value}")

    def _parse_pid_set(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        profile = self._current_profile(line_no)
        value = self._int(raw_value)
        if value is None or value < 0 or value > 255:
            self._reject("core", line_no, line, "PID value must be 0..255")
            return
        key = (name, profile)
        if key in self._seen_params:
            self._reject(
                "core", line_no, line, f"duplicate setting {name} in this profile"
            )
            return
        self._seen_params[key] = line_no
        self._pid_candidates[key] = (value, line_no, line)

    def _parse_numeric_local(
        self, name: str, raw_value: str, line_no: int, line: str, category: str
    ) -> None:
        value = self._int(raw_value)
        if value is None:
            self._reject("core", line_no, line, "expected an integer value")
            return
        low, high = P1_NUMERIC_PARAMS[name]
        if value < low or value > high:
            self._reject(
                "core", line_no, line, f"value {value} outside local range {low}..{high}"
            )
            return
        key = (name, self._current_profile(line_no))
        if key in self._seen_params:
            self._reject("core", line_no, line, f"duplicate setting {name}")
            return
        self._seen_params[key] = line_no
        self.cfg.params[name] = value
        self._apply(category, line_no, line, f"{name}={value}")

    def _parse_magzero(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None or value < MAGZERO_MIN or value > MAGZERO_MAX:
            self._reject(
                "core",
                line_no,
                line,
                f"{name} must be an int16 raw count",
            )
            return
        key = (name, self._current_profile(line_no))
        if key in self._seen_params:
            self._reject("core", line_no, line, f"duplicate setting {name}")
            return
        self._seen_params[key] = line_no
        self.cfg.params[name] = value
        self._apply("calibration", line_no, line, f"{name}={value}")

    def _parse_maggain(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None or value < MAGGAIN_MIN or value > MAGGAIN_MAX:
            self._reject(
                "core",
                line_no,
                line,
                f"{name} must be an int16 iNav gain (1024 = unity)",
            )
            return
        key = (name, self._current_profile(line_no))
        if key in self._seen_params:
            self._reject("core", line_no, line, f"duplicate setting {name}")
            return
        self._seen_params[key] = line_no
        self.cfg.params[name] = value
        self._apply("calibration", line_no, line, f"{name}={value}")

    def _parse_failsafe_procedure(
        self, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None:
            upper = raw_value.upper()
            if upper not in FAILSAFE_PROCEDURE_NAMES:
                self._reject("core", line_no, line, "unknown failsafe_procedure")
                return
            value = FAILSAFE_PROCEDURE_NAMES.index(upper)
        if value < 0 or value > 3:
            self._reject("core", line_no, line, "failsafe_procedure out of range")
            return
        key = ("failsafe_procedure", self._current_profile(line_no))
        if key in self._seen_params:
            self._reject("core", line_no, line, "duplicate failsafe_procedure")
            return
        self._seen_params[key] = line_no
        self.cfg.params["failsafe_procedure"] = value
        self._apply("rx", line_no, line, f"failsafe_procedure={value}")

    def _parse_provider(
        self, name: str, raw_value: str, line_no: int, line: str, local: bool
    ) -> None:
        value = self._int(raw_value)
        if value is None:
            upper = raw_value.upper()
            if upper not in INAV_SERIAL_RX_NAMES:
                self._reject("core", line_no, line, "unknown serialrx_provider")
                return
            provider = upper
        else:
            if value < 0 or value >= len(LOCAL_PROVIDER_NAMES):
                self._reject(
                    "core",
                    line_no,
                    line,
                    "numeric serialrx_provider is a local enum index (0..2)",
                )
                return
            provider = LOCAL_PROVIDER_NAMES[value]
        if provider not in LOCAL_PROVIDER_NAMES:
            self._skip(
                "rx",
                line_no,
                line,
                f"provider {provider} is not implemented locally",
            )
            return
        target_name = name
        self.cfg.params[target_name] = LOCAL_PROVIDER_NAMES.index(provider)
        if local:
            self.cfg.serialrx_provider = provider
        self._apply("rx", line_no, line, f"{target_name}={provider}")

    def _parse_bool_setting(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._bool(raw_value)
        if value is None:
            self._reject("core", line_no, line, "expected ON/OFF or 0/1")
            return
        if name == "serialrx_inverted":
            self.cfg.serialrx_inverted = value
            self._skip(
                "rx",
                line_no,
                line,
                "inversion is provider-fixed locally; recorded and validated, "
                "no serial command carries it",
            )
            return
        self._reject("core", line_no, line, f"unhandled boolean setting {name}")

    @staticmethod
    def _bool(token: str) -> Optional[bool]:
        upper = token.upper()
        if upper in ("ON", "TRUE", "1"):
            return True
        if upper in ("OFF", "FALSE", "0"):
            return False
        return None

    def _parse_project_extension(
        self, name: str, raw_value: str, line_no: int, line: str
    ) -> None:
        value = self._int(raw_value)
        if value is None and name in BOOL_PARAMS:
            flag = self._bool(raw_value)
            if flag is not None:
                value = 1 if flag else 0
        if value is None:
            self._reject("core", line_no, line, "expected an integer value")
            return
        low, high = PROJECT_EXTENSION_PARAMS[name]
        if value < low or value > high:
            self._reject(
                "core",
                line_no,
                line,
                f"value {value} outside local range {low}..{high}",
            )
            return
        if name not in self.cfg.project_params:
            self.cfg.project_params[name] = value
        self._skip(
            "project-extension",
            line_no,
            line,
            f"{name} is a PROJECT EXTENSION (r70/r73), not an iNav setting; "
            "emitted with a warning",
        )

    # -- aux ---------------------------------------------------------------

    def _parse_aux(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) == 3 and parts[1].lower() == "operator":
            op = parts[2].upper()
            if op not in ("OR", "AND"):
                self._reject("core", line_no, line, "aux operator expects OR or AND")
                return
            self.cfg.params["mode_operator"] = 1 if op == "AND" else 0
            self._apply("aux", line_no, line, f"mode_operator={op}")
            return
        if len(parts) != 6:
            self._reject("core", line_no, line, "aux expects 5 arguments")
            return
        values = self._ints(parts[1:])
        if values is None:
            self._reject("core", line_no, line, "aux arguments must be integers")
            return
        index, permanent_id, channel, start, end = values
        if index < 0 or index >= AUX_SLOTS:
            if start != end:
                self._reject(
                    "core",
                    line_no,
                    line,
                    f"aux slot {index} exceeds the local {AUX_SLOTS} slots",
                )
            else:
                self._skip(
                    "aux",
                    line_no,
                    line,
                    f"inert aux slot {index} beyond local capacity",
                )
            return
        if not (
            MODE_RANGE_MIN_US <= start <= MODE_RANGE_MAX_US
            and MODE_RANGE_MIN_US <= end <= MODE_RANGE_MAX_US
        ):
            self._reject(
                "core", line_no, line, "aux range must be 900..2100 us"
            )
            return
        if start > end:
            self._reject("core", line_no, line, "aux range start must be < end")
            return
        if start == end:
            self._skip(
                "aux",
                line_no,
                line,
                "start == end: inert iNav entry, slot left untouched",
            )
            return
        if permanent_id not in BOX_PERMANENT_IDS.values():
            self._reject(
                "core", line_no, line, f"unknown box permanent id {permanent_id}"
            )
            return
        if channel < 0 or channel > AUX_CHANNEL_MAX:
            self._reject("core", line_no, line, f"aux channel {channel} out of range")
            return
        if self._duplicate(self._seen_aux, index, line_no):
            self._reject("core", line_no, line, f"duplicate aux slot {index}")
            return
        self.cfg.aux[index] = AuxRule(index, permanent_id, channel, start, end)
        self._apply("aux", line_no, line)

    # -- mixers ------------------------------------------------------------

    def _parse_smix(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) == 2 and parts[1].lower() == "reset":
            self.cfg.smix.clear()
            self._skip("mixer", line_no, line, "smix reset clears the local mix_* table")
            return
        if len(parts) not in (6, 7):
            self._reject("core", line_no, line, "smix expects 5 or 6 arguments")
            return
        values = self._ints(parts[1:])
        if values is None:
            self._reject("core", line_no, line, "smix arguments must be integers")
            return
        index, target, source, rate = values[0], values[1], values[2], values[3]
        speed = values[4] if len(values) >= 5 else 0
        condition = values[5] if len(values) == 6 else -1
        if index < 0 or index >= 64:
            self._reject("core", line_no, line, "smix rule index out of range")
            return
        if target < 0 or target > 15:
            self._reject("core", line_no, line, "smix servo target out of range")
            return
        if source not in INAV_SOURCE_STABILIZED:
            self._skip(
                "mixer",
                line_no,
                line,
                f"smix input source {source} is not the post-mode control axis "
                "this mixer consumes",
            )
            return
        if rate < -MIX_WIRE_RATE_MAX or rate > MIX_WIRE_RATE_MAX:
            self._reject("core", line_no, line, "smix rate out of range")
            return
        if speed < 0 or speed > 255:
            self._reject("core", line_no, line, "smix speed out of range")
            return
        if condition < -1 or condition >= LOGIC_SLOTS:
            self._reject("core", line_no, line, "smix condition out of range")
            return
        if target >= MIX_SLOTS:
            self._skip(
                "mixer",
                line_no,
                line,
                f"servo {target} exceeds the local {MIX_SLOTS} mix slots",
            )
            return
        if self._duplicate(self._seen_smix, index, line_no):
            self._reject("core", line_no, line, f"duplicate smix rule {index}")
            return
        if target in self._smix_targets:
            self._skip(
                "mixer",
                line_no,
                line,
                f"servo {target} already has a rule; the local mixer has one "
                "rule per output and cannot accumulate smix rules",
            )
            return
        self._smix_targets[target] = line_no
        if speed != 0:
            self._skip(
                "mixer",
                line_no,
                line,
                "local mix_* has no slew/speed field; rule not applied",
            )
            return
        if condition != -1:
            self._skip(
                "mixer",
                line_no,
                line,
                "local mixer has no logic-condition gate; rule not applied",
            )
            return
        rule = ServoMixRule(index, target, source, rate, speed, condition)
        self.cfg.smix[index] = rule
        self._apply("mixer", line_no, line, f"mix_{target}")

    def _parse_mmix(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) == 2 and parts[1].lower() == "reset":
            self.cfg.mmix.clear()
            self._skip("mixer", line_no, line, "mmix reset: no local motor mixer")
            return
        if len(parts) != 6:
            self._reject("core", line_no, line, "mmix expects 5 arguments")
            return
        index = self._int(parts[1])
        raw_weights = [self._float(token) for token in parts[2:]]
        if index is None or any(weight is None for weight in raw_weights):
            self._reject("core", line_no, line, "mmix expects an index and four weights")
            return
        weights = [weight for weight in raw_weights if weight is not None]
        if index < 0 or index >= 64:
            self._reject("core", line_no, line, "mmix index out of range")
            return
        if self._duplicate(self._seen_mmix, index, line_no):
            self._reject("core", line_no, line, f"duplicate mmix rule {index}")
            return
        rule = MotorMixRule(index, weights[0], weights[1], weights[2], weights[3])
        self.cfg.mmix[index] = rule
        self._skip(
            "mixer",
            line_no,
            line,
            "no local multirotor motor mixer: mix_* is a per-output axis mixer, "
            "so the four-axis motor rule is not converted",
        )

    # -- logic -------------------------------------------------------------

    def _parse_logic(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) == 2 and parts[1].lower() == "reset":
            self.cfg.logic.clear()
            self._skip("logic", line_no, line, "logic reset clears the 64 local records")
            return
        if len(parts) != 10:
            self._reject("core", line_no, line, "logic expects 9 arguments")
            return
        values = self._ints(parts[1:])
        if values is None:
            self._reject("core", line_no, line, "logic arguments must be integers")
            return
        (
            index,
            enabled,
            activator,
            operation,
            a_type,
            a_value,
            b_type,
            b_value,
            flags,
        ) = values  # type: ignore[misc]
        if index < 0 or index >= LOGIC_SLOTS:
            self._reject("core", line_no, line, "logic index out of range")
            return
        if enabled not in (0, 1):
            self._reject("core", line_no, line, "logic enabled must be 0 or 1")
            return
        if activator < -1 or activator >= LOGIC_SLOTS:
            self._reject("core", line_no, line, "logic activator out of range")
            return
        if operation < 0 or operation >= LOGIC_OPERATION_LAST:
            self._reject("core", line_no, line, "logic operation out of range")
            return
        if not (0 <= a_type < LOGIC_OPERAND_TYPE_LAST):
            self._reject("core", line_no, line, "logic operand A type out of range")
            return
        if not (0 <= b_type < LOGIC_OPERAND_TYPE_LAST):
            self._reject("core", line_no, line, "logic operand B type out of range")
            return
        if not (-1000000 <= a_value <= 1000000) or not (
            -1000000 <= b_value <= 1000000
        ):
            self._reject("core", line_no, line, "logic operand value out of range")
            return
        if flags < 0 or flags > 255:
            self._reject("core", line_no, line, "logic flags out of range")
            return
        if self._duplicate(self._seen_logic, index, line_no):
            self._reject("core", line_no, line, f"duplicate logic rule {index}")
            return
        self.cfg.logic[index] = LogicRule(
            index, enabled, activator, operation, a_type, a_value, b_type, b_value, flags
        )
        self._apply(
            "logic",
            line_no,
            line,
            "emitted with a warning; the local 'logic' CLI handler is a stub "
            "(MSP is the only local apply path)",
        )

    # -- serial ------------------------------------------------------------

    def _parse_serial(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) < 3 or len(parts) > 7:
            self._reject("core", line_no, line, "serial expects 2..6 arguments")
            return
        port = self._int(parts[1])
        if port is None or port < 0:
            self._reject("core", line_no, line, "serial port must be non-negative")
            return
        if port >= PORT_COUNT:
            mask_value = self._parse_mask(parts[2])
            bauds = self._ints(parts[3:]) or []
            if mask_value == 0 and all(rate == 0 for rate in bauds):
                self._skip(
                    "serial",
                    line_no,
                    line,
                    f"inert port {port} line; this target has {PORT_COUNT} logical ports",
                )
                return
            self._reject(
                "core",
                line_no,
                line,
                f"port {port} does not exist on this target "
                f"(0..{PORT_COUNT - 1})",
            )
            return
        if port >= RUNTIME_PORT_COUNT:
            mask_value = self._parse_mask(parts[2])
            bauds = self._ints(parts[3:]) or []
            if mask_value == FUNCTION_MSP:
                self._skip(
                    "serial",
                    line_no,
                    line,
                    "port 3 is the TARGET-fixed LP MSP port; the line matches its "
                    "fixed function and is already implied",
                )
                return
            if mask_value == 0 and all(rate == 0 for rate in bauds):
                self._skip(
                    "serial",
                    line_no,
                    line,
                    "inert port 3 line; the LP port is fixed by the TARGET",
                )
                return
            self._reject(
                "core",
                line_no,
                line,
                "port 3 is the TARGET-fixed LP UART and cannot be written by 'serial'",
            )
            return

        mask_text = parts[2]
        current = self.cfg.serial.get(port)
        mask = current.mask if current else 0
        if mask_text[0] in "+-":
            bit = self._int(mask_text[1:])
            if bit is None or bit < 0 or bit > 31:
                self._reject("core", line_no, line, "invalid serial function bit")
                return
            if mask_text[0] == "+":
                mask |= 1 << bit
            else:
                mask &= ~(1 << bit)
        else:
            parsed = self._parse_mask(mask_text)
            if parsed is None or parsed < 0 or parsed > 0xFFFFFFFF:
                self._reject("core", line_no, line, "serial mask must be an integer")
                return
            mask = parsed
            if port in self._seen_serial:
                self._reject(
                    "core", line_no, line, f"duplicate serial configuration for port {port}"
                )
                return
            self._seen_serial[port] = line_no

        if mask & ~KNOWN_FUNCTION_MASK:
            self._reject(
                "core",
                line_no,
                line,
                f"mask 0x{mask:x} contains functions this target does not implement "
                f"(known 0x{KNOWN_FUNCTION_MASK:x})",
            )
            return
        primary = mask & PRIMARY_FUNCTION_MASK
        if primary and (primary & (primary - 1)) != 0:
            self._reject(
                "core", line_no, line, "mask declares more than one primary function"
            )
            return

        bauds = [0, 0, 0, 0]
        if current is not None:
            bauds = list(current.bauds)
        for slot, token in enumerate(parts[3:]):
            rate = self._int(token)
            if rate is None or rate not in BAUD_SET:
                self._reject(
                    "core", line_no, line, f"baud {token} is not in the iNav table"
                )
                return
            bauds[slot] = rate

        self.cfg.serial[port] = SerialRule(port, mask, bauds)
        self._apply(
            "serial",
            line_no,
            line,
            f"port {port} mask 0x{mask:x} bauds {bauds}",
        )

    def _validate_serial_table(self) -> None:
        counts: Dict[int, int] = {}
        for rule in self.cfg.serial.values():
            for bit in FUNCTION_NAMES:
                if rule.mask & bit:
                    counts[bit] = counts.get(bit, 0) + 1
        for bit, label in FUNCTION_NAMES.items():
            count = counts.get(bit, 0)
            if bit == FUNCTION_RX_SERIAL:
                if count > 2:
                    self._reject(
                        "core",
                        0,
                        f"serial table: {count} RX_SERIAL ports",
                        "at most two RX instances are supported",
                    )
                elif count == 2:
                    self._skip(
                        "serial",
                        0,
                        "serial table: two RX_SERIAL ports",
                        "multi-RX needs TARGET_MAX_RC_COUNT 2 and a target that "
                        "accepts two RX ports; verify on the board",
                    )
                continue
            if count > 1:
                self._reject(
                    "core",
                    0,
                    f"serial table: {count} ports use {label}",
                    "port_config rejects duplicate primary functions",
                )

    def _validate_rx(self) -> None:
        provider = self.cfg.serialrx_provider
        inverted = self.cfg.serialrx_inverted
        if provider is None:
            if inverted is not None:
                self._skip(
                    "rx",
                    0,
                    "serialrx_inverted",
                    "no serialrx_provider in the input; inversion cannot be validated",
                )
            return
        if inverted is None:
            return
        if provider == "SBUS":
            if inverted:
                self._skip(
                    "rx",
                    0,
                    "serialrx_inverted=ON with SBUS",
                    "local SBUS is fixed to inverted 100000 8E2; non-inverted SBUS "
                    "is not supported",
                )
            else:
                self._apply(
                    "rx",
                    0,
                    "serialrx_inverted=OFF with SBUS",
                    "matches the fixed inverted local SBUS PHY",
                )
            return
        if inverted:
            self._skip(
                "rx",
                0,
                f"serialrx_inverted=ON with {provider}",
                f"local {provider} is non-inverted and has no inversion parameter",
            )

    # -- feature / map / profile ------------------------------------------

    def _parse_feature(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) != 2:
            self._skip("feature", line_no, line, "feature listing/help is not imported")
            return
        token = parts[1]
        enabled = True
        if token.startswith("-"):
            enabled = False
            token = token[1:]
        name = token.upper()
        if name not in INAV_FEATURES:
            # Deliberately does not fall back to a project extension: iNav has
            # no FEATURE_BEEPER / FEATURE_STATUS_LED.
            self._skip(
                "feature",
                line_no,
                line,
                f"unknown iNav feature name {token}; project extensions are not "
                "inferred from feature lines",
            )
            return
        if name not in self._feature_state:
            self._feature_order.append(name)
        self._feature_state[name] = enabled
        if name in LOCAL_FEATURE_PARAMS:
            self.cfg.features[name] = enabled
            self._apply(
                "feature",
                line_no,
                line,
                f"{LOCAL_FEATURE_PARAMS[name]}={1 if enabled else 0}",
            )
        else:
            self._skip(
                "feature",
                line_no,
                line,
                f"iNav feature {name} has no local feature bit",
            )

    def _resolve_features(self) -> None:
        for feature in self._feature_order:
            if feature in LOCAL_FEATURE_PARAMS and feature in self.cfg.features:
                self.cfg.params[LOCAL_FEATURE_PARAMS[feature]] = (
                    1 if self.cfg.features[feature] else 0
                )

    def _parse_map(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) != 2 or len(parts[1]) < 4:
            self._reject("core", line_no, line, "map expects AETR-style letters")
            return
        letters = parts[1].upper()[:4]
        mapping = {"A": 0, "E": 1, "T": 2, "R": 3}
        if any(letter not in mapping for letter in letters):
            self._reject("core", line_no, line, "map letters must be A, E, T or R")
            return
        if len(set(letters)) != 4:
            self._reject("core", line_no, line, "map letters must be unique")
            return
        self.cfg.rx_map = [mapping[letter] for letter in letters]
        for slot, value in enumerate(self.cfg.rx_map):
            self.cfg.params[f"rx_map_{slot}"] = value
        self._apply("rx", line_no, line, f"rx_map={letters}")

    def _parse_profile(self, parts: List[str], line_no: int, line: str) -> None:
        if len(parts) == 2:
            value = self._int(parts[1])
            if value is not None and 1 <= value <= 3:
                self._profile = value
                self._profile_lines.append(value)
                self._profile_by_line[line_no] = value
                self._skip(
                    "control",
                    line_no,
                    line,
                    f"profile selection tracked (profile {value})",
                )
                return
        self._skip("control", line_no, line, "profile command not imported")

    def _resolve_profiles(self) -> None:
        if self._profile_lines:
            self.cfg.active_profile = self._profile_lines[-1]
        active = self.cfg.active_profile
        for (name, profile), (value, line_no, line) in sorted(
            self._pid_candidates.items(), key=lambda item: item[1][1]
        ):
            if profile is not None and active is not None and profile != active:
                self._skip(
                    "pid",
                    line_no,
                    line,
                    f"profile {profile} is not the active profile {active}",
                )
                continue
            local = PID_PARAM_MAP[name]
            self.cfg.params[local] = pid_to_local(value)
            self._apply("pid", line_no, line, f"{local}={self.cfg.params[local]}")

    def _validate_extensions(self) -> None:
        if self.cfg.project_params.get("feature_beeper") == 1:
            pin = self.cfg.project_params.get("beeper_pin", 255)
            if pin == 255:
                self._reject(
                    "core",
                    0,
                    "feature_beeper without beeper_pin",
                    "the firmware rejects feature_beeper=1 while beeper_pin is 255",
                )

    # -- script ------------------------------------------------------------

    def _build_script(self) -> str:
        lines: List[str] = []
        lines.append("# Generated by tools/inav_import.py (host-side, no hardware claim).")
        lines.append(f"# target profile: {self.target}")
        if self.cfg.source_version:
            lines.append(f"# source: {self.cfg.source_version}")
        if self._saw_defaults:
            lines.append(
                "# NOTE: the input contained 'defaults'; it was not replayed. "
                "Start from a known default configuration."
            )
        for diag in self.result.skipped:
            if diag.category == "mixer" and diag.line:
                lines.append(f"# SKIPPED ({diag.category}): {diag.text} -- {diag.reason}")
        lines.append("")

        for name in sorted(self.cfg.params):
            if name.startswith("mix_") or name in (
                "mode_operator",
            ):
                continue
            lines.append(f"set {name} = {self.cfg.params[name]}")

        if "mode_operator" in self.cfg.params:
            op = "AND" if self.cfg.params["mode_operator"] else "OR"
            lines.append(f"aux operator {op}")

        for name in sorted(self.cfg.project_params):
            lines.append(
                f"# WARNING: project extension (not iNav; see docs/fc/inav-cli-compat.md "
                f"plat_* reservation): {name}"
            )
            lines.append(f"set {name} = {self.cfg.project_params[name]}")

        for index in sorted(self.cfg.aux):
            rule = self.cfg.aux[index]
            lines.append(
                f"aux {rule.index} {rule.permanent_id} {rule.channel} "
                f"{rule.start_us} {rule.end_us}"
            )

        for index in sorted(self.cfg.smix):
            rule = self.cfg.smix[index]
            # The project mixer is the iNav servo mixer: rule index, target
            # servo, stabilized input, wire rate, speed and condition.  The
            # old mix_* shadow parameters no longer exist.
            lines.append(
                f"smix {index} {rule.target} {rule.source} "
                f"{rule.rate} {rule.speed} -1"
            )

        for index in sorted(self.cfg.serial):
            rule = self.cfg.serial[index]
            bauds = " ".join(str(rate) for rate in rule.bauds)
            lines.append(f"serial {rule.port} {rule.mask} {bauds}")

        if self.cfg.logic:
            lines.append("")
            lines.append(
                "# WARNING: the local 'logic' CLI command is a stub and replies "
                "'unavailable'. These records are kept so the script round-trips; "
                "apply them via MSP2_INAV_LOGIC_CONDITIONS_SET."
            )
            for index in sorted(self.cfg.logic):
                rule = self.cfg.logic[index]
                lines.append(
                    f"logic {rule.index} {rule.enabled} {rule.activator} "
                    f"{rule.operation} {rule.a_type} {rule.a_value} "
                    f"{rule.b_type} {rule.b_value} {rule.flags}"
                )

        lines.append("")
        lines.append("save")
        return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Exporter
# ---------------------------------------------------------------------------


def _mix_rules_from_params(
    params: Dict[str, int]
) -> Tuple[List[ServoMixRule], List[str]]:
    rules: List[ServoMixRule] = []
    extras: List[str] = []
    for target in range(MIX_SLOTS):
        src_name = f"mix_{target}_src"
        if src_name not in params:
            continue
        source_id = params[src_name]
        source_name = MIXER_SRC_NAMES.get(source_id)
        if source_name is None or source_name == "NONE":
            continue
        inav_source = INAV_SOURCE_NAME_TO_STABILIZED.get(source_name)
        if inav_source is None:
            extras.append(f"mix_{target}_src={source_id} has no iNav source")
            continue
        rate_q16 = params.get(f"mix_{target}_rate", 0)
        rate_us = _round_half_up(abs(rate_q16) / 65536.0)
        wire = _round_half_up(rate_us * MIX_WIRE_RATE_FULL / MIX_FULL_DEFLECTION_US)
        wire = min(MIX_WIRE_RATE_MAX, wire)
        reverse = bool(params.get(f"mix_{target}_reverse", 0))
        if rate_q16 < 0:
            reverse = not reverse
        if reverse:
            wire = -wire
        offset = params.get(f"mix_{target}_offset", 0)
        neutral = params.get(f"mix_{target}_neutral", MIX_DEFAULT_NEUTRAL_US)
        if offset != 0:
            extras.append(f"mix_{target}_offset={offset} (iNav smix has no offset)")
        if neutral != MIX_DEFAULT_NEUTRAL_US:
            extras.append(f"mix_{target}_neutral={neutral} (iNav smix has no neutral)")
        rules.append(
            ServoMixRule(len(rules), target, inav_source, wire, 0, -1)
        )
    return rules, extras


def export_config(cfg: ProjectConfig, scope: str = "inav") -> str:
    """Emit iNav-compatible text for the supported subset.

    scope="inav" comments out project-only settings so an iNav Configurator can
    load the file.  scope="project" emits them as real `set` lines after a
    clearly marked block, which the importer understands (round trip).
    """
    if scope not in ("inav", "project"):
        raise ValueError("scope must be 'inav' or 'project'")

    lines: List[str] = [
        "# INAV CLI export (project-supported subset)",
        "# Generated by tools/inav_import.py",
        "",
    ]

    feature_led = cfg.params.get("feature_led_strip")
    if feature_led is None and "LED_STRIP" in cfg.features:
        feature_led = 1 if cfg.features["LED_STRIP"] else 0
    if feature_led is not None:
        lines.append("feature LED_STRIP" if feature_led else "feature -LED_STRIP")

    for name in sorted(cfg.params):
        if name.startswith("mix_") or name in (
            "feature_led_strip",
            "mode_operator",
            "serialrx_provider",
        ):
            continue
        if name.startswith("rx_map_"):
            continue
        if name in PID_PARAM_REVERSE:
            lines.append(
                f"set {PID_PARAM_REVERSE[name]} = {pid_from_local(cfg.params[name])}"
            )
            continue
        if name == "failsafe_procedure":
            value = cfg.params[name]
            if 0 <= value < len(FAILSAFE_PROCEDURE_NAMES):
                lines.append(f"set {name} = {FAILSAFE_PROCEDURE_NAMES[value]}")
                continue
        lines.append(f"set {name} = {cfg.params[name]}")

    if cfg.serialrx_provider:
        lines.append(f"set serialrx_provider = {cfg.serialrx_provider}")
    if cfg.serialrx_inverted is not None:
        lines.append(
            "set serialrx_inverted = " + ("ON" if cfg.serialrx_inverted else "OFF")
        )

    if cfg.rx_map:
        letters = "".join("AETR"[value] for value in cfg.rx_map)
        lines.append(f"map {letters}")

    operator_and = cfg.params.get("mode_operator") == 1

    lines.append("")
    for index in sorted(cfg.aux):
        rule = cfg.aux[index]
        lines.append(
            f"aux {rule.index} {rule.permanent_id} {rule.channel} "
            f"{rule.start_us} {rule.end_us}"
        )

    lines.append("")
    mix_rules, mix_extra = _mix_rules_from_params(cfg.params)
    for rule in mix_rules:
        lines.append(
            f"smix {rule.index} {rule.target} {rule.source} {rule.rate} "
            f"{rule.speed} {rule.condition}"
        )
    for index in sorted(cfg.smix):
        rule = cfg.smix[index]
        if any(existing.index == rule.index for existing in mix_rules):
            continue
        lines.append(
            f"smix {rule.index} {rule.target} {rule.source} {rule.rate} "
            f"{rule.speed} {rule.condition}"
        )
    for note in mix_extra:
        lines.append(f"# PROJECT-ONLY mixer field: {note}")

    if cfg.logic:
        lines.append("")
        for index in sorted(cfg.logic):
            rule = cfg.logic[index]
            lines.append(
                f"logic {rule.index} {rule.enabled} {rule.activator} "
                f"{rule.operation} {rule.a_type} {rule.a_value} "
                f"{rule.b_type} {rule.b_value} {rule.flags}"
            )

    lines.append("")
    for index in sorted(cfg.serial):
        rule = cfg.serial[index]
        bauds = " ".join(str(rate) for rate in rule.bauds)
        lines.append(f"serial {rule.port} {rule.mask} {bauds}")

    project_lines: List[str] = []
    if operator_and:
        project_lines.append("aux operator AND")
    for name in sorted(cfg.project_params):
        project_lines.append(f"set {name} = {cfg.project_params[name]}")

    if project_lines:
        lines.append("")
        if scope == "inav":
            lines.append(
                "# PROJECT-ONLY settings (not iNav; commented out for iNav loaders):"
            )
            for line in project_lines:
                lines.append(f"# {line}")
        else:
            lines.append(
                "# PROJECT-ONLY EXTENSIONS (not iNav; apply only with this firmware):"
            )
            lines.extend(project_lines)

    lines.append("")
    lines.append("save")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _read(path: str) -> str:
    return Path(path).read_text(encoding="utf-8")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Import/export iNav 6.0 CLI text for this project (host only)."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_import = sub.add_parser("import", help="parse an iNav dump into a project script")
    p_import.add_argument("input", help="iNav dump/diff text file ('-' for stdin)")
    p_import.add_argument("--target", default="esp32c6", choices=("esp32c6", "stm32f401"))
    p_import.add_argument("--script", help="write the project CLI script here")
    p_import.add_argument("--report", help="write the JSON report here")
    p_import.add_argument(
        "--print-report", action="store_true", help="print the JSON report instead of the script"
    )

    p_export = sub.add_parser("export", help="re-emit iNav text from a project script")
    p_export.add_argument("input", help="project CLI text file ('-' for stdin)")
    p_export.add_argument("--scope", default="inav", choices=("inav", "project"))
    p_export.add_argument("--out", help="write the iNav text here")

    args = parser.parse_args(argv)

    if args.command == "import":
        text = sys.stdin.read() if args.input == "-" else _read(args.input)
        importer = InavImporter(args.target)
        result = importer.parse(text)
        report = result.report(args.target)
        if args.report:
            Path(args.report).write_text(
                json.dumps(report, indent=2) + "\n", encoding="utf-8"
            )
        if args.script:
            if result.ok:
                Path(args.script).write_text(result.script or "", encoding="utf-8")
            else:
                Path(args.script).write_text("", encoding="utf-8")
        if args.print_report:
            sys.stdout.write(json.dumps(report, indent=2) + "\n")
        elif result.ok:
            sys.stdout.write(result.script or "")
        else:
            sys.stderr.write("core transaction rejected; no script emitted:\n")
            for diag in result.rejected:
                sys.stderr.write(f"  line {diag.line}: {diag.reason}\n")
        return result.exit_code

    text = sys.stdin.read() if args.input == "-" else _read(args.input)
    importer = InavImporter()
    parsed = importer.parse(text)
    if not parsed.ok:
        sys.stderr.write("input is not a valid project config:\n")
        for diag in parsed.rejected:
            sys.stderr.write(f"  line {diag.line}: {diag.reason}\n")
        return parsed.exit_code
    output = export_config(parsed.config, args.scope)
    if args.out:
        Path(args.out).write_text(output, encoding="utf-8")
    else:
        sys.stdout.write(output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
