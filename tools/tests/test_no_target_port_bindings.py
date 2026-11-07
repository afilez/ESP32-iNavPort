"""WS6 guard: drivers must not reintroduce a TARGET_* UART port binding.

The runtime serial usage table is the only binding source for driver code.
Only the two documented compatibility wrappers may still name a target port:

  - main/bridge/crsf_bridge.c: TARGET_CRSF_ESC_PORT (no CRSF-ESC function bit)
  - main/protocol/ibus/ibus_slave.c: TARGET_IBUS_SLAVE_PORT (bridge default)

Target headers and main/config/port_config_defaults.h legitimately read these
macros; they are outside the scanned driver roots.
"""

import re
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parent.parent
ROOT = TOOLS.parent

DRIVER_DIRS = (
    "main/rx",
    "main/protocol",
    "main/nav",
    "main/telemetry",
    "main/bridge",
)
DRIVER_FILES = ("main/uart/serial_port.c",)

PORT_MACRO = re.compile(
    r"\bTARGET_(?:"
    r"PORT[0-9]+_(?:TX|RX|BAUD|RX_BUF|TX_BUF|OPEN_DRAIN)"
    r"|LP_UART_(?:TX|RX|BAUD|RX_BUF)"
    r"|MSP_PORT|CRSF_PORT|CRSF_ESC_PORT|IBUS_PORT|IBUS_SLAVE_PORT|IBUS_ESC_PORT"
    r")\b"
)

WAIVERS = {
    "main/bridge/crsf_bridge.c": {"TARGET_CRSF_ESC_PORT"},
    "main/protocol/ibus/ibus_slave.c": {"TARGET_IBUS_SLAVE_PORT"},
}


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", "", text)


def scan_text(text, relpath):
    hits = []
    waived = WAIVERS.get(relpath, set())
    for match in PORT_MACRO.finditer(strip_comments(text)):
        macro = match.group(0)
        if macro in waived:
            continue
        hits.append((relpath, macro))
    return hits


def driver_sources():
    paths = []
    for root in DRIVER_DIRS:
        base = ROOT / root
        if base.is_dir():
            paths.extend(
                sorted(
                    path
                    for path in base.rglob("*")
                    if path.suffix in (".c", ".h")
                )
            )
    paths.extend(ROOT / rel for rel in DRIVER_FILES)
    return paths


def scan_tree():
    hits = []
    for path in driver_sources():
        relpath = path.relative_to(ROOT).as_posix()
        hits.extend(scan_text(path.read_text(encoding="utf-8"), relpath))
    return hits


class TestTargetPortBindings(unittest.TestCase):
    def test_checked_in_drivers_have_no_unwaived_port_binding(self):
        hits = scan_tree()
        self.assertEqual([], hits, f"target port bindings in drivers: {hits}")

    def test_new_binding_is_detected(self):
        hits = scan_text("#define X (TARGET_MSP_PORT)\n", "main/rx/example.c")
        self.assertEqual([("main/rx/example.c", "TARGET_MSP_PORT")], hits)

    def test_waived_compatibility_wrappers_are_allowed(self):
        self.assertEqual(
            [], scan_text("#define X TARGET_CRSF_ESC_PORT\n",
                          "main/bridge/crsf_bridge.c")
        )
        self.assertEqual(
            [], scan_text("#define X TARGET_IBUS_SLAVE_PORT\n",
                          "main/protocol/ibus/ibus_slave.c")
        )

    def test_comments_and_feature_macros_are_ignored(self):
        text = (
            "/* TARGET_MSP_PORT is prohibited here */\n"
            "// TARGET_CRSF_PORT too\n"
            "#if defined(TARGET_CRSF_TELEMETRY)\n"
            "#if defined(TARGET_IBUS_MASTER)\n"
            "#if TARGET_LP_UART\n"
            "#if TARGET_PORT1_ENABLE\n"
        )
        self.assertEqual([], scan_text(text, "main/nav/example.c"))


class TestFcMspWiring(unittest.TestCase):
    def test_fc_main_uses_the_runtime_msp_service(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        self.assertIn("mspSerialInit(", text)
        self.assertIn("mspSerialProcess(", text)
        self.assertNotIn("uartReadMSP(", text)
        self.assertNotIn("uartWriteCRSFReceiver(", text)


class TestFcIbusWiring(unittest.TestCase):
    def test_fc_main_wires_the_ibus_masters(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        self.assertIn("ibusMasterInit(", text)
        self.assertIn("ibusMasterProcess(", text)
        self.assertIn(
            "ibusEscProcess(fcBridgeGetChannels(), rcOutputIsArmed())", text
        )
        self.assertIn("escSensorUpdate(", text)


if __name__ == "__main__":
    unittest.main()
