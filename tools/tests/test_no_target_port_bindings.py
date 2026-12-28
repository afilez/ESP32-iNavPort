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


class TestFcRxWiring(unittest.TestCase):
    def test_fc_main_pumps_the_receiver_every_control_cycle(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        # iNav TASK_RX (fc_tasks.c:528-534) runs every scheduler cycle, so the
        # HIL RC frame reaches the output layer without a SERIAL_RX endpoint.
        self.assertIn("rxProcess();", text)

    def test_rx_dispatches_the_jetiexbus_provider(self):
        text = strip_comments(
            (ROOT / "main" / "rx" / "rx.c").read_text(encoding="utf-8")
        )
        self.assertIn("RX_PROVIDER_JETIEXBUS", text)
        self.assertIn("jetiExbusRxInit(", text)

    def test_uart_manager_uses_the_shared_bus_open_drain_predicate(self):
        text = strip_comments(
            (ROOT / "main" / "uart" / "uart_manager.c").read_text(
                encoding="utf-8"
            )
        )
        self.assertIn("uartProviderUsesSharedBus(", text)


class TestFcJetiWiring(unittest.TestCase):
    def test_fc_main_registers_the_rx_jeti_slot(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        self.assertIn('schedulerRegister("rx-jeti"', text)
        self.assertIn("JETIEXBUS RX requires a reboot", text)
        self.assertIn("rxServiceJeti();", text)
        self.assertIn("jetiTelemProcess();", text)
        self.assertIn("s_rxJetiSlotRegistered", text)
        self.assertIn("JETI RX service registration failed", text)
        task_guard = text.index('"rx-jeti"')
        provider_guard = text.rindex(
            "serialRxProviderActive(&portCfg, PORT_PROVIDER_JETIEXBUS)",
            0,
            task_guard,
        )
        self.assertLess(provider_guard, task_guard)

    def test_fc_main_initialises_jeti_telemetry_after_battery_before_scheduler(
        self,
    ):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        self.assertEqual(2, text.count("jetiTelemInit();"))
        fc_main = text.index("void fcMain(void)")
        battery = text.index("batteryInit();", fc_main)
        scheduler = text.index("schedulerRegister(", battery)
        scheduler_start = text.index("schedulerStart()", fc_main)
        jeti_init = text.index("jetiTelemInit();", fc_main)
        self.assertLess(battery, jeti_init)
        self.assertLess(jeti_init, scheduler)
        self.assertLess(jeti_init, scheduler_start)


class TestFcIbusWiring(unittest.TestCase):
    def test_fc_main_keeps_the_ibus_receiver_and_master_separate(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        # Accessory gating is a module; fc_main never calls the master
        # primitives directly.
        self.assertIn("ibusMasterServiceConfigure(", text)
        self.assertIn("ibusMasterServiceInit(", text)
        self.assertIn("ibusMasterServiceProcess(", text)
        self.assertNotIn("ibusMasterInit(", text)
        self.assertNotIn("ibusMasterProcess(", text)
        self.assertNotIn("ibusService", text)
        self.assertIn("escSensorUpdate(", text)

        # The receiver slot calls rxServiceIbus directly, on its own task.
        self.assertIn("rxServiceIbus();", text)
        self.assertIn('schedulerRegister("rx-ibus"', text)
        self.assertIn('schedulerRegister("ibus-master"', text)
        rx_guard = text.index('"rx-ibus"')
        master_guard = text.index('"ibus-master"')
        self.assertLess(
            text.index("serialRxProviderActive(&portCfg, PORT_PROVIDER_IBUS)"),
            rx_guard,
        )
        self.assertLess(
            text.index(
                "portFunctionActive(&portCfg, PORT_FUNCTION_IBUS_MASTER)"
            ),
            master_guard,
        )

    def test_fc_main_refuses_a_remap_that_needs_an_unregistered_task(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        self.assertIn("!s_rxIbusSlotRegistered", text)
        self.assertIn("IBUS RX requires a reboot", text)
        self.assertIn("!s_ibusMasterSlotRegistered", text)
        self.assertIn("IBUS master requires a reboot", text)

    def test_ibus_master_service_is_not_in_the_telemetry_slot(self):
        text = strip_comments(
            (ROOT / "main" / "fc_main.c").read_text(encoding="utf-8")
        )
        telemetry = text.index("static void telemetrySlot")
        next_function = text.index("static uint32_t s_fwAltLastUs")
        self.assertNotIn(
            "ibusMasterServiceProcess(", text[telemetry:next_function]
        )


if __name__ == "__main__":
    unittest.main()
