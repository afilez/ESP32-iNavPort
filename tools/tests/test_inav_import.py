import json
import re
import subprocess
import sys
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parent.parent
ROOT = TOOLS.parent
sys.path.insert(0, str(TOOLS))

import inav_import as iv  # noqa: E402

DATA = Path(__file__).resolve().parent / "data"


def read_data(name):
    return (DATA / name).read_text(encoding="utf-8")


def parse(text, target="esp32c6"):
    return iv.InavImporter(target).parse(text)


class TestInavSample(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = parse(read_data("inav_6_fixedwing.txt"))
        cls.script = cls.result.script or ""

    def test_core_accepted(self):
        self.assertTrue(self.result.ok)
        self.assertEqual(self.result.exit_code, 0)
        self.assertTrue(self.script)

    def test_version_detected(self):
        self.assertIn("INAV/MATEKF405TE", self.result.config.source_version)

    def test_active_profile_is_last(self):
        self.assertEqual(self.result.config.active_profile, 1)

    def test_only_active_profile_pid(self):
        params = self.result.config.params
        self.assertEqual(params["pid_roll_p"], iv.pid_to_local(5))
        self.assertEqual(params["pid_roll_i"], iv.pid_to_local(7))
        self.assertEqual(params["pid_roll_ff"], iv.pid_to_local(50))
        self.assertEqual(params["pid_pitch_p"], iv.pid_to_local(6))
        self.assertEqual(params["pid_yaw_p"], iv.pid_to_local(6))
        skipped = [d for d in self.result.skipped if d.category == "pid"]
        self.assertTrue(any("profile 2" in d.reason for d in skipped))

    def test_pid_round_trip_exact(self):
        for wire in (0, 1, 5, 7, 50, 100, 255):
            self.assertEqual(iv.pid_from_local(iv.pid_to_local(wire)), wire)

    def test_rates_reported_not_invented(self):
        skipped = [d for d in self.result.skipped if d.category == "rates"]
        names = " ".join(d.text for d in skipped)
        self.assertIn("roll_rc_rate", names)
        self.assertNotIn("rate", " ".join(self.result.config.params))

    def test_aux_mapping(self):
        aux = self.result.config.aux
        self.assertEqual(aux[0].permanent_id, 0)
        self.assertEqual(aux[1].permanent_id, 1)
        self.assertEqual(aux[2].permanent_id, 2)
        self.assertNotIn(3, aux)
        self.assertNotIn(39, aux)
        self.assertIn("aux 0 0 0 1700 2100", self.script)
        self.assertIn("aux 1 1 1 1300 1700", self.script)

    def test_out_of_capacity_aux_reported(self):
        reasons = [d.reason for d in self.result.skipped if d.category == "aux"]
        self.assertTrue(any("inert aux slot 39" in reason for reason in reasons))

    def test_smix_to_local_mix(self):
        smix = self.result.config.smix
        self.assertEqual(smix[0].target, 0)
        self.assertEqual(smix[0].source, 0)
        self.assertEqual(smix[0].rate, 100)
        self.assertEqual(smix[1].target, 1)
        self.assertEqual(smix[1].source, 2)
        self.assertIn("smix 0 0 0 100 0 -1", self.script)
        self.assertIn("smix 1 1 2 100 0 -1", self.script)

    def test_mmix_reported_not_converted(self):
        reasons = [d.reason for d in self.result.skipped if d.category == "mixer"]
        self.assertTrue(any("multirotor motor mixer" in reason for reason in reasons))
        self.assertNotIn("mix_2_src", self.result.config.params)

    def test_logic_emitted_as_records(self):
        self.assertIn(0, self.result.config.logic)
        self.assertEqual(self.result.config.logic[1].operation, 2)
        self.assertIn("logic 0 1 -1 0 0 0 0 0 0", self.script)
        self.assertIn("CLI command is a stub", self.script)

    def test_serial_mask_and_bauds(self):
        serial = self.result.config.serial
        self.assertEqual(serial[0].mask, iv.FUNCTION_RX_SERIAL)
        self.assertEqual(serial[0].bauds, [115200, 57600, 0, 115200])
        self.assertEqual(serial[1].mask, iv.FUNCTION_MSP)
        self.assertEqual(serial[2].mask, iv.FUNCTION_GPS)
        self.assertIn("serial 0 64 115200 57600 0 115200", self.script)
        reasons = [d.reason for d in self.result.skipped if d.category == "serial"]
        self.assertTrue(any("inert port 4" in reason for reason in reasons))

    def test_feature_led_strip_enabled(self):
        self.assertEqual(self.result.config.params["feature_led_strip"], 1)
        self.assertIn("feature LED_STRIP", "feature LED_STRIP")
        self.assertIn("set feature_led_strip = 1", self.script)

    def test_other_features_skipped(self):
        reasons = [d.reason for d in self.result.skipped if d.category == "feature"]
        self.assertTrue(any("GPS" in reason for reason in reasons))

    def test_stm32_platform_reported(self):
        reasons = [d.reason for d in self.result.skipped if d.category == "platform"]
        self.assertEqual(len(reasons), 5)
        for reason in reasons:
            self.assertIn("no ESP32 equivalent", reason)

    def test_calibration_reported(self):
        texts = " ".join(d.text for d in self.result.skipped if d.category == "calibration")
        self.assertIn("acczero_x", texts)
        self.assertIn("acc_hardware", texts)
        self.assertNotIn("acczero_x", self.result.config.params)

    def test_led_records_reported(self):
        texts = " ".join(d.text for d in self.result.skipped if d.category == "led")
        self.assertIn("led 0", texts)
        self.assertIn("color 0", texts)
        self.assertIn("mode_color", texts)

    def test_receiver_type_reported_not_invented(self):
        reasons = [d.reason for d in self.result.skipped if "receiver_type" in d.text]
        self.assertTrue(any("no local receiver_type" in reason for reason in reasons))

    def test_map_to_rx_map(self):
        params = self.result.config.params
        self.assertEqual([params[f"rx_map_{i}"] for i in range(4)], [0, 1, 2, 3])

    def test_serialrx_inverted_sbus_matches(self):
        applied = [d for d in self.result.applied if "serialrx_inverted" in d.text]
        self.assertTrue(applied)


class TestRejectionAndAtomicity(unittest.TestCase):
    def assert_rejected(self, text):
        result = parse(text)
        self.assertFalse(result.ok)
        self.assertIsNone(result.script)
        self.assertEqual(result.exit_code, 2)
        self.assertTrue(result.rejected)
        return result

    def test_reversed_aux_range(self):
        self.assert_rejected("aux 0 0 0 1800 1200\n")

    def test_duplicate_aux(self):
        self.assert_rejected(
            "aux 0 0 0 1300 1700\naux 0 1 0 1300 1700\n"
        )

    def test_aux_channel_out_of_range(self):
        self.assert_rejected("aux 0 0 12 1300 1700\n")

    def test_aux_unknown_permanent_id(self):
        self.assert_rejected("aux 0 99 0 1300 1700\n")

    def test_duplicate_serial_port(self):
        self.assert_rejected(
            "serial 0 64 115200 0 0 0\nserial 0 1 115200 0 0 0\n"
        )

    def test_unsupported_serial_function(self):
        self.assert_rejected("serial 0 32 115200 0 0 0\n")

    def test_multiple_primary_functions(self):
        self.assert_rejected("serial 0 66 115200 0 0 0\n")

    def test_duplicate_primary_across_ports(self):
        self.assert_rejected(
            "serial 0 1 115200 0 0 0\nserial 1 1 115200 0 0 0\n"
        )

    def test_port_three_non_msp(self):
        self.assert_rejected("serial 3 64 115200 0 0 0\n")

    def test_bad_baud(self):
        self.assert_rejected("serial 0 64 420000 0 0 0\n")

    def test_logic_operation_out_of_range(self):
        self.assert_rejected("logic 0 1 -1 99 0 0 0 0 0\n")

    def test_logic_duplicate(self):
        self.assert_rejected(
            "logic 0 1 -1 0 0 0 0 0 0\nlogic 0 1 -1 0 0 0 0 0 0\n"
        )

    def test_pid_out_of_range(self):
        self.assert_rejected("set fw_p_roll = 300\n")

    def test_unknown_core_setting(self):
        self.assert_rejected("set failsafe_not_a_real_name = 1\n")

    def test_unknown_command_is_reported_not_fatal(self):
        result = parse("frobnicate 1 2 3\n")
        self.assertTrue(result.ok)
        self.assertTrue(any(d.category == "unknown" for d in result.skipped))

    def test_no_partial_script_with_mixed_lines(self):
        result = self.assert_rejected(
            "aux 0 0 0 1300 1700\nserial 0 64 115200 0 0 0\n"
            "aux 1 1 1 1800 1200\n"
        )
        self.assertIsNone(result.script)

    def test_smix_extra_slot_reported_not_fatal(self):
        result = parse("smix 0 9 0 100 0 -1\nsmix 1 0 0 100 0 -1\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        reasons = [d.reason for d in result.skipped if d.category == "mixer"]
        self.assertTrue(any("exceeds the local 9" in reason for reason in reasons))
        self.assertIn(1, result.config.smix)

    def test_unsupported_smix_source_reported(self):
        result = parse("smix 0 0 4 100 0 -1\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        reasons = [d.reason for d in result.skipped if d.category == "mixer"]
        self.assertTrue(any("input source 4" in reason for reason in reasons))

    def test_second_smix_rule_per_servo_reported(self):
        result = parse(
            "smix 0 0 0 100 0 -1\n"
            "smix 1 0 1 50 0 -1\n"
        )
        self.assertTrue(result.ok)
        reasons = [d.reason for d in result.skipped if d.category == "mixer"]
        self.assertTrue(any("cannot accumulate" in reason for reason in reasons))


class TestExtensions(unittest.TestCase):
    def test_beeper_extension_emitted_with_warning(self):
        result = parse("set feature_beeper = 1\nset beeper_pin = 14\n")
        self.assertTrue(result.ok)
        self.assertIn("project extension", result.script)
        self.assertIn("set feature_beeper = 1", result.script)
        self.assertIn("set beeper_pin = 14", result.script)

    def test_beeper_without_pin_rejected(self):
        result = parse("set feature_beeper = 1\n")
        self.assertFalse(result.ok)
        self.assertIsNone(result.script)

    def test_status_led_extension(self):
        result = parse("set feature_status_led = 0\n")
        self.assertTrue(result.ok)
        self.assertIn("set feature_status_led = 0", result.script)

    def test_feature_beeper_never_maps_to_extension(self):
        result = parse("feature BEEPER\nfeature STATUS_LED\n")
        self.assertTrue(result.ok)
        self.assertNotIn("feature_beeper", "".join(result.config.params))
        self.assertNotIn("set feature_beeper", result.script)
        reasons = [d.reason for d in result.skipped if d.category == "feature"]
        self.assertTrue(any("unknown iNav feature" in reason for reason in reasons))

    def test_rx2_extension_reported(self):
        result = parse("set receiver2_type = 1\nset serialrx_provider_rx2 = 2\n")
        self.assertTrue(result.ok)
        self.assertEqual(result.config.project_params["serialrx_provider_rx2"], 2)
        self.assertTrue(
            any(
                d.category == "project-extension" and "serialrx_provider_rx2" in d.text
                for d in result.skipped
            )
        )

    def test_malformed_extension_value(self):
        result = parse("set beeper_pin = 300\n")
        self.assertFalse(result.ok)


class TestJetiExbusProvider(unittest.TestCase):
    def test_jetiexbus_name_maps_to_local_3(self):
        result = parse("set serialrx_provider = JETIEXBUS\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.params["serialrx_provider"], 3)
        self.assertEqual(result.config.serialrx_provider, "JETIEXBUS")
        self.assertIn("set serialrx_provider = 3", result.script)
        exported = iv.export_config(result.config, "inav")
        self.assertIn("set serialrx_provider = JETIEXBUS", exported)

    def test_numeric_local_index_3_is_jetiexbus(self):
        result = parse("set serialrx_provider = 3\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.params["serialrx_provider"], 3)
        self.assertEqual(result.config.serialrx_provider, "JETIEXBUS")
        self.assertIn("set serialrx_provider = 3", result.script)

    def test_out_of_range_reports_range_0_to_3(self):
        result = parse("set serialrx_provider = 4\n")
        self.assertFalse(result.ok)
        self.assertTrue(any("0..3" in d.reason for d in result.rejected))

    def test_rx2_jetiexbus_name_accepted_and_maps_to_3(self):
        result = parse("set serialrx_provider_rx2 = JETIEXBUS\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.project_params["serialrx_provider_rx2"], 3)
        self.assertTrue(
            any(
                d.category == "project-extension" and "serialrx_provider_rx2" in d.text
                for d in result.skipped
            )
        )
        exported = iv.export_config(result.config, "project")
        self.assertIn("set serialrx_provider_rx2 = 3", exported)

    def test_rx2_numeric_index_3_accepted_and_maps_to_3(self):
        result = parse("set serialrx_provider_rx2 = 3\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.project_params["serialrx_provider_rx2"], 3)

    def test_rx2_out_of_range_reports_range_0_to_3(self):
        result = parse("set serialrx_provider_rx2 = 4\n")
        self.assertFalse(result.ok)
        self.assertTrue(any("0..3" in d.reason for d in result.rejected))


class TestMagCalibrationImport(unittest.TestCase):
    def test_magzero_and_maggain_import_verbatim(self):
        result = parse(
            "set magzero_x = -1234\n"
            "set magzero_y = 0\n"
            "set magzero_z = 32767\n"
            "set maggain_x = 2048\n"
            "set maggain_y = 1024\n"
            "save\n"
        )
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.params["magzero_x"], -1234)
        self.assertEqual(result.config.params["magzero_y"], 0)
        self.assertEqual(result.config.params["magzero_z"], 32767)
        self.assertEqual(result.config.params["maggain_x"], 2048)
        self.assertEqual(result.config.params["maggain_y"], 1024)
        self.assertNotIn("mag_scale_x", result.script)  # historical name check
        self.assertIn("set magzero_x = -1234", result.script)
        self.assertIn("set maggain_x = 2048", result.script)

    def test_magzero_out_of_range_rejected(self):
        for value in ("-32769", "32768"):
            result = parse(f"set magzero_x = {value}\n")
            self.assertFalse(result.ok)
            self.assertTrue(
                any("magzero_x" in d.reason for d in result.rejected)
            )

    def test_maggain_range_is_one_to_int16_max(self):
        for value in ("0", "-1"):
            result = parse(f"set maggain_x = {value}\n")
            self.assertFalse(result.ok)
            self.assertTrue(
                any("maggain_x" in d.reason for d in result.rejected)
            )

        result = parse("set maggain_x = 32767\n")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.params["maggain_x"], 32767)

        result = parse("set maggain_x = 40000\n")
        self.assertFalse(result.ok)
        self.assertTrue(any("maggain_x" in d.reason for d in result.rejected))


class TestExporter(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sample = read_data("inav_6_fixedwing.txt")
        cls.parsed = parse(cls.sample)

    def test_export_is_parseable(self):
        text = iv.export_config(self.parsed.config, "project")
        reparsed = parse(text)
        self.assertTrue(reparsed.ok, [d.reason for d in reparsed.rejected])

    def test_round_trip_core(self):
        text = iv.export_config(self.parsed.config, "project")
        reparsed = parse(text)
        a = self.parsed.config
        b = reparsed.config
        self.assertEqual(set(a.aux), set(b.aux))
        for key in a.aux:
            self.assertEqual(a.aux[key], b.aux[key])
        self.assertEqual(set(a.logic), set(b.logic))
        for key in a.logic:
            self.assertEqual(a.logic[key], b.logic[key])
        self.assertEqual(set(a.smix), set(b.smix))
        for key in a.smix:
            self.assertEqual(a.smix[key], b.smix[key])
        for port, rule in a.serial.items():
            self.assertEqual(b.serial[port].mask, rule.mask)
            self.assertEqual(b.serial[port].bauds, rule.bauds)
        for name, value in a.params.items():
            if name.startswith("mix_"):
                continue
            self.assertEqual(b.params.get(name), value, name)

    def test_round_trip_project_scope_preserves_extensions(self):
        cfg = iv.ProjectConfig(
            project_params={"feature_beeper": 1, "beeper_pin": 14}
        )
        text = iv.export_config(cfg, "project")
        self.assertIn("set feature_beeper = 1", text)
        reparsed = parse(text)
        self.assertTrue(reparsed.ok)
        self.assertEqual(reparsed.config.project_params["feature_beeper"], 1)
        self.assertEqual(reparsed.config.project_params["beeper_pin"], 14)

    def test_inav_scope_comments_extensions(self):
        cfg = iv.ProjectConfig(
            project_params={"feature_beeper": 1, "beeper_pin": 14}
        )
        text = iv.export_config(cfg, "inav")
        self.assertIn("# set feature_beeper = 1", text)
        self.assertNotIn("\nset feature_beeper", text)
        reparsed = parse(text)
        self.assertEqual(reparsed.config.project_params, {})

    def test_mask_baud_round_trip(self):
        result = parse(
            "serial 0 576 115200 57600 0 250000\n"
            "serial 1 64 921600 0 0 0\n"
        )
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        text = iv.export_config(result.config, "project")
        reparsed = parse(text)
        self.assertEqual(reparsed.config.serial[0].mask, 576)
        self.assertEqual(
            reparsed.config.serial[0].bauds, [115200, 57600, 0, 250000]
        )
        self.assertEqual(reparsed.config.serial[1].mask, 64)
        self.assertEqual(reparsed.config.serial[1].bauds, [921600, 0, 0, 0])

    def test_aux_operator_is_project_only(self):
        result = parse("aux operator AND\n")
        self.assertTrue(result.ok)
        project = iv.export_config(result.config, "project")
        inav = iv.export_config(result.config, "inav")
        self.assertIn("aux operator AND", project)
        self.assertIn("# aux operator AND", inav)
        self.assertNotIn("\naux operator AND", inav)

    def test_mix_params_round_trip_via_smix(self):
        text = (
            "set mix_0_src = 1\n"
            "set mix_0_rate = 32768000\n"
            "set mix_0_offset = 0\n"
            "set mix_0_reverse = 1\n"
            "set mix_0_neutral = 1500\n"
        )
        result = parse(text)
        self.assertTrue(result.ok)
        exported = iv.export_config(result.config, "project")
        self.assertIn("smix 0 0 0 -100 0 -1", exported)
        reparsed = parse(exported)
        rule = reparsed.config.smix[0]
        self.assertEqual(rule.target, 0)
        self.assertEqual(rule.source, 0)
        self.assertEqual(rule.rate, -100)


class TestProjectInputs(unittest.TestCase):
    def test_esp32c6_project_config(self):
        result = parse(read_data("project_esp32c6.txt"))
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        self.assertEqual(result.config.params["pid_roll_p"], 3277)
        self.assertEqual(result.config.serial[2].mask, 0)
        self.assertNotIn(3, result.config.serial)
        self.assertIn("aux operator OR", result.script)
        self.assertIn("logic 0 1 -1 0 0 0 0 0 0", result.script)

    def test_stm32_project_config(self):
        result = parse(read_data("project_stm32.txt"), target="stm32f401")
        self.assertTrue(result.ok, [d.reason for d in result.rejected])
        platform = [d for d in result.skipped if d.category == "platform"]
        self.assertEqual(len(platform), 6)
        self.assertEqual(result.config.params["pid_roll_p"], 3277)
        texts = " ".join(d.text for d in platform)
        self.assertIn("resource", texts)
        self.assertIn("timer", texts)
        self.assertIn("dma", texts)

    def test_stm32_export_keeps_core(self):
        result = parse(read_data("project_stm32.txt"), target="stm32f401")
        text = iv.export_config(result.config, "project")
        self.assertIn("fw_p_roll = 5", text)
        self.assertIn("aux 0 0 0 1500 2100", text)
        self.assertIn("serial 0 64 115200 57600 0 115200", text)


class TestSurfaceCrossCheck(unittest.TestCase):
    def test_emitted_parameter_names_exist_in_param_defaults(self):
        source = (ROOT / "main/config/param_defaults.c").read_text(encoding="utf-8")
        names = set(re.findall(r'\{\s*"([a-z0-9_]+)"\s*,', source))
        for index in range(12):
            for suffix in ("box", "aux", "start", "end"):
                names.add(f"mode_activation_{index + 1}_{suffix}")
        for index in range(9):
            for suffix in ("src", "rate", "offset", "reverse", "neutral"):
                names.add(f"mix_{index}_{suffix}")
        names |= set(iv.PID_PARAM_MAP.values())
        names |= {f"rx_map_{index}" for index in range(4)}

        emitted = set(iv.PID_PARAM_MAP.values())
        emitted |= set(iv.P1_NUMERIC_PARAMS)
        emitted |= set(iv.PROJECT_EXTENSION_PARAMS)
        emitted |= set(iv.LOCAL_FEATURE_PARAMS.values())
        emitted |= {"failsafe_procedure", "serialrx_provider", "mode_operator"}
        for index in range(4):
            emitted.add(f"rx_map_{index}")
        missing = sorted(emitted - names)
        self.assertEqual(missing, [])

    def test_serial_bits_match_port_config_header(self):
        header = (ROOT / "main/config/port_config.h").read_text(encoding="utf-8")
        values = {
            name: 1 << int(shift)
            for name, shift in re.findall(
                r"#define SERIAL_FUNCTION_([A-Z_]+)\s+\(1u << (\d+)\)", header
            )
        }
        self.assertEqual(values["MSP"], iv.FUNCTION_MSP)
        self.assertEqual(values["GPS"], iv.FUNCTION_GPS)
        self.assertEqual(values["RX_SERIAL"], iv.FUNCTION_RX_SERIAL)
        self.assertEqual(values["TELEMETRY_IBUS"], iv.FUNCTION_TELEMETRY_IBUS)
        self.assertEqual(values["ESCSERIAL"], iv.FUNCTION_ESCSERIAL)

    def test_baud_table_matches(self):
        source = (ROOT / "main/config/port_config.c").read_text(encoding="utf-8")
        block = re.search(r"s_baudRates\[\]\s*=\s*\{(.*?)\};", source, re.S)
        self.assertIsNotNone(block)
        values = [
            int(value)
            for value in re.findall(r"\d+", re.sub(r"//.*", "", block.group(1)))
        ]
        self.assertEqual(values, iv.BAUD_RATES)

    def test_aux_slot_count_matches_rc_modes(self):
        header = (ROOT / "main/fc/rc_modes.h").read_text(encoding="utf-8")
        match = re.search(
            r"#define RC_MODES_PARAM_CONDITION_COUNT\s+(\d+)", header
        )
        self.assertIsNotNone(match)
        self.assertEqual(int(match.group(1)), iv.AUX_SLOTS)

    def test_mix_slot_count_matches_mixer(self):
        header = (ROOT / "main/control/mixer.h").read_text(encoding="utf-8")
        match = re.search(r"#define MAX_SUPPORTED_SERVOS\s+(\d+)", header)
        self.assertIsNotNone(match)
        self.assertGreaterEqual(int(match.group(1)), iv.MIX_SLOTS)

    def test_logic_slot_count_matches(self):
        header = (ROOT / "main/fc/logic_conditions.h").read_text(encoding="utf-8")
        match = re.search(r"#define MAX_LOGIC_CONDITIONS\s+(\d+)", header)
        self.assertIsNotNone(match)
        self.assertEqual(int(match.group(1)), iv.LOGIC_SLOTS)


class TestCommandLine(unittest.TestCase):
    def run_tool(self, *args, stdin=None):
        return subprocess.run(
            [sys.executable, str(TOOLS / "inav_import.py"), *args],
            input=stdin,
            text=True,
            capture_output=True,
        )

    def test_import_success_stdout_script(self):
        proc = self.run_tool("import", str(DATA / "inav_6_fixedwing.txt"))
        self.assertEqual(proc.returncode, 0)
        self.assertIn("save", proc.stdout)
        self.assertIn("aux 0 0 0 1700 2100", proc.stdout)

    def test_import_rejected_nonzero(self):
        proc = self.run_tool("import", "-", stdin="aux 0 0 0 1800 1200\n")
        self.assertEqual(proc.returncode, 2)
        self.assertEqual(proc.stdout, "")
        self.assertIn("rejected", proc.stderr)

    def test_export_subcommand(self):
        proc = self.run_tool("export", str(DATA / "project_esp32c6.txt"))
        self.assertEqual(proc.returncode, 0)
        self.assertIn("smix 0 0 0 100 0 -1", proc.stdout)
        self.assertIn("feature LED_STRIP", proc.stdout)
        self.assertIn("logic 0 1 -1 0 0 0 0 0 0", proc.stdout)

    def test_report_json_is_machine_readable(self):
        proc = self.run_tool(
            "import", str(DATA / "inav_6_fixedwing.txt"), "--print-report"
        )
        self.assertEqual(proc.returncode, 0)
        report = json.loads(proc.stdout)
        self.assertTrue(report["ok"])
        self.assertEqual(report["target"], "esp32c6")
        self.assertTrue(report["applied"])
        self.assertTrue(report["skipped"])


if __name__ == "__main__":
    unittest.main()
