#!/usr/bin/env python3
"""
Unit tests for Automated Calibration Wizard (tools/auto_calibrate.py)
Validates public interfaces and seams:
- Seam 1: Serial Protocol Client (command formatting & response parsing)
- Seam 2: Stage U0 Pre-Flight Diagnostics (MPU6050, Sonar, IR, Beep, Motors/Encoders)
- Seam 3: Hard-Gated Safety & Wiring Diagnostic Advice
- Seam 4: CLI Headless / Mock Execution
"""

import contextlib
import io
import os
import sys
import time
import unittest
from typing import Dict, List, Optional
from unittest import mock

# Add repo root to path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from tools.auto_calibrate import (
    CalibrationEngine,
    CalibrationLogger,
    CalibrationProfileData,
    DiagnosticResult,
    KinematicCalibrationRunner,
    MockRobotSerial,
    MpuMounting,
    NullReporter,
    PreflightDiagnosticsRunner,
    RobotSerialClient,
    SafetyGate,
    SafetyGateError,
    ScriptedObservationAdapter,
    calculate_motor_trim_correction,
    calculate_wheel_diameter_correction,
    check_u1_tolerances,
    check_u2_tolerances,
    check_u3_tolerances,
    check_u4_tolerances,
    main,
    show_interactive_menu,
)
from tools.calibration.adapters.transport import response_timeout_s
from tools.calibration.adapters.observation import ConsoleObservationAdapter
from tools.calibration.models import MotorPulses, U0SubtestReport, WheelMotion


class FakeArduinoSerial:
    """
    pyserial stand-in that behaves like a real Uno link: readline() returns b""
    when its per-read timeout expires, replies only appear after the command is
    written, and reset_input_buffer() drops bytes that are already waiting.
    """
    def __init__(self, replies: Dict[str, List[bytes]], stale: Optional[List[bytes]] = None) -> None:
        self.replies: Dict[str, List[bytes]] = replies
        self.buffer: List[bytes] = list(stale or [])

    def write(self, data: bytes) -> None:
        cmd = data.decode("ascii").strip()
        self.buffer.extend(self.replies.get(cmd, []))

    def readline(self) -> bytes:
        return self.buffer.pop(0) if self.buffer else b""

    def reset_input_buffer(self) -> None:
        self.buffer.clear()

    def close(self) -> None:
        pass


class WarmingLinkSerial(FakeArduinoSerial):
    """Like a just-opened Bluetooth link: the first few !PING frames are lost."""
    def __init__(self, replies: Dict[str, List[bytes]], lost_writes: int) -> None:
        super().__init__(replies)
        self.lost_writes: int = lost_writes
        self.writes: int = 0

    def write(self, data: bytes) -> None:
        self.writes += 1
        if self.writes > self.lost_writes:
            super().write(data)


class TestSerialTransportTiming(unittest.TestCase):
    def test_handshake_retries_until_link_answers(self) -> None:
        backend = WarmingLinkSerial({"!PING": [b"!PONG\r\n"]}, lost_writes=2)
        client = RobotSerialClient(port=None, baud=9600, serial_backend=backend)
        retries: List[int] = []
        self.assertTrue(client.handshake(max_wait_s=2.0, per_try_timeout_s=0.05, on_retry=retries.append))
        self.assertEqual(backend.writes, 3)
        self.assertEqual(retries, [1, 2])

    def test_handshake_gives_up_after_max_wait(self) -> None:
        backend = WarmingLinkSerial({"!PING": [b"!PONG\r\n"]}, lost_writes=1000)
        client = RobotSerialClient(port=None, baud=9600, serial_backend=backend)
        start = time.monotonic()
        self.assertFalse(client.handshake(max_wait_s=0.2, per_try_timeout_s=0.05))
        self.assertLess(time.monotonic() - start, 1.0)

    def test_long_step_reply_survives_read_timeouts_and_log_lines(self) -> None:
        # !STEP:U1 drives 100 cm (several seconds): pyserial times out on the
        # first reads and the firmware may print a '#' log line before replying.
        backend = FakeArduinoSerial({"!STEP:U1": [b"", b"", b"# STATE -> IDLE\r\n", b"!U1:DONE:310:305:100.40\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        telemetry = client.step_u1()
        self.assertEqual((telemetry.pulses_l, telemetry.pulses_r), (310, 305))
        self.assertAlmostEqual(telemetry.firmware_dist_cm, 100.40, places=2)

    def test_stale_late_reply_is_discarded_before_next_command(self) -> None:
        backend = FakeArduinoSerial({"!PING": [b"!PONG\r\n"]}, stale=[b"!U1:DONE:310:305:100.40\r\n"])
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertTrue(client.ping())

    def test_response_timeout_covers_firmware_motion_limits(self) -> None:
        # Firmware gives up after 8 s (U1), 5 s (U2) and 12 s (U3); the host must wait longer.
        self.assertGreater(response_timeout_s("!STEP:U1"), 8.0)
        self.assertGreater(response_timeout_s("!STEP:U2:90.00"), 5.0)
        self.assertGreater(response_timeout_s("!STEP:U3"), 12.7)  # + 0.7 s heading hold
        self.assertGreater(response_timeout_s("!STEP:U2:90"), 5.7)  # + 0.7 s settle
        self.assertGreater(response_timeout_s("!DIAG:MOTOR:140:0:4000"), 4.0)
        self.assertGreater(response_timeout_s("!DIAG:BEEP:3000"), 3.0)
        self.assertGreaterEqual(response_timeout_s("!PING"), 1.5)

    def test_wizard_default_baud_matches_firmware_serial_baud(self) -> None:
        # The wizard must open the port at the firmware's Config.h SERIAL_BAUD,
        # which follows the HC-05 factory baud so Bluetooth works without AT setup.
        import re
        from tools.calibration.adapters.transport import DEFAULT_BAUD
        config_path = os.path.join(os.path.dirname(__file__), "..", "firmware", "RobotNavigasiOtonom", "Config.h")
        with open(config_path, encoding="utf-8") as f:
            match = re.search(r"#define\s+SERIAL_BAUD\s+(\d+)UL", f.read())
        self.assertIsNotNone(match)
        self.assertEqual(DEFAULT_BAUD, int(match.group(1)))
        self.assertEqual(DEFAULT_BAUD, 9600)


class FakeConsoleLink:
    """pyserial stand-in for the console: replies to written lines, then idles like a read timeout."""
    def __init__(self, replies: Dict[str, List[bytes]], initial: Optional[List[bytes]] = None) -> None:
        self.replies: Dict[str, List[bytes]] = replies
        self.pending: List[bytes] = list(initial or [])
        self.written: List[bytes] = []
        self.closed: bool = False

    def write(self, data: bytes) -> None:
        self.written.append(data)
        self.pending.extend(self.replies.get(data.decode("ascii").strip(), []))

    def readline(self) -> bytes:
        if self.pending:
            return self.pending.pop(0)
        time.sleep(0.005)
        return b""

    def close(self) -> None:
        self.closed = True


class WarmingConsoleLink(FakeConsoleLink):
    """Console link that drops the first few written lines, as a fresh Bluetooth link does."""
    def __init__(self, replies: Dict[str, List[bytes]], lost_writes: int) -> None:
        super().__init__(replies)
        self.lost_writes: int = lost_writes

    def write(self, data: bytes) -> None:
        if len(self.written) < self.lost_writes:
            self.written.append(data)
            return
        super().write(data)


class TestSerialConsole(unittest.TestCase):
    def _run_handshake(self, link: FakeConsoleLink, max_wait_s: float) -> bool:
        import threading
        from tools.serial_console import ConsoleSession
        session = ConsoleSession(link, io.StringIO())
        stop = threading.Event()
        reader = threading.Thread(target=session.pump, args=(stop,), daemon=True)
        reader.start()
        try:
            return session.wait_for_robot(max_wait_s=max_wait_s, interval_s=0.05)
        finally:
            stop.set()
            reader.join(timeout=1.0)

    def test_console_handshake_waits_for_bluetooth_link(self) -> None:
        link = WarmingConsoleLink({"!PING": [b"!PONG\r\n"]}, lost_writes=2)
        self.assertTrue(self._run_handshake(link, max_wait_s=2.0))
        self.assertEqual(link.written, [b"!PING\n"] * 3)

    def test_console_handshake_reports_silent_robot(self) -> None:
        link = FakeConsoleLink({})
        self.assertFalse(self._run_handshake(link, max_wait_s=0.2))

    def test_telemetry_row_detection(self) -> None:
        from tools.serial_console import is_telemetry_row
        self.assertTrue(is_telemetry_row("2200,MAJU,12.45,0.32,0.85,145.20,0"))
        self.assertFalse(is_telemetry_row("!PONG"))
        self.assertFalse(is_telemetry_row("# STATE -> MAJU"))
        self.assertFalse(is_telemetry_row("t_ms,state,x,y,theta,jarak,iWp"))
        self.assertFalse(is_telemetry_row(""))

    def test_send_line_appends_single_newline(self) -> None:
        from tools.serial_console import ConsoleSession
        link = FakeConsoleLink({})
        ConsoleSession(link, io.StringIO()).send_line("  !PING \r")
        self.assertEqual(link.written, [b"!PING\n"])

    def test_received_lines_go_to_screen_log_and_csv(self) -> None:
        from tools.serial_console import TELEMETRY_HEADER, ConsoleSession
        screen, log, csv = io.StringIO(), io.StringIO(), io.StringIO()
        session = ConsoleSession(FakeConsoleLink({}), screen, log=log, csv=csv)
        for raw in (b"# STATE -> MAJU\r\n", b"2200,MAJU,12.45,0.32,0.85,145.20,0\r\n", b"\r\n"):
            session.handle_received(raw)
        self.assertIn("2200,MAJU", screen.getvalue())
        self.assertEqual(log.getvalue(), "# STATE -> MAJU\n2200,MAJU,12.45,0.32,0.85,145.20,0\n")
        self.assertEqual(csv.getvalue(), TELEMETRY_HEADER + "\n2200,MAJU,12.45,0.32,0.85,145.20,0\n")

    def test_non_interactive_run_sends_commands_records_csv_and_releases_port(self) -> None:
        from tools import serial_console
        link = FakeConsoleLink({"!PING": [b"!PONG\r\n"], "2": [b"# STATE -> KALIBRASI\r\n",
                                                               b"200,KALIBRASI,0.00,0.00,0.00,40.00,0\r\n"]})
        csv_path = os.path.join(os.path.dirname(__file__), "test_tmp_console.csv")
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                code = serial_console.main(["--port", "FAKE", "--send", "!PING", "--send", "2",
                                            "--duration", "0.2", "--csv", csv_path],
                                           open_link=lambda port, baud: link)
            with open(csv_path, encoding="utf-8") as f:
                rows = f.read().splitlines()
        finally:
            if os.path.exists(csv_path):
                os.remove(csv_path)
        self.assertEqual(code, 0)
        self.assertIn("!PONG", buf.getvalue())
        self.assertEqual(rows, [serial_console.TELEMETRY_HEADER, "200,KALIBRASI,0.00,0.00,0.00,40.00,0"])
        self.assertTrue(link.closed)

    def test_busy_port_explains_how_to_free_it(self) -> None:
        from tools import serial_console
        def busy(port: str, baud: int) -> FakeConsoleLink:
            raise OSError(35, "Could not exclusively lock port: Resource temporarily unavailable")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = serial_console.main(["--port", "/dev/cu.HC-05", "--duration", "0"], open_link=busy)
        self.assertEqual(code, 1)
        self.assertIn("lsof /dev/cu.HC-05", buf.getvalue())


class TestSerialProtocolClient(unittest.TestCase):
    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.client = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)

    def test_ping_success(self) -> None:
        self.assertTrue(self.client.ping())

    def test_probe_diagnostics(self) -> None:
        diag = self.client.probe_diagnostics()
        self.assertIsInstance(diag, DiagnosticResult)
        self.assertTrue(diag.mpu_ok)
        self.assertAlmostEqual(diag.sonar_dist_cm, 25.0, places=1)
        self.assertFalse(diag.ir_left)
        self.assertFalse(diag.ir_right)

    def test_spin_motors(self) -> None:
        pulses_l, pulses_r = self.client.spin_motors(140, 140, 500)
        self.assertGreater(pulses_l, 0)
        self.assertGreater(pulses_r, 0)

    def test_buzzer(self) -> None:
        self.assertTrue(self.client.test_buzzer(200))

    def test_read_and_write_profile(self) -> None:
        profile = self.client.read_profile()
        self.assertIsInstance(profile, CalibrationProfileData)
        self.assertAlmostEqual(profile.diameter_roda_mm, 65.0, places=1)
        self.assertEqual(profile.invert_motor_kiri, 1)
        self.assertEqual(profile.invert_motor_kanan, 1)

        profile.invert_motor_kiri = -1
        success = self.client.write_profile(profile)
        self.assertTrue(success)

        updated = self.client.read_profile()
        self.assertEqual(updated.invert_motor_kiri, -1)

    def test_profile_carries_gyro_sign_as_seventh_field(self) -> None:
        profile = CalibrationProfileData(gyro_sign=-1)
        self.assertTrue(profile.to_command_args().endswith(":1:1:-1"))
        self.assertTrue(self.client.write_profile(profile))
        self.assertEqual(self.client.read_profile().gyro_sign, -1)

    def test_step_u2_reads_theta_at_stop_from_diagnostic_frame(self) -> None:
        backend = FakeArduinoSerial({"!STEP:U2:90.00": [b"!U2:DONE:86.35:131.20:250.10:14\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertAlmostEqual(client.step_u2(90.0), 86.35, places=2)

    def test_step_u2_accepts_older_single_field_frame(self) -> None:
        backend = FakeArduinoSerial({"!STEP:U2:90.00": [b"!U2:DONE:86.35\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertAlmostEqual(client.step_u2(90.0), 86.35, places=2)

    def test_read_profile_from_older_firmware_defaults_gyro_sign(self) -> None:
        backend = FakeArduinoSerial({"!CALIB:READ": [b"!CALIB:DATA:65.00:1.000:1.000:0.000:1:1\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertEqual(client.read_profile().gyro_sign, 1)


class TestPreflightDiagnostics(unittest.TestCase):
    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.client = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)
        self.runner = PreflightDiagnosticsRunner(self.client, interactive=False, verbose=False)

    def test_u0_all_pass(self) -> None:
        report = self.runner.run_u0()
        self.assertTrue(report.all_passed)
        self.assertTrue(report.u01_mpu_passed)
        self.assertTrue(report.u02_sonar_passed)
        self.assertTrue(report.u03_ir_passed)
        self.assertTrue(report.u04_indicators_passed)
        self.assertTrue(report.u05_motors_passed)

    def test_u0_mpu_fail_gives_wiring_hint(self) -> None:
        self.mock_serial.set_mpu_ok(False)
        report = self.runner.run_u0()
        self.assertFalse(report.all_passed)
        self.assertFalse(report.u01_mpu_passed)
        hints = report.get_wiring_repair_instructions()
        self.assertTrue(any("A4" in h and "A5" in h for h in hints))

    def test_u0_sonar_fail_gives_wiring_hint(self) -> None:
        self.mock_serial.set_sonar_dist(-1.0)
        report = self.runner.run_u0()
        self.assertFalse(report.all_passed)
        self.assertFalse(report.u02_sonar_passed)
        hints = report.get_wiring_repair_instructions()
        self.assertTrue(any("A0" in h and "A1" in h for h in hints))

    def test_u0_motor_zero_pulses_detected(self) -> None:
        self.mock_serial.set_motor_pulses(0, 50)
        report = self.runner.run_u0()
        self.assertFalse(report.all_passed)
        self.assertFalse(report.u05_motors_passed)
        hints = report.get_wiring_repair_instructions()
        self.assertTrue(any("D2" in h or "encoder" in h.lower() for h in hints))

    def test_u0_software_polarity_inversion_applied(self) -> None:
        self.runner.mock_motor_directions(left_forward=False, right_forward=True)
        report = self.runner.run_u0()
        self.assertTrue(report.polarity_inversion_applied)
        profile = self.client.read_profile()
        self.assertEqual(profile.invert_motor_kiri, -1)
        self.assertEqual(profile.invert_motor_kanan, 1)


class TestHardGating(unittest.TestCase):
    def test_hard_gate_blocks_when_u0_fails(self) -> None:
        mock_serial = MockRobotSerial()
        mock_serial.set_mpu_ok(False)
        client = RobotSerialClient(port=None, baud=115200, serial_backend=mock_serial)
        runner = PreflightDiagnosticsRunner(client, interactive=False, verbose=False)
        report = runner.run_u0()

        gate = SafetyGate(report)
        self.assertFalse(gate.is_motion_permitted())
        with self.assertRaises(SafetyGateError):
            gate.assert_motion_permitted()

    def test_hard_gate_allows_when_u0_passes(self) -> None:
        mock_serial = MockRobotSerial()
        client = RobotSerialClient(port=None, baud=115200, serial_backend=mock_serial)
        runner = PreflightDiagnosticsRunner(client, interactive=False, verbose=False)
        report = runner.run_u0()

        gate = SafetyGate(report)
        self.assertTrue(gate.is_motion_permitted())
        gate.assert_motion_permitted()


class TestCLIHeadlessExecution(unittest.TestCase):
    def test_cli_mock_pass(self) -> None:
        with contextlib.redirect_stdout(io.StringIO()):
            exit_code = main(["--mock", "--headless"])
        self.assertEqual(exit_code, 0)

    def test_cli_mock_fail_mpu(self) -> None:
        with contextlib.redirect_stdout(io.StringIO()):
            exit_code = main(["--mock", "--headless", "--fail-mpu"])
        self.assertNotEqual(exit_code, 0)

    def test_show_interactive_menu_exported(self) -> None:
        self.assertTrue(callable(show_interactive_menu))


class TestKinematicCalculations(unittest.TestCase):
    def test_wheel_diameter_correction(self) -> None:
        new_diam = calculate_wheel_diameter_correction(65.0, 102.0, 100.0)
        self.assertAlmostEqual(new_diam, 65.0 * (102.0 / 100.0), places=3)

    def test_motor_trim_correction_left_faster(self) -> None:
        trim_l, trim_r = calculate_motor_trim_correction(1.0, 1.0, 105, 95)
        self.assertAlmostEqual(trim_l, 95.0 / 105.0, places=3)
        self.assertAlmostEqual(trim_r, 1.0, places=3)

    def test_motor_trim_correction_right_faster(self) -> None:
        trim_l, trim_r = calculate_motor_trim_correction(1.0, 1.0, 95, 105)
        self.assertAlmostEqual(trim_l, 1.0, places=3)
        self.assertAlmostEqual(trim_r, 95.0 / 105.0, places=3)

    def test_motor_trim_clamping(self) -> None:
        trim_l, trim_r = calculate_motor_trim_correction(1.0, 1.0, 200, 50)
        self.assertGreaterEqual(trim_l, 0.75)
        self.assertLessEqual(trim_l, 1.25)

    def test_u1_tolerances(self) -> None:
        passed, dist_err, drift = check_u1_tolerances(101.5, 98, 99)
        self.assertTrue(passed)
        self.assertAlmostEqual(dist_err, 1.5, places=2)
        self.assertLessEqual(drift, 3.0)

        passed, dist_err, _ = check_u1_tolerances(104.5, 98, 98)
        self.assertFalse(passed)

        passed, _, drift = check_u1_tolerances(100.0, 98, 88)
        self.assertFalse(passed)
        self.assertGreater(drift, 3.0)

    def test_u2_tolerances(self) -> None:
        passed, err = check_u2_tolerances(92.0, 90.0)
        self.assertTrue(passed)
        self.assertAlmostEqual(err, 2.0, places=2)

        passed, err = check_u2_tolerances(96.5, 90.0)
        self.assertFalse(passed)
        self.assertAlmostEqual(err, 6.5, places=2)

        passed, err = check_u2_tolerances(-90.0, 90.0)
        self.assertFalse(passed)
        self.assertAlmostEqual(err, 180.0, places=2)

    def test_u3_tolerances(self) -> None:
        passed, err = check_u3_tolerances(3.2)
        self.assertTrue(passed)
        self.assertAlmostEqual(err, 3.2, places=2)

        passed, err = check_u3_tolerances(5.8)
        self.assertFalse(passed)
        self.assertAlmostEqual(err, 5.8, places=2)

    def test_u4_tolerances(self) -> None:
        passed, err = check_u4_tolerances(10.4, 10.0)
        self.assertTrue(passed)
        self.assertAlmostEqual(err, 0.4, places=2)

        passed, err = check_u4_tolerances(11.5, 10.0)
        self.assertFalse(passed)
        self.assertAlmostEqual(err, 1.5, places=2)


class TestKinematicProtocols(unittest.TestCase):
    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.client = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)
        self.runner = KinematicCalibrationRunner(self.client, interactive=False, verbose=False)

    def test_run_u1_success_single_pass(self) -> None:
        self.runner.set_mock_u1_ground_truth(100.5)
        res = self.runner.run_u1(max_retries=3)
        self.assertTrue(res.passed)
        self.assertEqual(res.iteration, 1)
        self.assertAlmostEqual(res.dist_error_cm, 0.5, places=2)

    def test_run_u1_convergence_multi_trial(self) -> None:
        self.runner.set_mock_u1_ground_truth_sequence([105.0, 101.0])
        res = self.runner.run_u1(max_retries=3)
        self.assertTrue(res.passed)
        self.assertEqual(res.iteration, 2)
        profile = self.client.read_profile()
        self.assertNotEqual(profile.diameter_roda_mm, 65.0)

    def test_run_u1_max_retries_exceeded(self) -> None:
        self.runner.set_mock_u1_ground_truth(110.0)
        res = self.runner.run_u1(max_retries=3)
        self.assertFalse(res.passed)
        self.assertEqual(res.iteration, 3)

    def test_run_u2_in_place_rotation(self) -> None:
        self.runner.set_mock_u2_actual_angle(91.2)
        res = self.runner.run_u2(target_angle=90.0)
        self.assertTrue(res.passed)
        self.assertAlmostEqual(res.angular_error_deg, 1.2, places=2)

    def test_run_u3_straight_line(self) -> None:
        self.runner.set_mock_u3_lateral_dev(2.1)
        res = self.runner.run_u3()
        self.assertTrue(res.passed)
        self.assertAlmostEqual(res.lateral_error_cm, 2.1, places=2)

    def test_run_u4_ranging_accuracy(self) -> None:
        res = self.runner.run_u4()
        self.assertTrue(res.passed)
        self.assertEqual(len(res.sub_results), 3)


class TestCalibrationLogger(unittest.TestCase):
    def test_log_export(self) -> None:
        log_path = "tests/test_log_tmp.csv"
        if os.path.exists(log_path):
            os.remove(log_path)

        logger = CalibrationLogger(filepath=log_path)
        logger.log_result(
            test_id="U1",
            iteration=1,
            status="PASS",
            target=100.0,
            measured=100.12,
            ground_truth=100.5,
            error=0.5,
            profile=CalibrationProfileData(diameter_roda_mm=65.25),
            notes="Toleransi terpenuhi",
        )

        self.assertTrue(os.path.exists(log_path))
        with open(log_path, "r", encoding="utf-8") as f:
            lines = f.readlines()
        self.assertGreaterEqual(len(lines), 2)
        self.assertIn("timestamp,test_id,iteration", lines[0])
        self.assertIn("U1,1,PASS,100.00,100.12,100.50,0.50", lines[1])

        if os.path.exists(log_path):
            os.remove(log_path)


class TestSafetyGatingWithKinematics(unittest.TestCase):
    def test_kinematic_run_aborted_when_gate_locked(self) -> None:
        with self.assertRaises(SafetyGateError):
            with contextlib.redirect_stdout(io.StringIO()):
                main(["--mock", "--headless", "--test", "U1", "--fail-mpu"])


class TestDeepCalibrationEngine(unittest.TestCase):
    """Direct verification of the deep CalibrationEngine module across its seams."""

    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.transport = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)
        self.observation = ScriptedObservationAdapter()
        self.reporter = NullReporter()
        self.engine = CalibrationEngine(
            transport=self.transport,
            observation=self.observation,
            reporter=self.reporter,
        )

    def test_engine_preflight_success(self) -> None:
        report = self.engine.run_preflight()
        self.assertTrue(report.all_passed)
        self.assertTrue(self.engine.is_motion_permitted())

    def test_engine_preflight_blocks_motion_on_mpu_failure(self) -> None:
        self.mock_serial.set_mpu_ok(False)
        report = self.engine.run_preflight()
        self.assertFalse(report.all_passed)
        self.assertFalse(self.engine.is_motion_permitted())
        with self.assertRaises(SafetyGateError):
            self.engine.calibrate(stage="U1")

    def test_engine_preflight_polarity_inversion(self) -> None:
        self.observation.set_motor_directions(left_forward=False, right_forward=True)
        report = self.engine.run_preflight()
        self.assertTrue(report.all_passed)
        self.assertTrue(report.polarity_inversion_applied)
        prof = self.engine.get_active_profile()
        self.assertEqual(prof.invert_motor_kiri, -1)

    def test_mpu_mounting_sign_depends_only_on_chip_facing(self) -> None:
        # Only the gyro Z axis is used, so the X arrow direction never changes the sign
        for x_axis in MpuMounting.X_AXIS_CHOICES:
            self.assertEqual(MpuMounting("atas", x_axis).gyro_sign, 1)
            self.assertEqual(MpuMounting("bawah", x_axis).gyro_sign, -1)
            self.assertIsNone(MpuMounting("tegak", x_axis).gyro_sign)
        with self.assertRaises(ValueError):
            MpuMounting("samping", "depan")
        with self.assertRaises(ValueError):
            MpuMounting("atas", "serong")

    def test_engine_preflight_stores_upside_down_mpu_mounting(self) -> None:
        # Chip facing down, X arrow pointing backward (front <-> back, up <-> down)
        self.observation.set_mpu_mounting(MpuMounting("bawah", "belakang"))
        report = self.engine.run_preflight()
        self.assertTrue(report.u01_mpu_passed)
        self.assertTrue(report.all_passed)
        self.assertEqual(self.engine.get_active_profile().gyro_sign, -1)

    def test_engine_preflight_rejects_upright_mpu(self) -> None:
        self.observation.set_mpu_mounting(MpuMounting("tegak", "depan"))
        report = self.engine.run_preflight()
        self.assertFalse(report.u01_mpu_passed)
        self.assertFalse(self.engine.is_motion_permitted())
        self.assertTrue(any("datar" in h for h in report.get_wiring_repair_instructions()))
        self.assertEqual(self.engine.get_active_profile().gyro_sign, 1)

    def test_engine_preflight_keeps_gyro_sign_without_mounting_answer(self) -> None:
        self.engine.configure_mpu_mounting(MpuMounting("bawah", "depan"))
        report = self.engine.run_preflight()  # scripted adapter gives no mounting answer
        self.assertTrue(report.all_passed)
        self.assertEqual(self.engine.get_active_profile().gyro_sign, -1)

    def test_engine_configure_mpu_mounting_preserves_other_fields(self) -> None:
        self.observation.set_motor_directions(left_forward=False, right_forward=True)
        self.engine.run_preflight()
        self.assertTrue(self.engine.configure_mpu_mounting(MpuMounting("bawah", "kiri")))
        prof = self.engine.get_active_profile()
        self.assertEqual(prof.gyro_sign, -1)
        self.assertEqual(prof.invert_motor_kiri, -1)
        self.assertFalse(self.engine.configure_mpu_mounting(MpuMounting("tegak", "kiri")))
        self.assertEqual(self.engine.get_active_profile().gyro_sign, -1)

    def test_engine_u1_convergence_multi_trial(self) -> None:
        self.engine.run_preflight()
        self.observation.set_u1_ground_truth([105.0, 100.5])
        res = self.engine.run_u1(max_retries=3)
        self.assertTrue(res.passed)
        self.assertEqual(res.iteration, 2)
        prof = self.engine.get_active_profile()
        self.assertNotEqual(prof.diameter_roda_mm, 65.0)

    def test_engine_u2_in_place_rotation(self) -> None:
        self.engine.run_preflight()
        self.observation.set_u2_actual_angle(91.5)
        res = self.engine.run_u2(target_angle=90.0)
        self.assertTrue(res.passed)
        self.assertAlmostEqual(res.angular_error_deg, 1.5, places=2)

    def test_engine_u3_straight_line(self) -> None:
        self.engine.run_preflight()
        self.observation.set_u3_lateral_dev(1.8)
        res = self.engine.run_u3()
        self.assertTrue(res.passed)
        self.assertAlmostEqual(res.lateral_error_cm, 1.8, places=2)

    def test_engine_u4_ranging_accuracy(self) -> None:
        self.engine.run_preflight()
        res = self.engine.run_u4()
        self.assertTrue(res.passed)
        self.assertEqual(len(res.sub_results), 3)

    def test_engine_calibrate_all_success(self) -> None:
        self.engine.run_preflight()
        self.observation.set_u1_ground_truth(100.5)
        self.observation.set_u2_actual_angle(90.5)
        self.observation.set_u3_lateral_dev(1.2)
        rep = self.engine.calibrate(stage="ALL")
        self.assertTrue(rep.all_passed)
        self.assertIsNotNone(rep.u1)
        self.assertIsNotNone(rep.u2)
        self.assertIsNotNone(rep.u3)
        self.assertIsNotNone(rep.u4)

    def test_engine_accepts_mock_serial_and_logger_directly_as_adapters(self) -> None:
        log_path = "tests/test_engine_adapter_tmp.csv"
        if os.path.exists(log_path):
            os.remove(log_path)

        try:
            mock_transport = MockRobotSerial()
            logger_reporter = CalibrationLogger(filepath=log_path)
            engine = CalibrationEngine(
                transport=mock_transport,
                observation=ScriptedObservationAdapter(u1_ground_truth=100.5),
                reporter=logger_reporter,
            )
            u0_report = engine.run_preflight()
            self.assertTrue(u0_report.all_passed)
            rep = engine.calibrate(stage="ALL")
            self.assertTrue(rep.all_passed)

            with open(log_path, "r", encoding="utf-8") as f:
                content = f.read()
            self.assertIn("U0.1 MPU6050", content)
            self.assertIn("U1,1,PASS", content)
            self.assertIn("U4.3,1,PASS", content)
        finally:
            if os.path.exists(log_path):
                os.remove(log_path)

    def test_cli_mock_fail_mpu_without_headless_is_non_interactive(self) -> None:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            exit_code = main(["--mock", "--fail-mpu", "--log-file", "tests/test_tmp_fail_mpu.csv"])
        if os.path.exists("tests/test_tmp_fail_mpu.csv"):
            os.remove("tests/test_tmp_fail_mpu.csv")
        self.assertEqual(exit_code, 1)

    def test_plot_trajectory_parse_obstacle_args(self) -> None:
        from tools.plot_trajectory import parse_obstacle_args
        self.assertIsNone(parse_obstacle_args(None))
        self.assertEqual(parse_obstacle_args(["none"]), [])
        self.assertEqual(parse_obstacle_args(["110,0,20,20", "80,0,20,20"]), [(110.0, 0.0, 20.0, 20.0), (80.0, 0.0, 20.0, 20.0)])


class TestU0WheelObservation(unittest.TestCase):
    """U0.5 must tell 'wheel did not spin' apart from 'wheel spun backward'."""

    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.transport = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)
        self.observation = ScriptedObservationAdapter()
        self.engine = CalibrationEngine(transport=self.transport, observation=self.observation,
                                        reporter=NullReporter())

    def _motor_report(self) -> "U0SubtestReport":
        report = self.engine.run_preflight()
        return next(st for st in report.subtests if st.name.startswith("U0.5"))

    def test_still_wheel_keeps_polarity_and_points_at_power(self) -> None:
        self.observation.set_wheel_motions(WheelMotion.STILL, WheelMotion.FORWARD)
        st = self._motor_report()
        self.assertFalse(st.passed)
        prof = self.transport.read_profile()
        self.assertEqual((prof.invert_motor_kiri, prof.invert_motor_kanan), (1, 1))
        self.assertTrue(any("baterai" in h.lower() for h in st.pin_hints))

    def test_reversed_wheels_are_inverted(self) -> None:
        self.observation.set_wheel_motions(WheelMotion.BACKWARD, WheelMotion.BACKWARD)
        report = self.engine.run_preflight()
        self.assertTrue(report.polarity_inversion_applied)
        prof = self.transport.read_profile()
        self.assertEqual((prof.invert_motor_kiri, prof.invert_motor_kanan), (-1, -1))

    def test_too_few_pulses_fail_with_encoder_hint(self) -> None:
        # Seen on the real robot: wheels visibly turned for 400 ms, encoders counted 1 slot
        self.mock_serial.set_motor_pulses(1, 1)
        st = self._motor_report()
        self.assertFalse(st.passed)
        self.assertTrue(any("encoder" in h.lower() for h in st.pin_hints))

    def test_each_wheel_is_asked_right_after_its_own_spin(self) -> None:
        events: List[str] = []
        real_spin = self.transport.spin_motors

        def recording_spin(pwm_l: int, pwm_r: int, duration_ms: int) -> "MotorPulses":
            events.append("spin_kiri" if pwm_l else "spin_kanan")
            return real_spin(pwm_l, pwm_r, duration_ms)

        def recording_observe(side: str) -> str:
            events.append(f"tanya_{side.lower()}")
            return WheelMotion.FORWARD

        self.transport.spin_motors = recording_spin  # type: ignore[method-assign]
        self.observation.observe_wheel = recording_observe  # type: ignore[method-assign]
        self.engine.run_preflight()
        self.assertEqual(events, ["spin_kiri", "tanya_kiri", "spin_kanan", "tanya_kanan"])

    def test_console_answers_map_to_wheel_motion(self) -> None:
        console = ConsoleObservationAdapter(interactive=True)
        for answer, expected in (("", WheelMotion.FORWARD), ("1", WheelMotion.FORWARD),
                                 ("2", WheelMotion.BACKWARD), ("3", WheelMotion.STILL)):
            with mock.patch("builtins.input", return_value=answer), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(console.observe_wheel("KIRI"), expected)


class TestU0MpuWhoAmI(unittest.TestCase):
    """The raw WHO_AM_I separates a dead I2C bus from an unsupported chip."""

    def setUp(self) -> None:
        self.mock_serial = MockRobotSerial()
        self.transport = RobotSerialClient(port=None, baud=115200, serial_backend=self.mock_serial)
        self.engine = CalibrationEngine(transport=self.transport, observation=ScriptedObservationAdapter(),
                                        reporter=NullReporter())

    def _mpu_report(self) -> "U0SubtestReport":
        report = self.engine.run_preflight()
        return next(st for st in report.subtests if st.name.startswith("U0.1"))

    def test_probe_parses_raw_who_am_i(self) -> None:
        backend = FakeArduinoSerial({"!DIAG:ALL": [b"!DIAG:RES:1:25.40:0:1:70\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertEqual(client.probe_diagnostics().who_am_i, 0x70)

    def test_probe_from_older_firmware_has_no_who_am_i(self) -> None:
        backend = FakeArduinoSerial({"!DIAG:ALL": [b"!DIAG:RES:1:25.40:0:1\r\n"]})
        client = RobotSerialClient(port=None, baud=115200, serial_backend=backend)
        self.assertIsNone(client.probe_diagnostics().who_am_i)

    def test_silent_bus_reports_value_and_wiring_hint(self) -> None:
        self.mock_serial.set_mpu_ok(False)
        st = self._mpu_report()
        self.assertFalse(st.passed)
        self.assertIn("0x00", st.details)
        self.assertTrue(any("A4" in h and "A5" in h for h in st.pin_hints))

    def test_unknown_chip_reports_its_id(self) -> None:
        self.mock_serial.set_mpu_ok(False)
        self.mock_serial.set_who_am_i(0x12)
        st = self._mpu_report()
        self.assertFalse(st.passed)
        self.assertIn("0x12", st.details)


if __name__ == "__main__":
    unittest.main()
