#
# This file is part of LiteSDCard.
#
# Copyright (c) 2020 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen import *

from litesdcard.phy import *
from litesdcard.phy import _sdpads_layout

def c2bool(c):
    return {"-": 1, "_": 0}[c]


class TestPHY(unittest.TestCase):
    def test_registered_ecp5_sample_enable_preserves_bit_alignment(self):
        from types import SimpleNamespace

        for fast_mode in (0, 1):
            dut = Module()
            clocker = SimpleNamespace(clk=Signal(), fast_mode=Signal(reset=fast_mode))
            history, launch = Signal(7), Signal()
            dut.sync += history.eq(Cat(launch, history[:-1]))
            old, new = Record(_sdpads_layout(4)), Record(_sdpads_layout(4))
            valid = Signal()
            SDPHYIO.add_data_i_ce(dut, clocker, old, history[-1], 5, valid)
            SDPHYIO.add_data_i_ce(dut, clocker, new, history[-2], 5, valid,
                register_select=True)

            def stimulus():
                pulses = 0
                for cycle in range(160):
                    yield clocker.clk.eq((cycle // 3) % 2 if cycle % 37 < 25 else 0)
                    yield launch.eq(cycle % 13 < 9)
                    yield valid.eq(cycle % 17 < 12)
                    yield
                    if cycle > 10:
                        self.assertEqual((yield old.data_i_ce), (yield new.data_i_ce))
                        self.assertEqual((yield old.cmd_i_ce), (yield new.cmd_i_ce))
                        pulses += (yield new.cmd_i_ce)
                self.assertGreater(pulses, 0)

            run_simulation(dut, stimulus())

    def test_ecp5_command_turnaround_rejects_a_low_before_bus_idle(self):
        from litesdcard.phy_ecp5 import _CMDTurnaround

        dut = Module()
        echo, sample, cmd = Signal(), Signal(), Signal(reset=1)
        dut.submodules.guard = guard = _CMDTurnaround(echo, sample, cmd)
        dut.submodules.reader = reader = SDPHYR(_sdpads_layout(4), cmd=True)
        dut.comb += [
            reader.pads_in.valid.eq(sample & ~echo & guard.armed),
            reader.pads_in.cmd.i.eq(cmd),
            reader.source.ready.eq(1),
        ]
        response = bytes.fromhex("1300000900bf")
        received = []

        def stimulus():
            yield sample.eq(1)
            yield echo.eq(1)
            yield
            yield echo.eq(0)
            # A residual low, a single high, then another low. An unsampled
            # high during a stopped clock must not qualify the bus either.
            for valid, bit in [(1, 0), (1, 1), (0, 1), (1, 0), (1, 1), (1, 1)]:
                yield sample.eq(valid)
                yield cmd.eq(bit)
                yield
            for value in response:
                for i in reversed(range(8)):
                    yield cmd.eq((value >> i) & 1)
                    yield
            yield sample.eq(0)
            for _ in range(6):
                yield
            yield echo.eq(1)
            yield
            yield
            self.assertFalse((yield guard.armed))

        @passive
        def monitor():
            while True:
                if (yield reader.source.valid):
                    received.append((yield reader.source.data))
                yield

        run_simulation(dut, [stimulus(), monitor()])
        self.assertEqual(bytes(received), response)

    def test_full_frame_waits_for_clock_before_driving_start_bit(self):
        dut = SDPHYCMDWPacket(_sdpads_layout(4), with_frame_input=True)
        frame = 0x570000010039
        wire = []

        def host():
            yield dut.packet.frame.eq(frame)
            yield dut.packet.cmd_type.eq(SDCARD_CTRL_RESPONSE_SHORT)
            yield dut.packet.valid.eq(1)
            yield
            yield dut.packet.valid.eq(0)
            for _ in range(5):
                yield
                self.assertFalse((yield dut.pads_out.cmd.oe))
            for cycle in range(256):
                clock_edge = cycle % 4 == 0
                yield dut.pads_out.ready.eq(clock_edge)
                yield
                if clock_edge and (yield dut.pads_out.cmd.oe):
                    wire.append((yield dut.pads_out.cmd.o))
                if (yield dut.done):
                    return
            self.fail("command did not complete")

        run_simulation(dut, host())
        self.assertEqual(wire, [1, 1] + [(frame >> i) & 1 for i in reversed(range(48))] + [1])

    def test_packet_command_stalls_and_no_response_tail(self):
        for response in [SDCARD_CTRL_RESPONSE_NONE, SDCARD_CTRL_RESPONSE_SHORT]:
            with self.subTest(response=response):
                dut = SDPHYCMDWPacket(_sdpads_layout(4))
                frame = bytes([0x51, 0x12, 0x34, 0x56, 0x78, 0x5b])
                observed = []
                def gen():
                    yield dut.sink.cmd_type.eq(response)
                    yield dut.pads_out.ready.eq(0)
                    for i, value in enumerate(frame):
                        yield dut.sink.data.eq(value)
                        yield dut.sink.last.eq(i == 5)
                        yield dut.sink.valid.eq(1)
                        yield
                        while not (yield dut.sink.ready):
                            yield
                        yield dut.sink.valid.eq(0)
                        yield
                        self.assertEqual((yield dut.done), 0)
                    for cycle in range(160):
                        ready = cycle % 3 != 0
                        yield dut.pads_out.ready.eq(ready)
                        yield
                        if ready and (yield dut.pads_out.cmd.oe):
                            observed.append((yield dut.pads_out.cmd.o))
                        if (yield dut.done):
                            break
                    else:
                        self.fail("command did not finish")
                run_simulation(dut, gen())
                expected = [(v >> i) & 1 for v in frame for i in reversed(range(8))]
                if response == SDCARD_CTRL_RESPONSE_NONE:
                    expected += [1] * 8
                self.assertEqual(observed, expected)

    def test_fast_response_capture_accepts_full_r2_while_consumer_is_stalled(self):
        dut = SDPHYResponseCapture(_sdpads_layout(4))
        frame = bytes([0x3f] + [(i * 17) & 0xff for i in range(1, 17)])
        received = []

        def gen():
            yield dut.reset.eq(1)
            yield
            yield dut.reset.eq(0)
            yield dut.enable.eq(1)
            yield dut.source.ready.eq(0)
            for value in bytes([0xff]) + frame:
                for bit in reversed(range(8)):
                    yield dut.pads_in.cmd.i.eq((value >> bit) & 1)
                    yield dut.pads_in.valid.eq(1)
                    yield
                    yield dut.pads_in.valid.eq(0)
                    if bit % 2:
                        yield
            yield  # The final qualified pad sample is registered.
            yield dut.enable.eq(0)
            yield dut.source.ready.eq(1)
            for _ in range(32):
                yield
                if (yield dut.source.valid):
                    received.append((yield dut.source.data))
            self.assertFalse((yield dut.overflow))
        run_simulation(dut, gen())
        self.assertEqual(bytes(received), frame)

    def test_response_arms_without_transmit_clock_enable(self):
        cmdw = Module()
        cmdw.done = Signal()
        dut = SDPHYCMDR(_sdpads_layout(4), 1e6, 1, cmdw)
        waiting = dut.fsm.ongoing("WAIT")
        def gen():
            yield dut.pads_out.ready.eq(0)
            yield dut.sink.valid.eq(1)
            yield dut.sink.length.eq(6)
            for _ in range(4):
                yield
                self.assertEqual((yield waiting), 0)
            yield cmdw.done.eq(1)
            for _ in range(3):
                yield
            self.assertEqual((yield waiting), 1)
        run_simulation(dut, gen())

    def test_command_timeout_preserves_descriptor_while_response_stalled(self):
        cmdw = Module()
        cmdw.done = 1
        dut = SDPHYCMDR(_sdpads_layout(4), 1e6, 1e-3, cmdw)
        def gen():
            yield dut.timeout.storage.eq(4)
            yield dut.clock_paused.eq(1)
            yield dut.sink.valid.eq(1)
            yield dut.sink.length.eq(6)
            for _ in range(16):
                yield
                self.assertFalse((yield dut.source.valid))
            yield dut.clock_paused.eq(0)
            for _ in range(10):
                yield
                if (yield dut.source.valid):
                    break
            self.assertEqual((yield dut.timeout_stage), 1)
            for _ in range(4):
                self.assertTrue((yield dut.source.valid))
                self.assertEqual((yield dut.source.status), SDCARD_STREAM_STATUS_TIMEOUT)
                self.assertFalse((yield dut.sink.ready))
                yield
            yield dut.source.ready.eq(1)
            yield
            self.assertTrue((yield dut.sink.ready))
            yield dut.sink.valid.eq(0)
            yield
            self.assertFalse((yield dut.source.valid))
        run_simulation(dut, gen())

    def test_registered_timeout_flag_keeps_exact_expiration(self):
        for command in [False, True]:
            for timeout in [0, 1, 2, 17]:
                with self.subTest(command=command, timeout=timeout):
                    if command:
                        cmdw = Module()
                        cmdw.done = 1
                        dut = SDPHYCMDR(_sdpads_layout(4), 1e6, 1e-3, cmdw)
                    else:
                        dut = SDPHYDATAR(_sdpads_layout(4), Signal(2), 1e6, 1e-3)
                    waiting = dut.fsm.ongoing("WAIT")
                    def gen():
                        yield dut.timeout.storage.eq(timeout)
                        yield dut.pads_out.ready.eq(1)
                        yield dut.source.ready.eq(1)
                        yield dut.pads_in.valid.eq(0)
                        for _ in range(2):
                            yield
                        yield dut.sink.valid.eq(1)
                        for _ in range(16):
                            if (yield waiting):
                                break
                            yield
                        else:
                            self.fail("receiver did not arm")
                        cycles = 0
                        while not (yield dut.source.valid):
                            yield
                            cycles += 1
                            self.assertLess(cycles, 32)
                        self.assertEqual(cycles, timeout + 1)
                        self.assertEqual((yield dut.source.status), SDCARD_STREAM_STATUS_TIMEOUT)
                    run_simulation(dut, gen())

    def test_queued_command_is_not_complete_while_clock_stopped(self):
        dut = SDPHYCMDW(_sdpads_layout(4))
        def gen():
            yield dut.sink.valid.eq(1)
            yield dut.pads_out.ready.eq(0)
            for _ in range(4):
                yield
                self.assertEqual((yield dut.done), 0)
            yield dut.sink.valid.eq(0)
            yield
            self.assertEqual((yield dut.done), 1)
        run_simulation(dut, gen())

    def test_208mhz_initialization_divider_and_legacy_prescale(self):
        # 208 MHz / 400 kHz needs divisor 520, beyond the legacy 9-bit CSR.
        for divider, shift, period in [(520, 0, 520), (250, 2, 1000)]:
            with self.subTest(divider=divider, shift=shift):
                dut = SDPHYClocker(divider_bits=10, max_divider_shift=2)
                dut.divider.storage.reset = divider
                edges = []
                def gen():
                    yield dut.divider_shift.eq(shift)
                    for _ in range(2 * period):
                        yield
                    for i in range(4 * period):
                        if (yield dut.ce):
                            edges.append(i)
                        yield
                run_simulation(dut, gen())
                self.assertEqual(len(edges), 4)
                self.assertEqual([b-a for a,b in zip(edges, edges[1:])], [period]*3)

    def test_command_echo_is_excluded_from_response_frame(self):
        class DUT(Module):
            def __init__(self):
                self.sdpads = Record(_sdpads_layout(4))
                self.accept_command = Signal()
                self.submodules.clocker = SDPHYClocker()
                self.submodules.io = SDPHYIO()
                self.io.add_data_i_ce(self.clocker, self.sdpads,
                    fast_ce=1, cmd_valid=self.accept_command)
                self.submodules.reader = SDPHYR(_sdpads_layout(4), cmd=True)
                self.comb += [
                    self.reader.pads_in.valid.eq(self.sdpads.cmd_i_ce),
                    self.reader.pads_in.cmd.i.eq(self.sdpads.cmd.i),
                    self.reader.source.ready.eq(1),
                ]
        dut = DUT()
        expected = [0x12, 0x00, 0x00, 0x09, 0x00, 0x13]
        captured = []
        @passive
        def monitor():
            while True:
                if (yield dut.reader.source.valid):
                    captured.append((yield dut.reader.source.data))
                yield
        def send():
            yield dut.clocker.fast_mode.eq(1)
            # Trailing host CRC bits must not start the card-response reader.
            for bit in [0, 1, 0, 0, 1, 0, 1, 1]:
                yield dut.sdpads.cmd.i.eq(bit)
                yield
                self.assertEqual((yield dut.sdpads.data_i_ce), 1)
            yield dut.sdpads.cmd.i.eq(1)
            yield dut.accept_command.eq(1)
            yield
            for value in expected:
                for i in reversed(range(8)):
                    yield dut.sdpads.cmd.i.eq((value >> i) & 1)
                    yield
            yield dut.accept_command.eq(0)
            for _ in range(8):
                yield
        run_simulation(dut, [send(), monitor()])
        self.assertEqual(captured, expected)

    def test_fast_clock_enable_hold_and_backpressure(self):
        dut = SDPHYClocker()
        def gen():
            yield dut.fast_mode.eq(1)
            yield dut.clk_en.eq(0)
            yield dut.force_run.eq(1)
            for _ in range(4):
                yield
            for _ in range(16):
                self.assertEqual((yield dut.ce), 1)
                yield
            yield dut.stop.eq(1)
            yield
            # The full-rate CE is registered; headroom covers this final bit.
            self.assertEqual((yield dut.ce), 1)
            yield
            self.assertEqual((yield dut.ce), 0)
            yield dut.stop.eq(0)
            yield dut.force_low.eq(1)
            for _ in range(3):
                yield
            self.assertEqual((yield dut.low_active), 1)
            self.assertEqual((yield dut.ce), 0)
            yield dut.force_low.eq(0)
            for _ in range(3):
                yield
            self.assertEqual((yield dut.ce), 1)
            yield dut.force_run.eq(0)
            for _ in range(3):
                yield
            self.assertEqual((yield dut.ce), 0)
        run_simulation(dut, gen())

    def test_fast_domain_legacy_divider_compatibility(self):
        dut = SDPHYClocker()
        dut.divider.storage.reset = 4
        samples = []
        def gen():
            yield dut.divider_shift.eq(1)
            for _ in range(20):
                yield
            for _ in range(64):
                samples.append((yield dut.ce))
                yield
        run_simulation(dut, gen())
        # A doubled PHY clock retains the BIOS divider's original SD rate.
        self.assertEqual(sum(samples), 8)

    def test_voltage_switch_clock_hold_has_no_short_high_pulse(self):
        # Software can request/clear a hold at any phase. With no core transfer
        # active, force_run must still provide clocks; force_low must hold the
        # actual (inverted) SDCLK low without truncating a high pulse.
        for divider in [2, 4, 8]:
            for phase in range(divider):
                with self.subTest(divider=divider, phase=phase):
                    dut = SDPHYClocker()
                    dut.divider.storage.reset = divider
                    samples = []
                    def gen():
                        yield dut.clk_en.eq(0)
                        yield dut.force_run.eq(1)
                        for _ in range(3*divider + phase):
                            yield
                        yield dut.force_low.eq(1)
                        for i in range(4*divider):
                            samples.append(1 - (yield dut.clk))
                            if i >= 2*divider:
                                self.assertEqual((yield dut.low_active), 1)
                                self.assertEqual((yield dut.clk), 1)
                            yield
                        yield dut.force_low.eq(0)
                        for _ in range(4*divider):
                            samples.append(1 - (yield dut.clk))
                            yield
                    run_simulation(dut, gen())
                    self.assertIn(1, samples[-2*divider:])
                    # Ignore the first/last partial high runs at capture edges.
                    runs = "".join(map(str, samples)).split("0")
                    for run in runs[1:-1]:
                        if run:
                            self.assertGreaterEqual(len(run), divider//2)

    def test_clocker_div0(self):
        # Effective Div = 2.
        def gen(dut):
            clk   = "__-_-_-_-_-_-_-_"
            ce    = "_-_-_-_-_-_-_-_-"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 0
        run_simulation(dut, gen(dut))

    def test_clocker_div1(self):
        # Effective Div = 2.
        def gen(dut):
            clk   = "__-_-_-_-_-_-_-_"
            ce    = "_-_-_-_-_-_-_-_-"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 1
        run_simulation(dut, gen(dut))

    def test_clocker_div2(self):
        # Effective Div = 2.
        def gen(dut):
            clk   = "__-_-_-_-_-_-_-_"
            ce    = "_-_-_-_-_-_-_-_-"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 2
        run_simulation(dut, gen(dut))

    def test_clocker_div3(self):
        # Effective Div = 4.
        def gen(dut):
            clk   = "___--__--__--__--"
            ce    = "_-___-___-___-___"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 3
        run_simulation(dut, gen(dut))

    def test_clocker_div4(self):
        # Effective Div = 4.
        def gen(dut):
            clk   = "___--__--__--__--"
            ce    = "_-___-___-___-___"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 4
        run_simulation(dut, gen(dut))

    def test_clocker_div5(self):
        # Effective Div = 6.
        def gen(dut):
            clk   = "____---___---___---_"
            ce    = "_-_____-_____-_____-"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 5
        run_simulation(dut, gen(dut))

    def test_clocker_div8(self):
        # Effective Div = 8.
        def gen(dut):
            yield dut.divider.storage.eq(8)
            clk   = "_____----____----___"
            ce    = "_-_______-_______-__"
            for i in range(len(clk)):
                self.assertEqual(c2bool(clk[i]),   (yield dut.clk))
                self.assertEqual(c2bool(ce[i]),    (yield dut.ce))
                yield
        dut = SDPHYClocker()
        dut.divider.storage.reset = 8
        run_simulation(dut, gen(dut))

    def test_ioemulator_timing(self):
        # Emulator IO as SDPHYIOGen: card clock inverted, idle high, Clk/Cmd registered (1 cycle).
        class DUT(Module):
            def __init__(self):
                self.pads   = Record([("clk", 1), ("cmd_i", 1), ("cmd_o", 1), ("cmd_t", 1),
                                      ("dat_i", 4), ("dat_o", 4), ("dat_t", 4)])
                self.sdpads = Record(_sdpads_layout(4))
                self.submodules.clocker = SDPHYClocker()
                self.submodules.io      = SDPHYIOEmulator(self.clocker, self.sdpads, self.pads)
        def gen(dut):
            yield dut.clocker.divider.storage.eq(4)
            yield dut.clocker.clk_en.eq(0)
            for _ in range(16):
                yield
            self.assertEqual((yield dut.pads.clk), 1) # Idle high.
            yield dut.clocker.clk_en.eq(1)
            prev_clk, prev_cmd = None, None
            for i in range(64):
                yield dut.sdpads.cmd.oe.eq(1)
                yield dut.sdpads.cmd.o.eq((i >> 2) & 1)
                yield
                if prev_clk is not None:
                    self.assertEqual((yield dut.pads.clk),   1 - prev_clk)
                    self.assertEqual((yield dut.pads.cmd_i), prev_cmd)
                prev_clk = (yield dut.clocker.clk)
                prev_cmd = (yield dut.sdpads.cmd.o)
        dut = DUT()
        run_simulation(dut, gen(dut))

    def test_phyr_cmd(self):
        def stim_gen(dut):
            yield dut.pads_in.valid.eq(1)
            #      ---s+0x55--0x00----0xff----0x00----
            cmd = "---_-_-_-_-________--------________"
            for i in range(len(cmd)):
                yield dut.pads_in.cmd.i.eq(c2bool(cmd[i]))
                yield
        def check_gen(dut):
            data = [0x55, 0x00, 0xff]
            yield dut.source.ready.eq(1)
            for i in range(len(data)):
                while (yield dut.source.valid) == 0:
                    yield
                self.assertEqual(data[i], (yield dut.source.data))
                yield
        dut = SDPHYR(_sdpads_layout(4), cmd=True)
        run_simulation(dut, [stim_gen(dut), check_gen(dut)])

    def test_phyr_data(self):
        def stim_gen(dut):
            data = [0xf, 0xf, 0x0, 0x5, 0xa, 0x5, 0x1, 0x2, 0x3]
            yield dut.pads_in.valid.eq(1)
            for i in range(len(data)):
                yield dut.pads_in.data.i.eq(data[i])
                yield
        def check_gen(dut):
            data = [0x5a, 0x51, 0x23]
            yield dut.source.ready.eq(1)
            for i in range(len(data)):
                while (yield dut.source.valid) == 0:
                    yield
                self.assertEqual(data[i], (yield dut.source.data))
                yield
        dut = SDPHYR(_sdpads_layout(4), data=True, data_width=4, skip_start_bit=True)
        run_simulation(dut, [stim_gen(dut), check_gen(dut)])

    def test_phyinit(self):
        def gen(dut):
            for n in range(4):
                yield dut.initialize.wr_stb.eq(1)
                yield
                yield dut.initialize.wr_stb.eq(0)
                yield dut.pads_out.ready.eq(1)
                clk   = "_" + "-"*80 + "__"
                for i in range(len(clk)):
                    self.assertEqual(c2bool(clk[i]), (yield dut.pads_out.clk))
                    yield
        dut = SDPHYInit(_sdpads_layout(4))
        run_simulation(dut, [gen(dut)])

    def test_phydatar_abort(self):
        # Data reader armed for a read whose Cmd failed: abort must return it to IDLE (SD clock
        # released, next request starts with a fresh timeout).
        data_width = Signal(2)
        dut        = SDPHYDATAR(_sdpads_layout(4), data_width, 1e6, 1e-3) # 1000 cycles timeout.
        idle       = dut.fsm.ongoing("IDLE")
        result     = []

        def gen():
            yield dut.pads_out.ready.eq(1)
            yield dut.pads_in.data.i.eq(0b1111)
            yield dut.sink.block_length.eq(512)
            yield dut.sink.last.eq(1)
            yield dut.sink.valid.eq(1)
            yield
            yield dut.sink.valid.eq(0)
            for _ in range(16):
                yield
            result.append(((yield idle), (yield dut.pads_out.clk)))
            yield dut.abort.eq(1)
            yield
            yield dut.abort.eq(0)
            yield
            result.append(((yield idle), (yield dut.pads_out.clk)))

        run_simulation(dut, gen())
        self.assertEqual(result, [(0, 1), (1, 0)])

    def test_phycmdw(self):
        def stim_gen(dut):
            data = [0x55, 0x00, 0xff]
            yield dut.sink.valid.eq(1)
            for i in range(len(data)):
                yield dut.sink.data.eq(data[i])
                yield dut.sink.last.eq(i == len(data) - 1)
                yield
                while (yield dut.sink.ready) == 0:
                    yield
        def check_gen(dut):
            yield dut.pads_out.ready.eq(1)
            #        ---0x55----0x00----0xff----
            cmd_o  = "___-_-_-_-________--------"
            cmd_oe = "__------------------------"
            for i in range(len(cmd_o)):
                self.assertEqual(c2bool(cmd_o[i]),  (yield dut.pads_out.cmd.o))
                self.assertEqual(c2bool(cmd_oe[i]), (yield dut.pads_out.cmd.oe))
                yield
        dut = SDPHYCMDW(_sdpads_layout(4))
        run_simulation(dut, [stim_gen(dut), check_gen(dut)])

    def test_phycmdr(self):
        def stim_gen(dut):
            yield dut.pads_in.valid.eq(1)
            #      ---s+0x55--0x00----0xff----0x00----
            cmd = "---_-_-_-_-________--------________"
            for i in range(len(cmd)):
                yield dut.pads_in.cmd.i.eq(c2bool(cmd[i]))
                yield
        def check_gen(dut):
            yield dut.pads_out.ready.eq(1)
            yield dut.sink.valid.eq(1)
            yield dut.sink.length.eq(3)
            yield dut.source.ready.eq(1)
            data = [0x55, 0x00, 0xff]
            last = [0b0,  0b0,  0b1]
            yield dut.source.ready.eq(1)
            for i in range(len(data)):
                while (yield dut.source.valid) == 0:
                    yield
                self.assertEqual(data[i], (yield dut.source.data))
                self.assertEqual(last[i], (yield dut.source.last))
                yield
        cmdw = Module()
        cmdw.done = 1
        dut  = SDPHYCMDR(_sdpads_layout(4), 1e6, 5e-3, cmdw)
        run_simulation(dut, [stim_gen(dut), check_gen(dut)])

    def test_phycrc(self):
        pass

    def test_command_final_byte_survives_tail_and_busy_backpressure(self):
        for length, busy in [(6, False), (17, False), (6, True)]:
            with self.subTest(length=length, busy=busy):
                cmdw = Module()
                cmdw.done = 1
                dut = SDPHYCMDR(_sdpads_layout(4), 1e6, 5e-3, cmdw)
                tail = dut.fsm.ongoing("CLK8")
                expected = [0x12, 0, 0, 9, 0, 0x13] if length == 6 else [0x3f] + list(range(16))
                received = []
                def card():
                    yield dut.pads_in.valid.eq(1)
                    yield dut.pads_in.data_i_ce.eq(1)
                    yield dut.pads_in.cmd.i.eq(1)
                    for _ in range(8):
                        yield
                    for value in expected:
                        for i in reversed(range(8)):
                            yield dut.pads_in.cmd.i.eq((value >> i) & 1)
                            yield
                    yield dut.pads_in.cmd.i.eq(1)
                    # DAT0 busy sampling must work even with CMD masked.
                    yield dut.pads_in.valid.eq(0)
                    for _ in range(64):
                        yield
                def host():
                    yield dut.pads_out.ready.eq(1)
                    yield dut.sink.valid.eq(1)
                    yield dut.sink.length.eq(length)
                    yield dut.sink.cmd_type.eq(SDCARD_CTRL_RESPONSE_SHORT_BUSY if busy else SDCARD_CTRL_RESPONSE_SHORT)
                    yield dut.sink.data_type.eq(SDCARD_CTRL_DATA_TRANSFER_NONE)
                    yield dut.pads_in.data.i.eq(0 if busy else 1)
                    tail_seen, stalled = False, 0
                    for _ in range(512):
                        if (yield tail):
                            tail_seen = True
                            self.assertEqual((yield dut.pads_out.cmd.oe), 0)
                        if tail_seen and stalled < 32:
                            yield dut.source.ready.eq(0)
                            stalled += 1
                        else:
                            yield dut.source.ready.eq(1)
                        if busy and stalled >= 16:
                            yield dut.pads_in.data.i.eq(1)
                        yield
                        if (yield dut.source.valid) and (yield dut.source.ready):
                            received.append((yield dut.source.data))
                            if (yield dut.source.last):
                                self.assertEqual((yield dut.sink.ready), 1)
                                yield dut.sink.valid.eq(0)
                                return
                    self.fail("last response byte was lost under backpressure")
                run_simulation(dut, [card(), host()])
                self.assertEqual(received, expected)

    def _run_phydataw(self, busy_cycles):
        # Write one 1-byte block; the card answers with an accepted CRC status token then holds
        # DAT0 low (busy) for busy_cycles (None: forever).
        data_width = Signal(2)
        dut        = SDPHYDATAW(_sdpads_layout(4), data_width, 1e6, 200e-6) # 200 cycles timeout.
        crc_state  = dut.fsm.ongoing("CRC")

        status     = []
        sink_ready = []

        def sink_gen():
            yield dut.pads_out.ready.eq(1)
            yield dut.sink.data.eq(0x5a)
            yield dut.sink.last.eq(1)
            yield dut.sink.last_block.eq(1)
            yield dut.sink.valid.eq(1)
            yield
            for _ in range(1024):
                if (yield dut.sink.ready):
                    sink_ready.append(True)
                    break
                yield
            yield dut.sink.valid.eq(0)

        def card_gen():
            yield dut.pads_in.valid.eq(1)
            yield dut.pads_in.data.i.eq(0b1111)
            for _ in range(1024):
                if (yield crc_state):
                    break
                yield
            # Start bit, CRC status token (010: accepted), end bit.
            for bit in [0, 0, 1, 0, 1]:
                yield dut.pads_in.data.i.eq(0b1110 | bit)
                yield
            # Busy.
            yield dut.pads_in.data.i.eq(0b1110)
            for _ in range(1024 if busy_cycles is None else busy_cycles):
                yield
            yield dut.pads_in.data.i.eq(0b1111)

        def source_gen():
            yield dut.source.ready.eq(1)
            for _ in range(1024):
                if (yield dut.source.valid):
                    status.append((yield dut.source.status))
                yield

        run_simulation(dut, [sink_gen(), card_gen(), source_gen()])
        return status, sink_ready

    def test_phydataw(self):
        status, sink_ready = self._run_phydataw(busy_cycles=32)
        self.assertEqual(status, [SDCARD_STREAM_STATUS_DATAACCEPTED])
        self.assertEqual(sink_ready, [True])

    def test_phydataw_busy_timeout(self):
        status, sink_ready = self._run_phydataw(busy_cycles=None)
        self.assertEqual(status, [SDCARD_STREAM_STATUS_DATAACCEPTED, SDCARD_STREAM_STATUS_TIMEOUT])
        self.assertEqual(sink_ready, [True])

    def test_phydataw_status_multiblock(self):
        # 2-block write answered with a CRC error (101) then accepted (010): the status fields sum
        # up the blocks of the write, cleared at the start of the next write.
        data_width = Signal(2)
        dut        = SDPHYDATAW(_sdpads_layout(4), data_width, 1e6, 200e-6)
        crc_state  = dut.fsm.ongoing("CRC")
        idle       = dut.fsm.ongoing("IDLE")
        fields     = dut.status.fields
        status     = []

        def sink_gen():
            yield dut.pads_out.ready.eq(1)
            yield dut.sink.data.eq(0x5a)
            yield dut.sink.last.eq(1)
            for last_block in [0, 1, 1]: # 2-block write, then a 1-block write.
                yield dut.sink.last_block.eq(last_block)
                yield dut.sink.valid.eq(1)
                yield
                for _ in range(1024):
                    if (yield dut.sink.ready):
                        break
                    yield
                yield dut.sink.valid.eq(0)
                yield
                if last_block:
                    for _ in range(4):
                        yield
                    status.append(((yield fields.accepted), (yield fields.crc_error), (yield fields.write_error)))

        def card_gen():
            yield dut.pads_in.valid.eq(1)
            yield dut.pads_in.data.i.eq(0b1111)
            for token in [[1, 0, 1], [0, 1, 0], [0, 1, 0]]:
                for _ in range(1024):
                    if (yield crc_state):
                        break
                    yield
                # Start bit, CRC status token, end bit, then a short busy.
                for bit in [0] + token + [1] + [0]*8:
                    yield dut.pads_in.data.i.eq(0b1110 | bit)
                    yield
                yield dut.pads_in.data.i.eq(0b1111)
                for _ in range(4):
                    yield

        def source_gen():
            yield dut.source.ready.eq(1)
            for _ in range(2048):
                yield

        run_simulation(dut, [sink_gen(), card_gen(), source_gen()])
        self.assertEqual(status, [(1, 1, 0), (1, 0, 0)])

    def test_phydatar_backpressure_no_timeout(self):
        # 1-bit read of a 4-byte block with the consumer stalled for longer than the timeout: the SD
        # clock is stopped (stop) during the stall and the timeout must not expire.
        data_width = Signal(2)
        dut        = SDPHYDATAR(_sdpads_layout(4), data_width, 1e6, 100e-6) # 100 cycles timeout.

        data   = [0xa5, 0x5a, 0x12, 0x34]
        bits   = [1]*4 + [0] # Idle/Start.
        for byte in data + [0x00, 0x00]: # Data + CRC16 (CRC value not checked here).
            bits += [(byte >> (7 - i)) & 1 for i in range(8)]
        bits  += [1]*32 # End/Idle.
        status = []

        def sink_gen():
            yield dut.pads_out.ready.eq(1)
            yield dut.sink.block_length.eq(len(data))
            yield dut.sink.last.eq(1)
            yield dut.sink.valid.eq(1)
            for _ in range(2048):
                if (yield dut.sink.ready):
                    break
                yield
            yield dut.sink.valid.eq(0)

        def card_gen():
            yield dut.pads_in.data.i.eq(0b1111)
            for _ in range(8):
                yield
            i = 0
            for _ in range(2048):
                stop = (yield dut.stop)
                yield dut.pads_in.valid.eq(~stop & 1)
                yield dut.pads_in.data.i.eq(0b1110 | bits[min(i, len(bits) - 1)])
                if not stop:
                    i += 1
                yield

        def source_gen():
            for _ in range(32):
                if (yield dut.source.valid):
                    break
                yield
            # Consumer stall (3x timeout).
            for _ in range(300):
                yield
            yield dut.source.ready.eq(1)
            yield
            for _ in range(1024):
                if (yield dut.source.valid):
                    status.append((yield dut.source.status))
                yield

        run_simulation(dut, [sink_gen(), card_gen(), source_gen()])
        self.assertNotIn(SDCARD_STREAM_STATUS_TIMEOUT, status)
        self.assertEqual(len(status), len(data) + 2) # Data + CRC16 (dropped by the core).

    def _run_phydatar(self, block_length, width):
        # Read of one block (CRC value not checked here), returns the source beats (last, drop).
        data_width = Signal(2, reset={1: SD_PHY_SPEED_1X, 4: SD_PHY_SPEED_4X}[width])
        dut        = SDPHYDATAR(_sdpads_layout(4), data_width, 1e6, 100e-3)
        crc_len    = {1: 2, 4: 8}[width]
        data       = [i & 0xff for i in range(block_length)] + [0x00]*crc_len
        nibbles    = [0xf]*4 + [0x0] # Idle/Start.
        for byte in data:
            if width == 1:
                nibbles += [0b1110 | ((byte >> (7 - i)) & 1) for i in range(8)]
            else:
                nibbles += [byte >> 4, byte & 0xf]
        nibbles   += [0xf]*32 # End/Idle.
        beats      = []

        def sink_gen():
            yield dut.pads_out.ready.eq(1)
            yield dut.sink.block_length.eq(block_length)
            yield dut.sink.last.eq(1)
            yield dut.sink.valid.eq(1)
            for _ in range(len(nibbles) + 64):
                if (yield dut.sink.ready):
                    break
                yield
            yield dut.sink.valid.eq(0)

        def card_gen():
            yield dut.pads_in.data.i.eq(0b1111)
            for _ in range(8):
                yield
            yield dut.pads_in.valid.eq(1)
            for n in nibbles:
                yield dut.pads_in.data.i.eq(n)
                yield

        def source_gen():
            yield dut.source.ready.eq(1)
            for _ in range(len(nibbles) + 64):
                if (yield dut.source.valid):
                    beats.append(((yield dut.source.last), (yield dut.source.drop)))
                yield

        run_simulation(dut, [sink_gen(), card_gen(), source_gen()])
        return beats, crc_len

    def test_phydatar_max_block_length(self):
        # Largest block_length (1023 bytes) in 4-bit mode: 1023 data + 8 CRC bytes, last on the
        # final CRC byte (the byte counter must not wrap).
        beats, crc_len = self._run_phydatar(block_length=1023, width=4)
        self.assertEqual(len(beats), 1023 + crc_len)
        self.assertEqual([i for i, (last, drop) in enumerate(beats) if last], [len(beats) - 1])
        self.assertEqual(sum(drop for last, drop in beats), crc_len)

    def test_read_crc_serial_checker_all_bus_widths(self):
        payload = [0xa5, 0x5a, 0x12, 0x34, 0x89, 0xab, 0xcd, 0xef] * 2
        for pipeline, width in [(p, w) for p in [False, True] for w in [1, 4, 8]]:
            for corrupt in [False, True]:
                with self.subTest(width=width, corrupt=corrupt, pipeline=pipeline):
                    symbols = []
                    for value in payload:
                        symbols += [(value >> i) & ((1 << width)-1)
                            for i in reversed(range(0, 8, width))]
                    crcs = [0] * width
                    for value in symbols:
                        for lane in range(width):
                            feedback = ((crcs[lane] >> 15) & 1) ^ ((value >> lane) & 1)
                            crcs[lane] = ((crcs[lane] << 1) & 0xffff) ^ (0x1021 if feedback else 0)
                    crc_symbols = [sum(((crcs[lane] >> i) & 1) << lane
                        for lane in range(width)) for i in reversed(range(16))]
                    if corrupt:
                        crc_symbols[7] ^= 1
                    idle = (1 << width)-1
                    frame = [idle]*4 + [0] + symbols + crc_symbols + [idle]*32
                    mode = Signal(2, reset={1: SD_PHY_SPEED_1X, 4: SD_PHY_SPEED_4X, 8: SD_PHY_SPEED_8X}[width])
                    dut = SDPHYDATAR(_sdpads_layout(width), mode, 1e6, 10e-3, input_pipeline=pipeline)
                    beats = []
                    def host():
                        # The pipelined receiver can arm without a transmit CE.
                        yield dut.pads_out.ready.eq(not pipeline)
                        yield dut.sink.block_length.eq(len(payload))
                        yield dut.sink.last.eq(1)
                        yield dut.sink.valid.eq(1)
                        yield dut.source.ready.eq(1)
                        for _ in range(len(frame)*2 + 64):
                            if (yield dut.source.valid):
                                beats.append(((yield dut.source.data), (yield dut.source.drop),
                                    (yield dut.source.last), (yield dut.source.status)))
                                if (yield dut.source.last):
                                    yield dut.sink.valid.eq(0)
                                    return
                            yield
                        self.fail("read CRC test did not finish")
                    def card():
                        yield dut.pads_in.data.i.eq(idle)
                        for _ in range(8):
                            yield
                        for value in frame:
                            yield dut.pads_in.data.i.eq(value)
                            yield dut.pads_in.valid.eq(1)
                            yield
                            if width == 8:
                                yield dut.pads_in.valid.eq(0)
                                yield
                    run_simulation(dut, [host(), card()])
                    self.assertEqual([b[0] for b in beats if not b[1]], payload)
                    self.assertEqual(len(beats), len(payload) + 2*width)
                    self.assertEqual(beats[-1][3], SDCARD_STREAM_STATUS_CRCERROR if corrupt else SDCARD_STREAM_STATUS_OK)

    def test_external_clock_pause_freezes_wait_and_data_timeout(self):
        for before_start in [False, True]:
            with self.subTest(before_start=before_start):
                mode = Signal(2, reset=SD_PHY_SPEED_4X)
                dut = SDPHYDATAR(_sdpads_layout(4), mode, 1e6, 100e-6,
                    external_clock_pause=True)
                waiting = dut.fsm.ongoing("WAIT")
                payload = [0xa5, 0x5a, 0x12, 0x34]
                frame = [15]*4 + [0]
                for value in payload + [0]*8:
                    frame += [value >> 4, value & 15]
                frame += [15]*32
                beats = []
                def host():
                    yield dut.pads_out.ready.eq(1)
                    yield dut.source.ready.eq(1)
                    yield dut.sink.block_length.eq(len(payload))
                    yield dut.sink.last.eq(1)
                    yield dut.sink.valid.eq(1)
                    paused, done = 0, False
                    for _ in range(1000):
                        trigger = (yield waiting) if before_start else bool(beats)
                        if trigger and not done:
                            paused = 300
                            done = True
                        yield dut.clock_paused.eq(paused != 0)
                        if paused:
                            paused -= 1
                            self.assertEqual((yield dut.stop), 0)
                        yield
                        if (yield dut.source.valid):
                            beats.append(((yield dut.source.data), (yield dut.source.drop),
                                (yield dut.source.status)))
                            if (yield dut.source.last):
                                yield dut.sink.valid.eq(0)
                                return
                    self.fail("read did not recover from external clock pause")
                def card():
                    yield dut.pads_in.data.i.eq(15)
                    for _ in range(8):
                        yield
                    i = 0
                    for _ in range(1000):
                        pause = (yield dut.clock_paused)
                        yield dut.pads_in.valid.eq(not pause)
                        yield dut.pads_in.data.i.eq(frame[min(i, len(frame)-1)])
                        if not pause:
                            i += 1
                        yield
                run_simulation(dut, [host(), card()])
                self.assertEqual([b[0] for b in beats if not b[1]], payload)
                self.assertNotIn(SDCARD_STREAM_STATUS_TIMEOUT, [b[2] for b in beats])


class TestSDPHYCSRLayout(unittest.TestCase):
    def test_csr_layout(self):
        # The register offsets are used by existing drivers (ex: Linux litex_mmc writes the settings
        # register at offset 0x18): new registers must be added after the existing ones.
        pads = Record([("clk", 1), ("cmd_i", 1), ("cmd_o", 1), ("cmd_t", 1),
                       ("dat_i", 4), ("dat_o", 4), ("dat_t", 4)])
        phy  = SDPHY(pads, "sim", 100e6)
        self.assertEqual([csr.name for csr in phy.get_csrs()], [
            "card_detect",     # 0x00.
            "clocker_divider", # 0x04.
            "init_initialize", # 0x08.
            "cmdr_timeout",    # 0x0c.
            "dataw_status",    # 0x10.
            "datar_timeout",   # 0x14.
            "settings",        # 0x18.
            "dataw_timeout",   # 0x1c.
        ])


class TestSDPHYDataWidth(unittest.TestCase):
    def _phy(self, n):
        pads = Record([("clk", 1), ("cmd", 1), ("data", n)])
        return SDPHY(pads, "xc7", 100e6)

    def test_data_width_capabilities(self):
        for n, constants, reset in [
            (1, [],                           SD_PHY_SPEED_1X),
            (4, ["support_4x"],               SD_PHY_SPEED_4X),
            (8, ["support_4x", "support_8x"], SD_PHY_SPEED_4X),
        ]:
            phy = self._phy(n)
            self.assertEqual(sorted(c.name for c in phy.get_constants()), constants)
            self.assertEqual(phy.settings.fields.data_width.reset.value, reset)

if __name__ == '__main__':
    unittest.main()
