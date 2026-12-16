# SPDX-License-Identifier: BSD-2-Clause

"""ECP5 SDR IO: DDR forwarded clock and tunable DDR input sampling.

The protocol PHY runs in a dedicated domain at up to 208 MHz. The legacy
divided clock is retained; fast mode transfers one SD bit per PHY cycle.
"""

from migen import *
from migen.genlib.cdc import MultiReg
from litex.gen import LiteXModule, Reduce
from litex.build.io import DDROutput
from litex.soc.interconnect.csr import CSRStorage, CSRStatus
from litesdcard.phy import SDPHYIO


class _CMDTurnaround(LiteXModule):
    """Qualify the returned CMD line once per transmitted frame."""
    def __init__(self, echo, sample, cmd):
        high = Signal()
        self.armed = Signal()
        self.sync += If(echo,
            high.eq(0),
            self.armed.eq(0),
        ).Elif(sample,
            high.eq(cmd),
            If(high & cmd, self.armed.eq(1)),
        )


class ECP5SDRPHYIO(SDPHYIO):
    def __init__(self, clocker, sdpads, pads, output_pipeline=False, clk_feedback=None):
        self.rx_phase = CSRStorage(1, description="Receive edge: 0=rising, 1=falling PHY clock.")
        self.rx_tap = CSRStorage(7, description="Absolute receive DELAYF tap, 0..127; change only while idle.")
        self.rx_busy = CSRStatus(1, description="Receive delay update in progress.")
        self.rx_limit = CSRStatus(1, description="A receive delay element reached its limit.")

        # Identical data on both DDR halves reproduces the divided clock.
        # Fast mode drives low on rising and high on falling PHY edges. Data
        # uses the same ODDR primitive, preserving its latency relative to CLK.
        output_latency = int(output_pipeline)
        # Select the whole-cycle round-trip alignment separately from the
        # fractional DELAYF setting. It matters at clock-stop boundaries.
        self.rx_cycle = Signal(3, reset=5)
        fast_ce = Signal(8 if output_pipeline else 6)
        self.sync += fast_ce.eq(Cat(clocker.ce, fast_ce[:-1]))
        # The input sees our own command while the output driver is enabled.
        # Align OE with the two-cycle output + IDDR + fabric receive pipeline,
        # so CMDR cannot mistake the transmitted CRC tail for a response start.
        cmd_echo = Signal(5 + output_latency)
        self.sync += cmd_echo.eq(Cat(sdpads.cmd.oe, cmd_echo[:-1]))
        cmd_frame = Signal.like(cmd_echo)
        self.sync += cmd_frame.eq(Cat(sdpads.cmd_frame, cmd_frame[:-1]))
        self.cmd_frame_sample = cmd_frame[-1]
        slow_clk = ~clocker.clk
        registered_ce = getattr(clocker, "registered_ce", False)
        if registered_ce:
            # Registered protocol CE moves divided-rate bit launches by one
            # cycle; move the divided physical clock/sample CE with them.
            slow_clk_d = Signal()
            self.sync += slow_clk_d.eq(slow_clk)
            slow_clk = slow_clk_d
        clk0 = Mux(clocker.fast_mode, 0, slow_clk)
        clk1 = Mux(clocker.fast_mode, clocker.ce, slow_clk)
        if output_pipeline:
            # Clock launch samples are continuously overwritten. Keep the
            # reset tree out of the forwarded clock register input path.
            clk0_d, clk1_d = Signal(reset_less=True), Signal(reset_less=True)
            self.sync += [clk0_d.eq(clk0), clk1_d.eq(clk1)]
            clk0, clk1 = clk0_d, clk1_d
        self.specials += DDROutput(clk0, clk1, pads.clk, clk=ClockSignal("sys"))

        # Load all five DELAYF elements together, then issue one MOVE pulse
        # per requested tap. Two cycles per MOVE keep pulse edges distinct.
        load, move = Signal(), Signal()
        count = Signal(7)
        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE", If(self.rx_tap.wr_stb, NextState("LOAD")))
        fsm.act("LOAD", self.rx_busy.status.eq(1), load.eq(1),
            NextValue(count, 0), NextState("LOW"))
        fsm.act("LOW", self.rx_busy.status.eq(1),
            If(count == self.rx_tap.storage, NextState("IDLE")).Else(NextState("MOVE")))
        fsm.act("MOVE", self.rx_busy.status.eq(1), move.eq(1),
            NextValue(count, count + 1), NextState("LOW"))

        limits = []
        rise_samples, fall_samples = [], []
        for name, pin, output, oe, sampled in [
                ("cmd", pads.cmd, sdpads.cmd.o, sdpads.cmd.oe, sdpads.cmd.i),
                *[(f"dat{i}", pads.data[i], sdpads.data.o[i], sdpads.data.oe,
                    sdpads.data.i[i]) for i in range(len(pads.data))]]:
            tri = TSTriple()
            delayed, rise, fall, limit = Signal(), Signal(), Signal(), Signal()
            rise_samples.append(rise)
            fall_samples.append(fall)
            limit_sync = Signal()
            self.specials += MultiReg(limit, limit_sync, odomain="sys")
            limits.append(limit_sync)
            # OE feeds the tristate control, not an output-data IO register.
            # Two registers match the ECP5 ODDR data pipeline.
            oe_delay = Signal(2 + output_latency)
            self.sync += oe_delay.eq(Cat(oe, oe_delay[:-1]))
            self.comb += tri.oe.eq(oe_delay[-1])
            if output_pipeline:
                output_d = Signal()
                self.sync += output_d.eq(output)
                output = output_d
            self.specials += [
                tri.get_tristate(pin),
                DDROutput(output, output, tri.o, clk=ClockSignal("sys")),
                Instance("DELAYF", p_DEL_MODE="USER_DEFINED", p_DEL_VALUE=0,
                    i_A=tri.i, o_Z=delayed, i_LOADN=~load,
                    i_MOVE=move, i_DIRECTION=0, o_CFLAG=limit),
                # Input/output registers share the IOLOGIC LSR. DDROutput
                # ties it low; received bits need no reset before a command.
                Instance("IDDRX1F", i_SCLK=ClockSignal("sys"), i_RST=0,
                    i_D=delayed, o_Q0=rise, o_Q1=fall),
            ]
            self.sync += sampled.eq(Mux(self.rx_phase.storage, fall, rise))
        if clk_feedback is not None:
            fb_delayed, fb_rise, fb_fall = Signal(), Signal(), Signal()
            self.specials += [
                Instance("DELAYF", p_DEL_MODE="USER_DEFINED", p_DEL_VALUE=0,
                    i_A=clk_feedback, o_Z=fb_delayed, i_LOADN=~load,
                    i_MOVE=move, i_DIRECTION=0),
                Instance("IDDRX1F", i_SCLK=ClockSignal("sys"), i_RST=0,
                    i_D=fb_delayed, o_Q0=fb_rise, o_Q1=fb_fall),
            ]
            self.feedback_rise = Cat(fb_rise, *rise_samples)
            self.feedback_fall = Cat(fb_fall, *fall_samples)
        self.sync += self.rx_limit.status.eq(Reduce("OR", limits))
        # At full rate the translated CMD line can still be low when the
        # nominal output-enable pipeline expires. Wait for two sampled idle
        # highs before admitting a start bit, then keep every response bit.
        self.turnaround = _CMDTurnaround(cmd_echo[-1], sdpads.data_i_ce, sdpads.cmd.i)
        # In the split PHY select the rate before the final sample-enable
        # register. Both paths keep their original pipeline depth.
        self.add_data_i_ce(clocker, sdpads, fast_ce=Array(fast_ce)[self.rx_cycle] if output_pipeline else fast_ce[-1],
            register_select=output_pipeline,
            slow_latency=3 + output_latency + int(registered_ce),
            cmd_valid=~cmd_echo[-1] & (~clocker.fast_mode | self.turnaround.armed))

        if hasattr(pads, "cmd_dir"):
            for value, pin in [(sdpads.cmd.oe, pads.cmd_dir),
                    (sdpads.data.oe, pads.dat0_dir), (sdpads.data.oe, pads.dat13_dir)]:
                if output_pipeline:
                    value_d = Signal()
                    self.sync += value_d.eq(value)
                    value = value_d
                self.specials += DDROutput(value, value, pin, clk=ClockSignal("sys"))
