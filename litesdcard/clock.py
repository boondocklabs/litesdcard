# SPDX-License-Identifier: BSD-2-Clause

"""Optional runtime PHY clock controller for LiteSDCard integrations."""

from migen import *

from litex.gen import LiteXModule
from litex.soc.interconnect import stream


# SD PHY Clock Control -----------------------------------------------------------------------------

class SDPHYClockControl(LiteXModule):
    """Switch rates from an always-running management clock domain.

    The integration stops admitting transfers, drains the PHY and DMA, and
    parks SDCLK low when quiesce is asserted. It synchronizes the resulting
    parked indication into this domain.

    The platform accepts a requested rate in Hz and returns the actual rate
    and an error flag. It responds only after the selected clock and reset
    release are stable. On error it reports the surviving rate, or zero if
    the PHY clock is unusable. In that case the PHY stays quiesced and a
    later request can recover it.

    The client accepts the response after updating rate-dependent settings.
    The integration must qualify sampling again before admitting payload
    transfers at a new rate.
    """
    def __init__(self, initial_hz):
        if not 0 < initial_hz < 2**32:
            raise ValueError("initial PHY clock rate must fit in 32 bits and be positive")

        request_layout  = [("hz", 32)]
        response_layout = [("hz", 32), ("error", 1)]
        self.request      = request      = stream.Endpoint(request_layout)
        self.response     = response     = stream.Endpoint(response_layout)
        self.pll_request  = pll_request  = stream.Endpoint(request_layout)
        self.pll_response = pll_response = stream.Endpoint(response_layout)
        self.active_hz = Signal(32, reset=initial_hz)
        self.quiesce   = Signal()
        self.parked    = Signal()

        # # #

        requested_hz = Signal(32)
        error        = Signal()
        fsm = self.fsm = FSM(reset_state="IDLE")
        self.comb += [
            self.quiesce.eq(~fsm.ongoing("IDLE") | (self.active_hz == 0)),
            pll_request.hz.eq(requested_hz),
            response.hz.eq(self.active_hz),
            response.error.eq(error),
        ]
        fsm.act("IDLE",
            request.ready.eq(1),
            If(request.valid,
                NextValue(requested_hz, request.hz),
                NextState("PARK"),
            ),
        )
        fsm.act("PARK",
            If(self.parked, NextState("REQUEST")),
        )
        fsm.act("REQUEST",
            pll_request.valid.eq(1),
            If(pll_request.ready, NextState("WAIT")),
        )
        fsm.act("WAIT",
            pll_response.ready.eq(1),
            If(pll_response.valid,
                NextValue(self.active_hz, pll_response.hz),
                NextValue(error, pll_response.error | (pll_response.hz == 0)),
                NextState("REPLY"),
            ),
        )
        fsm.act("REPLY",
            response.valid.eq(1),
            If(response.ready, NextState("IDLE")),
        )
