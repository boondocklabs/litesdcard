#
# This file is part of LiteSDCard.
#
# Copyright (c) 2017-2023 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2017 Pierre-Olivier Vauboin <po@lambdaconcept.com>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

# CRC ----------------------------------------------------------------------------------------------

class CRC(LiteXModule):
    def __init__(self, polynom, taps, dw, init=0, with_shift=False):
        self.reset  = Signal()
        self.enable = Signal()
        self.din    = Signal(dw)
        self.crc    = Signal(taps)

        # # #

        # Serial receive CRCs are explicitly initialized before each block.
        # Avoid distributing the domain reset into the high-speed CRC datapath.
        reg = [Signal(taps, reset=init, reset_less=with_shift) for i in range(dw+1)]

        # CRC LFSR
        for i in range(dw):
            inv = self.din[dw-i-1] ^ reg[i][taps-1]
            tmp = [inv]
            for j in range(taps -1):
                if((polynom >> (j + 1)) & 1):
                    tmp.append(reg[i][j] ^ inv)
                else:
                    tmp.append(reg[i][j])
            self.comb += reg[i+1].eq(Cat(*tmp))

        # Control
        update = If(self.enable, reg[0].eq(reg[dw]))
        if with_shift:
            self.shift = Signal()
            update = If(self.shift, reg[0].eq(reg[0] << 1)).Else(update)
        self.sync += If(self.reset, reg[0].eq(init)).Else(update)

        # Output
        self.comb += self.crc.eq(reg[0])

# CRC16 -------------------------------------------------------------------------------------

class CRC16(LiteXModule):
    def __init__(self, data_pads, count, serial_output=False):

        self.data_pads_out = data_pads_out = Signal(len(data_pads))

        self.enable = Signal()
        self.reset  = Signal()
        self.crc = []
        if serial_output:
            self.shift = Signal()

        # # #

        crcs  = [CRC(polynom=0x1021, taps=16, dw=1, init=0, with_shift=serial_output)
            for i in range(len(data_pads))]
        for i in range(len(data_pads)):
            self.submodules += crcs[i]
            self.crc.append(crcs[i].crc)
            self.comb += [
                crcs[i].reset.eq(self.reset),
                crcs[i].enable.eq(self.enable),
                crcs[i].din[0].eq(data_pads[i]),
            ]
            if serial_output:
                self.comb += [crcs[i].shift.eq(self.shift),
                    data_pads_out[i].eq(crcs[i].crc[15])]

        cases = {}
        for i in range(16):
            cases[i] = [
                data_pads_out[n].eq(crcs[n].crc[16-1-i]) for n in range(len(data_pads_out))
            ]

        if not serial_output:
            self.comb += Case(count, cases)
