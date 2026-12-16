import unittest

from migen import Signal, run_simulation
from litex.soc.interconnect import stream
from litesdcard.common import SDCARD_TUNING_BLOCK
from litesdcard.core import _SDReadCRC4


class TestReadCRC4(unittest.TestCase):
    def test_wire_trailer(self):
        payload = b"".join(word.to_bytes(4, "big") for word in SDCARD_TUNING_BLOCK)
        lane_crc = (0xe946, 0x8d06, 0xa2e5, 0xc59f)
        symbols = [sum(((crc >> bit) & 1) << lane for lane, crc in enumerate(lane_crc))
                   for bit in reversed(range(16))]
        trailer = bytes((a << 4) | b for a, b in zip(symbols[::2], symbols[1::2]))
        packets = [(payload, trailer, False)]
        for bit in range(8):
            packets.append((payload, trailer[:-1] + bytes([trailer[-1] ^ (1 << bit)]), True))
            packets.append((bytes([payload[0] ^ (1 << bit)]) + payload[1:], trailer, True))
        packets += [(payload, trailer[:-1], True), (payload, trailer + bytes(1), True),
                    (payload, trailer, False)]
        source = stream.Endpoint([("data", 8), ("drop", 1)])
        dut = _SDReadCRC4(source, Signal())

        def drive():
            for data, crc, expected in packets:
                error = False
                for idx, value in enumerate(data + crc):
                    yield source.data.eq(value)
                    yield source.valid.eq(1)
                    yield source.ready.eq(0)
                    yield source.drop.eq(idx >= len(data))
                    yield source.last.eq(idx == len(data) + len(crc) - 1)
                    yield
                    self.assertEqual((yield dut.error), 0)
                    yield source.ready.eq(1)
                    yield
                    error |= bool((yield dut.error))
                self.assertEqual(error, expected)

        run_simulation(dut, drive())


if __name__ == "__main__":
    unittest.main()
