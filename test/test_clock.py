import unittest

from migen import run_simulation

from litesdcard.clock import SDPHYClockControl


class TestSDPHYClockControl(unittest.TestCase):
    def test_park_before_switch_and_hold_until_response_is_consumed(self):
        dut = SDPHYClockControl(208_000_000)

        def change(requested, actual, error):
            yield dut.request.hz.eq(requested)
            yield dut.request.valid.eq(1)
            yield
            assert (yield dut.request.ready)
            yield dut.request.valid.eq(0)
            yield
            assert (yield dut.quiesce)
            for _ in range(3):
                assert not (yield dut.pll_request.valid)
                yield

            yield dut.parked.eq(1)
            yield
            yield
            for _ in range(3):
                assert (yield dut.pll_request.valid)
                assert (yield dut.pll_request.hz) == requested
                yield
            yield dut.pll_request.ready.eq(1)
            yield
            yield dut.pll_request.ready.eq(0)
            yield

            for _ in range(3):
                assert (yield dut.quiesce)
                assert not (yield dut.response.valid)
                yield
            yield dut.pll_response.hz.eq(actual)
            yield dut.pll_response.error.eq(error)
            yield dut.pll_response.valid.eq(1)
            yield
            assert (yield dut.pll_response.ready)
            yield dut.pll_response.valid.eq(0)
            yield

            for _ in range(3):
                assert (yield dut.quiesce)
                assert (yield dut.response.valid)
                assert (yield dut.response.hz) == actual
                assert (yield dut.response.error) == error
                yield
            yield dut.response.ready.eq(1)
            yield
            yield dut.response.ready.eq(0)
            yield dut.parked.eq(0)
            yield
            assert (yield dut.quiesce) == (actual == 0)

        def stimulus():
            assert (yield dut.active_hz) == 208_000_000
            yield from change(100_000_000, 100_000_000, 0)
            yield from change(150_000_000, 100_000_000, 1)
            yield from change(200_000_000, 0, 1)
            yield from change(208_000_000, 208_000_000, 0)

        run_simulation(dut, stimulus())


if __name__ == "__main__":
    unittest.main()
