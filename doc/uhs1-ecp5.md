# ECP5 UHS-I

LiteSDCard provides ECP5 SDR I/O for SDR50 at 100 MHz and SDR104 at 208 MHz.
Use `litesdcard.phy_ecp5.ECP5SDRPHYIO` as the `io_cls` of `SDPHY`. It
forwards SDCLK through a DDR output, samples CMD and DAT on both clock edges,
and uses ECP5 DELAYF elements to adjust input timing. The PHY retains its
divided-clock mode for initialization.

| PHY control | Purpose |
| --- | --- |
| `rx_phase` | Select the rising or falling receive edge. |
| `rx_tap` | Set the shared input delay from 0 to 127 taps while the PHY is idle. |
| `rx_busy` | Wait for the delay update to finish before issuing another command. |
| `rx_limit` | Check whether a delay element reached its limit. |
| `rx_cycle` | Align the receive sample enable when output pipelining is enabled. |
| `clk_feedback` | Optional returned SDCLK pin sampled alongside CMD and DAT. |

## Integration

The target supplies the PHY clock, 1.8 V signaling control, pin timing
constraints, and any clock-domain crossings between the PHY and the SD core.
A split-clock target can use `SDCore(with_read_burst=True)` to send one
descriptor per transfer and `read_crc4` to enable the hardware CRC16 checker
for four-bit reads. The block-to-memory DMA completes at its programmed byte
count, so one DMA operation can span multiple SD blocks.

For runtime switching, instantiate `SDPHYClockControl` in an always-running
management domain and connect its PLL endpoints to the target's clock-rate
controller. On `quiesce`, stop admitting transfers, drain the active transfer,
and park SDCLK low. Synchronize the resulting `parked` indication back into the
management domain. The target reports the actual rate once the clock and reset
release are stable.

Firmware handles voltage negotiation, mode selection, and receive tuning.
The ECPIX-5 integration uses a 12.5 MHz clock profile for CMD6 and tunes the
receive edge and delay after selecting the transfer mode. Qualify the selected
window with actual multi-block reads and hardware CRC checking.

## Board validation

The ECPIX-5 integration completed a two-minute soak alternating between SDR50
and SDR104 with Ethernet disconnected. All 53,545 reads of 128 KiB passed
hardware CRC. Sustained throughput was 46.21 MB/s at 100 MHz and 70.75 MB/s
at 208 MHz.
