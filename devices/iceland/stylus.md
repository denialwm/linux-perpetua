# Pad 4 (iceland) stylus charging

The stylus charges on a coil in the top edge of the tablet. A MediaTek MT5806
wireless power transmitter drives the coil; the coil itself is fed by the
`pen_boost` boost converter, which the charger firmware sets over PMIC GLINK
(see `charging.md` for that rail's place in the power tree).

## Wiring

From the stock dtbo (fragment@52 for the node, fragment@54 and the PMIH0108
block for the pin states):

| Signal | Pin |
|---|---|
| I2C | `i2c_hub_1`, address 0x2b |
| Interrupt | TLMM 169, active high |
| Sleep | PMIH0108 GPIO 2 |
| Scan mode | PMIH0108 GPIO 7 |
| Off state | PMIH0108 GPIO 11 |
| Power switch | PMIH0108 GPIO 8 |
| Coil supply | `pen_boost`, 7.0 V idle, 10.0 V while a stylus is attached |

## What the firmware does

The driver loads `wireless_pen/25978/mt5806_firmware.bin` (31,160 bytes, the
project id is 25978) and compares its version with the one in the chip. After
that the chip runs on its own: it detects the stylus, negotiates power over its
own protocol and reports the stylus' battery level. The host only sets the coil
voltage and reads state.

The blob is **not** part of the image yet. It is installed by hand to
`/usr/lib/firmware/wireless_pen/25978/`. Without it the driver probes, logs a
version mismatch and the coil never runs.

## Verified on hardware

Bench of 2026-11-26 and 2026-11-27, kernel `stylus7`:

| Check | Result |
|---|---|
| Dock the pen | `present` 1, `tx_voltage` 7962–8009 mV |
| Coil current | 175 mA falling to 87 mA, constant-voltage taper |
| Boost rail | `pen_boost` at 10 V, `num_users` 2 while the coil runs |
| Bluetooth | the pen pairs on its own within about 3 s (Just Works) |
| Battery | BlueZ reports the level, `accessory-pair` writes it to `bt_capacity` |
| Undock | `present` 0, coil current 0, boost released |

## Userspace contract

One power supply, `mt5806-stylus`:

- `capacity`, `status`, `present`, `online`,
  `charge_control_start_threshold` (the level below which a full stylus is
  charged again, 80 from devicetree);
- `bt_address`: the address the coil read off the stylus, written by the chip;
- `bt_capacity`: the battery level from Bluetooth, written by BlueZ's reading
  through `accessory-pair`;
- a `change` uevent carrying `ACCESSORY_BT_ADDRESS`, `ACCESSORY_PRESENT` and
  `ACCESSORY_TYPE` on every dock and undock.

`accessory-pair` pairs the stylus and writes the battery level; `stylusd`
reports dock state. Both read this supply.

The driver also creates a vendor class device (`/sys/class/oplus_wireless/
pencil/`) carrying debug attributes. `stylusd` reads `present` and
`tx_current` from it, so it stays until `stylusd` reads the power supply
instead.

## Not done

- Pen input: the touch controller never sees the pen. See `PEN-INPUT.md`.
- The firmware blob is not packaged; see above.
- The factory Q-value calibration path is compiled in but never runs on this
  tablet; it is only reachable from the vendor class device.
