# Redfin USB-C DisplayPort Alt Mode

Native DisplayPort video over USB-C does not work on the Pixel 5 (redfin).
The SoC's DisplayPort controller and QMP USB3+DP combo PHY are present, but
the physical SBU/AUX sideband path is not populated on this phone. The
kernel and DT changes that were tried for it were reverted.

## Stock board

- `sde_dp@ae90000` exists in the stock FDT with
  `qcom,dp-usbpd-detection = <&pm7250b_pdphy>`,
  `qcom,dp-aux-switch = <&fsa4480>`, and
  `qcom,usbplug-cc-gpio = <&tlmm 114>`.
- Stock `lito-redbull-display.dtsi` leaves `&sde_dp` disabled and removes it
  from the MDP connector list, so DisplayPort never comes up in stock.
- Stock `fsa4480@43` is described on `i2c@98c000` (Linux `i2c-1`), but the
  chip does not ACK on this board.

## Hardware result

With a USB-C to HDMI adapter in either connector orientation:

- PD and DisplayPort alternate-mode discovery work; Enter Mode, Status
  Update and Configure are ACKed with pin assignment D.
- QMP switches to USB3+DP, HPD arrives, and `card0-DP-1` briefly reports
  connected.
- `msm_dp` then fails every DPCD read over AUX with `-ETIMEDOUT` (for
  example `drm_dp_dpcd_probe: dpu_dp_aux: 0x00102 AUX -> (ret=-110)`),
  so there is no EDID, no modes and no link training.

## Why software cannot fix it

The DisplayPort controller, combo PHY, PD and alternate-mode state machine
all work. The failure is before link training: the DisplayPort AUX channel
needs the connector SBU1/SBU2 pins, normally routed through the FSA4480
switch. On redfin:

- FSA4480 does not ACK at `0x42`/`0x43`; `i2cdetect -y 1` sees only
  `0x50-0x53` and `0x5a`, also with all PMIC rails enabled.
- Toggling the stock `usbplug-cc` TLMM GPIO 114 does not make it ACK.
- Bus 1 is the correct `i2c@98c000`; other devices on it probe normally.
- The phone also lacks USB-C analog audio; the SBU/AUX switch path is not
  populated.

Without an AUX path, DPCD/EDID reads cannot succeed and native DisplayPort
output is impossible. The options for wired video are a DisplayLink or
other USB-video adapter, or streaming over USB or Wi-Fi.
