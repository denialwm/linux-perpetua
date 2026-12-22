# Redfin fingerprint sensor

The Pixel 5's rear fingerprint reader is an FPC1020-family sensor whose
SPI bus TrustZone owns. Linux never touches the sensor's bus: it resets the
module, waits for its interrupt, and relays command frames between a
userspace worker and the `fpctzappfingerprint` trusted application.

## Kernel side

`drivers/misc/fpc-qsee.c` binds to the `fpc,fpc1020` node in the redfin
device tree (reset on GPIO 16, interrupt on GPIO 112, the phone's own
`fpctzappfingerprint.mbn` as firmware) and:

- loads and starts the trusted application through QSEECOM
  (`qcom_scm_qseecom_app_start()`); the image must come from the QSEECOM
  heap, which the device tree reserves and hands to the SCM as a region
  named `qseecom` (`memory-region-names`),
- registers the TA's two host services with
  `qcom_scm_qseecom_listener_register()`: the plain file service (ID
  `0xa`, 20 KiB) and the GlobalPlatform secure-file service (ID `0x7000`,
  504 KiB) that carries the template database,
- exposes `/dev/fpc_qsee` (TAC command channel, reset and IRQ ioctls) and
  `/dev/fpc_qsee_listener` (file-service callbacks).

The hardware wiring comes from the stock redfin device tree
(`fp_fpc1020`: reset TLMM GPIO 16, interrupt TLMM GPIO 112).

## keymaster64

Enrollment needs an authentication token from Gatekeeper, which runs
inside keymaster64; the bootloader loads it. Userspace reaches it, and
serves its RPMB listener (`0x2000`), through the generic `/dev/qseecom_app`
(`CONFIG_QCOM_QSEECOM_APP`), as on other QSEECOM phones. No redfin-specific
kernel code is involved.
