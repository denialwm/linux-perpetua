# Barbet fingerprint sensor

The Pixel 5a's rear fingerprint reader is an FPC1020-family sensor whose
SPI bus TrustZone owns. Linux never touches the sensor's bus: it resets the
module, waits for its interrupt, and relays command frames between one
userspace worker and the `fpctzappfingerprint` trusted application.

## Kernel side (this PR)

`drivers/misc/fpc-qsee.c` binds to the `fpc,fpc1020` node in the barbet
device tree (reset on GPIO 16, interrupt on GPIO 112, the phone's own
`fpctzappfingerprint.mbn` as firmware) and:

- loads and starts the trusted application through QSEECOM
  (`qcom_scm_qseecom_app_start()`); the image must come from the
  QSEECOM heap, which the device tree reserves and hands to the SCM as a
  region named `qseecom` (`memory-region-names`),
- registers the TA's two host services through
  `qcom_scm_qseecom_listener_register()`: the plain file service (ID
  `0xa`, 20 KiB) and the GlobalPlatform secure-file service (ID `0x7000`,
  504 KiB) that carries the template database. The GPFS buffer is
  allocated first so it starts at the 1 MiB-aligned pool base: TZ accepts
  the registration anywhere, but the TA's secure-file layer fails every
  store and load (`-6`, no request sent) unless the buffer is there. When the TA asks for a file
  while a call runs, the SCM call returns INCOMPLETE with that ID and the
  kernel hands the request to the listener node,
- exposes two misc devices:
  - `/dev/fpc_qsee`: the TAC command channel — send a frame to the TA,
    plus ioctls to pulse reset and wait for the sensor interrupt,
  - `/dev/fpc_qsee_listener`: one file-service request at a time; the
    worker reads it, answers, and the TA call continues.

The QSEECOM plumbing lives in `qcom_scm.c` (app start/shutdown, listener
register/unregister, the INCOMPLETE → listener-response loop). A listener
ID nobody registered gets a FAILURE response, so the application's call
fails with `-EIO` instead of stalling the secure world.

The shared `qcom_scm` changes are guarded: the tzmem pool only grows to
cover a trusted-application image on a device whose SCM node names a
`qseecom` region; every other QSEECOM user keeps its current pool.

## Userspace

The worker behind `/dev/fpc_qsee*`, the libfprint entry and the sensor
tail live in Phonewave (barbet/fingerprint-fpc).

## Testing

Boot a kernel with `CONFIG_FPC_QSEE` (barbet builds it in) and the
phonewave image, then check:

- `dmesg | grep fpc`: the driver probes, prints the TA build info, and
  `... started, app id N`; no `listener` warnings.
- `/dev/fpc_qsee` and `/dev/fpc_qsee_listener` exist.
- The phonewave worker opens both nodes; fprintd lists the device.
- Touching the sensor raises the interrupt; the worker captures frames.
- Both listeners register and the TA stores and reloads its template
  database through `0x7000` (`fpc_db_store`/`fpc_db_load` status 0).

- Enroll a finger, reboot, and unlock with it: the worker reloads the
  stored database through `0x7000` and verify matches.

Status: fully tested on barbet: capture, enrollment, verify, delete,
database persistence across reboots, and unlocking the phone with a
finger enrolled from Denial's settings. The enrollment commit needs the
authorization token the stock system gets from Gatekeeper; its
userspace provider (`qsee-rpmbd`, `fpc-hatd` over this series'
`qsee-rpmb` and `qsee-app`) is in Phonewave PR #44.
