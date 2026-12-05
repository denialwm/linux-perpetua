# Barbet fingerprint: a real FPC1020 driver across kernel and phonewave

Date: 2026-12-04
Status: design for review
Supersedes: linux-perpetua PR #73 (`barbet/fingerprint`)

## Intent and why

PR #73 was a bring-up tool. It proved that the FPC1020 on the Pixel 5a
(barbet) is driven entirely by the signed `fpctzappfingerprint` trusted
application, that the TA is not preloaded and must be loaded from the
phone's own firmware, and that a Linux process can talk to it and drive
the sensor. The review then asked for the fingerprint work to come back
as a real interface:

- a driver bound to a fingerprint node in the barbet device tree,
- talking only to its own trusted application,
- with the user-facing part in libfprint/fprintd,
- and enrollment completing.

The same review said the `qcom_scm` QSEECOM image-loading calls should
land together with the driver that uses them, so they are not left in the
tree without a user. That makes this one feature spanning two
repositories, landed together and tested together:

- **linux-perpetua**: the fingerprint driver, its binding and DT node, and
  the QSEECOM support it needs.
- **phonewave**: the FPC worker behind the shared fingerprint helper, the
  libfprint discovery entry, the sensor tail, and the Gatekeeper
  authorization it needs.

## Goals

- Bind a `fpc,fpc1020` platform driver to the barbet fingerprint node.
- Load only the named `fpctzappfingerprint` TA, from the phone's own
  firmware, through QSEECOM image loading.
- Expose a fixed kernel interface to one userspace worker: send a TAC
  command to that TA, wait for the sensor interrupt, pulse reset, and
  serve the TA's file-service listener.
- Add the phonewave FPC worker, the libfprint discovery entry and the
  barbet sensor tail, so fprintd can probe, enroll, verify, list and
  delete.
- Complete an enrollment on the phone, persist it across a reboot, and
  verify it.
- Remove `fpc_qsee` from PR #73 and replace #73 with the new kernel
  series.

## Non-goals

- No support for other FPC sensors or other phones in this series. The
  binding and driver are generic where that costs nothing, but only
  barbet is tested.
- No front-sensor or camera work. Those stay in their own PRs.
- No change to the stock vendor boot chain, TZ apps or partitions. The TA
  is loaded at runtime by Linux.
- No extraction, inspection or use of TZ key material. The Gatekeeper HAT
  stays opaque normal-world data.
- No generic userspace QSEECOM interface. The node belongs to one driver
  and one TA.

## Anti-goals

- A debugfs or module-parameter channel that can address an arbitrary TA
  by ID.
- A driver that registers its own platform device, or that loads on any
  machine with QSEECOM.
- A kernel interface whose only user is a test tool.
- A "proper driver" that still cannot complete enrollment.

## Constraints

- Small PRs, one branch and worktree each. Existing worktrees and branches
  stay untouched.
- Never write a partition other than `boot_b`. Slot A and Android stay
  untouched; the phone stays on slot b.
- Test on the phone before opening a PR, and record the tested Image
  SHA-256.
- The phone is currently offline. Code and builds can proceed; final
  testing and opening the PRs wait for it.
- Upstream base is `perpetua/v7.3` at `fb7f27a1a4dd` (2026-12-03).
- The kernel host cannot build a full image: no vault, no aarch64 GCC, no
  `mkfs.erofs`. Kernel and module builds use the existing `camcc-test`
  toolchain and extracted boot binaries.

## What exists already

### Kernel

- `barbet/fingerprint-listeners` (`58c87bb`, based on Linux 7.3-rc2) has
  a platform `fpc_qsee` driver: DT node, reset/IRQ GPIOs, TAC command,
  reset and IRQ-wait ioctls, and QSEECOM listener plumbing. It is not
  upstream shape: module parameters, file-scope globals, a debugfs `raw`
  file that takes an arbitrary app ID, listener and command channels mixed
  in one driver.
- PR #73 (`0f2f2ce`) carries the `qcom_scm` QSEECOM image loading, a
  barbet allowlist entry, a reserved QSEECOM heap, tzmem sizing and 4 MiB
  alignment. The review accepts the image-loading shape but asks for the
  pool/alignment and enum fixes listed below.
- The tree already has fingerprint platform-control bindings and drivers
  for other phones: `goodix,gum5228`, `jiiov,jv0307`,
  `oneplus,aston-fingerprint`, all using `drivers/misc/tee-fp.c` and
  `/dev/tee_fp` for power, reset and interrupt while the TA is reached
  directly through qcomtee.
- `include/uapi/linux/tee_fp.h` is the established control ABI for a
  sensor whose SPI the secure world owns.

### Phonewave

- `services/fingerprint/uff/libfprint/uff.c` is the shared libfprint
  driver. It discovers a sensor from a table of platform driver plus
  compatible pairs and starts the helper named by the phone's
  `fingerprint/sensor.conf`.
- `services/fingerprint/uff/helper/` is the Rust helper. It validates
  UFW1/UFF1 records between the driver, the worker and the optional
  contact child.
- `services/fingerprint/goodix/` and `services/fingerprint/jiiov/` are
  complete workers for other TEE sensors; `jiiov/jiiov-worker.c` is the
  closest shape to an FPC worker.
- `services/fingerprint/goodix/gatekeeper-worker.c` already asks the
  keymaster64 TA for a signed 69-byte HAT for a supplied challenge, and
  `goodix-authorization.h` already wraps that socket request.

### Prior art

- `brysonwf/linuxduobench` documents the FPC TAC protocol on mainline: a
  64-byte request `{shared_size, shared_phys}`, a command block in the
  shared page `{group, cmd, status, ...}`, sensor init `(0x0a,0)`, arm
  `(0x0a,3)`, capture `(0x0a,4)`, enrol `(0x0b,1)`, end enrol `(0x0b,2)`,
  identify `(0x0b,3)`, template list `(0x0b,7)`, empty DB `(0x0b,6)`,
  DB load/store through file-service listener `0xa`, and the Gatekeeper
  HAT at `(3,2)` challenge then `(3,3)`.
- Qualcomm `minkipc` documents the file-service commands (`0x202` open,
  `0x207` read, `0x208` write, `0x209` close, `0x20a` lseek, `0x210`
  mkdir, `0x217` rename, `0x21c` get-errno).
- `wrobelda/goodix-fp-spi-linux` is the reference for a userspace file
  service and a libfprint driver over a QSEECOM backend.

## Approaches considered

1. **Full stack across both repositories, landed together** (chosen). It
   is the only approach that satisfies "driver with a user" and can prove
   enrollment. It costs the most work and needs the phone.
2. **Kernel driver first, userspace follow-up.** Faster, but leaves the
   driver without an in-tree user, which the review explicitly rejected.
3. **TEE-subsystem QSEECOM backend** based on wrobelda's
   `drivers/tee/qseecom`. Good prior art, but rewrites the `qcom_scm`
   work the review already called reasonable, and its supplicant assumes
   a different listener model.

Rejected: reusing `/dev/tee_fp` unchanged. It can control power, reset and
interrupt, but it cannot start a TA that the boot chain did not preload.
Barbet's FPC TA must be loaded by Linux, so a command channel bound to
that one TA is required.

## Prerequisite: barbet boot tail (already upstream)

The mechanism is already in `upstream/main`; no feature work is needed.
What remains is to prove it end to end on this phone, because the
vault and linux-perpetua-build tree are missing here.

- **Early userspace.** `image/initramfs/init` already has `tail_offset()`
  with the v2 layout (kernel, ramdisk, second stage, page size, recovery
  DTBO and DTB, with the tail after the DTB) and the v4 layout. Commit
  `3e7be4d`.
- **Packer.** `linux-perpetua`'s `devices/boot/android-v2 --tail` writes
  the erofs at the page after the DTB, keeps the header sizes unchanged,
  and puts the AVB footer after it. Barbet's upstream
  `devices/barbet/boot/build-boot.sh` already calls it together with
  `image/boot-tail` and `image/init-boot --ramdisk`.
- **Build host.** `image/boot-tail` needs `mkfs.erofs`, which this host
  does not have; use a container. `image/init-boot` needs the
  vault's `busybox` and `dropbearmulti`; use the copies extracted from
  the published `init_boot.img`.
- **Release and firmware.** Assemble a release layout from
  `camcc-test-build`, and take the ADSP, WLAN, RT5514P and QCA firmware
  from the phone's own staged copies or the stock `vendor.img` dump,
  matching the upstream `build-boot.sh` list.
- **Barbet tail content for this feature.** After the verification boot,
  `devices/barbet/boot/tail/` gains
  `firmware/qcom/sm7250/google/barbet/fpctzappfingerprint.mbn` and
  `fingerprint/sensor.conf`.
- **Test.** Flash `boot_b` once with the tail image; confirm the early
  userspace mounts the right slot's tail at `/usr/lib/modules`, the
  firmware path points into it, and the phone reaches the installed
  root. After that, RAM boots can test kernel changes because the
  on-disk initramfs is the v2-aware one.

## Design

### Kernel series

New branch `barbet/fingerprint-qsee`, worktree separate from existing
ones, based on `upstream/perpetua/v7.3` (`fb7f27a1a4dd`).

Commits, in order, each building and each with one reason to exist:

1. `firmware: qcom: scm: add QSEECOM app start`
   - `qcom_scm_qseecom_app_start()`, `_app_shutdown()`.
   - A dedicated app-manager command enum (`QSEECOM_TZ_CMD_APP_START`,
     `QSEECOM_TZ_CMD_APP_SHUTDOWN`) so these are not numerically confused
     with `APP_SEND` and `APP_LOOKUP`, which belong to a different service.
   - No `services_load()` in this series: barbet's common services
     (cmnlib/cmnlib64) live in the TZ's own flashed storage, and PR #73
     started the TA without them. An API without an in-tree user is what
     the review asked us to avoid; it can come with a phone that needs it.
   - Allocate the image through an explicit 4 MiB-aligned path and fail if
     the address is not aligned; do not rely on a later small allocation
     landing elsewhere.
   - Size the tzmem pool for image loads only for nodes that opt in (the
     SCM node with a `memory-region`), not for every Qualcomm device.
   - No `Assisted-by: LLM` or generated-by paragraph in any commit.
2. `firmware: qcom: scm: allow QSEECOM on the barbet`
   - Keep the allowlist alphabetical.
3. `firmware: qcom: scm: add QSEECOM listener support`
   - Register/unregister a listener with a callback.
   - Service the `INCOMPLETE -> handler -> listener response` loop; a
     missing or slow handler answers failure so a TA call never hangs.
   - Separate commit because it is a distinct capability needed by the
     file service, and it is the part most likely to need its own review.
4. `arm64: dts: qcom: barbet: reserve the QSEECOM heap for the SCM`
   - `memory-region` for the SCM node, sized for the TA image, with a
     comment giving the stock value and why.
5. `dt-bindings: misc: describe the FPC1020 QSEECOM sensor`
   - `Documentation/devicetree/bindings/misc/fpc,fpc1020.yaml`:
     `compatible`, `reset-gpios`, `interrupt-gpios`, optional
     `vdd-supply`, `firmware-name`, `pinctrl-0`, `pinctrl-names`.
   - The description says the secure world owns SPI, the driver loads the
     named TA, and the userspace part lives in libfprint.
6. `misc: fpc-qsee: load and talk to the FPC1020 trusted application`
   - Platform driver `fpc-qsee`, compatible `fpc,fpc1020`, built as a
     module and loaded by `modules-load.d` (the pattern this phone already
     uses, for example the `ipa` module), so it probes after the root's
     firmware is reachable.
   - Owns reset and interrupt; optional regulator.
   - `request_firmware()`s exactly the DT's `firmware-name`
     (`qcom/sm7250/google/barbet/fpctzappfingerprint.mbn`). The whole
     `.mbn` is the form the TA accepts; no split-image fallback.
   - Registers file-service listener `0xa` and serves it through a second
     misc device.
   - `/dev/fpc_qsee`: `IOC_CMD` (one page in, one page out, status from
     the TA), `IOC_RESET`, `IOC_WAIT_IRQ`.
   - `/dev/fpc_qsee_listener`: `read()` returns `{u32 id, u32 size,
     buffer}`, `write()` is `{u32 id, s32 status, reply}`, `poll()` waits.
   - No module parameters, no debugfs, no arbitrary app ID. Every command
     goes to the TA this driver started.
   - Store state in `struct fpc_qsee` owned by the device, not in
     file-scope globals.
   - Device removal shuts the TA down and frees the image and listener
     buffers in the right order.
7. `arm64: dts: qcom: barbet: describe the fingerprint sensor`
   - Node under `/soc`: `compatible = "fpc,fpc1020"`, reset GPIO 16
     active low, interrupt GPIO 112 active high, the pinctrl states,
     `firmware-name = "qcom/sm7250/google/barbet/fpctzappfingerprint.mbn"`.
   - No `vdd-supply` unless the board has one; the downstream node has
     none.

UAPI lives in `include/uapi/linux/fpc_qsee.h`.

Why a separate driver rather than extending `tee-fp`: the existing
`/dev/tee_fp` ABI is a power/reset/interrupt control ABI for sensors
whose TA is already running. Adding a TA command channel there would put
QSEECOM semantics on every Goodix and JIIOV phone. A separate driver keeps
the existing users untouched and makes the one-TA rule obvious.

### Userspace series

New phonewave branch `barbet/fingerprint-fpc`, worktree separate from
existing ones, based on `upstream/main`.

1. **FPC worker** `services/fingerprint/fpc/fpc-worker.c`
   - Speaks the existing UFW1/UFF1 records on stdin/stdout, so the shared
     helper needs no protocol change.
   - Owns `/dev/fpc_qsee`, `/dev/fpc_qsee_listener`, the TA session, the
     template DB path under `/var/lib/phonewave-fingerprint/fpc/`, and the
     Gatekeeper authorization.
   - Operations: probe/open, enroll, verify, identify, list, delete,
     suspend, resume.
   - The file-service thread implements listener `0xa` with real file
     descriptors rooted at the template directory; paths cannot escape.
   - Enroll follows the verified Duo order: reset, sensor init, load or
     create DB, the authorization token for the TA's challenge, begin,
     per-touch arm/wait IRQ/capture/enrol until the countdown reaches
     zero, end, store DB.
   - Verify follows the same order without begin/end and reports the
     matched template.
   - List and delete use the TA's own template API, so the TA stays the
     source of truth.
   - The token comes from Denial's root-only enroll broker at
     `/run/fingerprint-enroll/enroll.sock` — the same NXEA1/NXER1 protocol
     and 69-byte token `goodix-authorization.h` already speaks, with the
     FPC worker's own group ID. No helper change. If barbet's TA turns
     out not to require a token, the worker skips it; the first on-phone
     enroll decides.
2. **Discovery** in `services/fingerprint/uff/libfprint/uff.c`
   - Add `.platform_driver = "fpc-qsee"`,
     `.platform_compatible = "fpc,fpc1020"` to the existing table.
   - No new libfprint driver: the shared driver already starts the helper
     and lets `sensor.conf` name the worker.
3. **Package** `services/fingerprint/fpc/` into the existing
   `fingerprint-phonewave` recipe, with the worker installed beside the
   others.
4. **Idle contact child** `services/fingerprint/uff/uff-idle-contact.c`
   - The helper always starts a contact child for enroll and verify and
     requires its DFP1 handshake. Barbet's sensor is on the back: no
     screen area to light and no touchscreen mark to watch.
   - The idle child answers `waiting`, `ready 1` on `present` and
     `stopped 1 0` on `finish`, and handles suspend/resume. The worker
     itself waits for the sensor IRQ.
   - Installed as `idle` beside `presentation` and `touch`.
5. **Tail** `devices/barbet/boot/tail/`
   - The tail carries `firmware/qcom/sm7250/google/barbet/fpctzappfingerprint.mbn`
     (whole image, 825367 bytes, taken from the stock `vendor_a` inside
     `super` when the tail is built) and `fingerprint/sensor.conf`.
   - `sensor.conf`: `Id=barbet-fpc1020`,
     `Name=FPC1020 (native, experimental)`, `Templates=5`, `Worker=fpc`,
     `Contact=idle`. `Firmware=` documents the stock source.
   - The module itself rides in the release's modules directory in the
     same tail. `fpc-qsee` has `MODULE_DEVICE_TABLE(of, ...)`, so udev
     loads it when the DT node appears; no `modules-load.d` entry and no
     phonewave provision script for this feature.
   - `Storage` names the template directory and its size limit.
6. **Denial presentation**: none. The sensor is on the back; nothing is
   lit and the touchscreen is not involved.

### Interfaces and contracts

- Kernel to worker:
  - `IOC_CMD` takes and returns one page. The worker puts
    `{u32 group, u32 cmd, i32 status, ...}` at offset 0 and the driver
    wraps it in the 64-byte TAC request with its own shared page.
  - `IOC_WAIT_IRQ` blocks until the sensor line rises, with a timeout;
    a zero timeout clears the latched flag.
  - `IOC_RESET` asserts or releases reset; the worker owns the timing.
  - Listener `read`/`write`/`poll` carry one request at a time and are
    exactly the format the existing `qcom_scm` callback fills.
- Worker to helper: existing UFW1 records. No helper change.
- Worker to authorization broker: existing socket request and 69-byte
  response, as the Goodix worker already uses.
- DT binding: one node, one TA name. The driver refuses to bind without
  `firmware-name`.

### Error handling

- TA load failure: probe fails loudly, no device node, no half-started
  session.
- Missing listener daemon: the callback answers failure within 10 s; the
  TA call returns an error instead of hanging.
- Worker crash: the helper reports a worker failure to libfprint; the
  driver's file release resets and powers down the sensor.
- Reboot without a saved DB: the worker loads an empty DB and reports an
  empty template list, not an error.
- Token unavailable: enroll fails with a clear "authorization required"
  error instead of a generic capture failure; if the TA accepts enroll
  without a token the worker proceeds.

### Security

- The only TA the driver can address is the one it loaded from the DT's
  `firmware-name`.
- No debugfs or module parameters.
- The listener daemon is rooted at the template directory and rejects
  `..` and absolute escapes.
- The HAT and keymaster blobs are never logged, stored or parsed beyond
  the opaque hand-off.
- `/dev/fpc_qsee*` is root-only, mode 0600.

## Testing plan

1. Kernel build with the barbet config and `CONFIG_VIDEO_QCOM_CAMSS=m` is
   not relevant here, but the series must build both built-in and modular
   for the new driver and QSEECOM code.
2. Boot the new Image on `boot_b` only. Check:
   - `fpc-qsee` binds to the DT node,
   - the TA starts and the build-info probe succeeds,
   - `/dev/fpc_qsee` and `/dev/fpc_qsee_listener` exist,
   - no `-EPROBE_DEFER`, no listener warnings, no TZ faults.
3. Run the FPC worker by hand: build info, sensor init, arm, IRQ, capture.
4. Tail: the early userspace mounts the release at `/usr/lib/modules`,
   `firmware_class/path` points into it, the driver probes from the tail's
   modules, the TA loads from the tail's firmware and the helper finds
   `sensor.conf` through fprintd's existing bind.
5. Enroll a finger through fprintd, confirm the countdown reaches zero,
   end enrol returns a template ID, and the DB is written under the
   template directory.
6. Reboot; confirm the DB loads and `fprintd-verify` matches the enrolled
   finger.
6. List and delete one template; confirm the TA and fprintd agree.
7. Suspend and resume with the worker idle; confirm no IRQ storm and the
   sensor re-initialises on the next operation.
8. Re-test PR #73's non-fingerprint pieces are gone: no `fpc_qsee`
   bring-up module, no debugfs, no module parameters.
9. Record the tested Image SHA-256 in both PR descriptions and in
   `perpetua-barbet/record.md`.

## Slices

Each slice is a vertical outcome that can be tested on the phone; the
first three can be prepared while the phone is offline.

1. **SCM can load an image.** The barbet SCM node reserves the heap; a
   probe call loads and starts the TA; `dmesg` shows the build info.
2. **The driver binds and controls the sensor.** The DT node, binding and
   driver probe; reset and IRQ are visible from userspace; the TA accepts
   sensor init.
3. **The worker speaks to the TA.** The FPC worker gets build info, arms
   the sensor, waits for the IRQ and captures an image.
4. **The tail mounts and holds across a reboot.** The early userspace
   mounts the right slot's erofs at `/usr/lib/modules`, the firmware path
   points into it, and the driver, TA and `sensor.conf` all come from the
   tail.
5. **Templates persist.** Listener `0xa` serves the TA's file requests;
   the DB is written and loaded across a reboot.
6. **fprintd enrolls and verifies.** The libfprint table entry and the
   worker complete an enrollment and a verification.
7. **Ship it.** Rebase both branches on current upstream, re-test,
   record the Image hash, and open the two PRs with cross-links; then
   close #73.

## Risks and open items

- **Authorization requirement.** The Duo needed a Gatekeeper-signed token
  to commit a template. Barbet's TA may or may not enforce the same, and
  the Denial broker may key its checks to the Goodix group. The design
  reuses the existing broker protocol; the first on-phone enroll decides.
  If barbet's TA does not need a token, the worker skips it; if the
  broker refuses the FPC group, that is a Denial-side question to raise,
  not something to work around in the worker.
- **Firmware form.** The TA must be loaded from the whole `.mbn`; the
  `.mdt` split form was rejected on the Duo. The stock vendor partition
  carries both; provisioning installs the whole image.
- **Listener review.** The listener API was not in #73's head, so the
  reviewer has not seen it. It is required for the TA's template DB;
  the commit message and PR description should point at Qualcomm
  `minkipc` and the downstream `qseecom` protocol as prior art.
- **Tail layout is new for v2.** Barbet's `fsoffset` must be computed
  from the kernel, ramdisk and DTB sizes instead of the page after the
  kernel. The prerequisite series changes the early userspace, the
  packer and the build host together; a wrong offset leaves the phone in
  rescue with no modules, so it is tested on `boot_b` before the
  fingerprint work starts.
- **Build-host tools.** `mkfs.erofs` and a release layout are missing on
  this host. The prerequisite builds the tool from source and assembles
  the release layout from the existing kernel build, recording both.
- **Full image build.** The host still lacks the vault and aarch64 GCC;
  the existing extracted boot binaries and host lz4 remain the build
  path.

## Calls made by the builder

- A separate `fpc-qsee` driver instead of extending `tee-fp`, so the
  existing Goodix and JIIOV ABI is untouched.
- `fpc,fpc1020` as the compatible, matching the tree's sensor-vendor
  bindings, rather than a board-specific `google,barbet-*` compatible.
- `services_load()` stays out of the series: barbet's TZ has its common
  services flashed, and the review wants no API without an in-tree user.
- The libfprint discovery entry goes into the existing shared `uff.c`
  rather than a new driver file.
- The worker is named `fpc` and speaks the existing UFW1 records, so the
  helper stays unchanged.
- A new idle contact child satisfies the helper's DFP1 handshake without
  involving the screen or the touchscreen.
- Barbet boot-tail support is verified first, because the chosen scope
  ties the driver module, the TA and `sensor.conf` to the kernel release.
  It is already upstream, so this is a build-and-boot verification, not a
  feature. Provisioning into the root is deliberately not taken.
- Template storage lives under `/var/lib/phonewave-fingerprint/fpc/`,
  beside the other sensors' state.
