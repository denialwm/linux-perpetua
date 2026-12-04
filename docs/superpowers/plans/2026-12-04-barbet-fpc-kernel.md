# Barbet FPC1020 QSEECOM Driver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Load and drive the Pixel 5a's FPC1020 trusted application from a DT-bound kernel driver, with the QSEECOM support the driver needs, and no debugfs or module-parameter channel.

**Architecture:** `qcom_scm` gains app start/shutdown, a conditional image pool and QSEECOM listeners. A new `fpc-qsee` platform driver binds to `fpc,fpc1020`, loads its one TA from the tail, owns reset and interrupt, and exposes a root-only command node and a file-service listener node to one userspace worker.

**Tech Stack:** Linux 7.3, arm64, clang/LLD cross build, device tree, misc devices, QSEECOM/QCOM_TZMEM.

**Spec:** `/home/bronson/Projects/linux-perpetua/docs/superpowers/specs/2026-12-04-barbet-fingerprint-design.md`

## Global Constraints

- Branch `barbet/fingerprint-qsee` in its own worktree, based on `upstream/perpetua/v7.3` (`fb7f27a1a4dd`). Do not touch other worktrees or branches.
- Build with the same clang/LLD setup as `camcc-test-build`: `LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-`.
- Never write a partition other than `boot_b`; slot A and Android stay untouched.
- Test on the phone before opening the PR and record the tested Image SHA-256.
- No em dashes in commits, comments or the PR description.
- The driver has no module parameters, no debugfs, and no way to address any TA except the one it started.
- `services_load()` is out of scope: barbet's common services are flashed in TZ.

## Review Focus

- A small allocation after the 4 MiB image allocation must not be able to break the alignment; the load must fail loudly if it does.
- A missing or slow listener handler must return an error, never hang a TA call.
- The pool limit must rise only for an SCM node with a `memory-region`; other devices keep 256 KiB.
- The driver must refuse to probe without `firmware-name`, and must not bind on another machine.
- Closing the command node must reset and power down the sensor; removing the driver must shut the TA down and free the image and listener buffers.

---

### Task 1: QSEECOM app start and shutdown

**Files:**
- Modify: `drivers/firmware/qcom/qcom_scm.c`
- Modify: `include/linux/firmware/qcom/qcom_scm.h`

**Interfaces:**
- Consumes: the existing `qcom_tzmem_alloc/free/to_phys`, `qcom_scm_qseecom_call`, `QSEECOM_TZ_OWNER_QSEE_OS`, `QSEECOM_TZ_SVC_APP_MGR`.
- Produces:
  - `int qcom_scm_qseecom_app_start(const void *img, size_t mdt_len, size_t img_len, u32 *app_id)`
  - `int qcom_scm_qseecom_app_shutdown(u32 app_id)`
  - `enum qcom_scm_qseecom_tz_cmd_app_mgr { QSEECOM_TZ_CMD_APP_START = 1, QSEECOM_TZ_CMD_APP_SHUTDOWN = 2 }`, separate from the existing send/lookup enum.

- [ ] **Step 1: Port the two functions from `origin/barbet/fingerprint`**

Use `git show fdd3f6a37be2 -- drivers/firmware/qcom/qcom_scm.c include/linux/firmware/qcom/qcom_scm.h` and `git show 04efb8531946` as the source. Keep the doc comments and error messages, drop the `Assisted-by` and generated-by text.

- [ ] **Step 2: Split the app-manager enum**

The port must not reuse `QSEECOM_TZ_CMD_APP_SEND`/`_LOOKUP` values. Add the separate enum above; use it for start/shutdown.

- [ ] **Step 3: Make the 4 MiB alignment explicit**

Allocate `ALIGN(img_len, SZ_4M)` from the SCM pool, copy the image, convert to phys, and `if (phys & (SZ_4M - 1)) { dev_err(...); qcom_tzmem_free(buf); return -ENOMEM; }`. Do not rely on pool growth alone.

- [ ] **Step 4: Raise the pool only with a `memory-region`**

In `qcom_scm_probe()`, leave `pool_config.max_size = SZ_256K` unless `of_property_present(scm->dev->of_node, "memory-region")`; then set `SZ_8M`. Add a one-line comment why.

- [ ] **Step 5: Build the firmware object**

```sh
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  drivers/firmware/qcom/qcom_scm.o
```

Expected: compiles with no warnings. Build the whole kernel in Task 5.

- [ ] **Step 6: Commit**

```bash
git add drivers/firmware/qcom/qcom_scm.c include/linux/firmware/qcom/qcom_scm.h
git commit -m "firmware: qcom: scm: add QSEECOM app start"
```

---

### Task 2: Barbet allowlist and QSEECOM heap

**Files:**
- Modify: `drivers/firmware/qcom/qcom_scm.c` (allowlist)
- Modify: `arch/arm64/boot/dts/qcom/sm7250-google-barbet.dts`

**Interfaces:**
- Consumes: Task 1's app start.
- Produces: QSEECOM enabled on the barbet root compatible; a 20 MiB `qseecom_mem` reserved region handed to `&scm`.

- [ ] **Step 1: Add the allowlist entry alphabetically**

Insert `{ .compatible = "google,barbet" },` between the `ecs,...` and `honor,...` entries.

- [ ] **Step 2: Add the reserved region and `memory-region`**

Use `git show 30e117c77d81 -- arch/arm64/boot/dts/qcom/sm7250-google-barbet.dts` as the source. The node is `qseecom@9e000000`, size `0x1400000`, `no-map`, `shared-dma-pool`; `&scm { memory-region = <&qseecom_mem>; }`.

- [ ] **Step 3: Verify the DT compiles**

```sh
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  qcom/sm7250-google-barbet.dtb
```

Expected: `sm7250-google-barbet.dtb` built.

- [ ] **Step 4: Commit**

```bash
git add drivers/firmware/qcom/qcom_scm.c arch/arm64/boot/dts/qcom/sm7250-google-barbet.dts
git commit -m "arm64: dts: qcom: barbet: reserve the QSEECOM heap for the SCM"
```

---

### Task 3: QSEECOM listener support

**Files:**
- Modify: `drivers/firmware/qcom/qcom_scm.c`
- Modify: `include/linux/firmware/qcom/qcom_scm.h`

**Interfaces:**
- Consumes: the existing `qcom_scm_qseecom_call` loop.
- Produces:
  - `int qcom_scm_qseecom_listener_register(u32 id, phys_addr_t buf, size_t size, void (*serve)(void *), void *data)`
  - `int qcom_scm_qseecom_listener_unregister(u32 id)`
  - The call loop handles `QSEECOM_RESULT_INCOMPLETE`, invokes the listener's `serve`, and sends `QSEECOM_TZ_CMD_LISTENER_RESPONSE`; a missing handler or a 10 s timeout answers failure.

- [ ] **Step 1: Port the listener code from `f839a45bbf23`**

`git show f839a45bbf23 -- drivers/firmware/qcom/qcom_scm.c include/linux/firmware/qcom/qcom_scm.h`. Rewrite the WIP parts: per-listener state in a small table, no module globals, no debugfs. Keep the app-manager response-type handling (`resp_type 0` with the listener ID in `data`) that the barbet app manager needs.

- [ ] **Step 2: Make a missing handler non-blocking**

If `serve` is NULL or the response times out, answer the listener request with a failure status and let the TA call return its error. No infinite wait.

- [ ] **Step 3: Build**

```sh
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  drivers/firmware/qcom/qcom_scm.o
```

Expected: compiles with no warnings.

- [ ] **Step 4: Commit**

```bash
git add drivers/firmware/qcom/qcom_scm.c include/linux/firmware/qcom/qcom_scm.h
git commit -m "firmware: qcom: scm: add QSEECOM listener support"
```

---

### Task 4: UAPI and binding

**Files:**
- Create: `include/uapi/linux/fpc_qsee.h`
- Create: `Documentation/devicetree/bindings/misc/fpc,fpc1020.yaml`

**Interfaces:**
- Produces the UAPI the userspace plan consumes and the binding the DT uses.

- [ ] **Step 1: Write the UAPI header**

```c
struct fpc_qsee_cmd {
	__u32 size;
	__s32 status;
	__u8 data[4096];
};
struct fpc_qsee_irq {
	__u32 timeout_ms;
	__s32 pending;
};
struct fpc_qsee_reset {
	__u32 assert;
};
#define FPC_QSEE_IOC_CMD	_IOWR('f', 0x01, struct fpc_qsee_cmd)
#define FPC_QSEE_IOC_WAIT_IRQ	_IOWR('f', 0x02, struct fpc_qsee_irq)
#define FPC_QSEE_IOC_RESET	_IOW('f', 0x03, struct fpc_qsee_reset)
```

The listener node carries `{u32 id, u32 size, u8 data[]}` on read and `{u32 id, s32 status, u8 data[]}` on write. Document that it is root-only.

- [ ] **Step 2: Write the binding**

Model it on `goodix,gum5228.yaml`: `compatible: const: fpc,fpc1020`; `reset-gpios`, `interrupt-gpios`, optional `vdd-supply`, required `firmware-name`, `pinctrl-0`, `pinctrl-names`. The description says the secure world owns SPI, the driver loads the named TA, and userspace is libfprint.

- [ ] **Step 3: Validate the binding**

```sh
make -C /home/bronson/Projects/linux-perpetua dt_binding_check DT_SCHEMA_FILES=Documentation/devicetree/bindings/misc/fpc,fpc1020.yaml
```

Expected: the schema check passes.

- [ ] **Step 4: Commit**

```bash
git add include/uapi/linux/fpc_qsee.h Documentation/devicetree/bindings/misc/fpc,fpc1020.yaml
git commit -m "dt-bindings: misc: describe the FPC1020 QSEECOM sensor"
```

---

### Task 5: The `fpc-qsee` driver

**Files:**
- Create: `drivers/misc/fpc-qsee.c`
- Modify: `drivers/misc/Kconfig`
- Modify: `drivers/misc/Makefile`
- Modify: `devices/barbet/kernel.config`

**Interfaces:**
- Consumes: Tasks 1, 3 and 4.
- Produces: platform driver `fpc-qsee`, compatible `fpc,fpc1020`, `/dev/fpc_qsee`, `/dev/fpc_qsee_listener`.

- [ ] **Step 1: Start from the listeners branch**

`git show 58c87bbde3c1:drivers/misc/fpc_qsee.c` is the closest shape. Keep the TA load, reset, IRQ, command and listener logic; remove the module parameters, the debugfs `raw` file, and the file-scope state.

- [ ] **Step 2: Make it a clean platform driver**

State in `struct fpc_qsee` from `platform_set_drvdata()`. Probe requires `firmware-name` and the two GPIOs, takes the optional regulator, requests the IRQ, loads the TA with `request_firmware()` (whole `.mbn`), calls `qcom_scm_qseecom_app_start()`, registers listener `0xa`, and registers two misc devices. The OF match table has `MODULE_DEVICE_TABLE(of, ...)` so udev loads the module.

- [ ] **Step 3: Implement the ioctls**

`IOC_CMD` copies one page in, sends it to this device's TA with a page-sized shared buffer, copies the page and the TA status back. `IOC_RESET` drives the reset line. `IOC_WAIT_IRQ` waits for the rising edge with a timeout; zero clears the latched flag. Reject every other ioctl.

- [ ] **Step 4: Implement the listener node**

One request at a time: `read()` returns `{id, size, data}` for the pending request; `poll()` waits; `write()` accepts `{id, status, data}` and completes the TA call. Closing the node fails any pending request.

- [ ] **Step 5: Teardown order**

On remove and on module unload: unregister the listener, shut the TA down, free the image and listener buffers, then deregister the misc devices. No use-after-free when the worker still has the node open.

- [ ] **Step 6: Add Kconfig and Makefile entries, and the barbet config**

`CONFIG_FPC_QSEE` depends on `QCOM_SCM` and `QCOM_TZMEM`; default `m`. Add `CONFIG_FPC_QSEE=m` to `devices/barbet/kernel.config`.

- [ ] **Step 7: Build the driver and the whole kernel**

```sh
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  drivers/misc/fpc-qsee.o
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules
```

Expected: no warnings, `fpc-qsee.ko` built.

- [ ] **Step 8: Commit**

```bash
git add drivers/misc/fpc-qsee.c drivers/misc/Kconfig drivers/misc/Makefile devices/barbet/kernel.config
git commit -m "misc: fpc-qsee: load and talk to the FPC1020 trusted application"
```

---

### Task 6: The barbet DT node

**Files:**
- Modify: `arch/arm64/boot/dts/qcom/sm7250-google-barbet.dts`

**Interfaces:**
- Consumes: the binding from Task 4 and the driver from Task 5.
- Produces: `fingerprint { compatible = "fpc,fpc1020"; ... }` under `/soc`.

- [ ] **Step 1: Add the node and pinctrl states**

```dts
fingerprint {
	compatible = "fpc,fpc1020";
	reset-gpios = <&tlmm 16 GPIO_ACTIVE_LOW>;
	interrupt-gpios = <&tlmm 112 GPIO_ACTIVE_HIGH>;
	firmware-name = "qcom/sm7250/google/barbet/fpctzappfingerprint.mbn";
	pinctrl-0 = <&fpc_reset_default>, <&fpc_irq_default>;
	pinctrl-names = "default";
};
```

Add `fpc_reset_default` (output low, bias disable, drive 2) and `fpc_irq_default` (input, pull down, drive 2) to `&tlmm`.

- [ ] **Step 2: Build the DTB**

```sh
make -C /home/bronson/luma-barbet-work/lp-fingerprint O=/home/bronson/luma-barbet-work/fpc-kernel-build \
  LLVM=1 ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
  qcom/sm7250-google-barbet.dtb
```

Expected: the DTB builds.

- [ ] **Step 3: Commit**

```bash
git add arch/arm64/boot/dts/qcom/sm7250-google-barbet.dts
git commit -m "arm64: dts: qcom: barbet: describe the fingerprint sensor"
```

---

### Task 7: Boot and verify on the phone

**Files:**
- Build outputs only.

- [ ] **Step 1: Build the boot image with the kernel, DTB and tail**

Use the tail from the verification runbook (`barbet-tail.erofs`), and `devices/boot/android-v2` with the current flashed image as the template and the phonewave early-userspace ramdisk. Record the output SHA-256.

- [ ] **Step 2: Flash `boot_b` once, or RAM boot if the image is already the tail one**

The first image with the driver can be RAM-booted because the on-disk init is now v2-aware. Use `fastboot boot` with the new image when possible; fall back to `flash-boot`.

- [ ] **Step 3: Verify the driver**

```sh
dmesg | grep -E "fpc-qsee|qseecom"
ls -l /dev/fpc_qsee /dev/fpc_qsee_listener
```

Expected: the TA starts and reports its build info; both nodes exist; no deferral, no TZ fault, no listener warning.

- [ ] **Step 4: Verify the listener**

Run the userspace worker's probe (from the userspace plan). Expected: the TA's DB load reaches listener `0xa` and is answered.

- [ ] **Step 5: Record the Image SHA-256 and open the PR**

Add the record entry, push `barbet/fingerprint-qsee`, and open the PR with the tested hash and the note that it lands with the phonewave worker PR.

---

## Self-Review

- Spec coverage: app start, allowlist, heap, listeners, UAPI, binding, driver, DT and on-phone verification are all tasks.
- Step scan: each step is one edit or one build command; the kernel's hardware behavior is verified by the phone steps because it has no unit-test seam.
- Type consistency: `qcom_scm_qseecom_app_start/shutdown` and the UAPI structs are used with the same signatures in the userspace plan.
- Review Focus: alignment, listener timeout, conditional pool, probe refusal and teardown each have a step.
- Proportion: the plan points at existing commits for the ported code instead of reproducing it.
