# linux-perpetua

Perpetua is mainline Linux for phones and tablets that ship with an Android
bootloader. It follows the latest Linux release and carries what a small set
of devices needs to run it: their device trees, the drivers of their
components and the fixes they need. The goal is to keep these devices working
on every new release with as little work per release as possible. Perpetua is
part of the [Denial](https://github.com/denialwm) project.

Each release has its own branch, `perpetua/v<version>`: the upstream tag
`v<version>` with Perpetua's commits on top. The upstream README is
[README](../README).

## Devices

| Codename        | Device                      | SoC                         |
|-----------------|-----------------------------|-----------------------------|
| `aston`         | OnePlus 12R                 | Qualcomm SM8550             |
| `barbet`        | Google Pixel 5a             | Qualcomm SM7250             |
| `dodge`         | OnePlus 13                  | Qualcomm SM8750             |
| `erhai`         | OnePlus Pad 3               | Qualcomm SM8750             |
| `gts7xllite`    | Samsung Galaxy Tab S7 FE 5G | Qualcomm SM7225             |
| `gts9uwifi`     | Samsung Galaxy Tab S9 Ultra | Qualcomm SM8550             |
| `iceland`       | OnePlus Pad 4               | Qualcomm Kaanapali (SM8850) |
| `instantnoodle` | OnePlus 8                   | Qualcomm SM8250             |
| `ivan`          | OnePlus Nord CE 2 5G        | MediaTek MT6877             |
| `lavender`      | Xiaomi Redmi Note 7         | Qualcomm SDM660             |
| `nx809j`        | Nubia RedMagic 11 Pro       | Qualcomm Kaanapali (SM8850) |
| `oriole`        | Google Pixel 6              | Google Tensor (GS101)       |
| `p3mini`        | DOOGEE T20 Mini             | Unisoc UMS9230              |
| `pong`          | Nothing Phone (2)           | Qualcomm SM8475             |
| `pudding`       | Xiaomi 17                   | Qualcomm Kaanapali (SM8850) |
| `roadstr`       | Motorola Edge 70            | Qualcomm Eliza              |
| `rtwo`          | Motorola Edge 40 Pro        | Qualcomm SM8550             |
| `tb373fu`       | Lenovo Idea Tab Pro         | MediaTek MT6897             |

Every device has its own build: its own kernel image, with its own device tree
built in, and its own configuration. `devices/<codename>/` holds each device,
and [devices/README](../devices/README) describes the layout.

### Hardening

The kernel's own defences, such as bounds checks on copies and a hardened heap,
are optional for each device: `hardening=yes` in `devices/<codename>/device`.
Leave them off during a bring-up. Once a device works and people use it every
day, we recommend turning them on; its maintainer decides.
[devices/README](../devices/README) says what they do and how to try them.

### On a new release

We merge each new Linux release and test it on the devices we have here. For
every other device the merge is made with care, but we neither build nor test
it: the device's maintainer builds it, tests it and sends what needs fixing.
Until a maintainer has confirmed a device on the new branch, use the previous
one. Images are released only for devices tested on that release.

## Building

Perpetua builds like any arm64 kernel, with LLVM or a GCC cross compiler
([requirements](../Documentation/process/changes.rst)). For the OnePlus Pad 4:

```sh
git clone -b perpetua/v7.4 https://github.com/denialwm/linux-perpetua.git
cd linux-perpetua
ARCH=arm64 LLVM=1 devices/config iceland ../build-iceland
make ARCH=arm64 LLVM=1 O=../build-iceland Image modules
make ARCH=arm64 LLVM=1 O=../build-iceland \
     INSTALL_MOD_PATH="$PWD/../modules-iceland" modules_install
```

`devices/config` merges defconfig with the device's configuration fragments,
and fails when Kconfig drops an option that one of them asks for. The kernel is
`../build-iceland/arch/arm64/boot/Image`, with the device tree built in.

## Booting

Perpetua leaves the bootloader alone. It must be unlocked, and it keeps loading
its own boot images and passing its own device tree. The kernel recognises that
tree from the `/chosen/fdt-handoff` node of its built-in one, carries over what
only the bootloader knows (the memory map, the firmware reservations, the
ramdisk and the board addresses) and boots the built-in tree instead
(`ARM64_FDT_HANDOFF`,
[fdt-handoff.yaml](../Documentation/devicetree/bindings/arm/fdt-handoff.yaml)).
On a running system, `/sys/firmware/devicetree/base/chosen/linux,fdt-handoff`
shows that it did.

The devices use the GKI boot chain of Android 13 and later: the boot partition
holds the kernel and init_boot holds the ramdisk. `devices/boot/android-gki`
writes either image from the device's stock one, keeping its header and AVB
properties. It needs `avbtool` and `unpack_bootimg`:

```sh
devices/boot/android-gki boot stock/boot.img \
    ../build-iceland/arch/arm64/boot/Image boot.img
```

Perpetua provides neither the ramdisk nor the root filesystem. Each device's
configuration builds in what the ramdisk needs before the root filesystem is
mounted; the modules go on the root filesystem.

## Flashing

From fastboot, writing the boot image replaces the kernel of the active slot:

```sh
fastboot flash boot boot.img
```

Keep the stock `boot.img` and `init_boot.img`: the bootloader is untouched, so
writing them back with fastboot brings the stock kernel back. Write one
partition at a time. When the ramdisk changes too, write init_boot first and
boot it with the stock kernel, then write boot. Never change the active slot,
and never write vbmeta, dtbo, vendor_boot or any bootloader or firmware
partition.

## Adding a device

A device is added in three steps: import only what this tree is missing for
it, boot it as is, then fix only what that boot shows broken. Fixes from the
device's own kernel are not imported because they exist there.
[devices/README](../devices/README) summarises the procedure, and
[the add-device skill](../.claude/skills/add-device/SKILL.md) describes it in
full, with its checks. [CONTRIBUTING.md](CONTRIBUTING.md) says how to send a
device as a pull request.
