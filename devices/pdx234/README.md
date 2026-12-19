# Sony Xperia 1 V (pdx234) support

Results as of 2026-12-19 on one XQ-DQ72 with Sony 67.2.A.3.178 firmware.
The integrated kernel at `65e715e71` booted with a local ramdisk, additional
boot configuration, firmware and Denial services. Results include earlier
development builds and user reports. Each row covers only the listed tests.
Pending entries include retests after component updates.

## Device results

| Status | Feature | Evidence or remaining checks |
| --- | --- | --- |
| Tested | Boot, UFS and USB | Persistent Denial install, slot B marked successful, USB networking and reboot to bootloader. |
| Tested | Panel and touch | Bonded DSI with DSC at 1644 × 3840, 60 and 120 Hz. Scrolling, brightness and wake worked. Occasional colored blocks beside the Sony logo cleared at desktop startup. |
| Tested | Battery and wired charging | Battery level and plug indicator worked. USB PD PPS input peaked at 25.03 W during a 29% to 40% run. The tester separately confirmed an automatic stop at 80%. |
| Tested | Suspend | Timed s2idle, power key wake on battery and touch after resume. |
| Tested | Main and ultrawide | IMX888 and IMX563 preview, switching, near and far tap focus, 16-frame processing and JPEG capture. |
| Tested | Telephoto, front and shutter | IMX650 optical zoom in both directions between 3.54× and 5.21× and tap focus. Upright IMX663 previews and stills. Both shutter stages reported events. Full press launched Camera. |
| Tested | USB camera input | Sony α6700 live preview at 720p30, 1080p30, 1080p60, 4K15 and 4K30. All five confirmed visually. Only selected runs had frame counters. |
| Tested | DisplayPort and USB hub | 4K60 picture in both Type-C orientations. Camera streamed through a UGREEN hub. Its r8152 Ethernet adapter enumerated. |
| Tested | Audio | Separate and simultaneous speaker playback, Dolby processing, three mic paths with test tones, 48 kHz stereo capture and jack detection. The A1 routing update had silent playback and routing checks only. |
| Tested | Wi-Fi and Bluetooth | Wi-Fi scan, association and HTTPS after resume. Bluetooth discovery, Android phone pairing and bond retention after reboot. |
| Tested | Fingerprint | ET617 enrollment, rejection of an unregistered finger, unlock with screen on and persistence across reboot. A typed first unlock was required. |
| Tested | NFC-F, sensors and haptics | Suica detection, removal control and detection after resume. Accelerometer, gyro, orientation, light and proximity events plus a measured vibration pulse. |
| Tested | Iris codec | Synthetic 1080p and 4K frames for H.264, HEVC, VP9 and AV1 decode and H.264 encode. |
| Unavailable | Cellular | MPSS stops responding around 312 seconds after boot despite initial registration. Treat all SIM services, LTE/5G data, IMS, VoLTE, calls and SMS as unavailable on either slot. |
| Unavailable | GNSS | The LOC service depends on MPSS. Early satellite reports do not establish reliable positioning. |
| Unavailable | System auto-rotation | Rotation froze the UI even with the camera disconnected on earlier builds. Kept off pending a fix. Manual rotation inside the USB viewer worked. |
| Unavailable | Missing integrations | Fingerprint-only wake, reverse wireless charging, automatic recording input selection in Camera and the original Sony Pro camera apps. |
| Pending | Removable storage and Ethernet | microSDXC and USB disk read, write and safe removal. DHCP and actual RJ45 traffic. |
| Pending | Camera and video | Four-camera retest, low light, OIS, half-press focus lock, real recording and A/V sync in the separate recorder, long playback and HDR. |
| Pending | Audio and wireless | Post-update audible playback and mic recording, wired headset audio and buttons, Bluetooth audio profiles, LE Audio and individual Wi-Fi bands. |
| Pending | Power and display | Qi reception, overnight drain, sustained thermal behavior, extended 120 Hz use, auto-brightness, DP audio and repeated hotplug. |
| Pending | Other peripherals and apps | Fingerprint retest after the system update, Android app launch via Droidloom, steps and pickup, notification vibration, desktop torch and NFC tag applications. |

## What the device tree cannot provide on its own

See the [board DTS](../../arch/arm64/boot/dts/qcom/sm8550-sony-xperia-yodo-pdx234.dts),
[configuration](kernel.config) and [camera extractor](extract-camera.py).
The table distinguishes code in the kernel series from components supplied by
the test image.

| Component | Where it belongs |
| --- | --- |
| Kernel drivers and configuration | The DTS describes resources and connections. Panel timing, touch, sensor controls, audio, Wi-Fi, charging, DP and Iris behavior need driver code and kernel configuration. These changes are separate commits in this series. |
| Firmware and calibration | Supply matching GPU, DSP, camera, radio, haptics, speaker protection and secure components separately. The tree includes the camera extractor. Firmware blobs, per-unit calibration, keys and biometric data are excluded. |
| Camera and USB viewer | Braun, autofocus policy, orientation, tone mapping, frame merging, zoom UI, shutter launch, UVC mode negotiation and decoding, and the recorder belong in userspace. |
| Audio policy | The system image supplies ALSA UCM, PipeWire, microphone selection, DSP topology and Sony Dolby components. |
| Biometrics | Secure storage listeners, UFF, libfprint, the fprintd progress fix, PIN authorization and lock-screen integration require companion services. |
| NFC, sensors and policy | The test image uses a separate NCI module. Sensor and haptic services, saved charge-limit restoration, suspend policy and route priorities are system integration work. |
| Boot and desktop | Image assembly, initramfs, slot marking, Droidloom, keyboard gestures, Bluetooth lists and screen rotation belong to the distribution or desktop. |
| Modem and location | MPSS and IPA are enabled in the DTS. Modem firmware, telephony and location clients are separate. The cause of the five-minute outage is unresolved. |
