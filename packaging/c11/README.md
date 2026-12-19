# SkyDroid C11 release build

Build one **update.zip** for the stock microSD installer and the authenticated AP web UI. The target uses the installed 0.3.6 or 0.3.8 kernel, runtime libraries and gimbal MCU firmware. The release launcher starts the native camera service and web server. The media service provides H.264 video and an independent full-resolution JPEG encoder. The camera service reads gimbal attitude on ttyS2 and exposes a MAVLink gimbal device while feedback is fresh.

    make c11 C11_VERSION=my-build
    make release RELEASE_TARGETS=C11

The first command writes `build/c11/my-build/update.zip`. The release publisher writes `release/<version>/SkyDroid_C11/update.zip` with its guide and checksum. C11 is an opt-in release target because the flash image in the package is rebuilt from SkyDroid's stock appfs, which the build downloads. The build requires Python, Jefferson (`pip install jefferson`) and mkfs.jffs2. Install the toolchain with `python3 tools/install_build_environment.py --targets c11`: it is a glibc 2.35 ARMv7 hard-float toolchain matching the camera's glibc, and it is separate from the A8 one.

The camera app links against stand-in `libhdal.so` and `libvendor_isp.so` generated from `tools/c11_vendor_symbols.txt` (the camera supplies the real libraries), so no vendor libraries are needed to build. `make c11` runs `tools/fetch_c11_vendor.py`, which downloads SkyDroid's published 0.3.8 `update.zip` (`http://file.skydroid.xin/camera/c11/0_3_8/update.zip`, the address the SkyDroid Device Helper uses), checks it against a pinned SHA-256 and extracts `appfs.jffs2.nor.bin.raw` into `build/c11/vendor/`. The stock 0.3.6 appfs also works; pass `C11_APPFS` to use another copy. A new vendor function the app starts to use must be added to `tools/c11_vendor_symbols.txt`, or linking fails.

A microSD install of a default package moves a 0.3.6 camera to 0.3.8's `sky_ipc`, daemon and `options.cfg`, and to the non-HDR IMX415 tuning, because the appfs image comes from 0.3.8. Web updates do not change those files.

## Zoom and mounting

Live video and MP4 recording support 1×–8× digital zoom through MAVLink or the zoom slider on the web Live page. Firmware reports the actual horizontal enlargement after rounding to a stock crop step. Full-resolution JPEGs keep the wide view.

Select Upright or Inverted under Parameters, or set MAVLink `MOUNT_ORIENT` to 1 or 2 and restart. Inverted rotates the sensor image by 180° for all outputs. The port has no verified automatic mounting-direction signal. It reads older C11 configurations containing `orientation = auto` as upright.

## Package and activation

The stock microSD installer reads the flash image and its MD5 by filename. For web updates, the ZIP comment holds the MD5 of all preceding bytes, including the flash image and directory. The first ZIP member contains the tagged application payload and its own MD5. The launcher checks that checksum as it copies the payload for extraction. The same record is embedded in flash for recovery. Both update paths use the same unsigned ZIP.

If a camera already runs the earlier signature-checking draft, install this version from microSD once to replace the verifier in flash. Subsequent releases can use the web UI.

Web activation uses application slots on the SD card. The launcher extracts the checked application into private executable tmpfs, restarts the release entry point, checks HTTP availability and the active camera PID after media initialization, and confirms the slot by atomic rename in flash. An unsuccessful trial restarts the confirmed release. The flash recovery application can serve the UI if the selected SD release is unavailable. The displayed release name on Status identifies which application actually started.

The board, container version and bootstrap ABI are fixed for this release series. Web updates activate application code and assets. Changes to the underlying kernel, bootstrap verification policy, or partition layout require a new supported installation path. The release entry point `packaging/c11/launch.sh` starts both services and terminates them together on slot changes. Older releases using the same MD5 format can also be installed through the web UI.

The service log is `/tmp/c11-service.log`, the web log is `/tmp/c11-web.log`, and the confirmed slot is in `/mnt/app/ap/active`. The original vendor startup script is backed up as `/mnt/app/ap/start.sh.before-c11`.
