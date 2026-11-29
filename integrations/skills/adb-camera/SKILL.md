---
name: adb-camera
description: Take real camera photos from a USB-tethered Android phone using ADB and return the image for visual inspection. Use for phone-camera or ADB photo capture, including workspace photos; not screenshots or robot-mounted cameras.
---

# USB phone camera

Use the `adb_camera` MCP server's `adb_devices` and `adb_camera_photo` tools.
They need Android SDK platform-tools on the host and an unlocked Android phone
connected with a USB data cable, USB debugging enabled and this host authorized.
No companion app or root access is required.

1. Call `adb_devices`. Select an authorized USB transport (`state: device`,
   `usb: true`). With multiple USB phones, pass its `serial` explicitly.
2. Call `adb_camera_photo`. It opens the installed still-camera app, waits
   three seconds, sends one `KEYCODE_CAMERA` shutter event and waits up to
   twenty seconds for a new MediaStore image under DCIM. It uses the camera
   app's existing lens/settings. Increase `warmup_seconds` (maximum 15) or
   `timeout_seconds` (maximum 60) for a slow camera.
3. Inspect the returned image. The inline JPEG preview respects EXIF orientation;
   `path` points to the full-resolution original on the host. Return that path
   to the user. A JSON sidecar records serial, source path, timestamps and size.

Capture leaves the camera app open and the original photo on the phone. First-use
camera prompts, a locked screen, unsupported shutter keys or a camera that saves
outside DCIM can prevent capture. If capture times out, report the error and
have the user finish camera setup/unlock the phone; do not substitute an older
photo, a screenshot or an unverified camera preview.

If no device appears, check the USB data cable, USB debugging and the phone's
RSA authorization dialog. An `unauthorized` or `offline` transport is not ready.
ADB's local daemon and USB access may require the harness's normal host access.

CLI fallback from this checkout (the launcher works from any directory):

```sh
bin/adb-capture devices
bin/adb-capture photo --serial SERIAL
```

The installer prints the absolute launcher path. Defaults save to this checkout's
`runs/adb-camera/`; set `ADB_CAPTURE_DIR` to choose another host output folder and
`ADB_PATH` to choose the platform-tools executable. The server offers camera
capture and device discovery only.
