# FluidNC Firmware for the Flying Bear Laserman and Fan Fix

This repository contains the configuration file to flash the Flying Bear LaserMan with the FluidNC firmware. It also adds basic support for the LCD display and fixes the problem that the fan isn't allways working.

## Touchscreen limitations

The touchscreen implementation covers a subset of the original firmware's features. Starting or running a job from an SD card through the touchscreen is currently unsupported.

Use the mainboard microSD slot for SD access in the FluidNC WebUI. After activating the supplied profile and restarting, select SD in the WebUI file manager or run `$SD/List` in the FluidNC console to check whether the card mounts.

## Requirements

- Git and [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html). The PlatformIO extension for VS Code also provides a PlatformIO terminal.
- Internet access for the first build. PlatformIO downloads the ESP32 toolchain and the dependencies listed in `platformio_override.ini`.
- FluidNC `v4.1.1` at commit `fdc17a2c9c0367b07345c16da3937ff0739d4702`, others may work too.

## Prepare the FluidNC checkout

Run these commands in PowerShell from this package directory. They create `FluidNC-LaserMan-Build` next to the package and copy the files to their matching paths.

```powershell
git clone --branch v4.1.1 https://github.com/bdring/FluidNC.git ../FluidNC-LaserMan-Build
Copy-Item -LiteralPath ./FluidNC/src/TS35.cpp -Destination ../FluidNC-LaserMan-Build/FluidNC/src/TS35.cpp
Copy-Item -LiteralPath ./platformio_override.ini -Destination ../FluidNC-LaserMan-Build/platformio_override.ini
Copy-Item -LiteralPath ./example_configs/LaserMan-TS35.yaml -Destination ../FluidNC-LaserMan-Build/example_configs/LaserMan-TS35.yaml
Set-Location ../FluidNC-LaserMan-Build
```

The PlatformIO override includes the upstream Wi-Fi build scripts and adds the `laserman_ts35` environment. With another FluidNC release, carry over the `[env:laserman_ts35]` section into that release's override and verify compatibility before flashing.

## Build and flash

From the FluidNC checkout in the PlatformIO terminal, build the custom target:

```powershell
pio run -e laserman_ts35
```

PlatformIO writes the application image to `.pio/build/laserman_ts35/firmware.bin`. For USB flashing, use the PlatformIO upload target, which supplies the required images and addresses. Keep the laser module electrically disconnected for the initial test.

```powershell
pio run -e laserman_ts35 -t upload
```

In VS Code, the corresponding tasks are **PlatformIO → Project Tasks → laserman_ts35 → General → Build** and **Upload**.

## Activate the machine profile

Upload `example_configs/LaserMan-TS35.yaml` through the FluidNC WebUI file manager to the controller's local filesystem. Then enter these commands in the FluidNC console:

```text
$Config/Filename=LaserMan-TS35.yaml
$Bye
```

After the restart, check that the startup log shows the selected profile. Follow the touchscreen calibration prompts if they appear. With the laser module still disconnected, check X/Y homing, the center move, the fan toggle, and the alarm buzzer. Before reconnecting the laser, verify that a hard stop drives the laser PWM output low.

## Control the exhaust fan with G-code

The supplied LaserMan profile connects the exhaust fan to FluidNC analog output 0 (GPIO 4). In `M67 E0 Qn`, `E0` selects that output and `Qn` sets the PWM duty cycle from 0 to 100 percent.

| Command | Effect |
| --- | --- |
| `M67 E0 Q87` | Turn on the fan at 87% PWM, the same setting as **Fan on** on the touchscreen. |
| `M67 E0 Q0` | Turn off the fan. |
