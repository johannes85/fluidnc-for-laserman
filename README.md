# FluidNC Firmware for the Flying Bear Laserman and Fan Fix

This repository provides a prebuilt FluidNC firmware image, a machine profile, and build instructions for the Flying Bear LaserMan with the MKS LTS V1.1 mainboard and TS35-R V2.0 touchscreen. It adds basic touchscreen controls and lets you control the exhaust fan from the touchscreen or through G-code.


## Touchscreen limitations

The touchscreen implementation covers a subset of the original firmware's features. Starting or running a job from an SD card through the touchscreen is currently unsupported.

## Requirements for building from source

- Git and [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html). The PlatformIO extension for VS Code also provides a PlatformIO terminal.
- Internet access for the first build. PlatformIO downloads the ESP32 toolchain and the dependencies listed in `platformio_override.ini`.
- FluidNC `v4.1.1` at commit `fdc17a2c9c0367b07345c16da3937ff0739d4702`, others may work too.

## Install the prebuilt firmware

1. Download [LaserManFluidNC.bin](build/LaserManFluidNC.bin).
2. Keep the laser module electrically disconnected for the initial setup. Connect the controller to your computer over USB and close any serial monitor using the port.
3. Open [ESP Web Tool](https://esptool.spacehuhn.com/) in desktop Chrome or Edge. Click **Connect** and select the controller's serial port.
4. Select `LaserManFluidNC.bin`, set the flash address to **`0x0`**, and click **Program**. Restart the controller after programming completes.
5. Follow [Activate the machine profile](#activate-the-machine-profile), then [Enable the WebUI](#enable-the-webui) for browser control.

The merged image contains the bootloader, partition table, OTA boot data, and FluidNC application. It ships without the machine profile and WebUI files, which are installed in the controller's local filesystem. If you already use FluidNC on this controller, back up your configuration and local files before flashing. The merged image can also overwrite saved settings such as Wi-Fi credentials.

## Prepare the FluidNC checkout

Run these commands in PowerShell from this package directory. They create `FluidNC-LaserMan-Build` next to the package and copy the files to their matching paths.

```powershell
git clone --branch v4.1.1 https://github.com/bdring/FluidNC.git ../FluidNC-LaserMan-Build
Copy-Item -LiteralPath ./FluidNC/src/TS35.cpp -Destination ../FluidNC-LaserMan-Build/FluidNC/src/TS35.cpp
Copy-Item -LiteralPath ./platformio_override.ini -Destination ../FluidNC-LaserMan-Build/platformio_override.ini
Copy-Item -LiteralPath ./config/LaserMan-TS35.yaml -Destination ../FluidNC-LaserMan-Build/example_configs/LaserMan-TS35.yaml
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

Upload [LaserMan-TS35.yaml](config/LaserMan-TS35.yaml) to the root of the controller's local filesystem. If the FluidNC WebUI is already available, use its file manager. For a fresh installation, connect over USB and use [FluidTerm](https://github.com/bdring/FluidNC/releases/tag/v4.1.1) or the [Web Installer](https://installer.fluidnc.com/). Press **Ctrl+U** in FluidTerm and select the YAML file.

In the FluidNC console, select the profile and restart the controller.

```text
$Config/Filename=LaserMan-TS35.yaml
$Bye
```

After the restart, check that the startup log shows the selected profile. Follow the touchscreen calibration prompts if they appear. With the laser module still disconnected, check X/Y homing, the center move, the fan toggle, and the alarm buzzer. Before reconnecting the laser, verify that a hard stop drives the laser PWM output low.

## Enable the WebUI

### Upload the WebUI over USB

1. Download [WebUI-3 for FluidNC v4.1.1](https://raw.githubusercontent.com/bdring/fluidnc-releases/main/releases/v4.1.1/data/index-webui-3.html.gz). Keep the file compressed.
2. Close the web flasher's serial connection and open FluidTerm on the controller's USB port. On Windows, extract the Windows package from the [FluidNC v4.1.1 release](https://github.com/bdring/FluidNC/releases/tag/v4.1.1) and run `fluidterm.bat`.
3. Press **Ctrl+U**, select the downloaded file, and enter **`index.html.gz`** as the destination filename. If the file picker only shows configuration files, switch its filter to **All files**.
4. Once the upload completes, run `$LocalFS/List` in FluidTerm. Confirm that `index.html.gz` appears in the list.

### Open the WebUI over Wi-Fi

For a fresh installation with default Wi-Fi settings, connect your computer to the controller's **FluidNC** Wi-Fi network using the password **`12345678`**. Stay connected if your computer reports that the network has no internet access. Open **`http://192.168.0.1/`** in your browser.

To use your existing Wi-Fi network instead, you can use the [Web Installer](https://installer.fluidnc.com/) to configure the Wi-Fi credentials or enter the following in FluidTerm, replacing the example SSID and password with your own. Use a 2.4 GHz network. The `STA>AP` mode starts the controller's access point if it cannot join your network.

```text
$Sta/SSID=YourNetworkName
$Sta/Password=YourNetworkPassword
$WiFi/Mode=STA>AP
$Bye
```

After the restart, connect your computer to the same network and open the IP address shown in the FluidNC startup log or on the touchscreen. You can also query it with `$System/IP` in FluidTerm.

If the browser cannot connect, check that it is using `http://` and the current IP address. If the startup log does not show that HTTP started, enter `$HTTP/Enable=On` in FluidTerm and restart with `$Bye`. If the controller responds but the WebUI does not load, check the uploaded filename with `$LocalFS/List`.

## Control the exhaust fan with G-code

The supplied LaserMan profile connects the exhaust fan to FluidNC analog output 0 (GPIO 4). In `M67 E0 Qn`, `E0` selects that output and `Qn` sets the PWM duty cycle from 0 to 100 percent.

| Command | Effect |
| --- | --- |
| `M67 E0 Q87` | Turn on the fan at 87% PWM, the same setting as **Fan on** on the touchscreen. |
| `M67 E0 Q0` | Turn off the fan. |
