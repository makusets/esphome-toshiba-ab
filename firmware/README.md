# Toshiba AB firmware

Use these ESPHome builds to connect a Toshiba AB board to Home Assistant without
editing YAML or compiling firmware. Each includes the native Home Assistant API,
a Wi-Fi captive portal, a local web server and over-the-air (OTA) updates.

**Already pre-flashed?** [Set up Wi-Fi](#set-up-wi-fi) first. If the installed
firmware matches your system, you can skip flashing altogether.

## Choose your firmware

Choose by the **Toshiba system and protocol**. Check the
[air conditioner examples](../README.md#choosing-a-protocol) or
[ESTIA model table](../README.md#tested-generations-and-protocols) if unsure.
For boards with different UART wiring, such as v3 or D1 mini, use the
[custom YAML instructions](../README.md#1-flash-esphome-over-usb) to select the correct pins.

| Protocol | Typical equipment | Download |
| --- | --- | --- |
| TCC-Link | Standard TCC-Link air conditioners, including many RAV-SM systems | [TCC-Link .bin](./toshiba-tcc-link-firmware.bin?raw=true) |
| HM | RAV-HM and RAV-RM systems using the HM variation | [HM .bin](./toshiba-hm-firmware.bin?raw=true) |
| TU2C | U-series air conditioners using TU2C | [TU2C .bin](./toshiba-tu2c-firmware.bin?raw=true) |
| ESTIA R32 | R32 heat pumps using the A0 protocol | [ESTIA R32 .bin](./toshiba-estia-r32-firmware.bin?raw=true) |
| ESTIA R410A | First-generation R410A heat pumps | [ESTIA R410A .bin](./toshiba-estia-r410a-firmware.bin?raw=true) |

Save the matching `.bin` file. If GitHub shows a file preview, click **Download raw file**.
For a board already on your network, go to [Update over Wi-Fi](#update-over-wi-fi).

## Install over USB

1. Leave A/B disconnected. With power removed, select **USB** power if fitted.
2. Connect a USB data cable. The v3.3_SMD board enters flashing mode automatically.
   On v3.3 DIY or v3.2, hold **BOOT** while connecting USB.
3. Open [ESPHome Web](https://web.esphome.io/) in desktop Chrome or Edge.
   Choose **Connect**, select the serial port, then choose **Install** and
   select your downloaded file. Keep power connected until installation finishes.
4. Set up Wi-Fi below. Before wiring A/B, disconnect USB and isolate the HVAC
   system at the distribution board. Follow the [wiring and power selection
   instructions](../README.md#2-connect-the-board-to-the-ac-system).

## Set up Wi-Fi

1. Power the board and allow **up to 90 seconds** for the setup network to appear
   if the board cannot join a saved network.
2. Look for a Wi-Fi name beginning with **toshiba-ab** followed by a suffix
   derived from the board's MAC address. Join it **without a password**.
   Stay connected even if your phone reports no internet access.
3. In the captive portal, select your 2.4 GHz Wi-Fi network and enter **your
   home Wi-Fi password**. If the portal does not open, browse to
   [http://192.168.4.1](http://192.168.4.1) while connected to the setup network.
4. Save and reconnect your phone or computer to your home network. Find the
   board's IP address in your router's connected devices. Open that address
   over HTTP to view the board's local web interface.

## Update over Wi-Fi

1. [Download the matching binary](#choose-your-firmware) and open the board's
   local web interface from the same network.
2. In the OTA update section, choose the downloaded `.bin` file and start the upload.
   Keep the board powered until it restarts. If the installed firmware has no
   web upload option, use [USB installation](#install-over-usb).
3. Reopen the web interface. If the board returns to setup mode, repeat
   [Wi-Fi setup](#set-up-wi-fi).

## Connect to Home Assistant

Open **Settings → Devices & services** and configure the discovered ESPHome device.
For manual setup, choose **Add integration → ESPHome** and enter the board's IP
address. These builds require **no API encryption key**. Once A/B is connected,
verify that the reported state follows changes on the wired controller before
sending commands.

> **Network security**
> The setup access point is open and the native API is unencrypted. Complete
> setup promptly, use a trusted local network and keep the board's services
> off the public internet. For API encryption or a password-protected access
> point, [build a custom configuration](../README.md#1-flash-esphome-over-usb).
