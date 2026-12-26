# ESP32-LPS

#### Summary

This guide describes the setup and usage of:

- [Makerfab ESP32 UWB (ESP32)](https://www.makerfabs.com/esp32-uwb-ultra-wideband.html) and [Bitcraze Loco Positioning system (LPS)](https://www.bitcraze.io/documentation/system/positioning/loco-positioning-system/)

<div style="display: flex; align-items: center; gap: 12px; flex-wrap: wrap;">
  <div style="flex: 1; min-width: 260px;">
    <h4>Features</h4>
    <ul>
      <li>Two-way ranging with one ESP32 tag and up to 8 <a href="https://www.bitcraze.io/products/loco-positioning-node/">Loco Positioning nodes</a> as anchors</li>
      <li>UDP telemetry transmission</li>
      <li>Real-time 3D positioning and visualization</li>
    </ul>
  </div>
  <div style="flex: 1; min-width: 300px; text-align: center;">
    <img src="./docs/screencast-2026-12-21.gif" alt="ESP32-LPS live 3D positioning visualization" style="zoom: 45%;">
  </div>
</div>

#### ToC

- [Software Bill of Materials (SBOM)](#software-bill-of-materials-sbom)
- [Setup](#setup)
- [Usage](#usage)
- [References](#references)
- [License](#license)



## Software Bill of Materials (SBOM)

### BOM

| Component | Specification / Requirement | Quantity |
|---|---|---:|
| Makerfabs ESP32-UWB board | ESP32 microcontroller with DW1000 UWB transceiver; configured as the tag | 1 |
| Bitcraze LPS anchors | UWB anchors configured with IDs 0–7 and known 3D coordinates | 8 |
| USB cable | For firmware upload and serial monitoring of Makerfabs ESP32-UWB board | 1 |
| Host PC | Linux/Windows; runs Python positioning and 3D visualization | 1 |
| Wi-Fi router | Provides network connectivity between the ESP32 tag and host PC | 1 |
| Power supplies | Appropriate power sources for all components | As required |
### SBOM

| Component | Version |
|---|---|
| Arduino IDE | >= 2.3.11 |
| Espressif ESP32 board package | >= 4.0.0 |
| Makerfabs-modified DW1000 library | [e42bbee](https://github.com/Makerfabs/Makerfabs-ESP32-UWB/blob/e42bbeeae51de5a70574319a95406451c0fe0aa7/mf_DW1000.zip) (source revision) |
| Python | >= 3.12.3 |
| Python dependencies | [Installed package versions](./src/requirements.txt) |
| Linux / Windows | Ubuntu >= 24.04.1 / Windows 11, version 26H2 or later |


## Setup

###  Download the project 

First, clone this repository on the host PC using Git:

```bash
$ git clone https://github.com/placexr-de/esp32-lps
$ cd esp32-lps/src
```

### Arduino IDE

#### Install the Arduino IDE

Install the Arduino IDE if it is not already installed: https://www.arduino.cc/

In Arduino IDE, open **File → Preferences → Additional boards manager URLs** and add the URL if it is not already present:

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```


Then, open **Tools → Board → Boards Manager**, search for `esp32`, and install **esp32 by Espressif Systems**.

Next, install the Makerfabs low-level DW1000 library from https://github.com/Makerfabs/Makerfabs-ESP32-UWB.
Therefore, download the DW1000 zip-Archive ("mf_DW1000.zip").
Then, in the Arduino IDE, open **Sketch → Include Library → Add .ZIP Library…** and select the downloaded archive.

#### Select the board and upload

First, open this sketch in Arduino IDE:

```text
esp32-lps/src/mflps-tag.ino
```

Make sure to configure the [WiFi and Host IP](#configure-wi-fi-and-udp) as described below.

Then:
1. Connect the Makerfabs ESP32-UWB board over USB. [Linux](#linux-required-permissions) requires certain permissions.
2. Select the appropriate ESP32 board under **Tools → Board → esp32 → ESP32 Dev Module**.
3. Select the correct serial device under **Tools → Port**.
4. Click **Verify**.
5. Click **Upload**.
6. Monitor:
    - Arduino IDE: Open **Tools → Serial Monitor** and set the baud rate to `115200`.
    - Terminal:
    ```bash
    $ ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
    $ picocom -b 115200 /dev/ttyUSB0

    [NET] Wi-Fi connected; ESP32 IP=192.168.8.223
    [NET] UDP telemetry target=192.168.8.100:5005
    [POS] id=0 address=0xBCCF000000000000 x=0.000 y=0.000 z=0.500
    Range[0]: 1.9462 m
    ...
    ```


#### Linux: Required Permissions

```bash
# Log out and log back in after
sudo usermod -aG dialout "$USER"
```


#### Configure Wi-Fi and UDP


At the top of the `*.ino` sketch, edit these values to match your network. 

```cpp
static const char *WIFI_SSID = "YOUR_WIFI_SSID";
static const char *WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
static const char *UDP_HOST = "192.168.8.100";
static constexpr uint16_t UDP_PORT = 5005;
```

`UDP_HOST` must be the host PC's IPv4 address.

#### Default Logging

```cpp
#define FULL_DEBUG_LOG 0
#define PRINT_ANCHOR_POSITIONS 1
#define ENABLE_UDP_TELEMETRY 1
```


### Python Setup

On the host PC, install Python, venv, and pip:

```shell
$ sudo apt update
$ sudo apt install -y python3 python3-venv python3-pip
```

Create and activate a virtual environment and install necessary packages:

```shell
$ python3 -m venv venv
$ source venv/bin/activate
$ python -m pip install --upgrade pip
$ python -m pip install -r requirements.txt
```


## Usage

Note: The host PC and ESP32 UWB tag must be connected to a network.

### Loco Positioning nodes

The anchors must be configured with unique IDs from 0 to 7 and their corresponding 3D coordinates configured. 

You can use the [Crazyflie PC client](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/) or the [XR-PALS wizard](https://github.com/placexr-de/xrpals.wizard).

### ESP32

1. Power the anchors and *ESP32 UWB* tag.
2. Upload the configured `*.ino` sketch once in *Arduino IDE*.
3. Confirm Wi-Fi connection and the correct UDP target in *Serial Monitor*.

The ESP32 tag sends telemetry over UDP to the host PC on port `5005` by default. 

### Host PC

Activate the virtual environment every time you open a new terminal:

```shell
$ source venv/bin/activate
```

Then: 
```shell
$ python3 uwb_position_display_3d.py
```

Note: 
- The interactive plot shows the anchors in 3D, the estimated tag position, the recent trajectory, and range connections.
- The tag position is calculated by this script on the host PC.
- Rotate the view by dragging with the mouse. Close the plot window to exit.
- The program listens on UDP port `5005`. 


#### Configure Positioning

In `uwb_position_display_3d.py`, full 3D multilateration is the default:

```python
POSITION_DIMENSION = 3
```

If the tag height is known and only X/Y should be estimated, change the configuration to:

```python
POSITION_DIMENSION = 2
FIXED_TAG_Z = 0.5
```

Set `FIXED_TAG_Z` to the tag's known height in metres.

## References

The code `mflps-tag.ino` is adapted from the following source files:

- Makerfabs ESP32-UWB tag example:
  - [uwb_tag.ino](https://github.com/Makerfabs/Makerfabs-ESP32-UWB/blob/main/example/tag/uwb_tag/uwb_tag.ino)

- Bitcraze Crazyflie/LPS firmware:
  - [lpsTwrTag.c](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/deck/drivers/src/lpsTwrTag.c)
  - [lpsTwrTag.h](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/deck/drivers/interface/lpsTwrTag.h)
  - [uwb_twr_anchor.c](https://github.com/bitcraze/lps-node-firmware/blob/master/src/uwb_twr_anchor.c)

The script `uwb_position_display_3d.py` is adapted from the following Makerfabs examples:
- [IndoorPositioning/udp_uwb_tag](https://github.com/Makerfabs/Makerfabs-ESP32-UWB/tree/main/example/IndoorPositioning/udp_uwb_tag)
- [uwb_position_display.py](https://github.com/Makerfabs/Makerfabs-ESP32-UWB/blob/main/example/IndoorPositioning/uwb_position_display.py)


## License

ESP32-LPS is an open source project and licensed under the Apache License 2.0.

© 2027, Dominik Grzelak.