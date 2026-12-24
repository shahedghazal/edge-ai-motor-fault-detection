# Edge AI Motor Fault Detection

On-device anomaly detection for industrial motors on an **Arduino Portenta H7**. The board learns a motor's normal behaviour in 10 minutes, with no labelled fault data, cloud training or PC, then monitors it and reports over **LoRaWAN** to **ThingsBoard**.

Computer Engineering capstone project, Abu Dhabi University (team of five), 2026.

## How it works

1. **Sense:** one window per second from an ADXL345 accelerometer, a DS18B20 temperature sensor and a PDM microphone.
2. **Features:** vibration RMS, vibration peak-to-peak, temperature, temperature rate, sound level and vibration frequency.
3. **Train on device:** outlier rejection, then a Gaussian Mixture Model initialised with K-Means and fitted with EM. The number of clusters (1 to 4) is chosen by BIC.
4. **Monitor:** the GMM distance score is combined with a 10-band vibration frequency check. Persistence rules set the health to Normal, Warning or Critical.
5. **Report:** compact LoRaWAN uplinks of up to 16 bytes. The dashboard can train, select and delete profiles through downlinks.

Up to six motor profiles are stored in flash, at 364 bytes each.

## Results

Tested on a Bently Nevada RK-4 rotor kit with four fault scenarios (2,070 windows):

| Metric | Value |
| --- | --- |
| Fault recall | 98.54% |
| Accuracy | 88.50% |

## Repository layout

| Folder | Contents |
| --- | --- |
| `firmware/Motor_Monitor/` | Arduino sketch: sensing, training, monitoring, storage, LoRaWAN, evaluation tools |
| `bridge/` | Python bridge that turns ThingsBoard commands into ChirpStack downlinks |
| `dashboard/` | ThingsBoard dashboard and custom widgets |
| `hardware/` | Schematic and PCB (EasyEDA) |
| `enclosure/` | Enclosure model (Rhino) |

## Hardware

Arduino Portenta H7, Portenta Vision Shield (LoRa), ADXL345, DS18B20, 3.7 V battery with TP4056 charger and MT3608 boost converter.

## Setup

**Firmware**

1. Open `firmware/Motor_Monitor/Motor_Monitor.ino` in the Arduino IDE with the Portenta board package installed.
2. Install the `OneWire`, `DallasTemperature` and `MKRWAN` libraries.
3. Replace `YOUR_JOIN_EUI`, `YOUR_DEV_EUI` and `YOUR_APP_KEY` with your own LoRaWAN values.
4. Upload, open the Serial Monitor at 115200 baud and type `learn` while the motor runs normally.

**Bridge**

1. `pip install -r bridge/requirements.txt`
2. Set the ChirpStack host, DevEUI and ThingsBoard device ID in `bridge/capstone_bridge.py`.
3. `python bridge/capstone_bridge.py` runs in safe test mode. Add `--live` to send real downlinks.

The bridge asks for the ThingsBoard token and ChirpStack API key when it starts. They are not stored in the code.
