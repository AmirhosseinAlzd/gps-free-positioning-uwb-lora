# GPS-free Positioning with UWB and LoRa

![ESP32](https://img.shields.io/badge/ESP32-firmware-E7352C?logo=espressif&logoColor=white)
![LoRa](https://img.shields.io/badge/LoRa-SX1278%20433MHz-1d5fe0)
![UWB](https://img.shields.io/badge/UWB-DWM1000-0b3a9c)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Thesis](https://img.shields.io/badge/M.Sc.%20thesis-FUM%202026-f39a2b)
![License](https://img.shields.io/badge/license-All%20rights%20reserved-red)

Code of my M.Sc. thesis at Ferdowsi University of Mashhad (supervisor: Dr. Yasser Sedaghat):

**"Design and implementation of a low-power, scalable, seamless GPS-free positioning system based on a fusion of UWB and LoRa"**

![Simulator](docs/simulator.png)

## The problem

GPS does not work indoors, underground or between tall buildings. The usual radio alternatives each fail on one point:

| | Range | Accuracy | Power |
|---|---|---|---|
| LoRa | km | metres (RSSI) | very low |
| UWB | ~30 m | centimetres | high |

A system that only uses UWB must keep many anchors awake all the time. That costs a lot of energy and does not scale to a large site.

## The idea

LoRa works as a **position-aware control plane** for UWB:

1. The tag sends a short LoRa packet. The gateways measure its RSSI.
2. The server matches the RSSI vector against a **radio map** (fingerprinting) and finds the cell the tag is in, and whether it is indoors or outdoors.
3. Only the UWB anchors of that cell are woken up. All other anchors stay in deep sleep.
4. The tag ranges to the awake anchors (UWB two-way ranging). The server solves the position and smooths it with a Kalman filter.
5. Outdoors, where there are no anchors, the LoRa fingerprint position is used directly.

The cell information also removes the mirror ambiguity of 2D positioning with only **two** anchors.

## Results

From the simulator and the self-test in this repository (thesis site: 100 × 100 m yard with 8 LoRa gateways and a building with 6 indoor gateways):

| Metric | Result |
|---|---|
| Indoor UWB position error (RMSE) | **12.4 cm** |
| Correct cell always in the wake list | 100 % |
| Indoor / outdoor detection | 98.2 % / 97.6 % |
| Outdoor (LoRa only) error | 9.6 m |
| Anchor energy vs. always-on anchors | **18× lower** |

Measured on the hardware testbed: under 15 cm accuracy with two anchors, and 82.5 % lower infrastructure current.

## Repository layout

```
core/         shared logic: site model, radio map, LoRa channel, positioning (Brain + Kalman)
firmware/     ESP32 firmware for every node
  tag/          mobile node: LoRa beacon + UWB ranging
  anchor_a/     UWB anchor (initiator side)
  anchor_b/     UWB anchor (responder side)
  gateway/      LoRa gateway, reports RSSI
  sink/         collects reports and sends them to the laptop over USB
  common/       pins, radio settings, packet protocol
server/       positioning server for the real system (serial link to the sink)
simulator/    graphical simulator of the whole system (Tkinter)
data/         radio map of the thesis site (Excel)
selftest.py   checks the whole project in one command
```

The simulator and the real server run **the same decision code** (`core/positioning.py`), so results from the simulator carry over to the hardware.

## Hardware

- ESP32 DevKit for every node
- LoRa: Ra-02 (SX1278, 433 MHz)
- UWB: Decawave DWM1000
- Pin map: `firmware/common/pins.h`

## Running

```bash
pip install -r server/requirements.txt

python selftest.py                 # check everything
python simulator/app.py            # graphical simulator
python server/server.py run --port SIM --map data/radiomap_thesis.xlsx   # server without hardware
python server/server.py survey --port COM5 --out my_map.xlsx              # survey a real site
python server/server.py run    --port COM5 --map my_map.xlsx --plot       # live positioning
```

## Related publication

A. Alizadeh, Y. Sedaghat, "Design and Implementation of an Integrated Safety Monitoring System in Underground Mines Based on IoT, LoRa, and UWB," *34th Iranian Conference on Electrical Engineering (ICEE)*, 2026. [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/11710386)

## License

**All rights reserved.** You may read this code for learning. Copying or using it in any project, product or thesis needs my written permission. See [LICENSE](LICENSE).

Amirhossein Alizadeh · [amirhosseinalzd.github.io](https://amirhosseinalzd.github.io) · info@partiot.ir
