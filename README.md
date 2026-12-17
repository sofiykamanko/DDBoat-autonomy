# DDBoat autonomy

Navigation and control code for the DDBoat, a small two-motor autonomous boat used in the
ENSTA Bretagne robotics course (2025/2026). The boat runs a server on its Raspberry Pi; a laptop
drives it over the boat's Wi-Fi with the keyboard or sends it on autonomous missions.

![Architecture](docs/images/fig1_architecture.png)

## What it can do

- **Manual driving** from the laptop keyboard, with a live map of the boat, its trail and its home point.
- **Autonomous modes**: go straight holding a heading, turn by an angle, return home, draw a
  square / triangle / circle on the water, or go to a GPS point copied from Google Maps and come back.
- **Heading without a compass**: the gyro gives short-term heading, and the GPS course over ground
  corrects its drift while the boat is moving.
- **Drift correction**: on shapes and missions the boat follows the line between waypoints, not only
  the waypoints, so wind and current push it off course less.
- **Simulator**: the same navigation code runs against a virtual boat with current, GPS noise, gyro
  error and motor dead zone, so everything can be tried at home.

## Quick start

```bash
pip install -r requirements.txt
./boat.sh test      # offline tests of the navigation logic, should end with "ALL OK"
./boat.sh viz       # simulated boat in a window, driven with the same keys as the real one
```

On the lake (laptop connected to the boat's Wi-Fi):

```bash
./boat.sh deploy                 # copy the code to the boat
./boat.sh check                  # hardware check: each motor, IMU, GPS
./boat.sh server                 # on the boat: start the motor server
./boat.sh client --max 80 --map  # on the laptop: keyboard control + live map
```

Step-by-step field instructions (in Ukrainian): [FIELD_GUIDE.md](FIELD_GUIDE.md).
Run `./boat.sh` with no arguments to see every command.

## Repository layout

The Python files that run on the boat or the laptop stay together in the root folder, because
`boat.sh deploy` copies that folder to the boat as is and the scripts import each other directly.

| Path | What is inside |
|---|---|
| `nav.py` | navigation logic: heading estimate, modes, waypoint and line following (no hardware, fully testable) |
| `server.py` | runs on the boat: reads sensors, runs `nav.py`, drives the motors, writes logs |
| `client.py` | runs on the laptop: keyboard control, sends commands to the server |
| `livemap.py` | live map window used by `client.py --map` |
| `check.py` | pre-flight hardware check |
| `nav_sim.py`, `simworld.py` | simulated boat and water used by the simulator and the tests |
| `viz.py`, `viz_web.py` + `viz_web.html` | simulator windows (desktop and browser) |
| `mission.py` | simulated GPS crossing A → B → A |
| `plot_log.py` | plots a recorded run from its log |
| `test_nav.py` | offline tests |
| `*_driver_v2.py`, `i2creal.py` | hardware drivers (Arduino motors, GPS, IMU, LoRa radio), from the course |
| `boat.sh` | one entry point for all of the above |
| `data/calibration/` | magnetometer calibration recordings |
| `data/logs/` | logs of real missions on the water |
| `docs/` | figures and formulas for the report, simulation screenshots, original driver notes (`DRIVERS.md`) |
| `notebooks/` | kinematic model simulations (`simulations.ipynb`) |
| `legacy/` | earlier controller versions, kept for reference (see below) |
| `coursework/robothon_2026/` | course exercises: boat model, virtual regatta client, interval localisation |
| `utilities/`, `system-stuff/` | GPX tools and Raspberry Pi setup scripts from the course |

### Legacy scripts

`legacy/` holds the first approaches to control (`control_pot.py`, a teammate's variant
`control_pot_luan.py`, and smaller tests). They import the drivers from the root, so run them from
the root folder:

```bash
PYTHONPATH=. python3 legacy/control_pot.py
```

## Credits

The hardware drivers, `utilities/` and `system-stuff/` come from the course repository
[drivers-ddboat-v2](https://gitlab.ensta-bretagne.fr/zerrbe/drivers-ddboat-v2) by the ENSTA Bretagne
teaching team. `roblib.py` and the exercise templates in `coursework/` are course material.
