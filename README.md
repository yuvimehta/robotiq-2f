# robotiq

Python driver to control **Robotiq grippers** (2F-85, 2F-140, Hand-E, and compatible models) via the Modbus RTU protocol over a USB/RS-485 connection.

## Installation

```bash
pip install robotiq
```

Or install directly from source:

```bash
git clone <repo-url>
cd robotiqGripper
pip install .
```

## Requirements

- Python 3.7+
- [minimalmodbus](https://pypi.org/project/MinimalModbus/) ≥ 2.0
- [pyserial](https://pypi.org/project/pyserial/) ≥ 3.5

On Linux you may need to grant serial port access:

```bash
sudo chmod 666 /dev/ttyUSB0
```

## Quick start

```python
from robotiq import RobotiqGripper

gripper = RobotiqGripper("/dev/ttyUSB0", slaveaddress=9)
gripper.resetActivate()

# Open / close
gripper.openGripper()
gripper.closeGripper()

# Go to an arbitrary position (0 = open, 255 = closed)
object_detected, position = gripper.goTo(128, speed=200, force=150)
print(f"Object detected: {object_detected}, final position: {position}")

# Print all register values
gripper.printInfo()
```

### mm-based positioning (requires calibration)

```python
gripper.calibrate(closemm=0.0, openmm=85.0)

object_detected, pos_mm = gripper.goTomm(40.0)
print(f"Stopped at {pos_mm:.1f} mm, object: {object_detected}")
```

## API reference

| Method | Description |
|---|---|
| `resetActivate()` | Reset then activate the gripper |
| `reset()` | Reset the gripper |
| `activate()` | Activate the gripper |
| `openGripper(speed, force)` | Open fully |
| `closeGripper(speed, force)` | Close fully |
| `goTo(position, speed, force)` | Move to bit position 0–255 |
| `goTomm(positionmm, speed, force)` | Move to mm opening (needs calibration) |
| `calibrate(closemm, openmm)` | Calibrate for mm positioning |
| `getPositionCurrent()` | Read position and current bits |
| `getPositionmm()` | Read position in mm (needs calibration) |
| `readAll()` | Refresh all status registers |
| `printInfo()` | Print register values to stdout |

## License

MIT
