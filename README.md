# SMC3Pico

A port of the **SMC3** motion simulator motor controller firmware from the Arduino UNO to the **Raspberry Pi Pico** (RP2040).

SMC3Pico drives up to **3 DC motors** in closed-loop position control (PID), using a potentiometer on each actuator for position feedback. It speaks the same serial protocol as the original SMC3, so it works with the existing **SMC3 Utility** for setup and tuning and with **SimTools** (or any other software that talks SMC3) for driving a motion simulator.

## Features

- Drop-in replacement for the SMC3 Arduino firmware: same `[xyz]` command set, reports SMC3 version 0.70
- 3 independent PID loops, updated at up to 4 kHz (250 µs base period, adjustable divider)
- 10-bit position feedback (0–1023), the same scale as the UNO, with a fixed-point 90/10 running average that smooths ADC noise without losing resolution
- PWM frequency set from the host from 1 to 100 kHz (default 20 kHz, inaudible for most motors)
- Settings saved to flash (EEPROM emulation) and restored on power-up
- Safety cutoffs: a motor is disabled if its feedback leaves the allowed range
- Optional PWM "reverse" drive to push an actuator back inside its limits
- Reduced power when the host stops sending data (comms timeout)
- On-board LED shows status at a glance
- Native USB serial: no USB-to-serial adapter needed

## Hardware

| Item | Notes |
|---|---|
| Raspberry Pi Pico / Pico W (or another RP2040 board) | |
| H-bridge motor driver, one per motor | `MODE1`: a PWM input and one or two direction inputs. **Tested with the Cytron MDD20** (dual-channel driver, 20 A per channel). `MODE2`: IBT-2 / BTS7960 43 A modules (not yet tested on hardware) |
| DC motors / actuators | Up to 3 |
| Feedback potentiometer, one per motor | Wired between **3.3 V** and GND, wiper to the ADC pin |

> **⚠️ The Pico's ADC inputs are 3.3 V maximum.** The original SMC3 on an UNO uses 5 V feedback pots. Power the pots from the Pico's 3V3 pin (not 5 V / VBUS), or the Pico can be damaged.
>
> The Pico's GPIO outputs are also 3.3 V. Check that your H-bridge accepts 3.3 V logic levels.

### Pin assignments

| Function | Motor 1 | Motor 2 | Motor 3 |
|---|---|---|---|
| PWM | GP0 | GP1 | GP2 |
| Direction A (ENA / IN1) | GP3 | GP5 | GP7 |
| Direction B (ENB / IN2) | GP4 | GP6 | GP8 |
| Feedback (ADC) | GP26 / A0 | GP27 / A1 | GP28 / A2 |

Pins are defined near the top of `SMC3Pico.ino` and can be changed to suit your wiring. Connect the Pico's GND to the H-bridge logic ground.

**Cytron MDD20 (MODE1, tested):** connect each channel's **PWM** input to the motor's PWM pin and its **DIR** input to Direction A (ENA). Direction B is not needed by drivers with a single direction input.

#### MODE2 (IBT-2 / BTS7960) wiring

In `MODE2` the same three pins per motor are used differently:

| IBT-2 pin | Motor 1 | Motor 2 | Motor 3 |
|---|---|---|---|
| RPWM | GP0 | GP1 | GP2 |
| LPWM | GP3 | GP5 | GP7 |
| R_EN + L_EN (tied together) | GP4 | GP6 | GP8 |
| VCC | 3V3 | 3V3 | 3V3 |

The enable line is held high while the motor is enabled and pulled low when it is disabled. Enabling a motor (at power-up or with `[ena]` / `[enN]`) briefly pulses the enable line low to clear any latched over-temperature or over-current fault in the BTS7960.

## Building and flashing

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Add the **Raspberry Pi Pico/RP2040** board package (the `arduino-pico` core by Earle Philhower):
   - *File → Preferences → Additional boards manager URLs*:
     `https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`
   - *Tools → Board → Boards Manager*, search for **pico** and install **Raspberry Pi Pico/RP2040**.
3. Open `SMC3Pico/SMC3Pico.ino`.
4. Select *Tools → Board → Raspberry Pi Pico* (or *Pico W*).
5. Hold **BOOTSEL** while plugging in the Pico the first time, then click **Upload**. Later uploads work over the normal COM port.

No extra libraries are needed; `EEPROM.h` comes with the arduino-pico core.

## Usage

1. Plug the Pico into the PC over USB. It appears as a serial (COM) port. The baud rate does not matter for USB, but use **115200** to match SMC3 tools.
2. Open the **SMC3 Utility**, select the COM port and connect. Set up limits and tune the PID values for each motor, then **save** (`[sav]`) to store them on the Pico.
3. Configure **SimTools** (or your motion software) to use the SMC3 interface on the same COM port.

On first boot (or after a settings layout change) the firmware loads conservative defaults and saves them.

### Status LED

| LED | Meaning |
|---|---|
| Solid on for 1 s at power-up | Firmware starting |
| Slow blink (toggles every second) | Running, no commands received in the last 8 s |
| Faster blink (toggles 4× per second) | Receiving valid commands |
| Very fast flicker | Receiving malformed packets |

## Serial protocol

Every packet is 5 bytes: `[` + command byte + two data bytes + `]`. 16-bit values are sent high byte first.

| Command | Description |
|---|---|
| `[Axx]` `[Bxx]` `[Cxx]` | Target position for motor 1/2/3 (0–1023) |
| `[Dxx]` `[Exx]` `[Fxx]` | Kp for motor 1/2/3 (value × 100) |
| `[Gxx]` `[Hxx]` `[Ixx]` | Ki for motor 1/2/3 (value × 100) |
| `[Jxx]` `[Kxx]` `[Lxx]` | Kd for motor 1/2/3 (value × 100) |
| `[Mxx]` `[Nxx]` `[Oxx]` | Ks (derivative sample filter) for motor 1/2/3 |
| `[Pxy]` `[Qxy]` `[Rxy]` | PWM min (x) and PWM max (y) for motor 1/2/3, 0–255 |
| `[Sxy]` `[Txy]` `[Uxy]` | Cutoff limit (x) and input clip limit (y) for motor 1/2/3; the same value is used at both ends of the range |
| `[Vxy]` `[Wxy]` `[Xxy]` | Feedback dead zone (x) and PWM reverse duty (y) for motor 1/2/3 |
| `[Zx?]` | PID process divider, 1–10 (PID runs every x × 250 µs) |
| `[~x?]` | PWM frequency in kHz, 1–100 *(SMC3Pico extension)* |
| `[rdx]` | Read a parameter, where `x` is one of the command letters above, `a`/`b`/`c` (status and PWM output), `Y` (status) or `Z` (loop count) |
| `[mo1]` `[mo2]` `[mo3]` `[mo0]` | Stream live data for motor 1/2/3, or turn streaming off |
| `[ena]` | Enable all motors (`[en1]`, `[en2]`, `[en3]` enable one) |
| `[sav]` | Save all settings to flash |
| `[ver]` | Report the firmware version |

## Safety behaviour

- **Cutoff limits**: if a motor's feedback moves outside its cutoff limits, that motor is disabled immediately. Send `[ena]` (or reconnect with the SMC3 Utility) to enable it again.
- **Input clip limits**: target positions from the host are clamped inside the input clip range.
- **PWM reverse**: if feedback passes an input clip limit and a reverse duty is set, the motor is driven back toward the safe range.
- **Comms timeout**: after about 15 seconds with no commands, motor power is reduced to a quarter until commands resume.

Always test a new setup with the actuators disconnected from the rig, and keep an emergency power cut-off within reach.

## Configuration options

These are set with `#define`s at the top of `SMC3Pico.ino`:

| Option | Default | Description |
|---|---|---|
| `MODE1` | enabled | Standard H-bridge with PWM plus one or two direction inputs. Tested with Cytron MDD20 drivers. Enable exactly one of `MODE1` / `MODE2` |
| `MODE2` | off | IBT-2 / BTS7960 43 A "Chinese" H-bridge (two PWM inputs plus enable). Compiles, but has not been tested on hardware yet |
| `DEBUG_HEARTBEAT` | `0` | Set to `1` to print a text status line every 2 s in the Serial Monitor. **Set back to `0` before using the SMC3 Utility or SimTools**, as the text confuses them |
| `PWM_FREQ_KHZ_DEFAULT` | `20` | PWM frequency used until the host sets another |

## Differences from the Arduino UNO version

- Runs on the RP2040 with native USB serial
- Settings are kept in flash instead of EEPROM
- Feedback uses a fixed-point running average for smoother, more precise readings
- PWM frequency can be changed at run time with `[~x]` and is saved with the other settings
- Feedback pots run at 3.3 V instead of 5 V

## Credits

- **SMC3** (the original Arduino firmware and the SMC3 Utility) was created by **Joshua Martin**: [github.com/SimulatorMotorController/SMC3](https://github.com/SimulatorMotorController/SMC3).
- Raspberry Pi Pico port, ADC input smoothing and run-time PWM frequency setting by Ron Ostafichuk.

## License

Released under the [MIT License](LICENSE), the same license as the original SMC3. The original SMC3 copyright notice is kept in the license file.
