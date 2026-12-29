# car2, Four-Node Drive-by-Wire Vehicle

A full-size electric vehicle converted to drive-by-wire: four Teensy 4.1 nodes on a 250 kbit/s CAN
bus (master, throttle, steering, brake), driven from a guarded keyboard teleop on a laptop. Every
command carries a sequence number and a CRC, every node runs its own watchdog, and the vehicle
refuses to move until steering has been referenced and the e-stop is cleared.

I designed and built the system end to end: the electrical hardware, every actuator interface and the
CAN protocol, and I wrote the firmware for all four nodes. I led one other engineer on the build.

<p align="center">
  <img src="handoffs/2026-10-20-vehicle-control-and-steering-tuning/history/schematic-r01/01-can-network.svg" width="85%" alt="CAN network architecture">
</p>

| | |
|---|---|
| Nodes | 4 × Teensy 4.1, master, throttle, steering, brake |
| Bus | CAN 2.0B @ 250 kbit/s, sequence number + CRC on every command frame |
| Host link | USB serial @ 115200 to a Windows Python teleop (WASD) |
| Throttle | MCP4725 12-bit DAC → VOTOL EM-70 motor controller, plus gear select lines |
| Steering | CL57T stepper driver on STEP/DIR, two normally-closed limit switches |
| Brake | Linear actuator through an H-bridge, ADC position feedback |
| Watchdogs | brake 100 ms, throttle/steering 150 ms, master 500 ms |
| Tests | 40 host tests + 14 firmware/mock executables, all passing |

---

## Architecture

```
Windows teleop (Python, WASD)
        │  USB serial 115200
        ▼
   master Teensy ──── CAN 2.0B @ 250 kbit/s, seq + CRC ────┐
                                                           │
   ┌───────────────────────┬───────────────────────────────┤
   ▼                       ▼                               ▼
 throttle                steering                        brake
 MCP4725 DAC →           CL57T stepper                   linear actuator
 VOTOL EM-70             STEP/DIR + 2× NC limit          via H-bridge
 gear pins B/C/D         switches                        ADC position feedback
```

| Command ID | Status ID | Node |
|---|---|---|
| `0x100` | `0x101` | Throttle / gear |
| `0x210` | `0x201` | Steering (v2, with reference flags) |
| `0x300` | `0x301` | Brake |

---

## Safety design

This is a vehicle that can move under its own power, so most of the engineering went into making it
fail safe rather than making it fast.

- **It starts safe.** On power-up: e-stop engaged, throttle at zero, gear neutral, brake applied.
- **It will not move without a steering reference.** The absolute steering angle sensor is not
  trusted (see *Known limitations*), so the operator straightens the wheels and presses `Z` every
  startup to set the zero. Requiring it every time prevents driving on a stale centre.
- **End-to-end frame integrity.** CAN's own CRC only covers the link. A sequence number catches
  stale or replayed frames and an application-layer CRC catches corruption between application
  layers, so a node ignores anything it cannot prove is current and intact.
- **Per-node watchdogs, tightest where the hazard is fastest.** Brake 100 ms and throttle/steering
  150 ms both react before the master's 500 ms host-link watchdog would.
- **Interlocks.** A brake command above 0.05 inhibits throttle. Pressing W and S together inhibits
  driving entirely.
- **Limit switches are normally closed**, so a cut wire or a loose connector reads the same as a
  pressed switch and stops motion instead of hiding.
- **Direction changes dwell.** 0.5 s in neutral with the brake applied before reversing.

---

## Actuator detail

**Throttle.** An MCP4725 DAC drives the VOTOL EM-70's throttle input, 0.80 V at idle to 3.30 V at
full scale. Speed levels are 15 / 30 / 55 / 85 %, ramped at 10 %/s up to 30 % and 7.5 %/s above it,
with a hard 85 % cap in firmware.

**Steering.** A CL57T driver on STEP/DIR, soft-limited to −8250 / +10000 steps from the manual
reference, 24 000 pulses/s maximum at 51 200 pulses/s² acceleration.

**Brake.** A linear actuator driven through an H-bridge (apply on GPIO18, release on GPIO19) with
ADC position feedback: 74 released, roughly 127 to 135 at first grab, 277 applied, 564 at full travel.

---

## Validation

40 host tests and 14 firmware/mock executables pass, covering the brake regression, CAN framing,
steering limits and the guarded-teleop state machine. What those tests prove is bounded, and the
limitations below say where.

## Known limitations

These are open and worth stating plainly:

- **The steering angle sensor is not usable.** It reads about 2500 counts at every position, so its
  mapping is invalid and the cause is unresolved. Steering therefore runs on step counts from the
  manual `Z` reference rather than on absolute feedback.
- **Loaded braking force has never been measured.** ADC 277 is an actuator *position*, not a
  guaranteed stopping force.
- **CAN termination is suspect.** An early measurement read about 30 Ω between CAN_H and CAN_L where
  roughly 60 Ω is expected, which suggests about four 120 Ω terminators in parallel instead of two.
  It has not been re-measured since.

---

## Repository layout

```
firmware/teensys/      master, throttle, steer, brake firmware + dbw_can.h protocol header
teleop/                Python guarded keyboard teleop and bench utilities
tests/                 host-side regression tests
handoffs/              dated snapshots; the 2026-10-20 handoff is the current source
```

The current, working source is in
[`handoffs/2026-10-20-vehicle-control-and-steering-tuning/`](handoffs/2026-10-20-vehicle-control-and-steering-tuning/README.md),
which also carries the setup, protocol and operating instructions.

## Credits

Built at Cal Poly Pomona. I led the build, designed the hardware and wrote the firmware for all four nodes. Teammate
[@tapateoleo-source](https://github.com/tapateoleo-source) contributed to the repository during
development.
