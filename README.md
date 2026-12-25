# Closed-Loop Tri-Holonomic Robot

Arduino firmware and bundled library archives for a closed-loop three-wheel holonomic (tri-omni) drive robot[cite: 3].

## Repository Contents

- `main.ino` — Main Arduino sketch for closed-loop motion and control logic[cite: 3].
- `Timer-master.rar` — Packaged Arduino timer library archive[cite: 3].
- `USB_Host_Shield_2.0-master.rar` — Packaged USB Host Shield 2.0 library archive (likely used for external controller/HID input)[cite: 3].
- `README.md` — Project documentation[cite: 3].

## Setup & Dependencies

1. Extract `Closed_loop_triholonomic-master.zip` into your working directory[cite: 3].
2. Extract `Timer-master.rar` and `USB_Host_Shield_2.0-master.rar` into your Arduino `libraries` folder (or install matching versions via the Arduino Library Manager)[cite: 3].
3. Open `main.ino` in the Arduino IDE[cite: 3].
4. Verify board selection, serial baud rate, pin assignments, and closed-loop feedback parameters in `main.ino` before flashing (not listed in archive metadata)[cite: 3].

## Hardware & Control Notes

- **Drive architecture:** Three-wheel holonomic / omni-directional platform (exact motor driver, encoder, and MCU specs are not included in the archive manifest)[cite: 3].
- **Timing & I/O:** Relies on timer interrupts/scheduling (`Timer-master`) and USB host interfacing (`USB_Host_Shield_2.0`)[cite: 3].

## Status / Maintenance Notes

- Bundled `.rar` archives are legacy snapshots; consider replacing them with documented dependency versions or a `library.properties` / CI check if updating the repository[cite: 3].
