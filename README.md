# Smart Environmental Monitor (Tang Nano 9K)

An FPGA design that reads an **AHT20** temperature / humidity sensor over I2C and
shows the result on a **128 x 64 SSD1306 OLED**, also over I2C. Both devices sit
on the same two wires and are shared by a small I2C master written in Verilog.

```
   ENV MONITOR
   TEMP 25.3 C
   HUM  61.1 %
   COMFORT
```

Everything is plain Verilog-2001, no CPU, no IP core, no PLL.

* Board: Sipeed Tang Nano 9K, GW1NR-LV9QN88PC6/I5
* Clock: 27 MHz on-board oscillator
* Tool: Gowin EDA V1.9.11.03 (Education, 64-bit)

---

## 1. Wiring

The FPGA board, the sensor and the OLED share **four nets**: 3.3 V, GND, SCL and SDA.
`3V3` and `GND` are already on the breadboard power rails, so only four wires
have to be added.

| Signal | Tang Nano 9K | AHT20 module | OLED module | Colour used in the demo |
|--------|--------------|--------------|-------------|-------------------------|
| 3.3 V  | 3V3 pin      | VDD / VCC    | VCC         | red                     |
| GND    | GND pin      | GND          | GND         | black / blue            |
| SCL    | **pin 25**   | SCL          | SCL         | orange                  |
| SDA    | **pin 26**   | SDA          | SDA         | green                   |

Pin 25 and pin 26 are on the left 2 x 24 header, they are members of
`IOB8A` / `IOB8B` in Bank 2, whose supply is 3.3 V. See
`docs/tangnano9k_pins.png` for a picture of that part of the header.

Wiring order that is easy to check:

1. AHT20 `VDD` -> red rail, AHT20 `GND` -> blue rail.
2. OLED `VCC` -> red rail, OLED `GND` -> blue rail.
3. AHT20 `SCL` and OLED `SCL` -> FPGA **pin 25**.
4. AHT20 `SDA` and OLED `SDA` -> FPGA **pin 26**.

Both modules already carry their own I2C pull-up resistors, nothing else is needed.

> **Never put 5 V on an FPGA pin.** The sensor and the display must be powered
> from the 3V3 pin of the board, not from the 5 V pin.

---

## 2. Files

```
program/
  rtl/env_monitor.v        top level: power on reset, I2C arbiter,
                           measurement/refresh sequence, text composition
  rtl/i2c_master.v         one complete I2C transaction per "go" pulse
  rtl/aht20_sensor.v       AHT20 init, trigger, read and conversion
  rtl/ssd1306_display.v    SSD1306 init, page addressing, character output
  rtl/font8x16.v           8 x 16 pixel ASCII font (pure data table)
  constr/tangnano9k.cst    pin locations and IO standards
  constr/tangnano9k.sdc    27 MHz clock constraint (for the timing report)
  smart_env_monitor.gprj   Gowin project (open this file)
  docs/tangnano9k_pins.png picture of the header with pin 25 / 26 marked
```

Module hierarchy:

```
env_monitor
 +-- aht20_sensor
 +-- ssd1306_display --> font8x16
 +-- i2c_master           (shared, one owner at a time)
```

---

## 3. How it works

### Data flow

```
AHT20 --I2C--> i2c_master --> aht20_sensor --> temp10 / hum10 (0.1 units)
                                                   |
                                            comfort window
                                                   |
                        line0..line3 (16 chars) --> ssd1306_display --> OLED
```

### The sequence

After configuration the top level waits 2.4 ms (power on reset counter), then:

1. initialise the sensor (0xBE 0x08 0x00, wait 20 ms),
2. initialise the display (16 commands, about 10 ms),
3. draw the empty screen,
4. repeat forever:
   * trigger one measurement (0xAC 0x33 0x00), wait 80 ms,
   * read 6 bytes, convert them to tenths of a degree / percent,
   * copy the values into the text registers,
   * redraw the whole screen (about 130 ms at 100 kHz),
   * wait 2 s.

### I2C

`i2c_master` is a byte level engine. One `go` pulse performs

```
START -> write wr_len bytes -> read rd_len bytes -> STOP
```

The bit clock is 27 MHz / 270 = 100 kHz, split into four phases of 68 clocks.
SCL and SDA are open drain outputs, the high level comes from the pull-up
resistors of the two modules.

| Device | 7 bit address | write byte | read byte |
|--------|---------------|------------|-----------|
| AHT20  | 0x38          | 0x70       | 0x71      |
| SSD1306| 0x3C          | 0x78       | -         |

### Conversion (no floating point)

```
RH[%] = RH20 * 100  / 2^20          hum10  = RH20 * 1000 / 2^20
T[C]  = T20  * 200  / 2^20 - 50     temp10 = T20  * 2000 / 2^20 - 500
```

Multiplying by 2^20 is a right shift by 20 bits, so the design only needs two
small multipliers.

### Comfort window

| Status    | Condition                          |
|-----------|------------------------------------|
| COMFORT   | 18.0 .. 27.0 C and 40.0 .. 65.0 %  |
| TOO COLD  | temperature below 18.0 C           |
| TOO HOT   | temperature above 27.0 C           |
| TOO DRY   | humidity below 40.0 %              |
| TOO WET   | humidity above 65.0 %              |
| SENSOR ERR| the sensor did not answer          |

The limits are `TEMP_MIN`, `TEMP_MAX`, `HUM_MIN`, `HUM_MAX` at the top of
`env_monitor.v`.

---

## 4. Build and download with Gowin EDA

1. `File -> Open` and select `program/smart_env_monitor.gprj`
   (or `File -> New -> FPGA Design -> Project` and add the five `.v` files,
   the `.cst` and the `.sdc` by hand).
2. Check the device: **GW1NR-LV9QN88PC6/I5**.
3. Double click **Synthesize**. It must end with `GowinSynthesis finish`.
4. Double click **Place & Route**. It must end with
   `Placement and routing completed`.
5. `Tools -> Programmer` (or the Programmer button):
   * Cable: `USB Cable`
   * click `Scan Device`, the chain must show `GW1NR-9C`
   * `Device Operation`: `SRAM Program` (lost at power off) or
     `External Flash Program` (kept after power off)
   * File: `impl/pnr/smart_env_monitor.fs`
   * click `Program/Configure`.

The board has two USB-C sockets. The programmer needs the one connected to the
BL702 (the same socket the earlier lab projects used).

### Expected resource usage

| Resource | Used  | Available |
|----------|-------|-----------|
| LUT      | 1423  | 8640      |
| Register | 608   | 6693      |
| DSP      | 2     | 10        |
| I/O      | 5     | 71        |

Timing: 27 MHz constraint, reported Fmax 44.1 MHz, 0 setup and 0 hold violations.

---

## 5. What you should see

1. LED0 blinks slowly (1 Hz) once the sensor answers, fast (5 Hz) if it does not.
2. About one second after power up the OLED shows

```
ENV MONITOR
TEMP  0.0 C
HUM   0.0 %
STARTING
```

3. Two seconds later the real values appear, for example

```
ENV MONITOR
TEMP 25.3 C
HUM  61.1 %
COMFORT
```

4. Breathe on the sensor: the humidity rises, the status may change to `TOO WET`.
   Warm it with your fingers: the temperature rises and the status may change to
   `TOO HOT`. This is the demo asked for in the project description.

---

## 6. Troubleshooting

| Symptom | Cause and fix |
|---------|---------------|
| OLED stays black, LED blinks fast | I2C not working. Check SCL/SDA are not swapped, check both modules have 3V3 and GND, check pin numbers 25 and 26. |
| LED blinks slowly but the screen stays black | The sensor answers but the display does not. Check the OLED `VCC`/`GND`, and that its address really is 0x3C. |
| Everything is shifted by 2 columns and the right edge wraps | The module is a 1.3 inch **SH1106**, not an SSD1306. Change the column commands in `ssd1306_display.v` from `0x00` / `0x10` to `0x02` / `0x12`. |
| Random characters, screen flickers | Loose jumper wire, or SDA/SCL wires longer than about 20 cm. Keep them short. |
| `ERROR (CT1136) Bank 3 vccio ...` | Somebody added `IO_TYPE=LVCMOS33` to pin 4 or pin 10. Bank 3 is 1.8 V, leave `IO_TYPE` out for those pins. |
| Programmer does not find the device | Wrong USB socket, or the Gowin USB cable driver is missing. |
| Sensor always shows `SENSOR ERR` | The AHT20 is not answering: check its `VDD`, `GND`, `SDA`, `SCL`, and that it is an AHT20 (address 0x38). |

The warnings `Expression size ... truncated` and
`module "font8x16" ... is swept in optimizing` are normal for this design.

---

## 7. Things to try

| Change | Where | Effect |
|--------|-------|--------|
| `TEMP_MIN`, `TEMP_MAX`, `HUM_MIN`, `HUM_MAX` | `env_monitor.v` | different comfort window |
| `HOLD_CYCLES` | `env_monitor.v` | faster or slower update rate |
| `I2C_HZ` | `env_monitor.v` (instance of `i2c_master`) | 100 kHz -> 50 kHz for long wires |
| text of `line0` | `env_monitor.v` | your own title |
| `WAIT_MEAS` | `aht20_sensor.v` | longer measurement wait |

---

## 8. Notes

* Bank 3 of this device is fixed at 1.8 V (embedded PSRAM), so the LED and the
  button are declared without `IO_TYPE`. Pins 25 / 26 are Bank 2 at 3.3 V.
* `SCL` and `SDA` are declared `OPEN_DRAIN=ON` in the constraint file, which is
  what I2C needs.
* The font only contains characters 0x20 .. 0x5F (space, punctuation, digits,
  upper case letters). Lower case letters are drawn as blanks.
