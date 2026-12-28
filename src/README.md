# ScopetrexVGA

A vector display emulator (Scopetrex / Vectrex-style X, Y, Z signal) for the **Raspberry Pi Pico 2 (RP2350)**. The Pico samples the analog X/Y/Z signals with its ADC, builds a raster image with CRT-like phosphor persistence, and outputs it over VGA (640×350) using the [DispHSTX](https://github.com/Panda381/DispHSTX) driver.

Русская версия: [README.ru.md](README.ru.md)

## Hardware

| Function | Pin |
|---|---|
| Encoder A | GP2 (pin 4) |
| Encoder B | GP3 (pin 5) |
| Encoder button | GP4 (pin 6) |
| Common | GND |

- Analog front end: level shifting/gain with an MCP602. Its input common-mode range is limited, so keep this in mind for signals around 3 V.
- GPIO23 is driven high (SMPS PWM mode, less supply ripple on the ADC). This applies to the regular Pico 2; on the Pico 2 W the pin is used by the radio module.
- Settings are stored in the last 4 KB flash sector (`4 MB − 4 KB`), so a Pico 2 with 4 MB of flash is assumed.

## Improvements over the first version

**Capture and signal processing**
- ADC capture via DMA into a ring buffer: samples are not lost while rendering. On overflow the capture restarts cleanly (state is reset); on overrun half of the ring is kept.
- XY filter pipeline: median of 3, hysteresis (dead band), one-pole low-pass filter.
- XY/Z time alignment: the beam position is interpolated to the moment Z was sampled (compensating filter delay), so forward and backward strokes do not separate ("comb" effect).
- Brightness threshold, contrast, and faint-noise cutoff on the Z channel.

**Rendering**
- Bilinear (sub-pixel) point splatting with round-to-nearest; `snap` mode lights exactly one pixel per point.
- Lines between consecutive samples, with protection against false connections on beam jumps (`max_jump`).
- Phosphor persistence (`persist_k`) and CRT glow (`bloom_w`).
- Beam speed compensation: fast lines are dimmer, as on a real CRT.
- Optimized `splat()`.

**Timing and output**
- Render time estimation; deferred menu redraw and a budget based on the smoothed peak `render_peak`, so the menu does not cause missed vsyncs.
- Debug line with runtime metrics.
- Three palettes: white, amber, green. A palette change applies immediately: the driver's internal VGA palette is recalculated.

**Control**
- Encoder-driven menu: all parameters are adjustable without rebuilding.
- Saving and resetting settings in flash (magic number and FNV-1a checksum).
- Firmware fits the RAM constraints (buffers sized for the Pico 2).

## Menu controls

| Action | Result |
|---|---|
| Long press (~0.6 s) | Open / close the menu |
| Turn | Select an item |
| Short press on a parameter | Enter / leave edit mode (a `*` appears in the row) |
| Turn in edit mode | Change the value. Fast rotation gives ×4 or ×10 steps |
| `save to flash` + press | Save parameters to flash (OK or ERROR is shown) |
| `reset all` + press | Restore defaults (does not save them by itself) |

If the rotation direction is wrong, change the sign in the encoder direction setting in the code (see the comment next to `LONG_PRESS_US`).

## Menu parameters

Defaults and allowed ranges are given in brackets. Values in pixels and ADC counts refer to the 640×350 screen.

### 1. Position and scale

Formula: `pixel = raw × MUL / 256 − OFF`, where raw is the 12-bit ADC code (0..4095).

| Parameter | Default / range | What it does |
|---|---|---|
| `x_mul` | 85 / 20..255 | Horizontal scale. +1 makes the picture about 1.2 % wider. It grows from the raw = 0 point. |
| `y_mul` | 51 / 10..160 | Vertical scale. +1 makes the picture about 2 % taller. |
| `x_off` | 320 / 0..1000 | Horizontal shift in pixels. Larger moves the picture left. |
| `y_off` | 265 / 0..1000 | Vertical shift in pixels. Larger moves the picture up. |

### 2. XY noise filtering

Processing order for each sample: median → hysteresis → low-pass → time alignment with Z.

| Parameter | Default / range | What it does |
|---|---|---|
| `filt_shift` | 1 / 0..3 | One-pole low-pass filter with coefficient 1/2^N. 0 is off (sharp but noisy), 3 is heavy smoothing (blurry corners). Each +1 adds about one ADC cycle of lag, so raise `wx_base` and `wy_base` by roughly 8–12. |
| `med_x` | 1 / 0..1 | Median of 3 on X. Removes single-sample spikes. Adds 1 ADC cycle of delay (compensated automatically). |
| `med_y` | 1 / 0..1 | Same for Y. Helps with spikes on horizontal lines. |
| `x_hyst` | 2 / 0..4 | X dead band in ADC counts: a new value is accepted only if it differs from the previous accepted one by more than this. Removes jitter on static lines. 1 count ≈ 0.33 px at `x_mul` = 85. Values above 4 make slow slanted lines look stepped. |
| `y_hyst` | 2 / 0..4 | Same for Y. 1 count ≈ 0.2 px at `y_mul` = 51. |
| `wx_base` | 24 / 0..48 | X alignment relative to Z, in 1/16 of an ADC cycle (a cycle ≈ 3 µs). 0 = position at the previous X sample, 16 = at the current one, above 16 = extrapolation (compensates filter lag but amplifies noise). A wrong value makes forward/backward lines and text appear doubled horizontally. Tune in steps of 2–4. |
| `wy_base` | 20 / 0..48 | Same for Y: vertical doubling. |

For reference: without filtering the ideal values are about `wx_base` 8 and `wy_base` 4; with `filt_shift` = 1 add about 16.

### 3. Brightness (Z channel)

Brightness `a = (z − z_black) >> z_shift`, clamped to 0..63 (63 = full).

| Parameter | Default / range | What it does |
|---|---|---|
| `z_black` | 512 / 0..3000 (step 16) | Z code at which the beam is off. Raise it to hide dim lines; lower it to show them. |
| `z_shift` | 4 / 2..7 | Contrast: each +1 halves the brightness change per Z step. Raise it if bright lines clip at 63, lower it if everything is dim. |
| `z_min_on` | 3 / 0..20 | Points dimmer than this are not drawn at all (removes faint noise glow). If blanked parts still glimmer, raise it to 6–10. |

### 4. Drawing

| Parameter | Default / range | What it does |
|---|---|---|
| `draw_lines` | 1 / 0..1 | 1 = connect consecutive samples with lines, 0 = dots only (faster, looks sparse). |
| `max_jump` | 10 / 2..16 | Maximum step length (pixels) still treated as a line. Longer steps count as a beam jump and are not connected. Raise it if long fast lines look dotted; lower it if unwanted lines appear between separate objects. |
| `persist_k` | 8 / 0..15 | Phosphor afterglow. Each frame (~14 ms) the previous image is multiplied by K/16. 0 = none, 8 = 0.5 (~20 ms), 12 = 0.75 (~50 ms), 14 = 0.875 (~100 ms). Larger means less flicker but trails behind moving objects. Steady-state brightness is kept constant automatically. |
| `bloom_w` | 4 / 0..8 | CRT glow: each point also lights its 4 neighbours. 0 = off, 2–3 subtle, 6–8 strong. Costs render time (watch `rt` in the debug line). |
| `snap` | 0 / 0..1 | 1 = every point lights exactly one pixel (no sub-pixel weights). Sharper, steadier text, but less smooth lines. |

### 5. Beam speed

| Parameter | Default / range | What it does |
|---|---|---|
| `speed_comp` | 16 / 0..16 | Beam speed compensation: fast lines are dimmer (the same energy spread over a longer path), as on a real CRT. 0 = off, 16 = full physics (brightness per pixel ∝ 1/speed). |
| `speed_ref` | 2 / 1..6 | Speed (pixels per ADC sample) up to which brightness is not reduced. Raise it if ordinary lines became too dim; lower it for a stronger effect. For the effect to be visible, `max_jump` should be 10–14 so fast lines stay connected. |

### 6. Service

| Parameter | Default / range | What it does |
|---|---|---|
| `debug` | 1 / 0..1 | Shows a diagnostics line at the top of the screen: `ovr` = ring buffer overruns, `fifo` = ADC FIFO overflows, `n` = samples per frame, `rt` = render time (µs), `dt` = frame period (µs). |
| `palette` | 0 / 0..2 | Image colour: 0 = white, 1 = amber, 2 = green. Applied immediately. |
| `save to flash` | — | Writes all parameters to flash. |
| `reset all` | — | Restores defaults (run `save to flash` afterwards to keep them across reboots). |

## Building

The project lives in `Pico/DispHSTX/ScopetrexVGA` inside the DispHSTX repository and is built with the Pico SDK like the driver's other examples. A Pico 2 with 4 MB of flash is required (see `SAVE_FLASH_OFFS` in `main.cpp` if yours differs).

## Known limitations

- Some optimizations (notably `splat()` and keeping half of the ring on overrun) have not been verified on all scenes. Watch `ovr` and `dt` in the debug line.
- When the palette changes, the driver's internal palette is rewritten while video is running, so a brief flicker is possible at that moment.
