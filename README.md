<!-- kicad_template/README.md -->

# STM32-Based SDR Rated for 0.5MHz to 30MHz

This repository contains all KiCad files relating to my STM-32 SDR project. Read more about it and my other projects at [my website](https://loganfick.com/projects/sdr)

The board is 4 layers, and 120mm by 60mm. The current version is v1.0, finished 11/16/2026.

The idea of the project is to make an SDR that can demodulate RF from 0.5MHz to 30MHz, which includes AM broadcasts, some ameteur radio bands, and some digital broadcast signals. For the table I am going to have the project in a 3d printed case for the attendees to see, a poster/display board explaining the key points of it, and my laptop for showing the waterfall/spectrum graph received from it.

See renders from KiCad below.

<img src="img/kicad-render.png" width=500>

The case was 3D printed using a Bambu P1S. It features an SMA antenna connector, a TFT screen, an embedded speaker, a headphone jack, USB-C port, and a volume knob. It was designed in OnShape, see it below:

<img src="img/case-iso.png" width=500>

The case has a nice handheld form factor of 125mm x 63mm (4.92" x 2.48") and has three user inputs.

It has two buttons labelled "A" and "B", and it has an EC11 Rotary Encoder that also acts as a push button. So, technically 4.

## USB interface

Over USB-C the board shows up as a CDC virtual COM port (`/dev/ttyACM0` on Linux). The baud rate setting is ignored.

### I/Q stream (board → host)

The board streams continuously: interleaved little-endian signed 16-bit `I, Q, I, Q, ...` at **100 kS/s** (400 kB/s), covering ±50 kHz around the LO. I and Q are swapped in hardware, so the host should conjugate (use `I - jQ`) to get the spectrum the right way around. The GNU Radio source block does this.

### Tuning commands (host → board)

ASCII, one command per line (CR or LF ends it):

| Command | Meaning | Example |
|---|---|---|
| `F<hz>` | **Listen frequency.** This is what the speaker plays and the screen shows. The LO goes 7 kHz below it. | `F7074000` → listen at 7.074 MHz, I/Q stream centered at 7.067 MHz |
| `L<hz>` | **LO / stream center frequency.** The I/Q stream is centered exactly at `<hz>`, which is what generic SDR software expects. The board listens at `<hz>` + 7 kHz. | `L7074000` → I/Q stream centered at 7.074 MHz, listen at 7.081 MHz |

`L<hz>` is the same as `F<hz + 7000>`. The listen frequency is clamped to 0.5–30 MHz, so `L` accepts 493 000–29 993 000.

### Why the 7 kHz offset

The radio is a zero-IF (direct conversion) receiver: whatever is at the LO frequency lands at 0 Hz in the I/Q stream. 0 Hz is also where the DC offset, LO leakage and 1/f noise end up, so the firmware uses **offset tuning**. With `F`, the LO is set `IF_OFFSET` = 7 kHz below the wanted station, so the station appears at **+7 kHz** in the I/Q stream. The on-board DSP (and the GNU Radio flowgraph's `xlate` block) then shifts it down by 7 kHz before demodulating.

When you read the raw stream after an `F<hz>` command, the station is at **+7 kHz**, not at 0 Hz. Use `L<hz>` if you want the stream centered on a specific frequency. `IF_OFFSET` is defined in `code/stm_sdr/Core/Inc/audio.h` and has to match `if_offset` in the GNU Radio flowgraph.
