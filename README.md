<!-- kicad_template/README.md -->

# STM32-Based SDR Rated for 0.5MHz to 30MHz

This repository contains all KiCad files relating to my STM-32 SDR project.

The board is 4 layers, and 120mm by 60mm. The current version is v1.0, finished 11/16/2026.

The idea of the project is to make an SDR that can demodulate RF from 0.5MHz to 30MHz, which includes AM broadcasts, some ameteur radio bands, and some digital broadcast signals. For the table I am going to have the project in a 3d printed case for the attendees to see, a poster/display board explaining the key points of it, and my laptop for showing the waterfall/spectrum graph received from it.

See renders from KiCad below.

<img src="img/rev1-render.png" max-width="400px">

<img src="img/rev1-layers.png" max-width=400>

The case was 3D printed using a Bambu P1S. It features an SMA antenna connector, a TFT screen, an embedded speaker, a headphone jack, USB-C port, and a volume knob. It was designed in OnShape, see it below:

<img src="img/case-top.png" max-width=400>

<img src="img/case-iso.png" max-width=400>

The case has a nice handheld form factor of 125mm x 63mm (4.92" x 2.48") and has three user inputs.

It has two buttons labelled "A" and "B", and it has an EC11 Rotary Encoder that also acts as a push button. So, technically 4.
