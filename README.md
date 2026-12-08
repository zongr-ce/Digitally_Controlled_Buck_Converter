# Digitally Controlled Buck Converter

A synchronous buck converter (12 V in, 1.8–10 V out, 3 A) on a board I designed, controlled by an STM32G431 running a PID loop.

- TIM1 makes a 200 kHz PWM that drives an IR2104 half-bridge driver and two N-channel MOSFETs.
- The ADC reads Vout through a divider and the load current through an INA180A2 on a 20 mΩ shunt.
- The PID loop runs at 10 kHz, with soft start and an over-current trip.
- UART commands: `V=<volts>`, `P=`, `I=`, `D=`, `STATUS`, `START`, `STOP`. An SSD1306 OLED shows Vout and Iout.

Bench test (open loop, after replacing both MOSFETs with IRLZ34NS):

- 88–90% efficient into 3 Ω at 60–80% duty (up to 2.56 A).
- 5.05 A into 0.68 Ω at 50% duty, 80% efficient.

Folders:

- `DC-DC-Buck-Converter`: Altium schematic, PCB, part libraries and Gerbers
- `Firmware`: STM32CubeIDE project (bare-metal C) for the Nucleo-G431KB
- `Simulation`: LTspice model of the power stage
- `new_mosfet_bench_test`: oscilloscope captures (PNG and CSV) and the test workbook
