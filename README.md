# EMG Assistive Switch

A muscle-controlled switch built on an STM32 Nucleo-F411RE running FreeRTOS. You squeeze your forearm, the board picks up the muscle signal (EMG), and it turns that into actions: switching a lamp on and off or moving a servo. The idea was a simple, low-cost switch for someone who can't easily press a normal button.

We built this as our final project for ECED 4402 (Real-Time Systems) at Dalhousie University, Fall 2026.

## What it does

- Reads surface EMG from two electrodes on the forearm through a homemade analog front end
- Calibrates to each user, measuring their resting level and a squeeze, then sets a threshold between them
- **Manual mode:** every squeeze toggles the lamp
- **Auto mode:** gesture control
  - Short squeeze toggles the lamp
  - Long squeeze starts or stops the servo sweep
  - Double squeeze turns everything off
- **Emergency stop:** the blue button on the board turns all outputs off straight from the interrupt
- **Fault detection:** a saturated input or an e-stop locks the outputs off until the user resets
- Prints status, test lines and per-task CPU and stack usage over a serial terminal

## Hardware

| Part | Notes |
|---|---|
| STM32 Nucleo-F411RE | Main board |
| LT1167 instrumentation amp | First stage, gain of about 98 (RG = 510 Ω) |
| TL081 op-amp | Second stage, gain of 11, plus filtering |
| Passive RC high-pass | About 20 Hz, removes drift and motion noise |
| 1N4148 diodes | Clamp the ADC input to 0 to 3.3 V |
| 2 × 9 V batteries | Power the front end, so the user is never connected to mains |
| MG90S servo | The "moving device" |
| LED + 330 Ω resistor | The "lamp" |
| Surface electrodes | Two on the forearm muscle, reference on the elbow |

The total gain is about 1080, so a 1 mV squeeze shows up as roughly ±1 V around the 1.65 V bias at the ADC.

### Pin map

| Signal | Pin |
|---|---|
| EMG input | PA0 (A0), ADC1 channel 0 |
| Servo PWM | PA6 (D12), TIM3 CH1, 50 Hz |
| Lamp LED | PB10 (D6) |
| Emergency stop | PC13 (blue button B1), EXTI |
| Timing probe (for scope) | PB5 (D4) |
| Status LED | PA5 (LD2) |
| Serial | USART2 through the ST-Link USB, 115200 baud |

If the board resets when the servo moves, power the servo from its own 5 V supply and connect only the grounds.

## Software

The firmware is in `app.c` and runs six FreeRTOS tasks:

| Task | Job |
|---|---|
| Safety | Watches for faults and the e-stop, and has the final say on outputs |
| Filter | Notch filter for 60 Hz hum, rectifies, computes the RMS envelope |
| Classifier | Turns the envelope into short, long and double squeezes |
| Actuator | Drives the LED and servo |
| Supervisor | Handles modes, calibration and serial commands |
| Diagnostics | Prints status and run-time stats |

Sampling is done in hardware. TIM2 triggers the ADC at 1 kHz, and DMA fills a 64-sample circular buffer. Every 32 samples (32 ms), the DMA interrupt wakes the Filter task. The servo pulse width runs from 1000 to 2000 µs in 50 µs steps.

The e-stop turns the outputs off inside the interrupt itself, without waiting for a task to run. We measured it on the scope at about **75 µs** from button press to outputs off. Our target was 100 µs or less.

## Getting started

1. Clone the repo and open the project in **STM32CubeIDE** (File → Import → Existing Projects into Workspace).
2. Build and flash it to the Nucleo.
3. Open PuTTY (or any serial terminal) on the board's COM port at **115200 baud**.
4. Put the electrodes on, then type the commands below.

### Serial commands

| Key | What it does |
|---|---|
| `c` | Calibrate: relax for 3 s, then squeeze for 3 s |
| `m` | Manual mode |
| `a` | Auto (gesture) mode |
| `i` | Idle |
| `d` | Diagnostics: CPU % and stack per task |
| `r` | Reset after a fault (release the e-stop first) |
| `h` | Help |

Manual and auto mode are refused until you've calibrated, or while there's an active fault.

## Testing

We checked each requirement against a verification table (in `docs/`). The e-stop latency, gestures, calibration, saturation fault, fault lockout, command rejection, steady 1 kHz sampling and CPU headroom all passed. The flat-signal (electrode off) fault test wasn't run before the deadline.

## Things we'd do differently

- Get a PCB made for the front end. The breadboard version picks up a lot of noise when you move the wires
- Add proper debounce to the e-stop button
- Check latency for e-stop over multiple presses to keep on track with device safety
- Run the flat-signal test and tune its timing

## Team

- Hemang Arora
- Apaar Nagi

## Disclaimer

This is a student project and not a medical device. Don't use it on anyone with a pacemaker or other implanted device, and only run the front end from batteries.
