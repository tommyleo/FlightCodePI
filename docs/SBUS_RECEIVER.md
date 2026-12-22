# SBUS and ELRS receiver wiring

FlightCodePI reads standard inverted SBUS at 100 kbit/s or non-inverted
ELRS/CRSF at 420 kbit/s using PIO0. The firmware decodes 16 receiver channels
and rejects invalid or failsafe data.

Select UART1 (default) or UART2 in the Configurator. The table below shows
UART1; on UART2 use GP2 RX (physical pin 4) and GP3 TX (physical pin 5).
VTX must use the other port when enabled. See
[port assignment and swapping](hardware-connections.md#selectable-serial-ports).

## Connections

| Receiver connection | Raspberry Pi Pico 2 / Pico 2 W |
|---|---|
| SBUS or ELRS/CRSF signal | GP0, physical pin 1 |
| ELRS receiver RX (optional bind command return wire) | GP1, physical pin 2 |
| Ground | GND, physical pin 3 recommended |
| Receiver power | Supply required by the receiver; do not assume 3.3 V |

The receiver and Pico must share ground. Power the receiver according to its
own specification, normally from a regulated BEC output. Do not power a 5 V
receiver from the Pico 3V3(OUT) pin.

## Signal level and polarity

RP2350 GPIO inputs are 3.3 V logic and are not 5 V tolerant. Before connecting
the SBUS signal, verify its voltage with the receiver documentation or a meter.
Use a suitable level shifter if the receiver output can exceed 3.3 V.

For SBUS, connect the receiver's standard **inverted SBUS** output; inversion
is performed in software. For ELRS, connect the receiver's non-inverted CRSF
TX output. Connect GP1 (UART1) or GP3 (UART2) to receiver RX to enable the **Bind receiver** button
with ExpressLRS 3.4 or newer. Apply ELRS first, click the button while disarmed
and with motor testing/PID simulation stopped, then select Bind on the radio.
The message confirms transmission only; verify the receiver LED and channels.
CRSF telemetry is not implemented. The selected TX pin is driven only while sending the command.

## Channel assignment

| SBUS channel | FlightCodePI function |
|---:|---|
| CH1 | Throttle |
| CH2 | Roll |
| CH3 | Pitch |
| CH4 | Yaw |
| CH5 | Buzzer |
| CH6 | Arm/disarm switch |
| CH7-CH16 | Available to telemetry, currently unused for flight control |

Configure CH5 and CH6 so their high position reaches slightly above 2000 us.
The Configurator receiver page shows the measured channel values.

## Arming checks

FlightCodePI only arms when all of the following are true:

1. A valid SBUS signal is present and failsafe is inactive.
2. CH6 has been observed in its low position on a valid link since the last
   arm attempt and since the last signal loss.
3. Throttle is at or below 5%.
4. IMU calibration is complete.
5. The Configurator is disconnected, except during protected PID simulation.

## Signal loss failsafe

The link is lost after 100 ms without valid frames or when the receiver
reports failsafe. While armed, FlightCodePI first enters stage 1 for 0.9 s
(about 1 s after the last good frame): roll, pitch and yaw are centred and the
last valid throttle is held, so a short glitch does not drop the craft. If the
link returns with CH6 still high, flight continues. If it is still lost when
stage 1 expires, stage 2 disarms the motors. After a stage 2 disarm the craft
never re-arms by itself: lower and raise CH6 again to arm.

Configure receiver failsafe to lower throttle and CH6. Confirm the behavior in
the Configurator with all propellers removed.

## Quick verification

1. Remove every propeller and leave the flight battery disconnected.
2. Connect the receiver, Pico USB and common ground.
3. Open the Receiver page in the Configurator.
4. Confirm CH1-CH6 move in the expected direction and reach their endpoints.
5. Turn off the transmitter and verify that receiver signal is reported lost.
