# Industrial Actuator Control and Test Platform

**V1.0 | Closed-loop positioning, PLC integration and condition monitoring**

The platform controls a 12 V geared DC motor with quadrature encoder feedback. An STM32 NUCLEO-F446RE executes the position loop and manages command arbitration between a CLICK PLUS PLC and a Python desktop HMI. Both interfaces use the same motion routine. The PLC exchanges commands and feedback over Modbus TCP, while the HMI records motion events and sensor data over USB serial.

## Integrated positioning test

The test comprised two consecutive moves with a transfer of control between them. The HMI commanded a position of 500 counts in LOCAL mode. After the shaft settled at 512 counts, control transferred through LOCKED to REMOTE. The PLC then commanded a return to the original encoder count. The STM32 reported `TARGET REACHED` and zero PWM output at the end of both moves.

| Command source | Start | Target | PWM cut at | Settled at | Error | Drive time | Avg. RPM |
|---|---:|---:|---:|---:|---:|---:|---:|
| HMI over USB | 0 | 500 | 467 | 512 | −12 | 357 ms | +28.06 |
| PLC over Ethernet | 512 | 0 | 34 | −9 | +9 | 357 ms | −28.72 |

Positions are encoder counts. Error is target minus settled position. Drive time ends when the firmware cuts PWM. RPM is an estimate over that powered interval.

| Local move from the HMI | Return move from the PLC |
|---|---|
| ![Local move ending at 512 counts](images/local.png) | ![Remote move ending at minus 9 counts](images/remote.png) |

The **Target Position** field follows the active command source. In the REMOTE capture, the disabled local input retains its previous value of 500 while the active PLC target is 0.

[Event log](docs/bench/events.txt) · [CSV sample](docs/bench/telemetry.csv) · [CLICK ladder diagram](docs/bench/click-13-rungs.pdf)

## System architecture

[Architecture diagram (PNG)](images/architecture.png)

```mermaid
flowchart TD
    H["macOS HMI · Python and PySide6"] <-->|USB serial · 115200 baud| S["STM32 NUCLEO-F446RE"]
    P["CLICK PLUS C2-01CPU"] <-->|Modbus TCP| W["WIZ550IO · W5500"]
    W <-->|SPI1| S
    T["DS18B20 temperature"] -->|1-Wire| S
    A["ADXL345 vibration"] -->|I2C| S
    S -->|TIM3 PWM and direction| D["DFR0601 motor driver"]
    V["12 V supply and cutoff"] --> D
    D --> M["Geared DC motor"]
    M --> E["Quadrature encoder"]
    E -->|TIM4| S
```

The PLC connects directly to the WIZ550IO module over Ethernet. The HMI maintains a separate serial session with the STM32, allowing it to display PLC-initiated motion without acting as a Modbus gateway.

### Hardware and firmware interfaces

| Interface | Configuration | Function |
|---|---|---|
| TIM3 CH1 | 20 kHz PWM, prescaler 83, auto-reload 49 | Drive magnitude at the DFR0601 input |
| GPIO PA8 and PA9 | Complementary direction commands during motion | Motor rotation direction |
| TIM4 | Quadrature encoder mode, 16-bit counter | Position and signed count displacement |
| TIM2 | 10 ms update interrupt | Motor runtime supervision |
| TIM5 | Microsecond time base | DS18B20 1-Wire timing |
| I²C1 | ADXL345 at 0x53 | Three-axis acceleration |
| SPI1 | WIZ550IO module | W5500 register access and socket traffic |
| USART2 | 115200 baud via USB serial | Operator commands, telemetry and event records |

The embedded application uses STM32 HAL and was developed in STM32CubeIDE. The main loop services sensors, network traffic and motion requests. Interrupt handlers receive serial commands and supervise motor runtime. During a move, the position loop continues servicing the Modbus socket.

## Control authority

[Control diagram (PNG)](images/modes.png)

The STM32 initializes in `LOCKED`. A change between control sources requires a return to this state. The firmware rejects direct transfers between LOCAL and REMOTE and blocks mode selection while a move is active or queued.

```mermaid
stateDiagram-v2
    [*] --> LOCKED
    LOCKED --> LOCAL : LOCAL accepted
    LOCAL --> LOCKED : LOCK
    LOCKED --> REMOTE : REMOTE accepted
    REMOTE --> LOCKED : LOCK
    LOCKED : MOVE blocked
    LOCAL : USB MOVE enabled
    REMOTE : PLC MOVE enabled
```

### Mode transition checks

On receipt of a LOCAL or REMOTE request, the firmware records the encoder count and the request time. The HMI displays `PENDING` while the STM32 evaluates the following conditions.

- The motor interface, sensors, encoder and serial receiver are ready.
- No motion request or Modbus transaction associated with a move is pending.
- The current encoder count matches the value captured at the start of the transition.

The STM32 grants control after a minimum interval of 300 ms. A failed check cancels the request. A LOCK command can also cancel a pending selection.

| Integration test | Observed response |
|---|---|
| Serial MOVE in REMOTE | Firmware returned `UART MOVE DENIED` and retained REMOTE mode |
| PLC MOVE in LOCAL | Modbus exception 6, with the acknowledged sequence unchanged |
| Direct REMOTE to LOCAL request | Firmware returned `MODE DENIED` |
| HMI selection of REMOTE through LOCKED | Event log recorded `LOCKED → PENDING → REMOTE` |

MOVE authorization depends on the selected source. Both communication interfaces support software STOP requests.

## Closed-loop position control

### Drive command and termination criteria

The position error is the signed difference between the requested position and the TIM4 encoder count. Its initial sign determines the direction outputs. The controller updates the PWM compare value as the absolute error decreases.

For errors of at least 100 counts, the firmware multiplies the absolute error by 0.01, truncates the result to an integer and clamps it to the range 8–10. Below 100 counts, the compare value drops to 6. With a 50-tick PWM period, compare values of 6, 8 and 10 correspond to duty cycles of 12%, 16% and 20%.

The foreground loop checks elapsed time on each iteration. The TIM2 interrupt also clears motor output when elapsed time reaches 500 ms or the interrupt count advances by 50 ticks.

| Firmware check | Setting |
|---|---|
| Maximum requested change | 1,000 counts per move |
| Maximum powered interval | 500 ms |
| Progress check | At least 4 additional counts of forward progress within 200 ms |
| Direction check | Stop if the shaft moves more than 20 counts behind the starting position in the wrong direction |
| Final position tolerance | ±20 counts after settling |

### Coast compensation

The controller distinguishes the position at PWM cutoff from the final position after mechanical settling. For an initial displacement greater than 80 counts, it removes drive when the remaining distance falls to 40 counts or the shaft crosses the target. Shorter moves use a 20-count threshold. A request already within ±20 counts completes without energizing the motor.

After cutoff, the controller waits 200 ms before reading the final position. This separates the displacement under power from the additional travel due to inertia.

| Segment | Local move | PLC return |
|---|---:|---:|
| Displacement under power | +467 | −478 |
| Remaining error at cutoff | +33 | −34 |
| Travel after cutoff | +45 | −43 |
| Final error | −12 | +9 |

The two measured coast distances explain the choice of a 40-count cutoff threshold for longer moves. The threshold applies to the remaining error sampled by the controller. The encoder may advance several counts between successive checks.

### Encoder speed estimation

The firmware calculates signed rotational speed from the change in encoder count and the measured sampling interval. It compensates for 16-bit counter rollover and uses an estimated **2,797 counts per revolution**.

```math
\mathrm{RPM} = \frac{60{,}000 \, \Delta N}{2797 \, \Delta t_{\mathrm{ms}}}
```

**Window RPM** represents the latest measurement interval. **Last Move RPM** uses the encoder value latched at PWM cutoff, excluding the subsequent coast interval. For the return move, the powered displacement was −478 counts over 357 ms, giving −28.72 RPM. The final encoder position includes another −43 counts of coast.

## Temperature and vibration monitoring

### DS18B20 temperature acquisition

The STM32 issues a conversion request over 1-Wire and reads the nine-byte scratchpad. It computes the CRC over the first eight bytes and compares the result with the ninth byte before accepting the measurement. The firmware reports a failed conversion or invalid reading as `Temperature:INVALID`. The bench displayed `SENSOR ERROR` during a failed acquisition and returned to `TEST READY` once valid measurements resumed.

### ADXL345 vibration processing

The initialization routine verifies the device ID (`0xE5`) and configures a ±2 g range at 100 Hz. Each measurement uses 50 data-ready samples. The firmware converts the signed axis readings to g using 0.0039 g per count, calculates the acceleration magnitude and subtracts the nominal 1 g gravity component. The reported vibration value is the RMS of this deviation.

```math
a_{\mathrm{RMS}} = \sqrt{\frac{1}{50}\sum_{i=1}^{50}
\left(\sqrt{a_{x,i}^2+a_{y,i}^2+a_{z,i}^2}-1\right)^2}
```

An I²C error or a one-second acquisition timeout invalidates the measurement. The motion readiness check requires finite sensor values, a temperature from −55 °C to below 80 °C and RMS vibration from 0 to below 1 g. These values are firmware configuration thresholds for the bench.

## CLICK PLC and Modbus TCP

The CLICK PLUS is the Modbus TCP client at `192.168.1.60`. The STM32 serves unit `1` at `192.168.1.50:502` through the W5500. Both use a `255.255.255.0` subnet mask.

### Ethernet initialization and diagnostics

Interface checks covered the W5500 version register (`0x04`), static address readback, PHY link status and four successful ICMP echo replies from macOS. Socket 0 provides a diagnostic TCP service on port 5000 for `PING`, `STATUS` and `RPM`. Socket 1 handles Modbus TCP on port 502.

During commissioning, blocking sensor reads delayed Modbus responses despite an active Ethernet link. Separate checks of the PHY, socket state and protocol response isolated the delay to application processing. The firmware services the Modbus connection during remote motion and the subsequent settling interval.

### CLICK ladder logic

The [13-rung CLICK export](docs/bench/click-13-rungs.pdf) contains the cyclic receive instruction, the operator-triggered send instruction, heartbeat supervision and a separate STOP request latch.

| Rungs | What the PLC does |
|---|---|
| 1 | On the one-second clock edge, FC03 reads 15 holding registers starting at 400002 into DS4–DS18. C120, C121 and C122 indicate receiving, success and error. DS120 holds the exception code. |
| 2 | C130 requests an FC16 write when C52 is on and C120 and C131 are off. The PLC sends DS20–DS22 to 400011–400013. C131, C132 and C133 indicate sending, success and error. DS130 holds the exception code. |
| 3–9 | Compare heartbeat DS6 with DS31, save changes and set C68 after the first change. Three seconds without a change sets C59 and clears communication OK (C52). |
| 10–13 | C110 sets a pending flag, C111. C113 clears the request and then resets itself. Rung 2 uses C130 as its FC16 trigger. |

The PLC compares each received heartbeat with its previous value. A change sets C67, updates DS31 and resets the three-second on-delay timer. C68 records that at least one change has occurred since startup. C52 requires C68 to be set and C59 to be clear. This provides an application-level communication check in addition to the W5500 physical link indication.

The receive and send instructions store exception codes in DS120 and DS130 respectively. Keeping these registers separate from DS4–DS18 resolved an address conflict that had overwritten the temperature reading during initial testing.

### Register map

CLICK uses Modbus 984 addressing. Address `400001` corresponds to protocol offset `0`. The read block starts at offset `1`, and the command write starts at offset `10`.

| Holding register | CLICK readback | Meaning |
|---|---|---|
| 400001 | Outside the poll block | FC06 scratch register, tested with 123 |
| 400002 | DS4 | Temperature in hundredths of a degree Celsius |
| 400003 | DS5 | RMS vibration in thousandths of g |
| 400004 | DS6 | Heartbeat counter, incremented once per second |
| 400005 | DS7 | Signed encoder position |
| 400006 | DS8 | Signed window RPM × 100 |
| 400007–400008 | DS9–DS10 | Commanded position and signed position error |
| 400009 | DS11 | System status |
| 400010 | DS12 | Signed average RPM of the last move × 100 |
| 400011–400013 | DS13–DS15 | Last accepted command, target and sequence |
| 400014 | DS16 | Acknowledged sequence |
| 400015 | DS17 | Remote motion status |
| 400016 | DS18 | Encoder, RPM, move, readiness and fault flags |

For example, `DS4 = 2288` means 22.88 °C and `DS12 = -2875` means −28.75 RPM. Unavailable signed measurements use `0x8000`, which CLICK displays as −32768. Invalid vibration uses `0xFFFF`.

### Command sequencing and acknowledgment

[Return move diagram (PNG)](images/return.png)

The PLC stages the complete command in DS20–DS22. A momentary C130 request initiates one FC16 transaction when the communication and transfer conditions are satisfied.

| Source | Destination | Encoding |
|---|---|---|
| DS20 | 400011 | 0 = idle, 1 = MOVE, 2 = STOP |
| DS21 | 400012 | Target position, 0–1,000 counts |
| DS22 | 400013 | Next sequence number, calculated as the previous ACK plus one modulo 65,536 |

The STM32 validates the command, target and sequence before accepting a request. An exact repeat of the last accepted three-word payload returns a successful response without starting another move. Reusing the same sequence with a different payload, or skipping a sequence, returns exception 3. A MOVE received while the controller is busy or lacks remote authorization returns exception 6 without advancing the ACK.

The following exchange corresponds to the recorded PLC return move.

```mermaid
sequenceDiagram
    participant P as CLICK PLC
    participant S as STM32 via W5500
    participant H as USB HMI
    P->>S: FC16 MOVE, target 0, sequence 2
    S-->>P: FC16 write response
    S-->>H: MOVE START at 512
    S->>S: Cut PWM at 34 and settle at -9
    S-->>H: MOVE END, error +9, PWM 0
    S-->>H: MODBUS MOVE RESULT, ACK 2, status 2
    P->>S: Next FC03 poll
    S-->>P: Position, ACK and motion status
```

The PLC exposes three distinct stages of the transaction. C132 indicates a successful Modbus write, DS16 identifies the accepted sequence and DS17 reports the motion result. The 357 ms return move completed within one nominal PLC polling interval. The event log preserves the intermediate motion events even when consecutive polls omit the busy state.

| DS17 | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| State | Idle | Busy | Reached | Stopped | Fault | Outside tolerance | Rejected |

### Diagnostic flags

Register 400016 (DS18) combines the following flags. For example, the recorded value 95 (`0x005F`) has bits 0–4 and 6 set.

| Bit | Meaning | Bit | Meaning |
|---|---|---|---|
| 0 | Encoder available | 4 | Motion armed |
| 1 | Window RPM valid | 5 | No-motion condition or motion fault |
| 2 | Last move RPM valid | 6 | Constant set bit in this firmware revision |
| 3 | Motion result initialized | 7 | Modbus motion request in progress |

## Desktop HMI

The macOS application uses Python, PySide6 and pyserial. It reads controller state, position and RPM frames over USART2 at 115200 baud. The W5500 link indication comes from STM32 telemetry. The PLC independently evaluates communication health through its heartbeat timer.

### Application startup

From the directory containing `Actuator_HMI.py`, install the dependencies and launch the default read-only session.

```bash
python3 -m pip install PySide6 pyserial
python3 Actuator_HMI.py
```

The tested serial device was `/dev/cu.usbmodem103`. Close any terminal session using the port before connecting. Command controls require an explicit launch option.

```bash
python3 Actuator_HMI.py --control
```

### Operator controls and diagnostics

- **Overview** displays the command source, firmware state, target and actual position, signed error, drive time, vibration, temperature and both speed estimates. The trend chart retains 120 seconds of position history.
- **Local positioning** requires fresh telemetry, a confirmed LOCAL state, an idle controller and single-move authorization. Selecting **Enable one move** locks the target field. The HMI checks the requested displacement against the 1,000-count limit.
- **Command confirmation** uses a six-second timeout. An unconfirmed request produces a diagnostic entry without automatic retransmission. The recorded session includes a LOCK timeout followed by a separately confirmed request.
- **Connection monitoring** uses a four-second telemetry freshness threshold. On USB removal, the HMI cleared the live readings, displayed UNKNOWN for control authority and disabled command entry.

### Data acquisition and export

| Record | Contents | Recorded example |
|---|---|---|
| [TXT event log](docs/bench/events.txt) | Timestamped command transmission, mode transitions, drive events, position results, Modbus acknowledgment and serial connection changes | Local and remote moves, followed by USB removal and reconnection |
| [CSV telemetry](docs/bench/telemetry.csv) | Timestamp, mode, target, position, error, drive time, temperature, vibration, status, window RPM, window duration, last move RPM and Ethernet link | Six stationary samples in LOCKED mode, 13 columns |

The CSV sample spans 11.752 seconds, with a mean interval of 2.350 seconds. Temperature remained at 22.62 °C, RMS vibration ranged from 0.036 to 0.037 g and window speed remained at zero. The event log supplies the cutoff and settling measurements for individual moves.

## Bench test results

### Positioning trials

The following measurements group the trials by command source and test sequence. All positions and signed errors are expressed in encoder counts.

| Test | Target | Final position | Error |
|---|---:|---:|---:|
| Initial positioning | 0 | −2 | +2 |
| Initial positioning | 100 | 108 | −8 |
| Initial positioning | 200 | 210 | −10 |
| PLC forward move | 500 | 504 | −4 |
| PLC return | 0 | −9 | +9 |
| Integrated test, HMI forward move | 500 | 512 | −12 |
| Integrated test, PLC return | 0 | −9 | +9 |

A separate six-move sequence alternated between 0 and 200 counts. The settled readings were −14, 213, −14, 213, −14 and 213. The maximum absolute error in that sequence was **14 counts**.

### Command and communication tests

| Test | Recorded result |
|---|---|
| PLC STOP with the motor stationary | DS16 acknowledged sequence 1 and DS17 reported 3 (stopped) |
| HMI STOP with the motor stationary | The serial event log recorded operator-issued `TX STOP` messages |
| PLC return after transfer of control | STM32 reported `ACK=2 Status=2 Position=-9 PWM=0` |
| USB removal with motor power disconnected | The HMI logged a device error and loss of fresh telemetry at 14:53:59 |
| USB reconnection | At 14:55:02 the serial port reopened, the controller reported LOCKED and live telemetry resumed |
