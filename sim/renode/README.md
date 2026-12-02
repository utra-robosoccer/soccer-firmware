# Firmware emulator (Renode)

Runs the production master and slave firmware in [Renode](https://renode.io), with emulated
RobStride motors on each slave's CAN bus. You get the robot's real host link without any
hardware: drive it by hand (`jetson.py`), check it automatically (`test_sim.py`), or point a host
program such as `host/apps/run_policy.py` at it (`robosim.py serve`).

> **Behaviour, never timing.** Renode time is virtual: the emulated robot runs 5–8x slower than
> wall time and nothing in it is cycle-accurate. Use it for protocol, state machines, counters and
> fault reactions. Do not use it for latency, deadlines or jitter. ADR-007 says the same of any
> simulation.

## Quick start (Linux / WSL)

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi make python3-yaml
# Renode 1.17+, portable build in ~/tools/renode (or set RENODE=/path/to/renode)

cd sim/renode
python3 robosim.py build --setup 1s_5m   # master.elf + one slaveN.elf per slave, ~30 s
python3 jetson.py --setup 1s_5m          # be the Jetson by hand: boot, cmd ENABLE, step, motor ...
python3 test_sim.py --setup 1s_5m        # scenario tests (every built setup if --setup is omitted)
python3 robosim.py serve --setup 1s_5m   # run free; host link on /tmp/robosoccer-master
```

`--setup` picks `configs/<setup>/`, the same switch the firmware build uses. Without it,
`$SOCCER_SETUP` applies, then `configs/active`. The setup decides how many slaves there are and
which motors sit on each bus, so the emulated robot always matches the firmware it runs.

## Renode in two minutes

Renode emulates whole boards. It runs an unmodified ELF on an emulated CPU, with models of the
chip's peripherals. Four kinds of file are involved:

| File | What it is | Here |
|---|---|---|
| `.repl` | **Platform description**: which peripherals sit at which addresses and how they connect. One per board. | `platforms/master.repl`, `platforms/slave.repl` (stock STM32F4 with the clocks fixed); generated `run/<setup>/*.repl` add the motors and the SPI wiring |
| `.resc` | **Script**: monitor commands that build the emulation. It creates machines, loads a `.repl` and an `.elf` into each, and connects the buses. | generated `run/<setup>/robot.resc` |
| `.elf` | **Firmware**, exactly what you would flash | `build/<setup>/master.elf`, `slave0.elf`, ... |
| `.cs` | **Custom peripheral** models in C#, compiled by Renode when a script `include`s them | `peripherals/*.cs` |

The **monitor** is Renode's command line. A `.resc` is just a list of monitor commands.
`robosim.py` drives the monitor over a socket. **Virtual time** advances only on `start` (free
run) or `emulation RunFor "00:00:00.005"` (exactly 5 ms, then pause). That is why `jetson.py`
can freeze the robot between your commands.

You can do everything `robosim.py` does by hand:

```bash
python3 robosim.py resc --setup 1s_5m           # writes run/1s_5m/robot.resc (+ .repl files)
~/tools/renode/renode run/1s_5m/robot.resc      # opens the monitor with the robot loaded
(master) start                                  # or: emulation RunFor "00:00:04"
(master) mach set "slave0"
(slave0) sysbus.motor1 Status                   # an emulated motor's ground truth
```

How the files fit together:

```mermaid
flowchart LR
    cfg["configs/{setup}/*.yaml<br/>(slaves, motors, models)"] --> robosim["robosim.py"]
    gen["scripts/gen_motor_config.py<br/>(motor_user_config.h per slave,<br/>master_config.h)"] --> make
    robosim -- "build" --> gen
    robosim -- "build" --> make["Makefile<br/>(arm-none-eabi-gcc -O2)"]
    make --> elf["build/{setup}/<br/>master.elf, slaveN.elf"]
    robosim -- "resc / start" --> resc["run/{setup}/robot.resc"]
    robosim --> mrepl["run/{setup}/master.repl<br/>+ SPI bridge wiring"]
    robosim --> srepl["run/{setup}/slaveN.repl<br/>+ motors"]
    mrepl -- "using" --> pm["platforms/master.repl"]
    srepl -- "using" --> ps["platforms/slave.repl"]
    resc -- "LoadPlatformDescription" --> mrepl & srepl
    resc -- "LoadELF" --> elf
    resc -- "include" --> cs["peripherals/*.cs"]
```

## The emulated robot

One Renode **machine** per MCU, wired the way the real boards are:

```mermaid
flowchart LR
    subgraph host["host side (Python, outside Renode)"]
        J["jetson.py / test_sim.py"]
        S["a host program<br/>(opens /tmp/robosoccer-master)"]
    end
    subgraph renode["Renode"]
        HL["HostLink.cs<br/>(byte buffer, stepped)"]
        TCP["socket terminal<br/>(TCP, free-running)"]
        subgraph M["machine 'master' (STM32F446, 72 MHz)"]
            U2["USART2<br/>(USB CDC on the robot)"]
            FW1["master.elf"]
            SPI1["SPI1 + CS on PC9..PC6"]
        end
        BR["SpiSlaveBridge.cs<br/>(the SPI wire + slave DMA)"]
        subgraph S0["machine 'slave0' (STM32F446, 84 MHz)"]
            FW2["slave0.elf"]
            CAN0["CAN1"]
        end
        subgraph S1["machine 'slave1' (if the setup has it)"]
            FW3["slave1.elf"]
            CAN1["CAN1"]
        end
        HUB0(("CAN hub<br/>can_slave0"))
        HUB1(("CAN hub<br/>can_slave1"))
        MOT0["RobStrideMotor.cs x N<br/>(RS00/02/03/05/06)"]
        MOT1["RobStrideMotor.cs x N"]
    end
    J --> HL --> U2
    S -- "pty relay<br/>robosim.py serve" --> TCP --> U2
    U2 --- FW1 --- SPI1 --> BR
    BR --> FW2
    BR --> FW3
    FW2 --- CAN0 --- HUB0 --- MOT0
    FW3 --- CAN1 --- HUB1 --- MOT1
```

### What is real and what is substituted

Everything under `firmware/*/Core` and the ST HAL is compiled unmodified, with the CubeIDE Debug
flags (`-O2 -g3 -fno-strict-aliasing`). That includes `usb_link.c` (rings, frame scanner),
`master_app.c` (host mailbox, host-death watchdog, robot state), `spi_link.c`, `slave_spi.c`
(ping-pong buffers, TIM3 late-arm, resync, the dead-link backstop), `can_link.c` / `can_rx.c`,
the motor runtime with its boot checks (CAN-id sweep, `zero_sta`, firmware version) and slave
reset, the state machines and `protocol_wire.h`. The slave's µs clock is the stock 32-bit TIM2.
Renode cannot model four things, so they are substituted:

| Seam | Why | Substitute | Not exercised |
|---|---|---|---|
| Master USB CDC | Renode has no USB device model | `shim/master_host_uart.c` replaces the ST USB stack and `usbd_cdc_if.c`, carrying the same bytes on USART2, unpaced (a frame lands at once) | USB enumeration, 64-byte packets, ZLPs, endpoint timing |
| Slave SPI DMA | Renode's STM32 SPI is master-only and no peripheral DMA is wired | `shim/slave_spi_dma.c` replaces only `HAL_SPI_TransmitReceive_DMA` / `HAL_SPI_Abort_IT`; `peripherals/SpiSlaveBridge.cs` plays the wire and keeps the RX stream's NDTR | Byte-level SPI timing, overrun/underrun |
| Slave DWT cycle counter | The stock platform has none | `peripherals/CortexMDwt.cs` (CYCCNT from virtual time) | – |
| Motors | They are not MCUs | `peripherals/RobStrideMotor.cs`, at protocol level | Electrical, thermal and gearbox behaviour |

One part is simply absent: the master's BMI088 IMU on I2C1. Renode 1.17 has no model of it, so
`BMI088_Init` fails at boot, every telemetry frame carries `imu.flags = 0` (no `INIT_OK`), and
`ImuService_Poll` returns at once. The IMU data path and the blocking 400 kHz read are not exercised.

### One SPI exchange through the bridge

The slave's SPI is DMA-driven. It *arms* a transfer (TX and RX buffers) and the master's clock
moves the bytes. The shim records the armed buffers in plain globals, and the bridge reads and
writes them in slave RAM:

```mermaid
sequenceDiagram
    participant MF as master.elf (spi_link.c)
    participant BR as SpiSlaveBridge
    participant SR as slave RAM (shim globals)
    participant SF as slave0.elf (slave_spi.c)
    SF->>SR: HAL_SPI_TransmitReceive_DMA(tx, rx, 138)<br/>shim stores tx/rx/len, NDTR = 138, armed = 1
    MF->>BR: CS0 low (PC9)
    BR->>SR: armed? copy the 138-byte TX buffer
    BR-->>SF: NSS (PA4) low
    loop 138 bytes
        MF->>BR: Transmit(byte)
        BR-->>MF: next byte of the slave's TX buffer
    end
    MF->>BR: CS0 high
    BR->>SR: write the master's bytes into the RX buffer, NDTR = 0
    BR-->>SF: NSS high, pulse SPI3_IRQn
    SF->>SF: SPI3_IRQHandler -> real HAL_SPI_TxRxCpltCallback<br/>(swap buffers, start TIM3 late-arm)
```

The bridge keeps four real-hardware properties. The reply is whatever the slave armed *before*
the exchange started. A short exchange leaves the slave's DMA part-way, and the next one carries
on from there, which is the case the firmware's resync handles. The RX stream's NDTR register
counts the bytes still to come (the length when armed, 0 after a full exchange), which the slave's
dead-link backstop reads. An exchange to an unarmed slave returns zeros. All slave-side effects
are posted into the slave machine at the master's timestamp.

## The motor model (`peripherals/RobStrideMotor.cs`)

The model covers the five models the robot uses. Ranges come from each vendor manual (§4.1.2 /
§4.4); peak torque and inertia from the RS spec sheet
([RobStride/Product_Information](https://github.com/RobStride/Product_Information)). The
protocol is identical across them.

| Model | velocity | torque | Kp | Kd | peak torque | output inertia |
|---|---|---|---|---|---|---|
| RS00 | ±33 rad/s | ±14 N·m | 0–500 | 0–5 | 14 N·m | 0.001 kg·m² |
| RS02 | ±44 | ±17 | 0–500 | 0–5 | 17 | 0.0042 |
| RS03 | ±20 | ±60 | 0–5000 | 0–100 | 60 | 0.02 |
| RS05 | ±50 | ±5.5 | 0–500 | 0–5 | 5.5 | 0.0007 |
| RS06 | ±50 | ±36 | 0–5000 | 0–100 | 36 | 0.012 |

- **Frames.** It answers exactly the frames the slave sends: Type 0 (id; the boot sweep probes
  every id 1..252 and only the configured ones answer), 1 (MIT), 3 (enable), 4 (stop / clear
  fault / version read), 6 (zero), 17 (read 0x3022 fault word, 0x7005 run mode, 0x7029
  `zero_sta`) and 18 (write run mode).
- **Measured RS00 quirk.** An RS00 acts on a plain Type-4 stop but sends no reply when it is
  already in Reset (bench, 2026-11). That is why the firmware polls stopped motors with a
  zero-gain Type 1. The model reproduces it, so a firmware that went back to Type-4 polling would
  lose its RS00s here as it did on the bench.
- **Boot-check registers.** The version read (Type 4 with `00 C4`) answers with a Type-2 frame
  carrying `00 C4` and six version bytes. Those are the bench-read bytes for RS00 and RS02; nobody
  has read an RS03/05/06 yet, so those models answer `FF`s and block boot until the firmware's
  table is filled in, as the real motors would. `zero_sta` is 1, as the host tools set it on the
  robot's motors (the manual default is 0); it also fixes the range the power-on position is
  reported in.
- **Decoding.** It decodes with the *vendor's* ranges, not the firmware's config. A config with
  the wrong ranges for a model therefore misbehaves here, as it would on the real motor.
- **Rotor.** Inertia, with placeholder viscous and Coulomb friction (friction is not
  published), under the MIT law, clamped to peak torque.
- **Fault hooks.** In the `jetson.py` `motor` command or on the monitor:
  - `Present false` unplugs it.
  - `InjectFault 0..5` (undervoltage, driver, overtemperature, encoder, stall, uncalibrated).
  - `RefuseEnable`.
  - `IgnoreDisable`: ADR-007's "failed joint isolation".
  - `ZeroSta 0` and `FirmwareVersion "<12 hex digits>"`: what the boot checks catch. They take
    effect on the next slave reset round (`cmd RESET`) or boot.
  - `LoadTorque`, `SetPosition`, `Status`.

## Fidelity notes (each one measured)

| Problem found | Effect before the fix | Fix |
|---|---|---|
| Stock platform clocks timers at 10 MHz, SysTick at 72 MHz | 5 ms cycle ran ~7x slow; slave `HAL_GetTick()` ran at 72/84 speed | `platforms/*.repl` set 72 / 84 MHz from `SystemClock_Config()` |
| UART model paces received bytes at a baud derived from BRR assuming an 8 MHz clock (500 kbaud here) | a 270-byte command took 5.4 ms, more than a 5 ms host period, so commands queued and the host-death watchdog never tripped on `1s_5m` | host-link USART2 unpaced (`frequency: 0`): a frame lands at once, as a USB packet does |
| Renode 1.17's paced UART receiver fills an unsynchronised queue from a clock entry that may run on the time-source thread while the CPU thread reads `USART_DR` | in ~1 of 6 ten-second runs at a 200 Hz host rate, the master read `0x00` for every host byte from some point on (seen in the RX ring), so every frame failed CRC | same fix: unpaced, the queue is filled only from time-domain events |
| CAN hub delivers instantly; Renode's bxCAN RX FIFO keeps 3 | with 5 motors, 2 of 5 simultaneous replies were lost every cycle and those motors aged out to ABSENT | motor replies serialised ~135 µs apart, like a real bus |
| Built-in `Miscellaneous.DWT` | slave ran ~6x slower (6.3 s vs 1.1 s wall per 250 ms) | custom `CortexMDwt.cs` |
| Sim build used `-O0` | not the shipped code generation (strict-aliasing and volatile bugs hide at `-O0`) | `-O2 -fno-strict-aliasing`, as CubeIDE Debug |
| Console sent `cycle_id = 0` | every host command was counted `late` | echo the newest telemetry `cycle_id`, as the real host does |
| Parallel runs of one setup rewrote the same `run/<setup>/robot.resc`, and started Renode at the same moment | a Renode instance read a half-written script; separately, 2 of 12 simultaneous starts came up without `hostlink` | generated files are written to a temp file and renamed (`serve` uses its own `robot-serve.resc`); Renode starts are serialised with a file lock, and startup checks that `hostlink` exists (6 of 6 simultaneous starts then succeeded) |
| The shim armed the slave's DMA without touching the RX stream's NDTR, which Renode keeps as a plain register | the slave's SPI dead-link backstop read a stale NDTR, took an armed link with a silent master for a stuck one and resynced every 50 ms (10 resyncs in 500 ms with the master's SPI unplugged) | the shim sets NDTR to the length when arming and the bridge lowers it when an exchange ends: 0 resyncs in the same 500 ms |

Speed, measured with 1 slave, 5 motors and the 500 Hz master cycle: free-running (`serve`), ~5x
slower than wall time (22.6 s of virtual time in 112 s); stepped from Python (`jetson.py`,
`test_sim.py`), ~8x, because every monitor round trip adds ~50–180 ms of wall time. That is why
the tests advance one host period (5 ms) per call, not one cycle. A larger Renode time quantum
bought at most ~25% (measured at the old 200 Hz cycle), and at 2 ms it breaks the SPI timing
(unarmed exchanges), so the default is kept.

## Testing a host program against it

`robosim.py serve` runs the robot freely and creates `/tmp/robosoccer-master`, a pseudo-terminal
relayed to the master's host link. A host program opens it like the real `/dev/ttyACM*`: same
bytes, same frames, `TIOCEXCL` and termios work. While it runs you can type monitor commands
(e.g. `mach set "slave0"; sysbus.motor1 InjectFault 2`) to inject faults, or `stats`.

```bash
python3 robosim.py serve --setup 1s_5m                         # terminal 1
cd ../.. && SOCCER_SETUP=1s_5m python3 scripts/gen_motor_config.py --system   # host config for the same setup
cd host && SOCCER_SETUP=1s_5m PYTHONPATH=. python3 apps/run_policy.py --policy listen --port /tmp/robosoccer-master
```

Because the robot runs ~5x slower than wall time, a host sees ~100 telemetry frames per wall
second instead of 500. Judge behaviour (link up, decoding, arming, fault reactions), never rates,
and expect wall-clock guards to fire. Measured with `run_policy.py`: it opens the port, sees live
telemetry and passes its cycle-rate check (measured from the master's own timestamps, so 500 Hz),
then its stall guard (no frame for 5 master cycles = 10 ms of wall time) stops it before the first
step. Driving a policy through `serve` needs that guard loosened.

soccer-software's transport (`humanoid_transport_stm32`) still speaks the previous wire format,
with its schema-hash gate, so it cannot talk to this firmware until it is ported.

Where this fits among the test layers (ADR-007, in soccer-software):

| Layer | Runs | Proves | Cannot prove |
|---|---|---|---|
| Wire fixture (`firmware/common/test/gen_wire_fixture.c` ⇄ `host/tests/test_wire_fixture.py`) | `python3 -m unittest discover -s host/tests` | `protocol_wire.h` and the host's ctypes mirror match byte for byte | behaviour |
| Pure C tests (`firmware/common/test/*.c`, compiled and run by `host/tests`) | same | state machines, watchdogs, codecs as pure functions | interrupts, the HAL, how the pieces fit |
| `host/tests/test_link.py` (fake serial port, recorded frames) | same | `MasterLink` against recorded frames | the firmware itself |
| **this emulator** | firmware changes | the *real* firmware's behaviour, end to end, with fault injection | timing, USB, electrical faults |
| bench HIL | before release | timing, USB CDC, real drives | — |

## Files

| Path | Role |
|---|---|
| `robosim.py` | build, generate the `.resc`/`.repl`, start Renode, drive the monitor, `serve` |
| `jetson.py` | `Host` (the protocol side of a Jetson) + the hand-driven console |
| `test_sim.py` | scenario tests on every built setup |
| `Makefile` | compiles one ELF; called by `robosim.py build` |
| `platforms/*.repl` | stock STM32F4 + this firmware's clocks (+ DWT on the slave) |
| `peripherals/*.cs` | motor, SPI bridge, host-link buffer, DWT |
| `shim/*.c` | the two firmware seams (USB → USART2, slave SPI DMA arming) |
| `build/`, `run/` | generated (gitignored) |

## Gotchas

- **Build generates and restores headers.** `robosim.py build` regenerates
  `motor_user_config.h` / `master_config.h` / `motor_config_gen.py` once per slave, then restores
  the versions you had, so a sim build never changes what CubeIDE picks up.
- **Load errors show only on the monitor.** If the startup script stops (e.g. a C# compile
  error), the error goes to the monitor, not to `run/<setup>/renode.log`. Run
  `renode run/<setup>/robot.resc` to see it.
- **Socket terminals must be raw.** Renode's socket terminal is Telnet by default and doubles
  every `0xFF` byte. `serve` creates it raw (the trailing `false`).
- **Run git from Windows, not WSL,** in a Windows checkout: WSL git reports every file as
  modified (file modes).
- **`MSYS_NO_PATHCONV=1` in Git Bash.** Set it before `wsl ... /mnt/c/...`, or the path gets
  rewritten.
