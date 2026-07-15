# Traffic Controller (Verilog)

This project implements a Verilog finite-state machine for a T-junction traffic controller. The controller handles normal vehicle sequencing, pedestrian walk requests, and emergency vehicle priority, with behavior checked using a Verilog testbench.

## Overview

The design problem is to safely control two traffic approaches, named `T1` and `T2`, without allowing conflicting green lights or pedestrian movement during vehicle green phases. The FSM cycles through normal traffic states and can temporarily leave that sequence to serve pedestrian or emergency requests.

## Implementation / Design

The main module is `rtl/traffic_controller.v`. It uses encoded states for:

- `S_T1_GREEN`, `S_T1_YELLOW`, `S_ALL_RED_TO_T2`
- `S_T2_GREEN`, `S_T2_YELLOW`, `S_ALL_RED_TO_T1`
- `S_PED_T1`, `S_PED_T2`
- `S_EMERG_T1`, `S_EMERG_T2`

Normal traffic follows:

```text
T1 green -> T1 yellow -> all red -> T2 green -> T2 yellow -> all red -> repeat
```

Pedestrian requests are latched and served during an all-red walk phase. Emergency requests are also latched and take priority over normal timing; if the opposite direction is active, the FSM first enters an all-red clearance state before giving green to the emergency direction.

The light encoding is:

```text
00 = red
01 = yellow
10 = green
```

## Tools and Technologies

- Verilog HDL
- Icarus Verilog, based on the generated `.vvp` simulation file
- VCD waveform output for inspection in a waveform viewer such as GTKWave

## Results / Verification

The testbench in `tb/traffic_controller_tb.v` checks:

- normal T1/T2 sequencing
- all-red clearance transitions
- T1 and T2 pedestrian service
- T1 and T2 emergency priority
- safety conditions that prevent both approaches from being green together
- safety conditions that keep walk signals inactive during vehicle green phases

The saved simulation log reports:

```text
All traffic controller tests passed.
```

FSM diagram:

![FSM diagram](docs/diagrams/fsm_diagram.png)

T-junction layout:

![T-junction layout](docs/diagrams/t_junction_layout.png)

Simulation waveform:

![Traffic controller waveform](docs/waveforms/traffic_controller_waveform.png)

## Repository Structure

```text
.
|-- docs/
|   |-- diagrams/    FSM and T-junction diagrams
|   `-- waveforms/   VCD, compiled simulation output, log, and waveform image
|-- rtl/             Traffic controller RTL
`-- tb/              Verilog testbench
```

## Author

Eshan Sharma  
B.Tech Electrical Engineering  
Indian Institute of Technology Hyderabad
