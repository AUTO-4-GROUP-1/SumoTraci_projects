# V2V simulation (OMNeT++, Veins, SUMO)

Vehicle-to-vehicle Basic Safety Message (BSM) simulation on a KNUST road network, written for the AME 497 capstone.

## Versions

- OMNeT++ 6.0.3
- SUMO 1.27.0
- Veins, installed at `omnetpp-6.0.3/veins`

## Contents

- `src/`: the `V2VApp` application and the `V2VMessage` definition
- `simulations/`: scenario, `omnetpp.ini` and the SUMO files Veins loads
- `Revised_TraciV2V.py`: Python TraCI script
- `Tech_Environment.net.xml`, `knust_environment.*`: SUMO network, routes and configuration

## Build and run

1. In the OMNeT++ IDE, import this folder as an existing project, next to your Veins project.
2. Add Veins under Project Properties > Project References, then build.
3. Start the SUMO launch daemon in a terminal and leave it running. It must listen on port 9999:

   ```bash
   ~/omnetpp-6.0.3/veins/bin/veins_launchd -vv
   ```

   Older Veins releases call this script `sumo-launchd.py`.
4. Run `simulations/omnetpp.ini`, configuration `Default`.

Results are written to `simulations/results/`.

## Main settings

| Setting | Value |
|---|---|
| Simulated time | 100 s |
| Repetitions | 5 |
| SUMO update interval | 0.1 s |
| Beacon interval | 0.5 s |
| TTC warning threshold | 4.0 s |
| Application communication range | 40 m |
| Transmit power | 100 mW |

## Limitation

The radio stack is the Veins IEEE 802.11p model (`phy80211p`, `mac1609_4`). `omnetpp.ini` sets it to 433 MHz with 0.125 MHz bandwidth, but this does not turn it into a LoRa model, so delivery ratio and latency results should not be read as the performance of the LoRa hardware.
