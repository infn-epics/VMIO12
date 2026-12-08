# VMIO12: pneumatic flags on OR VMIO12 carriers

EPICS asyn driver for the DAFNE diagnostic flags (DCS class FL1, DEVIL661 on
dante063). VME targets only, tested build: RTEMS-pc686.

    # port, A16 address, flag mask, polarity, writable, pulse [s], timeout [s]
    vmio12FlagsConfigure("VMIO1E00", 0x1e00, 0x3f, 0xff, 1, 0.5, 2.0)
    dbLoadRecords("vmio12Card.template", "P=LINAC:DIAG:,R=VMIO1E00:,PORT=VMIO1E00")
    dbLoadRecords("vmio12Flag.template", "P=LINAC:DIAG:,R=FL2TT001:,PORT=VMIO1E00,FLAG=4")

## Hardware

A carrier has four Z8536 CIOs, A16/D8, with the ports at CIO * 0x40 + 0x21 (A),
0x11 (B), 0x01 (C) and 0x31 (control). Carrier port 0..7 is A or B of CIO port/2.
Six flags per carrier: flags 0-2 have their limit switches on port 0 (IN on bit
2n, OUT on 2n+1) and their outputs on ports 1-3; flags 3-5 use port 4 and
ports 5-7. Output bits: insert valve, retract valve, lamp 1, lamp 2.

Source: the DCS LabVIEW VIs on dafnenfs, `/u2/dcs/source_linux`
(`3_hell/drivers/OR`, `0_classes/FL1`), x86 code disassembled.

| Item | Value | Evidence |
| --- | --- | --- |
| CIO reset | read, 0, read, 0, 1, 0 on control | VMIO12Reset: six accesses per CIO |
| Port setup | polarity reg 0x22 / 0x2A, direction in the next one | VMIO12Init |
| Enable | register 1 = 0x94 | VMIO12Enable |
| Polarity | 0xFF, inputs and outputs | only polarity constant in initHWFL1; **inferred**, to be checked on the board |
| Move | one valve bit on, 500 ms, off | exeMOVE_FL1 |
| Arrived | target switch on and the other off | exeMOVE_FL1 |
| Timeout | 2000 ms, `maxCmdExeTime` in DEVIL661.DBSta | unit and start (here: end of pulse) **assumed** |
| Address modifier | 0x2D, the RTEMS BSP window | legacy one not determined |

## Differences from the legacy controller

- Only the ports of the flags in the mask are set up; a spare port on a CIO in
  use is an input. Ports are enabled after everything is configured.
- With writable = 0 the output ports are set up as inputs: the limit switches
  are read and no valve can be driven, even if the polarity is wrong. Use it for
  the first boot. The CIO reset still switches off whatever was on (lamps).
- The setup is read back. An offline carrier is retried every 5 s.
- A pulse is always ended: after a bus error it is retried, and `exit` in the
  IOC shell switches the valves off.
- No interlock with the beam or between flags, as in the controller VIs. The
  "Single Flag" option of Flags.vi was in the operator window.

## Test

    c++ -std=c++11 -Wall -Wextra -o tests/test_core tests/test_core.cpp vmio12Sup/vmio12Core.cpp
    tests/test_core [DEVIL661.DBSta]
