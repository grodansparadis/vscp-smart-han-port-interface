# P1 meter simulator boards

Two small boards, one for each way of running the
[P1 meter simulator](../README.md). Both give the reader the same thing a
meter's P1 port gives: an RJ12 socket with 5 V through a 250 mA PTC fuse, an
open collector data output with inverted logic, and the data request line.
All parts are through-hole, so they are easy to solder by hand.

| Board | Folder | Size |
| ----- | ------ | ---- |
| **USB to TTL serial adapter**: a USB-TTL adapter with the common FTDI 6-pin header plugs into J1. Runs `simulator/pc/p1sim-pc` | [p1sim-usb-ttl](p1sim-usb-ttl/) | 58 × 40 mm |
| **ESP32-C3 SuperMini**: an ESP32-C3 SuperMini plugs into two 1x8 sockets. Runs the ESP-IDF firmware in `simulator/` | [p1sim-esp32c3](p1sim-esp32c3/) | 64 × 43 mm |

![USB to TTL board](../../docs/images/simulator-pcb-usb-ttl.png)

![ESP32-C3 board](../../docs/images/simulator-pcb-esp32c3.png)

## Files

Each folder has:

| File | |
| ---- | - |
| `*.kicad_pro`, `*.kicad_sch`, `*.kicad_pcb` | KiCad 10 project, schematic and board |
| `*.pdf` | Schematic |
| `*-bom.csv` | Parts list |
| `gerbers/*.zip` | Gerbers and drill file, ready to upload to a board maker |

The ESP32-C3 board also has its own library for the SuperMini: the symbol in
`p1sim.kicad_sym` and the footprint in `p1sim.pretty/` (two 1x8 sockets,
15.24 mm apart).

Both boards pass KiCad's DRC with no errors and match their schematics
(schematic parity), and the schematics pass ERC.

> **Note:** the boards have not been made and tested yet. Check the
> footprints against your parts before you order, in particular the RJ12
> socket, the PTC fuse and your ESP32-C3 SuperMini.

## Ordering

Upload the zip from `gerbers/` to any PCB maker: 2 layers, 1.6 mm, 1 oz
copper, any colour. The smallest track is 0.4 mm, the smallest clearance
0.25 mm and the smallest hole 0.45 mm, so standard settings work.

## Parts

### USB to TTL board

| Ref | Part | |
| --- | ---- | - |
| J1 | 1x6 female socket, 2.54 mm | For the adapter: GND, CTS, VCC, TXD, RXD, DTR (FTDI order) |
| J2 | RJ12 6P6C socket, Amphenol 54601-906 or similar | To the reader |
| J3 | 1x3 pin header | Test points DATA, REQ, GND |
| JP1 | 1x2 pin header and a jumper | Remove the jumper to measure the reader current |
| F1 | PTC fuse 250 mA hold, BelFuse 0ZRE0025FF or similar (5.1 mm pitch) | |
| Q1, Q2 | BC547 (or BC546, BC548, BC549) | Pins C-B-E. A 2N3904 (E-B-C) fits turned around |
| R1 | 1 kΩ, 1/4 W | |
| R2–R5 | 10 kΩ, 1/4 W | |

### ESP32-C3 board

| Ref | Part | |
| --- | ---- | - |
| U1 | ESP32-C3 SuperMini in two 1x8 female sockets | Or leave out and wire another ESP32-C3 board to J1 |
| J1 | 1x4 pin header (optional) | EXT: 5V, GND, GPIO7, GPIO6 for another ESP32-C3 board |
| J2, J3, JP1, F1 | As on the USB to TTL board | |
| Q1 | BC547 (or BC546, BC548, BC549) | Pins C-B-E |
| R1 | 1 kΩ, 1/4 W | |
| R2, R3 | 10 kΩ, 1/4 W | |
| R4 | 20 kΩ, 1/4 W | With R3: 5 V request down to 3.3 V |

## Assembly and first test

1. Solder the low parts first (resistors), then the transistors, the PTC,
   the headers and sockets, and the RJ12 socket last.
2. **Transistors:** follow the TO-92 outline on the silkscreen (flat side).
   The square pad is the collector.
3. **USB to TTL board:** set the adapter to **5 V** (its VCC jumper). VCC
   powers the reader and pulls up CTS. Plug the adapter in so that its GND
   meets the GND pin on the silkscreen.
4. **ESP32-C3 board:** the SuperMini goes in with the USB-C over the "USB-C"
   mark, at the board edge. Check that the pin printed **5V** on your
   SuperMini lands on the **5V** mark: clones differ.
5. Before you connect a reader: power the board and measure 5 V between
   RJ12 pin 1 and pin 6 (or GND on J3), with the JP1 jumper fitted.
6. Connect the reader and start the simulator. On J3, DATA should be low
   between telegrams and show bursts when a telegram is sent.

For the ESP32-C3 board, set **Data request input GPIO** to 6 in menuconfig
if you want the simulator to wait for the reader's data request.
