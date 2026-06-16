# OpenAD3Flash

OpenAD3Flash is a small collection of Python tools for using a Digilent Analog Discovery 3 as a microcontroller bring-up and programming tool.

The project started as a way to program bare AVR and PIC microcontrollers using the hardware I already had on my bench. The AD3 already has programmable supplies, digital I/O, a logic analyzer, scope channels, and scripting support through the WaveForms SDK, so it turns out it can do a lot more than just measure signals.

Right now the project supports two main workflows:

* Classic AVR ISP flashing over RESET/SCK/MOSI/MISO
* PIC16F84A high-voltage programming with an external VPP switch

This is not meant to replace a proper production programmer. It is a bench tool for learning, debugging, reviving old chips, and getting bare microcontrollers running without needing a pile of separate hardware.

## What works

### AVR ISP programmer

The AVR tool uses AD3 digital I/O to bit-bang the standard AVR ISP interface.

Currently tested:

* ATmega168A
* ATtiny84A

Device table entries are included for:

* ATmega168 / ATmega168A
* ATmega168P
* ATmega328 / ATmega328P
* ATtiny84 / ATtiny84A

Supported AVR features:

* Target power from AD3 V+
* Optional AD3 V- rail for mixed-signal projects
* Configurable AD3 pin mapping
* AVR ISP programming mode entry
* Signature read / auto-detect
* Chip erase
* Intel HEX parsing
* Flash programming
* Flash verification
* Table-driven flash/page size support

Default AD3 AVR ISP pin mapping:

```text
AD3 DIO0 -> RESET
AD3 DIO1 -> SCK
AD3 DIO3 -> MISO
AD3 DIO4 -> MOSI
AD3 GND  -> target GND
AD3 V+   -> target VCC
```

Example signature test:

```powershell
python .\ad3_avr_isp_device_table.py --device attiny84 --disable-vminus
```

Example flash:

```powershell
python .\ad3_avr_isp_device_table.py .\firmware.hex --device attiny84 --disable-vminus --no-hold
```

Configurable pin example:

```powershell
python .\ad3_avr_isp_device_table.py .\firmware.hex `
  --device atmega168a `
  --pin-reset 0 `
  --pin-sck 1 `
  --pin-miso 3 `
  --pin-mosi 4
```

### PIC16F84A high-voltage programmer

The PIC16F84A tool uses the AD3 to control VDD, RB6/PGC, RB7/PGD, and an external VPP switch for MCLR.

This part is a little more hardware-dependent because the PIC16F84A needs a programming voltage of about 12 V on MCLR/VPP. The AD3 does not directly generate that voltage, so an external transistor/MOSFET switch is required.

Tested features:

* Target VDD control from AD3 V+
* External 12 V VPP/MCLR switch control
* PIC16F84A Program/Verify mode entry
* Device ID read
* Program/config memory dump
* Original flash preservation
* Bulk erase
* Program/verify built-in test firmware
* Parse, flash, and verify external Intel HEX files
* Generate runtime OSC1 clock from AD3 DIO3

Default AD3 PIC16F84A pin mapping:

```text
AD3 DIO0 -> VPP switch enable
AD3 DIO1 -> RB6 / PGC
AD3 DIO2 -> RB7 / PGD
AD3 DIO3 -> OSC1 / runtime clock
AD3 GND  -> target GND
AD3 V+   -> target VDD
```

Example read:

```powershell
python .\pic16f84a_ad3_programmer.py
```

Example dump:

```powershell
python .\pic16f84a_ad3_programmer.py --dump
```

Example flash from HEX:

```powershell
python .\pic16f84a_ad3_programmer.py --flash-hex .\button_timer.hex --yes
```

Example verify from HEX:

```powershell
python .\pic16f84a_ad3_programmer.py --verify-hex .\button_timer.hex
```

Example runtime clock:

```powershell
python .\pic16f84a_ad3_programmer.py --run-clock --clock-hz 100000
```

## Project origin

The PIC side of this project started with a dusty old PIC16F84A found in a lab parts bin.

Before erasing it, I dumped the original flash contents and decoded the small program that was already on it. It turned out to be a simple PORTB LED chaser, probably from an old embedded systems lab or tutorial.

After saving the original dump, I used the AD3-based programmer to erase the chip, flash a new button/LED timing demo, verify it, and then run it using an AD3-generated clock on OSC1.

That is the general spirit of this repo: using the AD3 as a flexible embedded bring-up tool for small, bare microcontrollers.

## Requirements

* Digilent Analog Discovery 3
* Digilent WaveForms installed
* Python 3
* WaveForms SDK available to Python through `dwf`
* Breadboard/jumper wiring
* External 12 V source for PIC16F84A VPP programming
* Basic current-limiting resistors for signal and LED wiring

No Python packages are required beyond the standard library for the current scripts.

## Safety notes

This project can apply 12 V to a microcontroller pin during PIC programming. Double-check wiring before running any programming command.

Important rules:

* The 12 V VPP node should only go to PIC MCLR/VPP.
* Never connect the 12 V VPP node directly to an AD3 DIO pin.
* Always share ground between the AD3, target circuit, and external supplies.
* Use series resistors on programming lines during early testing.
* Check target VDD with a multimeter before programming.
* Save original dumps before erasing old chips.

For PIC16F84A programming, the VPP switch was tested with the following behavior:

```text
VPP enable off -> MCLR/VPP at normal idle level
VPP enable on  -> MCLR/VPP around 12 V
```

For AVR ISP programming, make sure the target is not being powered by two supplies at once. If using a development board that is already powered over USB, either disable AD3 target power or be very deliberate about how the supplies are connected.

## Repository layout

Suggested layout:

```text
OpenAD3Flash/
├─ README.md
├─ avr/
│  └─ ad3_avr_isp_device_table.py
├─ pic16/
│  └─ pic16f84a_ad3_programmer.py
├─ examples/
│  ├─ attiny84_nop_loop.hex
│  ├─ button_timer.hex
│  └─ dusty_pic_original_dump.txt
└─ docs/
   ├─ avr_wiring.md
   ├─ pic16f84a_wiring.md
   └─ vpp_switch.md
```

The scripts can also be kept in the root for now if you want to keep the repo simple.

## Tested hardware

### AVR

| Device     | Status                                            |
| ---------- | ------------------------------------------------- |
| ATmega168A | Signature read, flash, verify tested              |
| ATtiny84A  | Signature read, flash, verify tested              |
| ATmega328P | Device table entry included, not yet fully tested |

### PIC

| Device    | Status                                                           |
| --------- | ---------------------------------------------------------------- |
| PIC16F84A | Device ID read, dump, erase, flash, verify, runtime clock tested |

## Why use an AD3 for this?

Because it is already a small lab bench in a box.

For bare microcontroller work, the annoying part is often not writing the firmware. It is getting power, reset, programming pins, clocks, verification, and debugging all working at the same time.

The AD3 can cover a surprising amount of that:

* Supplies for target power
* Digital I/O for programming protocols
* Scope and logic analyzer for debugging
* Runtime clock generation
* Scriptable control through Python

This repo is an experiment in leaning into that.

## Current limitations

* AVR support is currently focused on classic SPI ISP devices.
* Newer AVR devices that use UPDI are not supported.
* PIC support is currently specific to the PIC16F84A.
* PIC VPP hardware is external and must be wired correctly.
* Fuse/config programming is intentionally conservative.
* This is a bench tool, not a production programmer.

## Future ideas

* Cleaner command-line interface
* More AVR device table entries
* Optional fuse read/write support for AVR
* Safer config word handling for PIC
* Better dump file formats
* Wiring diagrams
* Logic analyzer screenshots
* Small test firmware examples for each supported target
