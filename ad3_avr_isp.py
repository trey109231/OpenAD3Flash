#!/usr/bin/env python3
"""
ad3_avr_isp.py

Classic AVR ISP programmer implemented with a Digilent Analog Discovery 3.

The script bit-bangs the standard AVR ISP interface with AD3 DigitalIO and can
optionally power the target from the AD3 programmable supplies. The programming
engine is table-driven: device entries define signature bytes, flash size, page
size, and EEPROM size while the ISP transaction layer stays the same.

Default AD3 wiring:

    AD3 DIO0 -> AVR RESET
    AD3 DIO1 -> AVR SCK
    AD3 DIO4 -> AVR MOSI
    AD3 DIO3 <- AVR MISO
    AD3 GND  -> target GND
    AD3 V+   -> target VCC, if target power is enabled

ATmega168A DIP example:

    AD3 DIO0 -> RESET / pin 1
    AD3 DIO1 -> SCK   / PB5 / pin 19
    AD3 DIO4 -> MOSI  / PB3 / pin 17
    AD3 DIO3 <- MISO  / PB4 / pin 18
    AD3 V+   -> VCC and AVCC
    AD3 GND  -> GND

ATtiny84A DIP example:

    AD3 DIO0 -> RESET / PB3 / pin 4
    AD3 DIO1 -> SCK   / PA4 / pin 9
    AD3 DIO4 -> MOSI  / PA6 / pin 7
    AD3 DIO3 <- MISO  / PA5 / pin 8
    AD3 V+   -> VCC / pin 1
    AD3 GND  -> GND / pin 14

For targets that are already powered, use --no-target-power and connect the AD3
ground to the target ground. The default pin mapping matches the original tested
breadboard setup, but all ISP pins can be reassigned from the command line.

Examples:

    # Read signature only and auto-detect the device
    python ad3_avr_isp.py

    # Flash an Intel HEX file using the auto-detected device parameters
    python ad3_avr_isp.py firmware.hex

    # Flash an ATtiny84A and disable the unused negative supply rail
    python ad3_avr_isp.py tiny84_blink.hex --device attiny84 --disable-vminus

    # Use an externally powered target, such as a USB-powered ATmega328P board
    python ad3_avr_isp.py firmware.hex --device atmega328p --no-target-power
"""

import argparse
import ctypes
import os
import platform
import sys
import time
from ctypes import c_int, c_uint, c_double, c_bool, byref


# ------------------------------------------------------------
# Default AD3 <-> AVR ISP mapping
# ------------------------------------------------------------

DEFAULT_PIN_RESET = 0
DEFAULT_PIN_SCK   = 1
DEFAULT_PIN_MISO  = 3
DEFAULT_PIN_MOSI  = 4

PIN_CS = 5  # reserved by some older test fixtures; not used by ISP flashing.

DEFAULT_VPLUS  = 3.3
DEFAULT_VMINUS = -3.3

DEFAULT_BIT_HALF_PERIOD_S = 100e-6  # conservative default for low-clock targets


# ------------------------------------------------------------
# Classic AVR device table
# ------------------------------------------------------------

AVR_DEVICES = {
    # Baseline tested target.
    "atmega168a": {
        "name": "ATmega168 / ATmega168A",
        "signatures": [(0x1E, 0x94, 0x06)],
        "flash_bytes": 16 * 1024,
        "page_bytes": 128,
        "eeprom_bytes": 512,
    },

    # Alias for the same device parameters.
    "atmega168": {
        "name": "ATmega168 / ATmega168A",
        "signatures": [(0x1E, 0x94, 0x06)],
        "flash_bytes": 16 * 1024,
        "page_bytes": 128,
        "eeprom_bytes": 512,
    },

    # Common ATmega family variants.
    "atmega168p": {
        "name": "ATmega168P / ATmega168PA",
        "signatures": [(0x1E, 0x94, 0x0B)],
        "flash_bytes": 16 * 1024,
        "page_bytes": 128,
        "eeprom_bytes": 512,
    },

    "atmega328p": {
        "name": "ATmega328P / ATmega328PA",
        "signatures": [(0x1E, 0x95, 0x0F)],
        "flash_bytes": 32 * 1024,
        "page_bytes": 128,
        "eeprom_bytes": 1024,
    },

    "atmega328": {
        "name": "ATmega328",
        "signatures": [(0x1E, 0x95, 0x14)],
        "flash_bytes": 32 * 1024,
        "page_bytes": 128,
        "eeprom_bytes": 1024,
    },

    # Small classic-ISP test target with a different page size.
    "attiny84": {
        "name": "ATtiny84 / ATtiny84A",
        "signatures": [(0x1E, 0x93, 0x0C)],
        "flash_bytes": 8 * 1024,
        "page_bytes": 64,
        "eeprom_bytes": 512,
    },

    # Alias entry.
    "attiny84a": {
        "name": "ATtiny84 / ATtiny84A",
        "signatures": [(0x1E, 0x93, 0x0C)],
        "flash_bytes": 8 * 1024,
        "page_bytes": 64,
        "eeprom_bytes": 512,
    },
}


def list_supported_devices():
    print("Supported classic AVR ISP device entries:")
    for key, dev in AVR_DEVICES.items():
        sigs = ", ".join(" ".join(f"{b:02X}" for b in sig) for sig in dev["signatures"])
        print(
            f"  {key:12s}  {dev['name']:28s}  "
            f"sig={sigs}  flash={dev['flash_bytes']}B  page={dev['page_bytes']}B"
        )


def detect_device_from_signature(signature):
    signature = tuple(signature)

    for key, dev in AVR_DEVICES.items():
        if signature in [tuple(sig) for sig in dev["signatures"]]:
            return key, dev

    return None, None


# ------------------------------------------------------------
# WaveForms SDK loading
# ------------------------------------------------------------

def load_dwf():
    system = platform.system()

    if system == "Windows":
        return ctypes.cdll.dwf

    if system == "Darwin":
        return ctypes.cdll.LoadLibrary("/Library/Frameworks/dwf.framework/dwf")

    return ctypes.cdll.LoadLibrary("libdwf.so")


def dwf_error_message(dwf):
    buf = ctypes.create_string_buffer(512)
    try:
        dwf.FDwfGetLastErrorMsg(buf)
        return buf.value.decode(errors="ignore")
    except Exception:
        return "unknown DWF error"


def check(ok, dwf, label):
    if not ok:
        raise RuntimeError(f"{label}: {dwf_error_message(dwf)}")


def open_first_device(dwf):
    hdwf = c_int()

    check(
        dwf.FDwfDeviceOpen(c_int(-1), byref(hdwf)),
        dwf,
        "FDwfDeviceOpen failed",
    )

    if hdwf.value == 0:
        raise RuntimeError("No WaveForms device opened")

    try:
        dwf.FDwfDeviceAutoConfigureSet(hdwf, c_int(0))
    except Exception:
        pass

    return hdwf


# ------------------------------------------------------------
# AD3 power
# ------------------------------------------------------------

def analogio_read_node(dwf, hdwf, channel, node, label):
    value = c_double()

    try:
        ok = dwf.FDwfAnalogIOChannelNodeStatus(
            hdwf,
            c_int(channel),
            c_int(node),
            byref(value),
        )

        if ok:
            print(f"  {label}: {value.value:.6f}")
            return value.value

        print(f"  {label}: read failed: {dwf_error_message(dwf)}")
        return None

    except Exception as exc:
        print(f"  {label}: read unavailable: {exc}")
        return None


def analogio_status_report(dwf, hdwf):
    print()
    print("AnalogIO status/readback:")

    try:
        check(
            dwf.FDwfAnalogIOStatus(hdwf),
            dwf,
            "AnalogIO status update failed",
        )
    except Exception as exc:
        print(f"  AnalogIO status update unavailable/failed: {exc}")

    try:
        master_enabled = c_bool()
        ok = dwf.FDwfAnalogIOEnableStatus(hdwf, byref(master_enabled))
        if ok:
            print(f"  master enable: {bool(master_enabled.value)}")
        else:
            print(f"  master enable read failed: {dwf_error_message(dwf)}")
    except Exception as exc:
        print(f"  master enable read unavailable: {exc}")

    analogio_read_node(dwf, hdwf, 0, 0, "V+ enable node")
    analogio_read_node(dwf, hdwf, 0, 1, "V+ voltage node")
    analogio_read_node(dwf, hdwf, 1, 0, "V- enable node")
    analogio_read_node(dwf, hdwf, 1, 1, "V- voltage node")

    print()


def enable_ad3_supplies(dwf, hdwf, vplus=3.3, vminus=-3.3, enable_vminus=True):
    """
    Enable AD3 programmable supplies:
        V+ = vplus
        V- = vminus, if enable_vminus is True

    For plain AVR ISP targets, V- can be left unconnected or disabled. It remains
    available for mixed-signal breadboards that need the negative AD3 rail.
    """

    if enable_vminus:
        print(f"Configuring AD3 supplies: V+={vplus:.3f} V, V-={vminus:.3f} V")
    else:
        print(f"Configuring AD3 supplies: V+={vplus:.3f} V, V- disabled")

    try:
        check(
            dwf.FDwfAnalogIOEnableSet(hdwf, c_int(0)),
            dwf,
            "AnalogIO master disable failed",
        )
        check(
            dwf.FDwfAnalogIOConfigure(hdwf),
            dwf,
            "AnalogIO disable configure/commit failed",
        )
        time.sleep(0.1)
    except Exception as exc:
        print(f"Warning: could not pre-disable AnalogIO cleanly: {exc}")

    # Channel 0 = positive supply.
    check(
        dwf.FDwfAnalogIOChannelNodeSet(hdwf, c_int(0), c_int(0), c_double(1.0)),
        dwf,
        "AnalogIO V+ channel enable failed",
    )

    check(
        dwf.FDwfAnalogIOChannelNodeSet(hdwf, c_int(0), c_int(1), c_double(vplus)),
        dwf,
        "AnalogIO V+ voltage set failed",
    )

    # Channel 1 = negative supply.
    check(
        dwf.FDwfAnalogIOChannelNodeSet(hdwf, c_int(1), c_int(0), c_double(1.0 if enable_vminus else 0.0)),
        dwf,
        "AnalogIO V- channel enable/disable failed",
    )

    if enable_vminus:
        check(
            dwf.FDwfAnalogIOChannelNodeSet(hdwf, c_int(1), c_int(1), c_double(vminus)),
            dwf,
            "AnalogIO V- voltage set failed",
        )

    # Master enable.
    check(
        dwf.FDwfAnalogIOEnableSet(hdwf, c_int(1)),
        dwf,
        "AnalogIO master enable failed",
    )

    check(
        dwf.FDwfAnalogIOConfigure(hdwf),
        dwf,
        "AnalogIO configure/commit failed",
    )

    time.sleep(0.75)

    print("AD3 supplies commanded on.")
    print("DMM check while this script is still running:")
    print("  black probe -> AD3 GND")
    print(f"  red probe -> AD3 V+ should be about {vplus:+.3f} V")
    if enable_vminus:
        print(f"  red probe -> AD3 V- should be about {vminus:+.3f} V")

    analogio_status_report(dwf, hdwf)


# ------------------------------------------------------------
# AD3 DigitalIO helpers
# ------------------------------------------------------------

class AD3GPIO:
    def __init__(self, dwf, hdwf):
        self.dwf = dwf
        self.hdwf = hdwf
        self.oe = 0
        self.out = 0

    def configure_outputs(self, output_enable_mask, output_mask):
        self.oe = output_enable_mask
        self.out = output_mask

        check(
            self.dwf.FDwfDigitalIOOutputEnableSet(self.hdwf, c_uint(self.oe)),
            self.dwf,
            "DigitalIO output enable failed",
        )

        check(
            self.dwf.FDwfDigitalIOOutputSet(self.hdwf, c_uint(self.out)),
            self.dwf,
            "DigitalIO output set failed",
        )

        check(
            self.dwf.FDwfDigitalIOConfigure(self.hdwf),
            self.dwf,
            "DigitalIO configure failed",
        )

    def write_outputs(self):
        check(
            self.dwf.FDwfDigitalIOOutputSet(self.hdwf, c_uint(self.out)),
            self.dwf,
            "DigitalIO output write failed",
        )

        check(
            self.dwf.FDwfDigitalIOConfigure(self.hdwf),
            self.dwf,
            "DigitalIO output configure/commit failed",
        )

    def read_word(self):
        word = c_uint()

        check(
            self.dwf.FDwfDigitalIOStatus(self.hdwf),
            self.dwf,
            "DigitalIO status failed",
        )

        check(
            self.dwf.FDwfDigitalIOInputStatus(self.hdwf, byref(word)),
            self.dwf,
            "DigitalIO input status failed",
        )

        return int(word.value)


# ------------------------------------------------------------
# AVR ISP
# ------------------------------------------------------------

class AVRISP:
    def __init__(self, gpio, pins, bit_half_period_s, device=None):
        self.gpio = gpio

        self.pin_reset = int(pins["reset"])
        self.pin_sck = int(pins["sck"])
        self.pin_miso = int(pins["miso"])
        self.pin_mosi = int(pins["mosi"])

        self.bit_half_period_s = float(bit_half_period_s)

        self.reset_m = 1 << self.pin_reset
        self.sck_m   = 1 << self.pin_sck
        self.mosi_m  = 1 << self.pin_mosi
        self.miso_m  = 1 << self.pin_miso

        self.output_enable = self.reset_m | self.sck_m | self.mosi_m

        self.device = device
        if device is not None:
            self.flash_bytes = int(device["flash_bytes"])
            self.page_bytes = int(device["page_bytes"])
            self.page_words = self.page_bytes // 2
        else:
            self.flash_bytes = None
            self.page_bytes = None
            self.page_words = None

    def print_pin_mapping(self):
        print()
        print("AD3 DIO pin mapping:")
        print(f"  RESET -> DIO{self.pin_reset}")
        print(f"  SCK   -> DIO{self.pin_sck}")
        print(f"  MISO  -> DIO{self.pin_miso}")
        print(f"  MOSI  -> DIO{self.pin_mosi}")
        print(f"  SPI bit half-period: {self.bit_half_period_s * 1e6:.1f} us")
        print()

    def init_pins(self):
        # RESET high, SCK low, MOSI low.
        self.gpio.configure_outputs(self.output_enable, self.reset_m)
        time.sleep(0.05)

    def release_reset_and_tristate_spi(self):
        # Leave only RESET driven high.
        # SCK/MOSI become high-Z so they do not interfere with running firmware.
        self.gpio.configure_outputs(self.reset_m, self.reset_m)
        time.sleep(0.05)

    def transfer_byte(self, out_byte):
        rb = 0

        for bit in range(7, -1, -1):
            if out_byte & (1 << bit):
                self.gpio.out |= self.mosi_m
            else:
                self.gpio.out &= ~self.mosi_m

            self.gpio.out &= ~self.sck_m
            self.gpio.write_outputs()
            time.sleep(self.bit_half_period_s)

            self.gpio.out |= self.sck_m
            self.gpio.write_outputs()
            time.sleep(self.bit_half_period_s)

            if self.gpio.read_word() & self.miso_m:
                rb |= (1 << bit)

            self.gpio.out &= ~self.sck_m
            self.gpio.write_outputs()
            time.sleep(self.bit_half_period_s)

        return rb

    def cmd(self, a, b, c, d):
        return [
            self.transfer_byte(a & 0xFF),
            self.transfer_byte(b & 0xFF),
            self.transfer_byte(c & 0xFF),
            self.transfer_byte(d & 0xFF),
        ]

    def enter_programming_mode(self):
        print("Entering AVR ISP programming mode...")

        self.init_pins()

        # RESET low, SCK low, MOSI low.
        self.gpio.out &= ~(self.reset_m | self.sck_m | self.mosi_m)
        self.gpio.configure_outputs(self.output_enable, self.gpio.out)
        time.sleep(0.05)

        try:
            snap = self.gpio.read_word()
            print(
                "ISP snapshot after RESET low: "
                f"RESET={(snap >> self.pin_reset) & 1}, "
                f"SCK={(snap >> self.pin_sck) & 1}, "
                f"MOSI={(snap >> self.pin_mosi) & 1}, "
                f"MISO={(snap >> self.pin_miso) & 1}, "
                f"raw=0x{snap:08X}"
            )
        except Exception:
            pass

        last = None

        for attempt in range(1, 33):
            last = self.cmd(0xAC, 0x53, 0x00, 0x00)

            if last[2] == 0x53:
                print(f"Programming mode enabled on attempt {attempt}.")
                return

            time.sleep(0.005)

        raise RuntimeError(f"AVR ISP enter failed. Last response={last}")

    def read_signature(self):
        return tuple(self.cmd(0x30, 0x00, i, 0x00)[3] for i in range(3))

    def chip_erase(self):
        print("Chip erase...")
        self.cmd(0xAC, 0x80, 0x00, 0x00)
        time.sleep(0.05)

    def load_flash_low(self, word_addr, value):
        ah = (word_addr >> 8) & 0xFF
        al = word_addr & 0xFF
        self.cmd(0x40, ah, al, value)

    def load_flash_high(self, word_addr, value):
        ah = (word_addr >> 8) & 0xFF
        al = word_addr & 0xFF
        self.cmd(0x48, ah, al, value)

    def write_flash_page(self, page_word_addr):
        ah = (page_word_addr >> 8) & 0xFF
        al = page_word_addr & 0xFF
        self.cmd(0x4C, ah, al, 0x00)
        # Safe/generous page write delay for these small AVRs.
        time.sleep(0.025)

    def read_flash_low(self, word_addr):
        ah = (word_addr >> 8) & 0xFF
        al = word_addr & 0xFF
        return self.cmd(0x20, ah, al, 0x00)[3]

    def read_flash_high(self, word_addr):
        ah = (word_addr >> 8) & 0xFF
        al = word_addr & 0xFF
        return self.cmd(0x28, ah, al, 0x00)[3]

    def program_flash(self, image, used_bytes):
        if self.page_bytes is None or self.page_words is None:
            raise RuntimeError("Device/page size is not configured.")

        print(f"Programming {used_bytes} used bytes...")
        print(f"Using page size: {self.page_bytes} bytes / {self.page_words} words")

        if used_bytes % 2:
            used_bytes += 1

        pages = (used_bytes + self.page_bytes - 1) // self.page_bytes

        for page in range(pages):
            page_byte_base = page * self.page_bytes
            page_word_base = page * self.page_words

            page_data = image[page_byte_base:page_byte_base + self.page_bytes]
            if all(b == 0xFF for b in page_data):
                continue

            for i in range(self.page_words):
                byte_addr = page_byte_base + (2 * i)
                word_addr = page_word_base + i

                lo = image[byte_addr]
                hi = image[byte_addr + 1]

                self.load_flash_low(word_addr, lo)
                self.load_flash_high(word_addr, hi)

            self.write_flash_page(page_word_base)
            print(f"  wrote page {page}, byte base 0x{page_byte_base:04X}")

    def verify_flash(self, image, used_bytes):
        print(f"Verifying {used_bytes} bytes...")

        if used_bytes % 2:
            used_bytes += 1

        for byte_addr in range(used_bytes):
            expected = image[byte_addr]
            word_addr = byte_addr // 2

            if byte_addr & 1:
                actual = self.read_flash_high(word_addr)
            else:
                actual = self.read_flash_low(word_addr)

            if actual != expected:
                raise RuntimeError(
                    f"Verify failed at byte 0x{byte_addr:04X}: "
                    f"expected 0x{expected:02X}, got 0x{actual:02X}"
                )

        print("Verify passed.")


# ------------------------------------------------------------
# Intel HEX parser
# ------------------------------------------------------------

def parse_intel_hex(path, flash_size_bytes):
    image = bytearray([0xFF] * flash_size_bytes)
    upper = 0
    highest = 0

    with open(path, "r", encoding="utf-8") as f:
        for line_number, raw_line in enumerate(f, start=1):
            line = raw_line.strip()

            if not line:
                continue

            if not line.startswith(":"):
                raise ValueError(f"Line {line_number}: missing ':'")

            raw = bytes.fromhex(line[1:])

            n = raw[0]
            addr = (raw[1] << 8) | raw[2]
            record_type = raw[3]
            data = raw[4:4 + n]
            checksum = raw[4 + n]

            if ((sum(raw[:-1]) + checksum) & 0xFF) != 0:
                raise ValueError(f"Line {line_number}: bad Intel HEX checksum")

            if record_type == 0x00:
                absolute = upper + addr

                for i, val in enumerate(data):
                    target = absolute + i

                    if target >= flash_size_bytes:
                        raise ValueError(
                            f"Line {line_number}: address 0x{target:X} "
                            f"outside selected AVR flash size ({flash_size_bytes} bytes)"
                        )

                    image[target] = val
                    highest = max(highest, target + 1)

            elif record_type == 0x01:
                break

            elif record_type == 0x04:
                if len(data) != 2:
                    raise ValueError(f"Line {line_number}: bad extended linear address record")
                upper = int.from_bytes(data, "big") << 16

            elif record_type == 0x02:
                if len(data) != 2:
                    raise ValueError(f"Line {line_number}: bad extended segment address record")
                upper = int.from_bytes(data, "big") << 4

            else:
                print(f"Warning: ignoring Intel HEX record type 0x{record_type:02X} on line {line_number}")

    if highest == 0:
        raise ValueError("HEX file contains no flash data")

    if highest % 2:
        highest += 1

    return image, highest


# ------------------------------------------------------------
# Main
# ------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Flash/read classic AVR ISP devices using Analog Discovery 3 DigitalIO."
    )

    parser.add_argument(
        "hexfile",
        nargs="?",
        help="Intel HEX file to flash. If omitted, the script only reads the target signature.",
    )

    parser.add_argument(
        "--device",
        default="auto",
        choices=["auto"] + sorted(AVR_DEVICES.keys()),
        help="Target AVR device table entry. Default: auto-detect from signature.",
    )

    parser.add_argument(
        "--list-devices",
        action="store_true",
        help="List supported AVR device table entries and exit.",
    )

    parser.add_argument(
        "--pin-reset",
        type=int,
        default=DEFAULT_PIN_RESET,
        help=f"AD3 DIO pin connected to AVR RESET. Default DIO{DEFAULT_PIN_RESET}.",
    )

    parser.add_argument(
        "--pin-sck",
        type=int,
        default=DEFAULT_PIN_SCK,
        help=f"AD3 DIO pin connected to AVR SCK. Default DIO{DEFAULT_PIN_SCK}.",
    )

    parser.add_argument(
        "--pin-miso",
        type=int,
        default=DEFAULT_PIN_MISO,
        help=f"AD3 DIO pin connected from AVR MISO. Default DIO{DEFAULT_PIN_MISO}.",
    )

    parser.add_argument(
        "--pin-mosi",
        type=int,
        default=DEFAULT_PIN_MOSI,
        help=f"AD3 DIO pin connected to AVR MOSI. Default DIO{DEFAULT_PIN_MOSI}.",
    )

    parser.add_argument(
        "--bit-half-us",
        type=float,
        default=DEFAULT_BIT_HALF_PERIOD_S * 1e6,
        help="Bit-banged SPI half-period in microseconds. Default 100 us, conservative.",
    )

    parser.add_argument(
        "--vplus",
        type=float,
        default=DEFAULT_VPLUS,
        help="AD3 V+ voltage when target power is enabled. Default +3.3 V.",
    )

    parser.add_argument(
        "--vminus",
        type=float,
        default=DEFAULT_VMINUS,
        help="AD3 V- voltage when V- is enabled. Default -3.3 V.",
    )

    parser.add_argument(
        "--disable-vminus",
        action="store_true",
        help="Do not enable AD3 V-. Useful for plain AVR ISP targets.",
    )

    parser.add_argument(
        "--no-target-power",
        action="store_true",
        help="Do not enable AD3 supplies. Use when target is externally powered; connect grounds.",
    )

    parser.add_argument("--no-verify", action="store_true", help="Skip flash verify")
    parser.add_argument("--ignore-signature", action="store_true", help="Continue if signature does not match selected/known device")

    parser.add_argument(
        "--no-hold",
        action="store_true",
        help="Exit after flashing. AD3 supplies are disabled when the device is closed.",
    )

    args = parser.parse_args()

    if args.list_devices:
        list_supported_devices()
        return

    if args.hexfile is not None and not os.path.exists(args.hexfile):
        raise FileNotFoundError(args.hexfile)

    pins = {
        "reset": args.pin_reset,
        "sck": args.pin_sck,
        "miso": args.pin_miso,
        "mosi": args.pin_mosi,
    }

    for name, pin in pins.items():
        if not (0 <= pin <= 15):
            raise ValueError(f"--pin-{name} must be between 0 and 15 for AD3 DIO pins.")

    if len(set(pins.values())) != len(pins):
        raise ValueError(f"Pin mapping has duplicates: {pins}")

    bit_half_period_s = args.bit_half_us * 1e-6
    if bit_half_period_s <= 0:
        raise ValueError("--bit-half-us must be positive.")

    dwf = load_dwf()
    hdwf = open_first_device(dwf)

    gpio = AD3GPIO(dwf, hdwf)
    avr = AVRISP(gpio, pins=pins, bit_half_period_s=bit_half_period_s)

    try:
        try:
            dwf.FDwfDigitalOutReset(hdwf)
            dwf.FDwfDigitalInReset(hdwf)
        except Exception:
            pass

        avr.print_pin_mapping()

        if args.no_target_power:
            print("AD3 target supplies are NOT being enabled (--no-target-power).")
            print("Make sure the AVR target is externally powered and shares AD3 GND.")
        else:
            enable_ad3_supplies(
                dwf,
                hdwf,
                vplus=args.vplus,
                vminus=args.vminus,
                enable_vminus=not args.disable_vminus,
            )

        avr.enter_programming_mode()

        sig = avr.read_signature()
        print(f"Signature: {sig[0]:02X} {sig[1]:02X} {sig[2]:02X}")

        auto_key, auto_dev = detect_device_from_signature(sig)

        if auto_dev is not None:
            print(f"Auto-detected: {auto_key} ({auto_dev['name']})")
        else:
            print("Auto-detected: unknown signature")

        if args.device == "auto":
            if auto_dev is None:
                if args.ignore_signature:
                    raise RuntimeError(
                        "Signature is unknown, and --device was not specified. "
                        "Use --device <part> --ignore-signature if you intentionally want to force parameters."
                    )
                raise RuntimeError(
                    "Unknown AVR signature. Check power, RESET, SCK, MOSI, MISO, clock/fuses, or add it to AVR_DEVICES."
                )

            device_key, device = auto_key, auto_dev

        else:
            device_key = args.device
            device = AVR_DEVICES[device_key]

            expected_sigs = [tuple(s) for s in device["signatures"]]
            if tuple(sig) not in expected_sigs:
                msg = (
                    f"Signature {sig[0]:02X} {sig[1]:02X} {sig[2]:02X} does not match "
                    f"selected device {device_key} ({device['name']}); expected "
                    + ", ".join(" ".join(f"{b:02X}" for b in s) for s in expected_sigs)
                )

                if args.ignore_signature:
                    print("WARNING:", msg)
                    print("Continuing with forced device parameters.")
                else:
                    raise RuntimeError(msg)

        avr.device = device
        avr.flash_bytes = int(device["flash_bytes"])
        avr.page_bytes = int(device["page_bytes"])
        avr.page_words = avr.page_bytes // 2

        print()
        print("Selected device parameters:")
        print(f"  key:         {device_key}")
        print(f"  name:        {device['name']}")
        print(f"  flash:       {device['flash_bytes']} bytes")
        print(f"  page size:   {device['page_bytes']} bytes")
        print(f"  EEPROM:      {device['eeprom_bytes']} bytes")
        print()

        if args.hexfile is None:
            print("No HEX file supplied; signature/device test complete.")
            avr.release_reset_and_tristate_spi()
            return

        image, used_bytes = parse_intel_hex(args.hexfile, device["flash_bytes"])
        print(f"Loaded HEX: {args.hexfile}")
        print(f"Used flash bytes: {used_bytes}")

        avr.chip_erase()
        avr.program_flash(image, used_bytes)

        if not args.no_verify:
            avr.verify_flash(image, used_bytes)

        avr.release_reset_and_tristate_spi()

        print()
        print("Flash complete.")
        print("RESET is released. Target should be running.")
        if not args.no_target_power:
            print("AD3 supplies remain enabled until cleanup or process exit.")

        if not args.no_target_power:
            analogio_status_report(dwf, hdwf)

        if not args.no_hold:
            print("Holding this script open.")
            if not args.no_target_power:
                print("AD3 supplies are kept alive while this process remains open.")
            print("Press Ctrl+C when done.")
            while True:
                time.sleep(1)

    except KeyboardInterrupt:
        print("\nInterrupted.")

    finally:
        print("Closing AD3. Supplies will be released by the WaveForms device handle.")

        try:
            dwf.FDwfDeviceClose(hdwf)
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}")
        sys.exit(1)
