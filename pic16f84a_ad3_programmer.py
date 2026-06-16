# pic16f84a_ad3_programmer.py
#
# Read / dump / flash / verify / run-clock PIC16F84A using Analog Discovery 3.
#
# Programmer wiring:
#   AD3 DIO0 -> VPP_ENABLE / 12 V MCLR switch control
#   AD3 DIO1 -> PIC RB6/PGC pin 12 through series resistor
#   AD3 DIO2 -> PIC RB7/PGD pin 13 through 3.3k
#   AD3 DIO3 -> PIC OSC1/CLKIN pin 16 through 1k
#   AD3 GND  -> common GND
#
#   PIC pin 14 VDD -> AD3 V+ / target VDD
#   PIC pin 5  VSS -> GND
#   PIC pin 4  MCLR/VPP -> switched VPP node, normal-high idle / 12 V programming
#
# Button-timer firmware wiring:
#   LED active-low:
#       PIC VDD -> 470 ohm -> LED anode
#       LED cathode -> PIC RB0 / pin 6
#
#   Button active-high:
#       PIC VDD -> button -> PIC RB1 / pin 7
#       PIC RB1 / pin 7 -> 10k -> GND
#
# Example commands:
#   python pic16f84a_ad3_programmer.py
#   python pic16f84a_ad3_programmer.py --dump
#   python pic16f84a_ad3_programmer.py --emit-button-timer-hex button_timer.hex
#   python pic16f84a_ad3_programmer.py --hex-info button_timer.hex
#   python pic16f84a_ad3_programmer.py --flash-hex button_timer.hex --yes
#   python pic16f84a_ad3_programmer.py --verify-hex button_timer.hex
#   python pic16f84a_ad3_programmer.py --run-clock --clock-hz 100000

import sys
import time
import argparse
import re
from datetime import datetime
from ctypes import *
from pathlib import Path


# ------------------------------------------------------------
# DWF loading
# ------------------------------------------------------------

def load_dwf():
    if sys.platform.startswith("win"):
        return cdll.dwf
    elif sys.platform.startswith("darwin"):
        return cdll.LoadLibrary("/Library/Frameworks/dwf.framework/dwf")
    else:
        return cdll.LoadLibrary("libdwf.so")


dwf = None
HDWF_NONE = c_int(0)


def ensure_dwf_loaded():
    global dwf
    if dwf is None:
        dwf = load_dwf()
    return dwf


# ------------------------------------------------------------
# AD3 DIO mapping
# ------------------------------------------------------------

DIO_VPP = 0  # AD3 DIO0 -> VPP enable transistor
DIO_PGC = 1  # AD3 DIO1 -> PIC RB6/PGC
DIO_PGD = 2  # AD3 DIO2 -> PIC RB7/PGD
DIO_CLK = 3  # AD3 DIO3 -> OSC1/CLKIN runtime clock

BIT_VPP = 1 << DIO_VPP
BIT_PGC = 1 << DIO_PGC
BIT_PGD = 1 << DIO_PGD
BIT_CLK = 1 << DIO_CLK

HALF_PERIOD_S = 5e-6
INTER_COMMAND_DELAY_S = 5e-6
PROGRAM_WAIT_S = 0.012
BULK_ERASE_WAIT_S = 0.020

# DigitalOut constants
DWF_DIGITALOUT_TYPE_PULSE = 0
DWF_DIGITALOUT_IDLE_LOW = 1

PIC16F84A_PROGRAM_WORDS = 1024
PIC16F84A_LAST_PROGRAM_ADDR = 0x03FF
PIC16F84A_CONFIG_START = 0x2000
PIC16F84A_CONFIG_END = 0x2007
ERASED_WORD = 0x3FFF


# ------------------------------------------------------------
# Tiny PIC assembler helpers
# ------------------------------------------------------------

PORTB = 0x06
STATUS = 0x03
Z_BIT = 2

COUNT = 0x0C
DLY1 = 0x0D
DLY2 = 0x0E


def MOVLW(k):
    return 0x3000 | (k & 0xFF)


def MOVWF(f):
    return 0x0080 | (f & 0x7F)


def MOVF(f, d=1):
    return 0x0800 | ((d & 1) << 7) | (f & 0x7F)


def INCF(f, d=1):
    return 0x0A00 | ((d & 1) << 7) | (f & 0x7F)


def DECFSZ(f, d=1):
    return 0x0B00 | ((d & 1) << 7) | (f & 0x7F)


def BCF(f, b):
    return 0x1000 | ((b & 7) << 7) | (f & 0x7F)


def BSF(f, b):
    return 0x1400 | ((b & 7) << 7) | (f & 0x7F)


def BTFSC(f, b):
    return 0x1800 | ((b & 7) << 7) | (f & 0x7F)


def BTFSS(f, b):
    return 0x1C00 | ((b & 7) << 7) | (f & 0x7F)


def GOTO(addr):
    return 0x2800 | (addr & 0x7FF)


def CALL(addr):
    return 0x2000 | (addr & 0x7FF)


def RETURN():
    return 0x0008


def TRIS(f):
    # Legacy TRIS instruction. PORTB = 0x06 -> 0x0066.
    return 0x0060 | (f & 0x07)


class MiniPicAsm:
    def __init__(self):
        self.words = []
        self.labels = {}
        self.fixups = []

    def addr(self):
        return len(self.words)

    def label(self, name):
        self.labels[name] = self.addr()

    def emit(self, word):
        self.words.append(word & 0x3FFF)

    def goto(self, label):
        self.fixups.append((self.addr(), "goto", label))
        self.words.append(0x3FFF)

    def call(self, label):
        self.fixups.append((self.addr(), "call", label))
        self.words.append(0x3FFF)

    def resolve(self):
        for idx, kind, label in self.fixups:
            if label not in self.labels:
                raise ValueError(f"Unknown label: {label}")

            target = self.labels[label]

            if kind == "goto":
                self.words[idx] = GOTO(target)
            elif kind == "call":
                self.words[idx] = CALL(target)
            else:
                raise ValueError(f"Unknown fixup kind: {kind}")

        return self.words


BUTTON_TIMER_ASM = """
; PIC16F84A button timer test
;
; LED:
;   RB0 active-low LED
;   RB0 = 0 -> LED on
;   RB0 = 1 -> LED off
;
; Button:
;   RB1 active-high button
;   RB1 = 1 -> pressed
;   RB1 = 0 -> released
;
; Behavior:
;   Wait for button press.
;   Count how long it is held using repeated delay ticks.
;   After release, turn LED on for the same number of ticks.
;   Repeat forever.
;
; RAM:
;   0x0C COUNT
;   0x0D DLY1
;   0x0E DLY2

        movlw   0xFE
        tris    PORTB       ; RB0 output, RB1-RB7 inputs

        movlw   0x01
        movwf   PORTB       ; LED off

wait_press:
        btfss   PORTB, 1    ; skip next if button pressed
        goto    wait_press

        movlw   0x00
        movwf   COUNT

measure_loop:
        call    tick_delay
        incf    COUNT, f
        btfsc   PORTB, 1    ; skip next if released
        goto    measure_loop

        bcf     PORTB, 0    ; LED on

play_loop:
        movf    COUNT, f    ; update Z
        btfsc   STATUS, Z   ; if COUNT != 0, skip goto led_off
        goto    led_off

        call    tick_delay
        decfsz  COUNT, f
        goto    play_loop

led_off:
        bsf     PORTB, 0    ; LED off
        goto    wait_press

tick_delay:
        movlw   0x20
        movwf   DLY1

delay_outer:
        movlw   0xFF
        movwf   DLY2

delay_inner:
        decfsz  DLY2, f
        goto    delay_inner
        decfsz  DLY1, f
        goto    delay_outer
        return
"""


def build_button_timer_program():
    p = MiniPicAsm()

    # Init: RB0 output, RB1-RB7 inputs.
    p.emit(MOVLW(0xFE))
    p.emit(TRIS(PORTB))

    # LED off: active-low LED on RB0, so drive RB0 high.
    p.emit(MOVLW(0x01))
    p.emit(MOVWF(PORTB))

    p.label("wait_press")
    p.emit(BTFSS(PORTB, 1))
    p.goto("wait_press")

    p.emit(MOVLW(0x00))
    p.emit(MOVWF(COUNT))

    p.label("measure_loop")
    p.call("tick_delay")
    p.emit(INCF(COUNT, 1))
    p.emit(BTFSC(PORTB, 1))
    p.goto("measure_loop")

    # LED on.
    p.emit(BCF(PORTB, 0))

    p.label("play_loop")
    p.emit(MOVF(COUNT, 1))
    p.emit(BTFSC(STATUS, Z_BIT))
    p.goto("led_off")

    p.call("tick_delay")
    p.emit(DECFSZ(COUNT, 1))
    p.goto("play_loop")

    p.label("led_off")
    p.emit(BSF(PORTB, 0))
    p.goto("wait_press")

    p.label("tick_delay")
    p.emit(MOVLW(0x20))
    p.emit(MOVWF(DLY1))

    p.label("delay_outer")
    p.emit(MOVLW(0xFF))
    p.emit(MOVWF(DLY2))

    p.label("delay_inner")
    p.emit(DECFSZ(DLY2, 1))
    p.goto("delay_inner")
    p.emit(DECFSZ(DLY1, 1))
    p.goto("delay_outer")
    p.emit(RETURN())

    return p.resolve()


def print_program_listing(words):
    print("\nButton-timer firmware assembly:")
    print(BUTTON_TIMER_ASM.strip())

    print("\nGenerated program words:")
    for addr, word in enumerate(words):
        print(f"  0x{addr:04X}: 0x{word:04X}")


# ------------------------------------------------------------
# Intel HEX / simple word-file helpers
# ------------------------------------------------------------

def intel_hex_line(addr, rectype, data):
    if not (0 <= addr <= 0xFFFF):
        raise ValueError(f"Intel HEX address out of range: 0x{addr:X}")
    count = len(data)
    record = [count, (addr >> 8) & 0xFF, addr & 0xFF, rectype & 0xFF] + [b & 0xFF for b in data]
    checksum = (-sum(record)) & 0xFF
    return ":" + "".join(f"{b:02X}" for b in record) + f"{checksum:02X}"


def write_intel_hex_pic14(words_by_addr, path):
    """
    Write PIC14 words to Intel HEX using byte addressing:
      byte_addr = word_addr * 2
      low byte first, high byte second.
    """
    byte_map = {}

    for word_addr, word in sorted(words_by_addr.items()):
        if not (0 <= word_addr <= 0x3FFF):
            raise ValueError(f"Word address out of supported HEX writer range: 0x{word_addr:04X}")
        word &= 0x3FFF
        byte_addr = word_addr * 2
        byte_map[byte_addr] = word & 0xFF
        byte_map[byte_addr + 1] = (word >> 8) & 0x3F

    lines = []
    if byte_map:
        addrs = sorted(byte_map)
        chunk = []
        chunk_start = None
        last_addr = None

        def flush_chunk():
            if chunk:
                lines.append(intel_hex_line(chunk_start, 0x00, chunk.copy()))

        for addr in addrs:
            if chunk_start is None:
                chunk_start = addr
                last_addr = addr - 1

            if addr != last_addr + 1 or len(chunk) >= 16:
                flush_chunk()
                chunk = []
                chunk_start = addr

            chunk.append(byte_map[addr])
            last_addr = addr

        flush_chunk()

    lines.append(intel_hex_line(0x0000, 0x01, []))

    with open(path, "w", encoding="utf-8") as f:
        for line in lines:
            f.write(line + "\n")


def parse_intel_hex_pic14(path):
    """
    Parse Intel HEX into {pic_word_address: word14}.

    Assumes normal PIC14 Intel HEX byte storage:
      byte address = word address * 2
      bytes are low-byte, high-byte.

    Examples:
      word 0x30FE at PIC address 0x0000 appears as bytes FE 30 at HEX byte address 0x0000.
      config word 0x2007 appears at HEX byte address 0x400E.
    """
    byte_map = {}
    upper_addr = 0
    saw_eof = False

    with open(path, "r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, start=1):
            line = line.strip()
            if not line:
                continue
            if not line.startswith(":"):
                raise ValueError(f"{path}:{line_no}: missing ':'")

            try:
                raw = bytes.fromhex(line[1:])
            except ValueError as e:
                raise ValueError(f"{path}:{line_no}: invalid hex characters") from e

            if len(raw) < 5:
                raise ValueError(f"{path}:{line_no}: record too short")

            count = raw[0]
            if len(raw) != 5 + count:
                raise ValueError(f"{path}:{line_no}: byte count mismatch")

            addr = (raw[1] << 8) | raw[2]
            rectype = raw[3]
            data = raw[4:4 + count]
            checksum = raw[4 + count]

            if ((sum(raw[:-1]) + checksum) & 0xFF) != 0:
                raise ValueError(f"{path}:{line_no}: bad Intel HEX checksum")

            if rectype == 0x00:  # data
                base = upper_addr + addr
                for i, b in enumerate(data):
                    byte_map[base + i] = b

            elif rectype == 0x01:  # EOF
                saw_eof = True
                break

            elif rectype == 0x02:  # extended segment address
                if count != 2:
                    raise ValueError(f"{path}:{line_no}: bad extended segment record")
                upper_addr = ((data[0] << 8) | data[1]) << 4

            elif rectype == 0x04:  # extended linear address
                if count != 2:
                    raise ValueError(f"{path}:{line_no}: bad extended linear record")
                upper_addr = ((data[0] << 8) | data[1]) << 16

            elif rectype in (0x03, 0x05):
                print(f"Warning: ignoring Intel HEX start-address record type 0x{rectype:02X} on line {line_no}")

            else:
                print(f"Warning: ignoring Intel HEX record type 0x{rectype:02X} on line {line_no}")

    if not saw_eof:
        print("Warning: Intel HEX file had no EOF record")

    words = {}
    for byte_addr in sorted(byte_map):
        if byte_addr & 1:
            continue
        low = byte_map.get(byte_addr, 0xFF)
        high = byte_map.get(byte_addr + 1, 0x3F)
        word_addr = byte_addr // 2
        word = (low | (high << 8)) & 0x3FFF
        words[word_addr] = word

    return words


def parse_words_file(path):
    """
    Parse simple text word files containing lines like:
      0x0000: 0x30FE
      0001 0066
    Ignores comments and section headers.
    """
    words = {}
    pattern = re.compile(r"(?:0x)?([0-9A-Fa-f]{1,4})\s*:?\s+(?:0x)?([0-9A-Fa-f]{1,4})")

    with open(path, "r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, start=1):
            line = line.split("#", 1)[0].strip()
            if not line or line.startswith("["):
                continue
            m = pattern.search(line)
            if not m:
                continue
            addr = int(m.group(1), 16)
            word = int(m.group(2), 16) & 0x3FFF
            words[addr] = word

    return words


def split_pic16f84a_words(words_by_addr, source_name="input"):
    program = {}
    config = {}
    outside = {}

    for addr, word in sorted(words_by_addr.items()):
        word &= 0x3FFF
        if 0 <= addr <= PIC16F84A_LAST_PROGRAM_ADDR:
            program[addr] = word
        elif PIC16F84A_CONFIG_START <= addr <= PIC16F84A_CONFIG_END:
            config[addr] = word
        else:
            outside[addr] = word

    if config:
        print(f"Warning: {source_name} contains config/ID words 0x2000-0x2007; this script skips them by default.")
        for addr, word in config.items():
            print(f"  skipped config 0x{addr:04X}: 0x{word:04X}")

    if outside:
        print(f"Warning: {source_name} contains addresses outside PIC16F84A program/config memory; skipped.")
        preview = list(outside.items())[:12]
        for addr, word in preview:
            print(f"  skipped outside 0x{addr:04X}: 0x{word:04X}")
        if len(outside) > len(preview):
            print(f"  ... plus {len(outside) - len(preview)} more")

    return program, config, outside


def program_dict_to_image(program_words):
    image = [ERASED_WORD] * PIC16F84A_PROGRAM_WORDS
    if not program_words:
        return image, -1

    max_addr = max(program_words)
    if max_addr > PIC16F84A_LAST_PROGRAM_ADDR:
        raise ValueError(f"Program address too large for PIC16F84A: 0x{max_addr:04X}")

    for addr, word in program_words.items():
        if not (0 <= addr <= PIC16F84A_LAST_PROGRAM_ADDR):
            continue
        image[addr] = word & 0x3FFF

    return image, max_addr


def summarize_program_words(program_words, label="program"):
    if not program_words:
        print(f"{label}: no program words")
        return

    non_erased = {a: w for a, w in program_words.items() if (w & 0x3FFF) != ERASED_WORD}
    print(f"{label}: {len(program_words)} word address(es), {len(non_erased)} non-erased word(s)")
    print(f"  range: 0x{min(program_words):04X}..0x{max(program_words):04X}")
    print("  first non-erased words:")
    for addr, word in list(sorted(non_erased.items()))[:24]:
        print(f"    0x{addr:04X}: 0x{word:04X}")
    if len(non_erased) > 24:
        print(f"    ... plus {len(non_erased) - 24} more")


# ------------------------------------------------------------
# AD3 AnalogIO supply helpers
# ------------------------------------------------------------

def enable_ad3_vplus_5v(hdwf, vplus=5.0):
    dwf_lib = ensure_dwf_loaded()
    print(f"Configuring AD3 V+ supply: {vplus:.3f} V")

    dwf_lib.FDwfAnalogIOEnableSet(hdwf, c_int(0))
    dwf_lib.FDwfAnalogIOConfigure(hdwf)
    time.sleep(0.05)

    # channel 0 = V+
    # node 0 = enable
    # node 1 = voltage
    dwf_lib.FDwfAnalogIOChannelNodeSet(hdwf, c_int(0), c_int(0), c_double(1.0))
    dwf_lib.FDwfAnalogIOChannelNodeSet(hdwf, c_int(0), c_int(1), c_double(vplus))

    dwf_lib.FDwfAnalogIOEnableSet(hdwf, c_int(1))
    dwf_lib.FDwfAnalogIOConfigure(hdwf)

    time.sleep(0.25)

    print("AD3 V+ commanded on.")
    print("DMM check:")
    print("  black probe -> AD3 GND / PIC VSS")
    print("  red probe   -> PIC pin 14 VDD should be valid target VDD")


def disable_ad3_supplies(hdwf):
    try:
        dwf_lib = ensure_dwf_loaded()
        print("Disabling AD3 supplies.")
        dwf_lib.FDwfAnalogIOEnableSet(hdwf, c_int(0))
        dwf_lib.FDwfAnalogIOConfigure(hdwf)
        time.sleep(0.05)
    except Exception:
        pass


def analogio_status_report(hdwf):
    dwf_lib = ensure_dwf_loaded()
    print("\nAnalogIO status/readback:")

    try:
        dwf_lib.FDwfAnalogIOStatus(hdwf)
    except Exception:
        print("  FDwfAnalogIOStatus call failed/unsupported.")
        return

    try:
        master = c_bool()
        dwf_lib.FDwfAnalogIOEnableStatus(hdwf, byref(master))
        print(f"  master enable: {bool(master.value)}")
    except Exception:
        print("  master enable: unavailable")

    try:
        value = c_double()

        dwf_lib.FDwfAnalogIOChannelNodeStatus(hdwf, c_int(0), c_int(0), byref(value))
        print(f"  V+ enable node: {value.value:.6f}")

        dwf_lib.FDwfAnalogIOChannelNodeStatus(hdwf, c_int(0), c_int(1), byref(value))
        print(f"  V+ voltage node: {value.value:.6f}")

    except Exception:
        print("  V+ readback unavailable")


# ------------------------------------------------------------
# AD3 DigitalOut clock helper for PIC runtime oscillator
# ------------------------------------------------------------

def start_dio3_clock(hdwf, hz=100_000.0):
    """
    Generate a continuous square wave on AD3 DIO3 using DigitalOut.
    DIO3 should be wired through about 1k to PIC OSC1/CLKIN pin 16.
    """
    dwf_lib = ensure_dwf_loaded()
    hz_sys = c_double()
    dwf_lib.FDwfDigitalOutInternalClockInfo(hdwf, byref(hz_sys))

    if hz_sys.value <= 0:
        raise RuntimeError("Could not read AD3 DigitalOut internal clock.")

    # Pulse output frequency is approximately:
    #   f = internal_clock / (divider * (low_count + high_count))
    # with low_count = 1 and high_count = 1 for 50% duty.
    divider = int(round(hz_sys.value / (2.0 * hz)))
    divider = max(1, divider)

    actual_hz = hz_sys.value / (2.0 * divider)

    print("\nStarting AD3 DIO3 runtime clock:")
    print(f"  requested: {hz:.3f} Hz")
    print(f"  internal:  {hz_sys.value:.3f} Hz")
    print(f"  divider:   {divider}")
    print(f"  actual:    {actual_hz:.3f} Hz")
    print("  DIO3 -> 1k -> PIC OSC1/CLKIN pin 16")

    dwf_lib.FDwfDigitalOutReset(hdwf)

    idx = c_int(DIO_CLK)

    dwf_lib.FDwfDigitalOutEnableSet(hdwf, idx, c_int(1))
    dwf_lib.FDwfDigitalOutTypeSet(hdwf, idx, c_int(DWF_DIGITALOUT_TYPE_PULSE))
    dwf_lib.FDwfDigitalOutIdleSet(hdwf, idx, c_int(DWF_DIGITALOUT_IDLE_LOW))

    dwf_lib.FDwfDigitalOutDividerSet(hdwf, idx, c_uint(divider))
    dwf_lib.FDwfDigitalOutCounterSet(hdwf, idx, c_uint(1), c_uint(1))

    dwf_lib.FDwfDigitalOutConfigure(hdwf, c_int(1))

    return actual_hz


def stop_dio3_clock(hdwf):
    try:
        dwf_lib = ensure_dwf_loaded()
        print("\nStopping AD3 DIO3 runtime clock.")
        dwf_lib.FDwfDigitalOutEnableSet(hdwf, c_int(DIO_CLK), c_int(0))
        dwf_lib.FDwfDigitalOutConfigure(hdwf, c_int(1))
        time.sleep(0.05)
    except Exception:
        pass


# ------------------------------------------------------------
# AD3 DigitalIO wrapper
# ------------------------------------------------------------

class AD3DigitalIO:
    def __init__(self, keep_power=False):
        self.hdwf = c_int()
        self.output_enable = 0
        self.output_value = 0
        self.keep_power = keep_power

    def open(self):
        dwf_lib = ensure_dwf_loaded()
        if not dwf_lib.FDwfDeviceOpen(c_int(-1), byref(self.hdwf)):
            err = create_string_buffer(512)
            dwf_lib.FDwfGetLastErrorMsg(err)
            raise RuntimeError("FDwfDeviceOpen failed: " + err.value.decode(errors="ignore"))

        if self.hdwf.value == HDWF_NONE.value:
            raise RuntimeError("No AD3/DWF device opened.")

        print(f"Opened DWF device handle {self.hdwf.value}")

        enable_ad3_vplus_5v(self.hdwf, 5.0)
        analogio_status_report(self.hdwf)

        dwf_lib.FDwfDigitalIOReset(self.hdwf)

        self.output_enable = BIT_VPP | BIT_PGC | BIT_PGD | BIT_CLK
        self.output_value = 0
        self.apply()

    def close(self):
        try:
            stop_dio3_clock(self.hdwf)
            self.safe_off()

            if self.hdwf.value != HDWF_NONE.value and not self.keep_power:
                disable_ad3_supplies(self.hdwf)
        finally:
            if self.hdwf.value != HDWF_NONE.value:
                dwf_lib = ensure_dwf_loaded()
                dwf_lib.FDwfDeviceClose(self.hdwf)
                self.hdwf = c_int(0)

    def apply(self):
        dwf_lib = ensure_dwf_loaded()
        dwf_lib.FDwfDigitalIOOutputEnableSet(self.hdwf, c_uint(self.output_enable))
        dwf_lib.FDwfDigitalIOOutputSet(self.hdwf, c_uint(self.output_value))
        dwf_lib.FDwfDigitalIOConfigure(self.hdwf)

    def set_bits(self, mask):
        self.output_value |= mask
        self.apply()

    def clear_bits(self, mask):
        self.output_value &= ~mask
        self.apply()

    def read_raw(self):
        dwf_lib = ensure_dwf_loaded()
        value = c_uint()
        dwf_lib.FDwfDigitalIOStatus(self.hdwf)
        dwf_lib.FDwfDigitalIOInputStatus(self.hdwf, byref(value))
        return value.value

    def read_bit(self, bit):
        return 1 if (self.read_raw() & (1 << bit)) else 0

    def pgd_output(self):
        self.output_enable |= BIT_PGD
        self.apply()

    def pgd_input(self):
        self.output_enable &= ~BIT_PGD
        self.apply()

    def safe_off(self):
        # VPP off, PGC low, PGD low, OSC clock low.
        self.output_enable = BIT_VPP | BIT_PGC | BIT_PGD | BIT_CLK
        self.output_value = 0
        self.apply()

    def prepare_pic_run_mode(self):
        """
        Leave VPP off, release RB6/RB7/OSC1 from DigitalIO,
        and let DigitalOut own DIO3.
        """
        print("\nPreparing PIC run mode:")
        print("  DIO0 low -> VPP switch off")
        print("  releasing DIO1/RB6, DIO2/RB7, DIO3/OSC1 from DigitalIO")

        # Only keep DIO0 actively driven low for VPP off.
        # Release PGC, PGD, and CLK so DigitalOut can own DIO3.
        self.output_enable = BIT_VPP
        self.output_value = 0
        self.apply()
        time.sleep(0.05)


# ------------------------------------------------------------
# PIC16F84A serial programming protocol
# ------------------------------------------------------------

class PIC16F84AProgrammer:
    CMD_LOAD_CONFIG = 0x00
    CMD_LOAD_PROGRAM = 0x02
    CMD_READ_PROGRAM = 0x04
    CMD_INCREMENT = 0x06
    CMD_BEGIN_ERASE_PROGRAM = 0x08
    CMD_BEGIN_PROGRAM_ONLY = 0x18
    CMD_LOAD_DATA_MEMORY = 0x03
    CMD_READ_DATA_MEMORY = 0x05
    CMD_BULK_ERASE_PROGRAM = 0x09
    CMD_BULK_ERASE_DATA = 0x0B

    def __init__(self, io: AD3DigitalIO):
        self.io = io

    def delay_half(self):
        time.sleep(HALF_PERIOD_S)

    def clock_high(self):
        self.io.set_bits(BIT_PGC)
        self.delay_half()

    def clock_low(self):
        self.io.clear_bits(BIT_PGC)
        self.delay_half()

    def set_pgd(self, bit):
        if bit:
            self.io.set_bits(BIT_PGD)
        else:
            self.io.clear_bits(BIT_PGD)
        self.delay_half()

    def pulse_clock_latch_on_falling(self):
        self.clock_high()
        self.clock_low()

    def send_command(self, cmd6):
        self.io.pgd_output()

        for i in range(6):
            bit = (cmd6 >> i) & 1
            self.set_pgd(bit)
            self.pulse_clock_latch_on_falling()

        self.set_pgd(0)
        time.sleep(INTER_COMMAND_DELAY_S)

    def send_data_word(self, word14):
        self.io.pgd_output()

        # Start bit
        self.set_pgd(0)
        self.pulse_clock_latch_on_falling()

        # 14 data bits, LSB first
        for i in range(14):
            bit = (word14 >> i) & 1
            self.set_pgd(bit)
            self.pulse_clock_latch_on_falling()

        # Stop bit
        self.set_pgd(0)
        self.pulse_clock_latch_on_falling()

        time.sleep(INTER_COMMAND_DELAY_S)

    def read_data_word_after_read_command(self, show_raw=True):
        self.io.pgd_input()
        time.sleep(INTER_COMMAND_DELAY_S)

        word = 0
        raw_bits = []

        for cycle in range(1, 17):
            self.io.set_bits(BIT_PGC)
            time.sleep(HALF_PERIOD_S)

            bit = self.io.read_bit(DIO_PGD)
            raw_bits.append(bit)

            if 2 <= cycle <= 15:
                word |= (bit << (cycle - 2))

            self.io.clear_bits(BIT_PGC)
            time.sleep(HALF_PERIOD_S)

        self.io.pgd_output()
        self.set_pgd(0)
        time.sleep(INTER_COMMAND_DELAY_S)

        if show_raw:
            bit_string = "".join(str(b) for b in raw_bits)
            print(f"    read raw 16 cycles: {bit_string}")

        return word & 0x3FFF

    def read_program_word(self, show_raw=True):
        self.send_command(self.CMD_READ_PROGRAM)
        return self.read_data_word_after_read_command(show_raw=show_raw)

    def increment_address(self, n=1):
        for _ in range(n):
            self.send_command(self.CMD_INCREMENT)

    def load_configuration_mode(self):
        self.send_command(self.CMD_LOAD_CONFIG)
        self.send_data_word(0x3FFF)

    def enter_programming_mode(self):
        print("\nEntering PIC Program/Verify mode...")

        self.io.safe_off()
        time.sleep(0.05)

        self.io.pgd_output()
        self.io.clear_bits(BIT_PGC | BIT_PGD | BIT_CLK)
        time.sleep(0.001)

        print("Raising VPP: DIO0 high. MCLR/VPP should go to ~12 V.")
        self.io.set_bits(BIT_VPP)
        time.sleep(0.02)

    def exit_programming_mode(self):
        print("\nExiting Program/Verify mode: VPP off.")
        self.io.clear_bits(BIT_VPP)
        self.io.pgd_output()
        self.io.clear_bits(BIT_PGC | BIT_PGD | BIT_CLK)
        time.sleep(0.05)

    def bulk_erase_user_program_memory(self):
        print("\nBulk erasing user program memory...")

        self.send_command(self.CMD_LOAD_PROGRAM)
        self.send_data_word(0x3FFF)

        self.send_command(self.CMD_BULK_ERASE_PROGRAM)
        self.send_command(self.CMD_BEGIN_ERASE_PROGRAM)

        time.sleep(BULK_ERASE_WAIT_S)
        print("Bulk erase command completed.")

    def program_current_word(self, word14):
        word14 &= 0x3FFF

        self.send_command(self.CMD_LOAD_PROGRAM)
        self.send_data_word(word14)

        self.send_command(self.CMD_BEGIN_PROGRAM_ONLY)
        time.sleep(PROGRAM_WAIT_S)

    def program_image_from_zero(self, image, end_addr):
        print(f"\nProgramming image from 0x0000 to 0x{end_addr:04X}...")

        if end_addr < 0:
            print("No program words to flash.")
            return

        for addr in range(end_addr + 1):
            word = image[addr] & 0x3FFF

            if word != ERASED_WORD:
                self.program_current_word(word)

                actual = self.read_program_word(show_raw=False)
                if actual != word:
                    raise RuntimeError(
                        f"Verify failed at 0x{addr:04X}: expected 0x{word:04X}, got 0x{actual:04X}"
                    )

                print(f"  0x{addr:04X}: programmed 0x{word:04X}")

            if addr != end_addr:
                self.increment_address()

        print("Programming pass complete.")

    def verify_program_words_from_zero(self, expected_words, end_addr=None):
        if not expected_words:
            print("\nNo words to verify.")
            return

        if end_addr is None:
            end_addr = max(expected_words)

        print(f"\nVerifying expected words from 0x0000 to 0x{end_addr:04X}...")
        errors = []

        for addr in range(end_addr + 1):
            actual = self.read_program_word(show_raw=False)

            if addr in expected_words:
                expected = expected_words[addr] & 0x3FFF
                if actual != expected:
                    errors.append((addr, expected, actual))
                    print(f"  ERROR 0x{addr:04X}: expected 0x{expected:04X}, got 0x{actual:04X}")
                elif len(expected_words) <= 64 or addr % 16 == 0:
                    print(f"  verified 0x{addr:04X}: 0x{actual:04X}")

            if addr != end_addr:
                self.increment_address()

        if errors:
            raise RuntimeError(f"Verify failed with {len(errors)} error(s).")

        print("Verify passed.")

    def verify_image_from_zero(self, image, end_addr):
        expected = {addr: image[addr] & 0x3FFF for addr in range(end_addr + 1)}
        self.verify_program_words_from_zero(expected, end_addr=end_addr)

    def read_basic_info(self):
        print("\nReading user program memory at 0x0000...")
        w0 = self.read_program_word(show_raw=True)
        print(f"  PM[0x0000] = 0x{w0:04X}")

        print("\nEntering configuration memory at 0x2000...")
        self.load_configuration_mode()

        for addr in range(0x2000, 0x2004):
            print(f"\nReading ID location 0x{addr:04X}...")
            w = self.read_program_word(show_raw=True)
            print(f"  ID[0x{addr:04X}] = 0x{w:04X}")
            self.increment_address()

        self.increment_address(2)

        print("\nReading device ID 0x2006...")
        dev_id = self.read_program_word(show_raw=True)
        print(f"  DEV_ID[0x2006] = 0x{dev_id:04X}")

        self.increment_address()

        print("\nReading config word 0x2007...")
        config = self.read_program_word(show_raw=True)
        print(f"  CONFIG[0x2007] = 0x{config:04X}")

    def dump_program_memory(self, count=1024):
        print(f"\nDumping {count} program memory words from 0x0000...")

        words = []

        for addr in range(count):
            w = self.read_program_word(show_raw=False)
            words.append(w)

            if addr % 64 == 0:
                print(f"  reached 0x{addr:04X}, word = 0x{w:04X}")

            if addr != count - 1:
                self.increment_address()

        print("Program memory dump complete.")
        return words

    def dump_config_memory(self):
        print("\nDumping config/ID memory from 0x2000 to 0x2007...")

        self.load_configuration_mode()

        config_words = []

        for offset in range(8):
            addr = 0x2000 + offset
            w = self.read_program_word(show_raw=False)
            config_words.append(w)
            print(f"  0x{addr:04X}: 0x{w:04X}")

            if offset != 7:
                self.increment_address()

        print("Config/ID memory dump complete.")
        return config_words

    def dump_all(self, output_path):
        program_words = self.dump_program_memory(1024)
        config_words = self.dump_config_memory()

        print(f"\nSaving dump to: {output_path}")

        with open(output_path, "w", encoding="utf-8") as f:
            f.write("# PIC16F84A memory dump\n")
            f.write("# Generated by AD3 PIC16F84A programmer script\n")
            f.write("#\n")
            f.write("# Program memory is 14-bit words.\n")
            f.write("# Config/ID memory is shown separately.\n\n")

            f.write("[program_memory]\n")
            for addr, word in enumerate(program_words):
                f.write(f"0x{addr:04X}: 0x{word:04X}\n")

            f.write("\n[config_memory]\n")
            for offset, word in enumerate(config_words):
                addr = 0x2000 + offset
                f.write(f"0x{addr:04X}: 0x{word:04X}\n")

            f.write("\n[summary]\n")
            f.write(f"device_id_0x2006: 0x{config_words[6]:04X}\n")
            f.write(f"config_word_0x2007: 0x{config_words[7]:04X}\n")

        print("Dump saved.")
        print(f"  Device ID:   0x{config_words[6]:04X}")
        print(f"  Config word: 0x{config_words[7]:04X}")


# ------------------------------------------------------------
# Main
# ------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="PIC16F84A AD3 reader/dumper/flasher/verify/runtime-clock tool."
    )

    parser.add_argument(
        "--dump",
        nargs="?",
        const="auto",
        default=None,
        help=(
            "Dump full PIC16F84A program/config memory to a text file. "
            "Optionally provide output path."
        ),
    )

    parser.add_argument(
        "--flash-button-timer",
        action="store_true",
        help="Bulk erase user program memory and flash the built-in RB1 button/RB0 LED timer firmware.",
    )

    parser.add_argument(
        "--emit-button-timer-hex",
        nargs="?",
        const="button_timer.hex",
        default=None,
        help="Write the built-in button-timer firmware as a PIC14 Intel HEX file and exit.",
    )

    parser.add_argument(
        "--hex-info",
        metavar="PATH",
        default=None,
        help="Parse a PIC14 Intel HEX file, print what would be programmed, and exit without opening the AD3.",
    )

    parser.add_argument(
        "--flash-hex",
        metavar="PATH",
        default=None,
        help="Bulk erase user program memory, flash a PIC14 Intel HEX file, and verify it.",
    )

    parser.add_argument(
        "--verify-hex",
        metavar="PATH",
        default=None,
        help="Verify current PIC program memory against a PIC14 Intel HEX file without erasing/programming.",
    )

    parser.add_argument(
        "--flash-words",
        metavar="PATH",
        default=None,
        help="Bulk erase user program memory, flash a simple text word file, and verify it.",
    )

    parser.add_argument(
        "--verify-words",
        metavar="PATH",
        default=None,
        help="Verify current PIC program memory against a simple text word file.",
    )

    parser.add_argument(
        "--run-clock",
        action="store_true",
        help="Power the PIC, keep VPP off, and generate a runtime clock on DIO3/OSC1.",
    )

    parser.add_argument(
        "--clock-hz",
        type=float,
        default=100_000.0,
        help="Runtime clock frequency for DIO3/OSC1 when using --run-clock.",
    )

    parser.add_argument(
        "--clock-seconds",
        type=float,
        default=None,
        help="Optional number of seconds to run the DIO3 clock before stopping.",
    )

    parser.add_argument(
        "--yes",
        action="store_true",
        help="Skip erase confirmation prompt for flashing.",
    )

    parser.add_argument(
        "--no-prompt",
        action="store_true",
        help="Do not wait for Enter before entering programming mode.",
    )

    parser.add_argument(
        "--keep-power",
        action="store_true",
        help="Leave AD3 V+ enabled after script exits. DIO lines are still placed safe/off.",
    )

    args = parser.parse_args()

    # Offline/no-AD3 utilities first.
    if args.emit_button_timer_hex:
        words = {addr: word for addr, word in enumerate(build_button_timer_program())}
        write_intel_hex_pic14(words, args.emit_button_timer_hex)
        print(f"Wrote built-in button-timer firmware to {args.emit_button_timer_hex}")
        summarize_program_words(words, label="button_timer.hex contents")
        return

    if args.hex_info:
        words = parse_intel_hex_pic14(args.hex_info)
        program, config, outside = split_pic16f84a_words(words, source_name=args.hex_info)
        summarize_program_words(program, label=f"{args.hex_info} program words")
        return

    if args.dump == "auto":
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        dump_path = f"pic16f84a_dump_{timestamp}.txt"
    else:
        dump_path = args.dump

    mode_flags = [
        bool(args.dump),
        args.flash_button_timer,
        bool(args.flash_hex),
        bool(args.verify_hex),
        bool(args.flash_words),
        bool(args.verify_words),
        args.run_clock,
    ]
    if sum(mode_flags) > 1:
        raise SystemExit(
            "Choose only one main mode: --dump, --flash-button-timer, --flash-hex, "
            "--verify-hex, --flash-words, --verify-words, or --run-clock."
        )

    # Prepare external image/verification data before opening AD3, so parser errors happen safely.
    external_program_words = None
    external_image = None
    external_end_addr = -1
    external_source = None

    if args.flash_hex or args.verify_hex:
        external_source = args.flash_hex or args.verify_hex
        parsed = parse_intel_hex_pic14(external_source)
        external_program_words, _, _ = split_pic16f84a_words(parsed, source_name=external_source)
        summarize_program_words(external_program_words, label=f"{external_source} program words")
        external_image, external_end_addr = program_dict_to_image(external_program_words)

    if args.flash_words or args.verify_words:
        external_source = args.flash_words or args.verify_words
        parsed = parse_words_file(external_source)
        external_program_words, _, _ = split_pic16f84a_words(parsed, source_name=external_source)
        summarize_program_words(external_program_words, label=f"{external_source} program words")
        external_image, external_end_addr = program_dict_to_image(external_program_words)

    io = AD3DigitalIO(keep_power=args.keep_power)
    pic = None
    in_programming_mode = False

    try:
        io.open()

        print("\nBefore continuing, confirm with DMM:")
        print("  PIC pin 14 VDD       = valid PIC VDD")
        print("  PIC pin 5  VSS       = GND")
        print("  PIC pin 4  MCLR/VPP  = normal-high for run, ~12 V only during programming")
        print("  PIC pin 12 RB6/PGC   = AD3 DIO1 through resistor")
        print("  PIC pin 13 RB7/PGD   = AD3 DIO2 through 3.3k")
        print("  PIC pin 16 OSC1      = AD3 DIO3 through 1k")
        print("  RB6/RB7/OSC1 are not connected to 12 V")

        if args.run_clock:
            print("\nRUN CLOCK MODE")
            print("  This does not enter programming mode.")
            print("  VPP will stay off.")
            print("  MCLR/VPP must be pulled to normal-high level.")
            print("  DIO3 will generate the OSC1 clock.")
            print("  OSC2 pin 15 can stay open when using external clock into OSC1.")

            io.prepare_pic_run_mode()
            actual_hz = start_dio3_clock(io.hdwf, args.clock_hz)

            print("\nPIC should now be running if:")
            print("  PIC VDD is valid")
            print("  MCLR/VPP is normal-high, not 12 V")
            print("  DIO3 clock reaches OSC1")
            print("  Firmware is flashed")
            print(f"\nClock running at approximately {actual_hz:.3f} Hz.")

            if args.clock_seconds is None:
                input("\nPress Enter to stop the clock and exit...")
            else:
                print(f"\nRunning clock for {args.clock_seconds:.3f} seconds...")
                time.sleep(args.clock_seconds)

            stop_dio3_clock(io.hdwf)
            return

        # Flash confirmation prompts.
        if args.flash_button_timer:
            program = build_button_timer_program()
            print_program_listing(program)
            print("\nWARNING:")
            print("  --flash-button-timer will BULK ERASE USER PROGRAM MEMORY.")
            print("  Your original fossil dump should already be saved.")
            print("  Config word is not intentionally programmed by this script.")

            if not args.yes:
                answer = input("\nType ERASE to continue flashing: ").strip()
                if answer != "ERASE":
                    print("Aborted.")
                    return

        if args.flash_hex or args.flash_words:
            print("\nWARNING:")
            print(f"  Flashing {external_source} will BULK ERASE USER PROGRAM MEMORY.")
            print("  Config/ID words are skipped by default.")
            if not args.yes:
                answer = input("\nType ERASE to continue flashing: ").strip()
                if answer != "ERASE":
                    print("Aborted.")
                    return

        if not args.no_prompt and not (args.flash_button_timer or args.flash_hex or args.flash_words):
            print("\nPress Enter to enter programming mode...")
            input()

        pic = PIC16F84AProgrammer(io)
        pic.enter_programming_mode()
        in_programming_mode = True

        if args.flash_button_timer:
            program_words = {addr: word for addr, word in enumerate(build_button_timer_program())}
            image, end_addr = program_dict_to_image(program_words)

            pic.bulk_erase_user_program_memory()

            pic.exit_programming_mode()
            in_programming_mode = False
            pic.enter_programming_mode()
            in_programming_mode = True
            pic.program_image_from_zero(image, end_addr)

            pic.exit_programming_mode()
            in_programming_mode = False
            pic.enter_programming_mode()
            in_programming_mode = True
            pic.verify_image_from_zero(image, end_addr)

            print("\nFLASH SUCCESS.")
            print("Button-timer firmware programmed and verified.")
            print("\nTo run it:")
            print("  python pic16f84a_ad3_programmer.py --run-clock --clock-hz 100000")

        elif args.flash_hex or args.flash_words:
            if not external_program_words:
                raise RuntimeError("External file contained no PIC16F84A program-memory words to flash.")

            pic.bulk_erase_user_program_memory()

            pic.exit_programming_mode()
            in_programming_mode = False
            pic.enter_programming_mode()
            in_programming_mode = True
            pic.program_image_from_zero(external_image, external_end_addr)

            pic.exit_programming_mode()
            in_programming_mode = False
            pic.enter_programming_mode()
            in_programming_mode = True
            pic.verify_program_words_from_zero(external_program_words, end_addr=external_end_addr)

            print("\nFLASH SUCCESS.")
            print(f"Programmed and verified: {external_source}")

        elif args.verify_hex or args.verify_words:
            if not external_program_words:
                raise RuntimeError("External file contained no PIC16F84A program-memory words to verify.")
            pic.verify_program_words_from_zero(external_program_words, end_addr=external_end_addr)

        elif dump_path:
            pic.dump_all(dump_path)

        else:
            pic.read_basic_info()

    except KeyboardInterrupt:
        print("\nInterrupted.")
    except Exception as e:
        print("\nERROR:", e)
    finally:
        if pic is not None and in_programming_mode:
            try:
                pic.exit_programming_mode()
            except Exception:
                pass

        io.close()

        if args.keep_power:
            print("\nNote: --keep-power was set, so AD3 V+ was left enabled if the device keeps that state.")
        else:
            print("\nDone. VPP is off. AD3 V+ has been disabled during cleanup.")


if __name__ == "__main__":
    main()
