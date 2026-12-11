"""Independent Python reference protocol checkers & ASCII/VCD waveform exporters (Gate 3A)."""

from __future__ import annotations

import os
import zlib
from typing import Dict, List, Optional, Sequence, Tuple


# ---------------------------------------------------------------------------
# Independent Reference CRC Calculators (Pure Python, bit-exact)
# ---------------------------------------------------------------------------

def usb_crc5(data11: int) -> int:
    """Compute USB 1.1 Token CRC-5 (poly 0x05, init 0x1F, LSB-first, inverted)."""
    reg = 0x1F
    for i in range(11):
        bit = (data11 >> i) & 1
        top = (reg >> 4) & 1
        reg = ((reg << 1) & 0x1F) ^ (0x05 if (top ^ bit) else 0)
    # Reflect 5-bit register and invert
    rev = 0
    for i in range(5):
        if (reg >> i) & 1:
            rev |= 1 << (4 - i)
    return rev ^ 0x1F


def usb_crc16(data: bytes) -> int:
    """Compute USB 1.1 Data CRC-16 (poly 0x8005, init 0xFFFF, LSB-first, inverted)."""
    reg = 0xFFFF
    for b in data:
        for i in range(8):
            bit = (b >> i) & 1
            lsb = reg & 1
            reg >>= 1
            if lsb ^ bit:
                reg ^= 0xA001
    return reg ^ 0xFFFF


def can_crc15(bits: Sequence[int]) -> int:
    """Compute Classic CAN CRC-15 (poly 0x4599, init 0, MSB-first)."""
    reg = 0
    for bit in bits:
        msb = (reg >> 14) & 1
        reg = ((reg << 1) & 0x7FFF) ^ (0x4599 if (msb ^ (bit & 1)) else 0)
    return reg


def canfd_crc17(bits: Sequence[int]) -> int:
    """Compute CAN-FD CRC-17 (poly 0x1685B, init 0x10000, MSB-first)."""
    reg = 0x10000
    for bit in bits:
        msb = (reg >> 16) & 1
        reg = ((reg << 1) & 0x1FFFF) ^ (0x1685B if (msb ^ (bit & 1)) else 0)
    return reg


def canfd_crc21(bits: Sequence[int]) -> int:
    """Compute CAN-FD CRC-21 (poly 0x102899, init 0x100000, MSB-first)."""
    reg = 0x100000
    for bit in bits:
        msb = (reg >> 20) & 1
        reg = ((reg << 1) & 0x1FFFFF) ^ (0x102899 if (msb ^ (bit & 1)) else 0)
    return reg


# ---------------------------------------------------------------------------
# Artifact Exporter (ASCII Waveform + Standard VCD)
# ---------------------------------------------------------------------------

def _downsample_cycles(samples: Sequence[Tuple[int, int]], max_cols: int = 120) -> List[int]:
    if not samples:
        return []
    step = max(1, (len(samples) + max_cols - 1) // max_cols)
    return list(range(0, len(samples), step))


def write_ascii_and_vcd(
    name: str,
    samples: Sequence[Tuple[int, int]],
    pin_names: Sequence[str],
    out_dir: str,
    clk_ns: float = 16.67,
) -> Tuple[str, str]:
    """Write a compact ASCII logic-analyzer view (.txt) and .vcd file for `samples` = [(uio_pad, uio_oe), ...]."""
    os.makedirs(out_dir, exist_ok=True)
    ascii_path = os.path.join(out_dir, f"{name}.txt")
    vcd_path = os.path.join(out_dir, f"{name}.vcd")

    cols = _downsample_cycles(samples)
    step = (cols[1] - cols[0]) if len(cols) > 1 else 1
    ascii_lines = [
        f"WireForge Phase 3 Wire Capture: {name}",
        f"Total cycles: {len(samples)}, sampling step: {step} cyc ({clk_ns:.2f} ns/cyc)",
        "-" * 78,
    ]
    for bit_idx, label in enumerate(pin_names):
        glyphs = []
        for idx in cols:
            pad, oe = samples[idx]
            val = (pad >> bit_idx) & 1
            drv = (oe >> bit_idx) & 1
            if drv:
                glyphs.append("-" if val else "_")
            else:
                glyphs.append("'" if val else ".")
        ascii_lines.append(f"{label:12s}: {''.join(glyphs)}")
    ascii_lines.append("-" * 78)
    ascii_lines.append("Legend: '-'=driven 1, '_'=driven 0, \"'\"=pulled-up/input 1, '.'=input 0")
    with open(ascii_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(ascii_lines) + "\n")

    # Standard IEEE-1364 VCD
    with open(vcd_path, "w", encoding="utf-8") as fh:
        fh.write("$version WireForge Phase3 Gate3A $end\n")
        fh.write("$timescale 1ns $end\n")
        fh.write("$scope module wireforge_pins $end\n")
        codes = []
        for bit_idx, label in enumerate(pin_names):
            sym = chr(33 + bit_idx)
            codes.append((bit_idx, sym, label))
            fh.write(f"$var wire 1 {sym} {label} $end\n")
        fh.write("$var wire 8 ~ uio_oe $end\n")
        fh.write("$upscope $end\n$enddefinitions $end\n")
        prev_pad: Optional[int] = None
        prev_oe: Optional[int] = None
        for cyc, (pad, oe) in enumerate(samples):
            t_ns = int(round(cyc * clk_ns))
            changes: List[str] = []
            if prev_pad is None:
                for bit_idx, sym, _ in codes:
                    changes.append(f"{(pad >> bit_idx) & 1}{sym}")
                changes.append(f"b{oe:08b} ~")
            else:
                diff = pad ^ prev_pad
                for bit_idx, sym, _ in codes:
                    if (diff >> bit_idx) & 1:
                        changes.append(f"{(pad >> bit_idx) & 1}{sym}")
                if oe != prev_oe:
                    changes.append(f"b{oe:08b} ~")
            if changes:
                fh.write(f"#{t_ns}\n")
                for line in changes:
                    fh.write(f"{line}\n")
            prev_pad = pad
            prev_oe = oe

    return ascii_path, vcd_path


# ---------------------------------------------------------------------------
# Protocol Wire Decoders
# ---------------------------------------------------------------------------

def decode_uart_frames(
    samples: Sequence[Tuple[int, int]], bit_cycles: int, pin_idx: int = 0
) -> List[Tuple[int, bool]]:
    """Decode UART 8N1 frames from pin `pin_idx`, returning [(byte, stop_bit_ok)]."""
    bits = [(pad >> pin_idx) & 1 for pad, _ in samples]
    frames: List[Tuple[int, bool]] = []
    # Find first idle=1 before accepting start falling edges
    i = 0
    while i < len(bits) and bits[i] == 0:
        i += 1
    while i + 1 < len(bits):
        if bits[i] == 1 and bits[i + 1] == 0:
            start_edge = i + 1
            center0 = start_edge + bit_cycles // 2
            stop_idx = center0 + 9 * bit_cycles
            if stop_idx >= len(bits):
                break
            byte_val = 0
            for b in range(8):
                sample = bits[center0 + (1 + b) * bit_cycles]
                byte_val |= sample << b
            stop_ok = bits[stop_idx] == 1
            frames.append((byte_val, stop_ok))
            i = stop_idx + bit_cycles // 2
        else:
            i += 1
    return frames


def decode_spi_transfer(
    samples: Sequence[Tuple[int, int]],
    cpol: int,
    cpha: int,
    sck: int = 0,
    mosi: int = 1,
    miso: int = 2,
    csn: int = 3,
    msb_first: bool = True,
) -> Tuple[List[int], List[int]]:
    """Decode SPI bytes for any Mode 0..3 from raw pin samples."""
    mosi_bits: List[int] = []
    miso_bits: List[int] = []
    for i in range(1, len(samples)):
        p_pad, _ = samples[i - 1]
        c_pad, _ = samples[i]
        if ((c_pad >> csn) & 1) != 0:
            continue
        p_sck = (p_pad >> sck) & 1
        c_sck = (c_pad >> sck) & 1
        # Mode 0 (0,0): rising; Mode 1 (0,1): falling; Mode 2 (1,0): falling; Mode 3 (1,1): rising
        sample_on_rise = (cpol == cpha)
        edge = (p_sck == 0 and c_sck == 1) if sample_on_rise else (p_sck == 1 and c_sck == 0)
        if edge:
            mosi_bits.append((c_pad >> mosi) & 1)
            miso_bits.append((c_pad >> miso) & 1)

    def pack_bytes(bit_list: List[int]) -> List[int]:
        out: List[int] = []
        for idx in range(0, (len(bit_list) // 8) * 8, 8):
            b = 0
            for j in range(8):
                bit = bit_list[idx + j]
                b |= bit << (7 - j if msb_first else j)
            out.append(b)
        return out

    return pack_bytes(mosi_bits), pack_bytes(miso_bits)


def decode_qspi_nibbles(
    samples: Sequence[Tuple[int, int]],
    io_mask: int = 0x0F,
    sck: int = 4,
    csn: int = 5,
) -> List[int]:
    """Decode QSPI 4-bit nibbles sampled on rising SCK edges while CS_N == 0."""
    nibbles: List[int] = []
    for i in range(1, len(samples)):
        p_pad, _ = samples[i - 1]
        c_pad, _ = samples[i]
        if ((c_pad >> csn) & 1) == 0 and ((p_pad >> sck) & 1) == 0 and ((c_pad >> sck) & 1) == 1:
            nibbles.append(c_pad & io_mask)
    return nibbles


def decode_i2c_bus(samples: Sequence[Tuple[int, int]], scl: int = 0, sda: int = 1) -> Dict[str, object]:
    """Decode I2C START, bytes, ACK bits, STOP, and maximum SCL low hold cycles."""
    events: List[str] = []
    bytes_out: List[Tuple[int, int]] = []  # (byte, ack_bit: 0=ACK, 1=NACK)
    cur_bits: List[int] = []
    max_scl_low = 0
    scl_low_run = 0
    in_frame = False

    for i in range(1, len(samples)):
        p_pad, _ = samples[i - 1]
        c_pad, _ = samples[i]
        p_scl, c_scl = (p_pad >> scl) & 1, (c_pad >> scl) & 1
        p_sda, c_sda = (p_pad >> sda) & 1, (c_pad >> sda) & 1

        if c_scl == 0:
            scl_low_run += 1
            if in_frame and scl_low_run > max_scl_low:
                max_scl_low = scl_low_run
        else:
            scl_low_run = 0

        if p_scl == 1 and c_scl == 1:
            if p_sda == 1 and c_sda == 0:
                events.append("START")
                in_frame = True
                cur_bits = []
            elif p_sda == 0 and c_sda == 1 and in_frame:
                events.append("STOP")
                in_frame = False
        elif in_frame and p_scl == 0 and c_scl == 1:
            cur_bits.append(c_sda)
            if len(cur_bits) == 9:
                val = 0
                for b in cur_bits[:8]:
                    val = (val << 1) | b
                bytes_out.append((val, cur_bits[8]))
                cur_bits = []

    return {"events": events, "bytes": bytes_out, "max_scl_low_cycles": max_scl_low}


def decode_usb_fs_packets(
    samples: Sequence[Tuple[int, int]], dp: int = 0, dm: int = 1, bit_cycles: int = 5
) -> List[Dict[str, object]]:
    """Decode USB 1.1 Full-Speed NRZI-0 + 6-ones unstuffed packets + SE0 EOP + CRC checks."""
    packets: List[Dict[str, object]] = []
    n = len(samples)
    # Advance until line settles at J (D+=1, D-=0)
    i = 0
    while i < n:
        pad, oe = samples[i]
        if ((oe >> dp) & 1) and ((oe >> dm) & 1) and ((pad >> dp) & 1) == 1 and ((pad >> dm) & 1) == 0:
            break
        i += 1

    while i + 1 < n:
        p_pad, _ = samples[i]
        c_pad, _ = samples[i + 1]
        p_dp, p_dm = (p_pad >> dp) & 1, (p_pad >> dm) & 1
        c_dp, c_dm = (c_pad >> dp) & 1, (c_pad >> dm) & 1
        # Start of packet: J (1,0) -> K (0,1)
        if p_dp == 1 and p_dm == 0 and c_dp == 0 and c_dm == 1:
            prev_j = 1
            ones_run = 0
            skip_stuff = False
            bits: List[int] = []
            se0_len = 0
            idx = i + 1 + (bit_cycles // 2)
            while idx < n:
                sp_pad, _ = samples[idx]
                s_dp = (sp_pad >> dp) & 1
                s_dm = (sp_pad >> dm) & 1
                if s_dp == 0 and s_dm == 0:
                    se0_len += 1
                    idx += bit_cycles
                    if idx >= n or (((samples[idx][0] >> dp) & 1) == 1 and ((samples[idx][0] >> dm) & 1) == 0):
                        break
                    continue
                if se0_len > 0:
                    break
                assert s_dp != s_dm, f"Illegal non-differential state at cycle {idx}: D+={s_dp}, D-={s_dm}"
                dec_bit = 1 if (s_dp == prev_j) else 0
                prev_j = s_dp
                if skip_stuff:
                    assert dec_bit == 0, f"Bit-stuff error at cycle {idx}: expected 0 after six 1s"
                    skip_stuff = False
                    ones_run = 0
                else:
                    bits.append(dec_bit)
                    if dec_bit == 1:
                        ones_run += 1
                        if ones_run == 6:
                            skip_stuff = True
                            ones_run = 0
                    else:
                        ones_run = 0
                idx += bit_cycles

            if len(bits) >= 16:
                sync = sum((bits[b] << b) for b in range(8))
                pid_raw = sum((bits[8 + b] << b) for b in range(8))
                pid_lo = pid_raw & 0xF
                pid_hi = (pid_raw >> 4) & 0xF
                pid_ok = (pid_hi == ((~pid_lo) & 0xF))
                body_bits = bits[16:]
                pkt: Dict[str, object] = {
                    "sync": sync,
                    "pid": pid_raw,
                    "pid_ok": pid_ok,
                    "se0_bits": se0_len,
                    "crc_ok": False,
                }
                if pid_lo in (0x1, 0x9, 0x5, 0xD) and len(body_bits) == 16:  # Token
                    field11 = sum((body_bits[b] << b) for b in range(11))
                    rx_crc5 = sum((body_bits[11 + b] << b) for b in range(5))
                    pkt["addr"] = field11 & 0x7F
                    pkt["endp"] = (field11 >> 7) & 0xF
                    pkt["crc5_rx"] = rx_crc5
                    pkt["crc5_exp"] = usb_crc5(field11)
                    pkt["crc_ok"] = (rx_crc5 == pkt["crc5_exp"])
                elif pid_lo in (0x3, 0xB) and len(body_bits) >= 16 and len(body_bits) % 8 == 0:  # Data
                    nbytes = (len(body_bits) // 8) - 2
                    payload = bytes(
                        sum((body_bits[byte_i * 8 + b] << b) for b in range(8))
                        for byte_i in range(nbytes)
                    )
                    rx_crc16 = sum((body_bits[nbytes * 8 + b] << b) for b in range(16))
                    pkt["payload"] = payload
                    pkt["crc16_rx"] = rx_crc16
                    pkt["crc16_exp"] = usb_crc16(payload)
                    pkt["crc_ok"] = (rx_crc16 == pkt["crc16_exp"])
                elif pid_lo in (0x2, 0xA, 0xE):  # Handshake
                    pkt["crc_ok"] = pid_ok
                packets.append(pkt)
            i = max(i + 1, idx)
        else:
            i += 1
    return packets


def decode_canfd_frame(
    samples: Sequence[Tuple[int, int]],
    pin: int = 0,
    arb_div: int = 30,
    data_div: int = 10,
    brs_switch_after_bits: int = 16,
    stuff_mode: bool = True,
) -> Dict[str, object]:
    """Decode CAN-FD bitstream with mid-frame BRS baud switch and 5-same unstuffing."""
    n = len(samples)
    bits_raw = [(pad >> pin) & 1 for pad, _ in samples]
    # Find SOF falling edge after bus idle=1
    i = 0
    while i < n and bits_raw[i] == 0:
        i += 1
    sof = None
    while i + 1 < n:
        if bits_raw[i] == 1 and bits_raw[i + 1] == 0:
            sof = i + 1
            break
        i += 1
    if sof is None:
        return {"found": False, "bits": []}

    decoded: List[int] = []
    same_run = 0
    last_bit = 1
    skip_next = False
    raw_idx = 0
    idx = sof + (arb_div // 2)

    while idx < n and len(decoded) < 110:
        b = bits_raw[idx]
        if len(decoded) + 1 < brs_switch_after_bits:
            cur_div = arb_div
        elif len(decoded) + 1 == brs_switch_after_bits:
            cur_div = (arb_div // 2) + (data_div // 2)
        else:
            cur_div = data_div
        if stuff_mode and skip_next:
            if b == last_bit:
                break  # EOF / recessive idle reached
            skip_next = False
            same_run = 1
            last_bit = b
        else:
            decoded.append(b)
            if len(decoded) == 1:
                same_run = 1
                last_bit = b
            elif b == last_bit:
                same_run += 1
                if stuff_mode and same_run == 5:
                    skip_next = True
                    same_run = 0
            else:
                same_run = 1
                last_bit = b
        raw_idx += 1
        idx += cur_div

    return {"found": True, "bits": decoded, "sof_cycle": sof}


def decode_rle_trace(words: Sequence[int]) -> List[Tuple[int, int]]:
    """Decode Hardware Trace Unit RLE PMEM words ({delta[7:0], pins[7:0]}) -> [(delta, pins)]."""
    return [((w >> 8) & 0xFF, w & 0xFF) for w in words]


def i3c_odd_parity(byte_val: int) -> int:
    """MIPI I3C SDR 9th-clock T-bit odd parity: (popcount(byte) ^ 1) & 1."""
    return (bin(byte_val & 0xFF).count("1") ^ 1) & 1


def decode_i3c_sdr_frames(
    samples: Sequence[object],
    scl_pin: int = 0,
    sda_pin: int = 1,
) -> List[Dict[str, object]]:
    """Decode MIPI I3C Basic (SDR) START / Sr / STOP wire segments and 9-bit bytes."""
    p_vals = [int(s[0]) if isinstance(s, (tuple, list)) else int(s) for s in samples]
    segments: List[Dict[str, object]] = []
    cur_bits: Optional[List[int]] = None

    for idx in range(1, len(p_vals)):
        pscl = (p_vals[idx - 1] >> scl_pin) & 1
        psda = (p_vals[idx - 1] >> sda_pin) & 1
        scl = (p_vals[idx] >> scl_pin) & 1
        sda = (p_vals[idx] >> sda_pin) & 1

        if pscl == 1 and scl == 1 and psda == 1 and sda == 0:
            if cur_bits is not None:
                segments.append({"bits": cur_bits, "stop": False})
            cur_bits = []
        elif pscl == 1 and scl == 1 and psda == 0 and sda == 1:
            if cur_bits is not None:
                segments.append({"bits": cur_bits, "stop": True})
                cur_bits = None
        elif cur_bits is not None and pscl == 0 and scl == 1:
            cur_bits.append(sda)

    if cur_bits is not None:
        segments.append({"bits": cur_bits, "stop": False})

    decoded_segments: List[Dict[str, object]] = []
    for seg in segments:
        bits: List[int] = seg["bits"]  # type: ignore[assignment]
        bytes_out: List[int] = []
        ninth_bits: List[int] = []
        parity_ok: List[bool] = []
        for off in range(0, (len(bits) // 9) * 9, 9):
            bval = 0
            for k in range(8):
                bval = (bval << 1) | bits[off + k]
            tbit = bits[off + 8]
            bytes_out.append(bval)
            ninth_bits.append(tbit)
            parity_ok.append(tbit == i3c_odd_parity(bval))
        decoded_segments.append({
            "bytes": bytes_out,
            "ninth_bits": ninth_bits,
            "parity_ok": parity_ok,
            "stop": bool(seg["stop"]),
        })
    return decoded_segments


def decode_eth_10base_t_frame(
    samples: Sequence[object],
    bit_cycles: int = 12,
    tdp_pin: int = 2,
    tdm_pin: int = 3,
) -> Dict[str, object]:
    """Decode IEEE 802.3i 10BASE-T NLP + Manchester Preamble/SFD + Frame + CRC-32 + TP_IDL."""
    p_vals = [int(s[0]) if isinstance(s, (tuple, list)) else int(s) for s in samples]
    tdp = [(s >> tdp_pin) & 1 for s in p_vals]
    tdm = [(s >> tdm_pin) & 1 for s in p_vals]
    n = len(p_vals)
    half = max(2, bit_cycles // 2)

    # Skip any initial pin-glitch settle before TD+ goes low and emits NLP
    idx = 0
    while idx < n and tdp[idx] == 1:
        idx += 1
    while idx < n and tdp[idx] == 0:
        idx += 1
    if idx >= n:
        return {"found": False, "reason": "no_nlp"}

    nlp_start = idx
    while idx < n and tdp[idx] == 1:
        idx += 1
    nlp_cycles = idx - nlp_start

    # Find first Manchester rising edge of Preamble (mid-bit transition of bit 0 = '1')
    while idx < n and tdp[idx] == 0:
        idx += 1
    if idx >= n:
        return {"found": False, "reason": "no_preamble", "nlp_cycles": nlp_cycles}

    preamble_rise = idx
    raw_bits: List[int] = [1]  # Bit 0 of LSB-first 0x55 Preamble
    diff_ok = True
    t = preamble_rise + half
    tp_idl_idx = -1

    while t + half + (half // 2) < n:
        p0, p1 = t + (half // 2), t + half + (half // 2)
        h0, h1 = tdp[p0], tdp[p1]
        if (tdp[p0] ^ tdm[p0]) != 1 or (tdp[p1] ^ tdm[p1]) != 1:
            diff_ok = False
        if h0 == 1 and h1 == 0:
            raw_bits.append(0)
        elif h0 == 0 and h1 == 1:
            raw_bits.append(1)
        else:
            tp_idl_idx = t
            break
        t += bit_cycles

    # Reconstruct LSB-first bytes (expect 7x 0x55 Preamble + 1x 0xD5 SFD)
    num_octets = len(raw_bits) // 8
    octets: List[int] = []
    for bi in range(num_octets):
        val = 0
        for bit_i in range(8):
            val |= (raw_bits[bi * 8 + bit_i] & 1) << bit_i
        octets.append(val)

    sfd_pos = -1
    for bi in range(len(octets)):
        if octets[bi] == 0xD5 and bi >= 1 and all(x == 0x55 for x in octets[:bi]):
            sfd_pos = bi
            break

    if sfd_pos < 0 or len(octets) < sfd_pos + 5:
        return {
            "found": False,
            "reason": "no_sfd",
            "nlp_cycles": nlp_cycles,
            "octets_hex": [hex(x) for x in octets[:12]],
        }

    payload_and_fcs = bytes(octets[sfd_pos + 1 :])
    frame_bytes = payload_and_fcs[:-4]
    fcs_bytes = payload_and_fcs[-4:]
    wire_fcs = int.from_bytes(fcs_bytes, "little")
    calc_fcs = zlib.crc32(frame_bytes) & 0xFFFFFFFF

    # Check TP_IDL held TD+=1, TD-=0 for >= bit_cycles
    tp_idl_len = 0
    if tp_idl_idx >= 0:
        j = tp_idl_idx
        while j < n and tdp[j] == 1 and tdm[j] == 0:
            tp_idl_len += 1
            j += 1

    return {
        "found": True,
        "nlp_cycles": nlp_cycles,
        "preamble_len": sfd_pos,
        "sfd": octets[sfd_pos],
        "frame_bytes": frame_bytes,
        "wire_fcs": wire_fcs,
        "calc_fcs": calc_fcs,
        "fcs_ok": (wire_fcs == calc_fcs),
        "diff_ok": diff_ok,
        "tp_idl_cycles": tp_idl_len,
    }
