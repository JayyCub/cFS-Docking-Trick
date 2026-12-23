# SPDX-License-Identifier: Apache-2.0
"""CFDP (CCSDS 727.0-B-5) receiving side for class 1 (unacknowledged) file
downlink from the cFS CF app.

CF wraps each PDU in a software-bus telemetry header and TO_LAB downlinks it on
CF's channel output MID. This module decodes the PDUs CF sends for a class 1
transfer (Metadata, File Data, EOF), reassembles the file and checks it
against the sender's size and modular checksum. It also builds those PDUs, for
the unit tests.

Standard library only.
"""

import struct
from dataclasses import dataclass, field

DIR_EOF, DIR_FIN, DIR_ACK, DIR_METADATA, DIR_NAK, DIR_PROMPT, DIR_KEEPALIVE = 4, 5, 6, 7, 8, 9, 0x0C
CC_NO_ERROR = 0


@dataclass
class Pdu:
    file_data: bool
    to_sender: bool
    unacknowledged: bool
    src_eid: int
    seq: int
    dst_eid: int
    data: bytes             # the data field, CRC removed


def decode_pdu(raw: bytes) -> Pdu:
    """Header fields and data field of one PDU; ValueError if malformed."""
    if len(raw) < 4:
        raise ValueError("short PDU header")
    b0, length, b3 = raw[0], struct.unpack_from(">H", raw, 1)[0], raw[3]
    if b0 >> 5 != 1:
        raise ValueError(f"CFDP version {b0 >> 5}, expected 1 (727.0-B-5)")
    if b0 & 0x01:
        raise ValueError("large-file PDUs are not used by CF")
    eid_len, tsn_len = ((b3 >> 4) & 0x7) + 1, (b3 & 0x7) + 1
    hdr = 4 + 2 * eid_len + tsn_len
    if len(raw) < hdr + length:
        raise ValueError(f"PDU data field of {length} bytes, {len(raw) - hdr} present")

    def num(off, n):
        return int.from_bytes(raw[off:off + n], "big")
    data = raw[hdr:hdr + length]
    if b0 & 0x02:                       # CRC flag: a CRC-16 trails the data field
        data = data[:-2]
    return Pdu(file_data=bool(b0 & 0x10), to_sender=bool(b0 & 0x08), unacknowledged=bool(b0 & 0x04),
               src_eid=num(4, eid_len), seq=num(4 + eid_len, tsn_len), dst_eid=num(4 + eid_len + tsn_len, eid_len),
               data=data)


def modular_checksum(data: bytes, start: int = 0) -> int:
    """The CFDP modular checksum (checksum type 0): the file as big-endian
    32-bit words, aligned on file offsets, summed modulo 2^32."""
    total = 0
    pad = start % 4
    buf = bytes(pad) + data
    buf += bytes(-len(buf) % 4)
    for (w,) in struct.iter_unpack(">I", buf):
        total = (total + w) & 0xFFFFFFFF
    return total


def _lv(data: bytes, off: int):
    n = data[off]
    return data[off + 1:off + 1 + n].decode(errors="replace"), off + 1 + n


@dataclass
class Transfer:
    src_eid: int
    seq: int
    src_name: str = ""
    dst_name: str = ""
    size: int = None                  # from Metadata
    checksum_type: int = None
    chunks: dict = field(default_factory=dict)   # offset -> bytes
    eof: dict = None                  # {condition, checksum, size}

    def received(self) -> int:
        return sum(len(c) for c in self.chunks.values())

    def assemble(self) -> bytes:
        size = self.eof["size"] if self.eof else (self.size or 0)
        buf = bytearray(size)
        for off, chunk in self.chunks.items():
            buf[off:off + len(chunk)] = chunk[: max(0, size - off)]
        return bytes(buf)

    def missing(self):
        """Byte ranges [start, end) not yet received, against the EOF size."""
        size = self.eof["size"] if self.eof else (self.size or 0)
        gaps, pos = [], 0
        for off in sorted(self.chunks):
            if off > pos:
                gaps.append((pos, off))
            pos = max(pos, off + len(self.chunks[off]))
        if pos < size:
            gaps.append((pos, size))
        return gaps

    def verdict(self):
        """(ok, reason) once EOF has arrived; (None, reason) before."""
        if self.eof is None:
            return None, "waiting for EOF"
        if self.eof["condition"] != CC_NO_ERROR:
            return False, f"sender ended the transfer with condition code {self.eof['condition']}"
        if self.size is not None and self.size != self.eof["size"]:
            return False, f"Metadata said {self.size} bytes, EOF says {self.eof['size']}"
        gaps = self.missing()
        if gaps:
            lost = sum(e - s for s, e in gaps)
            return False, f"{lost} bytes missing in {len(gaps)} gap(s), first at offset {gaps[0][0]}"
        if self.checksum_type not in (None, 0):
            return True, f"complete (checksum type {self.checksum_type} not verified)"
        got = modular_checksum(self.assemble())
        if got != self.eof["checksum"]:
            return False, f"checksum 0x{got:08x}, sender's 0x{self.eof['checksum']:08x}"
        return True, f"complete, checksum 0x{got:08x}"


class Receiver:
    """Class 1 receiving entity: feed it PDUs, collect finished transfers."""

    def __init__(self, local_eid: int):
        self.local_eid = local_eid
        self.transfers = {}             # (src_eid, seq) -> Transfer

    def feed(self, raw: bytes):
        """Take one PDU; returns its Transfer if it was for this entity, else None."""
        pdu = decode_pdu(raw)
        if pdu.to_sender or pdu.dst_eid != self.local_eid:
            return None
        t = self.transfers.setdefault((pdu.src_eid, pdu.seq), Transfer(pdu.src_eid, pdu.seq))
        d = pdu.data
        if pdu.file_data:
            off = struct.unpack_from(">I", d, 0)[0]
            t.chunks[off] = bytes(d[4:])
        elif d and d[0] == DIR_METADATA:
            t.checksum_type = d[1] & 0x0F
            t.size = struct.unpack_from(">I", d, 2)[0]
            t.src_name, off = _lv(d, 6)
            t.dst_name, _ = _lv(d, off)
        elif d and d[0] == DIR_EOF:
            cond = d[1] >> 4
            checksum, size = struct.unpack_from(">II", d, 2)
            t.eof = {"condition": cond, "checksum": checksum, "size": size}
        return t


# --- building PDUs (the sending side, for tests) -----------------------------

def encode_pdu(src_eid: int, seq: int, dst_eid: int, data: bytes, file_data: bool = False,
               eid_len: int = 1, tsn_len: int = 1) -> bytes:
    b0 = (1 << 5) | (0x10 if file_data else 0) | 0x04          # version 1, toward receiver, unacknowledged
    b3 = ((eid_len - 1) << 4) | (tsn_len - 1)
    return (bytes([b0]) + struct.pack(">H", len(data)) + bytes([b3]) + src_eid.to_bytes(eid_len, "big")
            + seq.to_bytes(tsn_len, "big") + dst_eid.to_bytes(eid_len, "big") + data)


def metadata_data(size: int, src: str, dst: str) -> bytes:
    s, d = src.encode(), dst.encode()
    return bytes([DIR_METADATA, 0]) + struct.pack(">I", size) + bytes([len(s)]) + s + bytes([len(d)]) + d


def file_data(offset: int, chunk: bytes) -> bytes:
    return struct.pack(">I", offset) + chunk


def eof_data(checksum: int, size: int, condition: int = CC_NO_ERROR) -> bytes:
    return bytes([DIR_EOF, condition << 4]) + struct.pack(">II", checksum, size)
