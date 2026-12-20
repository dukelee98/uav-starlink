"""
Thư viện đóng gói và giải mã giao thức ICD v1 (Dự án UAV qua Starlink - Phương án C).
Dùng chung cho nhóm PC và nhóm Truyền thông (Gateway Raspberry Pi).
"""

from dataclasses import dataclass
import struct
from typing import Optional, Union

# Hằng số giao thức
MAGIC = b"\xA5\x5A"
ICD_VERSION = 1

TYPE_CMD = 0x01
TYPE_TELEM = 0x02
TYPE_PING = 0x03
TYPE_PONG = 0x04

# Cờ (flags) trong gói CMD
FLAG_ARM = 0x01     # bit 0
FLAG_ESTOP = 0x02   # bit 1

# Chế độ (mode) trong gói TELEM
MODE_DISARMED = 0
MODE_REMOTE = 1
MODE_FAILSAFE = 2

# Định dạng struct (little-endian)
_HEADER_FMT = "<2sBBHI"        # magic(2s), version(B), type(B), seq(H), t_ms(I) -> 10 bytes
_CMD_BODY_FMT = "<hhhHB"       # tail(h), wing_L(h), wing_R(h), throttle(H), flags(B) -> 9 bytes
_TELEM_BODY_FMT = "<HBHHHHHH"  # seq_ack(H), mode(B), vbat(H), 4*pwm(H), link_age(H) -> 15 bytes
_CRC_FMT = "<H"                # crc16(H) -> 2 bytes

HEADER_SIZE = struct.calcsize(_HEADER_FMT)         # 10
CMD_SIZE = HEADER_SIZE + struct.calcsize(_CMD_BODY_FMT) + 2      # 21
TELEM_SIZE = HEADER_SIZE + struct.calcsize(_TELEM_BODY_FMT) + 2  # 27
PING_SIZE = HEADER_SIZE + 2                                      # 12


def crc16_ccitt_false(data: bytes) -> int:
    """Tính CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def is_seq_newer(new_seq: int, last_seq: int) -> bool:
    """So sánh số thứ tự uint16 có xử lý tràn số (wrap-around)."""
    diff = (new_seq - last_seq) & 0xFFFF
    return 0 < diff < 0x8000


@dataclass
class CmdPacket:
    seq: int
    t_ms: int
    tail: int = 0       # -1000 .. 1000
    wing_L: int = 0     # -1000 .. 1000
    wing_R: int = 0     # -1000 .. 1000
    throttle: int = 0   # 0 .. 1000
    flags: int = 0      # FLAG_ARM | FLAG_ESTOP

    def pack(self) -> bytes:
        header = struct.pack(_HEADER_FMT, MAGIC, ICD_VERSION, TYPE_CMD, self.seq & 0xFFFF, self.t_ms & 0xFFFFFFFF)
        body = struct.pack(
            _CMD_BODY_FMT,
            max(-1000, min(1000, self.tail)),
            max(-1000, min(1000, self.wing_L)),
            max(-1000, min(1000, self.wing_R)),
            max(0, min(1000, self.throttle)),
            self.flags & 0xFF,
        )
        payload = header + body
        crc = crc16_ccitt_false(payload)
        return payload + struct.pack(_CRC_FMT, crc)


@dataclass
class TelemPacket:
    seq: int
    t_ms: int
    seq_ack: int
    mode: int
    vbat_mV: int
    pwm_tail: int
    pwm_wing_L: int
    pwm_wing_R: int
    pwm_esc: int
    link_age_ms: int

    def pack(self) -> bytes:
        header = struct.pack(_HEADER_FMT, MAGIC, ICD_VERSION, TYPE_TELEM, self.seq & 0xFFFF, self.t_ms & 0xFFFFFFFF)
        body = struct.pack(
            _TELEM_BODY_FMT,
            self.seq_ack & 0xFFFF,
            self.mode & 0xFF,
            self.vbat_mV & 0xFFFF,
            self.pwm_tail & 0xFFFF,
            self.pwm_wing_L & 0xFFFF,
            self.pwm_wing_R & 0xFFFF,
            self.pwm_esc & 0xFFFF,
            self.link_age_ms & 0xFFFF,
        )
        payload = header + body
        crc = crc16_ccitt_false(payload)
        return payload + struct.pack(_CRC_FMT, crc)


@dataclass
class PingPongPacket:
    seq: int
    t_ms: int
    is_pong: bool = False

    def pack(self) -> bytes:
        pkt_type = TYPE_PONG if self.is_pong else TYPE_PING
        payload = struct.pack(_HEADER_FMT, MAGIC, ICD_VERSION, pkt_type, self.seq & 0xFFFF, self.t_ms & 0xFFFFFFFF)
        crc = crc16_ccitt_false(payload)
        return payload + struct.pack(_CRC_FMT, crc)


PacketType = Union[CmdPacket, TelemPacket, PingPongPacket]


def unpack_packet(raw: bytes) -> Optional[PacketType]:
    """
    Giải mã một gói tin hoàn chỉnh (CMD, TELEM, PING hoặc PONG).
    Trả về None nếu sai magic, version, độ dài hoặc sai CRC.
    """
    if len(raw) < PING_SIZE:
        return None

    magic, version, pkt_type, seq, t_ms = struct.unpack_from(_HEADER_FMT, raw, 0)
    if magic != MAGIC or version != ICD_VERSION:
        return None

    expected_crc = struct.unpack_from(_CRC_FMT, raw, len(raw) - 2)[0]
    actual_crc = crc16_ccitt_false(raw[:-2])
    if expected_crc != actual_crc:
        return None

    if pkt_type == TYPE_CMD and len(raw) == CMD_SIZE:
        tail, wing_L, wing_R, throttle, flags = struct.unpack_from(_CMD_BODY_FMT, raw, HEADER_SIZE)
        return CmdPacket(seq=seq, t_ms=t_ms, tail=tail, wing_L=wing_L, wing_R=wing_R, throttle=throttle, flags=flags)

    if pkt_type == TYPE_TELEM and len(raw) == TELEM_SIZE:
        seq_ack, mode, vbat_mV, pwm_tail, pwm_wing_L, pwm_wing_R, pwm_esc, link_age_ms = struct.unpack_from(
            _TELEM_BODY_FMT, raw, HEADER_SIZE
        )
        return TelemPacket(
            seq=seq,
            t_ms=t_ms,
            seq_ack=seq_ack,
            mode=mode,
            vbat_mV=vbat_mV,
            pwm_tail=pwm_tail,
            pwm_wing_L=pwm_wing_L,
            pwm_wing_R=pwm_wing_R,
            pwm_esc=pwm_esc,
            link_age_ms=link_age_ms,
        )

    if pkt_type in (TYPE_PING, TYPE_PONG) and len(raw) == PING_SIZE:
        return PingPongPacket(seq=seq, t_ms=t_ms, is_pong=(pkt_type == TYPE_PONG))

    return None


if __name__ == "__main__":
    # 1. Kiểm tra CRC chuẩn
    assert crc16_ccitt_false(b"123456789") == 0x29B1, "CRC-16/CCITT-FALSE sai!"

    # 2. Kiểm tra gói CMD
    cmd = CmdPacket(seq=1, t_ms=123456, tail=-500, wing_L=250, wing_R=-250, throttle=400, flags=FLAG_ARM)
    raw_cmd = cmd.pack()
    assert len(raw_cmd) == CMD_SIZE
    assert unpack_packet(raw_cmd) == cmd
    print(f"[OK] CMD ({len(raw_cmd)}B): {raw_cmd.hex(' ')}")

    # 3. Kiểm tra gói TELEM
    telem = TelemPacket(
        seq=10, t_ms=123500, seq_ack=1, mode=MODE_REMOTE,
        vbat_mV=11850, pwm_tail=1250, pwm_wing_L=1625, pwm_wing_R=1375, pwm_esc=1400, link_age_ms=35
    )
    raw_telem = telem.pack()
    assert len(raw_telem) == TELEM_SIZE
    assert unpack_packet(raw_telem) == telem
    print(f"[OK] TELEM ({len(raw_telem)}B): {raw_telem.hex(' ')}")

    # 4. Kiểm tra gói PING/PONG
    ping = PingPongPacket(seq=99, t_ms=999000, is_pong=False)
    raw_ping = ping.pack()
    assert len(raw_ping) == PING_SIZE
    assert unpack_packet(raw_ping) == ping
    print(f"[OK] PING ({len(raw_ping)}B): {raw_ping.hex(' ')}")

    # 5. Kiểm tra phát hiện lỗi CRC
    corrupted = bytearray(raw_cmd)
    corrupted[10] ^= 0xFF
    assert unpack_packet(bytes(corrupted)) is None
    print("[OK] Đã phát hiện và loại bỏ gói lỗi CRC.")