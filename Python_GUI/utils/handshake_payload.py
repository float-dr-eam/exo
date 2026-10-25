"""Validate a complete metadata body before any GUI state is changed."""
import re
import zlib

MAX_HANDSHAKE_BYTES = 25064
_HEADER = re.compile(r"HS2,([0-9]{1,5}),([0-9A-Fa-f]{8})\|")


def decode_handshake_payload(line):
    """Return (body, ack, legacy); raise ValueError for truncated/corrupt metadata."""
    try:
        encoded = line.encode("ascii")
    except UnicodeEncodeError as ex:
        raise ValueError("Handshake contains non-ASCII bytes") from ex
    if len(encoded) > MAX_HANDSHAKE_BYTES:
        raise ValueError("Handshake exceeds the maximum size")
    legacy = not line.startswith("HS2,")
    if legacy:
        body = line
        ack = b"$"
    else:
        match = _HEADER.match(line)
        if not match:
            raise ValueError("Malformed HS2 handshake header")
        body = line[match.end():]
        body_bytes = body.encode("ascii")
        if len(body_bytes) != int(match[1]):
            raise ValueError(f"Handshake length mismatch: expected {match[1]}, got {len(body_bytes)}")
        crc = zlib.crc32(body_bytes) & 0xFFFFFFFF
        if crc != int(match[2], 16):
            raise ValueError("Handshake CRC32 mismatch")
        ack = f"@{crc:08X}".encode("ascii")

    # Other exoskeleton profiles can expose different channel counts. HS2's length
    # and CRC protect the names; only reject missing/structurally invalid rows here.
    rows = [row.strip() for row in body.split("|") if row.strip()]
    normalized_rows = [row[2:] if row.lower().startswith("f,") else row for row in rows]
    names_rows = [row.split(",")[1:] for row in normalized_rows if row.split(",", 1)[0].lower() == "t"]
    if len(names_rows) != 1 or len(names_rows[0]) < 4 or any(not name.strip() for name in names_rows[0]):
        raise ValueError("Handshake must contain a complete channel-name row")
    if not body.rstrip().endswith(",??"):
        raise ValueError("Handshake end marker is missing")
    return body, ack, legacy
