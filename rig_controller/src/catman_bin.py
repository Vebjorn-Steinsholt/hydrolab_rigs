#!/usr/bin/env python3
"""
Read catman's binary record (.BIN): the sample interval and {channel name: values}.

Based on catmanreader.py by David Kristiansen (NTNU, 2019), a reader of catman's binary
format: the header's layout and field order come from it. This is a smaller rewrite for the
files ladertanken's catman writes (file version 5012, values as 8-byte floats in engineering
units), with little-endian fields that read the same on Linux as on Windows.
"""
import struct

import numpy as np

SUPPORTED_VERSION = 5012
VALUE_TYPES = {8: '<f8', 4: '<f4'}


class HeaderReader:
    """Read the header's fields in the order catman wrote them."""

    def __init__(self, content: bytes):
        """Start at the file's first byte."""
        self.content = content
        self.offset = 0

    def number(self, code: str) -> float:
        """Read one field: 'B' 1-byte, 'h' 2-byte, 'i' 4-byte integer, 'd' 8-byte float."""
        (value,) = struct.unpack_from('<' + code, self.content, self.offset)
        self.offset += struct.calcsize('<' + code)
        return value

    def text(self) -> str:
        """Read a string with its 2-byte length in front, in catman's Windows code page."""
        length = self.number('h')
        raw = self.content[self.offset:self.offset + length]
        self.offset += length
        return raw.decode('cp1252')  # catman uses Windows code page 1252

    def skip(self, byte_count: int) -> None:
        """Step over fields this reader doesn't keep."""
        self.offset += byte_count


def read_catman_bin(path: str) -> tuple[float, dict[str, np.ndarray]]:
    """
    Return dt [s] and {name: values} from catman's binary record.

    The values are in engineering units, as in catman's ASCII export. The time channel is left
    out, as in read_catman_ascii(). Refuse another file version, values that aren't floats,
    channels of different length or rate, and a file shorter than its header says.
    """
    with open(path, 'rb') as file:
        content = file.read()
    header = HeaderReader(content)
    version = header.number('h')
    if version != SUPPORTED_VERSION:
        raise ValueError(f'{path}: catman file version {version}; this reader knows '
                         f'{SUPPORTED_VERSION} only: export the record to ASCII (.ASC)')
    data_offset = header.number('i')
    header.text()
    for _ in range(32):
        header.text()
    channel_count = header.number('h')
    header.skip(4 + 4 * channel_count + 4)
    channels = []
    for _ in range(channel_count):
        header.skip(2)
        sample_count = header.number('i')
        name = header.text()
        header.text()
        header.text()
        header.skip(2)
        value_bytes = header.number('h')
        header.skip(8)
        extended_size = header.number('i')
        extended_start = header.offset
        header.skip(8)
        dt_ms = header.number('d')
        header.offset = extended_start + extended_size
        header.skip(2)
        header.skip(8 * header.number('B'))
        header.skip(2)
        header.text()
        header.skip(header.number('i'))
        channels.append((name, sample_count, value_bytes, dt_ms))
    if len({(samples, dt_ms) for _, samples, _, dt_ms in channels}) != 1:
        raise ValueError(f'{path}: the channels differ in length or sample rate: '
                         + ', '.join(f'{name} {samples} at {dt_ms} ms'
                                     for name, samples, _, dt_ms in channels))
    data_end = data_offset + sum(samples * width for _, samples, width, _ in channels)
    if data_end > len(content):
        raise ValueError(f'{path}: {len(content)} bytes, but header says {data_end}: '
                         'the file is cut short (maybe catman was closed before the record '
                         'finished writing)')
    values_by_name = {}
    offset = data_offset
    for name, sample_count, value_bytes, _ in channels:
        if value_bytes not in VALUE_TYPES:
            raise ValueError(f'{path}: {name} is stored as {value_bytes}-byte integers; export '
                             'the record as ASCII')
        values = np.frombuffer(content, VALUE_TYPES[value_bytes], sample_count, offset)
        offset += sample_count * value_bytes
        if not name.lower().startswith('time'):
            values_by_name[name] = values.astype(float)
    return channels[0][3] / 1000, values_by_name
