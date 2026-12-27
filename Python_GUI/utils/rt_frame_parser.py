"""Incremental parser for S<command><count>c<fixed-point integer>n frames."""
import re


class RtFrameParser:
    MAX_FRAME_CHARS = 256
    HEADER = re.compile(r"S([?av~])(\d{1,2})c")
    INTEGER = re.compile(r"[+-]?\d{1,7}\Z")

    def __init__(self):
        self.buffer = ""
        self.rejected = 0

    def reset(self):
        self.buffer = ""

    def feed(self, text):
        self.buffer += text
        frames = []
        while self.buffer:
            start = self.buffer.find("S")
            if start < 0:
                self.buffer = ""
                break
            self.buffer = self.buffer[start:]
            header_end = self.buffer.find("c")
            next_start = self.buffer.find("S", 1)
            if next_start >= 0 and (header_end < 0 or next_start < header_end):
                self.buffer = self.buffer[next_start:]
                self.rejected += 1
                continue
            if header_end < 0:
                if len(self.buffer) > 5:
                    self.buffer = ""
                    self.rejected += 1
                break
            header = self.HEADER.fullmatch(self.buffer[:header_end + 1])
            if not header:
                self.buffer = self.buffer[1:]
                self.rejected += 1
                continue
            command = header[1]
            count = int(header[2])
            if ((command == "~" and count != 1) or (command == "v" and count != 9)
                    or (command != "~" and not 2 <= count <= 16)):
                self.buffer = self.buffer[1:]
                self.rejected += 1
                continue
            cursor = header_end + 1
            values = []
            invalid = False
            incomplete = False
            for _ in range(count):
                end = self.buffer.find("n", cursor)
                restart = self.buffer.find("S", cursor)
                if restart >= 0 and (end < 0 or restart < end):
                    invalid = True
                    break
                if end < 0:
                    incomplete = True
                    break
                token = self.buffer[cursor:end]
                if not self.INTEGER.fullmatch(token):
                    invalid = True
                    break
                values.append(int(token) / 100.0)
                cursor = end + 1
            if invalid:
                self.buffer = self.buffer[1:]
                self.rejected += 1
                continue
            if incomplete:
                if len(self.buffer) > self.MAX_FRAME_CHARS:
                    self.buffer = ""
                    self.rejected += 1
                break
            frames.append((command, values))
            self.buffer = self.buffer[cursor:]
        return frames
