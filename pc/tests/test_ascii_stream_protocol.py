from __future__ import annotations

import unittest

from pc.protocol import AsciiStreamParser, StreamError


class AsciiStreamParserTests(unittest.TestCase):
    def test_fragmented_and_coalesced_lines(self):
        parser = AsciiStreamParser()
        self.assertEqual(parser.feed(b"T,1,2"), [])
        records = parser.feed(b",3,4,5,6,0,8\nACK,id=1,name=HELLO,detail=OK\n")
        self.assertEqual([kind for kind, _ in records], ["ascii", "ascii"])
        self.assertEqual(records[0][1], "T,1,2,3,4,5,6,0,8")
        self.assertEqual(records[1][1], "ACK,id=1,name=HELLO,detail=OK")

    def test_zero_byte_discards_until_newline(self):
        parser = AsciiStreamParser()
        records = parser.feed(b"bad\x00binary\nT,1,2,3,4,5,6,0,8\n")
        self.assertEqual(len(records), 2)
        self.assertEqual(records[0][0], "error")
        self.assertIsInstance(records[0][1], StreamError)
        self.assertEqual(records[1][0], "ascii")

    def test_overflow_resynchronizes(self):
        parser = AsciiStreamParser(max_line=8)
        records = parser.feed(b"1234567890\nOK\n")
        self.assertEqual(records[0][0], "error")
        self.assertEqual(records[1], ("ascii", "OK"))


if __name__ == "__main__":
    unittest.main()
