## SPDX-License-Identifier: MIT OR Apache-2.0 OR BSD-2-Clause OR GPL-2.0-or-later
## Karl Palsson <karl.palsson@marel.com> 2025

import sigrokdecode as srd
from common.srdhelper import bitpack
from math import floor, ceil
import itertools

# lol, sigrokdecoders don't have type hints either
#def cobs_decode(encoded: bytes | bytearray) -> bytearray:
def cobs_decode(encoded):
    """
    https://rosettacode.org/wiki/Consistent_overhead_byte_stuffing#Python
    Note: this is fixed to 0 byte marker at the moment...
    """
    buffer = bytearray()
    code = 0xFF
    block = 0

    for byte in itertools.islice(encoded, len(encoded) - 1):
        if block:
            buffer.append(byte)
        else:
            if code != 0xFF:
                buffer.append(0)

            block = code = byte

            if not code:
                break

        block -= 1

    return buffer

class Decoder(srd.Decoder):
    api_version = 3
    id = 'cobs'
    name = 'COBS'
    longname = 'Consistent Overhead Byte Stuffing'
    desc = 'serial, framing'
    license = 'MIT OR Apache-2.0 OR BSD-2-Clause OR GPL-2.0-or-later'
    inputs = ['uart']
    outputs = ['uart']
    tags = ['Embedded/industrial']
    optional_channels = (
        {'id': 'line', 'name': 'Line', 'desc': 'Signal to decode'},
    )
    options = (
        # Would be ideal, but don't offer things we don't support (yet?)
        #{'id': 'marker', 'desc': 'Marker Byte', 'default': 0},
    )
    annotations = (
        ('datai', 'Data as integers'),
        ('datac', 'Data as ascii, where possible'),
    )
    annotation_rows = (
        ('data', 'data', (0,1,)),
    )

    def putp(self, ss, es, ann, msg):
        '''Put an annotation message 'msg' at 'pos'.'''
        self.put(ss, es, self.out_ann, [ann, [msg]])
    
    def to_printable(self, ch: int):
        if ch in range(32,127):
            return chr(ch)
        # lol, no f-strings in sigrok decoders
        #return f"[{ch:02x}]"
        return "[{:02x}]".format(ch)    

    def decode(self, ss, es, data):
        ptype, rxtx, pdata = data
        #print("K: ptype =", ptype)
        if ptype == 'PACKET':
            # yay, you have a nice patched uart decoder
            #print("got frame: ", ptype, rxtx, pdata)
            outp = cobs_decode(pdata)
            self.putp(ss, es, 0, str([int(x) for x in outp]))
            self.putp(ss, es, 1, ''.join([self.to_printable(x) for x in outp]))

            # Republish decoded 'PACKET' for higher layer
            # XXX for full "uart" decoder compat, we actually need to republish the bytes :|
            # (and honestly, do the scanning for cobs on the bytes, not packets)
            # We've taken a shortcut here to jsut decode on packets ourselves, but those aren't a real api
            # because the standard built in uart decoder doesn't produce these packet outputs
            self.put(ss, es, self.out_python, ('PACKET', rxtx, outp))
    
    def start(self):
        self.out_python = self.register(srd.OUTPUT_PYTHON)
        self.out_ann = self.register(srd.OUTPUT_ANN)

    def reset(self):
        pass
