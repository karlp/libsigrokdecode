# SPDX-License-Identifier: Apache-2.0 OR MIT OR LGPLv2+ OR BSD-2-Clause
# Copyright (C) 2026 Karl Palsson <karlp@tweak.au>

import math
import sigrokdecode as srd
from .lists import *

class Decoder(srd.Decoder):
    api_version = 3
    id = 'ads124s0x'
    name = 'ADS124S0x'
    longname = 'TI ADS124S0x'
    desc = 'Multichannel 24bit SD ADC.'
    license = 'mit'
    inputs = ['spi']
    outputs = []
    tags = ['Analog/digital', 'IC', 'Sensor']
    annotations = (
        ('command', 'Command'),
        ('read', 'Register read'),
        ('write', 'Register write'),
        ('warning', 'Warning'),
    )
    annotation_rows = (
        ('commands', 'Commands', (0,)),
        ('reads', 'Reads', (1,)),
        ('writes', 'Writes', (2,)),
        ('warnings', 'Warnings', (3,)),
    )

    def reset_data(self):
        self.expected = 0
        self.mosi_bytes, self.miso_bytes = [], []

    def __init__(self):
        self.reset()

    def reset(self):
        self.ss_cmd, self.es_cmd = 0, 0
        self.reset_data()

    def start(self):
        self.out_ann = self.register(srd.OUTPUT_ANN)

    def putx(self, data):
        self.put(self.ss_cmd, self.es_cmd, self.out_ann, data)

    def put_warn(self, pos, msg):
        self.put(pos[0], pos[1], self.out_ann, [3, [msg]])

    def decode(self, ss, es, data):
        ptype = data[0]
        if ptype == 'CS-CHANGE':
            # Bear in mind, that CS is optional according to the datasheet.
            # If we transition high mid-stream, toss out our data and restart.
            cs_old, cs_new = data[1:]
            if cs_old is not None and cs_old == 0 and cs_new == 1:
                if len(self.mosi_bytes) > 0 and len(self.mosi_bytes[1:]) < self.expected:
                    # Mark short read/write for reg at least!
                    self.es_cmd = es
                    write, reg = self.cmd & 0x80, self.cmd & 0x7f
                    rblob = regs.get(reg)
                    idx = 1 if write else 0
                    self.putx([idx, ['%s: %s' % (rblob[0], "SHORT")]])
                    self.put_warn([self.ss_cmd, es], "Short transfer!")
                self.reset_data()
            return

        # Don't care about anything else.
        if ptype != 'DATA':
            return
        mosi, miso = data[1:]

        if len(self.mosi_bytes) == 0:
            self.ss_cmd = ss
        self.mosi_bytes.append(mosi)
        self.miso_bytes.append(miso)

        self.cmd = self.mosi_bytes[0]
        rblob = commands.get(self.cmd)
        if rblob and self.cmd != 0:
            # This is the single byte commands
            self.es_cmd = es
            self.putx([0, [rblob[0]]])
        elif self.cmd == 0:
            # This is read direct, I mean, i tdoesn't _have_ to be, you can use anything, but 0 is by convention
            self.putx([0, "Read direct"])
        elif self.cmd >> 5 in [1,2]:
            # This is Read/Write reg
            # FIXME: nominally, you can read a full set out, but how to present that?
            regv = self.cmd & 0x1f
            reg = regs.get(regv)
            # keep going until... when? how do we know when to put things out? just ignore the data?
            ann = 1
            if self.cmd >> 5 == 2:
                ann = 2
            self.putx([ann, [reg[0]]])

        self.reset_data()
