# SPDX-License-Identifier: Apache-2.0 OR MIT OR LGPLv2+ OR BSD-2-Clause
# Copyright (C) 2026 Karl Palsson <karlp@tweak.au>

from collections import OrderedDict

commands = OrderedDict([
    (0x0, ('NOP', 'No Operation')),
    (0x2, ('WAKEUP', 'Wakeup')),
    (0x3, ('WAKEUP', 'Wakeup')),
    (0x4, ('POWERDOWN', 'Power down')),
    (0x5, ('POWERDOWN', 'Power down')),
    (0x6, ('RESET', 'Reset')),
    (0x7, ('RESET', 'Reset')),
    (0x8, ('START', 'Start')),
    (0x9, ('START', 'Start')),
    (0xa, ('STOP', 'Stop')),
    (0xb, ('STOP', 'Stop')),
    (0x12, ('RDATA', 'Read by command')),
    (0x13, ('RDATA', 'Read by command')),
    (0x16, ('SYOCAL', 'System Offset Calibration')),
    (0x17, ('SYGCAL', 'System Gain Calibration')),
    (0x19, ('SFOCAL', 'Self Offset Calibration')),
])

regs = OrderedDict([
    (0, ('ID')),
    (1, ('Status')),
    (2, ('INPMUX')),
    (3, ('PGA')),
    (4, ('DATARATE')),
    (5, ('REF')),
    (6, ('IDACMAG')),
    (7, ('IDACMUX')),
    (8, ('VBIAS')),
    (9, ('SYS')),
    (0xa, ('OFCAL0')),
    (0xb, ('OFCAL1')),
    (0xc, ('OFCAL3')),
    (0xd, ('FSCAL0')),
    (0xe, ('FSCAL1')),
    (0xf, ('FSCAL3')),
    (0x10, ('GPIODAT')),
    (0x11, ('GPIOCON')),
])