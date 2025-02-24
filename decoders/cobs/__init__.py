## SPDX-License-Identifier: MIT OR Apache-2.0 OR BSD-2-Clause OR GPL-2.0-or-later
## Karl Palsson <karl.palsson@marel.com> 2025

'''
COBS (Consistent Overhead Byte Stuffing) Decoder
At the time of writing, expected to be stacked on the UART decoder, or any
other decoder that can provide 'FRAME' python packets as input.
(In the UART decoder, this is handled by specifying your COBS delimiter, normally 0)
The "output" is uart? (is it?) (again) but not as complete
'''

from .pd import Decoder
