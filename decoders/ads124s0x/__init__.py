# SPDX-License-Identifier: Apache-2.0 OR MIT OR LGPLv2+ OR BSD-2-Clause
# Copyright (C) 2026 Karl Palsson <karlp@tweak.au>
'''
This decoder stacks on top of the 'spi' PD and decodes TI ADS124S0x comms

The ADS124S0x are multi channel 24bit Sigma Delta ADCs

Testing has been done with an ADS124S08
'''

from .pd import Decoder
