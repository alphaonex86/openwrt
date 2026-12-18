#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# rxd_ax.h = rtw89's AX RX descriptor field masks, taken from the kernel's txrx.h ($1), never retyped.
set -e
txrx="$1"
[ -r "$txrx" ] || { echo "gen_rxd_ax.sh: no rtw89 txrx.h at '$txrx'" >&2; exit 1; }
{
	echo '/* generated from rtw89 txrx.h by gen_rxd_ax.sh: do not edit */'
	echo '#ifndef RXD_AX_H'
	echo '#define RXD_AX_H'
	echo '#include <linux/bits.h>'
	grep -E '^#define AX_RXD_[A-Z0-9_]+(_v1)?(_MASK)? (BIT|GENMASK)\(' "$txrx"
	echo '#endif'
} > rxd_ax.h.tmp
n=$(grep -c '^#define AX_RXD_' rxd_ax.h.tmp)
[ "$n" -ge 20 ] || { echo "gen_rxd_ax.sh: only $n AX_RXD fields in $txrx" >&2; rm -f rxd_ax.h.tmp; exit 1; }
mv rxd_ax.h.tmp rxd_ax.h
