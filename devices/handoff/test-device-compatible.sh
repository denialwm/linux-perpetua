#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Exercise the optional non-root compatible match with synthetic FDTs.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"

dtc -I dts -O dtb -o builtin.dtb <<'DTS'
/dts-v1/;
/ {
	compatible = "test,board";
	model = "Test board";
	#address-cells = <2>;
	#size-cells = <2>;
	memory@40000000 {
		device_type = "memory";
		reg = <0 0x40000000 0 0x80000000>;
	};
	reserved-memory {
		#address-cells = <2>;
		#size-cells = <2>;
		ranges;
	};
	chosen {
		bootargs = "rdinit=/init";
		fdt-handoff {
			stock-compatible = "test,soc";
			stock-model = "SoC";
			stock-device-compatible = "test,accessory", "test,alternate";
		};
	};
};
DTS

dtc -I dts -O dtb -o stock.dtb <<'DTS'
/dts-v1/;
/ {
	compatible = "test,soc", "test,accessory";
	model = "SoC";
	#address-cells = <2>;
	#size-cells = <2>;
	reserved-memory {
		#address-cells = <2>;
		#size-cells = <2>;
		ranges;
	};
	chosen { bootargs = ""; };
	memory@40000000 {
		device_type = "memory";
		reg = <0 0x40000000 0 0x80000000>;
	};
	first {
		compatible = "test,accessory";
		status = "disabled";
	};
	second { compatible = "test,other"; };
};
DTS

expect() {
	rc=0
	"$here/test" builtin.dtb stock.dtb 0x40080000 0x41000000 >result || rc=$?
	if [ "$rc" -ne "$1" ]; then
		echo "$2: expected $1, got $rc" >&2
		cat result >&2
		exit 1
	fi
	echo "PASS $2"
}

expect 2 "root and disabled nodes excluded"
fdtput -t s stock.dtb /second compatible test,accessory
expect 0 "later matching node with no status"
fdtput -t s stock.dtb /second status ok
expect 0 "vendor ok status"
fdtput -t s stock.dtb /second compatible test,alternate
fdtput -t s stock.dtb /second status okay
expect 0 "alternative compatible"
fdtput -t s stock.dtb / model Other
expect 2 "model still required"
fdtput -t s stock.dtb / model SoC
fdtput -t s stock.dtb /second status disabled
fdtput -d builtin.dtb /chosen/fdt-handoff stock-device-compatible
expect 0 "existing descriptions unchanged"
