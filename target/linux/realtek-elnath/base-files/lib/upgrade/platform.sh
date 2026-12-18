# SPDX-License-Identifier: GPL-2.0-only
# One behaviour on every ONU (operator, 2026-10-18): the new image replaces the running one in the
# same bank, the configuration kept. A bank is the vendor's pair of UBI volumes -- ubi_k0/ubi_r0 booted
# with root=31:8, ubi_k1/ubi_r1 with root=31:11 (gluebi) -- the kernel a FIT its U-Boot reads 6 MiB
# of. They are updated in place, never removed and recreated, so their size and volume number -- what
# that U-Boot and that root= rely on -- stay.

REQUIRE_IMAGE_METADATA=1
CI_UBIPART=ubi_device

onu_member() {
	tar tf "$1" 2>/dev/null | grep -m 1 "^sysupgrade-[^/]*/$2\$"
}

onu_volume() {
	nand_find_volume "$(nand_find_ubi "$CI_UBIPART")" "$1"
}

# The overlay volume fstools mounts. The vendor's UBI has none: it is made once in its free space, at the board's
# declared size, by the step that installs our bank (here before a sysupgrade), never by a boot: a boot does not
# write the volume table stock shares (lib/preinit/75_onu_rootfs_data only says the overlay is then tmpfs).
onu_rootfs_data_size() {
	case "$(board_name)" in
	hsgq,g01) echo 16MiB ;;
	# stock's own UBI (/proc/mtd, dev results/stock_firmware/RTL9607F/HSGQ/X400AXF/dump.txt): 998 PEBs, its 7 volumes
	# take 603 LEBs of 124 KiB, ~371 stay free after UBI's reserves; 16 MiB = 133 LEBs, the volume made on the unit
	hsgq,x400axf) echo 16MiB ;;
	esac
}

onu_rootfs_data_ensure() {
	local size=$(onu_rootfs_data_size) ubi vol

	[ -n "$size" ] && [ -z "$(onu_volume rootfs_data)" ] || return 0
	ubi=$(nand_find_ubi "$CI_UBIPART")
	[ -n "$ubi" ] || { echo "No $CI_UBIPART UBI: no rootfs_data volume made."; return 1; }
	ubimkvol "/dev/$ubi" -N rootfs_data -s "$size" >/dev/null || {
		echo "Could not make the $size rootfs_data volume in $CI_UBIPART."
		return 1
	}
	# preinit has no device manager: the node fstools mounts is made here
	vol=$(onu_volume rootfs_data)
	ubi_mknod "/sys/class/ubi/$vol" 2>/dev/null
	[ -c "/dev/$vol" ] || { echo "Made rootfs_data, but no /dev/$vol node."; return 1; }
	echo "Made the $size rootfs_data volume in $CI_UBIPART."
}

onu_bank() {
	case " $(cat /proc/cmdline) " in
	*" root=31:8 "*) echo 0 ;;
	*" root=31:11 "*) echo 1 ;;
	esac
}

platform_check_image() {
	local img="$1" kernel root part vol size bank

	grep -qs ' /rom squashfs ' /proc/mounts || {
		echo "This ONU runs from RAM, not from its flash: the flash is not ours to replace."
		return 1
	}
	bank=$(onu_bank)
	[ -n "$bank" ] || {
		echo "This ONU did not boot from either of its banks (no root=31:8 or 31:11)."
		return 1
	}
	kernel=$(onu_member "$img" kernel)
	root=$(onu_member "$img" root)
	[ -n "$kernel" ] && [ -n "$root" ] || {
		echo "Not an ONU firmware image: no sysupgrade-<board>/kernel and root."
		return 1
	}
	[ "$(tar xf "$img" "$kernel" -O | dd bs=4 count=1 2>/dev/null | hexdump -v -e '1/1 "%02x"')" = d00dfeed ] || {
		echo "The kernel is not a FIT image."
		return 1
	}
	for part in ubi_k$bank:kernel ubi_r$bank:root; do
		vol=$(onu_volume "${part%%:*}")
		[ -n "$vol" ] || {
			echo "This ONU's UBI has no ${part%%:*} volume."
			return 1
		}
		size=$(tar xf "$img" "$(onu_member "$img" "${part#*:}")" -O | wc -c)
		[ "$size" -le "$(cat "/sys/class/ubi/$vol/data_bytes")" ] || {
			echo "The image's ${part#*:} ($size bytes) is larger than ${part%%:*}."
			return 1
		}
	done
	[ -n "$(onu_volume rootfs_data)" ] || [ -n "$(onu_rootfs_data_size)" ] || {
		echo "This ONU's UBI has no rootfs_data volume nor a declared size: the configuration could not be kept."
		return 1
	}
	return 0
}

platform_do_upgrade() {
	local member vol bank=$(onu_bank)

	sync
	onu_rootfs_data_ensure || return 1
	for member in ubi_k$bank:kernel ubi_r$bank:root; do
		vol=$(onu_volume "${member%%:*}")
		tar xf "$1" "$(onu_member "$1" "${member#*:}")" -O |
			ubiupdatevol "/dev/$vol" -s "$(tar xf "$1" "$(onu_member "$1" "${member#*:}")" -O | wc -c)" - || return 1
	done
	ubiupdatevol "/dev/$(onu_volume rootfs_data)" -t || return 1
	[ -z "$UPGRADE_BACKUP" ] || nand_restore_config "$UPGRADE_BACKUP"
}
