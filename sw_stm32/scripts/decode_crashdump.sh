#!/bin/bash
# Decode a sensor crash report (*.CRASHDUMP or *.REBOOT from the SD card):
# PC, LR and the back-trace -> function, source file and line.
#
# usage: decode_crashdump.sh <report> [sw_sensor.elf]
#
# Without an ELF argument it uses build/elf/larus_sensor_stm32_v<version>.elf,
# kept by pack.py next to each update image, or the current Release build if
# that is exactly the firmware named in the report.
#
# The back-trace is heuristic: return addresses found on the stack. The first
# entries are reliable, deeper ones may be left over from calls that already
# returned - check whether the chain makes sense.

set -e

report="$1"
if [ ! -f "$report" ]; then
  echo "usage: $0 <file.CRASHDUMP|file.REBOOT> [sw_sensor.elf]" >&2
  exit 1
fi

script_dir=$(dirname "$(readlink -f "$0")")
stm32_dir=$(dirname "$script_dir")
repo_root=$(dirname "$stm32_dir")

firmware=$(sed -n 's/^Firmware: *\([^ \r]*\).*/\1/p' "$report")   # e.g. 0.8.2-81-gdaf525f
version=$(echo "$firmware" | sed -n 's/^\([0-9.]*-[0-9]*\).*/\1/p') # e.g. 0.8.2-81

elf="$2"
if [ -z "$elf" ]; then
  elf="$repo_root/build/elf/larus_sensor_stm32_v$version.elf"
  if [ ! -f "$elf" ]; then
    release_tag=$(sed -n 's/^#define GIT_TAG_INFO "\(.*\)".*/\1/p' "$stm32_dir/Core/Inc/git-commit-version.h" 2>/dev/null)
    if [ "$release_tag" = "$firmware" ]; then
      elf="$stm32_dir/Release/sw_sensor.elf"
    else
      echo "No ELF for firmware '$firmware' (looked for $elf," >&2
      echo "Release build is '$release_tag'). Pass the ELF as second argument." >&2
      exit 1
    fi
  fi
fi

addr2line=$(command -v arm-none-eabi-addr2line || true)
if [ -z "$addr2line" ]; then
  addr2line=$(ls /opt/st/stm32cubeide_*/plugins/*gnu-tools-for-stm32*/tools/bin/arm-none-eabi-addr2line 2>/dev/null | tail -1)
fi
if [ -z "$addr2line" ]; then
  echo "arm-none-eabi-addr2line not found" >&2
  exit 1
fi

echo "Report:   $report"
echo "Firmware: $firmware"
echo "ELF:      $elf"
echo

# $1 label, $2 hex address, $3 "return" for a return address
decode() {
  local value=$((16#$2))
  [ "$value" -eq 0 ] && return
  if [ "$3" = "return" ]; then
    value=$(( (value & ~1) - 2 )) # inside the BL / BLX: the line of the call
  fi
  printf '%-10s %s  ' "$1" "$2"
  "$addr2line" -f -C -i -p -e "$elf" "$(printf '0x%x' "$value")"
}

pc=$(sed -n 's/^PC: *\([0-9a-fA-F]*\).*/\1/p' "$report")
lr=$(sed -n 's/^LR: *\([0-9a-fA-F]*\).*/\1/p' "$report")
[ -n "$pc" ] && decode "PC" "$pc"
[ -n "$lr" ] && decode "LR" "$lr" return

n=0
for address in $(sed -n 's/^Backtrace:\(.*\)/\1/p' "$report" | tr -d '\r'); do
  decode "#$n" "$address" return
  n=$((n + 1))
done
[ "$n" -eq 0 ] && echo "(no back-trace in this report)"
exit 0
