#!/bin/bash
# handover-config.sh - enforce the boot state the shielded stock->nvidia_rs handover needs.
#
# ./install.sh always rewrites /etc/modprobe.d/nvdriver.conf (blacklist nvidia +
# install nvidia /bin/false), re-enables nvdriver-devnodes.service and republishes
# /etc/modules-load.d/nvdriver.conf. Left alone that makes nvidia_rs claim the GPU
# during initramfs, before any driver-free stock init - and a stock driver that
# later tries to load fails with "No supported GPUs" or "exports duplicate symbol".
# Run this after every ./install.sh on the handover box.
set -u
D=0000:17:00.0
sudo rm -f /etc/modprobe.d/nvdriver.conf
sudo systemctl disable --now nvdriver-devnodes.service >/dev/null 2>&1
sudo rm -f /etc/modules-load.d/nvdriver.conf
printf 'nvidia\nnvidia_uvm\n' | sudo tee /etc/modules-load.d/nvidia-uvm.conf >/dev/null
K=$(uname -r)
# Keep nvidia_rs out of the initramfs (real root keeps the .ko so shield6 can modprobe it).
if sudo lsinitramfs "/boot/initrd.img-$K" | grep -q nvidia_rs; then
  echo "initramfs still carries nvidia_rs: rebuilding"
  sudo update-initramfs -u >/dev/null 2>&1
fi
sudo depmod -a
echo "modprobe.d nvidia rules : $(sudo grep -rc 'install nvidia' /etc/modprobe.d/ 2>/dev/null | grep -v ':0' | tr '\n' ' ' || echo none)"
echo "devnodes service        : $(systemctl is-enabled nvdriver-devnodes.service 2>&1)"
echo "modules-load.d          : $(ls /etc/modules-load.d/ | tr '\n' ' ')"
echo "initramfs nvidia_rs     : $(sudo lsinitramfs /boot/initrd.img-$K | grep -c nvidia_rs)"
echo "gpu driver              : $(basename "$(sudo readlink /sys/bus/pci/devices/$D/driver 2>/dev/null || echo none)")"
