# LoRa
This project implements a Linux LoRa device driver using the IEEE 802.15.4 MAC
interface.

## Compatible Chips
* Semtech SX1276/77/78/79

## Folders
* [LoRa](/LoRa): The LoRa source and build files.
* [dts-overlay](/dts-overlay): The Device Tree overlays.
* [test-application](/test-application): User space applications for demo purposes / testing.

## Build and Install

### 0. Assumptions

These directions assume the following:
* You are logged in to your target host device.
* Have access to a complete C toolchain/make.
* Are capable of escalating privileges using the sudo command.

### 1. Build
```sh
% cd LoRa
% make
```

### 2. Install
```sh
% sudo make install
```

### 3. Load module
```sh
% modprobe sx1278
```

### 3.a. Device Trees

If the target uses Device Tree mechanism, e.g., an Arduino, Raspberry Pi, etc,
its device tree may need to be updated first.

#### Raspberry Pi Device Tree files

A device tree overlay for Raspberry Pi is provided in the
[dts-overlay](/dts-overlay) folder.

The following commands build and install the device tree overlay built for a
Raspberry Pi:
```sh
% cd dts-overlay
% sudo gmake
```

*Note*: A reboot is required after installing the DTS overlay.

### 4. Check the installed module
```sh
% dmesg
```

## License
Under Dual BSD/GPL

## Contributors
* Jian-Hong, Pan <starnight AT g.ncu.edu.tw>
* Dmitry Shmidt <dimitrysh AT google.com>
