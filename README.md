# uhdgps

uhdgps is a real-time GPS L1 C/A signal simulator for UHD devices
(USRP B210 and compatible boards). It generates the GPS L1 C/A baseband
signal on the host at 2.5 Msps and streams it continuously to the device
through the UHD C API. A GPS receiver connected to the device then computes
a fix for a static, file-driven or interactively controlled position.
Only GPS L1 C/A is supported. uhdgps runs on Linux only.

## Safety and legal notice

**Never radiate GNSS signals over the air.** Transmitting on the GPS L1
band can disrupt navigation and timing systems used by other people and is
illegal in most countries.

- Feed the output to the receiver by cable through suitable attenuators,
  or operate the transmitter and receiver inside a shielded enclosure.
- Do not connect an antenna to the TX port.
- You are responsible for complying with the regulations that apply where
  you use this software.

## Requirements

- Linux. Tested on Ubuntu 24.04.
- UHD 4.x (tested with the Ubuntu package, UHD 4.6.0.0).
- A USRP B2xx device (tested with the B210).
- A USB 3 port.
- gcc, make and pkg-config.

## Installing UHD from Ubuntu packages

Install the library, headers and tools:

```sh
sudo apt update && sudo apt install -y libuhd-dev uhd-host
```

Download the FPGA and firmware images for B2xx devices. They are
installed in `/usr/share/uhd/images`:

```sh
sudo uhd_images_downloader -t b2xx
```

### USB permissions

The `uhd-host` package normally installs a udev rule that lets normal
users access the device. Check for it:

```sh
grep -l 2500 /lib/udev/rules.d/*uhd* /etc/udev/rules.d/*uhd* 2>/dev/null
```

If no rule is found, add one for the B200/B210 (USB VID 2500, PID 0020),
reload udev and replug the device:

```sh
echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="2500", ATTRS{idProduct}=="0020", MODE:="0666"' | \
    sudo tee /etc/udev/rules.d/60-uhd-b2xx.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### Checking the installation

```sh
uhd_config_info --version
uhd_find_devices
uhd_usrp_probe
```

`uhd_usrp_probe` loads the FPGA image and prints the device tree. Run it
once before using uhdgps to confirm that the device works.

### Note on Boost

Ubuntu's `uhd.pc` adds `-lboost_system` to `pkg-config --libs uhd`.
uhdgps uses only the UHD C API, so the Makefile removes every
`-lboost_*` flag from that output and links with `-luhd` only.
`libboost-system-dev` is not needed.

### UHD built from source

Building UHD from source also works. Any UHD 4.x release whose B200 FPGA
compat number is 16 can be used, as long as `pkg-config` finds its `uhd.pc`.

## Building uhdgps

Build dependencies: `gcc`, `make`, `pkg-config` and `libuhd-dev` (or a
UHD installation built from source).

```sh
sudo apt install -y build-essential pkg-config
git clone https://github.com/osqzss/uhdgps.git
cd uhdgps
make
```

To remove the build output:

```sh
make clean
```

## Usage

Running `./uhdgps` without options prints:

```
Usage: uhdgps [options]
Options:
  -e <gps_nav>     RINEX navigation file for GPS ephemerides (required)
  -y <yuma_alm>    YUMA almanac file for GPS almanacs
  -u <user_motion> User motion file (dynamic mode)
  -g <nmea_gga>    NMEA GGA stream (dynamic mode)
  -l <location>    Lat,Lon,Hgt (static mode) e.g. 35.274,137.014,100
  -t <date,time>   Scenario start time YYYY/MM/DD,hh:mm:ss
  -T <date,time>   Overwrite TOC and TOE to scenario start time
  -d <duration>    Duration [sec] (max: 86400)
  -a <tx_gain>     TX gain [dB] above the minimum output level (default: 0)
  -m <elv_mask>    Elevation mask [deg] (default: 0)
  -i               Interactive mode: North='w', South='s', East='d', West='a'
  -I               Disable ionospheric delay for spacecraft scenario
  -N               Disable tropospheric delay
  -p               Disable path loss and hold power level constant
  -D <args>        UHD device args, e.g. "serial=31XXXXX" or "type=b200"
                   (default: first device found)
```

Details:

| Option | Details |
|--------|---------|
| `-e` | Required. RINEX 2 GPS navigation file (daily broadcast ephemeris). |
| `-y` | YUMA almanac for subframes 4 and 5. Cannot be combined with `-T`. |
| `-u` | CSV file, one line per 0.1 s: `time,x,y,z` (ECEF, meters). |
| `-g` | Text file of NMEA GGA sentences, one position per 0.1 s. |
| `-l` | Static position: latitude and longitude in degrees, height in meters. Without `-l`, `-u` or `-g`, the static position is 40.7850916,-73.968285,100. |
| `-t` | Start time (GPS time). Must lie within the ephemeris file. Without `-t` or `-T`, the run starts at the earliest ephemeris time in the file. |
| `-T` | Like `-t`, but shifts the ephemeris TOC/TOE to the start time. `-T now` uses the current UTC time of the host. |
| `-d` | Run length in seconds, 0 to 86400. Default: 86400 in static mode, the length of the file in dynamic mode. |
| `-a` | Integer dB above the device minimum TX gain. Negative values are replaced by 0; values above the device maximum are clipped with a warning. |
| `-m` | Satellites below this elevation (0 to 90 degrees) are not simulated. |
| `-i` | Move the position with the keyboard (see below). |
| `-D` | UHD device arguments, for example `serial=...`, `type=b200`, `fpga=...`. |

Up to 12 satellites are simulated at once. The signal is transmitted at
1575.42 MHz from the `TX/RX` port of channel 0.

### Examples

The repository includes a sample ephemeris file (`brdc3360.26n`) and a circular user motion file (`circle.csv`).

Static location, sample ephemeris shifted to the current time:

```sh
./uhdgps -e brdc3360.26n -l 35.274,137.014,100 -T now
```

User motion file:

```sh
./uhdgps -e brdc3360.26n -u circle.csv -T now
```

NMEA GGA stream (`track.nmea` is your own file):

```sh
./uhdgps -e brdc3360.26n -g track.nmea -T now
```

Interactive mode, starting from a static location:

```sh
./uhdgps -e brdc3360.26n -l 35.274,137.014,100 -T now -i
```

| Key | Action |
|-----|--------|
| `w` | North |
| `s` | South |
| `d` | East |
| `a` | West |
| `q` | Quit |

Each press of the key for the current direction adds 0.2 m/s, up to
2.7 m/s (about 10 km/h). With no key or another key, the speed drops by
0.2 m/s every 0.1 s until it stops; a new direction takes effect once the
speed reaches zero.

Ten minutes with a 10 degree elevation mask:

```sh
./uhdgps -e brdc3360.26n -l 35.274,137.014,100 -T now -d 600 -m 10
```

TX gain 10 dB above the minimum:

```sh
./uhdgps -e brdc3360.26n -l 35.274,137.014,100 -T now -a 10
```

Select a device by serial number:

```sh
./uhdgps -D "serial=<serial>" -e brdc3360.26n -l 35.274,137.014,100 -T now
```

### Output level and attenuation

`-a` sets the gain in dB above the minimum TX gain of the device. At
start-up uhdgps prints the gain range of the device and the gain applied,
as `TX gain: +<a> dB above minimum (overall <gain> dB)`.

Even at `-a 0` the output is much stronger than a real GPS signal. Put
TODO(maintainer) dB of external attenuation between the TX/RX port and the
receiver at `-a 0`, and add the same number of dB as any `-a` value you
use.

### Stopping and status messages

Press `q` or `Ctrl-C` to stop. uhdgps ends the burst, closes the device
and prints the number of underflows and sequence errors:

```
Done!
Underflows: 0, sequence errors: 0
```

While running, uhdgps writes single characters to stderr:

- `U` - underflow: the host did not deliver samples in time and the device
  ran out of data. The transmitted signal has a gap.
- `S` - sequence error: a packet between the host and the device was lost.

A steady stream of these characters means the host cannot keep up (see
Troubleshooting).

### Getting a current navigation file

Download a daily GPS broadcast ephemeris file in RINEX 2 format
(`brdcDDD0.YYn`, where DDD is the day of year and YY the year) from an IGS
data center, for example NASA CDDIS (https://cddis.nasa.gov/, free
registration required). Decompress it before use.

With `-t`, or without a time option, the start time must lie within the
time span of the file. With `-T`, the TOC and TOE of the ephemerides are
overwritten to the scenario start time, so an old file can be used at the
current time.

## Selecting devices and FPGA images

### Several boards on one host

Without `-D`, uhdgps opens the first device UHD finds. With more than one
board connected, select one with `serial=`. List the serial numbers with:

```sh
uhd_find_devices
```

### B210 clones with an Artix-7 FPGA

The OpenSourceSDRLab B210 clone uses an Artix-7 (XC7A75T) FPGA. It needs
its own FPGA image, which is incompatible with the Spartan-6 image of the
Ettus B210.

**Do not overwrite `usrp_b210_fpga.bin` in the UHD images directory**
(`/usr/share/uhd/images`). Keep the clone image in its own directory, for
example:

```
~/uhd-images/b210-xc7a75t/usrp_b210_fpga.bin
```

and load it with the UHD `fpga=` device argument (absolute path),
combined with `serial=`:

```sh
# B210 clone (Artix-7)
./uhdgps -D "serial=<clone_serial>,fpga=/home/<user>/uhd-images/b210-xc7a75t/usrp_b210_fpga.bin" \
    -e brdc3360.26n -l 35.274,137.014,100 -T now

# Ettus B210 (stock image from /usr/share/uhd/images)
./uhdgps -D "serial=<ettus_serial>" -e brdc3360.26n -l 35.274,137.014,100 -T now
```

The same arguments work with the UHD tools:

```sh
uhd_usrp_probe --args="serial=<clone_serial>,fpga=/home/<user>/uhd-images/b210-xc7a75t/usrp_b210_fpga.bin"
```

Notes:

- An error mentioning `fx3 is in state 5` on the clone means the stock
  Spartan-6 image was loaded: `fpga=` is missing or the path is wrong.
- The clone image reports FPGA compat number 16, the same as UHD 4.4
  through the current release, so any of these UHD versions works with it.
- The FX3 caches the hash of the loaded image, so reopening the device with
  the same image is fast.
- Alternatively, set `UHD_IMAGES_DIR` to the clone image directory. This
  applies to every device the process opens, so it is less convenient
  when an Ettus B210 is connected as well.

## Tested hardware

- Ettus Research USRP B210
- OpenSourceSDRLab B210 clone (Artix-7 XC7A75T)
- u-blox NEO-M8T receiver
- UHD 4.6.0.0 (Ubuntu package) on Ubuntu 24.04

## Troubleshooting

**No devices found.** Check the cable and run `uhd_find_devices`. If
`lsusb` shows the device (ID `2500:0020`) but UHD does not, check the udev
rule and replug.

**Permission errors.** The udev rule is missing or was not reloaded. See
"USB permissions" above.

**USB 2 operation.** `uhd_usrp_probe` reports the USB speed. If the board
runs at USB 2 speed, move it to a USB 3 port and use a USB 3 cable.

**FPGA compat number mismatch.** UHD refuses an FPGA image built for a
different compat number. For the Ettus B210, rerun
`sudo uhd_images_downloader -t b2xx` so that the images match the installed
UHD. For a clone, use an image whose compat number matches your UHD
version.

**`cannot find -lboost_system` at link time.** The current Makefile
filters out `-lboost_*`. If you link with your own command or an older
Makefile, drop that flag or install `libboost-system-dev`.

**Underflows (`U`).** Set the CPU frequency governor to `performance` and
close other heavy programs:

```sh
sudo apt install -y linux-tools-common linux-tools-$(uname -r)
sudo cpupower frequency-set -g performance
```

## License

MIT License. See [LICENSE](LICENSE).
