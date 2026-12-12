.. SPDX-License-Identifier: GPL-2.0-or-later

Kernel driver msi-psu
=========================

Supported devices:

* MSI MEG Ai1300P

* MSI MEG Ai1000P

* MSI MPG Ai1300TS

Author: Jack Doan

Description
-----------

This driver provides a sysfs interface for MSI PSUs with a HID monitoring
interface.

Measurements for the output voltage and current for each rail are provided,
as well as total output power, temperature, and fan control.

Additional properties are available in debugfs, such as an efficiency
measurement, and switching to/from 12V mutli-rail mode

Sysfs entries
-------------

======================= ========================================================
curr1_input             Current on the 12v psu rail
curr2_input             Current on the 5v psu rail
curr3_input             Current on the 3.3v psu rail
curr4_input             Per-pin current, 12V-2x6 connector 1 (Ai1300TS only;
                        channels curr4..curr9 = pins 1..6)
curr10_input            Per-pin current, 12V-2x6 connector 2 (Ai1300TS only;
                        channels curr10..curr15 = pins 1..6)
fan1_input              RPM of psu fan
in0_input               Voltage of the psu ac input
in1_input               Voltage of the 12v psu rail
in2_input               Voltage of the 5v psu rail
in3_input               Voltage of the 3.3v psu rail
power1_input            Total power usage
pwm1                    PWM value for fan1. Writes to this file will switch set
                        pwm1_enable to manual control mode
pwm1_enable             PWM mode for fan1. (2) means "auto", and uses the
                        built-in fan curve. (1) means manual control
temp1_input             Temperature of the psu
======================= ========================================================

Usage Notes
-----------

It is a USB HID device, so it is auto-detected, supports hot-swapping and
several devices at once.

Debugfs entries
---------------

======================= ========================================================
multi_rail_enabled      Single or multi rail mode of the PCIe power connectors
                        (Ai1000P / Ai1300P only; the Ai1300TS has a single
                        combined 12V rail)
efficiency              An efficiency measurement, expressed as per-ten-thousand
(ex: 8512 == 85.12%)
product                 Product name of the psu
revision                Revision number of the psu
serial                  Serial number of the psu (only present on firmware
                        revisions that return a printable ASCII serial; the
                        Ai1300TS does, the Ai1000P / Ai1300P firmwares observed
                        so far return zeros and the entry is omitted)
uptime      Session uptime of the psu
uptime_total    Total uptime of the psu
vendor      Vendor name of the psu
======================= ========================================================

Notes on the MPG Ai1300TS
-------------------------

The MPG Ai1300TS (USB id 0db0:aa6f) has a single combined 12V rail, so the
per-rail registers (0x22 / 0x23) and the AC input register (0x20) NAK on this
firmware: in0_input is unavailable and the per-rail 12V enumeration does not
apply. Its PSU_REG_READ_EVERYTHING (0xE0) reply payload is 38 bytes: rail
currents only (no voltages), then the GPU Safeguard+ per-pin currents for the
two 12V-2x6 connectors, then watts, efficiency, temperature and fan. The
driver fills the voltage fields from the individual VOUT registers
(0x24 / 0x26 / 0x28), which this firmware answers, and exposes the per-pin
currents as hwmon curr channels 4..15. The serial register returns a
length-prefixed ASCII string on this firmware, exposed as the debugfs serial
blob. The driver dispatches the bulk-read parsing per variant at probe time;
all hwmon attributes work the same way from userspace.
