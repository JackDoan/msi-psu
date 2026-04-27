.. SPDX-License-Identifier: GPL-2.0-or-later

Kernel driver msi-psu
=========================

Supported devices:

* MSI MEG Ai1300P

* MSI MEG Ai1000P

* MSI MEG Ai1600 / Ai1600T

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
                        (Ai1000P / Ai1300P only; absent on Ai1600 which has a
                        single combined 12V rail)
efficiency              An efficiency measurement, expressed as per-ten-thousand
(ex: 8512 == 85.12%)
product                 Product name of the psu
revision                Revision number of the psu
serial                  Serial number of the psu (only present on firmware
                        revisions that return a printable ASCII serial; the
                        Ai1600(T) does, the Ai1000P / Ai1300P firmwares observed
                        so far return zeros and the entry is omitted)
uptime      Session uptime of the psu
uptime_total    Total uptime of the psu
vendor      Vendor name of the psu
======================= ========================================================

Notes on the Ai1600(T)
----------------------

The Ai1600 family has a single combined 12V rail, so the per-rail registers
(``PSU_REG_VOUT_12V_EACH_RAIL``, ``PSU_REG_IOUT_12V_EACH_RAIL``) and the
multi-rail mode register (``PSU_REG_MULTIRAIL``) NAK on this firmware. The
``PSU_REG_READ_EVERYTHING`` (``0xE0``) bulk read returns a 20-byte payload
(single combined 12V pair, then 5V, 3.3V, watts, efficiency, temperature, fan
RPM) instead of the 40-byte multi-rail payload returned by the Ai1000P and
Ai1300P. The driver dispatches the bulk-read parsing per variant at probe time;
all hwmon attributes work the same way from userspace.