.. _hmi_actuator_demo:

Bluetooth: HMI-Actuator Demo
############################

.. contents::
   :local:
   :depth: 2

This sample demonstrates low-latency Bluetooth LE communication between a Human Machine Interface (HMI) device and an actuator using the nRF54L15's Shorter Connection Intervals (SCI) feature.

Requirements
************

The sample supports the following development kits:

.. table-from-sample-yaml::

You need two development kits to run this sample - one as central (HMI) and one as peripheral (actuator).

Overview
********

This sample is designed for applications requiring ultra-low latency wireless communication, such as:

* Industrial HMI to actuator/motor control
* Gaming peripherals
* Virtual/Augmented reality controllers
* Medical device interfaces

Key features:

**Shorter Connection Intervals (SCI)**
   Connection intervals as low as 375μs (0.375ms) using the BLE 6.2 SCI feature, providing sub-millisecond response times.

**Dual Role Support**
   Single firmware supports both central (HMI) and peripheral (actuator) roles, selected at runtime.

**RSSI Monitoring**
   Link quality monitoring with RSSI reported every second.

**Connection Status LED**
   LED0 blinks when disconnected and stays solid when connected.

**Latency Test GPIO**
   P1.00 pulses on command receipt for oscilloscope-based latency measurement.

**Coded PHY Option**
   Optional long-range mode using Coded PHY for extended coverage.

**DFU Support**
   MCUboot-compatible builds for over-the-air firmware updates on nRF54L10/nRF54L05.

Building and Running
********************

.. |sample path| replace:: :file:`samples/bluetooth/hmi_actuator_demo`

.. include:: /includes/build_and_run.txt

Standard Build
==============

.. code-block:: console

   west build -b nrf54l15dk/nrf54l15/cpuapp samples/bluetooth/hmi_actuator_demo --sysbuild

Build with DFU Support (nRF54L10/nRF54L05)
==========================================

For devices requiring firmware update capability:

.. code-block:: console

   west build -b nrf54l15dk/nrf54l10/cpuapp samples/bluetooth/hmi_actuator_demo --sysbuild -- -DSB_CONFIG_BOOTLOADER_MCUBOOT=y -DEXTRA_CONF_FILE=prj_dfu.conf

Build with Coded PHY
====================

For long-range operation:

.. code-block:: console

   west build -b nrf54l15dk/nrf54l15/cpuapp samples/bluetooth/hmi_actuator_demo --sysbuild -- -DEXTRA_CONF_FILE=prj_coded_phy.conf

Flashing
========

Flash to specific device using serial number:

.. code-block:: console

   west flash --snr <serial_number>

Testing
=======

1. Flash the sample to both development kits
2. Connect to both kits with a terminal emulator
3. On the first kit, press ``p`` to start as peripheral (actuator)
4. On the second kit, press ``c`` to start as central (HMI)
5. Observe the connection being established
6. Watch LED0 change from blinking to solid
7. View RSSI readings in the terminal every second
8. If DFU-enabled, use nRF Connect Device Manager for firmware updates

Sample Output
=============

Peripheral output::

   HMI-Actuator BLE Demo starting...
   Bluetooth initialized
   Local minimum connection interval: 750 us
   SCI defaults set (min=750 us, max=10000 us)
   Select role - c (central/HMI) or p (peripheral/actuator):
   Starting as Peripheral (Actuator)
   Advertising started
   Connected as peripheral
   Connection interval: 10000 us
   RSSI: -42 dBm
   RSSI: -41 dBm
   PHY updated: TX LE 2M, RX LE 2M
   Connection rate changed: interval 750 us, subrate 1, latency 0
   RSSI: -43 dBm

Central output::

   HMI-Actuator BLE Demo starting...
   Bluetooth initialized
   Local minimum connection interval: 750 us
   SCI defaults set (min=750 us, max=10000 us)
   Select role - c (central/HMI) or p (peripheral/actuator):
   Starting as Central (HMI device)
   Scanning started
   Device found: XX:XX:XX:XX:XX:XX, connectable: 1
   Connected as central
   Connection interval: 10000 us
   RSSI: -44 dBm
   Latency service discovery completed
   SCI service discovery completed
   Min intervals - Local: 750 us, Remote: 750 us, Common: 750 us
   Requesting connection interval: 750 us
   Connection rate changed: interval 750 us, subrate 1, latency 0
   Transmission Latency: 834 us
   RSSI: -42 dBm
   Transmission Latency: 792 us

Latency Measurement
==================

To measure end-to-end latency with an oscilloscope:

1. Connect probe to P1.00 on the peripheral device
2. The GPIO will pulse high briefly when a command is received
3. Trigger your oscilloscope on this pulse
4. Measure time from central's transmission to peripheral's GPIO assertion

Flash Memory Partitions
=======================

For DFU builds, the following partition layouts are used:

**nRF54L10** (1012 KB total):

* MCUboot: 64 KB
* Slot 0: 456 KB
* Slot 1: 456 KB
* Storage: 36 KB

**nRF54L05** (500 KB total):

* MCUboot: 64 KB
* Slot 0: 200 KB
* Slot 1: 200 KB
* Storage: 36 KB

Dependencies
************

This sample uses the following |NCS| libraries:

* :ref:`latency_readme`
* :ref:`latency_client_readme`
* :ref:`dk_buttons_and_leds_readme`

This sample uses the following `sdk-nrfxlib`_ libraries:

* :ref:`nrfxlib:softdevice_controller`

In addition, it uses the following Zephyr libraries:

* :file:`include/console.h`
* :ref:`zephyr:kernel_api`
* :ref:`zephyr:logging_api`
* :ref:`zephyr:gpio_api`
* :ref:`zephyr:bluetooth_api`

References
**********

For more information about Shorter Connection Intervals, see the `Bluetooth Core Specification`_ Vol 6, Part B:

* Section 5.1.32 Connection Rate Update procedure
* Section 5.1.33 Connection Rate Request procedure
* Section 5.1.30 Frame Space Update procedure
