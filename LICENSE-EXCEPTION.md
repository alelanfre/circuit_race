# Additional permission under GNU GPL version 3 section 7

Circuit Race is licensed under the GNU General Public License version 3
([LICENSE](LICENSE)). The copyright holders of Circuit Race grant the
following additional permission, as allowed by section 7 of that license.

## Why

The optional WiFi link of the ESP32-S3 firmware (Cargo feature `wifi-agent`
in `firmware/`) has to link Espressif Systems' Wi-Fi, Bluetooth and PHY
libraries. Espressif publishes them under the Apache License 2.0 but only in
binary (object code) form, without source code. Without this permission, a
firmware binary that contains them could not be conveyed under the GPL,
because the GPL requires the Corresponding Source of the whole work.

The default firmware build does not contain these libraries: the permission
matters only for builds made with the `wifi-agent` feature.

## Permission

If you modify this Program, or any covered work, by linking or combining it
with Espressif Systems' binary-only Wi-Fi, Bluetooth and PHY libraries for
ESP32-series chips (for example as distributed in the `esp-wifi-sys` /
`esp-wifi-sys-esp32s3` crates), or a modified version of those libraries,
containing parts covered by the terms of their license (Apache License 2.0),
the licensors of this Program grant you additional permission to convey the
resulting work. Corresponding Source for a non-source form of such a
combination need not include the source code for the parts of those
libraries used, but shall include the source code of the covered work.

All other terms of the GNU General Public License version 3 still apply to
Circuit Race itself, and the Espressif libraries remain under their own
license.

This text is not legal advice.
