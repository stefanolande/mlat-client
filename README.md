# mlat-client

This is a client that selectively forwards Mode S messages to a
server that resolves the transmitter position by multilateration of the same
message received by multiple clients.

The corresponding server code is available at
https://github.com/wiedehopf/mlat-server.

## Building

Due to conflicting packages with the same name, it's recommended to install in a Python virtual environment.
First set the direcory you'd like to install to, if that path is not writeable by your user, use `sudo su` to become root first.
```
VENV=/usr/local/share/wiedehopf-mlat-client/venv
```
Now the build / install, it's not a bad idea to recreate the virtual environment when rebuilding:
```
rm -rf "$VENV"
python3 -m venv "$VENV"
source "$VENV/bin/activate"
python3 -c "import setuptools" || python3 -m pip install setuptools
python3 -c "import asyncore" || python3 -m pip install pyasyncore
pip install .
```
Or you can run install.sh provided in this repository.

To run it, invoke:
```
/usr/local/share/wiedehopf-mlat-client/venv/bin/mlat-client
```


## Running

If you are connecting to a third party multilateration server, contact the
server's administrator for configuration instructions.

## Supported receivers

* Anything that produces Beast-format output with a 12MHz clock:
 * readsb, dump1090-mutability, dump1090-fa
 * an actual Mode-S Beast
 * airspy_adsb in Beast output mode
* Radarcape in 12MHz mode
* Radarcape in GPS mode

## Unsupported receivers

* The FlightRadar24 radarcape-based receiver. This produces a deliberately
crippled timestamp in its output, making it useless for multilateration.
If you have one of these, you should ask FR24 to fix this.

## License

Original work copyright 2015, [Oliver Jowett](mailto:oliver@mutability.co.uk).

Fork maintained by [wiedehopf (Matthias Wirth)](https://github.com/wiedehopf), copyright 2019-2025.

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received [a copy of the GNU General Public License](COPYING)
along with this program.  If not, see <http://www.gnu.org/licenses/>.

## Mode A/C synthetic frames (fork branch `modeac`, our own mlat-server only)

`--modeac-synthetic` asks the receiver (dump1090-fa with modeac-auto) for Mode A/C replies, labels
each Mode C run with its squawk (`mlat/client/modeac_pair.py`, copied from radioware-infra
`tools/modeac`), and sends the replies as synthetic short frames with a fake address `B0` + squawk
(squawk 1430 -> `B01430`): DF5 for A replies, DF4 (25 ft altitude) for labelled C replies, with the
timestamp of the reply. `--modeac-timing-only` sends only C runs labelled by a timing match. A squawk
that a Mode S or ADS-B aircraft had (DF5/DF21) in the last 300 s is not sent: that aircraft is on the
map already; `--modeac-send-modes` (for tests) sends it too, so that the results can be checked against
its ADS-B. Squawk 1000 (Mode S conspicuity code) is never sent. See `mlat/client/modeac.py`.

These frames are not real Mode S data. The client refuses to start, and sends none, unless the
server is on a non-global address (LAN, Tailscale, loopback). Never point this client at a public
network. The server needs a higher `MAX_GROUP` (mlat/config.py, default 15): one dwell gives about
10 identical frames per receiver.

Check: `python3 setup.py build_ext --inplace && python3 test_modeac.py`
