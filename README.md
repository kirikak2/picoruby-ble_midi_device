# picoruby-ble_midi_device

BLE-MIDI device (peripheral) transport for PicoRuby: the board advertises the
BLE-MIDI service and a Mac / iPad / PC connects to it. A
[picoruby-midi](../picoruby-midi) transport like picoruby-usb_midi_device.

```ruby
require 'ble_midi_device'

BLE_MIDI_DEVICE.enable = true             # advertise (asynchronous)
dev = BLE_MIDI_DEVICE.instance
dev.connected?                            # linked and subscribed
MIDI::Device.new(dev).note_on(60, 100)
BLE_MIDI_DEVICE.info                      # state, peer, MTU, interval, counters
BLE_MIDI_DEVICE.rx_latency = 20           # ms (:auto by default, 0 = off)
```

- Ports: ESP32, on NimBLE through picoruby-ble's ESP32 port (its shared
  NimBLE owner, `nimble_owner.h`), and RP2040 / RP2350 with a CYW43439
  (Pico W / Pico 2 W) on BTstack (see [RP2040 / RP2350](#rp2040--rp2350)).
  The host project compiles the port and defines `BLE_MIDI_DEVICE_ENABLED=1`;
  without it the port is stubs.
- BLE-MIDI framing: picoruby-midi_transport's `ble_midi_codec.h`.
- Build-time knobs (name, connection interval, queues, task):
  `include/ble_midi_device_config.h`.
- Incoming messages keep the spacing of the central's timestamps
  (`rx_latency`; a constant delay instead of the connection interval's
  jitter). picoruby-midi_transport's `ble_midi_sync_*` and picoruby-midi's `midi_timed_ring.h`.
- Works alongside picoruby-ble's `BLE` class: while its peripheral
  advertises, ours pauses (one advertising set at a time).
- The link is process-wide C state: it survives script changes.

## With picoruby-midibase

Without picoruby-midi, `mrblib_midibase/ble_midi_device_midibase.rb` makes
`BLE_MIDI_DEVICE` a
[picoruby-midibase](https://github.com/picoruby/picoruby/tree/master/mrbgems/picoruby-midibase)
transport, like `UART::MIDI`: `getevent` / `putevent` / `handle`, so the
central (a computer, a tablet) can be a `MIDIBASE::Router` source and sink.
It is not in `mrblib/` (a build without picoruby-midibase has no `MIDIBASE`
to include); a build that has it adds the file (mruby only, as
picoruby-midibase is):

```ruby
conf.gem github: 'kirikak2/picoruby-ble_midi_device' do |spec|
  spec.add_dependency 'picoruby-midibase'
  spec.rbfiles << "#{spec.dir}/mrblib_midibase/ble_midi_device_midibase.rb"
end
```

```ruby
BLE_MIDI_DEVICE.enable = true
ble = BLE_MIDI_DEVICE.instance
router = MIDIBASE::Router.new
router.connect(:ble, synth)                        # e.g. PSG::Synth
Task.new { loop { router.emit(:ble, ble.getevent) } }
ble.putevent(:note_on, 0, 60, 100)                 # to the central
```

- `putevent` packs the whole message into one BLE-MIDI frame (not a byte at
  a time); it returns the bytes sent, or false when not connected or the
  buffer is full.
- `getevent` hands out what has arrived at once: `rx_latency` does not
  delay it. Its timestamp (`last_event_timestamp_us`, what
  `MIDIBASE::Clock` measures the tempo with) is when the central sent it,
  from the BLE-MIDI timestamps.
- `bytes_available` does follow `rx_latency`: a loop that checks it before
  calling `getevent` sees a message only a connection interval and some
  later. Set `BLE_MIDI_DEVICE.rx_latency = :off` for such a loop.
- `getevent` and `read_available` take from the same buffer: use one or the
  other.

## RP2040 / RP2350

`ports/rp2040/ble_midi_device.c` is the same C API and behaviour on BTstack,
for a Pico W / Pico 2 W (CYW43439). The BTstack host is shared with
picoruby-ble_midi_host and picoruby-ble's `BLE` class: the device is a client of
picoruby-ble's shared owner (`ports/rp2040/btstack_owner.h`), which sets L2CAP,
SM (Just Works, bonding), the ATT server and the GATT client up once, powers
the HCI while any client holds it, joins the clients' ATT databases into one
(each keeps its own handles) and hands each link's events to the client that
made it.

The build (R2P2's `CMakeLists.txt`, where there is a CYW43):

- defines `BLE_MIDI_DEVICE_ENABLED=1`;
- compiles picoruby-ble's `ports/rp2040` (the shared owner), and adds
  picoruby-midi_transport's `include/`, picoruby-ble's `ports/rp2040` and
  this gem's `include/` to the include path;
- turns the GATT database into `ble_midi_device_gatt.h` with pico-sdk's
  `pico_btstack_make_gatt_header` (BTstack's `compile_gatt.py`):

  ```cmake
  pico_btstack_make_gatt_header(${PROJECT_NAME} PRIVATE
    ${PICORUBY_ROOT}/mrbgems/picoruby-ble_midi_device/ports/rp2040/ble_midi_device_gatt.gatt)
  ```

- gives BTstack a link for the device. picoruby-ble's `btstack_config.h`
  has 1 link by default (the `BLE` class alone); R2P2's build defines, for
  the whole target (the BTstack sources read them too),
  `MAX_NR_HCI_CONNECTIONS=3` (the device, one host link and the `BLE`
  class), `MAX_NR_GATT_CLIENTS=2` and
  `PICORUBY_BTSTACK_MAX_PERIPHERAL_LINKS=2` (the device and a `BLE`
  peripheral connected at the same time).

Limits, against the ESP32 port:

- The CYW43 must be up first: `CYW43.init` in Ruby. Until then `enable`
  reports `:error`.
- With picoruby-ble's `BLE` class as a peripheral, both GATT databases are
  served side by side; the device's Generic Access service (the name) is
  the one kept. A `BLE` peripheral starting or stopping while a central is
  connected to us changes the database, which restarts the HCI: the links
  drop and the device advertises again. Links made as a central (the
  BLE-MIDI host's) alone do not restart it.
- No task of its own. R2P2 runs the CYW43 in poll mode, so BTstack and its
  callbacks run only where the async_context is polled (picoruby-machine's
  scheduler hook and idle); `enable` calls BTstack from the VM. Sending
  pushes to a ring and has the next poll notify, without
  `BLE_MIDI_DEVICE_TX_BATCH_US`.
- Smaller rings fit the RAM: R2P2 builds with 64 packets each way
  (`BLE_MIDI_DEVICE_RX_PACKETS` / `_TX_PACKETS`; 256 by default).
- The device stops advertising once connected (the owner turns advertising
  off on each connection, as NimBLE does).
- Bonds are BTstack's (its flash bank); there is no forget.
- Checked on a Pico 2 W (RP2350) with R2P2 and picoruby-midibase, sending
  and receiving with a Mac; at the same time as picoruby-ble_midi_host
  (a Mac and an OP-1 field, both ways), and next to a `BLE` class
  peripheral (a phone subscribed to the peripheral's characteristic while
  a Mac or an OP-1 field played through the device: two links as a
  peripheral at once). A Pico W
  (RP2040) builds the same port, but R2P2's RP2040 build is femtoruby only,
  without picoruby-midibase.

Design and details: Midori's docs/BLE_MIDI.md.
