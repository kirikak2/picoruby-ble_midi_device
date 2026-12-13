# BLE_MIDI_DEVICE as a picoruby-midibase transport, like UART::MIDI: getevent
# / putevent / handle, so the central (a computer, a tablet) can be a
# MIDIBASE::Router source and sink.
#
# Not in mrblib/: a build without picoruby-midibase (MIDoRI, which uses
# picoruby-midi) has no MIDIBASE to include. A build that has it adds this
# file in its build config (mruby only, as picoruby-midibase is):
#
#   conf.gem github: 'kirikak2/picoruby-ble_midi_device' do |spec|
#     spec.add_dependency 'picoruby-midibase'
#     spec.rbfiles << "#{spec.dir}/mrblib_midibase/ble_midi_device_midibase.rb"
#   end
#
# getevent hands out what arrived at once, not spaced out as picoruby-midi's
# input does (rx_latency does not delay it); its timestamp
# (last_event_timestamp_us, what MIDIBASE::Clock measures the tempo with) is
# when the central sent it, from the BLE-MIDI timestamps. getevent and
# read_available take from the same buffer: use one or the other.
#
#   ble = BLE_MIDI_DEVICE.instance
#   router = MIDIBASE::Router.new
#   router.connect(:ble, synth)
#   Task.new { loop { router.emit(:ble, ble.getevent) } }
class BLE_MIDI_DEVICE
  include ::MIDIBASE

  def initialize(time_signature: [4, 4], max_sysex_bytes: ::MIDIBASE::DEFAULT_MAX_SYSEX_BYTES)
    _init
    initialize_midibase(time_signature: time_signature, max_sysex_bytes: max_sysex_bytes)
  end

  # One message to the central, packed at once (BLE-MIDI frames whole
  # messages) instead of a byte at a time as MIDIBASE#putevent does.
  # @return [Integer, false] bytes sent, or false (not connected / buffer full)
  def putevent(command, *values)
    encoded = ::MIDIBASE.encode(command, *values)
    size = encoded.size
    bytes = "\0" * size
    i = 0
    while i < size
      bytes.setbyte(i, encoded[i])
      i += 1
    end
    _write_message(bytes) < 0 ? false : size
  end

  private def midi_read_byte
    _read_byte
  end

  private def midi_read_timestamp_us
    _read_timestamp_us || Machine.uptime_us
  end

  # A lone byte, as a single-byte USB-MIDI packet (CIN 0xF). putevent does
  # not come here.
  private def midi_write_byte(byte)
    _send_packet(0, 0x0F, byte, 0, 0)
  end
end
