"""
STM32 SDR Source

Reads the board's I/Q stream (interleaved little-endian int16 I,Q,I,Q... at 100 kS/s)
from the USB CDC port and tunes the board by sending "F<hz>\\n" whenever freq changes.

freq = LISTEN frequency in Hz (0.5 MHz .. 30 MHz), NOT the stream center.
The board puts its LO IF_OFFSET (7 kHz) below freq, so the output I/Q stream is
centered at freq - 7 kHz and the wanted signal sits at +7 kHz. Downstream blocks
must shift by +if_offset (the flowgraph xlate does this). The board also
accepts L<hz> (newline-terminated) to set the stream center directly (= F<hz + 7000>).
"""
import numpy as np
import serial
from gnuradio import gr


class blk(gr.sync_block):
    def __init__(self, port='/dev/ttyACM0', freq=10e6):
        gr.sync_block.__init__(self, name='STM32 SDR Source',
                               in_sig=None, out_sig=[np.complex64])
        # pyserial puts the tty in raw mode (no echo, no CR/LF translation)
        self._ser = serial.Serial(port, 115200, timeout=0.05)   # baud is ignored by USB CDC
        self._ser.reset_input_buffer()
        self._leftover = b''
        self.port = port
        self._freq = None
        self.freq = freq

    @property
    def freq(self):
        return self._freq

    @freq.setter
    def freq(self, f):
        self._freq = f
        self._ser.write(b'F%d\n' % int(round(f)))
        self._ser.flush()

    def work(self, input_items, output_items):
        out = output_items[0]
        want = len(out) * 4 - len(self._leftover)
        n = min(want, max(self._ser.in_waiting, 1024))
        data = self._leftover + self._ser.read(n)
        nsamp = len(data) // 4
        self._leftover = data[nsamp * 4:]
        if nsamp == 0:
            return 0
        s = np.frombuffer(data[:nsamp * 4], dtype='<i2').astype(np.float32) * (1.0 / 32768)
        # The board's I/Q are swapped (spectrum was mirrored about the LO),
        # so conjugate: Q -> -Q puts every signal at its true frequency.
        out[:nsamp] = s[0::2] - 1j * s[1::2]
        return nsamp

    def stop(self):
        self._ser.close()
        return True
