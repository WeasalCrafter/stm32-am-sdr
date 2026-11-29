"""
Channel AGC (complex in -> complex out)

Peak-tracking AGC that works in dB, so attack/decay are real time constants
regardless of signal level (unlike agc/agc2, whose gain moves linearly).
The gain is updated once per 1 ms chunk from that chunk's peak and ramped
across the chunk, so loud transients are caught before they are output.

decay_s  : seconds for the gain to recover after a loud peak. <= 0 turns
           the AGC off and applies manual_gain_db instead.
manual_gain_db : fixed gain used when the AGC is off.
reference : target output peak magnitude.
"""
import numpy as np
from gnuradio import gr


class blk(gr.sync_block):
    def __init__(self, samp_rate=100e3, decay_s=0.5, manual_gain_db=0.0,
                 reference=0.3, max_gain_db=90.0):
        gr.sync_block.__init__(self, name='Channel AGC',
                               in_sig=[np.complex64], out_sig=[np.complex64])
        self.samp_rate = samp_rate
        self.decay_s = decay_s
        self.manual_gain_db = manual_gain_db
        self.reference = reference
        self.max_gain_db = max_gain_db
        self._chunk = max(1, int(samp_rate * 1e-3))
        self._g_db = 0.0          # current AGC gain (dB)

    def work(self, input_items, output_items):
        x = input_items[0]
        out = output_items[0]
        n = len(x)

        if self.decay_s <= 0:
            out[:] = x * np.float32(10 ** (self.manual_gain_db / 20.0))
            self._g_db = self.manual_gain_db   # start from here if AGC is re-enabled
            return n

        C = self._chunk
        m = -(-n // C)                          # number of chunks (last may be short)
        pad = np.zeros(m * C, dtype=np.float32)
        pad[:n] = np.abs(x)
        peaks = pad.reshape(m, C).max(axis=1)
        peaks_db = 20 * np.log10(np.maximum(peaks, 1e-9))
        target_db = np.minimum(20 * np.log10(self.reference) - peaks_db,
                               self.max_gain_db)

        # decay: dB/chunk the gain may rise; attack is instant (look-ahead of 1 chunk)
        k = 1.0 - np.exp(-(C / self.samp_rate) / self.decay_s)
        g = self._g_db
        ends = np.empty(m)
        for i in range(m):
            t = target_db[i]
            g = t if t < g else g + (t - g) * k
            ends[i] = g

        # ramp linearly (in dB) from the previous chunk's gain to this one's
        knots_x = np.arange(m + 1) * C
        knots_y = np.concatenate(([self._g_db], ends))
        g_samp = np.interp(np.arange(n), knots_x, knots_y)
        # never let the ramp exceed the gain that this chunk's peak allows
        g_samp = np.minimum(g_samp, np.repeat(target_db, C)[:n])
        out[:] = x * (10 ** (g_samp / 20.0)).astype(np.float32)
        self._g_db = g
        return n
