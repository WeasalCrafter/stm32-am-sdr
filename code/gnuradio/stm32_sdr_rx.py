#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#
# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph
# Title: STM32 SDR Receiver
# GNU Radio version: 3.10.9.2

from PyQt5 import Qt
from gnuradio import qtgui
from PyQt5 import QtCore
from PyQt5.QtCore import QObject, pyqtSlot
from gnuradio import audio
from gnuradio import blocks
from gnuradio import eng_notation
from gnuradio import filter
from gnuradio.filter import firdes
from gnuradio import gr
from gnuradio.fft import window
import sys
import signal
from PyQt5 import Qt
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
import sip
import stm32_sdr_rx_agc as agc  # embedded python block
import stm32_sdr_rx_stm32_sdr as stm32_sdr  # embedded python block



class stm32_sdr_rx(gr.top_block, Qt.QWidget):

    def __init__(self):
        gr.top_block.__init__(self, "STM32 SDR Receiver", catch_exceptions=True)
        Qt.QWidget.__init__(self)
        self.setWindowTitle("STM32 SDR Receiver")
        qtgui.util.check_set_qss()
        try:
            self.setWindowIcon(Qt.QIcon.fromTheme('gnuradio-grc'))
        except BaseException as exc:
            print(f"Qt GUI: Could not set Icon: {str(exc)}", file=sys.stderr)
        self.top_scroll_layout = Qt.QVBoxLayout()
        self.setLayout(self.top_scroll_layout)
        self.top_scroll = Qt.QScrollArea()
        self.top_scroll.setFrameStyle(Qt.QFrame.NoFrame)
        self.top_scroll_layout.addWidget(self.top_scroll)
        self.top_scroll.setWidgetResizable(True)
        self.top_widget = Qt.QWidget()
        self.top_scroll.setWidget(self.top_widget)
        self.top_layout = Qt.QVBoxLayout(self.top_widget)
        self.top_grid_layout = Qt.QGridLayout()
        self.top_layout.addLayout(self.top_grid_layout)

        self.settings = Qt.QSettings("GNU Radio", "stm32_sdr_rx")

        try:
            geometry = self.settings.value("geometry")
            if geometry:
                self.restoreGeometry(geometry)
        except BaseException as exc:
            print(f"Qt GUI: Could not restore geometry: {str(exc)}", file=sys.stderr)

        ##################################################
        # Variables
        ##################################################
        self.if_offset = if_offset = 7e3
        self.fine_tune = fine_tune = 0
        self.center_freq = center_freq = 880e3
        self.volume = volume = 2
        self.tuned_label = tuned_label = (center_freq + fine_tune)
        self.samp_rate = samp_rate = 100e3
        self.rf_gain = rf_gain = 0
        self.mode = mode = 0
        self.hw_freq = hw_freq = center_freq - if_offset
        self.bw = bw = 5000
        self.agc_decay = agc_decay = 2.0

        ##################################################
        # Blocks
        ##################################################

        self._rf_gain_range = qtgui.Range(-20, 60, 1, 0, 200)
        self._rf_gain_win = qtgui.RangeWidget(self._rf_gain_range, self.set_rf_gain, "Manual gain, AGC off (dB)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_grid_layout.addWidget(self._rf_gain_win, 3, 1, 1, 1)
        for r in range(3, 4):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(1, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        # Create the options list
        self._mode_options = [0, 1, 2]
        # Create the labels list
        self._mode_labels = ['AM', 'USB', 'LSB']
        # Create the combo box
        # Create the radio buttons
        self._mode_group_box = Qt.QGroupBox("Mode" + ": ")
        self._mode_box = Qt.QHBoxLayout()
        class variable_chooser_button_group(Qt.QButtonGroup):
            def __init__(self, parent=None):
                Qt.QButtonGroup.__init__(self, parent)
            @pyqtSlot(int)
            def updateButtonChecked(self, button_id):
                self.button(button_id).setChecked(True)
        self._mode_button_group = variable_chooser_button_group()
        self._mode_group_box.setLayout(self._mode_box)
        for i, _label in enumerate(self._mode_labels):
            radio_button = Qt.QRadioButton(_label)
            self._mode_box.addWidget(radio_button)
            self._mode_button_group.addButton(radio_button, i)
        self._mode_callback = lambda i: Qt.QMetaObject.invokeMethod(self._mode_button_group, "updateButtonChecked", Qt.Q_ARG("int", self._mode_options.index(i)))
        self._mode_callback(self.mode)
        self._mode_button_group.buttonClicked[int].connect(
            lambda i: self.set_mode(self._mode_options[i]))
        self.top_grid_layout.addWidget(self._mode_group_box, 2, 0, 1, 1)
        for r in range(2, 3):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 1):
            self.top_grid_layout.setColumnStretch(c, 1)
        self._fine_tune_range = qtgui.Range(-5000, 5000, 10, 0, 200)
        self._fine_tune_win = qtgui.RangeWidget(self._fine_tune_range, self.set_fine_tune, "Fine tune / BFO (Hz)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_grid_layout.addWidget(self._fine_tune_win, 1, 0, 1, 1)
        for r in range(1, 2):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 1):
            self.top_grid_layout.setColumnStretch(c, 1)
        self._center_freq_range = qtgui.Range(0.5e6, 30e6, 1e3, 880e3, 200)
        self._center_freq_win = qtgui.RangeWidget(self._center_freq_range, self.set_center_freq, "Center frequency (Hz)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_grid_layout.addWidget(self._center_freq_win, 0, 0, 1, 1)
        for r in range(0, 1):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 1):
            self.top_grid_layout.setColumnStretch(c, 1)
        self._bw_range = qtgui.Range(1000, 8000, 100, 5000, 200)
        self._bw_win = qtgui.RangeWidget(self._bw_range, self.set_bw, "Filter bandwidth (Hz)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_grid_layout.addWidget(self._bw_win, 2, 1, 1, 1)
        for r in range(2, 3):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(1, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.xlate = filter.freq_xlating_fir_filter_ccc(1, firdes.low_pass(1, samp_rate, bw, max(bw * 0.2, 300)) if mode == 0 else firdes.complex_band_pass(1, samp_rate, 300 if mode == 1 else -bw, bw if mode == 1 else -300, 300), (if_offset + fine_tune), samp_rate)
        self.waterfall = qtgui.waterfall_sink_c(
            2048, #size
            window.WIN_BLACKMAN_hARRIS, #wintype
            hw_freq, #fc
            samp_rate, #bw
            "Waterfall", #name
            1, #number of inputs
            None # parent
        )
        self.waterfall.set_update_time(0.10)
        self.waterfall.enable_grid(False)
        self.waterfall.enable_axis_labels(True)



        labels = ['', '', '', '', '',
                  '', '', '', '', '']
        colors = [0, 0, 0, 0, 0,
                  0, 0, 0, 0, 0]
        alphas = [1.0, 1.0, 1.0, 1.0, 1.0,
                  1.0, 1.0, 1.0, 1.0, 1.0]

        for i in range(1):
            if len(labels[i]) == 0:
                self.waterfall.set_line_label(i, "Data {0}".format(i))
            else:
                self.waterfall.set_line_label(i, labels[i])
            self.waterfall.set_color_map(i, colors[i])
            self.waterfall.set_line_alpha(i, alphas[i])

        self.waterfall.set_intensity_range(-120, -20)

        self._waterfall_win = sip.wrapinstance(self.waterfall.qwidget(), Qt.QWidget)

        self.top_grid_layout.addWidget(self._waterfall_win, 4, 1, 1, 1)
        for r in range(4, 5):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(1, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        self._volume_range = qtgui.Range(0, 20, 0.1, 2, 200)
        self._volume_win = qtgui.RangeWidget(self._volume_range, self.set_volume, "Volume", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_grid_layout.addWidget(self._volume_win, 1, 1, 1, 1)
        for r in range(1, 2):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(1, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.vol = blocks.multiply_const_ff(volume, 1)
        self._tuned_label_tool_bar = Qt.QToolBar(self)

        if None:
            self._tuned_label_formatter = None
        else:
            self._tuned_label_formatter = lambda x: eng_notation.num_to_str(x)

        self._tuned_label_tool_bar.addWidget(Qt.QLabel("Tuned frequency (Hz)"))
        self._tuned_label_label = Qt.QLabel(str(self._tuned_label_formatter(self.tuned_label)))
        self._tuned_label_tool_bar.addWidget(self._tuned_label_label)
        self.top_grid_layout.addWidget(self._tuned_label_tool_bar, 0, 1, 1, 1)
        for r in range(0, 1):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(1, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.stm32_sdr = stm32_sdr.blk(port='/dev/ttyACM0', freq=center_freq)
        self.ssb_sel = blocks.multiply_const_ff(0.0 if mode == 0 else 1.0, 1)
        self.ssb_real = blocks.complex_to_real(1)
        self.resamp = filter.rational_resampler_fff(
                interpolation=12,
                decimation=25,
                taps=[],
                fractional_bw=0)
        self.freq_sink_0 = qtgui.freq_sink_f(
            8192, #size
            window.WIN_BLACKMAN_hARRIS, #wintype
            center_freq, #fc
            samp_rate, #bw
            "Spectrum", #name
            1,
            None # parent
        )
        self.freq_sink_0.set_update_time(0.10)
        self.freq_sink_0.set_y_axis((-120), 0)
        self.freq_sink_0.set_y_label('Relative Gain', 'dB')
        self.freq_sink_0.set_trigger_mode(qtgui.TRIG_MODE_FREE, 0.0, 0, "")
        self.freq_sink_0.enable_autoscale(False)
        self.freq_sink_0.enable_grid(False)
        self.freq_sink_0.set_fft_average(0.2)
        self.freq_sink_0.enable_axis_labels(True)
        self.freq_sink_0.enable_control_panel(False)
        self.freq_sink_0.set_fft_window_normalized(False)


        self.freq_sink_0.set_plot_pos_half(not True)

        labels = ['', '', '', '', '',
            '', '', '', '', '']
        widths = [1, 1, 1, 1, 1,
            1, 1, 1, 1, 1]
        colors = ["blue", "red", "green", "black", "cyan",
            "magenta", "yellow", "dark red", "dark green", "dark blue"]
        alphas = [1.0, 1.0, 1.0, 1.0, 1.0,
            1.0, 1.0, 1.0, 1.0, 1.0]

        for i in range(1):
            if len(labels[i]) == 0:
                self.freq_sink_0.set_line_label(i, "Data {0}".format(i))
            else:
                self.freq_sink_0.set_line_label(i, labels[i])
            self.freq_sink_0.set_line_width(i, widths[i])
            self.freq_sink_0.set_line_color(i, colors[i])
            self.freq_sink_0.set_line_alpha(i, alphas[i])

        self._freq_sink_0_win = sip.wrapinstance(self.freq_sink_0.qwidget(), Qt.QWidget)
        self.top_grid_layout.addWidget(self._freq_sink_0_win, 5, 0, 1, 2)
        for r in range(5, 6):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 2):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.freq_sink = qtgui.freq_sink_c(
            2048, #size
            window.WIN_BLACKMAN_hARRIS, #wintype
            hw_freq, #fc
            samp_rate, #bw
            "Spectrum", #name
            1,
            None # parent
        )
        self.freq_sink.set_update_time(0.10)
        self.freq_sink.set_y_axis((-120), 0)
        self.freq_sink.set_y_label('Relative Gain', 'dB')
        self.freq_sink.set_trigger_mode(qtgui.TRIG_MODE_FREE, 0.0, 0, "")
        self.freq_sink.enable_autoscale(False)
        self.freq_sink.enable_grid(False)
        self.freq_sink.set_fft_average(0.2)
        self.freq_sink.enable_axis_labels(True)
        self.freq_sink.enable_control_panel(False)
        self.freq_sink.set_fft_window_normalized(False)



        labels = ['', '', '', '', '',
            '', '', '', '', '']
        widths = [1, 1, 1, 1, 1,
            1, 1, 1, 1, 1]
        colors = ["blue", "red", "green", "black", "cyan",
            "magenta", "yellow", "dark red", "dark green", "dark blue"]
        alphas = [1.0, 1.0, 1.0, 1.0, 1.0,
            1.0, 1.0, 1.0, 1.0, 1.0]

        for i in range(1):
            if len(labels[i]) == 0:
                self.freq_sink.set_line_label(i, "Data {0}".format(i))
            else:
                self.freq_sink.set_line_label(i, labels[i])
            self.freq_sink.set_line_width(i, widths[i])
            self.freq_sink.set_line_color(i, colors[i])
            self.freq_sink.set_line_alpha(i, alphas[i])

        self._freq_sink_win = sip.wrapinstance(self.freq_sink.qwidget(), Qt.QWidget)
        self.top_grid_layout.addWidget(self._freq_sink_win, 4, 0, 1, 1)
        for r in range(4, 5):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 1):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.demod_sum = blocks.add_vff(1)
        self.dc_block_iq = filter.dc_blocker_cc(1024, True)
        self.dc_block = filter.dc_blocker_ff(1024, True)
        self.audio_out = audio.sink(48000, '', True)
        self.audio_lpf = filter.fir_filter_fff(
            1,
            firdes.low_pass(
                1,
                samp_rate,
                bw,
                500,
                window.WIN_HAMMING,
                6.76))
        self.am_sel = blocks.multiply_const_ff(1.0 if mode == 0 else 0.0, 1)
        self.am_mag = blocks.complex_to_mag(1)
        # Create the options list
        self._agc_decay_options = [0, 0.1, 0.5, 2.0]
        # Create the labels list
        self._agc_decay_labels = ['Off', 'Fast', 'Medium', 'Slow']
        # Create the combo box
        # Create the radio buttons
        self._agc_decay_group_box = Qt.QGroupBox("AGC" + ": ")
        self._agc_decay_box = Qt.QHBoxLayout()
        class variable_chooser_button_group(Qt.QButtonGroup):
            def __init__(self, parent=None):
                Qt.QButtonGroup.__init__(self, parent)
            @pyqtSlot(int)
            def updateButtonChecked(self, button_id):
                self.button(button_id).setChecked(True)
        self._agc_decay_button_group = variable_chooser_button_group()
        self._agc_decay_group_box.setLayout(self._agc_decay_box)
        for i, _label in enumerate(self._agc_decay_labels):
            radio_button = Qt.QRadioButton(_label)
            self._agc_decay_box.addWidget(radio_button)
            self._agc_decay_button_group.addButton(radio_button, i)
        self._agc_decay_callback = lambda i: Qt.QMetaObject.invokeMethod(self._agc_decay_button_group, "updateButtonChecked", Qt.Q_ARG("int", self._agc_decay_options.index(i)))
        self._agc_decay_callback(self.agc_decay)
        self._agc_decay_button_group.buttonClicked[int].connect(
            lambda i: self.set_agc_decay(self._agc_decay_options[i]))
        self.top_grid_layout.addWidget(self._agc_decay_group_box, 3, 0, 1, 1)
        for r in range(3, 4):
            self.top_grid_layout.setRowStretch(r, 1)
        for c in range(0, 1):
            self.top_grid_layout.setColumnStretch(c, 1)
        self.agc = agc.blk(samp_rate=samp_rate, decay_s=agc_decay, manual_gain_db=rf_gain, reference=0.3, max_gain_db=90.0)


        ##################################################
        # Connections
        ##################################################
        self.connect((self.agc, 0), (self.am_mag, 0))
        self.connect((self.agc, 0), (self.ssb_real, 0))
        self.connect((self.am_mag, 0), (self.dc_block, 0))
        self.connect((self.am_sel, 0), (self.demod_sum, 0))
        self.connect((self.audio_lpf, 0), (self.freq_sink_0, 0))
        self.connect((self.audio_lpf, 0), (self.resamp, 0))
        self.connect((self.dc_block, 0), (self.am_sel, 0))
        self.connect((self.dc_block_iq, 0), (self.freq_sink, 0))
        self.connect((self.dc_block_iq, 0), (self.waterfall, 0))
        self.connect((self.demod_sum, 0), (self.audio_lpf, 0))
        self.connect((self.resamp, 0), (self.vol, 0))
        self.connect((self.ssb_real, 0), (self.ssb_sel, 0))
        self.connect((self.ssb_sel, 0), (self.demod_sum, 1))
        self.connect((self.stm32_sdr, 0), (self.dc_block_iq, 0))
        self.connect((self.stm32_sdr, 0), (self.xlate, 0))
        self.connect((self.vol, 0), (self.audio_out, 0))
        self.connect((self.xlate, 0), (self.agc, 0))


    def closeEvent(self, event):
        self.settings = Qt.QSettings("GNU Radio", "stm32_sdr_rx")
        self.settings.setValue("geometry", self.saveGeometry())
        self.stop()
        self.wait()

        event.accept()

    def get_if_offset(self):
        return self.if_offset

    def set_if_offset(self, if_offset):
        self.if_offset = if_offset
        self.set_hw_freq(self.center_freq - self.if_offset)
        self.xlate.set_center_freq((self.if_offset + self.fine_tune))

    def get_fine_tune(self):
        return self.fine_tune

    def set_fine_tune(self, fine_tune):
        self.fine_tune = fine_tune
        self.set_tuned_label((self.center_freq + self.fine_tune))
        self.xlate.set_center_freq((self.if_offset + self.fine_tune))

    def get_center_freq(self):
        return self.center_freq

    def set_center_freq(self, center_freq):
        self.center_freq = center_freq
        self.set_hw_freq(self.center_freq - self.if_offset)
        self.set_tuned_label((self.center_freq + self.fine_tune))
        self.freq_sink_0.set_frequency_range(self.center_freq, self.samp_rate)
        self.stm32_sdr.freq = self.center_freq

    def get_volume(self):
        return self.volume

    def set_volume(self, volume):
        self.volume = volume
        self.vol.set_k(self.volume)

    def get_tuned_label(self):
        return self.tuned_label

    def set_tuned_label(self, tuned_label):
        self.tuned_label = tuned_label
        Qt.QMetaObject.invokeMethod(self._tuned_label_label, "setText", Qt.Q_ARG("QString", str(self._tuned_label_formatter(self.tuned_label))))

    def get_samp_rate(self):
        return self.samp_rate

    def set_samp_rate(self, samp_rate):
        self.samp_rate = samp_rate
        self.agc.samp_rate = self.samp_rate
        self.audio_lpf.set_taps(firdes.low_pass(1, self.samp_rate, self.bw, 500, window.WIN_HAMMING, 6.76))
        self.freq_sink.set_frequency_range(self.hw_freq, self.samp_rate)
        self.freq_sink_0.set_frequency_range(self.center_freq, self.samp_rate)
        self.waterfall.set_frequency_range(self.hw_freq, self.samp_rate)
        self.xlate.set_taps(firdes.low_pass(1, self.samp_rate, self.bw, max(self.bw * 0.2, 300)) if self.mode == 0 else firdes.complex_band_pass(1, self.samp_rate, 300 if self.mode == 1 else -self.bw, self.bw if self.mode == 1 else -300, 300))

    def get_rf_gain(self):
        return self.rf_gain

    def set_rf_gain(self, rf_gain):
        self.rf_gain = rf_gain
        self.agc.manual_gain_db = self.rf_gain

    def get_mode(self):
        return self.mode

    def set_mode(self, mode):
        self.mode = mode
        self._mode_callback(self.mode)
        self.am_sel.set_k(1.0 if self.mode == 0 else 0.0)
        self.ssb_sel.set_k(0.0 if self.mode == 0 else 1.0)
        self.xlate.set_taps(firdes.low_pass(1, self.samp_rate, self.bw, max(self.bw * 0.2, 300)) if self.mode == 0 else firdes.complex_band_pass(1, self.samp_rate, 300 if self.mode == 1 else -self.bw, self.bw if self.mode == 1 else -300, 300))

    def get_hw_freq(self):
        return self.hw_freq

    def set_hw_freq(self, hw_freq):
        self.hw_freq = hw_freq
        self.freq_sink.set_frequency_range(self.hw_freq, self.samp_rate)
        self.waterfall.set_frequency_range(self.hw_freq, self.samp_rate)

    def get_bw(self):
        return self.bw

    def set_bw(self, bw):
        self.bw = bw
        self.audio_lpf.set_taps(firdes.low_pass(1, self.samp_rate, self.bw, 500, window.WIN_HAMMING, 6.76))
        self.xlate.set_taps(firdes.low_pass(1, self.samp_rate, self.bw, max(self.bw * 0.2, 300)) if self.mode == 0 else firdes.complex_band_pass(1, self.samp_rate, 300 if self.mode == 1 else -self.bw, self.bw if self.mode == 1 else -300, 300))

    def get_agc_decay(self):
        return self.agc_decay

    def set_agc_decay(self, agc_decay):
        self.agc_decay = agc_decay
        self._agc_decay_callback(self.agc_decay)
        self.agc.decay_s = self.agc_decay




def main(top_block_cls=stm32_sdr_rx, options=None):

    qapp = Qt.QApplication(sys.argv)

    tb = top_block_cls()

    tb.start()

    tb.show()

    def sig_handler(sig=None, frame=None):
        tb.stop()
        tb.wait()

        Qt.QApplication.quit()

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    timer = Qt.QTimer()
    timer.start(500)
    timer.timeout.connect(lambda: None)

    qapp.exec_()

if __name__ == '__main__':
    main()
