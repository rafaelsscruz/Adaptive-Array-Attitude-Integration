#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#
# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph
# Title: Simulador DOA MUSIC
# GNU Radio version: 3.10.12.0

from PyQt5 import Qt
from gnuradio import qtgui
from PyQt5 import QtCore
from gnuradio import analog
from gnuradio import blocks
from gnuradio import gr
from gnuradio.filter import firdes
from gnuradio.fft import window
import sys
import signal
from PyQt5 import Qt
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
from gnuradio import eng_notation
from xmlrpc.server import SimpleXMLRPCServer
import threading
import numpy
import simulador_doa_epy_block_1 as epy_block_1  # embedded python block
import sip



class simulador_doa(gr.top_block, Qt.QWidget):

    def __init__(self):
        gr.top_block.__init__(self, "Simulador DOA MUSIC", catch_exceptions=True)
        Qt.QWidget.__init__(self)
        self.setWindowTitle("Simulador DOA MUSIC")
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

        self.settings = Qt.QSettings("gnuradio/flowgraphs", "simulador_doa")

        try:
            geometry = self.settings.value("geometry")
            if geometry:
                self.restoreGeometry(geometry)
        except BaseException as exc:
            print(f"Qt GUI: Could not restore geometry: {str(exc)}", file=sys.stderr)
        self.flowgraph_started = threading.Event()

        ##################################################
        # Variables
        ##################################################
        self.yaw = yaw = 0
        self.samp_rate = samp_rate = 32000
        self.roll = roll = 0
        self.pitch = pitch = 0
        self.angulo_jam = angulo_jam = 20
        self.angulo_alvo = angulo_alvo = 20

        ##################################################
        # Blocks
        ##################################################

        self._yaw_range = qtgui.Range(-90, 90, 1, 0, 200)
        self._yaw_win = qtgui.RangeWidget(self._yaw_range, self.set_yaw, "Yaw (Manual)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_layout.addWidget(self._yaw_win)
        self._roll_range = qtgui.Range(-90, 90, 1, 0, 200)
        self._roll_win = qtgui.RangeWidget(self._roll_range, self.set_roll, "Roll (Manual)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_layout.addWidget(self._roll_win)
        self._pitch_range = qtgui.Range(-90, 90, 1, 0, 200)
        self._pitch_win = qtgui.RangeWidget(self._pitch_range, self.set_pitch, "Pitch (Manual)", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_layout.addWidget(self._pitch_win)
        self._angulo_jam_range = qtgui.Range(-90, 90, 1, 20, 200)
        self._angulo_jam_win = qtgui.RangeWidget(self._angulo_jam_range, self.set_angulo_jam, "Jamming Angle", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_layout.addWidget(self._angulo_jam_win)
        self._angulo_alvo_range = qtgui.Range(-90, 90, 1, 20, 200)
        self._angulo_alvo_win = qtgui.RangeWidget(self._angulo_alvo_range, self.set_angulo_alvo, "Real Angle of Target", "counter_slider", float, QtCore.Qt.Horizontal)
        self.top_layout.addWidget(self._angulo_alvo_win)
        self.xmlrpc_server_0 = SimpleXMLRPCServer(('localhost', 8080), allow_none=True)
        self.xmlrpc_server_0.register_instance(self)
        self.xmlrpc_server_0_thread = threading.Thread(target=self.xmlrpc_server_0.serve_forever)
        self.xmlrpc_server_0_thread.daemon = True
        self.xmlrpc_server_0_thread.start()
        self.qtgui_vector_sink_f_1 = qtgui.vector_sink_f(
            180,
            (-90),
            1.0,
            'Angular Scanning Direction [º]',
            'Beam Normalizad Gain [dB]',
            'Adaptative Diagram Patter Radiation (MVDR)',
            1, # Number of inputs
            None # parent
        )
        self.qtgui_vector_sink_f_1.set_update_time(0.05)
        self.qtgui_vector_sink_f_1.set_y_axis((-40), 5)
        self.qtgui_vector_sink_f_1.enable_autoscale(False)
        self.qtgui_vector_sink_f_1.enable_grid(True)
        self.qtgui_vector_sink_f_1.set_x_axis_units("")
        self.qtgui_vector_sink_f_1.set_y_axis_units("")
        self.qtgui_vector_sink_f_1.set_ref_level(0)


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
                self.qtgui_vector_sink_f_1.set_line_label(i, "Data {0}".format(i))
            else:
                self.qtgui_vector_sink_f_1.set_line_label(i, labels[i])
            self.qtgui_vector_sink_f_1.set_line_width(i, widths[i])
            self.qtgui_vector_sink_f_1.set_line_color(i, colors[i])
            self.qtgui_vector_sink_f_1.set_line_alpha(i, alphas[i])

        self._qtgui_vector_sink_f_1_win = sip.wrapinstance(self.qtgui_vector_sink_f_1.qwidget(), Qt.QWidget)
        self.top_layout.addWidget(self._qtgui_vector_sink_f_1_win)
        self.qtgui_vector_sink_f_0 = qtgui.vector_sink_f(
            180,
            (-90),
            1.0,
            'Angle of Arrival [º]',
            'Spectral Density [dB]',
            'MUSIC (Direction of Arrival)',
            1, # Number of inputs
            None # parent
        )
        self.qtgui_vector_sink_f_0.set_update_time(0.01)
        self.qtgui_vector_sink_f_0.set_y_axis((-140), 10)
        self.qtgui_vector_sink_f_0.enable_autoscale(False)
        self.qtgui_vector_sink_f_0.enable_grid(True)
        self.qtgui_vector_sink_f_0.set_x_axis_units("")
        self.qtgui_vector_sink_f_0.set_y_axis_units("")
        self.qtgui_vector_sink_f_0.set_ref_level(0)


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
                self.qtgui_vector_sink_f_0.set_line_label(i, "Data {0}".format(i))
            else:
                self.qtgui_vector_sink_f_0.set_line_label(i, labels[i])
            self.qtgui_vector_sink_f_0.set_line_width(i, widths[i])
            self.qtgui_vector_sink_f_0.set_line_color(i, colors[i])
            self.qtgui_vector_sink_f_0.set_line_alpha(i, alphas[i])

        self._qtgui_vector_sink_f_0_win = sip.wrapinstance(self.qtgui_vector_sink_f_0.qwidget(), Qt.QWidget)
        self.top_layout.addWidget(self._qtgui_vector_sink_f_0_win)
        self.epy_block_1 = epy_block_1.blk(num_antennas=4, roll=roll, pitch=pitch, yaw=yaw)
        self.blocks_throttle2_0_0 = blocks.throttle( gr.sizeof_gr_complex*1, samp_rate, True, 0 if "auto" == "auto" else max( int(float(0.1) * samp_rate) if "auto" == "time" else int(0.1), 1) )
        self.blocks_throttle2_0 = blocks.throttle( gr.sizeof_gr_complex*1, samp_rate, True, 0 if "auto" == "auto" else max( int(float(0.1) * samp_rate) if "auto" == "time" else int(0.1), 1) )
        self.blocks_multiply_const_vxx_0_3 = blocks.multiply_const_cc(numpy.exp(-1j * 2 * numpy.pi * 0.5 * 1.5 * numpy.sin(angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_2_0 = blocks.multiply_const_cc(numpy.exp(-1j * 2 * numpy.pi * 0.5 * 0.5 * numpy.sin(angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_2 = blocks.multiply_const_cc(1.1 * numpy.exp(1j * -0.1) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * 0.5 * numpy.sin(angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_1_0 = blocks.multiply_const_cc(numpy.exp(-1j * 2 * numpy.pi * 0.5 * -0.5 * numpy.sin(angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_1 = blocks.multiply_const_cc(0.8 * numpy.exp(1j * 0.15) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * -0.5 * numpy.sin(angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_0_0 = blocks.multiply_const_cc(numpy.exp(-1j * 2 * numpy.pi * 0.5 * -1.5 * numpy.sin(angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_0 = blocks.multiply_const_cc(1.2*numpy.exp(1j * -0.2) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * -1.5 * numpy.sin(angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0 = blocks.multiply_const_cc(0.9 * numpy.exp(1j * 0.05) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * 1.5 * numpy.sin(angulo_alvo * numpy.pi / 180)))
        self.blocks_add_xx_0_2 = blocks.add_vcc(1)
        self.blocks_add_xx_0_1 = blocks.add_vcc(1)
        self.blocks_add_xx_0_0 = blocks.add_vcc(1)
        self.blocks_add_xx_0 = blocks.add_vcc(1)
        self.analog_sig_source_x_0_0 = analog.sig_source_c(samp_rate, analog.GR_COS_WAVE, 1500, 1, 0, 0)
        self.analog_sig_source_x_0 = analog.sig_source_c(samp_rate, analog.GR_COS_WAVE, 1000, 1, 0, 0)
        self.analog_noise_source_x_0 = analog.noise_source_c(analog.GR_GAUSSIAN, 0.1, 0)


        ##################################################
        # Connections
        ##################################################
        self.connect((self.analog_noise_source_x_0, 0), (self.blocks_add_xx_0, 1))
        self.connect((self.analog_noise_source_x_0, 0), (self.blocks_add_xx_0_0, 1))
        self.connect((self.analog_noise_source_x_0, 0), (self.blocks_add_xx_0_1, 1))
        self.connect((self.analog_noise_source_x_0, 0), (self.blocks_add_xx_0_2, 1))
        self.connect((self.analog_sig_source_x_0, 0), (self.blocks_throttle2_0, 0))
        self.connect((self.analog_sig_source_x_0_0, 0), (self.blocks_throttle2_0_0, 0))
        self.connect((self.blocks_add_xx_0, 0), (self.epy_block_1, 3))
        self.connect((self.blocks_add_xx_0_0, 0), (self.epy_block_1, 2))
        self.connect((self.blocks_add_xx_0_1, 0), (self.epy_block_1, 1))
        self.connect((self.blocks_add_xx_0_2, 0), (self.epy_block_1, 0))
        self.connect((self.blocks_multiply_const_vxx_0, 0), (self.blocks_add_xx_0, 0))
        self.connect((self.blocks_multiply_const_vxx_0_0, 0), (self.blocks_add_xx_0_2, 0))
        self.connect((self.blocks_multiply_const_vxx_0_0_0, 0), (self.blocks_add_xx_0_2, 2))
        self.connect((self.blocks_multiply_const_vxx_0_1, 0), (self.blocks_add_xx_0_1, 0))
        self.connect((self.blocks_multiply_const_vxx_0_1_0, 0), (self.blocks_add_xx_0_1, 2))
        self.connect((self.blocks_multiply_const_vxx_0_2, 0), (self.blocks_add_xx_0_0, 0))
        self.connect((self.blocks_multiply_const_vxx_0_2_0, 0), (self.blocks_add_xx_0_0, 2))
        self.connect((self.blocks_multiply_const_vxx_0_3, 0), (self.blocks_add_xx_0, 2))
        self.connect((self.blocks_throttle2_0, 0), (self.blocks_multiply_const_vxx_0, 0))
        self.connect((self.blocks_throttle2_0, 0), (self.blocks_multiply_const_vxx_0_0, 0))
        self.connect((self.blocks_throttle2_0, 0), (self.blocks_multiply_const_vxx_0_1, 0))
        self.connect((self.blocks_throttle2_0, 0), (self.blocks_multiply_const_vxx_0_2, 0))
        self.connect((self.blocks_throttle2_0_0, 0), (self.blocks_multiply_const_vxx_0_0_0, 0))
        self.connect((self.blocks_throttle2_0_0, 0), (self.blocks_multiply_const_vxx_0_1_0, 0))
        self.connect((self.blocks_throttle2_0_0, 0), (self.blocks_multiply_const_vxx_0_2_0, 0))
        self.connect((self.blocks_throttle2_0_0, 0), (self.blocks_multiply_const_vxx_0_3, 0))
        self.connect((self.epy_block_1, 0), (self.qtgui_vector_sink_f_0, 0))
        self.connect((self.epy_block_1, 1), (self.qtgui_vector_sink_f_1, 0))


    def closeEvent(self, event):
        self.settings = Qt.QSettings("gnuradio/flowgraphs", "simulador_doa")
        self.settings.setValue("geometry", self.saveGeometry())
        self.stop()
        self.wait()

        event.accept()

    def get_yaw(self):
        return self.yaw

    def set_yaw(self, yaw):
        self.yaw = yaw
        self.epy_block_1.yaw = self.yaw

    def get_samp_rate(self):
        return self.samp_rate

    def set_samp_rate(self, samp_rate):
        self.samp_rate = samp_rate
        self.analog_sig_source_x_0.set_sampling_freq(self.samp_rate)
        self.analog_sig_source_x_0_0.set_sampling_freq(self.samp_rate)
        self.blocks_throttle2_0.set_sample_rate(self.samp_rate)
        self.blocks_throttle2_0_0.set_sample_rate(self.samp_rate)

    def get_roll(self):
        return self.roll

    def set_roll(self, roll):
        self.roll = roll
        self.epy_block_1.roll = self.roll

    def get_pitch(self):
        return self.pitch

    def set_pitch(self, pitch):
        self.pitch = pitch
        self.epy_block_1.pitch = self.pitch

    def get_angulo_jam(self):
        return self.angulo_jam

    def set_angulo_jam(self, angulo_jam):
        self.angulo_jam = angulo_jam
        self.blocks_multiply_const_vxx_0_0_0.set_k(numpy.exp(-1j * 2 * numpy.pi * 0.5 * -1.5 * numpy.sin(self.angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_1_0.set_k(numpy.exp(-1j * 2 * numpy.pi * 0.5 * -0.5 * numpy.sin(self.angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_2_0.set_k(numpy.exp(-1j * 2 * numpy.pi * 0.5 * 0.5 * numpy.sin(self.angulo_jam * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_3.set_k(numpy.exp(-1j * 2 * numpy.pi * 0.5 * 1.5 * numpy.sin(self.angulo_jam * numpy.pi / 180)))

    def get_angulo_alvo(self):
        return self.angulo_alvo

    def set_angulo_alvo(self, angulo_alvo):
        self.angulo_alvo = angulo_alvo
        self.blocks_multiply_const_vxx_0.set_k(0.9 * numpy.exp(1j * 0.05) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * 1.5 * numpy.sin(self.angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_0.set_k(1.2*numpy.exp(1j * -0.2) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * -1.5 * numpy.sin(self.angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_1.set_k(0.8 * numpy.exp(1j * 0.15) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * -0.5 * numpy.sin(self.angulo_alvo * numpy.pi / 180)))
        self.blocks_multiply_const_vxx_0_2.set_k(1.1 * numpy.exp(1j * -0.1) * numpy.exp(-1j * 2 * numpy.pi * 0.5 * 0.5 * numpy.sin(self.angulo_alvo * numpy.pi / 180)))




def main(top_block_cls=simulador_doa, options=None):

    qapp = Qt.QApplication(sys.argv)

    tb = top_block_cls()

    tb.start()
    tb.flowgraph_started.set()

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
