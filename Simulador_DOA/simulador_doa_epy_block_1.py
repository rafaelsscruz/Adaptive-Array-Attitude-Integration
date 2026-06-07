import numpy as np
from gnuradio import gr

class blk(gr.sync_block):
    def __init__(self, num_antennas=4, roll=0.0, pitch=0.0, yaw=0.0):
        gr.sync_block.__init__(
            self,
            name='CubeSat EW & Nav Payload',
            in_sig=[np.complex64] * num_antennas,
            out_sig=[(np.float32, 180), (np.float32, 180)]
        )
        self.num_antennas = num_antennas
        self.angles = np.arange(-90, 90, 1)
        
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw
        
        self.ganhos_reais = np.array([1.2, 0.8, 1.1, 0.9])
        self.fases_reais = np.array([-0.2, 0.15, -0.1, 0.05])
        
        angulos_calib = np.arange(-30, 30, 1)
        A_s = np.zeros((num_antennas, len(angulos_calib)), dtype=complex)
        H_s = np.zeros((num_antennas, len(angulos_calib)), dtype=complex)
        self.pos = np.arange(num_antennas) - (num_antennas - 1) / 2.0
        
        for i, theta in enumerate(angulos_calib):
            a_ideal = np.exp(-1j * 2 * np.pi * 0.5 * self.pos * np.sin(np.radians(theta)))
            A_s[:, i] = a_ideal
            H_s[:, i] = (self.ganhos_reais * np.exp(1j * self.fases_reais)) * a_ideal
            
        self.K = A_s @ H_s.conj().T @ np.linalg.pinv(H_s @ H_s.conj().T)

    def set_roll(self, roll):
        self.roll = roll
    def set_pitch(self, pitch):
        self.pitch = pitch
    def set_yaw(self, yaw):
        self.yaw = yaw

    def work(self, input_items, output_items):
        Y_sujo = np.vstack(input_items)
        if Y_sujo.shape[1] == 0: return 0

        Y_limpo = self.K @ Y_sujo
        Ryy = (Y_limpo @ Y_limpo.conj().T) / Y_sujo.shape[1]
        U, S, Vh = np.linalg.svd(Ryy)
        Un = U[:, 1:]

        r, p, y = np.radians(self.roll), np.radians(self.pitch), np.radians(self.yaw)

        Omega_N = np.array([[np.cos(r), 0, np.sin(r)], [0, 1, 0], [-np.sin(r), 0, np.cos(r)]])
        Omega_E = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
        Omega_U = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
        Omega = Omega_N @ Omega_E @ Omega_U

        P_music = np.zeros(180)
        
        for i, theta in enumerate(self.angles):
            d_true = np.array([[np.sin(np.radians(theta))], [np.cos(np.radians(theta))], [0]])
            d_sat = Omega @ d_true
            proj_x = d_sat[0, 0] 
            
            a_theta = np.exp(-1j * 2 * np.pi * 0.5 * self.pos * proj_x).reshape(-1, 1)
            denom = np.abs(a_theta.conj().T @ (Un @ Un.conj().T) @ a_theta)
            P_music[i] = 1.0 / (denom[0, 0] + 1e-12)

        P_music_dB = 10 * np.log10(P_music / np.max(P_music))
        
        idx_alvo = np.argmax(P_music_dB)
        d_alvo_true = np.array([[np.sin(np.radians(self.angles[idx_alvo]))], [np.cos(np.radians(self.angles[idx_alvo]))], [0]])
        proj_x_alvo = (Omega @ d_alvo_true)[0, 0]
        a_alvo = np.exp(-1j * 2 * np.pi * 0.5 * self.pos * proj_x_alvo).reshape(-1, 1)
        
        sigma_n = np.mean(S[1:]) if len(S) > 1 else 1e-3
        Ryy_inv = np.linalg.pinv(Ryy + (3 * sigma_n) * np.eye(self.num_antennas))
        w = (Ryy_inv @ a_alvo) / (a_alvo.conj().T @ Ryy_inv @ a_alvo)
        
        P_mvdr = np.zeros(180)
        for i, theta in enumerate(self.angles):
            d_scan_true = np.array([[np.sin(np.radians(theta))], [np.cos(np.radians(theta))], [0]])
            proj_x_scan = (Omega @ d_scan_true)[0, 0]
            a_theta = np.exp(-1j * 2 * np.pi * 0.5 * self.pos * proj_x_scan).reshape(-1, 1)
            P_mvdr[i] = np.abs(w.conj().T @ a_theta) ** 2

        P_mvdr_dB = 10 * np.log10(P_mvdr / np.max(P_mvdr))

        output_items[0][:] = P_music_dB
        output_items[1][:] = P_mvdr_dB

        return len(output_items[0])
