# -*- coding: utf-8 -*-
"""
master_node.py — MASTER NODE (rclpy). Menyatukan semua modul dalam SATU node
(latensi rendah, meniru master_node simulasi). Timer 100 Hz = SATU iterasi loop
diamond v10: odometry -> reference (+pursuit Option A) -> KBBC -> rate/sat ->
arc-pivot -> inverse-kin (+speed cap) -> inner-loop (FF+PID) -> tulis motor ->
log CSV + publish /jetbot/state + (BARU) jembatan UDP LabVIEW.

JEMBATAN UDP LabVIEW (lihat config.py blok "JEMBATAN UDP LabVIEW"):
  - TERIMA (port 5052) 8 double big-endian dari LabVIEW:
      u[0..5] = kpR,kiR,kdR,kpL,kiL,kdL  (gain PID per-roda, real-time)
      u[6]    = perintah: 0=idle, 1=start, 99=stop, 9=ready(diabaikan node)
      u[7]    = mode   : 0=Option A (pusat 0,0), 1=Option B (on-phase sudut 1)
  - KIRIM (port 5053) string 14 field ke LABVIEW_IP (URUTAN SAMA simulasi):
      xc,yc,thc, v,w, ex,ey,eth, pwL,pwR, vr, tau_L,tau_R, mode
      (pwL/pwR = throttle*100 = duty %, tau_L/tau_R = throttle mentah krn torque nyata mustahil)
  - Mesin status: IDLE (tunggu START) -> COUNTDOWN (START_DELAY_S) -> RUNNING -> DONE.
    STOP -> matikan node. READY -> node TAK beraksi (LabVIEW bersihkan tampilannya sendiri).

Jalankan:  ros2 run bismillah master_node      (atau lewat launch)
Parameter: SEMUA di bismillah/config.py (edit di sana).
"""
import os
import csv
import math
import time
import socket
import struct

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from . import config as C
from .hardware import Encoders, Motors, PowerMonitor
from .trajectory import DiamondTrajectory
from .kbbc import KBBC, inverse_kinematics
from .inner_loop import InnerLoop


CSV_HEADER = [
    "Time", "X_true", "Y_true", "Theta_true", "X_est", "Y_est", "Theta_est",
    "V_rob", "W_rob", "Ex", "Ey", "Eth", "Vr", "Wr",
    "Volt_L", "Volt_R", "PWM_L", "PWM_R", "PWM_L_pct", "PWM_R_pct",
    "OmR_plant", "OmL_plant", "OmR_enc", "OmL_enc", "Drift_m",
]

# ── Status mesin ──
ST_IDLE      = 0   # menunggu perintah START dari LabVIEW
ST_COUNTDOWN = 1   # hitung mundur START_DELAY_S detik
ST_RUNNING   = 2   # menjalankan diamond
ST_DONE      = 3   # selesai / berhenti (STOP)


class MasterNode(Node):
    def __init__(self):
        super().__init__("master_node")

        # ── Modul (hardware + kontrol) ──
        self.enc = Encoders()
        self.motors = Motors()
        self.power = PowerMonitor()
        self.traj = DiamondTrajectory()
        self.kbbc = KBBC()
        self.inner = InnerLoop()

        self.period = self.traj.period
        self.total_time = self.period * C.N_PUTARAN

        # ── Mode (Option A/B) — instance var agar bisa diubah switch LabVIEW saat START ──
        self.start_on_path = C.START_ON_PATH

        # ── State odometry / trajektori / command (di-set oleh _apply_mode) ──
        self.pos_x = self.pos_y = self.pos_theta = 0.0
        self.prev_cnt_R = 0
        self.prev_cnt_L = 0
        self.t_traj = 0.0
        self.reached = False
        self.v_cmd_prev = 0.0
        self.w_cmd_prev = 0.0
        self._apply_mode(self.start_on_path)      # posisi awal sesuai mode default

        # ── Daya ──
        self.v_batt = self.power.v_nominal
        self.i_batt = 0.0

        # ── Log ──
        self.log_rows = []
        self.n_loops = 0

        # ── Mesin status + waktu ──
        self.t_init = time.perf_counter()
        self.t_countdown = self.t_init
        self.t_start = self.t_init
        if C.USE_LABVIEW and C.WAIT_FOR_START:
            self.state = ST_IDLE                  # tunggu switch START dari LabVIEW
        else:
            self.state = ST_COUNTDOWN             # auto-start (uji tanpa LabVIEW)
            self.t_countdown = self.t_init

        # ── UDP LabVIEW ──
        self.sock = None
        self.lv_addr = None
        self._udp_rx = 0
        self._warned_zero_gains = False
        self._warned_ready = False
        self._prev_cmd = 0
        self.labview_mode = 1 if self.start_on_path else 0
        if C.USE_LABVIEW:
            self._setup_udp()

        # ── Publisher state (monitoring ROS 2) ──
        self.pub = None
        if C.PUBLISH_STATE:
            self.pub = self.create_publisher(Float32MultiArray, "jetbot/state", 10)

        # ── Banner ──
        self._banner()

        self.enc.reset()
        self.timer = self.create_timer(C.DT, self.control_step)

    # ════════════════════════════════════════════════════════
    def _apply_mode(self, start_on_path):
        """Set posisi awal odometry + status 'reached' sesuai mode (Option A/B).
        Dipanggil saat init (mode default) DAN saat START diterima (mode dari switch)."""
        self.start_on_path = start_on_path
        if start_on_path:                          # Option B: mulai SINKRON di sudut 1
            self.pos_x, self.pos_y, self.pos_theta = self.traj.start_state()
            self.reached = True
        else:                                      # Option A: mulai di PUSAT, heading timur
            self.pos_x, self.pos_y, self.pos_theta = 0.0, 0.0, 0.0
            self.reached = False
        self.t_traj = 0.0
        self.v_cmd_prev = 0.0
        self.w_cmd_prev = 0.0
        self.prev_cnt_R = 0
        self.prev_cnt_L = 0

    def _banner(self):
        mode = "OPTION B (mulai SINKRON di sudut 1, heading 135°)" if self.start_on_path \
            else "OPTION A (mulai di PUSAT, PURSUIT rabbit — spt Fig 6)"
        self.get_logger().info("=== MASTER NODE KBBC DIAMOND ===")
        self.get_logger().info("Mode awal: %s" % mode)
        self.get_logger().info("Gain KBBC: Kx=%.2f Ky=%.2f Kth=%.2f K_direct=%.2f" %
                               (self.kbbc.Kx, self.kbbc.Ky, self.kbbc.Kth, self.kbbc.Kdirect))
        self.get_logger().info("Diamond k=%.2fm v_edge=%.2f periode=%.1fs total=%.1fs (%.1f putaran)" %
                               (self.traj.k, self.traj.v_edge_max, self.period, self.total_time, C.N_PUTARAN))
        self.get_logger().info("V_batt awal=%.2fV  speed_cap=%s  batt_comp=%s  aim_off=%s" %
                               (self.v_batt, C.USE_SPEED_CAP, C.USE_BATTERY_COMP, C.USE_AIM_OFF))
        if self.power.ok and self.v_batt < C.LOW_BATT_WARN_V:
            self.get_logger().warn("!! BATERAI RENDAH (%.2fV < %.2fV) — hasil bisa tak konsisten. Charge dulu." %
                                   (self.v_batt, C.LOW_BATT_WARN_V))
        if C.USE_LABVIEW:
            self.get_logger().info("LabVIEW UDP: terima di :%d, kirim -> %s:%d" %
                                   (C.UDP_LISTEN_PORT, C.LABVIEW_IP, C.UDP_SEND_PORT))
            if C.WAIT_FOR_START:
                self.get_logger().info(">> MENUNGGU switch START dari LabVIEW... (mode dipilih switch 'Mode simulasi')")
            else:
                self.get_logger().info(">> Auto-start dalam %.0f detik (WAIT_FOR_START=False)" % C.START_DELAY_S)
        else:
            self.get_logger().info(">> Auto-start dalam %.0f detik (LabVIEW OFF)" % C.START_DELAY_S)

    # ════════════════════════════════════════════════════════
    # UDP LabVIEW
    # ════════════════════════════════════════════════════════
    def _setup_udp(self):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind(("0.0.0.0", C.UDP_LISTEN_PORT))
            self.sock.setblocking(False)
            self.lv_addr = (C.LABVIEW_IP, C.UDP_SEND_PORT)
            self.get_logger().info("[UDP] socket siap (bind 0.0.0.0:%d, kirim -> %s:%d)" %
                                   (C.UDP_LISTEN_PORT, C.LABVIEW_IP, C.UDP_SEND_PORT))
        except Exception as e:
            self.get_logger().error("[UDP] gagal setup socket (%s) — LabVIEW dimatikan." % e)
            self.sock = None

    def _poll_udp(self):
        """Baca SEMUA paket UDP yg antri (non-blocking), pakai yg TERBARU (anti-lag)."""
        if self.sock is None:
            return
        last = None
        while True:
            try:
                data, _ = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            except Exception:
                break
            if len(data) >= 64:
                last = data
        if last is None:
            return

        u = struct.unpack(">dddddddd", last[0:64])
        kpR, kiR, kdR = u[0], u[1], u[2]
        kpL, kiL, kdL = u[3], u[4], u[5]
        cmd  = int(round(u[6]))
        mode = int(round(u[7]))
        self._udp_rx += 1

        # Tampilkan info yang DITERIMA dari LabVIEW (periodik + tiap command berubah)
        if (self._udp_rx % C.LOG_UDP_EVERY == 1) or (cmd != self._prev_cmd):
            cmdstr = {0: "idle/tunggu", 1: "START", 9: "ready", 99: "STOP"}.get(cmd, str(cmd))
            modestr = "B(on-phase,sudut1)" if mode == 1 else "A(pusat 0,0)"
            self.get_logger().info(
                "[LabVIEW RX #%d] cmd=%s mode=%s | KANAN Kp=%.3f Ki=%.3f Kd=%.3f | "
                "KIRI Kp=%.3f Ki=%.3f Kd=%.3f" % (
                    self._udp_rx, cmdstr, modestr, kpR, kiR, kdR, kpL, kiL, kdL))

        self._update_gains(kpR, kiR, kdR, kpL, kiL, kdL)   # gain PID real-time
        self.labview_mode = mode                            # mode disimpan; dipakai saat START
        self._handle_cmd(cmd, mode)                         # perintah (start/stop/ready)
        self._prev_cmd = cmd

    def _update_gains(self, kpR, kiR, kdR, kpL, kiL, kdL):
        if not C.USE_LABVIEW_GAINS:
            return
        all_zero = (kpR == 0.0 and kiR == 0.0 and kdR == 0.0 and
                    kpL == 0.0 and kiL == 0.0 and kdL == 0.0)
        if C.IGNORE_ZERO_GAINS and all_zero:
            if not self._warned_zero_gains:
                self.get_logger().warn(
                    "[UDP] Gain LabVIEW 0 SEMUA (belum diisi) -> pakai default config "
                    "(KP=%.3f KI=%.3f KD=%.3f). Isi gain di LabVIEW agar PID aktif!" %
                    (C.KP, C.KI, C.KD))
                self._warned_zero_gains = True
            return
        self.inner.set_gains(kpR, kiR, kdR, kpL, kiL, kdL)

    def _handle_cmd(self, cmd, mode):
        # STOP (99) -> matikan node kapan saja
        if cmd == 99:
            self.get_logger().warn("[UDP] STOP diterima dari LabVIEW -> mematikan node.")
            self._do_stop()
            return
        # READY (9) -> node TAK beraksi (LabVIEW bersihkan tampilannya sendiri)
        if cmd == 9:
            if not self._warned_ready:
                self.get_logger().info("[UDP] READY diterima -> LabVIEW bersihkan tampilan; node tak beraksi.")
                self._warned_ready = True
            return
        # START (1 atau 2 — lihat CMD_START_VALUES) -> hanya saat IDLE
        if cmd in C.CMD_START_VALUES and self.state == ST_IDLE:
            son = (mode == 1)
            self._apply_mode(son)
            self.enc.reset()
            self.prev_cnt_R, self.prev_cnt_L = 0, 0
            self.state = ST_COUNTDOWN
            self.t_countdown = time.perf_counter()
            modestr = "OPTION B (on-phase, sudut 1)" if son else "OPTION A (pusat 0,0, pursuit)"
            self.get_logger().info("[UDP] START diterima. Mode=%s. Hitung mundur %.0f detik..." %
                                   (modestr, C.START_DELAY_S))
            if son:
                self.get_logger().info(">> Taruh robot di SUDUT 1 (kanan), menghadap sudut 2.")
            else:
                self.get_logger().info(">> Taruh robot di PUSAT (0,0), menghadap +x (timur).")

    def _send_state(self, xc, yc, thc, v, w, ex, ey, eth, thr_L, thr_R, vr):
        """Kirim 14 field ke LabVIEW (URUTAN SAMA simulasi, JANGAN diubah).
        pwL/pwR = throttle*100 (duty %); tau_L/tau_R = throttle mentah (torque nyata mustahil)."""
        if self.sock is None:
            return
        pwL = thr_L * 100.0
        pwR = thr_R * 100.0
        tauL = thr_L
        tauR = thr_R
        mode = 1 if self.start_on_path else 0
        msg = ("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
               "%.3f,%.3f,%.3f,%.4f,%.4f,%d") % (
            xc, yc, thc, v, w, ex, ey, eth, pwL, pwR, vr, tauL, tauR, mode)
        try:
            self.sock.sendto(msg.encode(), self.lv_addr)
        except Exception:
            pass

    def _do_stop(self):
        try:
            self.motors.stop()
        except Exception:
            pass
        if self.log_rows:                          # simpan CSV kalau ada data dari run
            path = self._save_csv()
            if path:
                self.get_logger().info("Log CSV (saat STOP): %s" % path)
        self.state = ST_DONE
        raise SystemExit

    # ════════════════════════════════════════════════════════
    def control_step(self):
        if self.state == ST_DONE:
            return

        t_now = time.perf_counter()

        # ── 0. Poll UDP LabVIEW (gain + perintah + mode) ──
        if C.USE_LABVIEW:
            self._poll_udp()
            if self.state == ST_DONE:              # _do_stop terpanggil saat poll
                return

        # ── IDLE: menunggu START. Motor DIAM, kirim state diam ──
        if self.state == ST_IDLE:
            self.motors.stop()
            self._send_state(self.pos_x, self.pos_y, self.pos_theta,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            return

        # ── COUNTDOWN: motor DIAM, hitung mundur, kirim state diam ──
        if self.state == ST_COUNTDOWN:
            self.motors.stop()
            self._send_state(self.pos_x, self.pos_y, self.pos_theta,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            if (t_now - self.t_countdown) >= C.START_DELAY_S:
                self.state = ST_RUNNING
                self.t_start = t_now
                self.enc.reset()
                self.prev_cnt_R, self.prev_cnt_L = 0, 0
                self.get_logger().info(">> JALAN!")
            return

        # ════════ RUNNING: SATU iterasi loop diamond (PERSIS v10) ════════
        real_elapsed = t_now - self.t_start
        if self.t_traj >= self.total_time:
            self._finish(real_elapsed)
            return

        # 1. ODOMETRY (feedback)
        cnt_R, cnt_L = self.enc.get_counts()
        d_cnt_R = cnt_R - self.prev_cnt_R
        d_cnt_L = cnt_L - self.prev_cnt_L
        self.prev_cnt_R, self.prev_cnt_L = cnt_R, cnt_L
        dd_R = d_cnt_R * C.M_PER_PULSE
        dd_L = d_cnt_L * C.M_PER_PULSE
        ds = (dd_R + dd_L) / 2.0
        dth = (dd_R - dd_L) / C.WHEELBASE_W
        th_mid = self.pos_theta + dth / 2.0
        self.pos_x += ds * math.cos(th_mid)
        self.pos_y += ds * math.sin(th_mid)
        self.pos_theta += dth

        # 2. REFERENCE
        xr, yr, thr, vr, wr = self.traj.get_state(self.t_traj)

        # 2b. PURSUIT REACHING (Option A): heading SELALU ke rabbit sampai tertangkap
        if not self.reached:
            pos_err_g = math.hypot(xr - self.pos_x, yr - self.pos_y)
            if pos_err_g > C.PURSUIT_THRESH:
                thr = math.atan2(yr - self.pos_y, xr - self.pos_x)
            else:
                self.reached = True

        # 3. KBBC + K_direct
        v_cmd, w_cmd, ex, ey, eth = self.kbbc.compute(
            xr, yr, thr, vr, wr, self.pos_x, self.pos_y, self.pos_theta)

        # 3a. ALIGN-GATE saat jauh dari lintasan (fase reaching)
        pos_err = math.hypot(ex, ey)
        if pos_err > 0.15:
            v_cmd = v_cmd * max(0.0, math.cos(eth))

        # 3b. Maju waktu trajektori (DWELL OFF -> selalu maju)
        self.t_traj += C.DT

        # 4. RATE LIMITER + SATURASI
        dv_max = C.A_LIN_MAX * C.DT
        dw_max = C.A_ANG_MAX * C.DT
        v_cmd = max(self.v_cmd_prev - dv_max, min(self.v_cmd_prev + dv_max, v_cmd))
        w_cmd = max(self.w_cmd_prev - dw_max, min(self.w_cmd_prev + dw_max, w_cmd))
        v_cmd = max(C.V_CMD_MIN, min(C.V_CMD_MAX, v_cmd))
        w_cmd = max(C.W_CMD_MIN, min(C.W_CMD_MAX, w_cmd))

        # 4b. ARC-PIVOT (hanya di sudut |eθ|>25°)
        if C.ARC_PIVOT_ENABLE and abs(math.degrees(eth)) > C.ARC_PIVOT_ETH_DEG:
            v_min_turn = abs(w_cmd) * C.L_HALF + (C.V_INNER_MIN if C.USE_GENTLE_CORNER else 0.0)
            if v_cmd < v_min_turn:
                v_cmd = min(v_min_turn, C.V_CMD_MAX)
        self.v_cmd_prev, self.w_cmd_prev = v_cmd, w_cmd

        # 5. INVERSE KINEMATICS (+ speed cap)
        omR_ref, omL_ref, vR_ref, vL_ref = inverse_kinematics(v_cmd, w_cmd)
        if C.USE_SPEED_CAP:
            peak = max(abs(vR_ref), abs(vL_ref))
            if peak > C.V_CAP:
                sc = C.V_CAP / peak
                omR_ref *= sc; omL_ref *= sc; vR_ref *= sc; vL_ref *= sc

        # 6. INNER LOOP (FF + PID)
        omR_raw, omL_raw = self.enc.get_omega()
        thr_R, thr_L, omR_lpf, omL_lpf = self.inner.step(
            omR_ref, omL_ref, vR_ref, vL_ref, eth, w_cmd, omR_raw, omL_raw, self.v_batt)

        # ── TULIS MOTOR ──
        self.motors.set(thr_R, thr_L)

        # 7. Tracking + kecepatan aktual + daya
        err_dist = math.hypot(xr - self.pos_x, yr - self.pos_y)
        v_rob = (omR_lpf + omL_lpf) / 2.0 * C.R_WHEEL
        w_rob = (omR_lpf - omL_lpf) * C.R_WHEEL / C.WHEELBASE_W
        if self.n_loops % 10 == 0:
            self.v_batt, self.i_batt = self.power.read()
        volt_R = thr_R * self.v_batt
        volt_L = thr_L * self.v_batt
        pwm_R_pct = abs(thr_R) * 100.0
        pwm_L_pct = abs(thr_L) * 100.0

        # 8. LOG (25 kolom — _true=_est proxy, _plant=_enc)
        self.log_rows.append([
            round(self.t_traj, 4),
            round(self.pos_x, 4), round(self.pos_y, 4), round(self.pos_theta, 4),
            round(self.pos_x, 4), round(self.pos_y, 4), round(self.pos_theta, 4),
            round(v_rob, 4), round(w_rob, 4),
            round(ex, 4), round(ey, 4), round(eth, 4),
            round(vr, 4), round(wr, 4),
            round(volt_L, 3), round(volt_R, 3),
            round(thr_L, 4), round(thr_R, 4),
            round(pwm_L_pct, 1), round(pwm_R_pct, 1),
            round(omR_lpf, 3), round(omL_lpf, 3),
            round(omR_lpf, 3), round(omL_lpf, 3),
            round(err_dist, 4),
        ])

        # 9. Publish state (monitoring ROS 2)
        if self.pub is not None:
            msg = Float32MultiArray()
            msg.data = [float(self.t_traj), float(self.pos_x), float(self.pos_y),
                        float(self.pos_theta), float(v_rob), float(w_rob),
                        float(ex), float(ey), float(eth),
                        float(vr), float(wr), float(self.v_batt),
                        1.0 if self.reached else 0.0]
            self.pub.publish(msg)

        # 9b. KIRIM UDP ke LabVIEW (14 field — pwL/R=throttle%, tau=throttle)
        if C.USE_LABVIEW:
            self._send_state(self.pos_x, self.pos_y, self.pos_theta,
                             v_rob, w_rob, ex, ey, eth, thr_L, thr_R, vr)

        # 10. Progres
        self.n_loops += 1
        if self.n_loops % C.PRINT_EVERY == 0:
            self.get_logger().info(
                "t=%5.1f x=%+.2f y=%+.2f th=%+.2f eth=%+.1f° drift=%4.1fcm reached=%s Vb=%.1fV" % (
                    self.t_traj, self.pos_x, self.pos_y, self.pos_theta,
                    math.degrees(eth), err_dist * 100.0, self.reached, self.v_batt))

    # ════════════════════════════════════════════════════════
    def _finish(self, real_elapsed):
        self.state = ST_DONE
        self.motors.stop()
        path = self._save_csv()
        self.get_logger().info("SELESAI %.1f putaran (real %.1fs, traj %.1fs)" %
                               (C.N_PUTARAN, real_elapsed, self.t_traj))
        if path:
            self.get_logger().info("Log CSV: %s" % path)
        raise SystemExit

    def _save_csv(self):
        try:
            os.makedirs(C.LOG_DIR, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            tag = "optionB" if self.start_on_path else "optionA"
            path = os.path.join(C.LOG_DIR, "log_%s_%s.csv" % (tag, stamp))
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(CSV_HEADER)
                w.writerows(self.log_rows)
            return path
        except Exception as e:
            self.get_logger().error("Gagal simpan CSV (%s)" % e)
            return None

    def shutdown(self):
        try:
            self.motors.stop()
        except Exception:
            pass
        try:
            if self.sock is not None:
                self.sock.close()
        except Exception:
            pass
        try:
            self.enc.cleanup()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MasterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
