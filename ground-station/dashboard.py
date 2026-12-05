#!/usr/bin/env python3
"""
DRONECTRL v3.0  -  Tang Nano 9K Flight Controller Dashboard
============================================================
Requirements:  pip install PyQt5 pyqtgraph pyserial

Usage:
    python dashboard.py
    python dashboard.py --port COM6
    python dashboard.py --port /dev/ttyUSB0 --demo

Data format from FPGA UART (115200 baud):
    AX:+DDDDD AY:+DDDDD AZ:+DDDDD GX:+DDDDD GY:+DDDDD GZ:+DDDDD
    TP:DDDDDDD PR:DDDDDDD
    VA:DDDDD VB:DDDDD SA:XDD        (X='<' means hundreds digit=0)
    GP:NOFIX  or  GP:HHMMSS LA:... LO:... SP:...
"""

import sys, re, math, time, threading, argparse, random
import numpy as np

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QComboBox, QVBoxLayout, QHBoxLayout, QGridLayout, QFrame,
    QSizePolicy, QGroupBox
)
from PyQt5.QtCore  import Qt, QTimer, pyqtSignal, QThread, QObject
from PyQt5.QtGui   import (
    QPainter, QColor, QPen, QBrush, QFont, QLinearGradient,
    QRadialGradient, QPainterPath, QFontMetrics
)
import pyqtgraph as pg

try:
    import serial
    import serial.tools.list_ports
    SERIAL_OK = True
except ImportError:
    SERIAL_OK = False

# ============================================================
#  COLOUR PALETTE
# ============================================================
C_BG       = '#040B14'
C_PANEL    = '#071827'
C_BORDER   = '#0E3248'
C_CYAN     = '#00D4FF'
C_GREEN    = '#00E87A'
C_RED      = '#FF2E55'
C_AMBER    = '#FFB300'
C_BLUE     = '#6677FF'
C_DIM      = '#2E5A78'
C_TEXT     = '#8EC8DA'
C_WHITE    = '#F0F7FF'

def qc(hex_str): return QColor(hex_str)

# ============================================================
#  BIAS CORRECTION  (Yosys firmware bug)
# ============================================================
def debias_signed(v: int) -> int:
    """MPU6050 values: if 80000 <= |v| <= 99999, subtract 80000 from |v|."""
    av = abs(v)
    if 80000 <= av <= 99999:
        return (v - 80000) if v >= 0 else (v + 80000)
    return v

def debias_vl(v: int) -> int:
    """VL53L0X: if 80000 <= v <= 99999, subtract 80000. >=8000 after = OOR (0)."""
    if 80000 <= v <= 99999:
        v = v - 80000
    return 0 if v >= 8000 else v

def parse_sa(s: str) -> int:
    """SA field: first char '<' means hundreds=0 (D3 function bias artifact)."""
    if len(s) < 3:
        return 0
    h = 0 if s[0] == '<' else (int(s[0]) if s[0].isdigit() else 0)
    try:
        return h * 100 + int(s[1]) * 10 + int(s[2])
    except ValueError:
        return 0

# ============================================================
#  SENSOR DATA STORE  (thread-safe with a simple lock)
# ============================================================
class SensorData:
    def __init__(self):
        self._lock = threading.Lock()
        self.ax = 0;  self.ay = 0;  self.az = 16384
        self.gx = 0;  self.gy = 0;  self.gz = 0
        self.ax_g = 0.0; self.ay_g = 0.0; self.az_g = 1.0
        self.gx_d = 0.0; self.gy_d = 0.0; self.gz_d = 0.0
        self.roll = 0.0; self.pitch = 0.0; self.yaw = 0.0
        self._roll_int = 0.0; self._pitch_int = 0.0; self._yaw_int = 0.0
        self._last_t = time.time()
        self.temp_c = 25.0; self.pres_hpa = 1013.0; self.alt_m = 0.0
        self.tp_raw = 0; self.pr_raw = 0; self._pr_base = None
        self.va_mm = 0; self.vb_mm = 0; self.sa_deg = 0
        self.gps_fix = False; self.gps_lat = '--'; self.gps_lon = '--'
        self.gps_spd = 0.0; self.gps_time = '--:--:--'
        # 360-point radar (bearing 0-359)
        self.radar = np.full(360, 2500.0)
        self.pkt_count = 0
        
        self._calibrated = False
        self._cal_n = 0
        self._cal_max = 80
        self._gx_sum = 0.0
        self._gy_sum = 0.0
        self._gz_sum = 0.0
        self._gx_bias = 0.0
        self._gy_bias = 0.0
        self._gz_bias = 0.0

        # history buffers
        self.alt_hist   = np.zeros(300)
        self.roll_hist  = np.zeros(200)
        self.pitch_hist = np.zeros(200)

    def update_imu(self, ax, ay, az, gx, gy, gz):
        with self._lock:
            # Physical unit conversion (done first — needed in both phases)
            self.ax = ax; self.ay = ay; self.az = az
            self.ax_g = ax / 16384.0
            self.ay_g = ay / 16384.0
            self.az_g = az / 16384.0

            # Accel-derived angles: stable ground-truth when stationary.
            # Computed here because they are used in BOTH calibration and live phases.
            acc_r = math.degrees(math.atan2(self.ay_g, self.az_g))
            acc_p = math.degrees(math.atan2(-self.ax_g,
                                  math.sqrt(self.ay_g**2 + self.az_g**2)))

            # ── Phase 1: Gyro bias calibration (first 80 samples at rest) ──────
            # CRITICAL: do NOT run gyro integration during this phase.
            # _gx_bias / _gy_bias start at 0.0, so gx_c = gx_raw (full bias
            # included). With GY bias ~531 LSB = 4.06 deg/s, the complementary
            # filter drifts ~0.81 deg per step and reaches a false equilibrium at
            # ±39 deg where the 2% accel pull exactly balances the gyro drift.
            # That is why the horizon shows +35 or -35 randomly at startup.
            # Solution: output pure accel angles during calibration (they are
            # perfectly stable for a stationary sensor), then seed the integrators
            # from those angles the moment calibration finishes.
            if not self._calibrated:
                self._cal_n  += 1
                self._gx_sum += gx
                self._gy_sum += gy
                self._gz_sum += gz
                if self._cal_n >= self._cal_max:
                    # Bias computed from 80 raw samples
                    self._gx_bias = self._gx_sum / self._cal_max
                    self._gy_bias = self._gy_sum / self._cal_max
                    self._gz_bias = self._gz_sum / self._cal_max
                    self._calibrated = True
                    # Seed integrators from accel so live phase starts correct
                    self._roll_int  = acc_r
                    self._pitch_int = acc_p
                    self._last_t    = time.time()   # reset dt clock

                # During calibration: pure accel output — no gyro involvement
                self.gx = 0; self.gy = 0; self.gz = 0
                self.gx_d = 0.0; self.gy_d = 0.0; self.gz_d = 0.0
                self.roll  = acc_r
                self.pitch = acc_p
                self.yaw   = 0.0
                self.roll_hist  = np.roll(self.roll_hist,  -1)
                self.roll_hist[-1]  = self.roll
                self.pitch_hist = np.roll(self.pitch_hist, -1)
                self.pitch_hist[-1] = self.pitch
                self.pkt_count += 1
                return  # skip live filter while calibrating

            # ── Phase 2: Live complementary filter (post-calibration) ───────────
            # Bias-corrected gyro values (now near zero when stationary)
            gx_c = gx - self._gx_bias
            gy_c = gy - self._gy_bias
            gz_c = gz - self._gz_bias

            self.gx = int(gx_c); self.gy = int(gy_c); self.gz = int(gz_c)
            self.gx_d = gx_c / 131.0   # deg/s
            self.gy_d = gy_c / 131.0
            self.gz_d = gz_c / 131.0

            now = time.time()
            dt  = min(now - self._last_t, 0.3)   # clamp first-packet spike
            self._last_t = now

            # Gyro integration (fast, low-noise, drifts over time)
            self._roll_int  += self.gx_d * dt
            self._pitch_int += self.gy_d * dt
            self._yaw_int    = (self._yaw_int + self.gz_d * dt) % 360

            # Complementary blend: 98% gyro + 2% accel correction
            self.roll  = 0.98 * self._roll_int  + 0.02 * acc_r
            self.pitch = 0.98 * self._pitch_int + 0.02 * acc_p
            self.yaw   = self._yaw_int

            # Keep integrators in sync to prevent wind-up on long runs
            self._roll_int  = self.roll
            self._pitch_int = self.pitch

            self.roll_hist  = np.roll(self.roll_hist,  -1)
            self.roll_hist[-1]  = self.roll
            self.pitch_hist = np.roll(self.pitch_hist, -1)
            self.pitch_hist[-1] = self.pitch
            self.pkt_count += 1

    def update_bmp(self, tp, pr):
        with self._lock:
            self.tp_raw=tp; self.pr_raw=pr
            T1=27504; T2=26435
            v1=(tp/8.0-T1*2.0)*(T2/2048.0)
            self.temp_c=(v1*5+128)/256/100
            if self._pr_base is None: self._pr_base=pr
            self.alt_m=(self._pr_base-pr)*37/16/100
            self.pres_hpa=1013.25*(1-self.alt_m/44330)**5.255
            self.alt_hist=np.roll(self.alt_hist,-1); self.alt_hist[-1]=self.alt_m

    def update_vl(self, va, vb, sa):
        with self._lock:
            self.va_mm=va; self.vb_mm=vb; self.sa_deg=sa
            if 0<=sa<=165:
                if va>0:
                    b=int(round(sa))%360
                    self.radar[b]=min(float(va),2500)
                if vb>0:
                    b=int(round((sa+180)%360))
                    self.radar[b]=min(float(vb),2500)

    def update_gps(self, fix, lat='', lon='', spd=0.0, t='--:--:--'):
        with self._lock:
            self.gps_fix=fix; self.gps_lat=lat; self.gps_lon=lon
            self.gps_spd=spd; self.gps_time=t

    def snapshot(self):
        """Return a copy of all data for safe reading in the UI thread."""
        with self._lock:
            return {
                'ax':self.ax,'ay':self.ay,'az':self.az,
                'gx':self.gx,'gy':self.gy,'gz':self.gz,
                'ax_g':self.ax_g,'ay_g':self.ay_g,'az_g':self.az_g,
                'gx_d':self.gx_d,'gy_d':self.gy_d,'gz_d':self.gz_d,
                'roll':self.roll,'pitch':self.pitch,'yaw':self.yaw,
                'temp':self.temp_c,'pres':self.pres_hpa,'alt':self.alt_m,
                'va':self.va_mm,'vb':self.vb_mm,'sa':self.sa_deg,
                'gps_fix':self.gps_fix,'gps_lat':self.gps_lat,
                'gps_lon':self.gps_lon,'gps_spd':self.gps_spd,
                'gps_time':self.gps_time,
                'radar':self.radar.copy(),
                'alt_hist':self.alt_hist.copy(),
                'roll_hist':self.roll_hist.copy(),
                'pitch_hist':self.pitch_hist.copy(),
                'pkt':self.pkt_count,
            }

# ============================================================
#  PARSER
# ============================================================
RE_IMU = re.compile(
    r'AX:([+-]?\d+)\s+AY:([+-]?\d+)\s+AZ:([+-]?\d+)'
    r'\s+GX:([+-]?\d+)\s+GY:([+-]?\d+)\s+GZ:([+-]?\d+)')
RE_BMP   = re.compile(r'TP:(\d+)\s+PR:(\d+)')
RE_VL    = re.compile(r'VA:(\d+)\s+VB:(\d+)\s+SA:(.{3})')
RE_NOFIX = re.compile(r'GP:NOFIX')
RE_FIX   = re.compile(
    r'GP:(\d{6})\s+LA:([\d.]+)([NS])\s+LO:([\d.]+)([EW])\s+SP:([\d.]+)')

def parse_line(line: str, data: SensorData):
    line = line.strip()
    if not line:
        return
    m = RE_IMU.search(line)
    if m:
        vals = [debias_signed(int(x)) for x in m.groups()]
        data.update_imu(*vals)
        return
    m = RE_BMP.search(line)
    if m:
        data.update_bmp(int(m.group(1)), int(m.group(2)))
        return
    m = RE_VL.search(line)
    if m:
        va = debias_vl(int(m.group(1)))
        vb = debias_vl(int(m.group(2)))
        sa = parse_sa(m.group(3))
        data.update_vl(va, vb, sa)
        return
    if RE_NOFIX.search(line):
        data.update_gps(False)
        return
    m = RE_FIX.search(line)
    if m:
        ts = m.group(1)
        t_str = f"{ts[0:2]}:{ts[2:4]}:{ts[4:6]}"
        la = float(m.group(2)); la_d = int(la/100)+(la%100)/60
        if m.group(3)=='S': la_d=-la_d
        lo = float(m.group(4)); lo_d = int(lo/100)+(lo%100)/60
        if m.group(5)=='W': lo_d=-lo_d
        data.update_gps(True,
            f"{abs(la_d):.5f} {m.group(3)}",
            f"{abs(lo_d):.5f} {m.group(5)}",
            float(m.group(6))*0.5144, t_str)

# ============================================================
#  SERIAL THREAD
# ============================================================
class SerialWorker(QObject):
    line_received = pyqtSignal(str)
    status        = pyqtSignal(str)
    disconnected  = pyqtSignal()

    def __init__(self, port, baud=115200):
        super().__init__()
        self.port = port; self.baud = baud
        self._running = True

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.1)
            self.status.emit(f'Connected: {self.port} @ {self.baud}')
            buf = ''
            while self._running:
                try:
                    chunk = ser.read(ser.in_waiting or 1).decode('ascii','replace')
                    if chunk:
                        buf += chunk
                        while '\n' in buf:
                            line, buf = buf.split('\n', 1)
                            self.line_received.emit(line.strip('\r'))
                except serial.SerialException as e:
                    self.status.emit(f'Serial error: {e}')
                    break
            ser.close()
        except Exception as e:
            self.status.emit(f'Cannot open {self.port}: {e}')
        self.disconnected.emit()

    def stop(self):
        self._running = False

# ============================================================
#  DEMO GENERATOR
# ============================================================
class DemoWorker(QObject):
    line_received = pyqtSignal(str)
    status        = pyqtSignal(str)
    disconnected  = pyqtSignal()

    def __init__(self):
        super().__init__()
        self._running = True

    def run(self):
        self.status.emit('DEMO MODE  (no hardware)')
        t = 0.0
        sa = 0
        while self._running:
            t += 0.2
            r = 8*math.sin(t*0.3); p = -5*math.cos(t*0.22)
            ax_r=round(math.sin(math.radians(p))*16384+random.gauss(0,50))
            ay_r=round(math.sin(math.radians(r))*16384+random.gauss(0,50))
            az_r=round(math.cos(math.radians(p))*math.cos(math.radians(r))*16384+random.gauss(0,40))
            gx_r=round(r*131*0.015+random.gauss(0,20))
            gy_r=round(p*131*0.015+random.gauss(0,20))
            gz_r=round(random.gauss(0,15))
            def bias(v):
                av=abs(v)
                if av<10000: return (1 if v>=0 else -1)*(av+80000)
                return v
            tp=round(549000+200*math.sin(t*0.02))
            pr=round(371800+100*math.sin(t*0.015))
            va=max(20,round(300+200*math.sin(t*0.7)+random.gauss(0,20)))
            vb=max(20,round(500+300*math.cos(t*0.5)+random.gauss(0,30)))
            va_b=va+80000 if va<10000 else va
            vb_b=vb+80000 if vb<10000 else vb
            sa_char = '<' if sa < 100 else str(sa//100)
            sa_str = f"{sa_char}{(sa%100)//10}{sa%10}"
            lines = [
                f"AX:{bias(ax_r):+d} AY:{bias(ay_r):+d} AZ:{bias(az_r):+d} GX:{bias(gx_r):+d} GY:{bias(gy_r):+d} GZ:{bias(gz_r):+d}",
                f"TP:{tp:07d} PR:{pr:07d}",
                f"VA:{va_b} VB:{vb_b} SA:{sa_str}",
                "GP:NOFIX"
            ]
            for l in lines:
                self.line_received.emit(l)
            sa = (sa + 5) % 166
            time.sleep(0.2)
        self.disconnected.emit()

    def stop(self):
        self._running = False

# ============================================================
#  ARTIFICIAL HORIZON  (custom QPainter widget)
# ============================================================
class ArtificialHorizon(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.roll = 0.0; self.pitch = 0.0
        self.setMinimumSize(280, 280)

    def update_data(self, roll, pitch):
        self.roll=roll; self.pitch=pitch
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w=self.width(); h=self.height()
        cx=w//2; cy=h//2
        R = min(w,h)//2 - 8

        # Clip to circle
        path = QPainterPath()
        path.addEllipse(cx-R, cy-R, 2*R, 2*R)
        p.setClipPath(path)

        # Sky/ground rotation
        p.save()
        p.translate(cx,cy)
        p.rotate(-self.roll)
        pitch_px = self.pitch / 90.0 * R * 0.7

        # Sky
        sky = QLinearGradient(0,-R,0,int(pitch_px))
        sky.setColorAt(0, QColor('#0A2850'))
        sky.setColorAt(1, QColor('#1A6090'))
        p.fillRect(-R*2, -R*2, R*4, int(R*2+pitch_px), QBrush(sky))

        # Ground
        gnd = QLinearGradient(0,int(pitch_px),0,R)
        gnd.setColorAt(0, QColor('#3D1C05'))
        gnd.setColorAt(1, QColor('#1A0A00'))
        p.fillRect(-R*2, int(pitch_px), R*4, R*2, QBrush(gnd))

        # Horizon line
        pen = QPen(QColor(C_CYAN), 2)
        p.setPen(pen)
        p.drawLine(-int(R*1.5), int(pitch_px), int(R*1.5), int(pitch_px))

        # Pitch ladder
        for deg in range(-30, 31, 5):
            if deg == 0: continue
            y = int(pitch_px - deg/90.0*R*0.7)
            if abs(y) > R*0.88: continue
            llen = int(R*(0.35 if deg%10==0 else 0.20))
            lw = 1.5 if deg%10==0 else 0.8
            col = QColor('#00AACC') if deg%10==0 else QColor('#006688')
            p.setPen(QPen(col, lw))
            p.drawLine(-llen, y, -int(R*0.06), y)
            p.drawLine(int(R*0.06), y, llen, y)
            if deg%10==0:
                p.setPen(QPen(QColor('#00AACC'), 1))
                fnt=QFont('Consolas',7); p.setFont(fnt)
                p.drawText(-llen-28, y+4, str(abs(deg)))

        p.restore()

        # Bezel (drawn after clip)
        p.setClipping(False)
        for i, rr in enumerate(range(R, R+12)):
            alpha = 255-i*22
            p.setPen(QPen(QColor(30,70,100,alpha), 2))
            p.drawEllipse(cx-rr,cy-rr,2*rr,2*rr)

        # Bank scale
        p.setPen(QPen(QColor(C_TEXT), 1.5))
        for ba in [10,20,30,45,60,90]:
            for sg in [-1,1]:
                ang = math.radians(90 + sg*ba)
                r1=R+2; r2=R-8-(4 if ba%30==0 or ba==45 else 0)
                p.drawLine(int(cx+r1*math.cos(ang)), int(cy-r1*math.sin(ang)),
                           int(cx+r2*math.cos(ang)), int(cy-r2*math.sin(ang)))

        # Fixed top triangle (white)
        top_ang = math.radians(90)
        tx = cx+int((R+2)*math.cos(top_ang)); ty = cy-int((R+2)*math.sin(top_ang))
        sz=8
        p.setBrush(QBrush(QColor(C_WHITE)))
        p.setPen(Qt.NoPen)
        pts_tri = [tx, ty-sz, tx-sz//2, ty+2, tx+sz//2, ty+2]
        from PyQt5.QtGui import QPolygon
        from PyQt5.QtCore import QPoint
        p.drawPolygon(QPolygon([QPoint(pts_tri[i*2],pts_tri[i*2+1]) for i in range(3)]))

        # Moving bank indicator (amber triangle)
        bank_ang = math.radians(90 - self.roll)
        bx=cx+int((R-16)*math.cos(bank_ang)); by=cy-int((R-16)*math.sin(bank_ang))
        perp_ang = bank_ang + math.pi/2
        sz=7
        p.setBrush(QBrush(QColor(C_AMBER)))
        p.setPen(QPen(QColor('#A07000'),1))
        px1=bx+int(sz*math.cos(bank_ang)); py1=by-int(sz*math.sin(bank_ang))
        px2=bx-int(sz//2*math.cos(perp_ang))-int(sz//2*math.cos(bank_ang))
        py2=by+int(sz//2*math.sin(perp_ang))+int(sz//2*math.sin(bank_ang))
        px3=bx+int(sz//2*math.cos(perp_ang))-int(sz//2*math.cos(bank_ang))
        py3=by-int(sz//2*math.sin(perp_ang))+int(sz//2*math.sin(bank_ang))
        p.drawPolygon(QPolygon([QPoint(px1,py1),QPoint(px2,py2),QPoint(px3,py3)]))

        # Fixed orange aircraft symbol
        p.setPen(QPen(QColor('#FF8800'),3))
        p.drawLine(cx-int(R*0.45),cy, cx-int(R*0.07),cy)
        p.drawLine(cx+int(R*0.07),cy, cx+int(R*0.45),cy)
        p.drawLine(cx,cy-int(R*0.08), cx,cy+int(R*0.08))
        p.setPen(QPen(QColor('#FF8800'),2))
        p.setBrush(QBrush(QColor('#FF8800')))
        p.drawEllipse(cx-3,cy-3,6,6)

# ============================================================
#  IMU BAR GAUGE  (custom QWidget)
# ============================================================
class BarGauge(QWidget):
    """Horizontal bar gauge, range symmetric around 0."""
    def __init__(self, label, vmin, vmax, unit, color, parent=None):
        super().__init__(parent)
        self.label=label; self.vmin=vmin; self.vmax=vmax
        self.unit=unit; self.color=QColor(color)
        self.value=0.0
        self.setFixedHeight(34)

    def set_value(self, v):
        self.value=v; self.update()

    def paintEvent(self, event):
        p=QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w=self.width(); h=self.height()
        # Background
        p.fillRect(0,0,w,h,QColor('#050F1A'))
        # Label
        fnt=QFont('Consolas',8,QFont.Bold); p.setFont(fnt)
        p.setPen(QPen(QColor(C_DIM)))
        p.drawText(2, h//2+4, self.label)
        lw=28
        # Bar area
        bx=lw+2; bw=w-lw-60; bh=h-8; by=4
        # Track
        p.fillRect(bx,by,bw,bh,QColor('#0A1E2E'))
        # Center line
        cx=bx+bw//2
        p.setPen(QPen(QColor('#1A3A5A'),1))
        p.drawLine(cx,by,cx,by+bh)
        # Value bar
        rang=self.vmax-self.vmin
        if rang>0:
            pct=(self.value-self.vmin)/rang
            pct=max(0.0,min(1.0,pct))
            mid=bx+bw//2
            fill_w=int((pct-0.5)*bw)
            if fill_w>=0:
                p.fillRect(mid,by+1,fill_w,bh-2,self.color)
            else:
                p.fillRect(mid+fill_w,by+1,-fill_w,bh-2,self.color)
        # Value text
        fnt2=QFont('Consolas',9,QFont.Bold); p.setFont(fnt2)
        p.setPen(QPen(self.color))
        vstr=f"{self.value:+.2f} {self.unit}" if '.' in self.unit or self.unit in ['g','m/s'] else f"{self.value:+.0f} {self.unit}"
        p.drawText(bx+bw+4, h//2+4, vstr)

# ============================================================
#  RADAR WIDGET  (pyqtgraph polar)
# ============================================================
class RadarWidget(pg.GraphicsLayoutWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setBackground(C_PANEL)
        vb = self.addViewBox()
        vb.setAspectLocked(True)
        vb.setRange(pg.QtCore.QRectF(-2700,-2700,5400,5400))
        vb.setBackgroundColor(C_PANEL)
        self._vb = vb

        # Range rings
        theta = np.linspace(0,2*np.pi,200)
        ring_colors = {500:'#FF2E5540',1000:'#FFB30040',1500:'#00D4FF20',
                       2000:'#00D4FF18',2500:'#00D4FF10'}
        for r,col in ring_colors.items():
            x=r*np.cos(theta); y=r*np.sin(theta)
            c=pg.PlotCurveItem(x,y,pen=pg.mkPen(col,width=0.5))
            vb.addItem(c)
            # Ring label
            t=pg.TextItem(f"{r}mm",color=C_DIM,anchor=(0.5,0.5))
            t.setPos(r+80,0); t.setFont(QFont('Consolas',6))
            vb.addItem(t)

        # Spokes
        for a in range(0,360,30):
            ang=math.radians(90-a)
            sp=pg.PlotCurveItem([0,2500*math.cos(ang)],[0,2500*math.sin(ang)],
                                pen=pg.mkPen('#00553320',width=0.4))
            vb.addItem(sp)

        # NSEW labels
        for ang_deg,lbl in [(90,'N'),(0,'E'),(270,'S'),(180,'W')]:
            ang=math.radians(ang_deg)
            t=pg.TextItem(lbl,color=C_CYAN,anchor=(0.5,0.5))
            t.setFont(QFont('Consolas',11,QFont.Bold))
            t.setPos(2700*math.cos(ang),2700*math.sin(ang))
            vb.addItem(t)

        # Danger / warn rings (filled)
        for r,col in [(600,'#FF2E5508'),(1000,'#FFB30006')]:
            x=np.append(r*np.cos(theta),0); y=np.append(r*np.sin(theta),0)
            fi=pg.FillBetweenItem(
                pg.PlotCurveItem(r*np.cos(theta),r*np.sin(theta)),
                pg.PlotCurveItem(np.zeros_like(theta),np.zeros_like(theta)),
                brush=pg.mkBrush(col))
            vb.addItem(fi)

        # Radar polygon (filled, updated)
        self._poly_curve = pg.PlotCurveItem([0],[0])
        self._poly_base = pg.PlotCurveItem([0],[0])
        self._poly = pg.FillBetweenItem(
            self._poly_curve,
            self._poly_base,
            brush=pg.mkBrush('#00D4FF12'))
        vb.addItem(self._poly)
        self._outline = pg.PlotCurveItem(pen=pg.mkPen(C_CYAN,width=1.2))
        vb.addItem(self._outline)

        # Dots (every 15 deg)
        self._dots = []
        for i in range(24):
            dot = pg.ScatterPlotItem(size=6, pen=None)
            vb.addItem(dot)
            self._dots.append(dot)

        # Sweep lines
        self._sweep_a = pg.PlotCurveItem(pen=pg.mkPen(C_GREEN,width=2))
        self._sweep_b = pg.PlotCurveItem(pen=pg.mkPen(C_GREEN+'60',width=1,style=Qt.DashLine))
        vb.addItem(self._sweep_a)
        vb.addItem(self._sweep_b)

        # Drone center
        dc = pg.ScatterPlotItem([0],[0],size=14,
                                pen=pg.mkPen(C_CYAN,width=2),
                                brush=pg.mkBrush(C_CYAN+'AA'))
        vb.addItem(dc)

        # Info labels
        self._va_lbl = pg.TextItem('VA: --',color=C_GREEN,anchor=(0.5,0))
        self._va_lbl.setFont(QFont('Consolas',9,QFont.Bold))
        self._va_lbl.setPos(0,2620)
        vb.addItem(self._va_lbl)
        self._vb_lbl = pg.TextItem('VB: --',color=C_GREEN,anchor=(0.5,1))
        self._vb_lbl.setFont(QFont('Consolas',9,QFont.Bold))
        self._vb_lbl.setPos(0,-2620)
        vb.addItem(self._vb_lbl)

        self._sa_lbl = pg.TextItem('SA: --',color=C_AMBER,anchor=(0.5,0.5))
        self._sa_lbl.setFont(QFont('Consolas',8,QFont.Bold))
        self._sa_lbl.setPos(-2600,2600)
        vb.addItem(self._sa_lbl)

    def update_radar(self, radar_arr, va, vb, sa):
        # Build polygon
        angs = np.linspace(0,2*np.pi,360,endpoint=False)
        math_angs = np.pi/2 - angs  # bearing to math angle
        x = radar_arr * np.cos(math_angs)
        y = radar_arr * np.sin(math_angs)
        xc = np.append(x, x[0]); yc = np.append(y, y[0])
        self._outline.setData(xc, yc)

        self._poly_curve.setData(xc, yc)
        self._poly_base.setData([0],[0])

        # Dots
        for i,dot in enumerate(self._dots):
            ang_deg = i*15
            ang_math = math.radians(90 - ang_deg)
            d = radar_arr[ang_deg]
            dx = d*math.cos(ang_math); dy = d*math.sin(ang_math)
            if d < 600: col = C_RED
            elif d < 1000: col = C_AMBER
            elif d >= 2490: col = '#003322'
            else: col = C_GREEN
            dot.setData([dx],[dy],brush=pg.mkBrush(col),pen=None)

        # Sweep lines
        sa_math = math.radians(90-sa)
        self._sweep_a.setData([0,2500*math.cos(sa_math)],[0,2500*math.sin(sa_math)])
        sa2_math = math.radians(90-(sa+180))
        self._sweep_b.setData([0,2500*math.cos(sa2_math)],[0,2500*math.sin(sa2_math)])

        # Info labels
        va_col = C_RED if 0<va<600 else (C_AMBER if 0<va<1000 else C_GREEN)
        vb_col = C_RED if 0<vb<600 else (C_AMBER if 0<vb<1000 else C_GREEN)
        self._va_lbl.setText(f"VA: {'OOR' if va==0 else f'{va}mm'}")
        self._va_lbl.setColor(va_col)
        self._vb_lbl.setText(f"VB: {'OOR' if vb==0 else f'{vb}mm'}")
        self._vb_lbl.setColor(vb_col)
        self._sa_lbl.setText(f"SA: {sa}\u00b0")

# ============================================================
#  SECTION HEADER  (styled QLabel)
# ============================================================
def section_header(title):
    lbl = QLabel(title)
    lbl.setStyleSheet(f"""
        QLabel {{
            color: {C_DIM};
            font-family: Consolas;
            font-size: 8pt;
            font-weight: bold;
            background: #030C14;
            padding: 2px 6px;
            border-bottom: 1px solid {C_BORDER};
        }}
    """)
    return lbl

def value_label(text='--', size=14, color=C_CYAN, bold=True):
    lbl = QLabel(text)
    w = 'bold' if bold else 'normal'
    lbl.setStyleSheet(f"""
        QLabel {{
            color: {color};
            font-family: Consolas;
            font-size: {size}pt;
            font-weight: {w};
            background: transparent;
        }}
    """)
    return lbl

def small_label(text='--', color=C_TEXT):
    lbl = QLabel(text)
    lbl.setStyleSheet(f"""
        QLabel {{
            color: {color};
            font-family: Consolas;
            font-size: 9pt;
            background: transparent;
        }}
    """)
    return lbl

def panel_frame():
    f=QFrame()
    f.setStyleSheet(f"""
        QFrame {{
            background: {C_PANEL};
            border: 1px solid {C_BORDER};
            border-radius: 3px;
        }}
    """)
    return f

# ============================================================
#  MAIN WINDOW
# ============================================================
class MainWindow(QMainWindow):
    def __init__(self, port=None, demo=False):
        super().__init__()
        self.setWindowTitle('DRONECTRL v3.0  |  Tang Nano 9K  |  Flight Controller Dashboard')
        self.setStyleSheet(f"QMainWindow {{ background: {C_BG}; }}")
        self.resize(1440, 860)

        self.data = SensorData()
        self._worker = None
        self._thread = None
        self._start_time = time.time()
        self._connected = False
        self._demo_mode = demo

        self._build_ui()

        # Main update timer (100ms = 10 Hz)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(100)

        # Uptime timer (1s)
        self._uptime_timer = QTimer(self)
        self._uptime_timer.timeout.connect(self._on_second)
        self._uptime_timer.start(1000)
        self._uptime = 0

        if port:
            self._connect(port)
        elif demo:
            self._connect_demo()

    # ---- UI BUILD ----
    def _build_ui(self):
        pg.setConfigOptions(antialias=True, background=C_PANEL, foreground=C_TEXT)

        central = QWidget()
        central.setStyleSheet(f"background:{C_BG};")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setSpacing(0); root.setContentsMargins(0,0,0,0)

        # Top bar
        root.addWidget(self._build_topbar())

        # Main content
        content = QWidget()
        content.setStyleSheet(f"background:{C_BG};")
        hlay = QHBoxLayout(content)
        hlay.setSpacing(4); hlay.setContentsMargins(4,4,4,4)

        # Left column
        left = self._build_left()
        left.setFixedWidth(310)
        hlay.addWidget(left)

        # Center column
        center = self._build_center()
        hlay.addWidget(center, 1)

        # Right column
        right = self._build_right()
        right.setFixedWidth(420)
        hlay.addWidget(right)

        root.addWidget(content, 1)
        root.addWidget(self._build_statusbar())

    def _build_topbar(self):
        bar = QWidget()
        bar.setFixedHeight(38)
        bar.setStyleSheet(f"background:#020810; border-bottom:1px solid {C_BORDER};")
        lay = QHBoxLayout(bar); lay.setContentsMargins(10,0,10,0)

        title = QLabel('DRONECTRL')
        title.setStyleSheet(f"color:{C_CYAN}; font-family:Consolas; font-size:20pt; font-weight:bold; background:transparent;")
        lay.addWidget(title)

        ver = QLabel('v3.0')
        ver.setStyleSheet(f"color:{C_DIM}; font-family:Consolas; font-size:10pt; background:transparent;")
        lay.addWidget(ver)

        sub = QLabel('  TANG NANO 9K  -  AUTONOMOUS FLIGHT CONTROLLER GROUND STATION')
        sub.setStyleSheet(f"color:{C_DIM}; font-family:Consolas; font-size:8pt; background:transparent;")
        lay.addWidget(sub)

        lay.addStretch()

        self._mode_lbl = QLabel('AUTONOMOUS')
        self._mode_lbl.setStyleSheet(f"color:{C_GREEN}; font-family:Consolas; font-size:9pt; font-weight:bold; background:transparent;")
        lay.addWidget(self._mode_lbl)

        lay.addSpacing(20)

        self._gps_top_lbl = QLabel('NO FIX')
        self._gps_top_lbl.setStyleSheet(f"color:{C_RED}; font-family:Consolas; font-size:9pt; font-weight:bold; background:transparent;")
        lay.addWidget(self._gps_top_lbl)

        lay.addSpacing(20)

        self._clock_lbl = QLabel('--:--:-- UTC')
        self._clock_lbl.setStyleSheet(f"color:{C_CYAN}; font-family:Consolas; font-size:13pt; font-weight:bold; background:transparent;")
        lay.addWidget(self._clock_lbl)

        return bar

    def _build_left(self):
        w = QWidget()
        w.setStyleSheet(f"background:{C_BG};")
        lay = QVBoxLayout(w); lay.setSpacing(4); lay.setContentsMargins(0,0,0,0)

        # --- Artificial Horizon ---
        hor_frame = panel_frame()
        vl = QVBoxLayout(hor_frame); vl.setSpacing(2); vl.setContentsMargins(0,0,0,0)
        vl.addWidget(section_header('IMU  -  MPU6050  -  500 Hz'))
        self._horizon = ArtificialHorizon()
        self._horizon.setFixedHeight(250)
        vl.addWidget(self._horizon)

        # Roll/Pitch/Yaw readout
        rpy_w = QWidget(); rpy_w.setStyleSheet(f"background:{C_PANEL};")
        rpy_lay = QGridLayout(rpy_w); rpy_lay.setContentsMargins(6,2,6,4); rpy_lay.setSpacing(2)
        self._roll_lbl  = value_label('+0.0\u00b0',12,[1,0.38,0.5]  if False else C_RED)
        self._pitch_lbl = value_label('+0.0\u00b0',12,C_GREEN)
        self._yaw_lbl   = value_label('0.0\u00b0',12,C_BLUE)
        for i,(n,l,c) in enumerate([('ROLL',self._roll_lbl,C_RED),
                                     ('PITCH',self._pitch_lbl,C_GREEN),
                                     ('YAW',self._yaw_lbl,C_BLUE)]):
            hl=small_label(n,C_DIM); hl.setStyleSheet(f"color:{C_DIM};font-family:Consolas;font-size:8pt;font-weight:bold;")
            rpy_lay.addWidget(hl,0,i)
            rpy_lay.addWidget(l,1,i)
        vl.addWidget(rpy_w)
        lay.addWidget(hor_frame)

        # --- IMU bar gauges ---
        imu_frame = panel_frame()
        iv = QVBoxLayout(imu_frame); iv.setSpacing(1); iv.setContentsMargins(4,0,4,4)
        iv.addWidget(section_header('ACCELEROMETER  &  GYROSCOPE'))
        self._bars = {}
        bar_defs = [
            ('AX','AX',-2.0,2.0,'g',C_CYAN),
            ('AY','AY',-2.0,2.0,'g',C_CYAN),
            ('AZ','AZ',-2.0,2.0,'g',C_CYAN),
            ('GX','GX',-500,500,'d/s',C_BLUE),
            ('GY','GY',-500,500,'d/s',C_BLUE),
            ('GZ','GZ',-500,500,'d/s',C_BLUE),
        ]
        for key,lbl,mn,mx,unit,col in bar_defs:
            bg = BarGauge(lbl,mn,mx,unit,col)
            iv.addWidget(bg)
            self._bars[key]=bg
        lay.addWidget(imu_frame)

        # --- BMP280 ---
        bmp_frame = panel_frame()
        bv = QVBoxLayout(bmp_frame); bv.setSpacing(2); bv.setContentsMargins(4,0,4,4)
        bv.addWidget(section_header('BAROMETRIC  -  BMP280'))
        brow = QHBoxLayout(); brow.setSpacing(8)
        self._temp_lbl = value_label('--',14,C_AMBER)
        self._pres_lbl = value_label('--',12,C_GREEN)
        self._alt_lbl  = value_label('--',18,C_CYAN)
        for n,l in [('TEMP',self._temp_lbl),('PRESSURE',self._pres_lbl),('ALT',self._alt_lbl)]:
            col_w=QWidget(); col_w.setStyleSheet("background:transparent;")
            cv=QVBoxLayout(col_w); cv.setContentsMargins(0,0,0,0); cv.setSpacing(0)
            nl=small_label(n,C_DIM); nl.setStyleSheet(f"color:{C_DIM};font-family:Consolas;font-size:7pt;font-weight:bold;")
            cv.addWidget(nl); cv.addWidget(l)
            brow.addWidget(col_w)
        bv.addLayout(brow)
        # Altitude graph
        self._alt_plot = pg.PlotWidget(background=C_BG)
        self._alt_plot.setFixedHeight(60)
        self._alt_plot.hideAxis('bottom'); self._alt_plot.showAxis('left')
        self._alt_plot.getAxis('left').setTextPen(C_DIM)
        self._alt_plot.getAxis('left').setStyle(tickFont=QFont('Consolas',6))
        self._alt_curve = self._alt_plot.plot(pen=pg.mkPen(C_CYAN,width=1.5))
        self._alt_fill  = pg.FillBetweenItem(self._alt_curve,
            self._alt_plot.plot([0]*300),brush=pg.mkBrush(C_CYAN+'18'))
        self._alt_plot.addItem(self._alt_fill)
        bv.addWidget(self._alt_plot)
        lay.addWidget(bmp_frame)

        # --- GPS ---
        gps_frame = panel_frame()
        gv = QVBoxLayout(gps_frame); gv.setSpacing(3); gv.setContentsMargins(4,0,4,4)
        gv.addWidget(section_header('GPS  -  NEO-6M  -  NMEA'))
        gfix_row = QHBoxLayout()
        self._gps_fix_dot = QLabel(' ')
        self._gps_fix_dot.setStyleSheet(f"color:{C_RED};font-size:14pt;font-weight:bold;background:transparent;")
        self._gps_fix_lbl = value_label('NO FIX',13,C_RED)
        self._gps_time_lbl= small_label('--:--:--',C_CYAN)
        gfix_row.addWidget(self._gps_fix_dot); gfix_row.addWidget(self._gps_fix_lbl)
        gfix_row.addStretch(); gfix_row.addWidget(self._gps_time_lbl)
        gv.addLayout(gfix_row)
        self._gps_lat_lbl = small_label('LAT  --',C_DIM)
        self._gps_lon_lbl = small_label('LON  --',C_DIM)
        self._gps_spd_lbl = small_label('SPD  --',C_DIM)
        for l in [self._gps_lat_lbl,self._gps_lon_lbl,self._gps_spd_lbl]:
            gv.addWidget(l)
        lay.addWidget(gps_frame)
        lay.addStretch()
        return w

    def _build_center(self):
        w = QWidget(); w.setStyleSheet(f"background:{C_BG};")
        lay = QVBoxLayout(w); lay.setSpacing(4); lay.setContentsMargins(0,0,0,0)

        # Radar
        radar_frame = panel_frame()
        rv = QVBoxLayout(radar_frame); rv.setSpacing(0); rv.setContentsMargins(0,0,0,0)
        rv.addWidget(section_header('360 LIDAR RADAR  -  Dual VL53L0X  +  Servo Scan'))
        self._radar = RadarWidget()
        rv.addWidget(self._radar, 1)
        lay.addWidget(radar_frame, 3)

        # Roll / Pitch history
        hist_frame = panel_frame()
        hv = QVBoxLayout(hist_frame); hv.setSpacing(0); hv.setContentsMargins(0,0,0,0)
        hv.addWidget(section_header('ATTITUDE HISTORY  -  Roll  /  Pitch'))
        self._att_plot = pg.PlotWidget(background=C_BG)
        self._att_plot.showAxis('left'); self._att_plot.hideAxis('bottom')
        self._att_plot.addLegend(offset=(10,10))
        self._att_plot.getAxis('left').setTextPen(C_DIM)
        self._roll_curve  = self._att_plot.plot(pen=pg.mkPen(C_RED,width=1.8),name='Roll')
        self._pitch_curve = self._att_plot.plot(pen=pg.mkPen(C_GREEN,width=1.8,style=Qt.DashLine),name='Pitch')
        self._att_plot.addLine(y=0,pen=pg.mkPen(C_DIM,width=0.5,style=Qt.DotLine))
        hv.addWidget(self._att_plot, 1)
        lay.addWidget(hist_frame, 1)
        return w

    def _build_right(self):
        w = QWidget(); w.setStyleSheet(f"background:{C_BG};")
        lay = QVBoxLayout(w); lay.setSpacing(4); lay.setContentsMargins(0,0,0,0)

        # Big attitude readout
        att_frame = panel_frame()
        av = QVBoxLayout(att_frame); av.setSpacing(3); av.setContentsMargins(8,0,8,6)
        av.addWidget(section_header('ATTITUDE INDICATOR'))
        grid = QGridLayout(); grid.setSpacing(4)
        labels = [('ROLL','roll2',C_RED),('PITCH','pitch2',C_GREEN),
                  ('YAW','yaw2',C_BLUE),('|G|','g_lbl',C_CYAN)]
        self._big_vals = {}
        for i,(n,k,c) in enumerate(labels):
            nl=QLabel(n); nl.setStyleSheet(f"color:{C_DIM};font-family:Consolas;font-size:8pt;font-weight:bold;background:transparent;")
            vl2=QLabel('--'); vl2.setStyleSheet(f"color:{c};font-family:Consolas;font-size:22pt;font-weight:bold;background:transparent;")
            grid.addWidget(nl,i*2,0); grid.addWidget(vl2,i*2+1,0)
            self._big_vals[k]=vl2
        av.addLayout(grid)
        lay.addWidget(att_frame)

        # VL53L0X status
        vl_frame = panel_frame()
        vv = QVBoxLayout(vl_frame); vv.setSpacing(3); vv.setContentsMargins(8,0,8,6)
        vv.addWidget(section_header('VL53L0X DISTANCES  +  SERVO ANGLE'))
        dl = QGridLayout(); dl.setSpacing(4)
        self._va_lbl2 = value_label('VA: --',14,C_GREEN)
        self._vb_lbl2 = value_label('VB: --',14,C_GREEN)
        self._sa_lbl2 = value_label('SA: --',13,C_AMBER)
        self._obs_lbl = QLabel('ALL CLEAR')
        self._obs_lbl.setStyleSheet(f"color:{C_GREEN};font-family:Consolas;font-size:10pt;font-weight:bold;background:transparent;")
        dl.addWidget(self._va_lbl2,0,0); dl.addWidget(self._vb_lbl2,0,1)
        dl.addWidget(self._sa_lbl2,1,0); dl.addWidget(self._obs_lbl,1,1)
        vv.addLayout(dl)
        lay.addWidget(vl_frame)

        # Connection panel
        conn_frame = panel_frame()
        cv = QVBoxLayout(conn_frame); cv.setSpacing(4); cv.setContentsMargins(8,2,8,6)
        cv.addWidget(section_header('SERIAL CONNECTION'))
        crow1 = QHBoxLayout()
        self._port_combo = QComboBox()
        self._port_combo.setStyleSheet(f"""
            QComboBox {{ background:{C_BG};color:{C_TEXT};font-family:Consolas;font-size:9pt;
                         border:1px solid {C_BORDER};padding:3px;border-radius:2px; }}
            QComboBox QAbstractItemView {{ background:{C_PANEL};color:{C_TEXT};
                                           font-family:Consolas;font-size:9pt; }}
        """)
        self._refresh_ports()
        self._baud_combo = QComboBox()
        self._baud_combo.addItems(['115200','57600','38400','9600'])
        self._baud_combo.setStyleSheet(self._port_combo.styleSheet())
        self._baud_combo.setFixedWidth(90)
        crow1.addWidget(self._port_combo, 1); crow1.addWidget(self._baud_combo)
        cv.addLayout(crow1)
        crow2 = QHBoxLayout()
        self._conn_btn = QPushButton('CONNECT')
        self._conn_btn.setStyleSheet(f"""
            QPushButton {{ background:{C_BORDER};color:{C_TEXT};font-family:Consolas;
                           font-size:9pt;font-weight:bold;border:none;padding:5px 12px;border-radius:2px; }}
            QPushButton:hover {{ background:#1A4060; color:{C_CYAN}; }}
        """)
        self._conn_btn.clicked.connect(self._on_connect)
        self._demo_btn = QPushButton('DEMO MODE')
        self._demo_btn.setStyleSheet(f"""
            QPushButton {{ background:#1A0F00;color:{C_AMBER};font-family:Consolas;
                           font-size:9pt;font-weight:bold;border:1px solid #3A2000;padding:5px 12px;border-radius:2px; }}
            QPushButton:hover {{ background:#2A1800; }}
        """)
        self._demo_btn.clicked.connect(self._on_demo)
        ref_btn = QPushButton('REFRESH')
        ref_btn.setStyleSheet(self._conn_btn.styleSheet())
        ref_btn.clicked.connect(self._refresh_ports)
        crow2.addWidget(self._conn_btn); crow2.addWidget(self._demo_btn); crow2.addWidget(ref_btn)
        cv.addLayout(crow2)
        self._status_lbl = QLabel('Not connected  -  click CONNECT or DEMO MODE')
        self._status_lbl.setStyleSheet(f"color:{C_DIM};font-family:Consolas;font-size:8pt;background:transparent;word-wrap:true;")
        self._status_lbl.setWordWrap(True)
        cv.addWidget(self._status_lbl)
        lay.addWidget(conn_frame)

        lay.addStretch()
        return w

    def _build_statusbar(self):
        bar = QWidget(); bar.setFixedHeight(26)
        bar.setStyleSheet(f"background:#020810;border-top:1px solid {C_BORDER};")
        lay = QHBoxLayout(bar); lay.setContentsMargins(10,0,10,0); lay.setSpacing(20)
        self._pkt_lbl    = small_label('PKT: 0', C_DIM)
        self._uptime_lbl = small_label('UP: 00:00:00', C_DIM)
        self._sim_badge  = QLabel('  SIM MODE  ')
        self._sim_badge.setStyleSheet(f"color:{C_AMBER};font-family:Consolas;font-size:8pt;font-weight:bold;background:#1A0F00;padding:2px 6px;")
        self._sim_badge.setVisible(False)
        lay.addWidget(self._pkt_lbl); lay.addWidget(self._uptime_lbl)
        lay.addStretch(); lay.addWidget(self._sim_badge)
        return bar

    # ---- PORTS ----
    def _refresh_ports(self):
        self._port_combo.clear()
        if SERIAL_OK:
            ports = [p.device for p in serial.tools.list_ports.comports()]
            if ports:
                self._port_combo.addItems(ports)
            else:
                self._port_combo.addItem('(no ports)')
        else:
            self._port_combo.addItem('(pyserial not installed)')

    # ---- CONNECTION ----
    def _on_connect(self):
        if self._connected:
            self._disconnect()
            return
        port = self._port_combo.currentText()
        if '(' in port:
            self._status_lbl.setText('No valid port selected')
            return
        baud = int(self._baud_combo.currentText())
        self._connect(port, baud)

    def _on_demo(self):
        if self._connected:
            self._disconnect()
        self._connect_demo()

    def _connect(self, port, baud=115200):
        self._disconnect()
        self._worker = SerialWorker(port, baud)
        self._thread = QThread()
        self._worker.moveToThread(self._thread)
        self._thread.started.connect(self._worker.run)
        self._worker.line_received.connect(self._on_line)
        self._worker.status.connect(self._on_status)
        self._worker.disconnected.connect(self._on_disconnected)
        self._thread.start()
        self._connected = True
        self._sim_badge.setVisible(False)
        self._conn_btn.setText('DISCONNECT')
        self._conn_btn.setStyleSheet(f"""
            QPushButton {{ background:#0A2010;color:{C_GREEN};font-family:Consolas;
                           font-size:9pt;font-weight:bold;border:1px solid #1A4020;padding:5px 12px;border-radius:2px; }}
        """)

    def _connect_demo(self):
        self._disconnect()
        self._worker = DemoWorker()
        self._thread = QThread()
        self._worker.moveToThread(self._thread)
        self._thread.started.connect(self._worker.run)
        self._worker.line_received.connect(self._on_line)
        self._worker.status.connect(self._on_status)
        self._worker.disconnected.connect(self._on_disconnected)
        self._thread.start()
        self._connected = True
        self._sim_badge.setVisible(True)
        self._conn_btn.setText('DISCONNECT')
        self._demo_mode = True

    def _disconnect(self):
        if self._worker:
            self._worker.stop()
        if self._thread:
            self._thread.quit()
            self._thread.wait(2000)
        self._worker = None; self._thread = None
        self._connected = False; self._demo_mode = False
        self._conn_btn.setText('CONNECT')
        self._conn_btn.setStyleSheet(f"""
            QPushButton {{ background:{C_BORDER};color:{C_TEXT};font-family:Consolas;
                           font-size:9pt;font-weight:bold;border:none;padding:5px 12px;border-radius:2px; }}
            QPushButton:hover {{ background:#1A4060; color:{C_CYAN}; }}
        """)
        self._sim_badge.setVisible(False)
        self._status_lbl.setText('Disconnected')

    def _on_line(self, line):
        parse_line(line, self.data)

    def _on_status(self, msg):
        self._status_lbl.setText(msg)

    def _on_disconnected(self):
        self._connected = False
        self._status_lbl.setText('Disconnected')
        self._conn_btn.setText('CONNECT')
        self._sim_badge.setVisible(False)

    # ---- TICK (10 Hz UI update) ----
    def _on_tick(self):
        d = self.data.snapshot()

        # Clock
        from datetime import datetime, timezone
        self._clock_lbl.setText(datetime.now(timezone.utc).strftime('%H:%M:%S UTC'))

        # Horizon
        self._horizon.update_data(d['roll'], d['pitch'])

        # RPY labels
        self._roll_lbl.setText(f"{d['roll']:+.1f}\u00b0")
        self._pitch_lbl.setText(f"{d['pitch']:+.1f}\u00b0")
        self._yaw_lbl.setText(f"{d['yaw']:.1f}\u00b0")

        # Bar gauges
        self._bars['AX'].set_value(d['ax_g'])
        self._bars['AY'].set_value(d['ay_g'])
        self._bars['AZ'].set_value(d['az_g'])
        self._bars['GX'].set_value(d['gx_d'])
        self._bars['GY'].set_value(d['gy_d'])
        self._bars['GZ'].set_value(d['gz_d'])

        # BMP
        self._temp_lbl.setText(f"{d['temp']:.1f} C")
        self._pres_lbl.setText(f"{d['pres']:.0f} hPa")
        self._alt_lbl.setText(f"{d['alt']:.2f} m")
        self._alt_curve.setData(d['alt_hist'])

        # GPS
        fix = d['gps_fix']
        fc = C_GREEN if fix else C_RED
        self._gps_fix_dot.setStyleSheet(f"color:{fc};font-size:14pt;font-weight:bold;background:transparent;")
        self._gps_fix_lbl.setText('GPS FIX' if fix else 'NO FIX')
        self._gps_fix_lbl.setStyleSheet(f"color:{fc};font-family:Consolas;font-size:13pt;font-weight:bold;background:transparent;")
        self._gps_time_lbl.setText(d['gps_time'])
        self._gps_lat_lbl.setText(f"LAT  {d['gps_lat']}")
        self._gps_lon_lbl.setText(f"LON  {d['gps_lon']}")
        self._gps_spd_lbl.setText(f"SPD  {d['gps_spd']:.1f} m/s")
        self._gps_top_lbl.setText('GPS LOCK' if fix else 'NO FIX')
        self._gps_top_lbl.setStyleSheet(f"color:{fc};font-family:Consolas;font-size:9pt;font-weight:bold;background:transparent;")

        # Radar
        self._radar.update_radar(d['radar'], d['va'], d['vb'], d['sa'])

        # Attitude history
        x = np.arange(200)
        self._roll_curve.setData(x, d['roll_hist'])
        self._pitch_curve.setData(x, d['pitch_hist'])

        # Big values
        g = math.sqrt(d['ax_g']**2+d['ay_g']**2+d['az_g']**2)
        self._big_vals['roll2'].setText(f"{d['roll']:+.1f}\u00b0")
        self._big_vals['pitch2'].setText(f"{d['pitch']:+.1f}\u00b0")
        self._big_vals['yaw2'].setText(f"{d['yaw']:.1f}\u00b0")
        self._big_vals['g_lbl'].setText(f"{g:.3f} g")

        # VL53L0X
        va=d['va']; vb=d['vb']; sa=d['sa']
        va_c=C_RED if 0<va<600 else(C_AMBER if 0<va<1000 else C_GREEN)
        vb_c=C_RED if 0<vb<600 else(C_AMBER if 0<vb<1000 else C_GREEN)
        self._va_lbl2.setText(f"VA: {'OOR' if va==0 else f'{va} mm'}")
        self._va_lbl2.setStyleSheet(f"color:{va_c};font-family:Consolas;font-size:14pt;font-weight:bold;background:transparent;")
        self._vb_lbl2.setText(f"VB: {'OOR' if vb==0 else f'{vb} mm'}")
        self._vb_lbl2.setStyleSheet(f"color:{vb_c};font-family:Consolas;font-size:14pt;font-weight:bold;background:transparent;")
        self._sa_lbl2.setText(f"SA: {sa}\u00b0  (VLB: {(sa+180)%360}\u00b0)")
        danger = (0<va<600) or (0<vb<600)
        warn   = (0<va<1000) or (0<vb<1000)
        if danger: self._obs_lbl.setText('DANGER'); self._obs_lbl.setStyleSheet(f"color:{C_RED};font-family:Consolas;font-size:10pt;font-weight:bold;background:transparent;")
        elif warn: self._obs_lbl.setText('WARN');   self._obs_lbl.setStyleSheet(f"color:{C_AMBER};font-family:Consolas;font-size:10pt;font-weight:bold;background:transparent;")
        else:      self._obs_lbl.setText('CLEAR');  self._obs_lbl.setStyleSheet(f"color:{C_GREEN};font-family:Consolas;font-size:10pt;font-weight:bold;background:transparent;")

        # Status bar
        self._pkt_lbl.setText(f"PKT: {d['pkt']}")

    def _on_second(self):
        self._uptime += 1
        h=self._uptime//3600; m=(self._uptime%3600)//60; s=self._uptime%60
        self._uptime_lbl.setText(f"UP: {h:02d}:{m:02d}:{s:02d}")

    def closeEvent(self, event):
        self._disconnect()
        event.accept()

# ============================================================
#  ENTRY POINT
# ============================================================
def main():
    ap = argparse.ArgumentParser(description='DRONECTRL v3.0 Dashboard')
    ap.add_argument('--port', default=None, help='Serial port (COM6 / /dev/ttyUSB0)')
    ap.add_argument('--baud', default=115200, type=int)
    ap.add_argument('--demo', action='store_true', help='Demo mode (no hardware)')
    args = ap.parse_args()

    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    win = MainWindow(port=args.port, demo=args.demo)
    win.show()

    if not args.port and not args.demo:
        win._status_lbl.setText(
            'Select your COM port above and click CONNECT  '
            '  -  or click DEMO MODE to preview without hardware')

    sys.exit(app.exec_())

if __name__ == '__main__':
    main()