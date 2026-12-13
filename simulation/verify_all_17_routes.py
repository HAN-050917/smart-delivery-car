import os, math
import numpy as np
from PIL import Image
from scipy import ndimage
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches

# Load rendered official 170cm x 320cm competition map
MAP_PATH = os.path.join(os.path.dirname(__file__), 'map_170x320.png')
OUT_DIR  = r'c:\Users\p\Desktop\鐢佃禌璧勬枡\B棰樺疄闄呮瘮璧涘伐绋媆浠跨湡楠岃瘉'
ART_DIR  = r'C:\Users\p\.gemini\antigravity\brain\a0140e04-a9c7-4626-afa8-cd89728b2c6e'
os.makedirs(OUT_DIR, exist_ok=True)

img = np.array(Image.open(MAP_PATH))
H, W = img.shape[:2]
S_CM_PX = 170.0 / W  # exact isotropic scale: 0.1270 cm/px
black = (img[:, :, 0] < 60) & (img[:, :, 1] < 60) & (img[:, :, 2] < 60)
red   = (img[:, :, 0] > 180) & (img[:, :, 1] < 80) & (img[:, :, 2] < 80)
dt_red = ndimage.distance_transform_edt(~red) * S_CM_PX  # cm distance to nearest red pixel

# Exact landmark coordinates in pixels (measured from official map bitmap)
PTS = {
    'S_bar':  (175, 2287),
    'A_bar':  (654, 364),
    'B_bar':  (284, 534),
    'Y_AB':   (513, 563),
    'T_main': (661, 880),
    'Y_CD':   (825, 1198),
    'D_bar':  (1054, 1228),
    'C_bar':  (683, 1397),
}

# Exact unit vectors into each target dead-end box (from Y-fork through stop-bar)
ZONE_VEC = {}
for z, yk in [('A', 'Y_AB'), ('B', 'Y_AB'), ('C', 'Y_CD'), ('D', 'Y_CD')]:
    vx = PTS[z+'_bar'][0] - PTS[yk][0]
    vy = PTS[z+'_bar'][1] - PTS[yk][1]
    vl = math.hypot(vx, vy)
    ZONE_VEC[z] = (vx / vl, vy / vl)

# E-zone unit vector (perpendicular to spine Y_CD -> Y_AB, pointing right into E)
E_UX, E_UY = 0.906, -0.423

# Car physical parameters (Real measured 25.0cm x 15.5cm ZY10B chassis)
CAR_L_FRONT = 12.5   # cm from wheel axle to front bumper
CAR_L_REAR  = 12.5   # cm from wheel axle to rear bumper (total 25.0 cm)
CAR_W_HALF  = 7.75   # cm half-width (total 15.5 cm <= 20 cm)
F8_X        = 11.5   # cm front 8-IR bar ahead of axle
R4_X        = -11.5  # cm rear 4-IR bar behind axle
F8_OFF      = [-5.25, -3.75, -2.25, -0.75, 0.75, 2.25, 3.75, 5.25]
R4_OFF      = [-3.0, -1.0, 1.0, 3.0]
F8_W        = [-7, -5, -3, -1, 1, 3, 5, 7]
R4_W        = [-3, -1, 1, 3]
TRACK_W_CM  = 14.0
DT          = 0.01   # 10ms fixed control period (100Hz)

def sample_f8(x_cm, y_cm, th):
    fx = x_cm + F8_X * math.cos(th)
    fy = y_cm + F8_X * math.sin(th)
    rx, ry = -math.sin(th), math.cos(th)
    mask = 0
    for i, off in enumerate(F8_OFF):
        px = int(round((fx + off * rx) / S_CM_PX))
        py = int(round((fy + off * ry) / S_CM_PX))
        if 0 <= px < W and 0 <= py < H and black[py, px]:
            mask |= (1 << (7 - i))
    return mask

def sample_r4(x_cm, y_cm, th):
    bx = x_cm + R4_X * math.cos(th)
    by = y_cm + R4_X * math.sin(th)
    rx, ry = -math.sin(th), math.cos(th)
    mask = 0
    for i, off in enumerate(R4_OFF):
        px = int(round((bx + off * rx) / S_CM_PX))
        py = int(round((by + off * ry) / S_CM_PX))
        if 0 <= px < W and 0 <= py < H and black[py, px]:
            mask |= (1 << (3 - i))
    return mask

def car_corners(x_cm, y_cm, th, lf=CAR_L_FRONT, lr=CAR_L_REAR, wh=CAR_W_HALF):
    ca, sa = math.cos(th), math.sin(th)
    pts_c = []
    for lx, ly in [(lf, -wh), (lf, wh), (-lr, wh), (-lr, -wh)]:
        pts_c.append((x_cm + lx*ca - ly*sa, y_cm + lx*sa + ly*ca))
    return pts_c

def car_min_red_dist(x_cm, y_cm, th):
    ca, sa = math.cos(th), math.sin(th)
    md = 999.0
    # Sample 12 points around full perimeter (4 corners + mid-edges)
    for lx in (-CAR_L_REAR, 0.0, CAR_L_FRONT):
        for ly in (-CAR_W_HALF, CAR_W_HALF):
            px = int(round((x_cm + lx*ca - ly*sa) / S_CM_PX))
            py = int(round((y_cm + lx*sa + ly*ca) / S_CM_PX))
            if 0 <= px < W and 0 <= py < H:
                d = float(dt_red[py, px])
                if d < md: md = d
            else:
                return 0.0
    for ly in (-CAR_W_HALF*0.5, 0.0, CAR_W_HALF*0.5):
        for lx in (-CAR_L_REAR, CAR_L_FRONT):
            px = int(round((x_cm + lx*ca - ly*sa) / S_CM_PX))
            py = int(round((y_cm + lx*sa + ly*ca) / S_CM_PX))
            if 0 <= px < W and 0 <= py < H:
                d = float(dt_red[py, px])
                if d < md: md = d
            else:
                return 0.0
    return md

def count_bits(m):
    return bin(m).count('1')

def has_split(m):
    clusters = 0; inc = 0
    for i in range(8):
        if (m >> (7 - i)) & 1:
            if not inc:
                clusters += 1; inc = 1
        else:
            inc = 0
    return clusters >= 2

def apply_bias(m, bias):
    if bias == 0 or m == 0:
        return m
    eff = 0; found = 0; kept = 0
    rng = range(8) if bias == 1 else range(7, -1, -1)
    for i in rng:
        b = 1 << (7 - i)
        if m & b:
            found = 1; eff |= b; kept += 1
            if kept >= 2: break
        elif found:
            break
    return eff

class FwdTracker:
    def __init__(self):
        self.reset()
    def reset(self):
        self.prev_err = 0.0; self.filt_d = 0.0; self.first = True; self.last_err = 0.0
        self.bias = 0; self.base = 50; self.corner = 38
    def step(self, raw_mask):
        eff = apply_bias(raw_mask, self.bias)
        cnt = 0; wsum = 0
        for i in range(8):
            if (eff >> (7 - i)) & 1:
                cnt += 1; wsum += F8_W[i]
        x1=(eff>>7)&1; x2=(eff>>6)&1; x3=(eff>>5)&1; x6=(eff>>2)&1; x7=(eff>>1)&1; x8=eff&1
        if self.bias == 0 and (cnt >= 6 or (x1 and x8 and cnt >= 4)):
            err = 0.0; self.last_err = 0.0
        elif self.bias == 0 and x1 and x2 and x3 and not x8:
            err = -9.0; self.last_err = err
        elif self.bias == 0 and x6 and x7 and x8 and not x1:
            err = 9.0; self.last_err = err
        elif cnt > 0:
            err = wsum / cnt; self.last_err = err
        else:
            if self.last_err < -1.0: err = -9.0
            elif self.last_err > 1.0: err = 9.0
            elif self.bias == 1: err = -9.0
            elif self.bias == 2: err = 9.0
            else: err = 0.0
        if self.first:
            self.first = False; self.filt_d = 0.0
        else:
            self.filt_d = 0.5 * self.filt_d + 0.5 * (err - self.prev_err)
        self.prev_err = err
        kp = 4.5 if abs(err) <= 1.01 else 7.5
        turn = max(-130.0, min(130.0, kp * err + 10.0 * self.filt_d))
        bs = self.corner if abs(err) >= 6.0 else self.base
        l = max(-95, min(95, bs + int(turn)))
        r = max(-95, min(95, bs - int(turn)))
        return l, r

class RevTracker:
    def __init__(self):
        self.reset()
    def reset(self):
        self.prev_err = 0.0; self.filt_d = 0.0; self.first = True; self.last_err = 0.0
        self.run_ticks = 0
    def step(self, mask):
        self.run_ticks += 1
        cnt = 0; wsum = 0
        for i in range(4):
            if (mask >> (3 - i)) & 1:
                cnt += 1; wsum += R4_W[i]
        if cnt == 4 or (cnt >= 3 and ((mask >> 3) & 1) and (mask & 1)):
            err = 0.0
        elif cnt > 0:
            err = wsum / cnt; self.last_err = err
        else:
            err = 0.0 if abs(self.last_err) < 1.5 else (-3.5 if self.last_err < 0 else 3.5)
        if self.first:
            self.first = False; self.filt_d = 0.0
        else:
            self.filt_d = 0.5 * self.filt_d + 0.5 * (err - self.prev_err)
        self.prev_err = err
        kp = 9.0 if abs(err) <= 1.01 else 17.0
        turn = max(-105.0, min(105.0, kp * err + 14.0 * self.filt_d))
        br = -42 if abs(err) >= 2.5 else -50
        l = max(-90, min(90, br - int(turn)))
        r = max(-90, min(90, br + int(turn)))
        if self.run_ticks < 15:
            scale = (6 + self.run_ticks) / 21.0
            l = int(l * scale); r = int(r * scale)
        return l, r

def soft_start(pwm, ticks):
    if ticks >= 15: return pwm
    return int((pwm * (6 + ticks)) / 21)

def move_car(x, y, th, l_pwm, r_pwm, v_max=44.0, lr_asym=0.0):
    # lr_asym: e.g. +0.04 means right motor is 4% faster than left
    vl = (l_pwm / 100.0) * v_max * (1.0 - 0.5 * lr_asym)
    vr = (r_pwm / 100.0) * v_max * (1.0 + 0.5 * lr_asym)
    v = 0.5 * (vl + vr)
    w = (vl - vr) / TRACK_W_CM
    return x + v * math.cos(th) * DT, y + v * math.sin(th) * DT, th + w * DT

def plan_start(dst):
    if dst == 'A': return (-1, 2)
    if dst == 'B': return (-1, 1)
    if dst == 'C': return (+1, 2)
    if dst == 'D': return (+1, 1)
    raise ValueError(dst)

def plan_transfer(src, dst):
    # Supports BOTH the 8 official non-adjacent pairs AND the 4 sibling adjacent pairs!
    is_adj = ((src in 'AB' and dst in 'AB') or (src in 'CD' and dst in 'CD'))
    if is_adj:
        # Direct 120-deg sibling turn at origin Y-fork (no spine crossing!)
        # A->B: CCW Left (-1), B->A: CW Right (+1), C->D: CCW Left (-1), D->C: CW Right (+1)
        spin = -1 if src in ('A', 'C') else +1
        return True, spin, 0, False, 0
    if src == 'A': spin, cb, side_r = +1, 1, True
    elif src == 'B': spin, cb, side_r = -1, 1, True
    elif src == 'C': spin, cb, side_r = +1, 2, False
    elif src == 'D': spin, cb, side_r = -1, 2, False
    dest_b = 1 if dst in ('B', 'D') else 2
    return False, spin, cb, side_r, dest_b

def check_zone_parked(x, y, th, expected_zone):
    """Strict official competition rule check:
    - For E: ALL 4 corners of car must be strictly past E entry (+15cm from T_main) and inside red walls!
    - For A/B/C/D: ALL 4 corners of car must be strictly past stop-bar (>0cm) and inside red walls (<29.5cm)!
    """
    corners = car_corners(x, y, th)
    min_red = car_min_red_dist(x, y, th)
    if expected_zone == 'E':
        tmx, tmy = PTS['T_main'][0] * S_CM_PX, PTS['T_main'][1] * S_CM_PX
        projs = [(cx - tmx)*E_UX + (cy - tmy)*E_UY for cx, cy in corners]
        lats  = [abs((cx - tmx)*(-E_UY) + (cy - tmy)*E_UX) for cx, cy in corners]
        rear_p, front_p = min(projs), max(projs)
        inside = (rear_p > 15.0) and (front_p < 55.0) and (max(lats) < 15.5) and (min_red > 0.0)
        return inside, rear_p, front_p, min_red
    else:
        bx, by = PTS[expected_zone+'_bar'][0] * S_CM_PX, PTS[expected_zone+'_bar'][1] * S_CM_PX
        ux, uy = ZONE_VEC[expected_zone]
        projs = [(cx - bx)*ux + (cy - by)*uy for cx, cy in corners]
        lats  = [abs((cx - bx)*(-uy) + (cy - by)*ux) for cx, cy in corners]
        rear_p, front_p = min(projs), max(projs)
        inside = (rear_p > 0.0) and (front_p < 29.5) and (max(lats) < 15.5) and (min_red > 0.0)
        return inside, rear_p, front_p, min_red

def simulate_route(mode, dst1=None, dst2=None, speed_scale=1.0, lr_asym=0.0, dy0=0.0, dth0_deg=0.0, record=False):
    """Exact mirror of B棰樺疄闄呮瘮璧涘伐绋?Hardware/Competition.c"""
    x = PTS['S_bar'][0] * S_CM_PX + 4.0
    y = PTS['S_bar'][1] * S_CM_PX + dy0
    th = math.radians(dth0_deg)
    v_max = 44.0 * speed_scale

    trk = FwdTracker()
    rtrk = RevTracker()
    traj = []  # (x, y, th, phase_tag)
    min_red_all = 999.0

    if mode == 'E':
        st = 'T1_TO_TMAIN'
        st_t = 0; f_lat = 0; f_age = 0; r_lat = 0; r_age = 0; deb = 0
        for t in range(4500):
            fm = sample_f8(x, y, th); rm = sample_r4(x, y, th)
            fc = count_bits(fm); rc = count_bits(rm)
            md = car_min_red_dist(x, y, th)
            if md < min_red_all: min_red_all = md
            if record and (t % 3 == 0): traj.append((x, y, th, 'LEG1'))
            st_t += 1
            if st == 'T1_TO_TMAIN':
                if st_t >= 200 and fc >= 4:
                    l, r = 50, 50
                    f_lat |= fm; f_age = 0
                    if fc >= 7 or f_lat == 0xFF:
                        deb += 1
                        if deb >= 2: st = 'T1_WAIT_R4'; st_t = 0; deb = 0; r_lat = 0
                else:
                    if f_lat:
                        f_age += 1
                        if f_age >= 15: f_lat = 0; deb = 0
                    l, r = trk.step(fm)
                    if st_t < 15: l, r = soft_start(l, st_t), soft_start(r, st_t)
            elif st == 'T1_WAIT_R4':
                l, r = 50, 50
                if rc >= 2:
                    r_lat |= rm; r_age = 0
                    if rc >= 4 or r_lat == 0x0F:
                        deb += 1
                        if deb >= 2: st = 'T1_EXTRA'; st_t = 0
                elif r_lat:
                    r_age += 1
                    if r_age >= 15: r_lat = 0; deb = 0
                if st_t >= 260: st = 'T1_EXTRA'; st_t = 0
            elif st == 'T1_EXTRA':
                l, r = 50, 50
                if st_t >= 96:
                    if record: traj.append((x, y, th, 'END'))
                    inside, rp, fp, end_md = check_zone_parked(x, y, th, 'E')
                    return {'ok': inside and (min_red_all > 0.0), 'inside': inside, 'rear_p': rp, 'front_p': fp,
                            'time': t*DT, 'min_red': min_red_all, 'end_state': 'DONE', 'end_pose': (x, y, th), 'traj': traj}
            x, y, th = move_car(x, y, th, l, r, v_max, lr_asym)
        return {'ok': False, 'inside': False, 'rear_p': 0, 'front_p': 0, 'time': 45.0,
                'min_red': min_red_all, 'end_state': 'TIMEOUT('+st+')', 'end_pose': (x, y, th), 'traj': traj}

    # Mode 'GOTO' (S -> dst1) or 'TRANSFER' (S -> dst1 -> dst2)
    tdir, ybias = plan_start(dst1)
    is_adj = False; spin_dir = 0; cross_bias = 0; side_r = True; dest_ybias = 0
    if dst2 is not None:
        is_adj, spin_dir, cross_bias, side_r, dest_ybias = plan_transfer(dst1, dst2)

    st = 'LEG1_TO_TMAIN'
    leg = 1
    st_t = 0; f_lat = 0; f_age = 0; deb = 0; sub = 0; yseen = 0; yclr = 0

    for t in range(8500):
        fm = sample_f8(x, y, th); rm = sample_r4(x, y, th)
        fc = count_bits(fm); rc = count_bits(rm)
        md = car_min_red_dist(x, y, th)
        if md < min_red_all: min_red_all = md
        if record and (t % 3 == 0):
            ptag = 'LEG1' if leg == 1 else ('REV' if st.startswith('REV') else ('SPIN' if st.startswith('SPIN') else 'LEG2'))
            traj.append((x, y, th, ptag))
        st_t += 1

        if st == 'LEG1_TO_TMAIN':
            if st_t >= 200 and fc >= 4:
                l, r = 44, 44; f_lat |= fm; f_age = 0
                if fc >= 5 or (fc >= 4 and (fm & 0xE0) and (fm & 0x07)) or count_bits(f_lat) >= 6:
                    deb += 1
                    if deb >= 2: st = 'NUDGE'; st_t = 0; deb = 0
            else:
                if f_lat:
                    f_age += 1
                    if f_age >= 15: f_lat = 0; deb = 0
                l, r = trk.step(fm)
                if st_t < 15: l, r = soft_start(l, st_t), soft_start(r, st_t)
        elif st == 'NUDGE':
            l, r = 44, 44
            if st_t >= 56: st = 'TURN90'; st_t = 0; sub = 0; deb = 0
        elif st == 'TURN90':
            pwm = 42 if sub else 54
            l, r = (pwm, -pwm) if tdir > 0 else (-pwm, pwm)
            if not sub:
                if st_t >= 16:
                    if fc == 0:
                        deb += 1
                        if deb >= 3: sub = 1; deb = 0
                    else: deb = 0
            else:
                if (fm & 0x3C) and fc <= 4:
                    st = 'TURN90_BRK'; st_t = 0
            if st_t >= 160: st = 'TURN90_BRK'; st_t = 0
        elif st == 'TURN90_BRK':
            l, r = 0, 0
            if st_t >= 20:
                trk.reset(); trk.bias = ybias; trk.base = 44; trk.corner = 35
                st = 'SPINE_Y'; st_t = 0; yseen = 0; yclr = 0
        elif st == 'SPINE_Y':
            l, r = trk.step(fm)
            if st_t < 15: l, r = soft_start(l, st_t), soft_start(r, st_t)
            if st_t >= 70:
                if has_split(fm) or fc >= 4:
                    yseen = 1; yclr = 0
                elif yseen and 1 <= fc <= 3:
                    yclr += 1
                    if yclr >= 6:
                        trk.bias = 0; trk.base = 46 if leg == 2 else 50; trk.corner = 36 if leg == 2 else 38
                        st = 'BRANCH'; st_t = 0; deb = 0; f_lat = 0; f_age = 0
            if st_t >= 360:
                trk.bias = 0; trk.base = 46 if leg == 2 else 50; trk.corner = 36 if leg == 2 else 38
                st = 'BRANCH'; st_t = 0; deb = 0; f_lat = 0; f_age = 0
        elif st == 'BRANCH':
            if st_t >= 35 and fc >= 4:
                l, r = 44, 44; f_lat |= fm; f_age = 0
                if fc >= 5 or (fc >= 4 and (fm & 0xE0) and (fm & 0x07)) or count_bits(f_lat) >= 6:
                    deb += 1
                    if deb >= 2:
                        if dst2 is not None and leg == 1:
                            st = 'PICK2_ADV'; st_t = 0
                        else:
                            st = 'PARK_CROSS'; st_t = 0; sub = 0; deb = 0
            else:
                if f_lat:
                    f_age += 1
                    if f_age >= 15: f_lat = 0; deb = 0
                l, r = trk.step(fm)
        elif st == 'PARK_CROSS':
            l, r = 44, 44
            if not sub:
                if rc >= 3:
                    deb += 1
                    if deb >= 2: sub = 1; deb = 0
                else: deb = 0
            else:
                if rc == 0:
                    deb += 1
                    if deb >= 2: st = 'PARK_EXTRA'; st_t = 0
                else: deb = 0
            if st_t >= 220:
                st = 'PARK_EXTRA'; st_t = 4
        elif st == 'PARK_EXTRA':
            l, r = 44, 44
            if st_t >= 4:
                if record: traj.append((x, y, th, 'END'))
                target = dst2 if dst2 is not None else dst1
                inside, rp, fp, end_md = check_zone_parked(x, y, th, target)
                return {'ok': inside and (min_red_all > 0.0), 'inside': inside, 'rear_p': rp, 'front_p': fp,
                        'time': t*DT, 'min_red': min_red_all, 'end_state': 'DONE', 'end_pose': (x, y, th), 'traj': traj}
        elif st == 'PICK2_ADV':
            l, r = 44, 44
            if st_t >= 70:
                leg = 2; rtrk.reset(); st = 'REV_Y'; st_t = 0; deb = 0
        elif st == 'REV_Y':
            if st_t < 70 and (rc == 0 or rc >= 3):
                l, r = soft_start(-44, st_t), soft_start(-44, st_t)
            else:
                l, r = rtrk.step(rm)
            if st_t >= 90:
                if rc >= 3 or rm == 0x09:
                    deb += 1
                    if deb >= 2: st = 'REV_CTR'; st_t = 0
                else: deb = 0
            if st_t >= 340: st = 'REV_CTR'; st_t = 0
        elif st == 'REV_CTR':
            l, r = -44, -44
            if st_t >= 46: st = 'REV_BRK'; st_t = 0
        elif st == 'REV_BRK':
            l, r = 0, 0
            if st_t >= 20: st = 'SPIN120'; st_t = 0; sub = 0; deb = 0
        elif st == 'SPIN120':
            pwm = 42 if sub else 54
            l, r = (pwm, -pwm) if spin_dir > 0 else (-pwm, pwm)
            if not sub:
                if st_t >= 22:
                    if fc == 0:
                        deb += 1
                        if deb >= 3: sub = 1; deb = 0
                    else: deb = 0
            else:
                if (fm & 0x3C) and fc <= 4:
                    st = 'SPIN120_BRK'; st_t = 0
            if st_t >= 180: st = 'SPIN120_BRK'; st_t = 0
        elif st == 'SPIN120_BRK':
            l, r = 0, 0
            if st_t >= 20:
                trk.reset()
                if is_adj:
                    # Sibling transfer (A<->B or C<->D): already facing destination branch directly!
                    trk.bias = 0; trk.base = 46; trk.corner = 36
                    st = 'BRANCH'; st_t = 0; deb = 0; f_lat = 0; f_age = 0
                else:
                    trk.bias = cross_bias; trk.base = 44; trk.corner = 35
                    st = 'CROSS_TM'; st_t = 0; sub = 0; deb = 0
        elif st == 'CROSS_TM':
            l, r = trk.step(fm)
            if st_t < 15: l, r = soft_start(l, st_t), soft_start(r, st_t)
            if st_t >= 60:
                sb = (fm & 0x07) if side_r else (fm & 0xE0)
                if fc >= 4 and count_bits(sb) >= 2:
                    sub = 1; deb = 0
                elif sub and 1 <= fc <= 3:
                    deb += 1
                    if deb >= 4:
                        trk.bias = dest_ybias; st = 'SPINE_Y'; st_t = 0; yseen = 0; yclr = 0
            if st_t >= 350:
                trk.bias = dest_ybias; st = 'SPINE_Y'; st_t = 0; yseen = 0; yclr = 0

        x, y, th = move_car(x, y, th, l, r, v_max, lr_asym)

    return {'ok': False, 'inside': False, 'rear_p': 0, 'front_p': 0, 'time': 85.0,
            'min_red': min_red_all, 'end_state': 'TIMEOUT('+st+')', 'end_pose': (x, y, th), 'traj': traj}

if __name__ == '__main__':
    routes_basic = [('S->E', 'E', None, None)] + [(f'S->{z}', 'GOTO', z, None) for z in 'ABCD']
    routes_adv2  = [(f'{a}->{b}', 'TRANSFER', a, b)
                    for a in 'ABCD' for b in 'ABCD'
                    if (a in 'AB' and b in 'CD') or (a in 'CD' and b in 'AB')]
    routes_adj   = [(f'{a}->{b}', 'TRANSFER', a, b)
                    for a, b in [('A','B'), ('B','A'), ('C','D'), ('D','C')]]
    all_routes   = routes_basic + routes_adv2 + routes_adj

    print('=== 1. NOMINAL VERIFICATION (ALL 17 POSSIBLE ROUTES ON REAL 170x320 MAP) ===')
    print(f'{"Route":8s} | {"Result":6s} | {"Rear":7s} | {"Front":7s} | {"MinRed":7s} | {"Time":6s} | {"State"}')
    print('-' * 72)
    nom_results = {}
    for name, mode, d1, d2 in all_routes:
        res = simulate_route(mode, d1, d2, record=True)
        nom_results[name] = res
        tag = 'PASS' if res['ok'] else 'FAIL'
        print(f'{name:8s} | {tag:6s} | {res["rear_p"]:+5.1f}cm | {res["front_p"]:+5.1f}cm | {res["min_red"]:5.2f}cm | {res["time"]:5.1f}s | {res["end_state"]}')

    print('\n=== 2. PERTURBATION STRESS MATRIX (ALL 17 ROUTES x 9 CONDITIONS = 153 RUNS) ===')
    conditions = [
        ('Bat 80%',  0.80,  0.00, 0.0,  0.0),
        ('Bat 90%',  0.90,  0.00, 0.0,  0.0),
        ('Nominal',  1.00,  0.00, 0.0,  0.0),
        ('Bat 110%', 1.10,  0.00, 0.0,  0.0),
        ('Bat 120%', 1.20,  0.00, 0.0,  0.0),
        ('Asym +4%', 1.00, +0.04, 0.0,  0.0),
        ('Asym -4%', 1.00, -0.04, 0.0,  0.0),
        ('Start+y+a',1.00,  0.00,+1.5, +6.0),
        ('Start-y-a',1.00,  0.00,-1.5, -6.0),
    ]
    mat_min_red = np.zeros((len(all_routes), len(conditions)))
    mat_ok      = np.zeros((len(all_routes), len(conditions)), dtype=int)
    total_pass = 0; total_runs = 0
    for ci, (cname, sc, asym, dy0, dth0) in enumerate(conditions):
        cpass = 0; cfails = []
        for ri, (name, mode, d1, d2) in enumerate(all_routes):
            res = simulate_route(mode, d1, d2, speed_scale=sc, lr_asym=asym, dy0=dy0, dth0_deg=dth0, record=False)
            mat_min_red[ri, ci] = res['min_red'] if res['inside'] else -1.0
            mat_ok[ri, ci] = 1 if res['ok'] else 0
            total_runs += 1
            if res['ok']:
                cpass += 1; total_pass += 1
            else:
                cfails.append(f'{name}(in={res["inside"]},r={res["rear_p"]:.1f},f={res["front_p"]:.1f},md={res["min_red"]:.2f},{res["end_state"]})')
        print(f'  {cname:10s}: {cpass:2d}/17 PASS' + ('' if not cfails else ' | FAIL: ' + ', '.join(cfails[:4])))
    print(f'TOTAL STRESS PASS RATE: {total_pass}/{total_runs} ({100.0*total_pass/total_runs:.1f}%)')

    # Save charts ONLY if we are happy (or always save so we can inspect!)
    def draw_route_on_ax(ax, title, res, crop=None):
        ax.imshow(img, extent=[0, 170.0, 320.0, 0])
        tr = res['traj']
        colors = {'LEG1': '#0066FF', 'REV': '#FF8800', 'SPIN': '#AA00FF', 'LEG2': '#00AA44', 'END': '#00AA44'}
        # Draw segmented trajectory
        for seg_tag in ('LEG1', 'REV', 'SPIN', 'LEG2'):
            xs = [p[0] for p in tr if p[3] == seg_tag]
            ys = [p[1] for p in tr if p[3] == seg_tag]
            if xs:
                ax.plot(xs, ys, color=colors[seg_tag], linewidth=2.0, alpha=0.9)
        # Draw faint car envelope snapshots along critical turns & final parked pose
        for k in range(0, len(tr), 14):
            cx, cy, cth, tag = tr[k]
            if tag in ('REV', 'SPIN'):
                poly = patches.Polygon(car_corners(cx, cy, cth), closed=True,
                                       fill=False, edgecolor='#AA00FF', linewidth=0.5, alpha=0.35)
                ax.add_patch(poly)
        # Draw final parked car footprint
        ex, ey, eth = res['end_pose']
        fc_col = '#00BB33' if res['ok'] else '#FF0000'
        poly_end = patches.Polygon(car_corners(ex, ey, eth), closed=True,
                                   facecolor=fc_col, edgecolor='#004411', alpha=0.38, linewidth=1.6)
        ax.add_patch(poly_end)
        # Front bumper marker dot
        fx = ex + CAR_L_FRONT * math.cos(eth); fy = ey + CAR_L_FRONT * math.sin(eth)
        ax.plot([ex, fx], [ey, fy], color='#004411', linewidth=1.8)
        if crop:
            ax.set_xlim(crop[0], crop[1]); ax.set_ylim(crop[3], crop[2])
        status = 'PASS' if res['ok'] else 'FAIL'
        ax.set_title(f'{title} [{status}]\nt={res["time"]:.1f}s  d_red={res["min_red"]:.2f}cm', fontsize=9, fontweight='bold')
        ax.set_xticks([]); ax.set_yticks([])

    # Chart 1: Basic 5 routes (S->E, S->A/B/C/D)
    fig, axes = plt.subplots(1, 5, figsize=(16, 6.6), dpi=160)
    for ax, (name, _, _, _) in zip(axes, routes_basic):
        draw_route_on_ax(ax, name, nom_results[name], crop=(5, 165, 10, 310))
    fig.suptitle('Basic & Adv-1 Routes Verification on Official 170x320cm Map (Blue=Path, GreenBox=Final Car)', fontsize=12, fontweight='bold', y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.93])
    for d in (OUT_DIR,):
        fig.savefig(os.path.join(d, 'sim_basic_5routes.png'), bbox_inches='tight')
    plt.close(fig)

    # Chart 2: Adv-2 all 8 non-adjacent routes (zoomed onto upper Y_AB / T_main / Y_CD region + full track)
    fig, axes = plt.subplots(2, 4, figsize=(16, 10.8), dpi=160)
    for ax, (name, _, _, _) in zip(axes.flat, routes_adv2):
        draw_route_on_ax(ax, f'S->{name}', nom_results[name], crop=(5, 165, 10, 225))
    fig.suptitle('Adv-2 All 8 Non-Adjacent Transfers (Blue=Leg1, Orange=Rear4 Rev, Purple=120deg Y-Turn, Green=Leg2)', fontsize=12, fontweight='bold', y=0.985)
    plt.tight_layout(rect=[0, 0, 1, 0.955])
    for d in (OUT_DIR,):
        fig.savefig(os.path.join(d, 'sim_adv2_8routes.png'), bbox_inches='tight')
    plt.close(fig)

    # Chart 3: Bonus 4 adjacent routes (A<->B, C<->D)
    fig, axes = plt.subplots(1, 4, figsize=(15, 5.8), dpi=160)
    for ax, (name, _, _, _) in zip(axes, routes_adj):
        draw_route_on_ax(ax, f'S->{name} (Adj)', nom_results[name], crop=(5, 165, 10, 225))
    fig.suptitle('Bonus Sibling-Branch Transfers A<->B & C<->D (Direct 120deg Y-Fork Turn)', fontsize=12, fontweight='bold', y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.92])
    for d in (OUT_DIR,):
        fig.savefig(os.path.join(d, 'sim_adjacent_4routes.png'), bbox_inches='tight')
    plt.close(fig)

    # Chart 4: Stress-test heatmap (17 routes x 9 perturbation conditions)
    fig, ax = plt.subplots(figsize=(11, 7.2), dpi=160)
    disp = np.clip(mat_min_red, -0.5, 4.0)
    im = ax.imshow(disp, cmap='RdYlGn', aspect='auto', vmin=-0.5, vmax=3.8)
    ax.set_xticks(range(len(conditions)))
    ax.set_xticklabels([c[0] for c in conditions], fontsize=9, rotation=20)
    ax.set_yticks(range(len(all_routes)))
    ax.set_yticklabels([r[0] for r in all_routes], fontsize=9)
    for ri in range(len(all_routes)):
        for ci in range(len(conditions)):
            v = mat_min_red[ri, ci]
            txt = f'{v:.1f}' if mat_ok[ri, ci] else 'FAIL'
            ax.text(ci, ri, txt, ha='center', va='center', fontsize=8,
                    color='black' if mat_ok[ri, ci] else 'white', fontweight='bold')
    cbar = plt.colorbar(im, ax=ax)
    cbar.set_label('Min Clearance to Red Boundary (cm)', fontsize=9)
    ax.set_title(f'Full 17-Route x 9-Condition Perturbation Matrix ({total_pass}/{total_runs} PASS = {100.0*total_pass/total_runs:.1f}%)', fontsize=11, fontweight='bold')
    plt.tight_layout()
    for d in (OUT_DIR,):
        fig.savefig(os.path.join(d, 'sim_stress_matrix.png'), bbox_inches='tight')
    plt.close(fig)
    print('\nCharts saved to:', OUT_DIR)

