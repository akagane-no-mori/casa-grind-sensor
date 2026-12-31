#!/usr/bin/env python3
# Generated with Claude (model: claude-opus-5-6), 2026-12-28 10:38 JST ; updated 2027-01-01
"""ringcode - read the absolute angle of a cylinder (within one turn) from a printed tape

  make a tape   : python3 ringcode.py tape --circ 257 --height 15 12 8 6 -o tape.pdf
  read a photo  : python3 ringcode.py decode photo.jpg [--tape 207.35 --circ 211.35] [--save-calib cam.json]
  fixed camera  : python3 ringcode.py decode photo.jpg --calib cam.json --zero 123.4
  self test     : python3 ringcode.py selftest

Needs: pip install numpy scipy pillow reportlab
Code : 127-bit M-sequence. Any 7 cells in a row appear only once per turn. One cell = 2.835 degrees.
Decode: maps one image line to angles on the cylinder and finds the angle that correlates best with the code.
"""
import argparse, json, sys
from datetime import datetime
import numpy as np

N, BINS = 127, 1016                 # BINS = 8 samples per cell
STAMP = "Generated with Claude (claude-opus-5-6)"

def mseq():
    s = [1, 0, 0, 0, 0, 0, 0]       # x^7 + x + 1
    for i in range(7, N):
        s.append(s[i-6] ^ s[i-7])
    return np.array(s)

CODE = mseq()
# Second pattern (--code 2): never more than 2 equal cells in a row. Chosen so the visible 30 cells look unlike any other position
CODE2 = np.array([int(c) for c in "0110010100110110100101010101100101011010011010010110100101010110110011010100110010010010011001101001010010101010100110011001101"])

FILL = 1.0                          # tape length / real circumference (a gap at the seam counts as white)

def norm_code():
    from scipy.ndimage import gaussian_filter1d as g
    pos = (np.arange(BINS*8)+0.5) / (BINS*8) / FILL * N     # oversample by 8 and average to keep fractions
    t = np.where(pos < N, CODE[np.minimum(pos, N-1).astype(int)]*2.0-1, -1.0).reshape(BINS, 8).mean(1)
    t = g(t, 2, mode="wrap")
    return t - g(t, 60, mode="wrap")

# ---------- printing the tape ----------
def tape(L, heights, out, ticks, reverse=False, code=1):
    """L = real circumference [mm]. Puts tapes of several heights on one A4 sheet. The tab at the right end goes under the tape"""
    from reportlab.pdfgen import canvas
    from reportlab.lib.units import mm
    W, H, x0, tab = 297, 210, 13.5, 8.0
    c = canvas.Canvas(out, pagesize=(W*mm, H*mm))
    c.setAuthor(STAMP); c.setTitle(f"ringcode tape circumference={L:.2f}mm")
    c.setSubject(datetime.now().astimezone().isoformat(timespec="minutes"))
    cell = L / N; bars = CODE2 if code == 2 else CODE
    per = N if L + tab <= W - 2*x0 + 5 else int((W - 2*x0 - tab) // cell)   # split at a cell boundary if it does not fit
    rows = [(h, i, min(per, N-i)) for h in heights for i in range(0, N, per)]
    y = H - 24
    for h, i, k in rows:
        y -= h + 6
        if y < 34: raise SystemExit("Does not fit on one sheet. Use fewer --height values")
        w = k*cell; c.setFillGray(0)
        for j in range(k):
            if bars[i+j]: c.rect((x0+j*cell)*mm, y*mm, (cell+0.01)*mm, h*mm, stroke=0, fill=1)
        c.setLineWidth(0.2)
        for x in (x0, x0+w):
            c.line(x*mm, (y-7)*mm, x*mm, (y-1)*mm); c.line(x*mm, (y+h+1)*mm, x*mm, (y+h+4)*mm)
        c.setDash(1.5, 1.5); c.rect((x0+w)*mm, y*mm, tab*mm, h*mm, stroke=1, fill=0); c.setDash()
        c.setFont("Helvetica", 5); c.drawString((x0+w+1.5)*mm, (y+h/2-0.8)*mm, "TAB")
        c.setFont("Helvetica", 6)
        for t in range(ticks):
            p = t/ticks*L - i*cell
            if -1e-9 <= p < w - 1e-9:
                big = t % 10 == 0
                c.line((x0+p)*mm, (y-0.6)*mm, (x0+p)*mm, (y-(3 if big else 1.6))*mm)
                if big: c.drawCentredString((x0+p)*mm, (y-5.4)*mm, str((ticks-t) % ticks if reverse else t))
        y -= 8
    c.setFont("Helvetica", 9)
    c.drawString(x0*mm, (H-14)*mm, f"code {code} / circumference {L:.2f} mm / cell {cell:.3f} mm / heights {', '.join(f'{h:g}' for h in heights)} mm.  Print at 100% (no fit-to-page).")
    c.line(x0*mm, 20*mm, (x0+100)*mm, 20*mm)
    for x in (x0, x0+100): c.line(x*mm, 18*mm, x*mm, 22*mm)
    c.drawString((x0+104)*mm, 19*mm, "<- check: exactly 100 mm")
    c.setFont("Helvetica", 7)
    c.drawString(x0*mm, 10*mm, f"{STAMP}, {datetime.now().astimezone():%Y-%m-%d %H:%M %Z}")
    c.save(); print(f"{out}: length {L:.2f} mm (diameter {L/np.pi:.2f}), cell {cell:.3f} mm")

# ---------- decoding ----------
PHI = np.arange(-int(50/360*BINS), int(50/360*BINS)+1)   # +-50 degrees from the front
RAD = PHI * 2*np.pi/BINS

def normalize(p):
    from scipy.ndimage import gaussian_filter1d as g
    m = g(p, 60, mode="nearest"); q = np.sqrt(g((p-m)**2, 60, mode="nearest")) + 1e-6
    p = -(p - m) / q                  # black = 1
    return p - p.mean()

def xpos(cx, R, D, rad=None):
    """cylinder angle -> image x. R = apparent radius of the outline [px], D = camera distance / cylinder radius"""
    rad = RAD if rad is None else rad
    return cx + R*np.sqrt(D*D-1) * np.sin(rad) / (D - np.cos(rad))

def profile(line, cx, R, D):
    x = xpos(cx, R, D)
    if x[0] < 0 or x[-1] > len(line)-1: return None
    return normalize(np.interp(x, np.arange(len(line)), line))

def curve(v, rad=None):
    """v = cx, R, log(D-1), y0, tilt, bulge (lengths relative to the image width)"""
    rad = RAD if rad is None else rad
    x = xpos(v[0], v[1], 1+np.exp(v[2]), rad)
    return x, v[3] + v[4]*(x-v[0]) + v[5]*np.cos(rad)

def profile2d(im, v):
    from scipy.ndimage import map_coordinates
    W = im.shape[1]; x, y = curve(v); x, y = x*W, y*W
    if x[0] < 0 or x[-1] > W-1 or y.min() < 4 or y.max() > len(im)-5: return None
    p = np.mean([map_coordinates(im, [y+d, x], order=1) for d in (-3, 0, 3)], 0)
    return normalize(p)

class Matcher:
    def __init__(s):
        s.F = np.fft.rfft(norm_code())
        t = norm_code(); w = np.zeros(BINS); w[:len(PHI)] = 1
        W = np.conj(np.fft.rfft(w)); n = len(PHI)
        m1 = np.fft.irfft(s.F*W, BINS)/n; m2 = np.fft.irfft(np.fft.rfft(t*t)*W, BINS)/n
        s.sd = np.sqrt(np.maximum(m2-m1*m1, 1e-9)) * np.sqrt(n)
    def corr(s, p):
        z = np.zeros(BINS); z[:len(p)] = p
        return np.fft.irfft(s.F*np.conj(np.fft.rfft(z)), BINS) / (s.sd*np.linalg.norm(p)+1e-9)
    def best(s, p):
        r = s.corr(p); k = int(r.argmax())
        a, b, c = r[k-1], r[k], r[(k+1) % BINS]
        f = 0.5*(a-c)/(a-2*b+c) if a-2*b+c else 0
        q = r.copy(); q[(np.arange(k-12, k+13)) % BINS] = -1
        return float(b), ((k+f-PHI[0]+0.5) % BINS)*360/BINS, float(q.max())

def decode_line(line, geom=None):
    from scipy.optimize import minimize
    M = Matcher(); W = len(line)
    if geom is None:
        top = []
        for D in (3, 6, 15):
            for R in W*np.geomspace(0.15, 0.62, 48):
                for cx in np.arange(0.3*W, 0.7*W, 0.05*R):
                    p = profile(line, cx, R, D)
                    if p is not None: top.append((M.corr(p).max(), cx, R, D))
        if not top: raise SystemExit("The cylinder does not fit in the image. Step back a little")
        top.sort(reverse=True)
        def cost(v):
            if v[2] < 0.3: return 1
            p = profile(line, v[0]*W, v[1]*W, 1+np.exp(v[2]))
            return 1 if p is None else -M.corr(p).max()
        fits = [minimize(cost, [cx/W, R/W, np.log(D-1)], method="Nelder-Mead",
                options=dict(initial_simplex=[[cx/W, R/W, np.log(D-1)], [cx/W+.01, R/W, np.log(D-1)],
                [cx/W, R/W*1.02, np.log(D-1)], [cx/W, R/W, np.log(D-1)+.3]], maxiter=250))
                for _, cx, R, D in top[:6]]
        v = min(fits, key=lambda f: f.fun).x
        geom = dict(cx=float(v[0]), R=float(v[1]), D=float(1+np.exp(v[2])))
    p = profile(line, geom["cx"]*W, geom["R"]*W, geom["D"])
    if p is None: raise SystemExit("The calibration does not match this image")
    s, ang, second = M.best(p)
    return dict(angle=ang, score=s, second=second, ok=bool(s > 0.85 and s-second > 0.25), geom=geom)

def judge(p, geom):
    s, ang, second = Matcher().best(p)
    return dict(angle=ang, score=s, second=second, ok=bool(s > 0.85 and s-second > 0.25), geom=geom)

def decode_image(im, geom=None):
    """also finds the height, tilt and bulge of the tape"""
    from scipy.optimize import minimize
    W, M = im.shape[1], Matcher()
    if geom is not None:
        p = profile2d(im, geom["v"])
        if p is None: raise SystemExit("The calibration does not match this image")
        return judge(p, geom)
    top = []
    for y in range(12, len(im)-12, max(6, W//50)):          # coarse search along straight lines
        line = im[y-2:y+3].mean(0)
        for R in np.geomspace(0.15, 0.55, 26):
            for cx in np.arange(0.25, 0.75, 0.12*R):
                p = profile(line, cx*W, R*W, 4)
                if p is not None: top.append((M.corr(p).max(), cx, R, y/W))
    top.sort(reverse=True); picks = []
    for t in top:                                           # merge similar candidates
        if all(abs(t[3]-q[3]) > .025 or abs(t[2]-q[2]) > .03 or abs(t[1]-q[1]) > .03 for q in picks): picks.append(t)
        if len(picks) == 8: break
    def cost(v):
        if not (0 < v[2] < 3.5 and abs(v[4]) < .3 and abs(v[5]) < v[1]): return 1
        p = profile2d(im, v)
        return 1 if p is None else -M.corr(p).max()
    best = None
    for _, cx, R, y in picks:
        for b in (0, .15*R, .35*R):
            v0 = np.array([cx, R, np.log(3), y-.85*b, 0, b])
            sx = np.vstack([v0, v0+np.diag([.01, .02*R, .3, .01, .05, .05*R+.005])])
            f = minimize(cost, v0, method="Nelder-Mead", options=dict(initial_simplex=sx, maxiter=500))
            if best is None or f.fun < best.fun: best = f
    v = [float(q) for q in best.x]
    return judge(profile2d(im, v), dict(v=v))

def load_image(path):
    from PIL import Image, ImageOps
    im = ImageOps.exif_transpose(Image.open(path)).convert("L")
    im.thumbnail((1200, 1200)); return np.asarray(im, float)

# ---------- self test on synthetic images ----------
def synth(theta, rng, W=1200):
    from scipy.ndimage import gaussian_filter1d as g
    D, R, cx = rng.uniform(3, 10), W*rng.uniform(.25, .42), W*rng.uniform(.45, .55)
    ph = np.linspace(-np.arccos(1/D), np.arccos(1/D), 40000)
    x = cx + R*np.sqrt(D*D-1)*np.sin(ph)/(D-np.cos(ph))
    f = np.interp(np.arange(W), x, ph, left=np.nan, right=np.nan)
    idx = np.floor(((np.degrees(f)+theta) % 360)/360*N)
    ref = np.where(np.isnan(f), rng.uniform(.2, .8), 0.9-0.75*CODE[np.nan_to_num(idx).astype(int) % N])
    light = 1 + rng.uniform(-.5, .5)*np.linspace(-1, 1, W)
    img = g(ref*light, rng.uniform(1, 3))*140 + rng.normal(0, 6, W)
    return np.clip(img, 0, 255), dict(cx=cx/W, R=R/W, D=D)

def selftest(n):
    assert len({tuple(np.roll(CODE, -i)[:7]) for i in range(N)}) == N; print("every 7-cell window is unique: OK")
    rng = np.random.default_rng(1)
    for name, fixed in (("fixed camera (calibrated)", True), ("handheld photo (geometry estimated)", False)):
        e, okc, badok = [], 0, 0
        for _ in range(n if fixed else max(10, n//10)):
            th = rng.uniform(0, 360); l, gm = synth(th, rng)
            r = decode_line(l, gm if fixed else None)
            d = (r["angle"]-th+180) % 360-180; e.append(abs(d)); okc += r["ok"]; badok += r["ok"] and abs(d) > 3
        print(f"{name}: {len(e)} runs, error median {np.median(e):.3f} max {max(e):.3f} deg, accepted {okc}, wrongly accepted {badok}")

def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = a.add_subparsers(dest="cmd", required=True)
    t = s.add_parser("tape"); t.add_argument("--circ", type=float, help="circumference of the surface [mm]"); t.add_argument("--dia", type=float, help="outer diameter instead of circumference [mm]")
    t.add_argument("--height", type=float, nargs="+", default=[12], help="tape height(s) [mm]"); t.add_argument("--ticks", type=int, default=100); t.add_argument("--reverse", action="store_true", help="print the numbers in reverse order (same stripes)"); t.add_argument("--code", type=int, choices=(1, 2), default=1, help="stripe pattern. 2 avoids long black or white runs (decode supports 1 only)"); t.add_argument("-o", default="tape.pdf")
    d = s.add_parser("decode"); d.add_argument("image"); d.add_argument("--tape", type=float, help="tape length [mm]"); d.add_argument("--circ", type=float, help="real circumference [mm]")
    d.add_argument("--calib"); d.add_argument("--save-calib"); d.add_argument("--zero", type=float, default=0, help="angle of the zero point")
    d.add_argument("--ticks", type=int, default=100); d.add_argument("--reverse", action="store_true")
    q = s.add_parser("selftest"); q.add_argument("-n", type=int, default=200)
    v = a.parse_args()
    if v.cmd == "tape":
        if not (v.circ or v.dia): a.error("--circ or --dia is required")
        tape(v.circ or np.pi*v.dia, v.height, v.o, v.ticks, v.reverse, v.code)
    elif v.cmd == "selftest": selftest(v.n)
    else:
        global FILL
        if v.tape and v.circ: FILL = v.tape / v.circ
        r = decode_image(load_image(v.image), json.load(open(v.calib)) if v.calib else None)
        rel = (r["angle"]-v.zero)*(-1 if v.reverse else 1) % 360
        print(f"angle {r['angle']:.2f} deg / {rel/360/FILL*v.ticks:.2f} ticks from zero / correlation {r['score']:.2f} (runner-up {r['second']:.2f}) / {'OK' if r['ok'] else 'NOT READABLE'}")
        if v.save_calib:
            if not r["ok"]: sys.exit("Not readable, so the calibration was not saved")
            json.dump({**r["geom"], "_note": STAMP + " ringcode.py"}, open(v.save_calib, "w"))

if __name__ == "__main__": main()
