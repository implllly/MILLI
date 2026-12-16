"""Standalone SVG gauge plots. No browser, fonts or plotting package required."""
from html import escape
import math

import numpy as np


def plot(path, simulated, rates, source, observed=None, purpose="", origin=""):
    ink, muted, paper, grid = "#142f38", "#4c6972", "#f6f7f4", "#d8e2df"
    colors = ("#006f68", "#bf4d19")
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="1440" height="906" '
         'viewBox="0 0 1440 906" role="img" aria-labelledby="title desc">',
         '<title id="title">AirPods Pro 2 simulated gauge sweeps</title>',
         '<desc id="desc">Signed force versus gap on both earpieces and torque versus '
         'opening angle. Lower panels zoom in on contact and hinge transition.</desc>',
         f'<rect width="1440" height="906" fill="{paper}"/>',
         '<g font-family="Inter,Segoe UI,Arial,sans-serif">']

    def txt(x, y, label, size=15, color=ink, weight=400, anchor="start"):
        s.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
                 f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(label))}</text>')

    def line(x1, y1, x2, y2, color, width=1):
        s.append(f'<path d="M {x1} {y1} L {x2} {y2}" stroke="{color}" stroke-width="{width}"/>')

    txt(40, 41, "MILLI    /    EVERYDAY     02       •       INSTRUMENT FIXTURE    /    2 kHz", 15, colors[0], 700)
    tag = {"unmeasured-prior": "UNMEASURED PRIOR", "adjusted": "ADJUSTED MODEL",
           "fit": "FITTED MODEL", "synthetic-fit": "SYNTHETIC FIT"}[source]
    if observed is not None:
        tag += "    /    "+origin.upper()+" "+purpose.upper()
    txt(1400, 41, tag, 15, muted, 700, "end")
    txt(40, 91, "AirPods Pro 2   /   Signed load curves", 36, ink, 700)
    txt(40, 127, f"USB-C case fixed upright    •    {rates['mm_s']:g} mm/s    •    "
        f"{rates['deg_s']:g}°/s    •    Gravity included", 18, muted)
    for j, label in enumerate(("Extract / open", "Return / close")):
        x = 956+j*228
        line(x, 82, x+35, 82, colors[j], 4)
        txt(x+46, 88, label, 17, colors[j], 600)
    txt(1397, 126, ("Lines show simulation. Circles show "+origin+" samples." if observed else
                    "Simulation only. No instrument samples shown."), 16, muted, 400, "end")

    for j, part in enumerate(("L", "R", "lid")):
        lid = part == "lid"
        keys = [(part, a) for a in (("open", "close") if lid else ("pull", "insert"))]
        for zoom in (False, True):
            left, top = 36+j*460, 155+int(zoom)*329
            ox, oy, w, h = left+72, top+65, 342, 178
            s.append(f'<rect x="{left}" y="{top}" width="446" height="313" rx="12" '
                     f'fill="white" stroke="{grid}"/>')
            if zoom:
                title = "Hinge transition" if lid else ("Left" if j == 0 else "Right")+"   /   First millimeter"
            else:
                title = ("Left earpiece", "Right earpiece", "Case lid")[j]
            txt(left+21, top+34, title, 20, ink, 600)
            txt(left+417, top+33, "mN·m" if lid else "N", 16, muted, 600, "end")
            x0, x1 = ((45., 85.) if zoom else (0., 115.)) if lid else ((0., 1.) if zoom else (0., 12.))
            arrays = [a[k] for a in [simulated, observed] if a is not None for k in keys if k in a]
            ys = np.concatenate([a[(a[:, 0] >= x0) & (a[:, 0] <= x1), 1] for a in arrays])
            lo, hi = min(ys.min(), 0.) if not zoom else ys.min(), max(ys.max(), 0.) if not zoom else ys.max()
            span = max(.04 if lid else .002, hi-lo)
            base = 10.**math.floor(math.log10(span/4.))
            dy = next(u*base for u in (1., 1.5, 2., 2.5, 3., 4., 5., 6., 8., 10.) if u*base >= span/4.)
            y0 = math.floor((lo-.04*span)/dy)*dy if lo != 0. else 0.
            y1 = max(y0+dy, math.ceil((hi+.04*span)/dy)*dy)
            def X(v):
                return ox+(v-x0)*w/(x1-x0)
            def Y(v):
                return oy+h-(v-y0)*h/(y1-y0)
            for y in np.linspace(y0, y1, round((y1-y0)/dy)+1):
                line(ox, Y(y), ox+w, Y(y), grid if abs(y) > 1.e-9 else "#91a6a5")
                txt(ox-11, Y(y)+5, f"{y:.4g}" if abs(y) > 1.e-9 else "0", 14, muted, 400, "end")
            ticks = [0, 25, 50, 75, 100, 115] if lid and not zoom else np.linspace(x0, x1, 5)
            for x in ticks:
                txt(X(x), oy+h+23, f"{x:g}", 14, muted, 400, "middle")
            txt(ox+w/2, oy+h+51, "Opening angle (°)" if lid else "Gap (mm)", 15, muted, 500, "middle")
            for i, key in enumerate(keys):
                a = simulated[key]
                a = a[(a[:, 0] >= x0) & (a[:, 0] <= x1)]
                pts = " ".join(f"{X(x):.2f},{Y(y):.2f}" for x, y in a[:, :2])
                dash = ' stroke-dasharray="7 4"' if i else ""
                s.append(f'<polyline points="{pts}" stroke="{colors[i]}" stroke-width="2.8" '
                         f'fill="none" stroke-linejoin="round"{dash}/>')
                if observed is not None and key in observed:
                    a = observed[key]
                    a = a[(a[:, 0] >= x0) & (a[:, 0] <= x1)]
                    for x, y in a[::max(1, len(a)//22), :2]:
                        s.append(f'<circle cx="{X(x):.2f}" cy="{Y(y):.2f}" r="3.4" '
                                 f'fill="white" stroke="{colors[i]}" stroke-width="1.8"/>')
    txt(40, 849, "Positive load acts outward or opens the lid. Both directions share the same sign convention.", 17, ink, 600)
    txt(40, 879, "The instrument constrains the path. Robot trials use free earpieces and a compliant case mount. Hard stops are excluded from fitting.", 16, muted)
    s.append("</g></svg>")
    path.write_text("\n".join(s), encoding="utf-8")
