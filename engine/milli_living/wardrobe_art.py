"""Garment display mesh. The tape is skinned to the actual terminal and tooth poses."""
import math
from artkit import *

DYNAMIC = []
DESIGN = {}


def fabric_height(x, y, sg):
    """Rest wrinkles in a folded panel, attenuated across the flat taped seam."""
    a = max(0., min(1., (x-7.)/24.))
    return 1.81+a*(.88+.45*sin(x*.11+y*.047)+.42*sin(x*.28-y*.041)+
        3.3*max(0., sin(x*.046+sin(y*.034)*.37+sg))**6+
        1.3*max(0., cos(x*.083-y*.048))**8+.21*sin(y*.13+x*.42))


def patch(o, k, xy, shape, sg=1, above=.0, n=30, m=35, bias=0.):
    v, f = [], []
    x0, y0 = xy
    for j in range(m+1):
        for i in range(n+1):
            x = x0+i*shape[0]/n
            y = y0+j*shape[1]/m
            v.append((x, y, fabric_height(abs(x), y, sg)+above+bias*i/n))
    for j in range(m):
        for i in range(n):
            a = j*(n+1)+i
            f.append((a, a+1, a+n+2, a+n+1))
    obj = mesh(o, k, v, f, smooth=True)
    solid = obj.modifiers.new("Selvedge", "SOLIDIFY")
    solid.thickness = .00074
    return obj


def rails(o, c):
    # Static far panel. A deep seam with two contrasting rows of topstitch.
    patch(o, "jeans", (10., -10.), (205., 174.), 1, n=87, m=61)
    patch(o, "twill", (3.52, -10.5), (15., 174.5), above=.48, n=11)
    patch(o, "blue edge", (11.4, -10.5), (10.3, 174.5), above=.79, n=9)
    patch(o, "blue edge", (12., -10.5), (201., 21.), above=1.69, n=72, m=8)
    for x in [12.6, 19.9]:
        strokes(o, [(x, y, fabric_height(x, y, 1)+1.16) for y in np.arange(-9., 164., 3.25)])
    for y in (-7.7, 7.5):
        strokes(o, [(x, y, fabric_height(x, y, 1)+2.05) for x in np.arange(14., 212., 3.2)])
    # Spine and hem deform at the solver coordinates, not at a commanded progress fraction.
    for k, a, b, n, h in (("twill", 0., 11., 6, .53), ("blue edge", 8., 17., 6, .88),
                          ("jeans", 14., 191., 77, 0.)):
        band(o, k, np.linspace(a, b, n+1), h, c)
    for x in (9.5, 15.6):
        band(o, "topstitch", np.array([x-.15, x+.15]), 1.2, c)
    # Fixed row and a row individually linked to each free tooth body.
    pitch, ys = c["pitch"], c["row"]
    for j, y in enumerate([*ys, ys[-1]+pitch]):
        t = y-pitch/2
        slab(o, "brass", (2.25, t, 3.73), (5.70, 1.91, 2.14), .46, .25)
        slab(o, "brass", (4.82, t, 3.78), (2.72, 3.5, 2.27), .48, .27)
        disc(o, "aged", (4.72, t, 4.89), .46, .13, .06, n=16)
        disc(o, "brass", (-.34, t, 3.77), .88, 2.16, .33, n=19)
    for i, y in enumerate(ys):
        t = frame(f"tooth{i}")
        slab(t, "brass", (0., 0., .31), (1.92, 3.32, 2.23), .34, .21)
        slab(t, "brass", (1.79, 0., .34), (2.78, 1.23, .96), .28, .19)
        relief(t, "brass", (3.42, 0., 0.), (.94, .94, .94))
        disc(t, "aged", (0., 0., 1.397), .36, .12, .04, n=12)
        disc(o, "aged", (-.78, y, 2.40), .68, 2.12, .28, (90.,0.,0.), n=16)
    # Woven stops above the active row.
    for sg in (-1., 1.):
        slab(o, "brass", (sg*3.1, c["travel"]+9.9, 3.72), (4.1, 3.55, 2.91), .62, .31)
    wire(o, "jeans", [(6.1, -7., 2.84), (6.2, 44., 2.84), (6.17, 149., 2.91)], .67)


def strokes(o, v, radius=.19):
    for u, w in zip(v, v[1:]):
        start = np.array(u)
        end = np.array(w)
        wire(o, "topstitch", [start, (start+end)*.5+[0, 0, .076],
             start*.14+end*.86], radius, soft=False)


def band(o, k, across, h, c):
    rows = len(c["row"])+7
    n = len(across)
    f = []
    for j in range(rows-1):
        for i in range(n-1):
            a = j*n+i
            f.append((a+n, a+n+1, a+1, a))
    v = [(-float(a)-4., 6*i, 1.88+h) for i in range(rows) for a in across]
    obj = mesh(o, k, v, f, smooth=True)
    if k != "topstitch":
        shell = obj.modifiers.new("Layer thickness", "SOLIDIFY")
        shell.thickness = .00076
    DYNAMIC.append((obj, across, h))


def update(poses):
    g, r = poses["garment"]
    inv = Quaternion(r).inverted()
    def local(key):
        return np.array(inv @ (Vector(poses[key][0])-Vector(g)))*1000.
    x, y, _ = local("loose_end")
    # Each row of the ribbon follows its respective solver body.
    knots = [(x-3.12, y-10., -10.), (x-3.13, y-4., -4.),
             (x-3.43, y+2., 2.), (x-3.81, y+6.34, 6.34)]
    for i, nominal in enumerate(DESIGN["row"]):
        u, v, _ = local("tooth"+str(i))
        knots.append((u-.16, v, nominal))
    knots.extend([(-4., 131., 131.), (-4., 145., 145.), (-5., 164., 164.)])
    for obj, across, h in DYNAMIC:
        v = []
        for xx, yy, target in knots:
            for a in across:
                f = min(.985, max(0., (a-6.)/72.))
                x = (1.-f)*xx-f*5.0-a
                y = yy*(1.-f)+target*f
                z = fabric_height(-x, y, -1)+h
                if a < 8.:
                    z = 2.31+h*.41
                v.append((x, y, z))
        obj.data.vertices.foreach_set("co", (np.asarray(v, dtype="f")*.001).ravel())
        obj.data.update()


def mechanism(o, c):
    slab(o, "aged", (-.31,-8.85,2.16), (9.6,6.03,.68), .48, .14)
    slab(o, "brass", (-.31,-11.12,3.72), (9.6,1.44,3.67), .48, .16)
    slab(o, "brass", (-4.06,-8.37,4.33), (1.51,4.62,2.7), .32, .14)
    slab(o, "aged", (1.52,-8.37,3.85), (5.,4.62,3.91), .43, .19)
    slab(o, "brass", (-.31,-8.49,5.89), (9.64,5.48,.7), .55, .24)
    typeface(o, "5", "aged", (2.11, -8.6, 6.27), 3.47, (0,0,-90.))
    t = frame("loose_end")
    slab(t, "brass", (-2.18,-2.05,3.98), (1.72,16.50,2.35), .46, .22)
    slab(t, "hem", (-14.,-1.9,2.54), (24.,7.,.65), .75, .23)
    for x in (-19., -12., -6.):
        slab(t, "aged", (x,-1.9,2.92), (.84,5.42,.16), .36)
    # Raised reinforced fabric pinch on the end tab.
    perforate(t, "twill", (-25.5, -2., 8.54), rounded(0.,0.,12.1,12.14,5.2),
              [rounded(0.,0.,8.03,8.46,3.64)], 11.56, .33, (90.,0.,90.))
    for x in (-30.8,-20.2):
        wire(t, "hem", [(x,y-2.,z+8.54) for y,z in rounded(0.,0.,12.14,12.14,5.22)],
             .28, soft=False, closed=True)
    for x in (-29.8,-21.2):
        strokes(t, [(x, y-2., z+8.59) for y, z in rounded(0.,0.,12.18,12.18,5.21,n=3)], .095)
    # The reinforced patch runs out into the woven pull, not a separate knob.
    slab(t, "hem", (-19.1, -1.93, 2.2), (24.8,11.85,1.06), 1.27, .36)
    for h in (-6.72, 2.86):
        strokes(t, [(x, h, 2.82) for x in np.arange(-28.,-6.,2.78)], .105)
    s = frame("slider")
    for a, b in zip(c["cam"], c["cam"][1:]):
        delta = np.subtract(b, a)
        t = np.arctan2(-delta[0], delta[1])
        x, y = np.add(a, b)*.5-.45*np.array([cos(t), sin(t)])
        slab(s, "brass", (x,y,4.32), (.90, np.linalg.norm(delta),2.28), .23,.16,
             (0.,0.,math.degrees(t)))
    slab(s, "brass", (-.89,7.16,4.31), (.39,4.25,2.42), .16, .08)
    profile = [(-5.,-7.), (4.85,-7.), (6.83,7.8), (4.5,10.42),
               (-7.91,10.42), (-10.54,8.72), (-10.,6.3)]
    extrude(s, "brass", profile, 1.36, (0,0,6.37), .31)
    for x in (-3.86, 3.86):
        slab(s, "aged", (x, .72, 8.55), (2.51, 8.37, 3.66), 1.04, .54)
    disc(s, "brass", (0.,.86,9.93), 1.43, 11.51, .33, (0,90.,0), n=36)
    perforate(s, "brass", (0.,.8,12.37), rounded(0,0,11.4,13.1,2.94),
              [rounded(0.,1.44,6.67,6.86,1.46)], 4.56, .55)
    typeface(s, "5Z", "aged", (0., -3.34, 14.71), 2.64)
    lever = frame("pendant")
    disc(lever, "brass", (0., 0., 0.), 1.16, 10.19, .25, (0, 90., 0.), n=24)
    perforate(lever, "brass", (0., 0., 0.), rounded(0.,13.27,8.16,26.54,2.01),
              [rounded(0.,5.63,4.96,7.31,1.32), rounded(0.,22.1,4.68,5.12,1.22)],
              1.93, .29)
    typeface(lever, "RIVET", "aged", (0.,14.7,.986), 2.48,(0.,0.,90.), weight=.028)
    for j in (-1, 1):
        disc(lever, "aged", (5.09*j, 0., 0.), .53, .13, .035, (0., 90., 0.), n=16)


def jacket(o, c):
    # Bright reverse denim at the turn-up, pocket mouth and brass rivets.
    pocket = [(62., 48.), (102., 31.), (142., 48.), (142., 132.), (62., 132.)]
    patch(o, "blue edge", (64., 45.), (78.,87.), above=1.63, n=44, m=43)
    patch(o, "jeans", (64., 119.), (78.,14.), above=2.47, n=28, m=8)
    for x in (66., 69., 137., 140.):
        strokes(o, [(x,y,fabric_height(x,y,1)+2.57) for y in np.arange(47.,131.,3.42)])
    for y in (47.2, 121.12, 130.1):
        strokes(o, [(x,y,fabric_height(x,y,1)+2.19+(1.28 if y>120 else 0.))
                    for x in np.arange(65.,141.,3.22)])
    for x in (69.,137.):
        z = fabric_height(x,126.,1)+2.48
        disc(o, "bronze", (x,126.,z+.25), 3.18, 1.7, .48, n=38)
        bead(o, "aged", (x,126.,z+1.08), 2.11, .17, n=33)
    # Folded sleeve cuff.
    arm = group(o, "Folded cuff", (191., 96., 10.1), (0., 0., 10.3))
    slab(arm, "jeans", (0., 1., 0.), (74., 163., 13.8), 13.1, 6.24)
    slab(arm, "blue edge", (0., -58., 5.86), (71., 40., 5.4), 6.61, 1.43)
    for y in (-73., -43.):
        strokes(arm, [(x, y, 8.69) for x in np.arange(-30., 33., 3.48)])
    disc(arm, "brass", (14., -57., 9.5), 6.7, 2.91, .88)
    disc(arm, "aged", (14., -57., 10.94), 4.18, .23)
    bead(arm, "brass", (14., -57., 11.06), 4.9, .33)
    # A sewn label and side seam on the near panel.
    tag = group(o, "Care label", (-105., 114., 6.8), (0., 0., -92.))
    slab(tag, "label", (0., 0., 0.), (42., 23., .52), 1.24, .17)
    typeface(tag, "RIVET", "ink", (0, 4.12, .30), 6.8, tracking=1.45, weight=.11)
    typeface(tag, "COTTON   /   M", "ink", (0, -4.91, .31), 3.51)
    for x in (-19., 19.):
        strokes(tag, [(x, y, .33) for y in np.arange(-10.,10.,2.8)], .13)
    for y in (4., 7.46):
        strokes(o, [(x,y,fabric_height(abs(x),y,-1)+.44) for x in np.arange(-185.,-81.,3.6)])


def sewing_room():
    # Thread box, spools, spare buttons and a knitting needle case.
    g = group(None, "Notions box", (620., -169., 0.), (0., 0., -8.6))
    slab(g, "tray", (0,0,4.), (153., 180., 8.), 13., 3.)
    perforate(g, "tray", (0,0,27.), rounded(0,0,153.,180.,13.),
              [rounded(0,0,140.,167.,6.5)], 46., 2.05)
    for j in (-1,1):
        slab(g, "tray", (0., j*29., 25.), (136., 5., 34.), 1., .8)
    for i, color in enumerate(("berry","khaki","hem","blue edge","aged","label")):
        group0 = group(g, "Cotton reel", (-43.+(i % 3)*43., -54.+(i//3)*54., 7.7))
        tube(group0, color, (0,0,27.), 6.3, 15.7, 42., .79)
        tube(group0, "paper", (0,0,27.), 5.38, 6.27, 54., .32)
        for z in (2.99, 51.01):
            tube(group0, "label", (0,0,z), 5.38, 18.4, 5.9, .83)
        for j in range(10):
            bead(group0, color, (0,0,9.41+3.67*j), 15.52, .37, n=36)
    for j in range(7):
        t = group(g, "Button", (-46.+(j % 4)*30., 46.+(j//4)*21., 10.))
        perforate(t, "brass" if j%2 else "ink", (0, 0, 0), ellipse(0,0,9.,9.,34),
                  [ellipse(x,y,1.1,1.1,12) for x in (-2.,2.) for y in (-2.,2.)], 2.4,.36)
        bead(t, "darksteel", (0,0,1.23), 7.6,.61)
    # Folded fabrics in an open oak cubby.
    slab(None, "tray", (740., 0, 218.), (142., 1380., 19.), 2., .92)
    for j in range(3):
        y = -366.+360.*j
        for i in range(4):
            key = ("wool", "berry", "blue edge", "khaki")[(i+j*2) % 4]
            folded = group(None, "Folded linen", (676.+5*cos(i*9), y+7*cos(i*5),
                           23.+i*44.), (0,0,2.7*sin(i*9+j)))
            slab(folded, key, (0,0,0), (152., 287., 43.), 28., 18.88)
            slab(folded, key, (-38., 1., 7.), (84., 285., 22.), 25., 10.)
            wire(folded, key, [(-79., -119., 7.), (-81., 3., 6.9), (-79., 126., 8.)], .96)


def build(c):
    DESIGN.update(c)
    paint("brass", "C19052", .31, .86, grain=.002, scale=.27)
    paint("aged", "6E4A27", .37, .82, grain=.0017, scale=.31)
    paint("jeans", (.58, .64, .75), .61, texture="denim_fabric", scale=332.,
          grain=.091, sheen=.19)
    paint("blue edge", (.86, .92, 1.04), .64, texture="denim_fabric", scale=307.,
          grain=.082, sheen=.19)
    for name, k in (("twill","192636"), ("hem","1E3245"), ("wool","D6CDB9"),
                    ("berry","722F3F"), ("label","DFD6BF"), ("khaki","977F67")):
        paint(name,k,.63, texture="fabric_pattern_07", grain=.063, scale=206., sheen=.19, tint=True)
    paint("topstitch", "CE9A58", .55, sheen=.14)
    paint("tray", (.86, .66, .56), .49, texture="plywood", scale=695., grain=.061)
    o = frame("garment")
    rails(o,c)
    mechanism(o,c)
    jacket(o,c)
    sewing_room()
