"""Compact top loader with a removable fine-screen cassette. Units are mm."""
from artkit import *


def finishes(variant):
    paint("ABS white", "E8E9E6", .31, grain=.006, scale=.29, coat=.27)
    paint("door", "D0D9DB", .22, .3, coat=.65)
    paint("light grey", "AFB7B4", .38, grain=.009, scale=.28)
    paint("plate", "D2D7D7", .33, .12, grain=.003, scale=.26)
    paint("soap", ("438B87", "475F78", "32889B")[variant], .23, coat=.4)
    paint("milky", "EFF0EA", .33, grain=.004, scale=.14, coat=.16)
    paint("tint", "31484A", .083, .18, glass=.42, coat=.63)
    paint("printed", "535B5D", .38)
    paint("fog", "B8C1C1", .35)
    paint("detergent", "499A92", .38)
    paint("lint", "BEC3B6", .48, grain=.016, scale=.067, sheen=.37)
    paint("cotton", ("7A929B", "B0987C", "849480")[variant], .67, grain=.134,
          scale=300., texture="fabric_pattern_07", tint=True, sheen=.25)
    paint("bath", "E9E4D5", .71, grain=.18, scale=300.,
          texture="fabric_pattern_07", tint=True, sheen=.4)
    paint("quarry", "D9D5CC", .36, grain=.016, scale=1.2, pebble=True)
    paint("biscuit", "BAC6C9", .17, grain=.096, scale=17., coat=.56)
    paint("glaze", "D3DBD9", .15, grain=.19, scale=24., coat=.53)


def cartridge():
    f = frame("filter")
    for s in (-1, 1):
        slab(f, "ABS white", (17.9*s, 0., 4.41), (3.74, 86., 8.82), 1.18, .42)
        slab(f, "ABS white", (0., 41.49*s, 4.41), (34., 3.02, 8.82), .61, .42)
        slab(f, "ABS white", (12.5*s, -46., 3.51), (6.55, 7.78, 2.91), .65, .39)
        slab(f, "ABS white", (12.5*s, -42.93, 5.1), (6.55, 1.47, 3.56), .39, .29)
        slab(f, "light grey", (14.*s, 0., 4.), (4.8, 81., 2.), .49, .39)
    # Real crossed filaments above the inner tray. The contact model uses the
    # grate envelope, not thousands of stiff, sub-millimetre collision rods.
    slab(f, "printed", (0, 0, 2.9), (30, 80., .67), 2., .3)
    for i in range(-28, 29):
        x = i*.531
        wire(f, "lint", [(x, -40., 4.57), (x, 40., 4.57)], .10, segments=2)
    for i in range(-70, 71):
        y = i*.568
        wire(f, "milky", [(-15.1, y, 4.62), (15.1, y, 4.62)], .074, segments=2)
    holes = [rounded(x, s*(10.8+i*4.61), 13.74, 3.11, 1.50, 6)
             for x in (-7.77,7.77) for s in (-1.,1.) for i in range(7)]
    perforate(f, "ABS white", (0., 0., 6.03), rounded(0, 0, 32.9, 80.6, 1.21), holes, 1.18, .2)
    slab(f, "ABS white", (0, 0, 8.14), (34., 14., 3.21), 1.22, .52)
    slab(f, "ABS white", (0, 0, 11.), (25., 11.8, 4.5), 1.65, .94)
    slab(f, "soap", (0, 0, 15.52), (24.98, 11.78, 8.73), 1.53, .8)
    for j in range(3):
        for s in (-1, 1):
            slab(f, "soap", (0, s*5.87, 13.5+j*1.91), (20.83, .185, .42), .085, .065)
    typeface(f, "FILTER", "milky", (0., 0., 19.914), 4.2, (0., 0., 180))
    slab(f, "ABS white", (0., 43.99, 7.01), (14.4, 3.14, 3.7), .39, .28)


def receiver(o, c):
    slab(o, "fog", (0., 1., -2.81), (47., 120., 5.62), 2., .35)
    for x in c["hooks"]:
        slab(o, "plate", (x, -50.8, 3.17), (9.5, 1.45, 6.34), .29, .16)
        for s in (-1, 1):
            slab(o, "plate", (x+4.54*s, -47.3, 3.17), (1.42, 6.15, 6.34), .28, .15)
        slab(o, "ABS white", (x, -47.3, 8.02), (9.5, 6.15, 3.36), .53, .29)
    for s in (-1, 1):
        slab(o, "plate", (20.88*s, 1., 3.62), (1.12, 84., 7.24), .28, .21)
        if s > 0:
            for x in (-12., 12.):
                screw(o, (x, 48.9, .3), 1.73, angle=24.+x)
    latch = frame("latch")
    disc(latch, "soap", (0., 0., 0.), 1.66, 15.8, .12, (0., 90, 0.), n=48)
    slab(latch, "soap", (0., 2.86, -.93), (15.8, 4.26, 4.8), .82, .34)
    for j in range(3):
        slab(latch, "soap", (0., 1.67+j, 1.44), (12., .37, .46), .14, .083)
    for x in (-6., 6.):
        disc(latch, "nickel", (x, 2.74, -5.4), .79, 5., .23)
    for i in range(2):
        y = 60.+i*1.73
        wire(o, "printed", [(-2., y, 9.54), (0., y+1., 9.54), (2., y, 9.54)], .17)
    for x in (-12.5, 12.5):
        wire(o, "printed", [(x-1.6, -55., 9.55), (x, -53.56, 9.55),
                            (x+1.6, -55., 9.55)], .16)


def drum(o, c):
    # Draw the inner face of the steel basket as a single perforated shell.
    X, Y, R = c["tub"]
    a = group(o, "Spin basket", (X, Y, 0.))
    lathe(a, "ABS white", (0.,0.,0.), [(R-2., 3.), (R+2., 3.), (R+5.,8.7),
          (R+4.,10.), (R+2.,11.5), (R,11.5), (R-1.5,10.)], .43, n=152)
    tube(a, "darksteel", (0.,0.,-44.), R, R+1., 105.)
    tube(a, "nickel", (0., 0., -1.4), R-4.2, R, 7.6, .9, n=152)
    tube(a, "nickel", (0., 0., -85.), R-7.6, R, 12., 1.8, n=152)
    disc(a, "alloy", (0,0,-92.), R, 3., 1.8, n=152)
    pts, faces = [], []
    for j in range(7):
        for i in range(85):
            center = (i+.5*(j%2))*2.*pi/85.
            t0 = len(pts)
            z = -10.4-10.73*j
            for r, dx, dz in ((R-2.6,5.75,5.4),(R-2.46,3.05,3.05),
                              (R-2.24,1.67,1.67),(R-.59,1.12,1.12)):
                for k in range(12):
                    ang = pi*(k+.5)/6.
                    x, y = cos(ang), sin(ang)
                    factor = 1./max(abs(x), abs(y)) if dx > 5. else 1.
                    theta = center+dx*x*factor/(R-2.6)
                    pts.append((r*cos(theta), r*sin(theta), z+dz*y*factor))
            for n in range(3):
                u = t0+12*n
                for k in range(12):
                    p, q = u+k, u+(k+1)%12
                    faces.append((p, p+12, q+12, q))
    mesh(a, "nickel", pts, faces, smooth=32.)
    for i in range(3):
        b = group(a, "Paddle", (0, 0, -76.), (0, 0, 43.+i*120.))
        slab(b, "alloy", (75,0,0), (121, 37, 19), 18., 7.)
        for dy in (-7., 7.):
            for k in range(7):
                disc(b, "darksteel", (38.+k*13.,dy,9.47), 1.97,.13, n=18)
    disc(a, "plate", (0, 0, -78.), 35., 26., 9.)
    tube(a, "chrome", (0, 0, -65.), 14., 16., 1.78, .67)


def controls(o):
    # The legends read from the front edge of the washer, facing positive X.
    face = (0., 0., -90.)
    slab(o, "tint", (0., 178., 9.71), (61., 180., 1.35), 10., .51)
    slab(o, "quartz", (4., 201., 10.44), (31., 115., .32), 3., .11)
    for i, txt in enumerate(("Quick", "Cotton", "Wool", "Sport", "Rinse")):
        y = 246.-i*22.4
        typeface(o, txt, "light grey", (11., y, 10.65), 4.12, face)
        disc(o, "fog", (4., y, 10.62), 1.16, .1, n=22)
    for i, txt in enumerate(("TEMP", "SPIN", "DELAY")):
        y = 238.-i*38.
        typeface(o, txt, "plate", (-20., y, 10.46), 3.97, face)
        slab(o, "printed", (-11., y, 10.62), (5., 16., .41), 2.3, .18)
    tube(o, "chrome", (1., 117., 12.47), 16., 18.55, 6.22, .83)
    disc(o, "nickel", (1., 117., 13.14), 16.21, 8.13, 1.27)
    disc(o, "door", (1., 117., 17.2), 14.6, .84, .28)
    wire(o, "printed", [(11., 117.,17.7), (14.,117.,17.7)], .68)
    # Screen-printed maintenance label and power button.
    disc(o, "fog", (0.,-76.,9.7), 12.28, .59,.28)
    disc(o, "ABS white", (0.,-76.,10.05), 11.06,.66,.26)
    bead(o, "printed", (0.,-76.,10.44), 4.42, .34, sweep=(31.,329.))
    wire(o, "printed", [(1.,-76.,10.51),(5.,-76.,10.51)], .37)
    typeface(o, "LINT FILTER", "printed", (-32.4, 0., 9.54), 4.78, face)
    typeface(o, "Clean after use", "printed", (-38.1, 0., 9.54), 3.44, face)
    typeface(o, "4.0  kg", "printed", (234., -77., 9.54), 8.48, face)
    typeface(o, "WASH   +   SPIN", "printed", (224., -77., 9.54), 4.1, face)


def washer(c):
    o = frame("washer")
    slab(o, "door", (178.,99.,-351.), (472.,392.,518.), 34., 3.)
    aperture = [ellipse(*c["tub"][:2], 153., 153., 190)]
    perforate(o, "door", (0.,0.,-52.5), rounded(178.,99.,472.,392.,34.), aperture, 80., .89)
    perforate(o, "printed", (0.,0.,-12.7), rounded(178.,99.,474.,395.,34.), aperture, 2.41, .25)
    panel = rounded(178., 99., 475.,396.,35., n=21)
    holes = [rounded(0., 1.75, 42.4,106.50,1.7), ellipse(*c["tub"][:2], 153., 153., 190)]
    perforate(o, "ABS white", (0.,0.,-1.25), panel, holes, 21.5, .93)
    drum(o, c)
    receiver(o, c)
    controls(o)
    for y in (-33., 229.):
        slab(o, "door", (395., y, 13.4), (26., 31., 19.), 4., 3.)
        disc(o, "chrome", (400., y, 18.), 5., 40., 1., (90., 0, 0))
    lid = group(o, "Lid", (409., 96., 187.), (0., -90., 0.))
    perforate(lid, "plate", (0., 0., 0.), rounded(0,0,355,341,22.), [
        rounded(0,0,306,283,43.)], 22., 4.8)
    slab(lid, "tint", (0,0,0), (320,309,9), 39.,3.8)
    slab(lid, "printed", (164., 0., 11.4), (19., 116., 3.), 7., 1.31)
    slab(o, "fog", (221., 271., 10.01), (146., 35., 2.), 5., .57)
    slab(o, "plate", (221., 271., 11.01), (142., 32., 4.45), 4.5, 1.)
    slab(o, "printed", (169., 271., 13.32), (16., 24., 1.), 4.99, .26)
    typeface(o, "DETERGENT", "printed", (228., 271., 13.3), 5., (0., 0., -90.))


def folded(p, angle, width, length, h, k):
    o = group(None, "Terry", p, (0., 0., np.degrees(angle)))
    # Low-amplitude puckering with a woven, doubled-over selvedge.
    if h > 10.:
        # Offset double folds and a round spine, leaving a narrow contact shadow.
        for j in range(2):
            slab(o, k, ((j-.5)*3., (j-.5)*6., (.25+.47*j)*h),
                 (width-2., length-1., .51*h), 12., .24*h)
        wire(o, k, [(width/2-11., y, h*.49+1.9*sin(.042*y)) for y in
                    np.arange(-length/2+13., length/2-10., 7.)], .45*h)
    else:
        slab(o, k, (0., 0., .42*h), (width, length, .84*h), 6., min(.4*h,4.7))
    v, f = [], []
    for j in range(61):
        for i in range(56):
            x, y = (i/55.-.5)*width, (j/60.-.5)*length
            z = h+min(h*.11,1.1)*(.34*sin(x*.11+y*.03)+.28*sin(.19*y+.06*x)+
                                  .29*cos(.38*y-.06*x)+.38*sin(x*.21+y*.22))
            v.append((x, y, z))
            if i*j:
                a = len(v)-1
                f.append((a-57, a-56, a, a-1))
    ob = mesh(o, k, v, f, smooth=True)
    solid = ob.modifiers.new("Fold", "SOLIDIFY")
    solid.thickness = min(.52*h, 3.4)*.001
    for s in (-1., 1.):
        for j in (5., 18.,21.):
            wire(o, k, [(x, (length/2-j)*s, h+.16+.1*sin(x*.26)) for x in
                        np.arange(-width/2+1., width/2, 4.)], .39)
        for i in range(2):
            wire(o, k, [((width/2-1.2-i*2.6)*s, y, h+.13+.18*sin(y*.17)) for y in
                        np.arange(-length/2+1., length/2, 3.)], .34)


def nook():
    slab(None, "quarry", (428., -354., -15.), (850., 598., 30.), 5., 2.)
    slab(None, "quarry", (74., 177.6, -15.), (398., 464.8, 30.), 6., 2.)
    slab(None, "light grey", (399., 0., -738.), (1600., 1700., 44.), edge=1.)
    slab(None, "fog", (424., -367., -365.), (825., 612., 694.), 12., 2.)
    slab(None, "room", (294., 590., -354.), (1380., 363., 697.), 5., 1.3)
    for j in range(-1, 7):
        for i in range(-4, 5):
            slab(None, "biscuit" if (j*7+i)%6 else "glaze",
                 (815., 219.*i+108.*(j%2), 101.*j+46.), (13., 216., 98.), 2., 2.4)
    folded((373., -184., 0.), .03, 237., 256., 2.25, "cotton")
    for j, k in enumerate(("bath", "cotton", "bath")):
        folded((676.+j*4., -341.+2.*j, 34.*j), .11-j*.021, 247., 231., 34., k)
    o = group(None, "Wash", (555.,-128.,0.))
    lathe(o, "milky", (0.,0.,0.), [
        (1.,2.), (34.,2.), (38.,.3), (41.,.3), (44.,3.1), (45.,8.), (45.,111.),
        (44.,117.), (41.,122.), (30.,128.), (21.,130.), (20.,133.), (20.,142.),
        (1.,142.)], .57)
    tube(o, "detergent", (0.,0.,74.), 44.88, 45.1, 66., n=111, sweep=(113., 245.))
    for text, height, size in [("PURE", 84., 14.5), ("soft wash", 70., 5.45),
                               ("600 mL", 47., 4.25)]:
        for i, ch in enumerate(text):
            a = 180.+(i-(len(text)-1)/2.)*size*.74
            if ch.strip():
                typeface(o, ch, "milky", polar(45.24, a, height), size,
                         (90., 0., a+90.), weight=.01)
    tube(o, "soap", (0., 0., 139.), 18., 25., 7., 1.36)
    disc(o, "soap", (0.,0.,155.6), 24., 25., 2.)
    ribbing(o, "soap", (0.,0.,151.), 24.1, 10., .46, count=91)


def build(c):
    finishes(c["variant"])
    nook()
    washer(c)
    cartridge()
