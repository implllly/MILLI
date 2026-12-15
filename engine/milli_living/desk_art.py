"""Home study. Print, punched paper and articulated chrome rings share the physics frames."""
from artkit import *


def palette():
    paint("cover", "315C50", .52, grain=.118, scale=1.22, pebble=True)
    paint("milled", "A5ABA9", .22, .93, anisotropy=.39, grain=.0006, scale=.23)
    paint("bail", "C4C4BF", .19, .98)
    paint("seam", "C5AE85", .46, sheen=.21)
    paint("fibre", "F2EDD9", .65, grain=.012, scale=.291)
    paint("line", "819588", .65)
    paint("sea ink", "214C43", .52)
    paint("red pencil", "A8402A", .42, coat=.23)
    paint("ochre", "CC8D34", .51)
    paint("pencil", "184043", .44, coat=.21)
    paint("birch", "D5AB75", .66, grain=.016, scale=.15)
    paint("steel blue", "305061", .48, .25, grain=.006, scale=.42)
    paint("coral", "CA714D", .59, grain=.017, scale=.238)
    paint("navy", "2B4357", .61, grain=.014, scale=.39)
    paint("khaki", "BBA375", .62, grain=.014, scale=.39)
    paint("sage", "758D76", .68, grain=.014, scale=.39)
    paint("porous", "B5A690", .61, grain=.054, scale=.36, sheen=.24)
    paint("porous2", "C3B29C", .61, grain=.026, scale=.26)
    paint("cloth spine", "373D3D", .57, texture="fabric_pattern_07", scale=209.,
          grain=.055, sheen=.15, tint=True)


def printer(o, t, x, y, z, h, k="sea ink", **kw):
    return typeface(o, t, k, (x, y, z), h, (0., 0., -90.), **kw)


def seam(o, p, size, z, r, k="seam"):
    u, v = p
    a, b = size
    wire(o, k, [(x,y,z) for x,y in rounded(u,v,a,b,r)], .135, closed=True, soft=False)
    # Embedded needle entries on the long straight sections.
    for x in np.arange(u-a*.5+r, u+a*.5-r-1, 3.98):
        for j in (-1, 1):
            slab(o, "cover", (x, v+b*.5*j, z+.08), (.79, .55, .24))


def planner(c):
    book = frame("planner")
    slab(book, "cover", (0, 0, 2.), (189., 272., 4.), 11.8, 1.45, n=10)
    for sg in (-1, 1):
        slab(book, "cover", (0, sg*74., 4.12), (186., 120., 1.72), 9.2, .53)
        seam(book, (0., sg*74.), (180., 114.), 5., 7.7)
    # Stacked refills, slightly proud nib ends and month tabs.
    colors = ("khaki", "sage", "coral", "navy")
    for i in range(9):
        slab(book, "pulp" if i % 3 == 0 else "fibre", (.15*sin(i*3), 71.8+.21*cos(i*4),
             5.23+i*.414), (151., 101., .408), 1.24, .067, n=3)
    for j in range(4):
        h = 7.1+.28*j
        x = 55.5-36.7*j
        slab(book, colors[j], (x, 124.3, h), (33.5, 11.3, .34), 2.5, .092)
        printer(book, ("JAN", "FEB", "MAR", "APR")[j], x, 125.84, h+.19, 2.4, "paper")
    slab(book, "fibre", (0., 71.73, 8.94), (151., 101., .21), 1.54, .044)
    z = 9.07
    printer(book, "WEEKLY NOTES", 64., 111., z, 6.1, align="LEFT", weight=.061)
    printer(book, "20   /   26", 63.65, 40., z, 3.14)
    slab(book, "sea ink", (58., 71.2, z), (.61, 85., .027))
    for j, label in enumerate(("MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN")):
        x = 52.-17.5*j
        printer(book, label, x, 110., z, 3.45, weight=.036)
        printer(book, f"{7+j:02}", x-5.67, 110., z, 4.3)
        for i in (0, 1):
            slab(book, "line", (x-2.16-6.46*i, 64.1, z), (.133, 70., .023))
        slab(book, "line", (x-11.53, 71.2, z), (.21, 86., .023))
    # Spine, center piano hinge and a latch lever at each end.
    slab(book, "milled", (0., 0., 4.20), (174., 26., 1.60), 8.6, .79)
    for y in (10.,):
        disc(book, "chrome", (0., y, 5.13), 1.21, 156.4, .13, (0., 90., 0.), n=28)
    slab(book, "darksteel", (0., 0., 5.035), (151., .74, .11), .28)
    for sign in (-1, 1):
        screw(book, (sign*73., 0., 5.02), 2.61, "milled", 34)
        slab(book, "nickel", (sign*83., 0., 7.3), (10.5, 12.8, 2.6), 2., .61, (0., -15*sign, 0))
    gate = frame("arches")
    for x in c["centers"]:
        # Vertical fixed end and hinged arch, exactly the same centerline as contact.
        disc(book, "chrome", (x, c["post_y"], (c["tip"]+5.)*.5),
             c["post"], c["tip"]-5., .125, n=30)
        wire(gate, "chrome", [(x, y, z) for y, z in c["arch"]], c["post"], soft=False)
        bead(book, "milled", (x, -10., 5.42), 1.69, .21, n=24)
        disc(gate, "bail", (x, 0., 0.), 2., 6.2, .2, rot=(0,90,0), n=26)


def insert(c):
    strip = frame("punched")
    k = ("khaki", "coral", "sage")[c["variant"]]
    perforate(strip, k, (0, 0, 0), rounded(0., -1., 148., 16., 1.8),
              [ellipse(x, 0., c["bore"], c["bore"], c["bore_sides"]) for x in c["centers"]], .8, .071)
    for x in c["centers"]:
        tube(strip, "pulp", (x, 0., .414), 3.35, 4.15, .07, .014, n=44)
    left = frame("leaf0")
    right = frame("leaf1")
    slab(left, k, (0., -21., 0.), (148., 42.04, .76), .18, .05)
    slab(right, k, (0., -23.5, 0.), (148., 47.04, .76), .22, .048)
    printer(left, "03", 52., -16.6, .428, 22., "fibre", tracking=.98, weight=.12)
    printer(left, "CHAPTER", 37., -16.75, .426, 3.29, "fibre", tracking=1.31)
    slab(left, "fibre", (28., -21., .419), (.27, 29., .034))
    printer(left, "FIELD NOTES", 19., -6.7, .43, 4.55, "fibre", align="LEFT")
    printer(left, "P R O J E C T S", -60., -6.8, .424, 2.90, "fibre", align="LEFT")
    printer(right, "INDEX    /    SUPPLEMENT", 63., -6.4, .423, 2.57, "fibre", align="LEFT")
    for i in range(7):
        x = 51.-7.*i
        slab(right, "fibre", (x, -22., .424), (.105, 31.85, .018))
    for i in range(4):
        x = -24.-10.*i
        slab(right, "fibre", (x, -22., .424), (.105, 31.85, .018))
    # Blued steel foldback clip folded over the outside edge, two wire handles.
    clip = group(right, "Foldback", (0., 51.-c["clip"], 0.))
    slab(clip, "steel blue", (0., .0, 6.79), (26., 12., 12.9), .66, .6)
    for sign in (-1, 1):
        x = sign*13.
        extrude(clip, "blackout", [(-4.92, 1.38), (4.92, 1.38), (3.2, 11.3), (-3.2, 11.3)],
                .15, (x, 0., .38), .075, rot=(90., 0., 90.))
        for i in (-1, 1):
            disc(clip, "steel blue", (sign*8.62, i*4.9, 12.6), .92, 6.76, .2, (0, 90, 0), n=24)
    for n in (0, 1):
        ht = 1.18+.81*n
        pts = [(-9., 4., 13.1), (-9., 7., 10.67), (-7., 9., ht+2.85),
               (-6.9, 17.9, ht), (-4.7, 22.7, ht), (0., 23.91, ht),
               (4.7, 22.7, ht), (6.9, 17.9, ht), (7., 9., ht+2.85),
               (9., 7., 10.67), (9., 4., 13.1)]
        wire(clip, "bail", pts, .63)


def pencil(parent, p, rot, k, length=148.):
    g = group(parent, "Pencil", p, rot)
    disc(g, k, (0, 0, .46*length), 3.46, .92*length, .13, n=6)
    d = .92*length
    lathe(g, "birch", (0, 0, d), [(.14, 0), (3.46, 0), (.84, 12.65), (.10, 13.06)], n=18)
    lathe(g, "ink", (0, 0, d), [(.14, 12.17), (.85, 12.17), (.19, 15.8)], n=16)
    disc(g, "bronze", (0, 0, 4.72), 3.52, 9.26, .26, n=28)
    for i in range(3):
        bead(g, "bronze", (0, 0, 1.8+1.4*i), 3.52, .24, n=22)
    disc(g, "coral", (0, 0, -2.87), 3.26, 6.42, .51, n=24)


def study(c):
    rng = np.random.default_rng(315)
    # Light work surface, cork pin board and sketch tools, all in reach of the head view.
    slab(None, "birch", (785., 22., 208.), (37., 993., 374.), 3.2, 2.)
    slab(None, "porous", (765., 22., 210.), (10., 974., 354.), 3., 1.3)
    for j, y in enumerate((318., -78., -279.)):
        g = group(None, "Work plan", (758., y, 224.+29.*sin(j)), (90, 0, -90.))
        u = group(g, "Tacked paper", rot=(0., 0., (-1.)**j*(4.+j)))
        size = (122, 138, .48) if j == 0 else (133, 172, .46)
        slab(u, "khaki" if j == 0 else "paper", (0, 0, .35), size, 2., .12)
        typeface(u, ("REMINDER", "STUDY   /   03", "CONTENTS")[j], "ink",
                 (-46., 41., .69), 9.1, align="LEFT")
        for n in range(6):
            slab(u, "line", (-8.+7*cos(n*3.), 22.-13.4*n, .72),
                 (78.+14*cos(n*3.), .7, .045))
        relief(u, ("sea ink", "bronze", "red pencil")[j], (0, 58., 2.), (4.8, 4.8, 4.5))
    # Desk organizer, several pencils and an eraser.
    cup = group(None, "Glazed pencil pot", (665., -234., 0.))
    tube(cup, "ceramic", (0, 0, 55.), 37., 41., 110., 1.14)
    for j in range(10):
        t = j*137.508
        r = 15.+rng.uniform(-4, 5)
        p = polar(r, t, 6.)
        pencil(cup, p, (0., rng.uniform(2., 12.), t),
               ("pencil", "ochre", "birch", "red pencil")[j % 4], rng.uniform(133, 188))
    tin = group(None, "Steel pencil box", (532., -131., 0.), (0., 0., -5.39))
    slab(tin, "steel blue", (0, 0, 1.6), (58., 197., 3.2), 10.9, 1.14)
    perforate(tin, "steel blue", (0, 0, 11.38), rounded(0, 0, 58., 197., 10.9),
              [rounded(0,0,54.4,193.4,9.1)], 20., .76)
    slab(tin, "porous2", (0, 0, 3.41), (53., 192., 1.5), 9., .32)
    for j, x in enumerate((-18., -9., 1.)):
        pencil(tin, (x, -74.-2*j, 7.73), (-90., 0., -.8), ("red pencil", "pencil", "ochre")[j])
    slab(tin, "fibre", (15.72, 42., 10.11), (17., 49., 11.7), 2.9, .91)
    slab(tin, "navy", (15.72, 46., 10.23), (17.3, 29., 11.93), 1., .74)
    printer(tin, "ERASER", 15.72, 46., 16.24, 4.2, "fibre")
    for j, y in enumerate((-40., -55., -81., -49.)):
        loop = group(tin, "Paper clip", (15., y, 5.+j*.9), (0, 0, -12+j*7.))
        wire(loop, "milled", [(-1.65, -6., 0.), (-1.65, 5., 0.), (1., 7.4, 0.),
             (2.46, 5., 0.), (2.46,-10.,0.), (-1.,-13.,0.),(-4.48,-10.,0.),
             (-4.48,9.,0.), (0.,13.,0.), (4.65,9.,0.),(4.71,-7.91,0.)], .43)
    book(None, (618., 186., 12.), (172., 236., 24.), "THE ART OF TYPE", "cloth spine", 3.)
    book(None, (619., 189., 35.), (159., 216., 22.), "PAPER AND INK", "coral", -2.7)
    # Bent reading glasses.
    g = group(None, "Reading glasses", (618., 194., 48.5), (0., 0., -12.))
    for sign in (-1., 1.):
        bead(g, "bronze", (0, sign*32., 6.6), 25., 1.26, (0, 3., 0.))
        disc(g, "glass", (0, sign*32., 6.33), 24., 1.32, .31, (0., 3., 0.))
        wire(g, "bronze", [(0., sign*57., 6.), (1., sign*63., 4.), (11., sign*58., 1.),
             (19., -sign*36., 1.), (27., -sign*55., 1.)], 1.18)
    wire(g, "bronze", [(3., -8., 6.), (7., 0., 7.4), (3., 8., 6.)], 1.17)


def build(c):
    palette()
    study(c)
    planner(c)
    insert(c)
