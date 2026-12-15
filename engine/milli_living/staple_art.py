"""Desk stapler and letter-writing supplies on a ruled cutting mat."""
from artkit import *


def staple_strip(o, p=(0, 0, 0)):
    u = group(o, "24/6 staple strip", p)
    # Fifty-six individual bent wires. The rack moves as one bonded body.
    for i in range(56):
        y = (i-27.5)*.6
        prof = [(-6.41,.16), (-6.17,0.), (-5.85,.21), (-5.85,5.78), (-5.73,5.86),
                (5.73,5.86), (5.85,5.78), (5.85,.21), (6.17,0.), (6.41,.16),
                (6.41,6.03), (6.30,6.29), (6.05,6.42), (-6.05,6.42),
                (-6.30,6.29), (-6.41,6.03)]
        extrude(u, "wire steel", prof, .581, (0, y, 0), .063, (90., 0., 0.))


def machine(c):
    o = frame("stapler")
    slab(o, "rubber", (0., 0., 2.89), (34., 140., 2.78), 11., .78, n=10)
    slab(o, "bordeaux", (0., 0., 6.84), (36., 142., 7.31), 12.4, 2.1, n=12)
    plate = group(o, "Clincher", (0, -52., 10.48))
    slab(plate, "milled steel", (0., 0., .32), (24., 22., .84), 3.1, .26)
    for sign in (-1, 1):
        for y in (3.6, -3.6):
            slab(plate, "darksteel", (4.83*sign, y, .76), (6.76, 1.14, .1),
                 .52, .037, (0, 0, sign*5.6))
    screw(plate, (0., 0., .79), 1.86, "nickel", 0.)
    slab(o, "blackout", (0., 54., 16.87), (30., 25., 16.9), 6.1, 1.45)
    for sign in (-1, 1):
        g = group(o, "Pivot bracket", (13.4*sign, 54., 21.))
        slab(g, "anodized", (0., 0., 0.), (20.6, 23.4, 3.62), 5.2, .67, (0., 90., 0.))
        disc(g, "chrome", (2.26*sign, 1., 7.8), 4.05, 2.36, .36, (0., 90., 0.))
        disc(g, "darksteel", (3.43*sign, 1., 7.8), 2.14, .5, .2, (0., 90., 0.))
    # Bent sheet-metal channel with separate center guide and front fence.
    slab(o, "darksteel", (0., -1., 18.13), (18.5, 109., 2.28), .9, .23)
    slab(o, "milled steel", (0., -1., 20.02), (18.5, 109., 1.96), .9, .25)
    slab(o, "milled steel", (0., -51., 24.3), (18.5, 2., 6.6), .34, .16)
    slab(o, "milled steel", (0., -6., 23.6), (10.67, 87.5, 5.19), .7, .27)
    for sign in (-1, 1):
        slab(o, "nickel", (sign*7.95, -6., 23.04), (2., 90., 4.08), .34, .2)
        slab(o, "darksteel", (sign*4.8, -5., 26.19), (.13, 77., .027), .051)
    for y in (-42., -31., 27.):
        disc(o, "darksteel", (0., y, 26.2), 1.12, .035, n=28)
    # Small shoe and sliding feed bar.
    slide = frame("follower")
    slab(slide, "blackout", (0., 0., 5.94), (13., 6., 1.38), .62, .26)
    for sign in (-1, 1):
        slab(slide, "anodized", (sign*6.05, 0., 2.81), (1.03, 6., 5.2), .31, .18)
    slab(slide, "red", (0., 0., 6.7), (9.46, 4.54, .51), .34, .09)
    for j in range(4):
        slab(slide, "ink", (0., j-.5*3., 6.98), (8.91, .27, .085), .13, .026)
    cover = frame("cover")
    slab(cover, "bordeaux", (0, -54., 7.33), (29.8, 116., 14.14), 10.7, 3.8, n=12)
    slab(cover, "abs", (0, -54., .86), (25.3, 110., 1.87), 6.7, .62)
    slab(cover, "milled steel", (0, -54., .35), (17.8, 102., 1.6), 1.44, .23)
    for sign in (-1, 1):
        slab(cover, "darksteel", (sign*6.33, -54., -.54), (1.78, 87., .36), .86, .098)
    for y in (-86., -22.):
        disc(cover, "ink", (0., y, -.48), 2.8, .18, n=36)
        screw(cover, (0., y, -.61), 1.41, "alloy", 18., (180., 0., 0.))
    slab(cover, "anodized", (0., -108., .19), (14.06, 2.56, 1.1), 1.22, .16)
    slab(cover, "blackout", (0., -31., 14.37), (10., 30., .34), 1.68, .085)
    typeface(cover, "A R C    24", "nickel", (0, -31., 14.62), 3.52, (0, 0, -90.))
    staple_strip(frame("staples"))


def cutting_mat():
    g = group(None, "Self-healing cutting mat", (385., 5., 0.))
    slab(g, "cutting", (0., 0., .75), (324., 436., 1.5), 5., .48)
    for i in range(-15, 16):
        slab(g, "grid", (10.*i, 0., 1.512), (.25 if i % 5 == 0 else .108, 400., .013))
        if i % 2 == 0:
            for sign in (-1, 1):
                typeface(g, f"{i+15}", "scale", (10.*i, sign*206., 1.525), 3.39, (0., 0., -90.))
    for j in range(-20, 21):
        slab(g, "grid", (0., 10.*j, 1.521), (300., .25 if j % 5 == 0 else .11, .016))
        if j % 2 == 0:
            typeface(g, str(20-j), "scale", (-155., 10.*j, 1.54), 3.37, (0., 0., -90.))
    for sign in (-1, 1):
        wire(g, "grid", [(-150., -200.*sign, 1.516), (150., 100.*sign, 1.516)], .065)
    typeface(g, "CUTTING MAT     /     10 mm     A3", "scale",
             (155., 130., 1.53), 4.45, (0., 0., -90.), tracking=1.05)
    rng = np.random.default_rng(814)
    for _ in range(57):
        x, y = rng.uniform(-118., 118.), rng.uniform(-140., 140.)
        wire(g, "cut", [(x, y, 1.508), (x+rng.uniform(-32, 32), y+rng.uniform(8, 64), 1.508)], .032)


def office(c):
    pack = group(None, "Sleeve of refills", (491., -91., 1.5), (0., 0., 10.31))
    slab(pack, "pulp", (0., -5., 1.17), (68., 108., 2.32), 1.35, .48)
    for sign in (-1., 1.):
        slab(pack, "pulp", (sign*33.7, -5., 6.1), (.75, 108., 12.2), .29, .19)
    slab(pack, "pulp", (0, -58.6, 6.1), (68., .8, 12.2), .24, .15)
    for j in range(4):
        y = -39.
        g = group(pack, "Bonded staples", (-23.1+15.39*j, y, 5.85))
        slab(g, "wire steel", (0., 0., -.47), (12.82, 33.6, 6.08), .14, .19)
        for i in range(56):
            slab(g, "nickel", (0., (i-27.5)*.6, 2.66), (12.8,.53,.44), .13, .086, n=2)
    slab(pack, "carton", (0., 15.4, 7.5), (69., 87.2, 15.), 1.4, .45)
    slab(pack, "paper", (0., 26.42, 15.02), (69., 65., .13), .56, .031)
    typeface(pack, "24/6", "ink", (3., 27., 15.155), 19., (0, 0, -90.), weight=.31)
    typeface(pack, "OFFICE STAPLES", "ink", (22., 26.7, 15.161), 4.72, (0., 0., -90.))
    typeface(pack, "GALVANIZED", "ink", (-13., 27., 15.16), 4.25, (0., 0., -90.))
    typeface(pack, "1000 PCS", "enamel", (-1., -17., 15.16), 6.58)
    for j in range(17):
        slab(pack, "ink", (-25., 46.2-j*1.06, 15.18), (9., .73 if j % 3 else .25, .06))
    tape = group(None, "Tape dispenser", (573., 176., 0.), (0., 0., -6.3))
    slab(tape, "navy ink", (0., 0., 12.), (64., 137., 24.), 15., 3.29)
    for sg in (-1, 1):
        slab(tape, "navy ink", (sg*26., 25., 29.), (10., 78., 52.), 3.1, 2.9)
    tube(tape, "paper", (0., 21., 45.3), 11., 13., 21., .38, (0., 90., 0.))
    tube(tape, "tape", (0., 21., 45.3), 13., 29., 19., .45, (0., 90., 0.))
    disc(tape, "darksteel", (0., 21., 45.3), 7., 58., .71, (0., 90., 0.))
    slab(tape, "navy ink", (0., -54., 30.), (35., 12., 29.), 4., 1.6)
    slab(tape, "chrome", (0., -60., 42.), (31., .87, 10.3), .21, .16)
    tray = group(None, "Post tray", (678., -32., 0.), (0, 0, 13.75))
    slab(tray, "pulp", (0, 0, 7.54), (159., 226., 15.), 1.77, .6)
    for i in range(11):
        slab(tray, "paper" if i % 2 else "kraft", (.28*sin(i*3), 1.6*cos(i), 16.+i*1.8),
             (145., 215., 1.65), 1., .16, (0., 0., .66*sin(i*8)))
    wire(tray, "pulp", [(69., -103., 35.02), (-22., 0., 35.02), (69., 103., 35.02)], .21, soft=False)
    disc(tray, "bordeaux", (-21., 0., 36.2), 14.2, 2.25, .91)
    bead(tray, "bordeaux", (-21., 0., 37.5), 11.5, 1.07)
    typeface(tray, "M", "bronze", (-21., 0., 37.78), 14., (0., 0., -90.))
    # Archive shelf along the rear wall.
    slab(None, "maple", (741., 30., 201.), (178., 1220., 23.), 4., 1.85)
    for i in range(11):
        x, y = 746., -247.+i*46.
        t = ("pulp","linen paper","navy ink","kraft")[i % 4]
        slab(None, t, (x, y, 328.), (166., 44., 231.), 2.4, 1.35)
        slab(None, "paper", (662.8, y, 349.), (.59, 33.5, 81.4))
        typeface(None, f"{i+1:02}", "ink", (662.35, y, 331.), 11.3, (90.,0.,-90.))
        for h in (352., 371.):
            slab(None, "pulp", (662.35, y, h), (.29, 25., .89))
        disc(None, "nickel", (662.7, y, 252.), 9.51, .75, .21, (0., 90., 0.))
        disc(None, "blackout", (662.1, y, 252.), 7.1, .76, .18, (0., 90., 0.))


def build(c):
    paint("cutting", "325654", .67, grain=.014, scale=.18)
    paint("grid", "718D81", .64)
    paint("scale", "9BAD95", .64)
    paint("cut", "466D60", .70)
    paint("bordeaux", ("562830", "932B22", "863529")[c["variant"]], .30, .23,
          grain=.004, scale=.19, coat=.49)
    paint("milled steel", "C6C9CE", .27, .84, grain=.00047, scale=.155)
    paint("wire steel", "B4B6BA", .26, .92, grain=.00026, scale=.19, anisotropy=.49)
    paint("carton", "B13C23", .52, grain=.022, scale=.34)
    paint("navy ink", "303841", .44, grain=.011, scale=.29)
    paint("kraft", "CFAB78", .67, grain=.025, scale=.31)
    paint("linen paper", "ADA585", .62, grain=.024, scale=.41)
    paint("tape", "D5BE7C", .36, glass=.48)
    cutting_mat()
    machine(c)
    office(c)
