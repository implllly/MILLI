"""A small wireless charging case and its everyday home setting."""
from artkit import *


def charging_case(c):
    base = frame("case")
    # Double-dyed molded polycarbonate shell, stainless reveal and a TPU insert.
    slab(base, "smoke", (0, 0, 4.50), (44.0, 78.0, 9.00), 14.2, 3.76, n=12)
    perforate(base, "metallic", (0, 0, 16.45), rounded(0, 0, 44.28, 78.26, 14.5),
              [rounded(0, 0, 42.7, 76.7, 13.8)], .76, .22)
    cut = [rounded(-2.95, sign*17., 19.24, 22.8, 6.8) for sign in (-1, 1)]
    # The lower slab ends at z=9 to keep the wells open.
    perforate(base, "smoke", (0, 0, 13.63), rounded(0, 0, 43.8, 77.8, 13.9),
              cut, 8.9, .30)
    for side, sign in (("L", 1), ("R", -1)):
        y = sign*17.
        hole = [(-11.6, -3.02), (-9.3, -5.93), (-6.18, -8.), (.18, -8.),
                (3.3, -5.93), (5.60, -3.02), (5.60, 5.2), (4.14, 7.94),
                (2., 8.), (2., 11.34), (1.22, 12.), (-1.84, 12.), (-2.50, 11.34),
                (-2.50, 8.), (-6.18, 8.), (-9.3, 5.93), (-11.6, 3.02)]
        cut_hole = [(x, y+sign*t) for x, t in hole]
        perforate(base, "socket", (0, 0, 14.5), rounded(-3., y, 20.0, 25.2, 4.9),
                  [cut_hole], 11., .29)
        for j, x in enumerate((-3., 3.)):
            disc(base, "ink", (x-3., y, 9.0), 1.72, .12, .03, n=28)
            bead(base, "bronze", (x-3., y, 9.07), 1.23, .092, n=32)
            disc(frame(f"spring_{side}{j}"), "gold", (0, 0, -.30), .78, 2.14, .21, n=40)
        typeface(base, side, "porcelain", (-4., sign*32.5, 20.04), 4.62,
                 (0, 0, -90.), weight=.028)
    # Soft nested opening around the wells.
    perforate(base, "socket", (0, 0, 18.99), rounded(0, 0, 43.60, 77.65, 14.),
              [rounded(-3., sign*17., 20., 25.2, 4.9) for sign in (-1, 1)], 2.02, .39)
    # Small charge-state window and USB-C cutout.
    relief(base, "opal", (-22.06, 0., 10.), (.4, .81, .80))
    slab(base, "ink", (21.99, 0., 8.52), (10., 3.6, .38), 1.68, .14, (90, 0, 90))
    slab(base, "nickel", (22.26, 0., 8.52), (7., .68, .34), .27, .09, (90, 0, 90))
    for y in (-15., 15.):
        disc(base, "darksteel", (22.6, y, 20.), 1.97, 8.2, .18, (90., 0., 0))
    disc(base, "nickel", (22.6, 0., 20.), .96, 38.55, .09, (90., 0., 0))
    lid = frame("lid")
    disc(lid, "smoke", (0., 0., 0.), 1.92, 21., .21, (90., 0., 0.))
    shell = group(lid, "Lid shell", (-22.6, 0., 0.))
    slab(shell, "smoke", (0., 0., 13.03), (43.85, 77.62, 3.23), 13.8, 1.45, n=12)
    perforate(shell, "smoke", (0., 0., 6.04), rounded(0, 0, 43.86, 77.67, 13.8),
              [rounded(0, 0, 40.02, 73.8, 11.8)], 11.83, .64)
    perforate(shell, "socket", (0., 0., 7.15), rounded(0, 0, 40.09, 73.84, 11.85),
              [rounded(-3., sign*17., 30., 27.99, 12.6) for sign in (1., -1.)], 9.91, .72)
    for sign in (-1., 1.):
        slab(shell, "velvet", (-3., sign*17., 11.2), (29.2, 27.2, .52), 12., .22)
        slab(shell, "rubber", (1., sign*34.8, .71), (7.54, 1.55, 1.08), .7, .29)
    typeface(shell, "sound / air", "alloy", (0, 0, 14.67), 4.5, (0, 0, -90.), tracking=1.19)
    typeface(shell, "ASSEMBLED   02   5V", "alloy", (5, 0, 2.15), 1.32, (0, 180., 90.))


def bud(side, sign):
    o = frame("bud_"+side)
    disc(o, "pearl", (0., 0., 6.14), 7.13, 12.27, .82)
    slab(o, "pearl", (2.76, sign*7.77, 6.95), (3.48, 3.98, 8.5), 1.23, .73)
    for x in (-3., 3.):
        disc(o, "gold", (x, 0, .0), 1.53, .09, .018, n=36)
    disc(o, "pearl", (0., 0., 16.31), 9.55, 9.76, 2.7, n=92)
    disc(o, "pearl", (0., 0., 19.43), 9.24, 3.85, 1.63, n=94)
    bead(o, "metallic", (0., 0., 18.407), 9.22, .17)
    bead(o, "chrome", (0., 0., 21.11), 7.79, .129)
    disc(o, "pearl soft", (0., 0., 21.25), 7.58, .29, .133, n=96)
    name = "L" if sign > 0 else "R"
    typeface(o, name, "darksteel", (.65, 0., 21.43), 5.39, (0., 0., -90.), weight=.076)
    slab(o, "blackout", (4.77, 0., 21.42), (1.12, 5., .24), .53, .078)
    for j in range(8):
        disc(o, "darksteel", (4.77, j*.51-1.81, 21.55), .149, .021, n=10)
    disc(o, "quartz", (-4.80, 0., 21.43), .68, .186, .081, n=24)
    tip = group(o, "Acoustic port", (-9.72, 0, 15.57), (0, -83., sign*7.))
    disc(tip, "pearl", (0, 0, -.3), 3.29, 6.46, .37)
    lathe(tip, "silicone", (0., 0., 0.), [(2.5, -2.2), (4.9, -2.7), (5.5, -1.8),
          (5.61, .35), (4.81, 2.64), (3.27, 4.06), (2.33, 4.19), (2.14, 3.85)],
          n=60, edge=.28, smooth=True)
    disc(tip, "blackout", (0, 0, 3.35), 2.23, .16, .04)
    for j in range(7):
        u = .5*(j-3)
        v = sqrt(4.-u*u)
        wire(tip, "darksteel", [(u, -v, 3.49), (u, v, 3.49)], .045, soft=False)


def build(c):
    paint("pearl", "EEEDE9", .24, .08, coat=.59)
    paint("pearl soft", "D8D5CE", .31, .16, coat=.32)
    paint("smoke", "4F6061", .32, .18, grain=.003, scale=.26, coat=.22)
    paint("socket", "243032", .43, .12, grain=.0062, scale=.18)
    paint("gold", "E8BC6C", .23, .96)
    paint("silicone", "C8C7BF", .56, grain=.002, scale=.16)
    paint("metallic", "939897", .27, .86)
    paint("opal", "8EF3B1", .16, .06, coat=.43)
    charging_case(c)
    for side, sign in (("L", 1.), ("R", -1.)):
        bud(side, sign)
    nightstand(c)


def nightstand(c):
    paint("oak", (.94, .84, .74), .45, grain=.049, scale=985., texture="wood_table_001")
    paint("linen", "CAB490", .66, grain=.088, scale=260., texture="fabric_pattern_07", tint=True)
    paint("rib", "A39A83", .64, grain=.031, scale=.45)
    paint("leather", "77684C", .51, texture="leather_white", grain=.049, scale=247.)
    paint("satin", "777366", .45, .65)
    # Recessed valet tray. A key and ring rest on a suede insert.
    g = group(None, "Valet", (580., 155., 0.))
    slab(g, "oak", (0, 0, 4.), (138., 222., 8.), 22., 2.35)
    perforate(g, "oak", (0, 0, 18.5), rounded(0, 0, 138., 222., 22.),
              [rounded(0, 0, 122., 206., 14.)], 22., 2.46)
    slab(g, "leather", (0, 0, 8.64), (121., 205., 1.32), 13., .35)
    key = group(g, "Keyring", (-22., 24., 10.), (0, 0, 51.))
    bead(key, "chrome", (0, 0, 0), 15., .83)
    bead(key, "chrome", (0, 0, 1.33), 15., .82)
    perforate(key, "nickel", (27., 0., 1.), rounded(0, 0, 28., 23., 8.8),
              [ellipse(-9., 0., 3., 3.)], 2.66, .36)
    extrude(key, "nickel", [(36, -5), (43, -5), (43, -4), (69, -4), (74, 0),
            (71, 3), (67, 3), (65, 1), (61, 3), (57, .5), (53, 4), (47, 4), (46, 6), (36, 6)],
            2.75, (0, 0, 1.), .26)
    slab(key, "darksteel", (55., -2.6, 2.43), (31., .55, .07), .24)
    # Phone face-down on the wood with real lenses and several concentric trim rings.
    phone = group(None, "Phone", (521., -141., 0.), (0, 0, 7.45))
    slab(phone, "darksteel", (0., 0., 3.95), (79., 162., 7.9), 13.15, 1.44, n=12)
    slab(phone, "satin", (0., 0., 4.35), (79.20, 162.15, 6.74), 13., 1.02, n=14)
    slab(phone, "pearl soft", (0., 0., 7.9), (78.22, 161., 1.27), 12.7, .59, n=12)
    slab(phone, "pearl soft", (13., 54.5, 9.76), (45., 45., 3.95), 11.2, 1.47, n=12)
    for x, y in ((4., 45.), (4., 64.), (22., 54.5)):
        disc(phone, "metallic", (x, y, 12.5), 8.64, 2.14, .41)
        disc(phone, "blackout", (x, y, 13.55), 7.86, .77, .20)
        disc(phone, "quartz", (x, y, 13.96), 4.74, .29, .1)
        disc(phone, "ink", (x, y, 14.05), 2.75, .23)
        bead(phone, "nickel", (x, y, 13.67), 7.74, .086)
    disc(phone, "enamel", (21.7, 68., 11.77), 2.74, .29, .11)
    for y in (-13., 19., 46.):
        slab(phone, "alloy", (-40., y, 4.), (1.6, 12., 2.3), .7, .29)
    wire(None, "enamel", [(526, -220, 5), (512, -263, 3), (474, -291, 1.5),
                          (472, -360, 1.45), (570, -367, 1.45), (656, -255, 1.5),
                          (716, -317, 2.)], 1.46)
    slab(phone, "enamel", (0, -87.2, 3.68), (10.81, 13.45, 5.58), 2., 1.1)
    # Ribbed wall, fabric lampshade and bed reading.
    for j in range(-21, 22):
        slab(None, "rib", (809., j*32., 274.), (20., 30., 548.), 3., 3.)
    slab(None, "oak", (775., 0., 30.), (52., 1540., 60.), 4., 1.4)
    lamp = group(None, "Reading light", (632., -319., 0.))
    disc(lamp, "bronze", (0, 0, 9.), 75., 17.99, 3.)
    disc(lamp, "bronze", (0, 0, 149.), 6.63, 272., 1.15)
    lathe(lamp, "linen", (0, 0, 0), [(134, 174), (135.5, 174), (105.5, 356), (104., 356)])
    for z, r in ((175., 135.), (355., 105.)):
        bead(lamp, "linen", (0, 0, z), r, 1.55)
    book(None, (673., -17., 10.), (124., 190., 20.), "THE QUIET HOURS", "den", -5.)
    book(None, (674., -12., 28.), (111., 178., 16.), "A ROOM OF ONE'S OWN", "paper", 4.3, "ink")
