"""Interchangeable lens and compact rangefinder-style camera on a photographer's desk."""
from artkit import *


def optical_glass(parent, radius, z, key="optic"):
    # Aspherical surface with actual curvature to catch the window.
    n = 128
    verts, faces = [(0., 0., z)], []
    for t in range(1, 25):
        u = t/24
        for j in range(n):
            verts.append(polar(radius*u, j*360/n, z-1.92*u*u))
            a, b = (t-1)*n+1+j, (t-1)*n+1+(j+1) % n
            faces.append((0, a, b) if t == 1 else (a-n, a, b, b-n))
    for j in range(n):
        verts.append(polar(radius, j*360/n, z-2.68))
        a, b = 24*n+1+j, 24*n+1+(j+1) % n
        faces.append((a-n, a, b, b-n))
    faces.append(tuple(reversed(range(24*n+1, 25*n+1))))
    mesh(parent, key, verts, faces, smooth=33.)


def barrel(c):
    o = frame("lens")
    # Retaining flanges, behind the focus ring.
    tube(o, "anodized", (0, 0, -3.5), 13.1, 18.5, 7.4, .13)
    for a, w in c["lugs"]:
        tube(o, "nickel", (0, 0, -3.89), 18.36, 20.92, 2.02, .105, n=16,
             sweep=(a-w*.5, a+w*.5))
    k = c["pin"]-c["stop"]
    tube(o, "nickel", (0, 0, 1.4), 18.2, 25.3, 2.8, .08, n=134,
         sweep=(k+c["notch"], k+360.-c["notch"]))
    disc(o, "blackout", (0, 0, 4.95), 26.2, 4.3, .3)
    tube(o, "alloy", (0, 0, 5.65), 25., 26.3, 1.22, .1)
    disc(o, "anodized", (0, 0, 10.), 28.05, 6., .37, n=128)
    tube(o, "chrome", (0, 0, 7.45), 27., 28.19, .47, .06)
    disc(o, "blackout", (0, 0, 22.6), 27.56, 20.2, .18)
    ribbing(o, "rubber", (0, 0, 23.5), 28.4, 15.7, .57, 138)
    for h in (15.35, 31.47):
        bead(o, "abs", (0, 0, h), 27.93, .32)
    tube(o, "anodized", (0, 0, 33.65), 25., 28.31, 3.68, .2)
    for i in range(47):
        a = 90.-i*6.
        if i % 3 == 0:
            typeface(o, str((i//3+1)*2), "enamel", polar(28.375, a, 33.72), 2.7, (90, 0, a+90))
        else:
            slab(o, "enamel", polar(28.35, a, 33.82), (.06, .11, 1.63), rot=(0, 0, a))
    tube(o, "blackout", (0, 0, 39.), 22.7, 27.5, 7.3, .22)
    tube(o, "anodized", (0, 0, 43.47), 22.79, 27.55, 3., .2, n=144)
    for i in range(6):
        bead(o, "darksteel", (0, 0, 44.6-i*.45), 22.72, .122, n=96)
    bead(o, "darksteel", (0, 0, 44.92), 27.1, .14)
    arc_text(o, "ASPHERICAL   28mm   1:2.8", "enamel", 25.1, 91, 45.03, 3.19, 4.78)
    arc_text(o, "MIL  /      MC    Ø49", "enamel", 25.1, 268, 45.03, 2.89, 4.53)
    for a in (5., 185.):
        disc(o, "enamel", polar(25., a, 45.035), .52, .045, n=16)
    tube(o, "anodized", (0, 0, 40.48), 15.9, 24.3, 2.09, .13)
    for i in range(8):
        r = 16.38+i*.80
        bead(o, "blackout", (0, 0, 41.535), r, .167, n=80)
    tube(o, "darksteel", (0, 0, 40.35), 15.58, 16.29, 1.89, .2)
    for i in range(9):
        g = group(o, "Diaphragm", rot=(0, 0, 40*i))
        extrude(g, "iris", [(4., -1.32), (12., -10.), (17.1, 0.), (14., 10.), (4., 1.6)],
                .22, (0, 0, 34.5+.032*i))
    disc(o, "blackout", (0, 0, 31.5), 23., 2.)
    optical_glass(o, 15.89, 40.07)
    bead(o, "coated", (0, 0, 39.1), 14.90, .21)
    # Registration pip is visible from the side and from above.
    disc(o, "red", polar(28.08, -90, 10.), 1.18, .56, .065, (90, 0, 0), n=38)
    disc(o, "red", polar(25., -90, 45.065), .71, .12, .04, n=24)


def mount(o, c):
    disc(o, "blackout", (0, 0, -9.1), 21.5, 1.2)
    slab(o, "darksteel", (0, 0, -8.41), (28., 18.8, .24), 1.1, .07)
    slab(o, "sensor", (0, 0, -8.19), (24., 15.8, .28), .52, .06)
    slab(o, "glass", (0, 0, -7.96), (24.58, 16.08, .19), .45, .042)
    tube(o, "anodized", (0, 0, -6.), 20.8, 29.15, 7., .36, n=124)
    bead(o, "darksteel", (0, 0, -3.14), 28.74, .41)
    tube(o, "darksteel", (0, 0, -.84), 26.94, 27.55, 1.61, .14)
    tube(o, "nickel", (0, 0, -1.24), 21.5, 27., 2.48, .16, n=144)
    for i, (a, width) in enumerate(c["lugs"]):
        b, w = c["lugs"][(i+1) % 3]
        if b < a:
            b += 360.
        tube(o, "nickel", (0, 0, -1.2), 19.05, 21.64, 2.40, .091, n=26,
             sweep=(a+width/2+4.25, b-w/2-4.25))
        stop = a+width*.5+c["stop"]+.9
        tube(o, "darksteel", (0, 0, -3.88), 19.3, 21.6, 3.04, .046, n=4, sweep=(stop, stop+4.))
    for r in (22.25, 26.24):
        bead(o, "darksteel", (0, 0, .009), r, .039, n=124)
    for a in (-127, -23, 49, 123, 173):
        screw(o, polar(24.4, a, -.06), 1.46, "alloy", angle=a*3)
    bead(o, "blackout", polar(c["radius"], c["pin"], .018), 1.14, .12, n=28)
    disc(frame("pin"), "nickel", (0, 0, .12), .91, 2.08, .17, n=40)
    for j in range(9):
        a = 219.+j*6.
        disc(o, "bronze", polar(19.95, a, -6.42), .67, 1.05, .19, n=22)
    disc(o, "red", (0, -27.93, -2.40), .92, .26, .078, n=28)
    disc(o, "red", (0., -24.27, .058), 1.01, .14, .045, n=32)
    arc_text(o, "MC MOUNT", "ink", 24.2, 89., .042, 1.55, 2.6)
    disc(o, "enamel", polar(28.05, -90+c["stop"], -2.40), .74, .26, .078, n=28)


def camera(c):
    o = frame("camera")
    slab(o, "velvet", (6., 0, -45.18), (132., 77., 1.64), 7., .7)
    slab(o, "blackout", (6., 0., -28.4), (123.4, 70.6, 31.96), 7., 1.9)
    slab(o, "anodized", (6., 0., -25.2), (124., 71., 30.), 6.3, 1.8)
    slab(o, "nappa", (6., -4.6, -19.6), (124.42, 53.4, 20.3), 6.3, .89)
    # Side decoration, exposure selector and raised model badge.
    slab(o, "ink", (52., 12.35, -9.04), (13.8, 7.1, .82), 1.25, .14)
    slab(o, "nickel", (52., 12.35, -8.60), (12.9, 6.4, .38), .89, .07)
    slab(o, "lacquer", (52., 12.35, -8.37), (12.07, 5.56, .23), .56, .04)
    disc(o, "alloy", (52., -17.6, -8.82), 6.04, 1.83, .30)
    disc(o, "anodized", (52., -17.6, -7.75), 5.31, 1.13, .30)
    slab(o, "ink", (52., -16.04, -6.79), (3.85, 11.1, 1.65), 1.78, .39, rot=(0, 0, -8.))
    slab(o, "enamel", (52.5, -12.7, -5.93), (.54, 2.4, .08), .1)
    for i, a in enumerate((10., 88., 165.)):
        x, y, z = polar(8.4, a, -9.22)
        typeface(o, "SCM"[i], "enamel", (x+52., y-17.6, z), 2.55)
    # Thick finger grip, shutter and top cover with a satin finish.
    slab(o, "nappa", (-43., -.6, -12.45), (25.1, 67.1, 44.2), 9.75, 3.6)
    slab(o, "lacquer", (-43., 27.9, -11.), (23.98, 11.8, 40.6), 4.9, 1.7)
    slab(o, "alloy", (6., 28.7, -24.9), (124.4, 14., 32.), 4.1, 1.12)
    slab(o, "darksteel", (6., -33.43, -26.15), (124., 4.7, 32.3), 2.1, .81)
    slab(o, "ink", (5.4, 21.55, -9.08), (118.6, .33, .19), .09)
    for x, radius in ((-42., 10.85), (51., 12.78)):
        h = group(o, "Knurled wheel", (x, 35.49, -25.3), (-90, 0, 0))
        disc(h, "darksteel", (0, 0, .38), radius+.3, 1.4, .21)
        ribbing(h, "nickel", (0, 0, 3.8), radius, 5.29, .37, 76)
        disc(h, "anodized", (0, 0, 6.4), radius-.6, .67, .15)
        for j, ch in enumerate("PMAS12+0"):
            typeface(h, ch, "enamel", polar(radius-2.25, 45*j, 6.77), 2.27, (0, 0, 45*j-90))
        for j in range(32):
            slab(h, "enamel", polar(radius-1.1, 11.25*j, 6.765), (1.11 if j % 4 == 0 else .63, .17, .048), rot=(0, 0, j*11.25))
        disc(h, "darksteel", (0, 0, 6.82), 4.73, .41, .13)
        screw(h, (0, 0, 7.03), 1.45)
    shutter = group(o, "Shutter", (-43, 33.48, -.25), (-90, 0, 0))
    disc(shutter, "anodized", (0, 0, .58), 7.41, 1.7, .34)
    disc(shutter, "nickel", (0, 0, 1.82), 5.68, 1.79, .54)
    disc(shutter, "blackout", (0, 0, 2.71), 1.87, .12)
    slab(o, "cast", (2., 37., -26.), (23., 4., 19.), 1.5, .41)
    for x in (-6., 10.):
        slab(o, "nickel", (x, 39., -26.), (3.1, 2., 19.2), .4, .25)
    # Finder, assistance lamp and push-to-release button.
    slab(o, "blackout", (52., 28.55, -8.58), (20.7, 10.92, 1.69), 2.04, .56)
    slab(o, "quartz", (52., 28.55, -7.68), (17.01, 8.17, .52), 1.43, .21)
    slab(o, "blackout", (-27.8, 28.48, -8.16), (9.37, 7.82, 1.74), 2.11, .55)
    disc(o, "quartz", (-27.8, 28.48, -7.29), 2.74, .35, .13)
    disc(o, "anodized", (32., -12.5, -8.9), 5.15, 2., .55)
    disc(o, "alloy", (32., -12.5, -7.5), 3.92, 2.47, .9)
    typeface(o, "F O L I O", "ink", (1., 30.94, -8.84), 4.8, weight=.046)
    typeface(o, "X-7", "enamel", (52., 12.5, -8.20), 4.76, weight=.032)
    for x in (-56., 68.):
        side = -1 if x < 0 else 1
        g = group(o, "Eyelet", (x, 19., -22.3))
        disc(g, "chrome", (side*1.1, 0, 0), 3.12, 3.5, .48, (0, 90, 0))
        bead(g, "nickel", (side*5.85, -1.48, 0), 4.0, .73, rot=(24., 0, -20*side), n=36)
    mount(o, c)


def build(c):
    paint("iris", "282631", .40, .51, grain=.002, scale=.32)
    paint("optic", "535A71", .036, .084, coat=.51, glass=.89, ior=1.62)
    paint("coated", "413754", .19, .62, coat=.5)
    paint("sensor", "38595F", .21, .60, coat=.37, anisotropy=.24)
    camera(c)
    barrel(c)
    background(c)


def background(c):
    """Fixed props stay clear of the capture volume and the robot shoulders."""
    # Darkroom print leaning against the wall. Black border, paper mount, glazing.
    fr = group(None, "Silver print", (747., 82., 174.), (81., 0., -91.))
    slab(fr, "anodized", (0, 0, -5), (321, 260, 11), 1.5, .66)
    slab(fr, "paper", (0, 0, 1), (307, 246, 2.3), 1., .31)
    print_sheet(fr, (0., 8., 2.2), (252., 201.77), "tetons.jpg")
    typeface(fr, "THE TETONS AND THE SNAKE RIVER    /    A. ADAMS        1942",
             "ink", (0., -106., 2.23), 3.85, tracking=1.16)
    for sign in (-1, 1):
        slab(fr, "anodized", (157*sign, 0., .8), (7., 260., 9.), .4, .32)
        slab(fr, "anodized", (0., 126.5*sign, .8), (308., 7., 9.), .4, .32)
    # A narrow ledge supporting the frame.
    slab(None, "walnut", (749, 49, 19), (127., 536., 44.), 2., 1.6)
    succulent(None, (664., 327., -2.8))
    paint("book tan", "925738", .49, grain=.027, scale=.31)
    paint("book blue", "243544", .62, grain=.03, scale=.29)
    paint("book rag", "B9AD98", .68, grain=.049, scale=.36)
    book(None, (605, -214, 12.2), (153., 213., 30.), "A GUIDE TO THE NEGATIVE", "book blue", 1.4)
    book(None, (609, -205, 38.2), (142., 196., 22.), "LIGHT & FORM", "book tan", -2.3)
    book(None, (605, -208, 55.2), (141., 191., 12.), "PHOTO NOTES", "book rag", 4.7, "ink")
    # Separate, capped telephoto lens. It is a dressing prop outside the work area.
    spare = group(None, "Telephoto", (612., 186., -2.8))
    disc(spare, "anodized", (0, 0, 53.5), 32., 107., .85)
    for h, radius, height in ((6., 34., 9.), (23., 34., 11.), (68., 36., 28.), (107., 35., 8.)):
        ribbing(spare, "abs" if h < 40 else "rubber", (0, 0, h), radius, height, .53, 108)
    for h in [14., 32., 99.]:
        tube(spare, "chrome", (0, 0, h), 31., 33., 1.2, .08)
    for h in (43., 92.):
        tube(spare, "cast", (0, 0, h), 31., 33., 14., .35)
    slab(spare, "blackout", (-32.75, 0., 43.), (24., 10., 1.2), 2., .26, (90., 0., -90.))
    typeface(spare, "50  85  105", "enamel", (-33.5, 0., 43.), 3.26, (90., 0., -90.))
    typeface(spare, "TELE   1:4", "enamel", (-33.5, 0., 92.), 3.44, (90., 0., -90.))
    # Pinch-release cap.
    cap = group(None, "Lens cap", (485, -177, .08), (0, 0, -68.))
    disc(cap, "abs", (0., 0., 3.8), 28., 7.46, .58, n=112)
    bead(cap, "ink", (0, 0, 7.4), 27.25, .36)
    for sign in (-1, 1):
        slab(cap, "blackout", (sign*17.6, 0., 7.55), (12.6, 29., .2), 3.4, .091)
        slab(cap, "anodized", (sign*14.8, 0., 8.), (6., 27.7, 1.14), 1.5, .21)
        for j in range(4):
            slab(cap, "cast", (sign*(12.8+j*1.15), 0., 8.62), (.42, 24., .37), .18, .11)
    typeface(cap, "FOLIO", "alloy", (0, 0, 7.63), 5., (0, 0, 90), weight=.14)
    # Compact air blower and fine tip.
    bulb = group(None, "Blower", (480., 186., 22.4), (0, 90., -104.))
    lathe(bulb, "rubber", (0, 0, 0), [(1., -38.), (13., -35.), (18., -30.),
          (21., -22.), (22.5, -13.), (22.1, -6.), (20.1, 2.), (17., 10.),
          (12., 17.), (10., 25.), (8., 27.), (.5, 27.)], edge=.6, n=80, smooth=True)
    for i in range(8):
        bead(bulb, "abs", (0, 0, -20.+i*2.2), 21.45+.74*sin(pi*i/8), .48)
    ribbing(bulb, "darksteel", (0, 0, 24.), 10.6, 8.6, .28, 55)
    lathe(bulb, "red", (0, 0, 0), [(1.65, 22.), (6.3, 24.), (5.37, 48.),
          (3.02, 75.), (2.5, 78.), (1.65, 78.)], edge=.4)
    disc(bulb, "blackout", (0, 0, -37.), 5., 4., .48)
