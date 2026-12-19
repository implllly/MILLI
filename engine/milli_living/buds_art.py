"""Original parametric reconstruction, not a product scan or a photo texture."""
from math import sqrt
from artkit import *
from buds_shape import (CASE_W, CASE_D, CASE_H, DECK, HINGE, WELL, PITCH, STEM_X, SIDES,
                        FOOT, STEM, SKIRT, CUP, SOCKET, HEAD, EAR_RADII, mirror,
                        circle_section, well_section, case_sections, stadium, tip_pose, egg)
from mathutils import Matrix


def loft(parent, k, rings, *, inward=False, cap_first=False, cap_last=False,
         edge=0., smooth=True):
    """Join rings, preserving open wells and counterbores."""
    n = len(rings[0])
    count = len(rings)
    assert all(len(r) == n for r in rings)
    fs = [(i*n+j, i*n+(j+1)%n, (i+1)*n+(j+1)%n, (i+1)*n+j)
          for i in range(count-1) for j in range(n)]
    if cap_first:
        fs.append(tuple(reversed(range(n))))
    if cap_last:
        fs.append(tuple(range((count-1)*n, count*n)))
    if inward:
        fs = [tuple(reversed(f)) for f in fs]
    return mesh(parent, k, np.vstack(rings), fs, smooth=smooth, edge=edge)


def path2(x):
    return [tuple(a[:2]) for a in x]


def mounts():
    dock = frame("dock")
    slab(dock, "base alloy", (0, 0, 1.5), (39., 74., 3.), 14.85, 1.25, n=16)
    pad = rounded(0, 0, 34., 69.8, 14.7, 18)
    hole = path2(stadium(60.9, 21.97, 0.))
    perforate(dock, "station", (0, 0, 7.6), pad, [hole], 9.83, .76)
    perforate(dock, "station lip", (0, 0, 12.45), rounded(0, 0, 32.08, 68.86, 14.1, 15),
              [hole], 1., .38)
    # No magnets in the two cleaning rests. The stems are supported by
    # these actual openings and a blind floor 2.4 mm above the desk.
    for k, _ in SIDES:
        r = frame("rest_"+k)
        disc(r, "base alloy", (0, 0, 1.2), 13., 2.4, .85, n=96)
        lathe(r, "station", (0, 0, 0), [(3.61, 2.37), (11.38, 2.37),
              (11.77, 2.5), (11.94, 2.87), (11.92, 4.01), (11.62, 4.52),
              (10.15, 5.53), (9.63, 6.41), (9.33, 7.87), (9.22, 12.2),
              (9.11, 12.87), (8.85, 13.46), (8.24, 13.55), (4.13, 13.55),
              (3.76, 13.39), (3.61, 13.12)], n=92, smooth=43.)
        bead(r, "station lip", (0, 0, 12.12), 9.2, .09)
        typeface(r, k, "alloy", (-6.34, 0., 13.58), 1.72, (0, 0, -90))


def charging_case():
    base = frame("case")
    shell = sorted(case_sections(), key=lambda a: a[0,2])
    loft(base, "china", shell, cap_first=True)
    contour = path2(shell[-1])
    holes = []
    for side, sign in SIDES:
        tube_rows = [well_section(r, sign, 28)+[0., 0., WELL] for r in SOCKET]
        holes.append(path2(tube_rows[-1]))
        loft(base, "china inner", tube_rows, inward=True, cap_first=True, smooth=46.)
        for j, sx in enumerate((-1., 1.)):
            pin = frame(f"spring_{side}{j}")
            disc(pin, "gold", (0., 0., 0.), .337, 1.29, .13, (90., 0., 0.))
            slab(pin, "gold", (.15*sx, 0., .27), (1.25, 1.33, .19), .06, .05, (0, -38.*sx, 0))
    perforate(base, "china", (0, 0, DECK-.18), contour, holes, .31, .114)
    perforate(base, "case joint", (0, 0, DECK-.006), path2(stadium(60.01, 21.15, 0.)),
              [path2(stadium(59.1, 20.35, 0.))], .043, .009)
    # Fine front lip, sleeper window and the recessed configuration button.
    relief(base, "diffuser", (-10.852, 0., 22.45), (.023, .40, .4))
    bead(base, "case seam", (10.85, 0., 19.65), 3.27, .077, (0, 90, 0))
    disc(base, "china", (10.83, 0., 19.65), 3.22, .118, .055, (0, 90, 0))
    # The lower edge is partly enclosed by the stand.
    slab(base, "nickel", (0, 0, .012), (3.67, 9.31, .16), 1.78, .068)
    slab(base, "blackout", (0, 0, -.048), (3.15, 8.63, .08), 1.47, .03)
    slab(base, "alloy", (0, 0, -.112), (.67, 6.08, .18), .28, .067)
    for y in (-12.68, -10.35, -8.02, 10.35):
        disc(base, "blackout", (0., y, -.045), .69, .12, .029)
        bead(base, "nickel", (0., y, -.05), .71, .051)
    # Twin lanyard openings on the right edge.
    slab(base, "nickel", (0., -30.262, 22.69), (4.47, 9.08, .30), 2.21, .12, (90, 0, 0))
    for z in (20.365, 25.015):
        disc(base, "blackout", (0, -30.423, z), 1.72, .049, .016, (90, 0, 0))
        bead(base, "chrome", (0, -30.45, z), 1.68, .117, (90, 0, 0))
    slab(base, "nickel", (10.78, 0., DECK-1.28), (2.96, 25.55, .44), .38, .17, (0, 90, 0))
    disc(base, "alloy", (HINGE, 0., DECK), 1.204, 25.2, .14, (90., 0., 0.))
    lid = frame("lid")
    shell = group(lid, "Open cap", (-HINGE, 0., 0.))
    rings = list(case_sections(lid=True))
    loft(shell, "china", rings, cap_last=True)
    under = []
    for k, sign in SIDES:
        bowl = [well_section(r, sign, 28) for r in CUP]
        under.append(path2(bowl[0]))
        loft(shell, "china inner", bowl, inward=True, cap_last=True, smooth=55.)
    perforate(shell, "china", (0, 0, .23), path2(rings[0]), under, .38, .17)
    # Front scoop follows the seam. Short machining lines give the hinge scale.
    slab(shell, "china inner", (-10.795, 0, .712), (1.51, 26.13, .20), .75, .081, (0, 90., 0))
    for j in (-1, 1):
        disc(lid, "nickel", (0, j*10.53, 0), 1.23, 4.28, .12, (90., 0., 0.))


def vent(parent, sg, normal, lateral, w, h, *, monitor=False):
    """Capsule apertures laid on the moulded surface, including individual ribs."""
    a = Vector(mirror(normal, sg)).normalized()
    u = Vector(mirror(lateral, sg))
    u = (u-u.dot(a)*a).normalized()
    v = a.cross(u)
    def xyz(x, y, extra):
        q = (a+u*(x/8.23)+v*(y/8.23)).normalized()
        dx, dy, dz = np.multiply(EAR_RADII, q)
        return np.add(mirror(HEAD, sg), (dx-.31*q.z, dy-sg*.56*q.z, dz))+np.array(q)*extra
    for material, scale, depth in (("case seam", 1.045, .008), ("grille", 1., .031)):
        path = rounded(0., 0., w, h, min(h,w)*.49, 14)
        path = [(x+(u-x)*t,y+(v0-y)*t) for (x,y),(u,v0) in zip(path, path[1:]+path[:1])
                for t in np.linspace(0.,1.,max(1,int((abs(x-u)+abs(y-v0))/.09)),endpoint=False)]
        verts = [xyz(x*i*scale/6, y*i*scale/6, depth) for i in range(1,7) for x,y in path]
        n = len(path)
        faces = [(i*n+j, (i+1)*n+j, (i+1)*n+(j+1)%n, i*n+(j+1)%n)
                 for i in range(5) for j in range(n)]
        mesh(parent, material, verts, faces+[tuple(range(n))], smooth=True)
    if monitor:
        return
    r = h*.475
    for x in np.arange(-w/2+.1, w/2-.04, .126):
        y = sqrt(max(0., r*r-max(abs(x)-w/2+r+.06, 0.)**2))
        if y > .05:
            wire(parent, "weave", [xyz(x, s*y, .046) for s in np.linspace(-1, 1, 9)],
                 .014, soft=False)
    for y in np.arange(-r+.03, r, .153):
        x = w/2-r-.06+sqrt(max(0., r*r-y*y))
        wire(parent, "weave", [xyz(s*x, y, .044) for s in np.linspace(-1, 1, 15)],
             .011, soft=False)


def bud(k, sg):
    anchor = frame("bud_"+k)
    def surface(data, material):
        return loft(anchor, material, [circle_section(r, sg, 80) for r in data],
                    cap_first=True, cap_last=True, smooth=46.)
    surface(FOOT, "rail")
    surface(STEM, "china")
    surface(egg(48), "china")
    # Split conductive strip and bottom acoustic port.
    for side in (-1., 1.):
        wire(anchor, "case joint",
             [(0., side*b, h) for h, _, _, _, b in FOOT], .096, soft=False)
    slab(anchor, "grille", (0., 0., -.008), (1.29, 3.56, .069), .618, .026)
    # A shallow pressure control on the narrow stem, not a separate switch.
    slab(anchor, "touch", (-3.188, 0., 7.65), (7.85, 2.39, .18), 1.18, .085, (0., 90., 0.))
    typeface(anchor, k, "case seam", (.07, -sg*3.052, 4.36), 1.81,
             (90., 0., 0. if sg==1 else 180.), weight=.022)
    vent(anchor, sg, (-.739, -.36, .57), (.13, 1., .54), 5.98, 2.17)
    vent(anchor, sg, (.21, .935, -.30), (.44, .1, 1.), 5.4, 1.98)
    vent(anchor, sg, (.38, -.56, -.718), (.16, .75, -.46), 2.93, 1.36, monitor=True)
    p, Q = tip_pose(sg)
    nozzle = group(anchor, "Oval acoustic tube", p, Matrix(Q.tolist()).to_quaternion())
    disc(nozzle, "china", (0., 0., .15), 3.99, 4.84, .77)
    bead(nozzle, "case seam", (0., 0., 1.96), 3.79, .085)
    disc(nozzle, "grille", (0., 0., 2.79), 2.61, .21, .083)
    for dx in np.arange(-2.15, 2.15, .197):
        v = sqrt(2.39**2-dx**2)
        wire(nozzle, "weave", [(dx,-v,2.9), (dx,v,2.9)], .026, soft=False)
    tip = frame("tip_"+k)
    obj = lathe(tip, "soft", (0., 0., 0.), SKIRT, n=86, smooth=True)
    obj.scale.y = .90
    bead(tip, "soft", (0., 0., 7.82), 2.64, .113).scale.y = .9


def build(c):
    paint("china", "F7F8F9", .152, coat=.46)
    paint("china inner", "F0F1F3", .225, coat=.22)
    paint("case seam", "717378", .48)
    paint("case joint", "BBBBBE", .29, .05)
    paint("soft", "E8E8EB", .49, sheen=.21)
    paint("touch", "F1F3F5", .39, coat=.12)
    paint("rail", "D3D1D0", .182, 1., grain=.0006, scale=.13)
    paint("weave", "3E4146", .44, .64)
    paint("grille", "0D0D11", .36, .14)
    paint("station", "3C4042", .485, grain=.005, scale=.14)
    paint("station lip", "45494D", .53, grain=.0052, scale=.085)
    paint("base alloy", "A09D97", .33, .79, anisotropy=.56)
    paint("pearl soft", "D8D5CE", .31, .16, coat=.32)
    paint("gold", "E8BC6C", .23, .96)
    paint("metallic", "939897", .27, .86)
    paint("diffuser", "A5ABAD", .32, coat=.28)
    mounts()
    charging_case()
    for side, sign in SIDES:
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
