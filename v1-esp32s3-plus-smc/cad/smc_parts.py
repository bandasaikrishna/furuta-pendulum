"""
3D-printable parts for the SMC control-system demos (CadQuery, parametric).

    pip install cadquery
    python smc_parts.py            -> stl/*.stl, step/*.step

Built around a GENERIC NEMA17 with the SMC board mounted on its back.
All dimensions in mm. Edit the parameter block, re-run, re-print.

FURUTA PENDULUM                         DRUM BALANCER ("hub motor" layout)
  furuta_base            x1               drum_wheel          x1
  furuta_column          x1               (grip wrap on drum)
  furuta_column_top      x1               drum_motor_cradle   x1
  furuta_motor_cage      x1               drum_side_plate     x1
  furuta_arm             x1               drum_mast           x1
  furuta_pendulum_hub    x1               drum_shelf          x2  (deck + top tray)
  furuta_magnet_cap      x1
  furuta_pivot_bushing   x2  (option 1: replaces the 2x 625ZZ, same pockets)
"""
import os
import math
import cadquery as cq

# ----------------------------------------------------------------- common ----
NEMA = 42.3            # NEMA17 body square
NEMA_PCD = 31.0        # face screw pattern (square)
BOSS_D = 22.0          # front pilot boss
SHAFT_D = 5.0
SHAFT_FLAT = 4.5       # D-flat across
MOTOR_L = 48.0         # body length (40 / 48 typical)
SMC_STACK = 25.0       # SMC board + connectors behind the motor
M3_CLR, M3_TAP, M3_INSERT = 3.4, 2.8, 4.0
M3_HEAD_D = 6.0
CLR = 0.2              # general print clearance

OUT = os.path.dirname(os.path.abspath(__file__))


def box(x, y, z, cx=0, cy=0, z0=0):
    return cq.Workplane("XY").box(x, y, z, centered=(True, True, False)).translate((cx, cy, z0))


def cyl_z(d, h, cx=0, cy=0, z0=0):
    return cq.Workplane("XY").circle(d / 2).extrude(h).translate((cx, cy, z0))


def cyl_x(d, h, x0=0, cy=0, cz=0):
    return cq.Workplane("YZ").circle(d / 2).extrude(h).translate((x0, cy, cz))


def cyl_y(d, h, y0=0, cx=0, cz=0):
    return cq.Workplane("XZ").circle(d / 2).extrude(-h).translate((cx, y0, cz))


def teardrop_x(d, h, x0=0, cy=0, cz=0):
    """Bore along X that prints without support (point up, +Z)."""
    r = d / 2
    tri = (cq.Workplane("YZ")
           .polyline([(-r * 0.7071, r * 0.7071), (0, r * 1.4142), (r * 0.7071, r * 0.7071)])
           .close().extrude(h))
    return cyl_x(d, h).union(tri).translate((x0, cy, cz))


def d_bore_z(h, cx=0, cy=0, z0=0):
    """5 mm D-shaft bore along Z (flat on +Y side)."""
    b = cyl_z(SHAFT_D + CLR, h, cx, cy, z0)
    keep = box(8, 2.0, h, cx, cy + (SHAFT_FLAT - SHAFT_D / 2) + 1.0 + 0.05, z0)
    return b.cut(keep)


def nema_face_holes(plate, z_top, depth, cbore_top=True):
    """Ø22 boss hole + 4x M3 clearance on a plate whose top face is at z_top."""
    plate = plate.cut(cyl_z(BOSS_D + 0.6, depth + 2, 0, 0, z_top - depth - 1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * NEMA_PCD / 2, sy * NEMA_PCD / 2
            plate = plate.cut(cyl_z(M3_CLR, depth + 2, x, y, z_top - depth - 1))
            if cbore_top:
                plate = plate.cut(cyl_z(M3_HEAD_D + 0.4, 3.2, x, y, z_top - 3.2))
    return plate


# ======================================================== FURUTA PENDULUM ====
ARM_R = 147.0          # motor axis -> pendulum rod centre (sim uses 0.147-0.15 m)
PEND_L = 300.0         # pendulum rod length (6 mm carbon/alu tube or rod, NOT printed)
ROD_D = 6.0
BRG_D, BRG_W = 16.0, 5.0      # 625ZZ (5x16x5)
BRG_POCKET = BRG_D + 0.4       # printed sideways -> comes out ~0.3 undersize: 625ZZ pushes in by hand
RACE_BOSS_D, RACE_BOSS_H = 7.5, 1.0   # standoff that touches ONLY the bearing inner race
CAP_BODY = 12.5                # magnet cap body. Long enough that the gap between the
                               # AS5600 wall and the housing (15 mm) leaves room to fit the
                               # board first and then drop the cap in from above.
CAP_BORE = 3.6 + 5.0           # shaft engagement in the cap (incl. its boss)
CAP_L = CAP_BODY + RACE_BOSS_H # magnet cap length incl. its inner-race boss
PEND_SHAFT_L = 45.0            # 5 mm steel pendulum shaft (ground rod / cut drill blank)
# Pivot option 1 (no bearings): two printed bushings pressed into the SAME Ø16 bearing
# pockets, so one arm print works with 625ZZ bearings or with these. Three bore
# clearances are exported; use the loosest one that has no visible play.
BUSH_CLRS = (0.15, 0.20, 0.25)
# Option 2 (all printed): one-piece printed pendulum = flat beam + integral Ø8 shaft, in
# printed Ø8 bushings. Tip pad takes M4 screws/nuts as tuning weights.
P_SHAFT_D = 8.0
P_PEND_L = 230.0      # shaft axis -> tip [mm]; part is ~242 mm long (print diagonally on a 220 bed)
P_BEAM_W, P_BEAM_T = 10.0, 8.0
P_HOUSING_L = 2 * BRG_W + 12   # = arm H_OUT - H_IN
# Stand height: pivot = 129 + N_COL*COL_H mm. The hanging pendulum needs pivot >= its
# length + ~25 mm. All-printed pendulum (234 mm): 1 column of 130 -> pivot 259, tip 25 mm
# above the table. 300 mm steel-rod pendulum: use N_COL = 2, COL_H = 100 (pivot 329).
COL_W, COL_WALL, COL_H = 50.0, 4.0, 130.0
N_COL = 1
CAGE_PLATE = 6.0
CAGE_H = MOTOR_L + SMC_STACK + 10.0
LEG = 9.0
LEG_C = 31.0           # leg centre offset from axis
SPIGOT = COL_W - 2 * COL_WALL - 0.5


def furuta_base():
    p = box(180, 180, 6)
    # socket for the first column's spigot
    p = p.union(box(COL_W + 10, COL_W + 10, 16, z0=6))
    p = p.cut(box(SPIGOT + 0.4, SPIGOT + 0.4, 20, z0=6))
    # cable exit slot (CAN + power down the column), kept below the joint screws
    p = p.cut(box(14, 40, 7, cy=-COL_W / 2 - 5, z0=6))
    # 4 joint screws through the socket walls, one per side (column bottom sits at z=22,
    # its spigot holes are 5 mm below that)
    for s in (-1, 1):
        p = p.cut(cyl_x(M3_CLR, 20, x0=s * (COL_W / 2 + 5) - 10, cz=17))
        p = p.cut(cyl_y(M3_CLR, 20, y0=s * (COL_W / 2 + 5) - 10, cz=17))
    # table screws / clamp holes
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl_z(5.0, 8, sx * 78, sy * 78, -1))
    return p


def furuta_column():
    t = box(COL_W, COL_W, COL_H).cut(box(COL_W - 2 * COL_WALL, COL_W - 2 * COL_WALL, COL_H + 2, z0=-1))
    # spigot (z -10..0) plus a 10 mm solid collar inside the column bottom that fuses
    # it to the walls (the spigot alone is 0.25 mm clear of the wall = separate body).
    # Print UPSIDE DOWN (column top on the bed, spigot up): every layer is supported.
    inner = SPIGOT - 8
    sp = box(SPIGOT, SPIGOT, 10.01, z0=-10)
    collar = box(COL_W - 2 * COL_WALL + 0.4, COL_W - 2 * COL_WALL + 0.4, 10, z0=0)
    t = t.union(sp).union(collar).cut(box(inner, inner, 24, z0=-12))
    # 4 cross screws per joint, one per side: tapped in the spigot (bottom),
    # clearance in the wall (top)
    for s in (-1, 1):
        t = t.cut(cyl_x(M3_TAP, 12, x0=s * SPIGOT / 2 - 6, cz=-5))
        t = t.cut(cyl_y(M3_TAP, 12, y0=s * SPIGOT / 2 - 6, cz=-5))
        t = t.cut(cyl_x(M3_CLR, 12, x0=s * COL_W / 2 - 6, cz=COL_H - 5))
        t = t.cut(cyl_y(M3_CLR, 12, y0=s * COL_W / 2 - 6, cz=COL_H - 5))
    return t


def furuta_column_top():
    """Column cap + controller shelf. The controller ESP32 sits here, right
    under the SMC, so the I2C link to the SMC is only a few cm long."""
    p = box(70, 70, 5)
    shelf = box(74, 56, 5, cx=35 + 37, cy=0)            # cantilever shelf
    for ry in (-1, 1):                                   # 2 stiffening ribs underneath, kept off
        p = p.union(box(74, 5, 12, cx=35 + 37, cy=ry * 18, z0=-12))  # the centreline so the
    p = p.union(shelf)                                   # +X joint screw stays reachable
    for sx in (-1, 1):                                   # 5x7 cm perfboard, 66 x 46 hole pitch
        for sy in (-1, 1):
            cx, cy = 70 + sx * 33, sy * 23
            p = p.union(cyl_z(7, 6, cx, cy, 5)).cut(cyl_z(M3_TAP, 12, cx, cy, -1))
    sp = box(SPIGOT, SPIGOT, 12, z0=-12).cut(box(SPIGOT - 8, SPIGOT - 8, 14, z0=-13))
    p = p.union(sp).cut(box(SPIGOT - 8, SPIGOT - 8, 10, z0=-2))   # cable pass-through
    for s in (-1, 1):                                    # 4 joint screws (match column top holes)
        p = p.cut(cyl_x(M3_TAP, 12, x0=s * SPIGOT / 2 - 6, cz=-5))
        p = p.cut(cyl_y(M3_TAP, 12, y0=s * SPIGOT / 2 - 6, cz=-5))
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl_z(M3_CLR, 7, sx * LEG_C, sy * LEG_C, -1))
    return p


def furuta_motor_cage():
    """Top plate (motor hangs below it, shaft up) + 4 legs to the column top.
    Print upside down: top plate on the bed, legs pointing up."""
    p = box(70, 70, CAGE_PLATE, z0=CAGE_H)
    p = nema_face_holes(p, CAGE_H + CAGE_PLATE, CAGE_PLATE)
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = box(LEG, LEG, CAGE_H, sx * LEG_C, sy * LEG_C, 0)
            p = p.union(leg).cut(cyl_z(M3_TAP, 14, sx * LEG_C, sy * LEG_C, -1))
    return p


def furuta_arm():
    """Hub on the motor shaft + beam + pendulum bearing housing + AS5600 wall.
    Pendulum axis is RADIAL (along the arm), pendulum swings tangentially.
    Prints flat as modelled (z up)."""
    HUB_D, HUB_H, BEAM_W, BEAM_H = 20.0, 16.0, 8.0, 12.0   # beam 8 wide: room for the header plugs beside it
    H_IN = ARM_R - 30.0            # housing inner face (x)
    H_OUT = H_IN + 2 * BRG_W + 12  # housing outer face
    AX_Z = 12.0                    # pendulum axis height
    WALL_X = H_IN - CAP_L - 1.5 - 0.9 - 1.6   # magnet cap, air gap, chip, PCB
    a = cyl_z(HUB_D, HUB_H)
    a = a.union(box(WALL_X, BEAM_W, BEAM_H, cx=WALL_X / 2))
    # lightening slots in the beam
    for x in range(25, int(WALL_X) - 25, 22):
        a = a.cut(box(14, 3, BEAM_H + 2, cx=x, z0=-1))
    # AS5600 wall for the common 23x23 mm breakout (chip centred, 4x Ø3.7 holes on a
    # 17x17 square, two header rows soldered with the pins out of the BACK).
    # Mount the board turned so its header rows are VERTICAL (left/right): the pins then
    # pass through two slots in the wall and the Dupont plugs sit either side of the beam.
    # PCB back sits on the +X face, chip faces the magnet.
    WALL_T, AS_B, AS_HOLE, AS_ROW, AS_ROW_W, AS_ROW_L = 4.0, 23.0, 17.0, 7.8, 6.0, 13.0
    a = a.union(box(WALL_T, 34, 2 * AX_Z + 2, cx=WALL_X - WALL_T / 2))
    for sy in (-1, 1):            # header-row slots (pins + plastic strip pass through)
        a = a.cut(box(WALL_T + 2, AS_ROW_W, AS_ROW_L, cx=WALL_X - WALL_T / 2, cy=sy * AS_ROW, z0=AX_Z - AS_ROW_L / 2))
        for sz in (-1, 1):        # 4x M3 (self-tap M3x8, or screw + nut behind)
            a = a.cut(cyl_x(M3_TAP, WALL_T + 2, x0=WALL_X - WALL_T - 1, cy=sy * AS_HOLE / 2, cz=AX_Z + sz * AS_HOLE / 2))
    # locating lip on 3 sides (top + both sides) so the chip lands on the magnet axis
    lip_in, lip_w, lip_h = AS_B + 0.6, 1.2, 1.0
    for sy in (-1, 1):
        a = a.union(box(lip_h, lip_w, lip_in / 2 + AX_Z + lip_w, cx=WALL_X + lip_h / 2,
                        cy=sy * (lip_in + lip_w) / 2, z0=0))
    a = a.union(box(lip_h, lip_in + 2 * lip_w, lip_w, cx=WALL_X + lip_h / 2, z0=AX_Z + lip_in / 2))
    # side rails from the wall to the housing (keep the sensor window clear)
    for s in (-1, 1):
        a = a.union(box(H_IN - WALL_X + 2, 4, BEAM_H, cx=(WALL_X + H_IN) / 2, cy=s * 15))
    # housing
    a = a.union(box(H_OUT - H_IN, 34, AX_Z, cx=(H_IN + H_OUT) / 2))
    a = a.union(cyl_x(26, H_OUT - H_IN, x0=H_IN, cz=AX_Z))
    a = a.cut(teardrop_x(P_SHAFT_D + 1.0, H_OUT - H_IN + 2, x0=H_IN - 1, cz=AX_Z))   # clears Ø5 steel or Ø8 printed shaft
    a = a.cut(teardrop_x(BRG_POCKET, BRG_W + 0.5, x0=H_IN - 0.5, cz=AX_Z))
    a = a.cut(teardrop_x(BRG_POCKET, BRG_W + 0.5, x0=H_OUT - BRG_W, cz=AX_Z))
    # hub bore + set screw with nut trap
    a = a.cut(d_bore_z(HUB_H + 2, z0=-1))
    a = a.cut(cyl_y(M3_CLR, 12, y0=-1, cz=HUB_H / 2))
    a = a.cut(box(5.8, 2.8, HUB_H, cy=6.0, z0=HUB_H / 2 - 3.0))    # M3 nut slot from top, on the screw (+Y, D-flat) side
    return a, dict(H_IN=H_IN, H_OUT=H_OUT, AX_Z=AX_Z, WALL_X=WALL_X)


def furuta_pendulum_hub():
    """Clamps the 5 mm pendulum shaft (bore along X) and holds the Ø6 rod (along -Z).
    The -X face has a Ø7.5 x 1 mm boss that bears on the outer bearing's INNER race
    only, so the hub never rubs the shield, outer race or housing.
    Both set screws (M3 x 6-8 grub) run in captive M3 nuts, not in plastic.
    Print standing on its +X face (boss up)."""
    T = 14.0
    h = box(T, 22, 50, z0=-38)
    h = h.union(cyl_x(RACE_BOSS_D, RACE_BOSS_H + 0.01, x0=-T / 2 - RACE_BOSS_H))  # inner-race boss
    h = h.cut(cyl_x(SHAFT_D + CLR, T + RACE_BOSS_H + 2, x0=-T / 2 - RACE_BOSS_H - 1))  # shaft at z=0
    h = h.cut(cyl_z(M3_CLR, 14, 0, 0, 2.4))                                 # shaft grub screw
    h = h.cut(box(T / 2 + 6, 5.9, 2.8, cx=T / 4 + 0.5, z0=4.6))               # its M3 nut, slides in from +X
    h = h.cut(cyl_z(ROD_D + 0.3, 30, 0, 0, -39))                            # rod socket
    h = h.cut(cyl_y(M3_CLR, 14, y0=-12, cz=-25))                            # rod grub screw
    h = h.cut(box(T / 2 + 6, 2.8, 5.9, cx=T / 4 + 0.5, cy=-6.4, z0=-25 - 2.95))  # its M3 nut, from +X
    return h


def furuta_magnet_cap(boss_d=RACE_BOSS_D):
    """Pressed/glued on the shaft's inner end: holds a 6x2.5 diametric magnet and
    acts as the inner retaining collar."""
    c = cyl_z(11, CAP_BODY)
    c = c.union(cyl_z(boss_d, RACE_BOSS_H + 0.01, z0=-RACE_BOSS_H))          # inner-race boss
    c = c.cut(cyl_z(SHAFT_D + 0.1, CAP_BORE, z0=-RACE_BOSS_H - 0.01))
    c = c.cut(cyl_z(6.15, 2.6, z0=CAP_BODY - 2.6))
    # radial M3 grub (M3x4) onto the shaft's flat: fit the cap AFTER the shaft is in the
    # bearings, tighten from above through the open sensor bay, undo it to remove the shaft
    c = c.cut(cyl_x(M3_TAP, 7, x0=0, cz=CAP_BORE - RACE_BOSS_H - 3.0))
    return c.translate((0, 0, RACE_BOSS_H))      # boss face at z=0 (print boss-down)


def furuta_pivot_bushing(clr=0.20, shaft_d=SHAFT_D):
    """Option 1 pivot: a 625ZZ-sized (Ø16 x 5) printed plain bearing for the 5 mm steel
    shaft. Print 2, UPRIGHT (bore vertical) for a round, smooth bore; PETG or nylon,
    0.12-0.16 mm layers, no supports. Press into the arm's bearing pockets and grease
    the bore. The hub/cap bosses then run on the bushing's end face."""
    # The bushing is FIXED in the arm pocket (the shaft turns inside it). The pocket is
    # printed sideways and comes out undersize, so the OD is 0.25 under the pocket:
    # a snug push fit; add a drop of CA glue on the OD if it is loose.
    od = BRG_POCKET - 0.25
    b = cyl_z(od, BRG_W)
    b = b.cut(cyl_z(od + 2, 0.6, z0=-0.01).cut(cyl_z(od - 1.0, 0.8, z0=-0.1)))   # entry chamfer (bed end)
    b = b.cut(cyl_z(shaft_d + clr, BRG_W + 2, z0=-1))
    b = b.cut(cyl_z(shaft_d + clr + 1.2, 0.6, z0=BRG_W - 0.6))     # lead-in chamfer-ish
    b = b.cut(cyl_z(shaft_d + clr + 1.2, 0.6, z0=-0.01))           # (both ends: no elephant foot in bore)
    for a in (0, 120, 240):                                        # 3 grease grooves
        g = box(0.8, 0.8, BRG_W + 2, cx=(shaft_d + clr) / 2, z0=-1)
        b = b.cut(g.rotate((0, 0, 0), (0, 0, 1), a))
    return b


# Option 2 is printed as TWO parts so a broken shaft can be reprinted alone:
#   furuta_pend_beam  - flat beam + hub disc with a square 4 mm deep key pocket
#   furuta_pend_shaft - Ø8 shaft + Ø5 stub on a 14x14x4 square key flange
# The square flange drops into the pocket (no rotation play) and 2x M3x8 screws from
# the beam's outer face pull it tight. Assembled geometry = the old one-piece part.
P_KEY, P_KEY_T, P_KEY_CLR = 14.0, 4.0, 0.3
P_KEY_SCREWS = ((4.2, 4.2), (-4.2, -4.2))      # diagonal, inside the Ø13 root ring
P_GROOVE_D, P_CLIP_T = 6.0, 2.0                 # retaining groove on the shaft + clip thickness


def furuta_pend_clip():
    """Retaining clip for the printed pendulum shaft. Slides SIDEWAYS onto the Ø6 groove
    just inside the arm (from above, through the open top of the sensor bay) and stops
    the shaft pulling out. Print flat, PETG preferred (PLA works, it just snaps on
    stiffer). The tab is for fingers/tweezers; pull it off the same way to remove."""
    t, ro = P_CLIP_T, 6.5
    c = cyl_z(2 * ro, t).union(box(5, 9, t, cy=ro + 3))         # ring + pull tab
    c = c.cut(cyl_z(P_GROOVE_D - 0.1, t + 2, z0=-1))            # grips the Ø6 groove
    c = c.cut(box(P_GROOVE_D - 0.9, ro + 2, t + 2, cy=-(ro + 2) / 2, z0=-1))  # 5.1 mouth: snaps over Ø6
    return c


def furuta_pend_beam():
    """Beam half of the printed pendulum. Print flat as modelled (pocket facing up),
    4 walls, 40 % infill; ~245 mm long, print diagonally on a 220 bed.
    Part coords: beam z 0..T, shaft axis at the origin along +Z, hangs along -Y.
    Tip pad: 3x M4 holes for weight screws."""
    T, W, L = P_BEAM_T, P_BEAM_W, P_PEND_L
    p = cyl_z(24, T)
    p = p.union(box(W, L, T, cy=-L / 2))
    p = p.union(box(18, 46, T, cy=-L + 23 - 4)).union(cyl_z(18, T, 0, -L - 4 + 9))   # tip pad
    k = P_KEY + P_KEY_CLR
    p = p.cut(box(k, k, P_KEY_T + 1, z0=T - P_KEY_T))          # square key pocket
    for x, y in P_KEY_SCREWS:
        p = p.cut(cyl_z(M3_CLR, T + 2, x, y, -1))               # M3 clearance from the outer face
    for i in range(3):                                         # M4 weight holes
        p = p.cut(cyl_z(4.4, T + 2, 0, -L + 6 + i * 14, -1))
    for y in range(-30, -int(L) + 70, -26):                    # lightening slots
        p = p.cut(box(4, 18, T + 2, cy=y, z0=-1))
    return p


def furuta_pend_shaft():
    """Shaft half of the printed pendulum. Print UPRIGHT, flange on the bed (shaft comes
    out round and smooth), 100 % infill or 6+ walls - it is the part that takes the knocks.
    Part coords: flange z 0..4, shaft along +Z."""
    f = P_KEY_T
    p = box(P_KEY, P_KEY, f)                                   # square key flange
    p = p.union(cyl_z(13, 1.5, z0=f))                          # root fillet ring
    p = p.union(cyl_z(11, 1.0, z0=f + 1.5))                    # boss on the outer bushing face
    # Ø8 shaft runs through both bushings and on past the inner one by CAP_L (8.5 mm),
    # ending 1.5 mm from the AS5600 chip. Just past the inner bushing face a Ø6 groove
    # takes furuta_pend_clip, pushed on sideways from above - that is what stops the
    # shaft pulling out (the Ø11 boss stops it going in). The magnet is glued into a
    # pocket in the shaft tip. No magnet cap, no glue on the pivot.
    z_in = f + 2.5 + P_HOUSING_L                               # inner bushing face
    p = p.union(cyl_z(P_SHAFT_D, P_HOUSING_L + CAP_L, z0=f + 2.5))
    p = p.cut(cyl_z(P_SHAFT_D + 2, P_CLIP_T + 0.3, z0=z_in).cut(cyl_z(P_GROOVE_D, P_CLIP_T + 1, z0=z_in - 0.5)))
    tip = z_in + CAP_L
    p = p.cut(cyl_z(6.15, 2.6, z0=tip - 2.6))                  # 6x2.5 diametric magnet pocket
    for x, y in P_KEY_SCREWS:
        p = p.cut(cyl_z(M3_TAP, f - 0.4, x, y, -0.01))          # blind tapped holes (M3x8)
    return p


SHAFT625_DS = (4.70, 4.80, 4.90)   # printed Ø5 pins come out oversize: pick the one that slides


def furuta_pend_shaft_625(d=4.80):
    """Printed pendulum shaft for 2x 625ZZ bearings (5x16x5). Same square key flange and
    beam as furuta_pend_shaft. Ø5 through both bearings; the Ø7.5 boss bears on the
    outer bearing's inner race (stops it going in); furuta_magnet_cap slides onto the
    D-flat stub past the inner bearing and its grub screw locks it (stops it coming out).
    Print UPRIGHT, flange on the bed, 100 % infill, PETG if you have it. A Ø5 printed
    pin is the weak point: keep spares (it's 1 cm3). If it binds in the bearings, roll
    it on fine sandpaper; if loose, a drop of CA in the inner race fixes it."""
    f = P_KEY_T
    p = box(P_KEY, P_KEY, f)
    p = p.union(cyl_z(13, 1.5, z0=f))                          # root ring
    p = p.union(cyl_z(RACE_BOSS_D, 1.0, z0=f + 1.5))           # inner-race boss
    z_in = f + 2.5 + P_HOUSING_L
    stub = CAP_BORE - 0.3                                      # cap bore depth less end gap
    p = p.union(cyl_z(d, P_HOUSING_L + stub, z0=f + 2.5))
    tip = f + 2.5 + P_HOUSING_L + stub
    p = p.cut(cyl_z(d + 2, 0.6, z0=tip - 0.6).cut(cyl_z(d - 1.0, 0.7, z0=tip - 0.65)))   # lead-in chamfer
    p = p.cut(box(6, 2, stub + 0.5, cy=(SHAFT_D / 2) + 1 - 0.5, z0=z_in + 0.3))   # D-flat for the grub
    for x, y in P_KEY_SCREWS:
        p = p.cut(cyl_z(M3_TAP, f - 0.4, x, y, -0.01))
    return p


def furuta_pendulum_printed():
    """Both halves assembled (for the preview / mass estimate only)."""
    return furuta_pend_beam().union(furuta_pend_shaft().translate((0, 0, P_BEAM_T - P_KEY_T)))


# ========================================================== DRUM BALANCER ====
# No printed tire: wrap the plain drum with ~1 mm of grip (rubber bands, inner-tube strip,
# grip tape). Ø99 drum + ~1 mm wrap = 50.5 mm rolling radius = DRUM_R in firmware config.h.
DRUM_OD, DRUM_W = 99.0, 100.0
DRUM_WALL = 3.0
SLEEVE_IN = NEMA + 0.6
SLEEVE_T = 3.0
CRADLE_LEN = SMC_STACK + MOTOR_L + 4.0     # plate face -> motor face flange
DISC_Y0 = CRADLE_LEN + 8.0                 # drum disc inner face (from plate inner face)
MOUTH_GAP = 3.0
BODY_W = 64.0
DECK_Z, TRAY_Z = 62.0, 200.0
SHELF_L = 110.0


def drum_wheel():
    """Open at the motor side; the motor + SMC sit INSIDE the drum in the cradle.
    Disc with hub clamps the shaft. Printed disc-down (z = axle direction)."""
    R, Ri = DRUM_OD / 2, DRUM_OD / 2 - DRUM_WALL
    disc_z = DISC_Y0 - MOUTH_GAP           # drum local z: 0 = mouth
    w = cyl_z(DRUM_OD, DRUM_W).cut(cyl_z(2 * Ri, DRUM_W + 2, z0=-1))
    w = w.union(cyl_z(2 * Ri, 4, z0=disc_z))
    hub_len = 12.0
    w = w.union(cyl_z(20, hub_len, z0=disc_z + 4))
    for k in range(6):
        a = math.radians(60 * k)
        w = w.cut(cyl_z(16, 6, 28 * math.cos(a), 28 * math.sin(a), disc_z - 1))
    w = w.cut(d_bore_z(hub_len + 6, z0=disc_z - 1))
    for ang in (0, 90):                    # radial set screws (heat-set inserts)
        s = cyl_x(M3_INSERT, 12, x0=0, cz=disc_z + 4 + hub_len / 2)
        w = w.cut(s.rotate((0, 0, 0), (0, 0, 1), ang))
    return w


def drum_motor_cradle():
    """Square sleeve that holds the motor inside the drum. Flange (motor face) on
    the bed; open end bolts to the side plate via 4 corner bosses."""
    so = SLEEVE_IN + 2 * SLEEVE_T
    c = box(so, so, CRADLE_LEN).cut(box(SLEEVE_IN, SLEEVE_IN, CRADLE_LEN, z0=4))
    # flange (z 0..4): Ø22.6 pilot/shaft hole + 4x M3 clearance, THROUGH. Motor screws
    # (M3x8) go in from the bed side; their heads sit in the 8 mm gap to the drum disc,
    # so no counterbore (keeps the full 4 mm under the heads).
    c = nema_face_holes(c, 4, 4, cbore_top=False)
    for sx in (-1, 1):
        for sy in (-1, 1):
            bx, by = sx * (so / 2), sy * (so / 2)
            c = c.union(cyl_z(8, CRADLE_LEN, bx, by)).cut(cyl_z(M3_TAP, 16, bx, by, CRADLE_LEN - 15))
    # cable windows near the open end
    for sx in (-1, 1):
        c = c.cut(box(SLEEVE_T + 2, 20, 14, cx=sx * so / 2, z0=CRADLE_LEN - 18))
    return c


def drum_side_plate():
    """Single side plate (drum is carried by the motor shaft = hub-motor layout).
    Modelled flat: plate X = robot forward, plate Y = robot UP, thickness along Z.
    Axle at (0,0). SMC board accessible through the square window."""
    T = 6.0
    so = SLEEVE_IN + 2 * SLEEVE_T
    p = box(BODY_W, TRAY_Z + 6 + 30, T).translate((0, (TRAY_Z + 6 - 30) / 2, 0))
    p = p.cut(box(SLEEVE_IN - 4, SLEEVE_IN - 4, T + 2, z0=-1))           # SMC window
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl_z(M3_CLR, T + 2, sx * so / 2, sy * so / 2, -1))
            p = p.cut(cyl_z(M3_HEAD_D + 0.4, 3, sx * so / 2, sy * so / 2, -0.01))
    for zz in (DECK_Z + 15, TRAY_Z + 6 - 15):                             # shelf tab screws
        for sx in (-1, 1):
            p = p.cut(cyl_z(M3_CLR, T + 2, sx * 20, zz, -1))
    for yy in range(80, int(TRAY_Z) - 40, 30):                            # lightening
        p = p.cut(box(30, 18, T + 2, cy=yy, z0=-1))
    return p


def drum_mast():
    T = 6.0
    h = TRAY_Z + 6 - DECK_Z
    p = box(BODY_W, h, T).translate((0, DECK_Z + h / 2, 0))
    for zz in (DECK_Z + 15, TRAY_Z + 6 - 15):
        for sx in (-1, 1):
            p = p.cut(cyl_z(M3_CLR, T + 2, sx * 20, zz, -1))
    for yy in range(int(DECK_Z) + 40, int(TRAY_Z) - 30, 30):
        p = p.cut(box(30, 18, T + 2, cy=yy, z0=-1))
    return p


def drum_shelf():
    """Used twice: deck (tabs up, carries the 5x7 cm controller perfboard + IMU)
    and top tray (flipped, tabs down, carries the battery)."""
    T = 5.0
    s = box(BODY_W, SHELF_L, T)
    for y0 in (0, SHELF_L - 5):
        tab = box(BODY_W, 5, 20, cy=y0 + 2.5 - SHELF_L / 2, z0=T)
        s = s.union(tab)
        for sx in (-1, 1):
            s = s.cut(cyl_y(M3_TAP, 7, y0=y0 - SHELF_L / 2 - 1, cx=sx * 20, cz=T + 10))
    for sx in (-1, 1):                 # perfboard bosses (66 x 46 hole pitch)
        for sy in (-1, 1):
            cx, cy = sx * 23, sy * 33
            s = s.union(cyl_z(7, 6, cx, cy, T)).cut(cyl_z(M3_TAP, 12, cx, cy, -1))
    for sy in (-1, 1):                 # strap slots (battery / wiring)
        s = s.cut(box(26, 4, T + 2, cy=sy * 46, z0=-1))
    return s


# ----------------------------------------------------------------- export ----
def export_all():
    os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "step"), exist_ok=True)
    arm, info = furuta_arm()
    parts = {
        "furuta_base": furuta_base(),
        "furuta_column": furuta_column(),
        "furuta_column_top": furuta_column_top(),
        "furuta_motor_cage": furuta_motor_cage(),
        "furuta_arm": arm,
        "furuta_pendulum_hub": furuta_pendulum_hub(),
        "furuta_magnet_cap": furuta_magnet_cap(),
        **{"furuta_pivot_bushing_c%02d" % round(c * 100): furuta_pivot_bushing(c) for c in BUSH_CLRS},
        **{"furuta_pivot_bushing_8_c%02d" % round(c * 100): furuta_pivot_bushing(c, P_SHAFT_D) for c in BUSH_CLRS},
        "furuta_pend_beam": furuta_pend_beam(),
        "furuta_pend_shaft": furuta_pend_shaft(),
        **{"furuta_pend_shaft_625_d%03d" % round(d * 100): furuta_pend_shaft_625(d) for d in SHAFT625_DS},
        "furuta_pend_clip": furuta_pend_clip(),
        "drum_wheel": drum_wheel(),
        "drum_motor_cradle": drum_motor_cradle(),
        "drum_side_plate": drum_side_plate(),
        "drum_mast": drum_mast(),
        "drum_shelf": drum_shelf(),
    }
    for name, wp in parts.items():
        cq.exporters.export(wp, os.path.join(OUT, "stl", name + ".stl"), tolerance=0.05, angularTolerance=0.15)
        cq.exporters.export(wp, os.path.join(OUT, "step", name + ".step"))
        bb = wp.val().BoundingBox()
        print("%-22s %6.1f x %6.1f x %6.1f mm  vol %6.1f cm3" %
              (name, bb.xlen, bb.ylen, bb.zlen, wp.val().Volume() / 1000))
    print("arm geometry:", {k: round(v, 1) for k, v in info.items()})
    return parts


if __name__ == "__main__":
    export_all()
