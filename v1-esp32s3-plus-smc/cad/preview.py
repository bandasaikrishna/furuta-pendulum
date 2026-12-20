"""Assembly previews + interference check (needs: cadquery, trimesh, matplotlib)."""
import os
import numpy as np
import trimesh
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import smc_parts as P

HERE = os.path.dirname(os.path.abspath(__file__))


def mesh(wp, tol=0.4):
    path = "/tmp/_p.stl"
    cq.exporters.export(wp, path, tolerance=tol, angularTolerance=0.4)
    return trimesh.load(path)


def T(m, rot=None, t=(0, 0, 0)):
    m = m.copy()
    if rot:
        axis, deg = rot
        m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(deg), axis))
    m.apply_translation(t)
    return m


def boxm(x0, x1, y0, y1, z0, z1):
    b = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    b.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    return b


def cylm(r, z0, z1, x=0, y=0, axis="z"):
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=32)
    c.apply_translation((0, 0, (z0 + z1) / 2))
    if axis == "y":
        c.apply_transform(trimesh.transformations.rotation_matrix(np.radians(-90), (1, 0, 0)))
    c.apply_translation((x, y, 0))
    return c


def render(items, fname, title, elev=22, azim=-55):
    fig = plt.figure(figsize=(9, 9))
    ax = fig.add_subplot(111, projection="3d")
    allv = []
    for m, col in items:
        tris = m.vertices[m.faces]
        n = m.face_normals
        shade = 0.55 + 0.45 * np.clip(n @ np.array([0.3, -0.5, 0.8]), 0, 1)
        rgb = np.array(matplotlib.colors.to_rgb(col))
        fc = np.clip(shade[:, None] * rgb[None, :], 0, 1)
        ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolor="none"))
        allv.append(m.vertices)
    v = np.vstack(allv)
    c = (v.max(0) + v.min(0)) / 2
    r = (v.max(0) - v.min(0)).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, fname), dpi=110)
    plt.close(fig)


def collide(a, b):
    m = trimesh.collision.CollisionManager()
    m.add_object("a", a)
    return m.in_collision_single(b)


PRINT, DARK, SMC, ROD, TPU = "#e0a030", "#555555", "#2e8b57", "#9ab0c8", "#333344"

# ------------------------------------------------------------------ Furuta --
arm_wp, info = P.furuta_arm()
z_col0 = 22.0
z_top = z_col0 + P.N_COL * P.COL_H
z_cage = z_top + 5
z_plate_top = z_cage + P.CAGE_H + P.CAGE_PLATE
z_face = z_plate_top - P.CAGE_PLATE
z_hub = z_plate_top + 1
ax_z = z_hub + info["AX_Z"]
F = [(mesh(P.furuta_base()), PRINT)]
for i in range(P.N_COL):
    F.append((T(mesh(P.furuta_column()), t=(0, 0, z_col0 + i * P.COL_H)), PRINT))
F.append((T(mesh(P.furuta_column_top()), t=(0, 0, z_top)), PRINT))
F.append((T(mesh(P.furuta_motor_cage()), t=(0, 0, z_cage)), PRINT))
motor = boxm(-21.15, 21.15, -21.15, 21.15, z_face - P.MOTOR_L, z_face)
smcb = boxm(-21, 21, -21, 21, z_face - P.MOTOR_L - 8, z_face - P.MOTOR_L - 4)
F += [(motor, DARK), (smcb, SMC)]
arm = T(mesh(arm_wp), t=(0, 0, z_hub))
F.append((arm, PRINT))
# all-printed pendulum (part +Z -> arm -X, part -Y -> down)
pend = mesh(P.furuta_pendulum_printed())
pend.apply_transform(np.array([[0, 0, -1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float))
pend.apply_translation((info["H_OUT"] + 10.5, 0, ax_z))
F.append((pend, ROD))
hub_x = info["H_OUT"] + 10.5 - P.P_BEAM_T / 2
shaft = cylm(2.5, 0, 1, axis="z")
F.append((boxm(33, 107, -25, 25, z_top + 11, z_top + 12.6), SMC))   # controller perfboard
render(F, "furuta_assembly.png", "Furuta pendulum (generic NEMA17 + SMC on its back)")
print("Furuta: pivot height %.0f mm, pendulum tip %.0f mm above table, pendulum radius %.1f mm" %
      (ax_z, pend.bounds[0][2], hub_x))
print("  arm vs cage collision:", collide(arm, F[P.N_COL + 2][0]))
print("  motor vs cage collision:", collide(motor, F[P.N_COL + 2][0]))

# -------------------------------------------------------------------- Drum --
D = []
plate = T(mesh(P.drum_side_plate()), rot=((1, 0, 0), 90))
cradle = T(T(mesh(P.drum_motor_cradle()), rot=((1, 0, 0), 90)), t=(0, P.CRADLE_LEN, 0))
wheel = T(T(mesh(P.drum_wheel()), rot=((1, 0, 0), -90)), t=(0, P.MOUTH_GAP, 0))
mast = T(T(mesh(P.drum_mast()), rot=((1, 0, 0), 90)), t=(0, P.SHELF_L + 6, 0))
deck = T(mesh(P.drum_shelf()), t=(0, P.SHELF_L / 2, P.DECK_Z))
tray = T(T(mesh(P.drum_shelf()), rot=((1, 0, 0), 180)), t=(0, P.SHELF_L / 2, P.TRAY_Z + 6))
d_motor = boxm(-21.15, 21.15, P.SMC_STACK, P.SMC_STACK + P.MOTOR_L, -21.15, 21.15)
d_smc = boxm(-21, 21, 18, 22, -21, 21)
battery = boxm(-22, 22, 20, 90, P.TRAY_Z + 6, P.TRAY_Z + 6 + 25)
perf = boxm(-25, 25, 20, 90, P.DECK_Z + 11, P.DECK_Z + 12.6)
D += [(plate, PRINT), (cradle, PRINT), (wheel, PRINT), (mast, PRINT),
      (deck, PRINT), (tray, PRINT), (d_motor, DARK), (d_smc, SMC), (battery, "#3060c0"), (perf, SMC)]
render(D, "drum_assembly.png", "Single-wheel drum balancer (motor + SMC inside the drum)", elev=15, azim=-35)
print("Drum: wheel vs cradle collision:", collide(wheel, cradle), "| motor vs cradle:", collide(d_motor, cradle),
      "| deck vs wheel:", collide(deck, wheel), "| wheel vs plate:", collide(wheel, plate))
print("  drum bottom z = %.1f (+~1 mm grip wrap = ground), plate bottom z = %.1f" % (wheel.bounds[0][2], plate.bounds[0][2]))
