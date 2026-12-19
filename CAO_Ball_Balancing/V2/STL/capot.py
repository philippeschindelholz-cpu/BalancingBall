"""Capot imprimé 3D — spot LED Lumiluce dans coque de support webcam.
Orientation d'impression : face visible sur le plateau (z=0), colonnes vers le haut.
Repère coque : X = longueur, Y = largeur (Y+ = côté charnière, Y- = côté fenêtre découpée)."""
from manifold3d import Manifold, CrossSection, FillRule
import trimesh, numpy as np

# ---------- Coque ----------
L, H = 71.5, 30.0       # contour extérieur
CX, CY = 7.0, 5.0       # chanfrein des coins (~35°)            [estimé sur photo]
DEPTH, FLOOR, WALL = 18.0, 1.5, 1.5
HOLE_X = 60.0           # entraxe des trous de vis dans le fond
# ---------- Spot ----------
D_FLANGE, D_BODY = 35.0, 32.0
GAP_RIM_FLANGE = 4.0    # jour mesuré entre bord de coque et dessous de collerette
# axe du spot : corps en appui contre la paroi intérieure côté charnière  [hypothèse]
SPOT_Y = (H/2 - WALL) - D_BODY/2          # = -2.5
# ---------- Capot ----------
T_PLATE = GAP_RIM_FLANGE                  # le capot remplit le jour -> spot serré
MARGIN = 2.0                              # débord du capot autour de la collerette
CLR_BODY = 0.4
BOSS_D, PILOT_D, BOSS_GAP = 5.5, 1.8, 0.3 # pilote pour vis autotaraudeuse 2.2
BEVEL = 0.6                               # chanfrein de la face visible

def outline(l, h, cx, cy):
    return [(-l/2+cx, -h/2), (l/2-cx, -h/2), (l/2, -h/2+cy), (l/2, h/2-cy),
            (l/2-cx, h/2), (-l/2+cx, h/2), (-l/2, h/2-cy), (-l/2, -h/2+cy)]

shell2d = CrossSection([outline(L, H, CX, CY)], FillRule.Positive)
disc2d = CrossSection.circle(D_FLANGE/2 + MARGIN, 128).translate([0, SPOT_Y])
clip2d = CrossSection.square([L, 100]).translate([-L/2, H/2 - 100])   # rien au-delà du côté charnière
contour = shell2d + (disc2d ^ clip2d)

plate = contour.offset(-BEVEL, join_type=1).extrude(BEVEL) + \
        contour.extrude(T_PLATE - BEVEL).translate([0, 0, BEVEL])
bore = Manifold.cylinder(T_PLATE + 2, (D_BODY + CLR_BODY)/2, circular_segments=160).translate([0, SPOT_Y, -1])
part = plate - bore

# ---- v2 : 2 perçages M3 à la place des colonnes ----
M3_D = 3.4                                  # passage M3 (mettre 2.5 pour tarauder)
for sx in (-1, 1):
    part = part - Manifold.cylinder(T_PLATE + 2, M3_D/2, circular_segments=32).translate([sx*HOLE_X/2, 0, -1])

# ---- v2 : jupe = lobe circulaire hors coque prolongé de 20 mm vers le bas ----
SKIRT_H = 20.0
lobe2d = (disc2d ^ clip2d) - shell2d
skirt = lobe2d.extrude(SKIRT_H).translate([0, 0, T_PLATE])
skirt = skirt - Manifold.cylinder(SKIRT_H + 2, (D_BODY + CLR_BODY)/2, circular_segments=160).translate([0, SPOT_Y, T_PLATE - 1])
part = part + skirt

# ---- v2 : bossage radial surélevé pour insert M2.5 (serrage du spot) ----
INS_D, BOSS_OD, BOSS_PROUD = 3.6, 8.0, 3.0  # trou insert thermo M2.5 (type Ruthex), saillie du bossage
R_OUT = D_FLANGE/2 + MARGIN                 # rayon extérieur de la jupe (19.5)
z_mid = T_PLATE + SKIRT_H/2
L_B = R_OUT + BOSS_PROUD - (D_BODY/2)       # du corps jusqu'au bout du bossage
boss = Manifold.cylinder(L_B, BOSS_OD/2, circular_segments=48)        # axe Z -> pivoter vers -Y
boss = boss.rotate([90, 0, 0]).translate([0, SPOT_Y - D_BODY/2 - 0.2, z_mid])
part = part + boss
hole = Manifold.cylinder(40, INS_D/2, circular_segments=32).rotate([90, 0, 0]).translate([0, SPOT_Y, z_mid])
part = part - hole
part = part - Manifold.cylinder(T_PLATE + SKIRT_H + 2, (D_BODY + CLR_BODY)/2, circular_segments=160).translate([0, SPOT_Y, -1])

m = part.to_mesh()
mesh = trimesh.Trimesh(np.array(m.vert_properties)[:, :3], np.array(m.tri_verts))
mesh.export("capot_spot_lumiluce_v2.stl")
print(f"SPOT_Y={SPOT_Y}  T_PLATE={T_PLATE}  watertight={mesh.is_watertight}  "
      f"bodies={len(mesh.split())}  vol={mesh.volume/1000:.2f} cm3  bbox={mesh.bounds.round(2).tolist()}")
