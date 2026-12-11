"""Generates worlds/mediguard.wbt. Shelf slots follow catalog.json:
   BOX_01..04 = tier 1, 05..08 = tier 2, 09..12 = tier 3 (tier{i//4+1}_pos{i%4+1})."""
import math
import sys

TABLE_TOP = 0.62                      # the UR5e base sits on the table at z=0.62
BOARD_TOPS = [0.70, 0.95, 1.20]       # shelf board surfaces
SHELF_X = 0.65
SLOT_Y = [-0.36, -0.12, 0.12, 0.36]
BOX = (0.06, 0.08, 0.09)
COLORS = [(0.85, 0.25, 0.25), (0.25, 0.55, 0.85), (0.9, 0.75, 0.2)]


def rot_z_then_y(yaw, pitch):
    """Axis-angle of Rz(yaw) * Ry(pitch) (camera: x forward, z up)."""
    def q_mul(a, b):
        w1, x1, y1, z1 = a
        w2, x2, y2, z2 = b
        return (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)
    qz = (math.cos(yaw/2), 0, 0, math.sin(yaw/2))
    qy = (math.cos(pitch/2), 0, math.sin(pitch/2), 0)
    w, x, y, z = q_mul(qz, qy)
    angle = 2 * math.acos(max(-1, min(1, w)))
    s = math.sqrt(max(1e-12, 1 - w*w))
    return x/s, y/s, z/s, angle


def solid(name, pos, size, color, physics=None, extra=""):
    phys = f"\n  physics Physics {{ density -1 mass {physics} }}" if physics else ""
    return f"""Solid {{
  translation {pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor {color[0]} {color[1]} {color[2]} roughness 0.8 metalness 0 }}
      geometry Box {{ size {size[0]} {size[1]} {size[2]} }}
    }}
  ]
  boundingObject Box {{ size {size[0]} {size[1]} {size[2]} }}{phys}
  name "{name}"{extra}
}}
"""


cam = (-1.5, -1.2, 1.5)
target = (0.4, 0.0, 0.9)
dx, dy, dz = (target[i] - cam[i] for i in range(3))
yaw = math.atan2(dy, dx)
pitch = math.atan2(-dz, math.hypot(dx, dy))
ax = rot_z_then_y(yaw, pitch)

out = ["#VRML_SIM R2025a utf8\n",
       """WorldInfo {
  info [ "MediGuard: simulated pharmacy dispensing cell (UR5e is spawned by the launch file)" ]
  title "MediGuard"
  basicTimeStep 10
  contactProperties [
    ContactProperties { material1 "default" material2 "default" coulombFriction [ 1.2 ] bounce 0 }
  ]
}
""",
       f"Viewpoint {{\n  orientation {ax[0]:.5f} {ax[1]:.5f} {ax[2]:.5f} {ax[3]:.5f}\n"
       f"  position {cam[0]} {cam[1]} {cam[2]}\n}}\n",
       "Background { skyColor [ 0.78 0.84 0.9 ] }\n",
       "DirectionalLight { direction -0.4 0.3 -1 intensity 1.4 castShadows FALSE }\n",
       solid("floor", (0.4, 0, -0.01), (4, 4, 0.02), (0.75, 0.75, 0.78)),
       solid("table", (0.35, 0, TABLE_TOP / 2), (1.1, 1.7, TABLE_TOP), (0.55, 0.4, 0.28))]

# shelf: four posts and three boards
for sx in (SHELF_X - 0.13, SHELF_X + 0.13):
    for sy in (-0.55, 0.55):
        out.append(solid(f"post_{sx:.2f}_{sy:.2f}", (sx, sy, (TABLE_TOP + 1.25) / 2),
                         (0.03, 0.03, 1.25 - TABLE_TOP), (0.3, 0.3, 0.32)))
for t, top in enumerate(BOARD_TOPS, 1):
    out.append(solid(f"shelf_board_{t}", (SHELF_X, 0, top - 0.01), (0.25, 1.10, 0.02), (0.6, 0.6, 0.62)))

# boxes
for i in range(12):
    tier, pos = i // 4, i % 4
    z = BOARD_TOPS[tier] + BOX[2] / 2 + 0.001
    out.append("DEF BOX_%02d " % (i + 1) + solid(
        "BOX_%02d" % (i + 1), (SHELF_X, SLOT_Y[pos], z), BOX,
        COLORS[tier], physics=0.1))

# invisible robot whose extern controller (suction_supervisor node) glues a box to the suction cup
out.append('Robot { name "SuctionSupervisor" controller "<extern>" supervisor TRUE }\n')

# dispensing bin (the "chute") on the table, to the robot's side
bx, by = 0.25, -0.62
out.append(solid("chute_floor", (bx, by, TABLE_TOP + 0.01), (0.24, 0.24, 0.02), (0.2, 0.7, 0.3)))
for name, p, s in (("chute_w1", (bx + 0.12, by, TABLE_TOP + 0.07), (0.02, 0.24, 0.12)),
                   ("chute_w2", (bx - 0.12, by, TABLE_TOP + 0.07), (0.02, 0.24, 0.12)),
                   ("chute_w3", (bx, by + 0.12, TABLE_TOP + 0.07), (0.24, 0.02, 0.12)),
                   ("chute_w4", (bx, by - 0.12, TABLE_TOP + 0.07), (0.24, 0.02, 0.12))):
    out.append(solid(name, p, s, (0.2, 0.7, 0.3)))

path = sys.argv[1] if len(sys.argv) > 1 else "worlds/mediguard.wbt"
open(path, "w").write("\n".join(out))
print("wrote", path)
