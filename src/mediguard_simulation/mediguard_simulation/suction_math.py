"""Pure-Python helpers for the simulated suction gripper (no Webots or ROS imports, so testable).

Rotation matrices are 9-element row-major lists, as returned by Webots' Node.getOrientation().
"""
import math


def mat_vec(R, v):
    return [R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
            R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
            R[6] * v[0] + R[7] * v[1] + R[8] * v[2]]


def mat_t_vec(R, v):
    """Multiply by the transpose (= inverse for a rotation)."""
    return [R[0] * v[0] + R[3] * v[1] + R[6] * v[2],
            R[1] * v[0] + R[4] * v[1] + R[7] * v[2],
            R[2] * v[0] + R[5] * v[1] + R[8] * v[2]]


def mat_mul(A, B):
    return [sum(A[3 * i + k] * B[3 * k + j] for k in range(3)) for i in range(3) for j in range(3)]


def mat_t(A):
    return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]]


def axis_angle(R):
    """Rotation matrix -> [x, y, z, angle] as Webots' rotation field expects."""
    cos = max(-1.0, min(1.0, (R[0] + R[4] + R[8] - 1.0) / 2.0))
    angle = math.acos(cos)
    if angle < 1e-6:
        return [0.0, 0.0, 1.0, 0.0]
    if abs(angle - math.pi) < 1e-3:       # half turn: axis from the diagonal
        x = math.sqrt(max(0.0, (R[0] + 1.0) / 2.0))
        y = math.sqrt(max(0.0, (R[4] + 1.0) / 2.0))
        z = math.sqrt(max(0.0, (R[8] + 1.0) / 2.0))
        if R[1] < 0:
            y = -y
        if R[2] < 0:
            z = -z
        n = math.sqrt(x * x + y * y + z * z) or 1.0
        return [x / n, y / n, z / n, math.pi]
    s = 2.0 * math.sin(angle)
    return [(R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s, angle]


def check_alignment(cup_pos, cup_R, box_pos, box_depth, cup_len,
                    lateral_tol=0.02, depth_tol=0.02, angle_tol=0.2):
    """Is a suction cup (tip cup_len along its local z) on the front face of a box?

    The robot approaches along +x, so the face the cup touches is at box_x - box_depth / 2.
    Returns (ok, lateral_error_m, depth_error_m, angle_error_rad).
    """
    z_axis = [cup_R[2], cup_R[5], cup_R[8]]
    tip = [cup_pos[i] + cup_len * z_axis[i] for i in range(3)]
    face = [box_pos[0] - box_depth / 2.0, box_pos[1], box_pos[2]]
    lateral = math.hypot(tip[1] - face[1], tip[2] - face[2])
    depth = abs(tip[0] - face[0])
    angle = math.acos(max(-1.0, min(1.0, z_axis[0])))     # angle to +x
    return lateral <= lateral_tol and depth <= depth_tol and angle <= angle_tol, lateral, depth, angle


def find_named(node, name):
    """Depth-first search through 'children' / 'endPoint' fields for the node whose name field is `name`."""
    name_field = node.getField('name')
    if name_field is not None and name_field.getTypeName() == 'SFString' and name_field.getSFString() == name:
        return node
    for field_name in ('children', 'endPoint'):
        field = node.getField(field_name)
        if field is None:
            continue
        kind = field.getTypeName()
        if kind == 'MFNode':
            kids = [field.getMFNode(i) for i in range(field.getCount())]
        elif kind == 'SFNode':
            kids = [field.getSFNode()]
        else:
            continue
        for kid in kids:
            if kid is not None:
                found = find_named(kid, name)
                if found is not None:
                    return found
    return None


def list_names(node, depth=0, out=None):
    """All (depth, type, name) triples under a node, for debugging when a node can't be found."""
    out = [] if out is None else out
    name_field = node.getField('name')
    label = name_field.getSFString() if name_field is not None and name_field.getTypeName() == 'SFString' else ''
    out.append((depth, node.getTypeName(), label))
    for field_name in ('children', 'endPoint'):
        field = node.getField(field_name)
        if field is None:
            continue
        kind = field.getTypeName()
        if kind == 'MFNode':
            kids = [field.getMFNode(i) for i in range(field.getCount())]
        elif kind == 'SFNode':
            kids = [field.getSFNode()]
        else:
            continue
        for kid in kids:
            if kid is not None:
                list_names(kid, depth + 1, out)
    return out


def _kids(node):
    kids = []
    for field_name in ('children', 'endPoint'):
        field = node.getField(field_name)
        if field is None:
            continue
        kind = field.getTypeName()
        if kind == 'MFNode':
            kids += [field.getMFNode(i) for i in range(field.getCount())]
        elif kind == 'SFNode':
            kids.append(field.getSFNode())
    return [k for k in kids if k is not None]


def _has_plain_shape(solid):
    """True if the Solid is drawn with a primitive Shape (the arm links use CadShape meshes)."""
    stack = _kids(solid)
    while stack:
        node = stack.pop()
        kind = node.getTypeName()
        if kind == 'Shape':
            return True
        if kind in ('Pose', 'Transform', 'Group'):      # visual wrappers; do not enter other Solids/joints
            stack += _kids(node)
    return False


def find_primitive_solid(root):
    """First Solid below `root` (depth first) whose visual is a plain Shape, e.g. the suction cup."""
    stack = [root]
    while stack:
        node = stack.pop(0)
        if node.getTypeName() == 'Solid' and _has_plain_shape(node):
            return node
        stack = _kids(node) + stack
    return None
