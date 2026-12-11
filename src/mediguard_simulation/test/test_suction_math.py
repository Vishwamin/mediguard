import math

from mediguard_simulation.suction_math import (axis_angle, check_alignment, find_named, find_primitive_solid, list_names,
                                               mat_mul, mat_t, mat_t_vec, mat_vec)

I = [1, 0, 0, 0, 1, 0, 0, 0, 1]


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [c, -s, 0, s, c, 0, 0, 0, 1]


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [c, 0, s, 0, 1, 0, -s, 0, c]


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_transpose_inverts_rotation():
    R = mat_mul(rot_z(0.7), rot_y(-0.4))
    v = [0.3, -0.2, 0.9]
    assert close(mat_t_vec(R, mat_vec(R, v)), v)


def test_axis_angle_roundtrip():
    for R in (rot_z(1.0), rot_y(-0.8), mat_mul(rot_z(0.5), rot_y(0.3)), I):
        x, y, z, a = axis_angle(R)
        # Rodrigues back to a matrix
        c, s, t = math.cos(a), math.sin(a), 1 - math.cos(a)
        back = [t * x * x + c, t * x * y - s * z, t * x * z + s * y,
                t * x * y + s * z, t * y * y + c, t * y * z - s * x,
                t * x * z - s * y, t * y * z + s * x, t * z * z + c]
        assert close(back, R, 1e-7)


def test_axis_angle_half_turn():
    x, y, z, a = axis_angle(rot_z(math.pi))
    assert abs(a - math.pi) < 1e-6 and abs(abs(z) - 1) < 1e-6


# a cup pointing along +x (its local z mapped to world +x)
CUP_R = [0, 0, 1, 0, 1, 0, -1, 0, 0]


def test_alignment_ok_and_refused():
    box = [0.65, 0.10, 0.76]
    face_x = box[0] - 0.03
    cup_pos = [face_x - 0.10, 0.10, 0.76]                     # tip exactly on the face
    ok, lat, dep, ang = check_alignment(cup_pos, CUP_R, box, 0.06, 0.10)
    assert ok and lat < 1e-9 and dep < 1e-9 and ang < 1e-9
    off = [cup_pos[0], cup_pos[1] + 0.03, cup_pos[2]]         # 3 cm sideways -> refused
    assert not check_alignment(off, CUP_R, box, 0.06, 0.10)[0]
    far = [cup_pos[0] - 0.05, cup_pos[1], cup_pos[2]]         # 5 cm short -> refused
    assert not check_alignment(far, CUP_R, box, 0.06, 0.10)[0]
    tilted = mat_mul(rot_z(0.5), CUP_R)                        # pointing 0.5 rad off -> refused
    assert not check_alignment(cup_pos, tilted, box, 0.06, 0.10)[0]


class FakeField:
    def __init__(self, kind, value):
        self.kind, self.value = kind, value

    def getTypeName(self):
        return self.kind

    def getSFString(self):
        return self.value

    def getCount(self):
        return len(self.value)

    def getMFNode(self, i):
        return self.value[i]

    def getSFNode(self):
        return self.value


class FakeNode:
    def __init__(self, type_name, name=None, children=None, end_point=None):
        self.t = type_name
        self.fields = {}
        if name is not None:
            self.fields['name'] = FakeField('SFString', name)
        if children is not None:
            self.fields['children'] = FakeField('MFNode', children)
        if end_point is not None:
            self.fields['endPoint'] = FakeField('SFNode', end_point)

    def getField(self, n):
        return self.fields.get(n)

    def getTypeName(self):
        return self.t


def test_find_named_through_joints():
    cup = FakeNode('Solid', 'suction_cup')
    wrist = FakeNode('Solid', 'wrist_3_link', children=[cup])
    joint = FakeNode('HingeJoint', end_point=wrist)
    arm = FakeNode('Solid', 'upper', children=[joint])
    root = FakeNode('Group', children=[FakeNode('Solid', 'table'), FakeNode('Robot', 'UR5e', children=[arm])])
    assert find_named(root, 'suction_cup') is cup
    assert find_named(root, 'nothing') is None
    assert ('Solid' in [t for _, t, _ in list_names(root)])


def test_find_primitive_solid_skips_cad_links():
    cup = FakeNode('Solid', 'solid6', children=[FakeNode('Pose', children=[FakeNode('Shape')])])
    wrist = FakeNode('Solid', 'solid5', children=[FakeNode('Pose', children=[FakeNode('CadShape')]),
                                                  cup])
    link = FakeNode('Solid', 'solid4', children=[FakeNode('Pose', children=[FakeNode('CadShape')]),
                                                 FakeNode('HingeJoint', end_point=wrist)])
    robot = FakeNode('Robot', 'UR5e', children=[FakeNode('Pose', children=[FakeNode('CadShape')]),
                                                FakeNode('HingeJoint', end_point=link)])
    assert find_primitive_solid(robot) is cup
    assert find_primitive_solid(FakeNode('Robot', 'x', children=[])) is None
