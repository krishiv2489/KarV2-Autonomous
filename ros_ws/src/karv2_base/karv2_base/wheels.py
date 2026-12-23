"""Fixed wheel array ABI. Logical positive means forward on either side."""
from types import MappingProxyType

WHEEL_ORDER = ("FL", "FR", "RL", "RR")
FL, FR, RL, RR = range(len(WHEEL_ORDER))
WHEEL_MASKS = MappingProxyType({
    **{name: 1 << i for i, name in enumerate(WHEEL_ORDER)},
    "ALL": (1 << len(WHEEL_ORDER)) - 1,
})
_AXLE = {"F": "front", "R": "rear"}
_SIDE = {"L": "left", "R": "right"}
WHEEL_JOINT_NAMES = tuple(
    f"{_AXLE[axle]}_{_SIDE[side]}_wheel_joint" for axle, side in WHEEL_ORDER
)


def by_side(left, right):
    return tuple(left if name.endswith("L") else right for name in WHEEL_ORDER)


def side_means(values):
    return (values[FL] + values[RL]) / 2, (values[FR] + values[RR]) / 2
