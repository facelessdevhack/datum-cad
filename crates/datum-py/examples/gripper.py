"""Parallel gripper mechanism example using datum's Python bindings (PyO3)."""

from datum import *


def mark(z):
    return move(cylinder(1 * mm, 1 * mm), 0 * mm, 0 * mm, z)


def finger():
    jaw = move(box(16 * mm, 40 * mm, 10 * mm), -8 * mm, -8 * mm, 0 * mm)
    slot = move(box(8.8 * mm, 8.8 * mm, 12 * mm), -4.4 * mm, -4.4 * mm, -1 * mm)
    return jaw - slot


@assembly
def gripper(opening=30 * mm):
    require(opening >= 0 * mm)
    require(opening <= 80 * mm)

    bar = move(box(8 * mm, 8 * mm, 100 * mm), -4 * mm, -4 * mm, 0 * mm)
    base_cap = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, -4 * mm)
    body = fuse(base_cap, bar)

    end_cap = move(box(16 * mm, 16 * mm, 4 * mm), -8 * mm, -8 * mm, 0 * mm)
    left = finger()
    right = finger()

    rail(
        provide(body, "a", Signature("Guide", d=8 * mm), mark(0 * mm)),
        provide(left, "slot", Signature("Guide", d=8.8 * mm), mark(0 * mm)),
        0 * mm,
        40 * mm,
        40 * mm - opening / 2,
    )
    rail(
        provide(body, "b", Signature("Guide", d=8 * mm), mark(50 * mm)),
        provide(right, "slot", Signature("Guide", d=8.8 * mm), mark(0 * mm)),
        0 * mm,
        40 * mm,
        opening / 2,
    )
    glue(
        provide(body, "end", Signature("Guide", d=1 * mm), mark(100 * mm)),
        provide(end_cap, "base", Signature("Guide", d=1 * mm), mark(0 * mm)),
    )

    return assembly(body=body, left=left, right=right, cap=end_cap)


if __name__ == "__main__":
    d = gripper(opening=30 * mm)
    print("Design:", d)
    print("Check:", d.check())
    rep = d.check_assembly()
    print("Assembly:", rep)
    print("Insertion order:", rep.insertion_order)
