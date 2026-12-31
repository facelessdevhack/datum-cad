"""Mounting plate example using datum's Python bindings (PyO3)."""

from datum import *


@part
def mounting_plate(width=80 * mm, thickness=5 * mm, hole_diameter=6 * mm):
    require(thickness >= 3 * mm)
    require(width >= 60 * mm)

    plate = centered_box(width, 40 * mm, thickness)
    plate.material = "pla"
    plate.name = "mounting_plate"

    for x in [-width / 2 + 10 * mm, width / 2 - 10 * mm]:
        plate -= hole(diameter=hole_diameter, depth=thickness + 2 * mm, at=(x, 0 * mm))

    obligation(mass(plate) <= 50 * g)
    return plate


if __name__ == "__main__":
    d = mounting_plate()
    print("Design:", d)
    print("Check:", d.check())
    print("Verify:", d.verify())
    print("Parameters:", d.parameters)
    print("Tracked bindings:")
    for b in d.bindings:
        if b.expr:
            print(f"  {b.slot} = {b.expr}  (from {b.file}:{b.line})")

    print("Lookup top face (0, 0, 5):")
    for hit in d.lookup(0 * mm, 0 * mm, 5 * mm):
        print(" ", hit)

    print("Lookup right hole wall (33, 0, 2.5):")
    for hit in d.lookup(33 * mm, 0 * mm, 2.5 * mm):
        print(" ", hit)
