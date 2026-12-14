"""Inspect the decision for a single pedestrian forecast."""

import argparse

from robotics_lab.navigation import Object, Planner


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--future-y", type=float, default=-0.2, help="Future lateral position in metres"
    )
    args = parser.parse_args()
    pedestrian = Object(7, (3.0, -1.3), ((3.0, args.future_y),), True)
    route = Planner().plan((2.0, 0.0), (9.0, 0.0), [pedestrian], 0.1)
    print(route)


if __name__ == "__main__":
    main()
