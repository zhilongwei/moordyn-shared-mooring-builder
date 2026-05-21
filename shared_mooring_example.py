import argparse
from math import radians, sin

from moordyn_topology import (
    AnchorLine,
    Line,
    LocalPoint,
    MoorDynTopology,
    SemiSubFloater,
    SharedLine,
)

SPACING = 1600.0


def create_anchor_line_template() -> AnchorLine:
    return AnchorLine(
        points=[
            LocalPoint(x=-58.000, y=0.0, z=-14.000),
            LocalPoint(x=-80.970, y=0.0, z=-27.730),
            LocalPoint(x=-741.571, y=0.0, z=-206.297),
            LocalPoint(x=-876.710, y=0.0, z=-243.300),
        ],
        segments=[
            Line(line_type="chain", unstretched_length=30.0, num_segs=20),
            Line(line_type="poly", unstretched_length=681.24, num_segs=80),
            Line(line_type="chain", unstretched_length=140.8, num_segs=100),
        ],
    )


def create_shared_line_template() -> SharedLine:
    return SharedLine(
        points=[
            LocalPoint(x=58.000, y=0.0, z=-14.000),
            LocalPoint(x=200.000, y=0.0, z=-65.000, mass=1.0e5),
            LocalPoint(x=1400.000, y=0.0, z=-65.000, mass=1.0e5),
            LocalPoint(x=1542.000, y=0.0, z=-14.000),
        ],
        segments=[
            Line(line_type="poly", unstretched_length=150.0, num_segs=20),
            Line(line_type="poly", unstretched_length=1169.0, num_segs=150),
            Line(line_type="poly", unstretched_length=150.0, num_segs=20),
        ],
    )


def create_topology(
    floaters: dict[str, tuple[float, float, float]],
) -> MoorDynTopology:
    topology = MoorDynTopology()
    for name, (x, y, yaw) in floaters.items():
        topology.add_floater(SemiSubFloater(name=name, x=x, y=y, yaw_deg=yaw))
    return topology


def build_two_fowts() -> MoorDynTopology:
    anchor_line_template = create_anchor_line_template()
    shared_line_template = create_shared_line_template()

    topology = create_topology(
        {
            "Turbine1": (0.0, 0.0, 180.0),
            "Turbine2": (SPACING, 0.0, 0.0),
        }
    )

    anchor_lines = [
        ("Turbine1", 2, 120.0),
        ("Turbine1", 3, 240.0),
        ("Turbine2", 2, 300.0),
        ("Turbine2", 3, 60.0),
    ]
    for floater_name, pontoon, orientation_deg in anchor_lines:
        topology.add_anchor_line(
            floater_name=floater_name,
            pontoon=pontoon,
            anchor_line=anchor_line_template,
            orientation_deg=orientation_deg,
        )

    topology.add_shared_line(
        floater1_name="Turbine1",
        floater2_name="Turbine2",
        pontoon1=1,
        pontoon2=1,
        shared_line=shared_line_template,
    )
    return topology


def build_three_fowts() -> MoorDynTopology:
    dy = SPACING * sin(radians(60.0))
    anchor_line_template = create_anchor_line_template()
    shared_line_template = create_shared_line_template()

    topology = create_topology(
        {
            "Turbine1": (0.0, 0.0, -30.0),
            "Turbine2": (SPACING, 0.0, -30.0),
            "Turbine3": (SPACING / 2.0, dy, -30.0),
        }
    )

    anchor_lines = [
        ("Turbine1", 2, 270.0),
        ("Turbine1", 1, 150.0),
        ("Turbine2", 2, 270.0),
        ("Turbine2", 3, 30.0),
        ("Turbine3", 1, 150.0),
        ("Turbine3", 3, 30.0),
    ]
    for floater_name, pontoon, orientation_deg in anchor_lines:
        topology.add_anchor_line(
            floater_name=floater_name,
            pontoon=pontoon,
            anchor_line=anchor_line_template,
            orientation_deg=orientation_deg,
        )

    shared_lines = [
        ("Turbine1", "Turbine2", 3, 1),
        ("Turbine1", "Turbine3", 3, 2),
        ("Turbine2", "Turbine3", 1, 2),
    ]
    for floater1_name, floater2_name, pontoon1, pontoon2 in shared_lines:
        topology.add_shared_line(
            floater1_name=floater1_name,
            floater2_name=floater2_name,
            pontoon1=pontoon1,
            pontoon2=pontoon2,
            shared_line=shared_line_template,
        )

    return topology


def build_six_fowts() -> MoorDynTopology:
    dy = SPACING * sin(radians(60.0))
    anchor_line_template = create_anchor_line_template()
    shared_line_template = create_shared_line_template()

    topology = create_topology(
        {
            "Turbine1": (0.0, 0.0, -30.0),
            "Turbine2": (SPACING, 0.0, -30.0),
            "Turbine3": (SPACING * 2.0, 0.0, -30.0),
            "Turbine4": (SPACING / 2.0, dy, -30.0),
            "Turbine5": (SPACING * 3.0 / 2.0, dy, -30.0),
            "Turbine6": (SPACING, dy * 2.0, -30.0),
        }
    )

    anchor_lines = [
        ("Turbine1", 2, 270.0),
        ("Turbine1", 1, 150.0),
        ("Turbine2", 2, 270.0),
        ("Turbine3", 3, 30.0),
        ("Turbine3", 2, 270.0),
        ("Turbine4", 1, 150.0),
        ("Turbine5", 3, 30.0),
        ("Turbine6", 3, 30.0),
        ("Turbine6", 1, 150.0),
    ]
    for floater_name, pontoon, orientation_deg in anchor_lines:
        topology.add_anchor_line(
            floater_name=floater_name,
            pontoon=pontoon,
            anchor_line=anchor_line_template,
            orientation_deg=orientation_deg,
        )

    shared_lines = [
        ("Turbine1", "Turbine2", 3, 1),
        ("Turbine2", "Turbine3", 3, 1),
        ("Turbine4", "Turbine5", 3, 1),
        ("Turbine1", "Turbine4", 3, 2),
        ("Turbine4", "Turbine6", 3, 2),
        ("Turbine2", "Turbine5", 3, 2),
        ("Turbine2", "Turbine4", 1, 2),
        ("Turbine3", "Turbine5", 1, 2),
        ("Turbine5", "Turbine6", 1, 2),
    ]
    for floater1_name, floater2_name, pontoon1, pontoon2 in shared_lines:
        topology.add_shared_line(
            floater1_name=floater1_name,
            floater2_name=floater2_name,
            pontoon1=pontoon1,
            pontoon2=pontoon2,
            shared_line=shared_line_template,
        )

    return topology


BUILDERS = {
    "two": build_two_fowts,
    "three": build_three_fowts,
    "six": build_six_fowts,
}


def run_case(case_name: str, show: bool, write: bool) -> None:
    topology = BUILDERS[case_name]()
    title = f"{case_name.upper()} FOWTS"
    print(f"\n{title}")
    print("=" * len(title))
    print(topology.format_points())
    print(topology.format_lines())

    if write:
        topology.write_sections(f"{case_name}_fowts_sections.txt")

    if show:
        topology.show_topology()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Build MoorDyn topology examples for two, three, or six FOWTs."
    )
    parser.add_argument(
        "case",
        choices=[*BUILDERS, "all"],
        nargs="?",
        default="three",
        help="Example case to run. Defaults to three.",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Show topology plot for each selected case.",
    )
    parser.add_argument(
        "--write",
        action="store_true",
        help="Write POINTS and LINES sections to '<case>_fowts_sections.txt'.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    case_names = list(BUILDERS) if args.case == "all" else [args.case]
    for case_name in case_names:
        run_case(case_name, show=args.show, write=args.write)


if __name__ == "__main__":
    main()
