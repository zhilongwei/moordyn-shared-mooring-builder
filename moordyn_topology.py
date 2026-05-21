from dataclasses import dataclass, field
from math import atan2, cos, degrees, hypot, isclose, radians, sin
from pathlib import Path
from typing import ClassVar


@dataclass
class LocalPoint:
    x: float
    y: float
    z: float
    mass: float = 0.0
    volume: float = 0.0
    cda: float = 0.0
    ca: float = 0.0
    id: int | None = None


@dataclass
class Point:
    point_type: str
    x: float
    y: float
    z: float
    attachment: str | None = None
    mass: float = 0.0
    volume: float = 0.0
    cda: float = 0.0
    ca: float = 0.0
    id: int | None = None


@dataclass
class Line:
    line_type: str
    unstretched_length: float
    num_segs: int
    outputs: str = "-"
    id: int | None = None
    start_point_id: int | None = None
    end_point_id: int | None = None


@dataclass
class AnchorLine:
    points: list[LocalPoint]
    segments: list[Line]
    direction_deg: float = 180.0

    def __post_init__(self):
        if len(self.points) != len(self.segments) + 1:
            raise ValueError(
                "Number of points must be one more than number of segments, "
                f"got {len(self.points)} points and {len(self.segments)} segments"
            )

        if len(self.points) < 2:
            raise ValueError("AnchorLine must contain at least two points.")


@dataclass
class SharedLine:
    points: list[LocalPoint]
    segments: list[Line]
    direction_deg: float = 0.0

    def __post_init__(self):
        if len(self.points) != len(self.segments) + 1:
            raise ValueError(
                "Number of points must be one more than number of segments, "
                f"got {len(self.points)} points and {len(self.segments)} segments"
            )

        if len(self.points) < 2:
            raise ValueError("SharedLine must contain at least two points.")


@dataclass
class PlacedAnchorLine:
    floater_name: str
    pontoon: int
    orientation_deg: float
    point_ids: list[int]
    line_ids: list[int]
    id: int | None = None


@dataclass
class PlacedSharedLine:
    floater1_name: str
    floater2_name: str
    pontoon1: int
    pontoon2: int
    point_ids: list[int]
    line_ids: list[int]
    id: int | None = None


@dataclass
class SemiSubFloater:
    name: str
    x: float
    y: float
    yaw_deg: float = 0.0

    fairlead_radius: float = 58.0
    fairlead_z: float = -14.0
    anchor_line_ids: list[int] = field(default_factory=list)
    shared_line_ids: list[int] = field(default_factory=list)
    pontoon_angles_deg: ClassVar[tuple[float, float, float]] = (
        180.0,
        300.0,
        60.0,
    )

    def pontoon_global_angle(self, pontoon: int) -> float:
        self._check_pontoon(pontoon)
        return self.pontoon_angles_deg[pontoon - 1] + self.yaw_deg

    def fairlead_global_xyz(self, pontoon: int) -> tuple[float, float, float]:
        self._check_pontoon(pontoon)
        angle_rad = radians(self.pontoon_global_angle(pontoon))
        x = self.x + self.fairlead_radius * cos(angle_rad)
        y = self.y + self.fairlead_radius * sin(angle_rad)
        z = self.fairlead_z
        return (x, y, z)

    def _check_pontoon(self, pontoon: int) -> None:
        if not (1 <= pontoon <= 3):
            raise ValueError(f"Pontoon index must be between 1 and 3, got {pontoon}")


@dataclass
class MoorDynTopology:
    floaters: dict[str, SemiSubFloater] = field(default_factory=dict)
    points: list[Point] = field(default_factory=list)
    lines: list[Line] = field(default_factory=list)
    anchor_lines: list[PlacedAnchorLine] = field(default_factory=list)
    shared_lines: list[PlacedSharedLine] = field(default_factory=list)

    def add_floater(self, floater: SemiSubFloater) -> None:
        if floater.name in self.floaters:
            raise ValueError(f"Floater with name '{floater.name}' already exists")
        self.floaters[floater.name] = floater

    @staticmethod
    def transform_local_to_global(
        point: LocalPoint,
        global_origin: tuple[float, float, float],
        rotation_deg: float = 0.0,
        local_origin: LocalPoint | None = None,
        scale_xy: float = 1.0,
    ) -> tuple[float, float, float]:
        local_origin = local_origin or LocalPoint(0.0, 0.0, 0.0)
        dx = point.x - local_origin.x
        dy = point.y - local_origin.y
        dz = point.z - local_origin.z

        rotation_rad = radians(rotation_deg)
        x = global_origin[0] + scale_xy * (
            dx * cos(rotation_rad) - dy * sin(rotation_rad)
        )
        y = global_origin[1] + scale_xy * (
            dx * sin(rotation_rad) + dy * cos(rotation_rad)
        )
        z = global_origin[2] + dz
        return (x, y, z)

    @staticmethod
    def transform_global_to_floater_local(
        point: Point,
        floater: SemiSubFloater,
    ) -> tuple[float, float, float]:
        yaw_rad = radians(floater.yaw_deg)
        dx = point.x - floater.x
        dy = point.y - floater.y

        x = dx * cos(yaw_rad) + dy * sin(yaw_rad)
        y = -dx * sin(yaw_rad) + dy * cos(yaw_rad)
        z = point.z
        return (x, y, z)

    @staticmethod
    def _format_coordinate(value: float) -> float:
        if abs(value) < 5e-4:
            return 0.0
        return value

    @staticmethod
    def _display_floater_name(name: str) -> str:
        prefix = "Turbine"
        if name.startswith(prefix) and name[len(prefix) :].isdigit():
            return f"T{name[len(prefix) :]}"
        return name

    def add_anchor_line(
        self,
        floater_name: str,
        pontoon: int,
        anchor_line: AnchorLine,
        orientation_deg: float,
    ) -> PlacedAnchorLine:
        if floater_name not in self.floaters:
            raise ValueError(f"Floater with name '{floater_name}' does not exist")

        floater = self.floaters[floater_name]
        rotation_deg = orientation_deg - anchor_line.direction_deg
        point_ids: list[int] = []
        line_ids: list[int] = []

        for point_index, local_point in enumerate(anchor_line.points):
            x, y, z = self.transform_local_to_global(
                point=local_point,
                global_origin=(floater.x, floater.y, 0.0),
                rotation_deg=rotation_deg,
            )

            if point_index == 0:
                point_type = "Vessel"
                attachment = floater_name
                # The first point should be at the fairlead
                expected_fairlead_xyz = floater.fairlead_global_xyz(pontoon)
                if all(
                    isclose(actual, expected, abs_tol=1e-3)
                    for actual, expected in zip(
                        (x, y, z), expected_fairlead_xyz, strict=True
                    )
                ):
                    x, y, z = expected_fairlead_xyz
                else:
                    raise ValueError(
                        f"First point of anchor line must be at the fairlead of "
                        f"floater '{floater_name}' pontoon {pontoon}, expected "
                        f"{expected_fairlead_xyz} but got {(x, y, z)}"
                    )
            elif point_index == len(anchor_line.points) - 1:
                point_type = "Fixed"
                attachment = None
            else:
                point_type = "Free"
                attachment = None

            point = Point(
                point_type=point_type,
                x=x,
                y=y,
                z=z,
                attachment=attachment,
                mass=local_point.mass,
                volume=local_point.volume,
                cda=local_point.cda,
                ca=local_point.ca,
                id=len(self.points) + 1,
            )
            self.points.append(point)
            point_ids.append(point.id)

        for segment_index, segment in enumerate(anchor_line.segments):
            line = Line(
                line_type=segment.line_type,
                unstretched_length=segment.unstretched_length,
                num_segs=segment.num_segs,
                outputs=segment.outputs,
                id=len(self.lines) + 1,
                start_point_id=point_ids[segment_index],
                end_point_id=point_ids[segment_index + 1],
            )
            self.lines.append(line)
            line_ids.append(line.id)

        placed_anchor_line = PlacedAnchorLine(
            floater_name=floater_name,
            pontoon=pontoon,
            orientation_deg=orientation_deg,
            point_ids=point_ids,
            line_ids=line_ids,
            id=len(self.anchor_lines) + 1,
        )
        self.anchor_lines.append(placed_anchor_line)
        floater.anchor_line_ids.append(placed_anchor_line.id)
        return placed_anchor_line

    def add_shared_line(
        self,
        floater1_name: str,
        floater2_name: str,
        pontoon1: int,
        pontoon2: int,
        shared_line: SharedLine,
    ) -> PlacedSharedLine:
        if floater1_name not in self.floaters:
            raise ValueError(f"Floater with name '{floater1_name}' does not exist")
        if floater2_name not in self.floaters:
            raise ValueError(f"Floater with name '{floater2_name}' does not exist")
        if floater1_name == floater2_name:
            raise ValueError("Shared lines must connect two different floaters")

        floater1 = self.floaters[floater1_name]
        floater2 = self.floaters[floater2_name]
        fairlead1_xyz = floater1.fairlead_global_xyz(pontoon1)
        fairlead2_xyz = floater2.fairlead_global_xyz(pontoon2)
        local_start = shared_line.points[0]
        local_end = shared_line.points[-1]

        local_dx = local_end.x - local_start.x
        local_dy = local_end.y - local_start.y
        local_length_xy = hypot(local_dx, local_dy)
        if local_length_xy == 0.0:
            raise ValueError(
                "SharedLine first and last points must have different XY coordinates"
            )

        global_dx = fairlead2_xyz[0] - fairlead1_xyz[0]
        global_dy = fairlead2_xyz[1] - fairlead1_xyz[1]
        global_length_xy = hypot(global_dx, global_dy)
        if global_length_xy == 0.0:
            raise ValueError("Shared line fairleads must have different XY coordinates")

        local_direction_deg = degrees(atan2(local_dy, local_dx))
        global_direction_deg = degrees(atan2(global_dy, global_dx))
        rotation_deg = global_direction_deg - local_direction_deg
        scale_xy = global_length_xy / local_length_xy
        point_ids: list[int] = []
        line_ids: list[int] = []

        for point_index, local_point in enumerate(shared_line.points):
            x, y, z = self.transform_local_to_global(
                point=local_point,
                global_origin=fairlead1_xyz,
                rotation_deg=rotation_deg,
                local_origin=local_start,
                scale_xy=scale_xy,
            )

            if point_index == 0:
                point_type = "Vessel"
                attachment = floater1_name
                if all(
                    isclose(actual, expected, abs_tol=1e-3)
                    for actual, expected in zip((x, y, z), fairlead1_xyz, strict=True)
                ):
                    x, y, z = fairlead1_xyz
                else:
                    raise ValueError(
                        f"First point of shared line must be at the fairlead of "
                        f"floater '{floater1_name}' pontoon {pontoon1}, expected "
                        f"{fairlead1_xyz} but got {(x, y, z)}"
                    )
            elif point_index == len(shared_line.points) - 1:
                point_type = "Vessel"
                attachment = floater2_name
                if all(
                    isclose(actual, expected, abs_tol=1e-3)
                    for actual, expected in zip((x, y, z), fairlead2_xyz, strict=True)
                ):
                    x, y, z = fairlead2_xyz
                else:
                    raise ValueError(
                        f"Last point of shared line must be at the fairlead of "
                        f"floater '{floater2_name}' pontoon {pontoon2}, expected "
                        f"{fairlead2_xyz} but got {(x, y, z)}"
                    )
            else:
                point_type = "Free"
                attachment = None

            point = Point(
                point_type=point_type,
                x=x,
                y=y,
                z=z,
                attachment=attachment,
                mass=local_point.mass,
                volume=local_point.volume,
                cda=local_point.cda,
                ca=local_point.ca,
                id=len(self.points) + 1,
            )
            self.points.append(point)
            point_ids.append(point.id)

        for segment_index, segment in enumerate(shared_line.segments):
            line = Line(
                line_type=segment.line_type,
                unstretched_length=segment.unstretched_length,
                num_segs=segment.num_segs,
                outputs=segment.outputs,
                id=len(self.lines) + 1,
                start_point_id=point_ids[segment_index],
                end_point_id=point_ids[segment_index + 1],
            )
            self.lines.append(line)
            line_ids.append(line.id)

        placed_shared_line = PlacedSharedLine(
            floater1_name=floater1_name,
            floater2_name=floater2_name,
            pontoon1=pontoon1,
            pontoon2=pontoon2,
            point_ids=point_ids,
            line_ids=line_ids,
            id=len(self.shared_lines) + 1,
        )
        self.shared_lines.append(placed_shared_line)
        floater1.shared_line_ids.append(placed_shared_line.id)
        floater2.shared_line_ids.append(placed_shared_line.id)
        return placed_shared_line

    def plot_topology(
        self,
        show: bool = True,
        ax=None,
        line_type_colors: dict[str, str] | None = None,
        show_point_ids: bool = False,
    ):
        """Plot the topology in plan view with a simple semi-sub floater sketch."""
        import matplotlib.pyplot as plt

        if ax is None:
            fig, ax = plt.subplots(figsize=(10, 8))
        else:
            fig = ax.figure
        fig.patch.set_facecolor("white")
        ax.set_facecolor("#fbfbfb")

        labeled: set[str] = set()

        def label_once(label: str) -> str:
            if label in labeled:
                return "_nolegend_"
            labeled.add(label)
            return label

        point_by_id: dict[int, Point] = {}
        for point in self.points:
            if point.id is None:
                raise ValueError("Point ID cannot be None when plotting topology")
            point_by_id[point.id] = point

        default_line_colors = {
            "chain": "tab:orange",
            "poly": "tab:blue",
            "nylon": "tab:green",
            "wire": "tab:red",
        }
        colors = default_line_colors | (line_type_colors or {})
        palette = plt.rcParams["axes.prop_cycle"].by_key()["color"]
        for index, line_type in enumerate(
            sorted({line.line_type for line in self.lines})
        ):
            colors.setdefault(line_type, palette[index % len(palette)])

        all_x: list[float] = []
        all_y: list[float] = []

        for line in self.lines:
            if line.id is None:
                raise ValueError("Line ID cannot be None when plotting topology")
            if line.start_point_id is None or line.end_point_id is None:
                raise ValueError(
                    f"Line {line.id} must have both start and end point IDs "
                    "when plotting topology"
                )

            start_point = point_by_id[line.start_point_id]
            end_point = point_by_id[line.end_point_id]
            all_x.extend([start_point.x, end_point.x])
            all_y.extend([start_point.y, end_point.y])
            ax.plot(
                [start_point.x, end_point.x],
                [start_point.y, end_point.y],
                color=colors[line.line_type],
                linewidth=2.2,
                alpha=0.9,
                solid_capstyle="round",
                zorder=2,
                label=label_once(line.line_type),
            )

        mass_points = [point for point in self.points if point.mass != 0.0]
        mass_point_ids = {point.id for point in mass_points}

        for point_type, marker, color in (("Fixed", "^", "#d62728"),):
            points = [
                point
                for point in self.points
                if point.point_type == point_type and point.id not in mass_point_ids
            ]
            if not points:
                continue

            ax.scatter(
                [point.x for point in points],
                [point.y for point in points],
                marker=marker,
                s=32,
                facecolors=color,
                edgecolors="#222222",
                linewidths=0.8,
                zorder=5,
                label=label_once("anchor point"),
            )

            if show_point_ids:
                for point in points:
                    ax.text(point.x, point.y, str(point.id), fontsize=8)

        if mass_points:
            ax.scatter(
                [point.x for point in mass_points],
                [point.y for point in mass_points],
                marker="o",
                s=38,
                facecolors="#111111",
                edgecolors="#111111",
                linewidths=0.8,
                zorder=6,
                label=label_once("Lumped mass"),
            )

            if show_point_ids:
                for point in mass_points:
                    ax.text(point.x, point.y, str(point.id), fontsize=8)

        for floater in self.floaters.values():
            all_x.append(floater.x)
            all_y.append(floater.y)
            for pontoon in range(1, 4):
                fairlead_x, fairlead_y, _ = floater.fairlead_global_xyz(pontoon)
                all_x.append(fairlead_x)
                all_y.append(fairlead_y)

        if all_x and all_y:
            span = max(max(all_x) - min(all_x), max(all_y) - min(all_y), 1.0)
        else:
            span = 1.0
        leg_linewidth = max(2.5, min(4.5, 0.004 * span))
        label_offset = max(0.04 * span, 1.35 * SemiSubFloater.fairlead_radius)

        for floater in self.floaters.values():
            ax.text(
                floater.x,
                floater.y + label_offset,
                self._display_floater_name(floater.name),
                fontsize=10,
                weight="bold",
                color="#222222",
                ha="center",
                va="bottom",
                zorder=6,
            )

            for pontoon in range(1, 4):
                fairlead_x, fairlead_y, _ = floater.fairlead_global_xyz(pontoon)
                ax.plot(
                    [floater.x, fairlead_x],
                    [floater.y, fairlead_y],
                    color="#4a4a4a",
                    linewidth=leg_linewidth,
                    solid_capstyle="round",
                    zorder=4,
                    label="_nolegend_",
                )

        if all_x and all_y:
            pad = max(0.08 * span, 50.0)
            ax.set_xlim(min(all_x) - pad, max(all_x) + pad)
            ax.set_ylim(min(all_y) - pad, max(all_y) + pad)

        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_title("Mooring Design")
        ax.grid(True, linestyle=":", linewidth=0.7, color="0.8")
        for spine in ax.spines.values():
            spine.set_color("0.65")
        handles, _ = ax.get_legend_handles_labels()
        if handles:
            ax.legend(
                loc="upper left",
                bbox_to_anchor=(1.02, 1.0),
                borderaxespad=0.0,
            )
            fig.tight_layout()

        if show:
            plt.show()

        return fig, ax

    def show_topology(self, **kwargs):
        kwargs.pop("show", None)
        return self.plot_topology(show=True, **kwargs)

    def format_points(self) -> str:
        headers = [
            "ID",
            "Attachment",
            "X",
            "Y",
            "Z",
            "Mass",
            "Volume",
            "CdA",
            "Ca",
        ]
        units = [
            "(#)",
            "(word/ID)",
            "(m)",
            "(m)",
            "(m)",
            "(kg)",
            "(m^3)",
            "(m^2)",
            "(-)",
        ]
        alignments = [">", "<", ">", ">", ">", ">", ">", ">", ">"]
        data_rows: list[list[str]] = []

        for point in self.points:
            if point.id is None:
                raise ValueError("Point ID cannot be None when formatting points")

            attachment = (
                point.attachment if point.attachment is not None else point.point_type
            )
            x = point.x
            y = point.y
            z = point.z
            if point.point_type == "Vessel":
                if point.attachment is None or point.attachment not in self.floaters:
                    raise ValueError(
                        f"Vessel point {point.id} must be attached to a known floater"
                    )
                x, y, z = self.transform_global_to_floater_local(
                    point,
                    self.floaters[point.attachment],
                )
            x = self._format_coordinate(x)
            y = self._format_coordinate(y)
            z = self._format_coordinate(z)

            data_rows.append(
                [
                    str(point.id),
                    attachment,
                    f"{x:.3f}",
                    f"{y:.3f}",
                    f"{z:.3f}",
                    f"{point.mass:.3g}",
                    f"{point.volume:.3g}",
                    f"{point.cda:.3g}",
                    f"{point.ca:.3g}",
                ]
            )

        widths = [
            max(
                len(headers[index]),
                len(units[index]),
                *(len(row[index]) for row in data_rows),
            )
            for index in range(len(headers))
        ]

        def format_row(row: list[str]) -> str:
            return "  ".join(
                f"{value:{alignments[index]}{widths[index]}}"
                for index, value in enumerate(row)
            )

        header = format_row(headers)
        rows = [
            f"{' POINTS ':-^{len(header)}}",
            header,
            format_row(units),
        ]
        rows.extend(format_row(row) for row in data_rows)

        return "\n".join(rows)

    def format_lines(self) -> str:
        headers = [
            "ID",
            "LineType",
            "AttachA",
            "AttachB",
            "UnstrLen",
            "NumSegs",
            "LineOutputs",
        ]
        units = ["(#)", "(name)", "(ID)", "(ID)", "(m)", "(-)", "(-)"]
        alignments = [">", "<", ">", ">", ">", ">", "<"]
        data_rows: list[list[str]] = []

        for line in self.lines:
            if line.id is None:
                raise ValueError("Line ID cannot be None when formatting lines")
            if line.start_point_id is None or line.end_point_id is None:
                raise ValueError(
                    f"Line {line.id} must have both start and end point IDs "
                    "when formatting lines"
                )

            data_rows.append(
                [
                    str(line.id),
                    line.line_type,
                    str(line.start_point_id),
                    str(line.end_point_id),
                    f"{line.unstretched_length:.3f}",
                    str(line.num_segs),
                    line.outputs,
                ]
            )

        widths = [
            max(
                len(headers[index]),
                len(units[index]),
                *(len(row[index]) for row in data_rows),
            )
            for index in range(len(headers))
        ]

        def format_row(row: list[str]) -> str:
            return "  ".join(
                f"{value:{alignments[index]}{widths[index]}}"
                for index, value in enumerate(row)
            )

        header = format_row(headers)
        rows = [
            f"{' LINES ':-^{len(header)}}",
            header,
            format_row(units),
        ]
        rows.extend(format_row(row) for row in data_rows)

        return "\n".join(rows)

    def write_sections(self, filename: str | Path) -> None:
        filename = Path(filename)
        filename.write_text(
            self.format_points() + "\n" + self.format_lines() + "\n",
            encoding="utf-8",
        )
