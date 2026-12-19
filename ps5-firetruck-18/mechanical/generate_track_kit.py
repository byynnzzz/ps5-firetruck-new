"""Millimetre-scale printable tracks for a 3 mm hex drive and 3 mm round idlers.

Dependencies: python -m pip install numpy manifold3d trimesh
Run: python generate_track_kit.py --output ./STL --check
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from math import atan2, cos, degrees, pi, sin, sqrt
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Error, Manifold, OpType


@dataclass(frozen=True)
class Track:
    pitch: float = 10.0
    width: float = 18.0
    teeth: int = 10
    straight_links: int = 21
    pin_height: float = 2.72
    pin_barrel_radius: float = 1.95
    fixed_pin_bore: float = 1.95
    free_pin_bore: float = 2.20
    deck_height: float = 2.18
    hex_bore: float = 3.15
    round_bore: float = 3.30

    @property
    def pitch_radius(self) -> float:
        return self.pitch / (2 * sin(pi / self.teeth))

    @property
    def apothem(self) -> float:
        return self.pitch_radius * cos(pi / self.teeth)

    @property
    def axle_distance(self) -> float:
        return self.straight_links * self.pitch

    @property
    def links_per_side(self) -> int:
        return self.teeth + 2 * self.straight_links

    @property
    def road_wheel_positions(self) -> tuple[float, float, float, float]:
        """Four road wheels that divide the axle span into five equal intervals."""
        step = self.axle_distance / 5
        return -1.5 * step, -0.5 * step, 0.5 * step, 1.5 * step


def contour(points) -> CrossSection:
    return CrossSection([points])


def union(solids) -> Manifold:
    return Manifold.batch_boolean(list(solids), OpType.Add)


def xz_extrusion(section, lo, hi, x=0.0) -> Manifold:
    return section.extrude(hi - lo).rotate((90, 0, 0)).translate((x, hi, 0))


def pin_channel(diameter: float) -> CrossSection:
    """Circular bearing surface with a self-supporting 45 degree roof."""
    radius = diameter / 2
    lower_arc = [
        (radius * cos(angle), radius * sin(angle))
        for angle in np.linspace(3 * pi / 4, 9 * pi / 4, 41)
    ]
    return contour([*lower_arc, (0, radius * sqrt(2))])


def chamfer_rectangle(half_x, half_y, chamfer) -> CrossSection:
    return contour([
        (-half_x + chamfer, -half_y), (half_x - chamfer, -half_y),
        (half_x, -half_y + chamfer), (half_x, half_y - chamfer),
        (half_x - chamfer, half_y), (-half_x + chamfer, half_y),
        (-half_x, half_y - chamfer), (-half_x, -half_y + chamfer),
    ])


def tread_link(track: Track) -> Manifold:
    half_width = track.width / 2
    half_pitch = track.pitch / 2
    deck = chamfer_rectangle(half_pitch - 0.58, half_width, 0.6)
    window = chamfer_rectangle(2.30, 3.55, 0.35)
    center_half_width = 2.76
    outer_lane_start = half_width - 2.55
    # Each link's deck clears the mating link's barrels as the two faces hinge.
    void_inner_edge = half_pitch - track.pin_barrel_radius - 0.26
    fork_clearance = contour([
        (void_inner_edge, -center_half_width - 0.21), (half_pitch + 0.5, -center_half_width - 0.21),
        (half_pitch + 0.5, center_half_width + 0.21), (void_inner_edge, center_half_width + 0.21),
    ])
    outside_void = contour([
        (-half_pitch - 0.5, outer_lane_start - 0.21), (-void_inner_edge, outer_lane_start - 0.21),
        (-void_inner_edge, half_width + 0.5), (-half_pitch - 0.5, half_width + 0.5),
    ])
    body = (deck - window - fork_clearance - outside_void
            - outside_void.mirror((0, 1))).extrude(track.deck_height)

    round_barrel = CrossSection.circle(track.pin_barrel_radius, 64).translate(
        (0, track.pin_height)
    )
    # The sloping outside face connects the barrel to the build plate.
    slope = contour([
        (-1.42, 0), (-0.86, 0), (1.83, 2.69), (1.56, 3.0), (-1.42, 3.0),
    ])
    barrel = round_barrel + slope
    bore_offset = (0, track.pin_height)
    center_barrel = xz_extrusion(
        barrel.mirror((1, 0)), -center_half_width, center_half_width, -half_pitch
    )
    outer_bearings = [
        xz_extrusion(barrel, lower, upper, half_pitch)
        for lower, upper in [(-half_width, -outer_lane_start), (outer_lane_start, half_width)]
    ]
    center_bore = xz_extrusion(
        pin_channel(track.fixed_pin_bore).translate(bore_offset),
        -center_half_width - 0.1, center_half_width + 0.1, -half_pitch,
    )
    outer_bores = [
        xz_extrusion(pin_channel(track.free_pin_bore).translate(bore_offset), lo, hi, half_pitch)
        for lo, hi in [(-half_width - 0.1, -outer_lane_start + 0.1),
                       (outer_lane_start - 0.1, half_width + 0.1)]
    ]
    return union([body, center_barrel, *outer_bearings]) - union([center_bore, *outer_bores])


def bore_cut(aperture, thickness, hexagonal) -> Manifold:
    radius = aperture / (sqrt(3) if hexagonal else 2)
    sides = 6 if hexagonal else 64
    body = Manifold.cylinder(thickness + 0.2, radius, quality=sides).translate((0, 0, -0.1))
    taper = 0.35
    entry = Manifold.cylinder(0.56, radius + taper, radius, sides).translate((0, 0, -0.06))
    exit_ = entry.rotate((180, 0, 0)).translate((0, 0, thickness))
    return union([body, entry, exit_])


WHEEL_WIDTH = 12.30


def rolling_rim(track: Track) -> Manifold:
    half_width = WHEEL_WIDTH / 2
    root = track.apothem - track.pin_barrel_radius - 0.25
    rail = track.apothem + track.pin_height - track.deck_height - 0.18
    hub = Manifold.cylinder(WHEEL_WIDTH, root, quality=96)
    # Two 45-degree shoulders ride on the flat lanes between the hinge barrels.
    # Their outer 0.70 mm sits at the running radius.
    band = 0.70
    rise = rail - root
    high_side = union([
        Manifold.cylinder(rise + 0.05, root - 0.05, rail, 96).translate(
            (0, 0, WHEEL_WIDTH - band - rise - 0.04)
        ),
        Manifold.cylinder(band, rail, quality=96).translate((0, 0, WHEEL_WIDTH - band)),
    ])
    low_side = high_side.rotate((180, 0, 0)).translate((0, 0, 2 * half_width))
    return union([hub, high_side, low_side])


def indexing_tooth(track: Track) -> Manifold:
    root = track.apothem - track.pin_barrel_radius - 0.25
    foot_radius = track.apothem + track.pin_height - track.deck_height - 0.22
    tip_radius = track.apothem + track.pin_height - 0.85
    tooth_foot = contour([
        (root - 0.5, -2.24), (foot_radius, -2.12),
        (foot_radius, 2.12), (root - 0.5, 2.24),
    ])
    tooth_tip = contour([
        (root - 0.5, -2.24), (foot_radius, -2.12),
        (tip_radius - 0.35, -1.75), (tip_radius, -1.42),
        (tip_radius, 1.42), (tip_radius - 0.35, 1.75),
        (foot_radius, 2.12), (root - 0.5, 2.24),
    ])
    axial_center = WHEEL_WIDTH / 2
    foot = tooth_foot.extrude(WHEEL_WIDTH)
    slope = Manifold.batch_hull([
        tooth_foot.extrude(5.9).translate((0, 0, axial_center - 2.95)),
        tooth_tip.extrude(3.0).translate((0, 0, axial_center - 1.50)),
    ])
    return foot + slope


def wheel(track: Track, *, hexagonal=False, indexed=True, aperture=None) -> Manifold:
    rim = rolling_rim(track)
    if indexed:
        tooth = indexing_tooth(track)
        rim = union([rim, *(tooth.rotate((0, 0, i * 360 / track.teeth))
                            for i in range(track.teeth))])
    if aperture is None:
        aperture = track.hex_bore if hexagonal else track.round_bore
    return rim - bore_cut(aperture, WHEEL_WIDTH, hexagonal)


def fit_gauge() -> Manifold:
    plate = chamfer_rectangle(20.5, 5, 1.3).extrude(4.0)
    return plate - union([
        bore_cut(bore, 4.0, is_hex).translate((x, 0, 0))
        for x, bore, is_hex in [(-15, 3.05, True), (-7.5, 3.15, True), (0, 3.25, True),
                                (7.5, 3.20, False), (15, 3.30, False)]
    ])


def link_plate(link, track) -> Manifold:
    return union(
        link.translate(((col - 1.5) * (track.pitch + 5.0), (row - 1) * (track.width + 2.2), 0))
        for row in range(3)
        for col in range(4)
    )


def as_mesh(model: Manifold) -> trimesh.Trimesh:
    if model.status() != Error.NoError or model.is_empty():
        raise ValueError(f"Invalid CAD solid: {model.status()}")
    data = model.to_mesh64()
    return trimesh.Trimesh(data.vert_properties[:, :3], data.tri_verts, process=False)


def export_stl(model, destination, components=1) -> None:
    mesh = as_mesh(model)
    if not mesh.is_volume or len(model.decompose()) != components:
        raise ValueError(f"Unexpected STL mesh topology: {destination.name}")
    mesh.export(destination)
    print(f"{destination.name:32s} {len(mesh.faces):5d} triangles  {mesh.extents.round(2)} mm")


def belt_joint_points(track: Track, phase_degrees: float) -> np.ndarray:
    radius = track.pitch_radius
    half_length = track.axle_distance / 2
    phase = np.deg2rad(phase_degrees)
    half_teeth = track.teeth // 2
    front_angles = np.linspace(-pi / 2, pi / 2, half_teeth + 1) + phase
    rear_angles = front_angles + pi
    front_arc = np.column_stack((half_length + radius * np.cos(front_angles),
                                 radius * np.sin(front_angles)))
    rear_arc = np.column_stack((-half_length + radius * np.cos(rear_angles),
                                radius * np.sin(rear_angles)))
    fraction = np.arange(1, track.straight_links)[:, None] / track.straight_links
    upper = front_arc[-1] + fraction * (rear_arc[0] - front_arc[-1])
    lower = rear_arc[-1] + fraction * (front_arc[0] - rear_arc[-1])
    return np.concatenate((front_arc, upper, rear_arc, lower))


def positioned_links(link, track, phase_degrees=0) -> list[Manifold]:
    joints = belt_joint_points(track, phase_degrees)
    shifted = np.roll(joints, -1, axis=0)
    if not np.allclose(np.linalg.norm(shifted - joints, axis=1), track.pitch):
        raise ValueError("Belt pitch error")
    result = []
    for first, second in zip(joints, shifted):
        tangent = (second - first) / track.pitch
        inward = np.array((-tangent[1], tangent[0]))
        center = (first + second) / 2 - track.pin_height * inward
        angle = degrees(atan2(-tangent[1], tangent[0]))
        result.append(link.rotate((0, angle, 0)).translate((center[0], 0, center[1])))
    return result


def positioned_wheel(solid, track, center_x, phase_degrees=0) -> Manifold:
    phase = phase_degrees - 90 + 180 / track.teeth
    return (solid.rotate((0, 0, phase)).rotate((90, 0, 0))
            .translate((center_x, WHEEL_WIDTH / 2, 0)))


def check_fit(track, link, drive, idler, support) -> None:
    largest_link_overlap = 0.0
    largest_wheel_overlap = 0.0
    half_length = track.axle_distance / 2
    lengths = []
    for angle in np.linspace(-180 / track.teeth, 180 / track.teeth, 37):
        links = positioned_links(link, track, angle)
        bounds = [part.bounding_box() for part in links]
        lengths.append(max(box[3] for box in bounds) - min(box[0] for box in bounds))
        wheels = [
            positioned_wheel(drive, track, -half_length, angle),
            positioned_wheel(idler, track, half_length, angle),
            *(positioned_wheel(support, track, x, angle) for x in track.road_wheel_positions),
        ]
        for index, first in enumerate(links):
            following = links[(index + 1) % len(links)]
            largest_link_overlap = max(largest_link_overlap, (first ^ following).volume())
            for fitted_wheel in wheels:
                largest_wheel_overlap = max(largest_wheel_overlap, (first ^ fitted_wheel).volume())
    print(f"Digital fit — link overlap {largest_link_overlap:.4f} mm³, "
          f"wheel overlap {largest_wheel_overlap:.4f} mm³")
    print(f"Modeled overall belt length through a tooth cycle: "
          f"{min(lengths):.2f}–{max(lengths):.2f} mm")
    if max(largest_link_overlap, largest_wheel_overlap) > 0.01:
        raise ValueError("Nominal geometry interferes over the sampled belt travel")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "STL")
    parser.add_argument("--check", action="store_true", help="Check nominal belt motion digitally.")
    parser.add_argument("--spans", type=int, default=Track().straight_links, help="Number of straight pitches per span.")
    parser.add_argument("--hex-bore", type=float, default=3.15, help="Across flats in mm.")
    parser.add_argument("--fixed-pin-bore", type=float, default=1.95)
    parser.add_argument("--free-pin-bore", type=float, default=2.20)
    args = parser.parse_args()
    track = Track(straight_links=args.spans, hex_bore=args.hex_bore,
                  fixed_pin_bore=args.fixed_pin_bore, free_pin_bore=args.free_pin_bore)
    args.output.mkdir(parents=True, exist_ok=True)
    link = tread_link(track)
    drive = wheel(track, hexagonal=True)
    idler = wheel(track)
    support = wheel(track, indexed=False)
    if args.check:
        check_fit(track, link, drive, idler, support)
    models = [
        ("00-fit-gauge.stl", fit_gauge(), 1),
        ("01-track-link.stl", link, 1),
        ("02-track-links-x12.stl", link_plate(link, track), 12),
        ("03-drive-wheel-hex.stl", drive, 1),
        ("04-front-idler-round.stl", idler, 1),
        ("05-road-wheel-round.stl", support, 1),
        ("fit-options/drive-wheel-hex-3p05.stl", wheel(track, hexagonal=True, aperture=3.05), 1),
        ("fit-options/drive-wheel-hex-3p25.stl", wheel(track, hexagonal=True, aperture=3.25), 1),
    ]
    (args.output / "fit-options").mkdir(exist_ok=True)
    for filename, model, count in models:
        export_stl(model, args.output / filename, count)
    print(f"{track.links_per_side} links per side, {track.axle_distance:g} mm nominal axle centers.")


if __name__ == "__main__":
    main()
