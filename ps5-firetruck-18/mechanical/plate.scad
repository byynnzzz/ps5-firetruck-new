// 70098-style universal plate. All dimensions are in millimetres.
plate_length = 250;
plate_width = 140;
thickness = 4;
pitch = 5;
hole_diameter = 3.2; // Nominal M3 print clearance; measure a printed hole before changing.
corner_clip = 1;
$fn = 40;

function grid_positions(dimension) =
    let (intervals = floor((dimension - 2 * pitch) / pitch))
    [for (i = [0 : intervals]) (i - intervals / 2) * pitch];

half_l = plate_length / 2;
half_w = plate_width / 2;
outline = [
    [-half_l + corner_clip, -half_w], [half_l - corner_clip, -half_w],
    [half_l, -half_w + corner_clip], [half_l, half_w - corner_clip],
    [half_l - corner_clip, half_w], [-half_l + corner_clip, half_w],
    [-half_l, half_w - corner_clip], [-half_l, -half_w + corner_clip],
];

linear_extrude(height = thickness)
    difference() {
        polygon(outline);
        for (x = grid_positions(plate_length), y = grid_positions(plate_width))
            translate([x, y]) circle(d = hole_diameter);
    }
