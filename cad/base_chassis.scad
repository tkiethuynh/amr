// ============================================================================
// AMR (Autonomous Mobile Robot) — Parametric Deck 0 Base Chassis
// ============================================================================
// Coordinate convention (matches ROS REP-103 / URDF base_link XY):
//   +X : Forward (rear axle = 0, front Ackermann axle = +137 mm)
//   +Y : Left
//   +Z : Up (in print modes Z=0 is plate bottom; in assembly Z=0 is ground)
//
// Calibrated from docs/chassis/chassis_dimensions_and_specs.jpg,
// motor_dimensions.png, and servo_dimensions.png.
// Designed for single-piece printing on Bambu Lab A1 mini (180 x 180 mm)
// in PETG (or 2-piece M3 lap-joint split via part_mode).
// ============================================================================

/* [Build Selection] */
// Which model to generate ("assembly", "plate_single", "plate_front", "plate_rear")
part_mode = "assembly"; // ["assembly", "plate_single", "plate_front", "plate_rear"]
// Steering preview angle in assembly mode (degrees, +left / -right)
steer_deg = 0; // [-26:1:26]
// Resolution for curved geometry
$fn = 48;

/* [Vehicle Envelope & Kinematics (mm)] */
wheel_diameter      = 65.0;
wheel_width         = 36.0;
wheelbase           = 137.0;  // 65 mm tire + 72 mm inter-tire gap
rear_track          = 146.0;  // 182 mm outer tire width - 36 mm tire width
front_track         = 142.0;  // ~178 mm outer front tire width
front_kingpin_track = 116.0;  // Steering kingpin pivot Y = +/-58 mm
ground_clearance    = 19.0;   // Plate underside height above ground
bumper_tip_x        = 218.5;  // Rear tire (-32.5) to bumper tip (+218.5) = 251.0 mm

/* [Deck 0 Structural Plate Geometry (mm)] */
plate_x_rear        = -18.0;
plate_x_taper_start = 80.0;
plate_x_taper_end   = 102.0;
plate_x_front       = 140.0;  // Total plate length = 158.0 mm
plate_half_w_rear   = 52.0;   // Rear width = 104.0 mm
plate_half_w_front  = 35.0;   // Front width = 70.0 mm
plate_corner_r      = 4.0;
plate_thickness     = 4.0;    // Upgraded stiffness (vs stock ~2.5 mm)
rib_height          = 3.0;    // Stiffening rib on top -> total height 7.0 mm
rib_width           = 3.2;

/* [Fasteners & Print Tolerances (mm)] */
m3_hole_d           = 3.2;    // M3 clearance hole
m3_nut_af           = 5.6;    // M3 hex nut across-flats (+0.1 mm clearance)
m3_nut_depth        = 2.4;    // Underside hex nut trap depth
split_x             = 62.0;   // Optional 2-piece split plane
split_lap_len       = 16.0;   // Overlapping half-lap length (split_x +/- 8 mm)
split_fit_tol       = 0.25;   // FDM XY clearance in lap joint

/* [Hardware Pockets & Subsystems (mm)] */
// 3S 18650 Li-ion pack bay (68 x 56 mm pack footprint, centered at X=54)
bat_cx              = 54.0;
bat_len_x           = 56.0;   // X in [+26, +82]
bat_len_y           = 68.0;   // Y in [-34, +34]
bat_recess_depth    = 1.0;    // Leaves 3.0 mm floor under pack
// Transverse steering servo bay (40 x 20 mm body, 48.5 x 10 mm M3 flange)
servo_cx            = 96.0;   // X in [+85.7, +106.3]
servo_cy            = 0.0;
servo_cut_x         = 20.6;
servo_cut_y         = 40.6;
servo_hole_dx       = 10.0;
servo_hole_dy       = 48.5;

// Derived helpers
wheel_radius = wheel_diameter / 2.0;
total_h      = plate_thickness + rib_height;
m3_nut_d     = m3_nut_af / cos(30);

// ----------------------------------------------------------------------------
// Hole Pattern Coordinates
// ----------------------------------------------------------------------------
// Stock Rear Motor/Gearbox Bulkhead (48.0 x 88.0 mm)
rear_bulkhead_holes = [
    [-13.0, -44.0], [-13.0,  44.0],
    [ 35.0, -44.0], [ 35.0,  44.0]
];

// Stock Mid-Chassis Accessory Pattern (27.8 x 78.7 mm)
mid_accessory_holes = [
    [ 48.0, -39.35], [ 48.0,  39.35],
    [ 75.8, -39.35], [ 75.8,  39.35]
];

// Stock Front Ackermann Steering & Bumper Bulkhead (25.0 x 58.0 mm)
front_bulkhead_holes = [
    [110.0, -29.0], [110.0,  29.0],
    [135.0, -29.0], [135.0,  29.0]
];

// Steering Servo Flange Holes (48.5 x 10.0 mm)
servo_mount_holes = [
    [servo_cx - servo_hole_dx/2, servo_cy - servo_hole_dy/2],
    [servo_cx - servo_hole_dx/2, servo_cy + servo_hole_dy/2],
    [servo_cx + servo_hole_dx/2, servo_cy - servo_hole_dy/2],
    [servo_cx + servo_hole_dx/2, servo_cy + servo_hole_dy/2]
];

// Dedicated Deck 1 M3 Standoff Bosses (clear of stock bulkhead screw heads)
deck1_standoff_holes = [
    [-12.0, -34.0], [-12.0,  34.0],
    [ 62.0, -45.5], [ 62.0,  45.5],
    [122.5, -29.0], [122.5,  29.0]
];

// Split Lap-Joint Clamping Bolts (outer pair shares Deck 1 mid standoffs)
split_joint_holes = [
    [split_x, -45.5], [split_x,  45.5],
    [split_x, -18.0], [split_x,  18.0]
];

// ----------------------------------------------------------------------------
// 2D Profiles & Cutouts
// ----------------------------------------------------------------------------
module chassis_outline_2d() {
    offset(r = plate_corner_r)
        offset(r = -plate_corner_r)
            polygon(points = [
                [plate_x_rear,        -plate_half_w_rear],
                [plate_x_taper_start, -plate_half_w_rear],
                [plate_x_taper_end,   -plate_half_w_front],
                [plate_x_front,       -plate_half_w_front],
                [plate_x_front,        plate_half_w_front],
                [plate_x_taper_end,    plate_half_w_front],
                [plate_x_taper_start,  plate_half_w_rear],
                [plate_x_rear,         plate_half_w_rear]
            ]);
}

module rounded_rect_2d(w, h, r) {
    offset(r = r)
        offset(r = -r)
            square([w, h], center = true);
}

// ----------------------------------------------------------------------------
// Plate Construction (Single-Piece Base)
// ----------------------------------------------------------------------------
module plate_solid_body() {
    union() {
        // Main structural deck
        linear_extrude(height = plate_thickness)
            chassis_outline_2d();

        // Perimeter stiffening rib (notched in 2D at X in [-14.8, +36] side flanks
        // so the stock rear motor/gearbox housing sits flat on the 4 mm plate)
        translate([0, 0, plate_thickness - 0.01])
            linear_extrude(height = rib_height + 0.01)
                difference() {
                    chassis_outline_2d();
                    offset(delta = -rib_width)
                        chassis_outline_2d();
                    for (sy = [-1, 1]) {
                        translate([10.6, sy * (plate_half_w_rear - 1.5)])
                            square([50.8, 10.0], center = true);
                    }
                }

        // Raised mounting pads around servo flange (flush with rib top)
        for (sy = [-1, 1]) {
            translate([servo_cx, servo_cy + sy * (servo_cut_y/2 + 4.5), plate_thickness - 0.01])
                linear_extrude(height = rib_height + 0.01)
                    rounded_rect_2d(servo_cut_x + 2.0, 9.0, 2.0);
        }

        // Deck 1 M3 standoff bosses (flush with rib top)
        for (p = deck1_standoff_holes) {
            translate([p[0], p[1], plate_thickness - 0.01])
                cylinder(d = 8.4, h = rib_height + 0.01);
        }
    }
}

module m3_through_hole(x, y, nut_trap = false) {
    translate([x, y, -0.5])
        cylinder(d = m3_hole_d, h = total_h + 1.5);
    if (nut_trap) {
        translate([x, y, -0.05])
            cylinder(d = m3_nut_d, h = m3_nut_depth + 0.05, $fn = 6);
    }
}

module base_chassis_plate_single(include_split_inner_holes = false) {
    difference() {
        plate_solid_body();

        // 1. Recessed 3S 18650 battery bay (1.0 mm pocket on top face)
        translate([bat_cx, 0, plate_thickness - bat_recess_depth])
            linear_extrude(height = bat_recess_depth + 0.5)
                rounded_rect_2d(bat_len_x, bat_len_y, 3.0);

        // 4x Battery Velcro strap slots (straddling battery flanks)
        for (sx = [-1, 1], sy = [-1, 1]) {
            translate([bat_cx + sx * 15.0, sy * (bat_len_y/2 - 5.5), -0.5])
                linear_extrude(height = plate_thickness + 1.0)
                    rounded_rect_2d(14.0, 3.4, 1.0);
        }

        // 2. Transverse steering servo cutout
        translate([servo_cx, servo_cy, -0.5])
            linear_extrude(height = total_h + 1.5)
                rounded_rect_2d(servo_cut_x, servo_cut_y, 1.5);

        // 3. Wire-routing slots (near rear motor leads and front servo lead)
        for (sy = [-1, 1]) {
            translate([26.0, sy * 41.0, -0.5])
                linear_extrude(height = plate_thickness + 1.0)
                    rounded_rect_2d(6.0, 10.0, 2.0);
        }
        translate([83.8, 28.0, -0.5])
            linear_extrude(height = plate_thickness + 1.0)
                rounded_rect_2d(4.0, 10.0, 1.5);

        // 4. Stock bulkhead mounting holes
        for (p = rear_bulkhead_holes)  m3_through_hole(p[0], p[1], false);
        for (p = mid_accessory_holes)  m3_through_hole(p[0], p[1], false);
        for (p = front_bulkhead_holes) m3_through_hole(p[0], p[1], false);

        // 5. Servo flange mounting holes (underside nut traps)
        for (p = servo_mount_holes)    m3_through_hole(p[0], p[1], true);

        // 6. Deck 1 M3 standoff holes (underside nut traps)
        for (p = deck1_standoff_holes) m3_through_hole(p[0], p[1], true);

        // 7. Optional inner lap-joint bolt holes (for 2-piece split mode)
        if (include_split_inner_holes) {
            for (p = split_joint_holes) m3_through_hole(p[0], p[1], true);
        }
    }
}

// ----------------------------------------------------------------------------
// Optional 2-Piece Interlocking Split (Stepped Half-Lap at split_x)
// ----------------------------------------------------------------------------
module split_half_cutter(keep_front = true) {
    // Splits at split_x with a stepped half-lap across X in [split_x - 8, split_x + 8].
    // Rear piece keeps the bottom half inside the lap; front piece keeps the top half.
    lap_min_x = split_x - split_lap_len/2;
    lap_max_x = split_x + split_lap_len/2;
    mid_z     = (plate_thickness - bat_recess_depth) / 2.0; // 1.5 mm center floor split
    rib_mid_z = total_h / 2.0;                              // 3.5 mm side rib split
    tol       = split_fit_tol;

    if (keep_front) {
        union() {
            // Everything strictly ahead of lap
            translate([lap_max_x, -100, -1])
                cube([200, 200, total_h + 2]);
            // Top half of lap (center battery floor)
            translate([lap_min_x + tol, -36, mid_z + tol/2])
                cube([split_lap_len - tol, 72, total_h + 1]);
            // Top half of lap (side rails)
            for (sy = [-1, 1]) {
                translate([lap_min_x + tol, sy * 36 - (sy < 0 ? 64 : 0), rib_mid_z + tol/2])
                    cube([split_lap_len - tol, 64, total_h + 1]);
            }
        }
    } else {
        union() {
            // Everything strictly behind lap
            translate([-100, -100, -1])
                cube([100 + lap_min_x, 200, total_h + 2]);
            // Bottom half of lap (center battery floor)
            translate([lap_min_x, -36, -1])
                cube([split_lap_len - tol, 72, mid_z + 1 - tol/2]);
            // Bottom half of lap (side rails)
            for (sy = [-1, 1]) {
                translate([lap_min_x, sy * 36 - (sy < 0 ? 64 : 0), -1])
                    cube([split_lap_len - tol, 64, rib_mid_z + 1 - tol/2]);
            }
        }
    }
}

module base_chassis_plate_front() {
    intersection() {
        base_chassis_plate_single(include_split_inner_holes = true);
        split_half_cutter(keep_front = true);
    }
}

module base_chassis_plate_rear() {
    intersection() {
        base_chassis_plate_single(include_split_inner_holes = true);
        split_half_cutter(keep_front = false);
    }
}

// ----------------------------------------------------------------------------
// Reference Hardware Sub-Assemblies (for visual inspection in "assembly" mode)
// ----------------------------------------------------------------------------
module ref_wheel() {
    // Tire (Ø65 x 36 mm) + rim hub
    rotate([90, 0, 0]) {
        color([0.15, 0.15, 0.17])
            difference() {
                cylinder(d = wheel_diameter, h = wheel_width, center = true);
                cylinder(d = 38.0, h = wheel_width + 1.0, center = true);
            }
        color([0.75, 0.77, 0.80])
            cylinder(d = 38.0, h = wheel_width - 4.0, center = true);
        color([0.35, 0.35, 0.38])
            cylinder(d = 10.0, h = wheel_width + 2.0, center = true);
    }
}

module ref_rear_motor(side_sign = 1) {
    // motor_dimensions.png: Ø27.5 x 42.4 mm motor + Ø20.2 Hall encoder disk
    // Positioned transversely above the rear deck (X = +11 mm, Z_axle = 32.5 mm)
    inward = -side_sign;
    translate([11.0, side_sign * 49.0, wheel_radius + 3.0])
        rotate([side_sign * 90, 0, 0]) {
            // Motor can
            color([0.72, 0.74, 0.78])
                cylinder(d = 27.5, h = 42.4);
            // Front boss & shaft toward outer gearbox
            color([0.60, 0.62, 0.66])
                translate([0, 0, -10.0])
                    cylinder(d = 10.0, h = 10.0);
            // Rear Hall encoder PCB + wheel (Ø20.2 mm)
            color([0.10, 0.45, 0.25])
                translate([0, 0, 42.4])
                    cylinder(d = 20.2, h = 2.0);
        }
}

module ref_steering_servo() {
    // servo_dimensions.png: 40 x 20 x 41 mm body, 55 mm flange, spline offset +10.25 mm
    translate([servo_cx, servo_cy, ground_clearance + 1.0]) {
        color([0.12, 0.12, 0.14])
            translate([-10.0, -20.0, 0])
                cube([20.0, 40.0, 41.0]);
        // Mounting flange at Z = 27 mm above servo bottom
        color([0.18, 0.18, 0.20])
            translate([-10.0, -27.5, 27.0])
                cube([20.0, 55.0, 2.5]);
        // Spline shaft (14 mm from top hole -> +10.25 mm from center)
        color([0.85, 0.85, 0.88])
            translate([0, 10.25, 41.0])
                cylinder(d = 6.0, h = 4.5);
    }
    // 4x M3 servo riser spacers connecting Z = plate+rib (26 mm) to flange (47 mm)
    color([0.80, 0.65, 0.25])
        for (p = servo_mount_holes) {
            translate([p[0], p[1], ground_clearance + total_h])
                cylinder(d = 5.5, h = 21.0);
        }
}

module ref_front_bumper() {
    // Foam bumper: narrow center tongue clearing steered front tires, wide blade ahead (X=178..218.5)
    translate([0, 0, ground_clearance + 2.0])
        color([0.18, 0.19, 0.21, 0.90])
            linear_extrude(height = 14.0)
                offset(r = 5.0)
                    offset(r = -5.0)
                        polygon(points = [
                            [130.0, -26.0],
                            [174.0, -26.0],
                            [184.0, -76.0],
                            [208.0, -68.0],
                            [bumper_tip_x, -28.0],
                            [bumper_tip_x,  28.0],
                            [208.0,  68.0],
                            [184.0,  76.0],
                            [174.0,  26.0],
                            [130.0,  26.0]
                        ]);
}

module ref_battery_pack() {
    // 3S 18650 Li-ion pack (56 x 68 x 19 mm) sitting in recessed Deck 0 bay
    translate([bat_cx - bat_len_x/2, -bat_len_y/2, ground_clearance + plate_thickness - bat_recess_depth])
        color([0.10, 0.35, 0.78, 0.80])
            cube([bat_len_x, bat_len_y, 19.0]);
}

module assembly_view() {
    // Printed Deck 0 base plate elevated to ground_clearance (19 mm)
    color([0.92, 0.42, 0.12])
        translate([0, 0, ground_clearance])
            base_chassis_plate_single(false);

    // Rear axle & 127.7 mm spur gear span + dual rear wheels
    color([0.55, 0.57, 0.60])
        translate([0, 0, wheel_radius])
            rotate([90, 0, 0])
                cylinder(d = 6.0, h = rear_track, center = true);
    for (sy = [-1, 1]) {
        // Rear spur gear at Y = +/-61 mm (127.7 mm outer span)
        color([0.85, 0.83, 0.78])
            translate([0, sy * 61.0, wheel_radius])
                rotate([90, 0, 0])
                    cylinder(d = 32.0, h = 5.5, center = true);
        // Rear wheel
        translate([0, sy * (rear_track / 2.0), wheel_radius])
            ref_wheel();
        // Rear motor + encoder
        ref_rear_motor(sy);
    }

    // Front Ackermann steering knuckles + tie rod + steered wheels
    for (sy = [-1, 1]) {
        // Kingpin upright at (137, +/-58)
        color([0.25, 0.27, 0.30])
            translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
                cylinder(d = 12.0, h = 24.0, center = true);
        // Front wheel pivoted around kingpin
        translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
            rotate([0, 0, steer_deg])
                translate([0, sy * ((front_track - front_kingpin_track) / 2.0), 0])
                    ref_wheel();
    }
    // Front tie rod connecting knuckles
    color([0.75, 0.77, 0.80])
        translate([wheelbase - 14.0, 0, wheel_radius - 6.0])
            rotate([90, 0, 0])
                cylinder(d = 4.0, h = front_kingpin_track - 10.0, center = true);

    ref_steering_servo();
    ref_front_bumper();
    ref_battery_pack();
}

// ----------------------------------------------------------------------------
// Dispatcher
// ----------------------------------------------------------------------------
if (part_mode == "assembly") {
    assembly_view();
} else if (part_mode == "plate_single") {
    base_chassis_plate_single(false);
} else if (part_mode == "plate_front") {
    base_chassis_plate_front();
} else if (part_mode == "plate_rear") {
    base_chassis_plate_rear();
}
