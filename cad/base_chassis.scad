// ============================================================================
// AMR (Autonomous Mobile Robot) — Parametric Deck 0 Base Chassis (Rev 2)
// ============================================================================
// Coordinate convention (matches ROS REP-103 / URDF base_link XY):
//   +X : Forward (rear axle = 0, front Ackermann axle = +137 mm)
//   +Y : Left
//   +Z : Up (in print modes Z=0 is plate bottom; in assembly Z=0 is ground)
//
// Calibrated from docs/chassis/chassis_dimensions_and_specs.jpg,
// motor_dimensions.png, and servo_dimensions.png.
// Designed for single-piece printing on Bambu Lab A1 mini (180 x 180 mm)
// in PETG, with an optional support-free vertical dovetail 2-piece split.
// ============================================================================

/* [Build Selection] */
// Which model to generate ("assembly", "plate_single", "plate_front", "plate_rear")
part_mode = "assembly"; // ["assembly", "plate_single", "plate_front", "plate_rear"]
// Steering preview angle in assembly mode (degrees, +left / -right)
steer_deg = 0; // [-25:1:25]
// Resolution for curved geometry
$fn = 48;

/* [Vehicle Envelope & Kinematics (mm)] */
wheel_diameter      = 65.0;
wheel_width         = 36.0;
wheelbase           = 137.0;  // 65 mm tire + 72 mm inter-tire gap
rear_track          = 146.0;  // 182 mm outer tire width - 36 mm tire width
front_track         = 142.0;  // ~178 mm outer front tire width (verify with calipers)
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
plate_thickness     = 4.0;    // Upgraded stiffness (vs stock ~2.0 mm)
rib_height          = 3.0;    // Stiffening rib on top -> rim height 7.0 mm
rib_width           = 3.2;

/* [Fasteners & Print Tolerances (mm)] */
m3_hole_d           = 3.2;    // M3 clearance hole
m3_nut_af           = 5.6;    // M3 hex nut across-flats (+0.1 mm clearance)
m3_nut_depth        = 2.4;    // Underside hex nut trap depth
split_x             = 52.5;   // Vertical dovetail split plane (between strap slots)
split_tenon_len     = 4.0;    // Dovetail protrusion X = 52.5..56.5 mm
split_fit_tol       = 0.20;   // FDM XY radial clearance in vertical dovetail

/* [Hardware Bays & Horizontal Servo Cradle (mm)] */
// 3S 18650 + 40A BMS pack bay (60 x 72 mm pocket centered at X=58)
bat_cx              = 58.0;
bat_len_x           = 60.0;   // X in [+28, +88]
bat_len_y           = 72.0;   // Y in [-36, +36]
bat_recess_depth    = 0.8;    // 3.2 mm floor (2.0 mm above 1.2 mm strap channels)
strap_xs            = [41.0, 64.0]; // Exterior strap slots at Y = +/-38.5 mm

// Horizontal lay-down steering servo (40 x 20 x 41 mm, spline pointing +X)
// Body X in [+96, +137], Y in [-20, +20], Z_local in [4, 24] (Z_ground 23..43 mm)
servo_x_rear        = 96.0;
servo_len_x         = 41.0;   // Body height along +X -> ends at +137 mm
servo_width_y       = 40.0;   // Body width along Y -> +/-20 mm
servo_thick_z       = 20.0;   // Body thickness along Z -> Z_local 4..24 mm
servo_flange_x      = 123.0;  // Flange back face (27 mm from servo bottom at X=96)
servo_bracket_thick = 6.0;    // Vertical bracket X in [117.0, 123.0]
servo_bracket_y_in  = 20.2;   // 0.2 mm side clearance around 40 mm servo body
servo_bracket_y_out = 28.5;   // 2.45 mm inner wall, 2.65 mm outer wall around M3 holes
servo_hole_y        = 24.25;  // 48.5 mm spacing (servo_dimensions.png)
servo_hole_zs       = [9.0, 19.0]; // 10.0 mm spacing centered at Z_local = 14.0 mm

// Derived helpers
wheel_radius = wheel_diameter / 2.0;
total_rim_h  = plate_thickness + rib_height;       // 7.0 mm
total_h      = plate_thickness + servo_thick_z;    // 24.0 mm (top of servo brackets)
m3_nut_d     = m3_nut_af / cos(30);

// ----------------------------------------------------------------------------
// Hole Pattern Coordinates
// ----------------------------------------------------------------------------
// Stock Rear Motor/Gearbox Bulkhead (48.0 x 88.0 mm)
rear_bulkhead_holes = [
    [-13.0, -44.0], [-13.0,  44.0],
    [ 35.0, -44.0], [ 35.0,  44.0]
];

// Stock Mid-Chassis Outboard Pattern (78.7 mm pair at X = +73.9 mm)
mid_accessory_holes = [
    [73.9, -39.35], [73.9, 39.35]
];

// Stock Front Ackermann Steering & Bumper Bulkhead (25.0 x 58.0 mm)
front_bulkhead_holes = [
    [110.0, -29.0], [110.0,  29.0],
    [135.0, -29.0], [135.0,  29.0]
];

// Dedicated Deck 1 M3 Standoff Bosses (clear of motors, servo & front bulkhead)
deck1_standoff_holes = [
    [-12.0, -34.0], [-12.0,  34.0],
    [ 64.0, -46.5], [ 64.0,  46.5],
    [ 98.0, -30.5], [ 98.0,  30.5]
];

// ----------------------------------------------------------------------------
// 2D Profiles & Helpers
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
module servo_bracket_assembly() {
    bx_start = servo_flange_x - servo_bracket_thick; // 117.0 mm
    bw_y     = servo_bracket_y_out - servo_bracket_y_in; // 8.3 mm
    by_mid   = (servo_bracket_y_out + servo_bracket_y_in) / 2.0; // 24.35 mm

    for (sy = [-1, 1]) {
        // Vertical flange bracket: extruded from Z=0 to Z=24.0 mm
        translate([bx_start, sy * by_mid - bw_y/2, 0])
            cube([servo_bracket_thick, bw_y, total_h]);

        // Rear triangular gusset: X in [113.0, 117.0], Y in [20.5, 26.0], Z in [0, 14.0]
        // Clears (110.0, +/-29.0) front bulkhead M3 socket heads by > 4 mm
        gy_in  = 20.5;
        gy_out = 26.0;
        translate([0, sy > 0 ? gy_in : -gy_out, 0])
            rotate([90, 0, 0])
                translate([0, 0, -(gy_out - gy_in)])
                    linear_extrude(height = gy_out - gy_in)
                        polygon(points = [
                            [113.0, 0.0],
                            [bx_start + 0.01, 0.0],
                            [bx_start + 0.01, 14.0],
                            [113.0, plate_thickness]
                        ]);
    }
}

module plate_solid_body() {
    union() {
        // Main structural deck (Z = 0..4.0 mm)
        linear_extrude(height = plate_thickness)
            chassis_outline_2d();

        // Perimeter stiffening rib extruded cleanly from Z=0..7.0 mm (avoids Z=3.99 stitches)
        // Notched at X in [-13.5, +36.0] (strictly ahead of R=4 corner fillet) for rear gearbox
        linear_extrude(height = total_rim_h)
            difference() {
                chassis_outline_2d();
                offset(delta = -rib_width)
                    chassis_outline_2d();
                for (sy = [-1, 1]) {
                    translate([11.25, sy * (plate_half_w_rear - 1.5)])
                        square([49.5, 10.0], center = true);
                }
            }

        // Deck 1 M3 standoff bosses extruded cleanly from Z=0..7.0 mm
        for (p = deck1_standoff_holes) {
            translate([p[0], p[1], 0])
                cylinder(d = 7.6, h = total_rim_h);
        }

        // Horizontal lay-down servo mounting brackets & gussets (Z=0..24.0 mm)
        servo_bracket_assembly();
    }
}

module m3_through_hole(x, y, nut_trap = false) {
    translate([x, y, -0.5])
        cylinder(d = m3_hole_d, h = total_rim_h + 2.0);
    if (nut_trap) {
        translate([x, y, -0.05])
            cylinder(d = m3_nut_d, h = m3_nut_depth + 0.05, $fn = 6);
    }
}

module base_chassis_plate_single() {
    difference() {
        plate_solid_body();

        // 1. Recessed 3S 18650 + BMS battery bay (60 x 72 mm, 0.8 mm pocket)
        translate([bat_cx, 0, plate_thickness - bat_recess_depth])
            linear_extrude(height = bat_recess_depth + 1.0)
                rounded_rect_2d(bat_len_x, bat_len_y, 3.0);

        // 4x Velcro strap slots OUTSIDE battery flanks (Y = +/-38.5 mm) + underside channels
        for (sx = strap_xs) {
            for (sy = [-1, 1]) {
                translate([sx, sy * (bat_len_y/2 + 2.5), -0.5])
                    linear_extrude(height = total_rim_h + 1.5)
                        rounded_rect_2d(9.0, 3.4, 1.0);
            }
            // Underside flush strap channel (Z = -0.1..1.2 mm -> 2.0 mm floor remaining)
            translate([sx, 0, -0.1])
                linear_extrude(height = 1.3)
                    square([9.6, bat_len_y + 6.0], center = true);
        }

        // 2. Horizontal servo flange M3 bolt holes (along X through vertical brackets)
        for (sy = [-1, 1], hz = servo_hole_zs) {
            translate([servo_flange_x - servo_bracket_thick - 1.0, sy * servo_hole_y, hz])
                rotate([0, 90, 0])
                    cylinder(d = m3_hole_d, h = servo_bracket_thick + 2.0);
        }

        // 3. Wire-routing slots (full-height extrusion; clear of rib notch and brackets)
        for (sy = [-1, 1]) {
            translate([20.0, sy * 37.0, -0.5])
                linear_extrude(height = total_rim_h + 1.5)
                    rounded_rect_2d(6.0, 10.0, 2.0);
        }
        // Servo 3-pin JR plug pass-through slot (9.0 x 4.5 mm, 2.0 mm clear of battery bay)
        translate([94.5, 23.5, -0.5])
            linear_extrude(height = total_rim_h + 1.5)
                rounded_rect_2d(9.0, 4.5, 1.5);

        // 4. Stock bulkhead mounting holes
        for (p = rear_bulkhead_holes)  m3_through_hole(p[0], p[1], false);
        for (p = mid_accessory_holes)  m3_through_hole(p[0], p[1], false);
        for (p = front_bulkhead_holes) m3_through_hole(p[0], p[1], false);

        // 5. Deck 1 M3 standoff holes (underside nut traps)
        for (p = deck1_standoff_holes) m3_through_hole(p[0], p[1], true);
    }
}

// ----------------------------------------------------------------------------
// Optional 2-Piece Support-Free Split (Full-Height Vertical Dovetail at split_x)
// ----------------------------------------------------------------------------
module split_rear_mask_2d() {
    union() {
        translate([-200, -200])
            square([200 + split_x, 400]);
        for (sy = [-1, 1]) {
            ym = sy * 18.0;
            polygon(points = [
                [split_x - 0.1,             ym - 5.0],
                [split_x + split_tenon_len, ym - 7.0],
                [split_x + split_tenon_len, ym + 7.0],
                [split_x - 0.1,             ym + 5.0]
            ]);
        }
    }
}

module base_chassis_plate_rear() {
    intersection() {
        base_chassis_plate_single();
        translate([0, 0, -1.0])
            linear_extrude(height = total_h + 4.0)
                split_rear_mask_2d();
    }
}

module base_chassis_plate_front() {
    difference() {
        base_chassis_plate_single();
        translate([0, 0, -1.0])
            linear_extrude(height = total_h + 4.0)
                offset(delta = split_fit_tol)
                    split_rear_mask_2d();
    }
}

// ----------------------------------------------------------------------------
// Reference Hardware Sub-Assemblies (for visual inspection in "assembly" mode)
// ----------------------------------------------------------------------------
module ref_wheel() {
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
    // motor_dimensions.png: Ø27.5 x 42.4 mm motor + Ø20.2 Hall encoder disk + 37.8 mm JST connector
    // Center at Z = wheel_radius + 4.5 = 37.0 mm (bottom at 23.25 mm > 23.0 mm plate top)
    // Encoder connector (10.30 mm radial protrusion beyond motor can) clocked +Z (Z_top = 61.05 mm < 63 mm Deck 1)
    translate([11.0, side_sign * 49.0, wheel_radius + 4.5])
        rotate([side_sign * 90, 0, 0]) {
            // Motor can
            color([0.72, 0.74, 0.78])
                cylinder(d = 27.5, h = 42.4);
            // Front boss & shaft toward outer gearbox
            color([0.60, 0.62, 0.66])
                translate([0, 0, -10.0])
                    cylinder(d = 10.0, h = 10.0);
            // Rear Hall encoder PCB (Ø20.2 mm)
            color([0.10, 0.45, 0.25])
                translate([0, 0, 42.4])
                    cylinder(d = 20.2, h = 2.0);
            // Encoder JST connector header (37.8 mm total height from opposite motor rim -> 24.05 mm from axis)
            color([0.90, 0.90, 0.92])
                translate([-4.0, side_sign > 0 ? 13.75 : -24.05, 42.4])
                    cube([8.0, 10.3, 4.5]);
        }
}

module ref_steering_servo() {
    // servo_dimensions.png: 40 x 20 x 41 mm mounted horizontally atop Deck 0 (Z_ground = 23..43 mm)
    // Output spline points +X at (137..141.5, -10.25, 33.0), swinging vertical horn in Y-Z plane
    z_bot = ground_clearance + plate_thickness; // 23.0 mm
    translate([servo_x_rear, 0, z_bot]) {
        // Servo body (41 x 40 x 20 mm)
        color([0.12, 0.12, 0.14])
            translate([0, -servo_width_y/2, 0])
                cube([servo_len_x, servo_width_y, servo_thick_z]);
        // Mounting flange at X = 123..125.5 mm
        color([0.18, 0.18, 0.20])
            translate([servo_flange_x - servo_x_rear, -27.5, 0])
                cube([2.5, 55.0, servo_thick_z]);
        // Forward spline shaft (+X at Y = -10.25 mm, Z_ground = 33.0 mm)
        color([0.85, 0.85, 0.88])
            translate([servo_len_x, -10.25, servo_thick_z/2])
                rotate([0, 90, 0])
                    cylinder(d = 6.0, h = 4.5);
        // Vertical steering horn swinging in Y-Z plane (12 mm arm radius)
        color([0.85, 0.85, 0.88])
            translate([servo_len_x + 4.5, -10.25, servo_thick_z/2])
                rotate([steer_deg, 0, 0])
                    translate([0, -3.0, -12.0])
                        cube([2.5, 6.0, 15.0]);
    }
}

module ref_front_bumper() {
    // Foam bumper starting cleanly at X = 140.0 mm (no overlap with Deck 0 front edge)
    translate([0, 0, ground_clearance + 2.0])
        color([0.18, 0.19, 0.21, 0.90])
            linear_extrude(height = 14.0)
                offset(r = 5.0)
                    offset(r = -5.0)
                        polygon(points = [
                            [140.0, -26.0],
                            [176.0, -26.0],
                            [184.0, -75.0],
                            [208.0, -68.0],
                            [bumper_tip_x, -28.0],
                            [bumper_tip_x,  28.0],
                            [208.0,  68.0],
                            [184.0,  75.0],
                            [176.0,  26.0],
                            [140.0,  26.0]
                        ]);
}

module ref_battery_pack() {
    // 3S 18650 + BMS pack (58 x 70 x 19 mm inside 60 x 72 mm recessed Deck 0 bay)
    translate([bat_cx - 29.0, -35.0, ground_clearance + plate_thickness - bat_recess_depth])
        color([0.10, 0.35, 0.78, 0.80])
            cube([58.0, 70.0, 19.0]);
}

module assembly_view() {
    // Printed Deck 0 base plate elevated to ground_clearance (19 mm)
    color([0.92, 0.42, 0.12])
        translate([0, 0, ground_clearance])
            base_chassis_plate_single();

    // Rear axle & 127.7 mm spur gear span + dual rear wheels
    color([0.55, 0.57, 0.60])
        translate([0, 0, wheel_radius])
            rotate([90, 0, 0])
                cylinder(d = 6.0, h = rear_track, center = true);
    for (sy = [-1, 1]) {
        color([0.85, 0.83, 0.78])
            translate([0, sy * 61.0, wheel_radius])
                rotate([90, 0, 0])
                    cylinder(d = 32.0, h = 5.5, center = true);
        translate([0, sy * (rear_track / 2.0), wheel_radius])
            ref_wheel();
        ref_rear_motor(sy);
    }

    // Front Ackermann steering knuckles + tie rod + steered wheels
    for (sy = [-1, 1]) {
        color([0.25, 0.27, 0.30])
            translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
                cylinder(d = 12.0, h = 24.0, center = true);
        translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
            rotate([0, 0, steer_deg])
                translate([0, sy * ((front_track - front_kingpin_track) / 2.0), 0])
                    ref_wheel();
    }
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
    base_chassis_plate_single();
} else if (part_mode == "plate_front") {
    base_chassis_plate_front();
} else if (part_mode == "plate_rear") {
    base_chassis_plate_rear();
}
