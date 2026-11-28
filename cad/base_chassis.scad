// ============================================================================
// AMR (Autonomous Mobile Robot) — Parametric Deck 0 Base Chassis (Deck 0 CAD v1.6)
// ============================================================================
// Coordinate convention (matches ROS REP-103 / URDF base_link XY):
//   +X : Forward (rear axle = 0, front Ackermann axle = +137 mm)
//   +Y : Left
//   +Z : Up (in plate_single Z=0 is plate bottom; in assembly Z=0 is ground)
//
// Calibrated from docs/chassis/chassis_dimensions_and_specs.jpg,
// motor_dimensions.png, and servo_dimensions.png.
// Monolithic design fitting flat in one piece on a Bambu Lab A1 mini
// (180 x 180 mm) print bed in PETG.
// ============================================================================

/* [Build Selection] */
// Which model to generate ("assembly", "plate_single", or "front_spacer")
part_mode = "assembly"; // ["assembly", "plate_single", "front_spacer"]
// Steering preview angle in assembly mode (degrees, +left / -right)
steer_deg = 0; // [-25:1:25]
// Resolution for curved geometry
$fn = 48;

/* [Vehicle Envelope & Kinematics (mm)] */
wheel_diameter      = 65.0;
wheel_width         = 27.15;  // (182.0 - 127.7)/2 mm inner tire witness calibration
wheelbase           = 137.0;  // 65 mm tire + 72 mm inter-tire gap
rear_track          = 154.85; // (182.0 + 127.7)/2 mm center-to-center rear tires
front_track         = 143.6;  // 170.9 mm outer / 116.2 mm inner front tire calibration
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

/* [Fasteners & Underside Traps (mm)] */
m3_hole_d           = 3.2;    // M3 clearance hole
m3_nut_af           = 5.6;    // M3 hex nut across-flats (+0.1 mm clearance)
m3_nut_depth        = 2.4;    // Underside hex nut trap depth
standoff_nut_depth  = 3.8;    // Deepened underside Deck 1 boss hex trap (3.2 mm ceiling -> full 2.4 mm nut engagement with M3x40+6mm studs)

/* [Hardware Bays & Horizontal Servo Cradle (mm)] */
// 3S 18650 + 40A BMS pack bay (60 x 72 mm pocket centered at X=58)
bat_cx              = 58.0;
bat_len_x           = 60.0;   // X in [+28, +88]
bat_len_y           = 72.0;   // Y in [-36, +36]
bat_recess_depth    = 0.8;    // 3.2 mm floor (2.0 mm above 1.2 mm strap channels)
strap_xs            = [41.0, 64.0]; // Exterior strap slots at Y = +/-38.5 mm

// Horizontal lay-down steering servo (40 x 20 x 41 mm, spline pointing +X at Y=+10.25)
// Raised 5.0 mm shelf: Z_local in [9, 29] (Z_ground 28..48 mm, spline at Z_ground = 38.0 mm)
servo_x_rear        = 99.5;
servo_len_x         = 41.0;   // Body height along +X -> nose at +140.5 mm (in front notch)
servo_width_y       = 40.0;   // Body width along Y -> +/-20 mm
servo_thick_z       = 20.0;   // Body thickness along Z -> Z_local 9..29 mm
servo_z_base        = plate_thickness + 5.0; // 9.0 mm (16.0 mm spline-to-carrier clearance)
servo_flange_x      = 126.5;  // Flange back face (27 mm from servo bottom at X=99.5)
servo_bracket_thick = 6.0;    // Vertical bracket X in [120.5, 126.5]
servo_bracket_y_in  = 20.2;   // 0.2 mm side clearance around 40 mm servo body
servo_bracket_y_out = 29.5;   // 2.45 mm inner wall, 3.65 mm outer wall around M3 holes
servo_hole_y        = 24.25;  // 48.5 mm spacing (servo_dimensions.png)
servo_hole_zs       = [14.0, 24.0]; // 10.0 mm spacing centered at Z_local = 19.0 mm

// Derived helpers
wheel_radius    = wheel_diameter / 2.0;
total_rim_h     = plate_thickness + rib_height;            // 7.0 mm
servo_bracket_h = servo_z_base + servo_thick_z + 2.0;      // 31.0 mm (2.58 mm top wall over 45-deg teardrop hex trap)
total_h         = servo_bracket_h;                         // 31.0 mm (top of servo brackets, Z_ground = 50.0 mm)
m3_nut_d        = m3_nut_af / cos(30);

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
module horizontal_teardrop_bore(r, len) {
    // Oriented via rotate([90, 0, 90]): local +X->+Y, +Y->+Z (apex), +Z->+X (extrude)
    rotate([90, 0, 90])
        linear_extrude(height = len)
            hull() {
                circle(r = r);
                polygon([
                    [0.0,           r * sqrt(2)],
                    [-r / sqrt(2),  r / sqrt(2)],
                    [ r / sqrt(2),  r / sqrt(2)]
                ]);
            }
}

module horizontal_hex_teardrop_trap(af, len) {
    // Vertical 5.60 mm AF hex flats, 30-deg bottom hex seat, self-supporting 45-deg top roof
    r_f = af / 2.0;
    vc  = r_f * tan(30);
    vb  = r_f / cos(30);
    vt  = vc + r_f;
    rotate([90, 0, 90])
        linear_extrude(height = len)
            polygon([
                [-r_f, -vc],
                [ 0.0, -vb],
                [ r_f, -vc],
                [ r_f,  vc],
                [ 0.0,  vt],
                [-r_f,  vc]
            ]);
}

module servo_bracket_assembly() {
    bx_start = servo_flange_x - servo_bracket_thick;     // 120.5 mm
    bw_y     = servo_bracket_y_out - servo_bracket_y_in; // 9.3 mm
    by_mid   = (servo_bracket_y_out + servo_bracket_y_in) / 2.0; // 24.85 mm

    // Integrated 5.0 mm raised servo support shelf (Z=0..9.0 mm) + bridge into vertical brackets
    translate([servo_x_rear, -servo_width_y / 2.0, 0])
        cube([136.0 - servo_x_rear, servo_width_y, servo_z_base]);
    translate([bx_start, -21.0, 0])
        cube([servo_bracket_thick, 42.0, servo_z_base]);

    for (sy = [-1, 1]) {
        // Vertical flange bracket: X in [120.5, 126.5], Y in [+/-20.2, +/-29.5], Z in [0, 31.0]
        translate([bx_start, sy * by_mid - bw_y/2, 0])
            cube([servo_bracket_thick, bw_y, total_h]);

        // Outboard rear gusset: X in [115.5, 120.5], Y in [+/-28.0, +/-29.5], Z in [0, 23.0]
        // Leaves 0.95 mm flat clearance to 27.05 mm M3 hex nut traps and +1.5 mm ahead of (110, +/-29) spotfaces
        gy_in  = 28.0;
        gy_out = servo_bracket_y_out; // 29.5 mm
        translate([0, sy > 0 ? gy_in : -gy_out, 0])
            rotate([90, 0, 0])
                translate([0, 0, -(gy_out - gy_in)])
                    linear_extrude(height = gy_out - gy_in)
                        polygon(points = [
                            [115.5, 0.0],
                            [bx_start + 0.01, 0.0],
                            [bx_start + 0.01, 23.0],
                            [115.5, plate_thickness]
                        ]);
    }
}

module plate_solid_body() {
    union() {
        // Main structural deck (Z = 0..4.0 mm)
        linear_extrude(height = plate_thickness)
            chassis_outline_2d();

        // Perimeter stiffening rib extruded cleanly from Z=0..7.0 mm
        // Notched at X in [-13.5, +36.0] (rear gearbox) and front servo nose notch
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

        // Horizontal lay-down servo mounting brackets & outboard gussets (Z=0..25.0 mm)
        servo_bracket_assembly();
    }
}

module m3_through_hole(x, y, nut_trap = false) {
    translate([x, y, -0.5])
        cylinder(d = m3_hole_d, h = total_rim_h + 2.0);
    if (nut_trap) {
        translate([x, y, -0.05])
            cylinder(d = m3_nut_d, h = standoff_nut_depth + 0.05, $fn = 6);
    }
}

module base_chassis_plate_single() {
    difference() {
        plate_solid_body();

        // 1. Front-edge servo nose & spline-horn clearance notch (X in [136.0, 141.0], Y in [-21, +21])
        // Clears (135.0, +/-29.0) front bulkhead holes by 6.4 mm while keeping horn free
        translate([136.0, -21.0, -0.5])
            cube([5.0, 42.0, total_rim_h + 2.0]);

        // 2. Recessed 3S 18650 + BMS battery bay (60 x 72 mm, 0.8 mm pocket)
        translate([bat_cx, 0, plate_thickness - bat_recess_depth])
            linear_extrude(height = bat_recess_depth + 1.0)
                rounded_rect_2d(bat_len_x, bat_len_y, 3.0);

        // 3. 4x Velcro strap slots OUTSIDE battery flanks (Y = +/-38.5 mm) + 45-deg chamfered underside tunnels
        for (sx = strap_xs) {
            for (sy = [-1, 1]) {
                translate([sx, sy * (bat_len_y/2 + 2.5), -0.5])
                    linear_extrude(height = total_rim_h + 1.5)
                        rounded_rect_2d(9.0, 3.4, 1.0);
            }
            // 45-deg chamfered trapezoidal tunnel (8.5 mm bottom -> 6.1 mm roof at Z=1.20 mm)
            translate([sx, 0, 0])
                rotate([90, 0, 0])
                    linear_extrude(height = bat_len_y + 6.0, center = true)
                        polygon(points = [
                            [-4.35, -0.10],
                            [ 4.35, -0.10],
                            [ 3.05,  1.20],
                            [-3.05,  1.20]
                        ]);
        }

        // 4. Self-supporting 45-deg teardrop horizontal servo M3 bores (X in [114.0, 130.0]) + rear captive hex traps
        for (sy = [-1, 1], hz = servo_hole_zs) {
            translate([servo_flange_x - servo_bracket_thick - 6.5, sy * servo_hole_y, hz])
                horizontal_teardrop_bore(m3_hole_d / 2.0, servo_bracket_thick + 10.0);
            // Captive M3 hex teardrop nut trap (2.4 mm deep at X=120.5..122.9 mm, 3.6 mm solid front wall)
            translate([servo_flange_x - servo_bracket_thick - 0.05, sy * servo_hole_y, hz])
                horizontal_hex_teardrop_trap(m3_nut_af, m3_nut_depth + 0.05);
        }

        // 5. Wire-routing slots (widened symmetric +/-Y JR/Futaba-J servo plug slots)
        // Unused (20.0, +/-37.0) motor slots removed for higher rear-notch bending stiffness
        for (sy = [-1, 1]) {
            translate([95.0, sy * 23.5, -0.5])
                linear_extrude(height = total_rim_h + 1.5)
                    rounded_rect_2d(10.5, 4.5, 1.5);
        }

        // 6. Stock bulkhead mounting holes
        for (p = rear_bulkhead_holes)  m3_through_hole(p[0], p[1], false);
        for (p = mid_accessory_holes)  m3_through_hole(p[0], p[1], false);
        for (p = front_bulkhead_holes) m3_through_hole(p[0], p[1], false);

        // 7. Deck 1 M3 standoff holes (underside nut traps)
        for (p = deck1_standoff_holes) m3_through_hole(p[0], p[1], true);

        // 8. Ø8.0 mm spotface counterbores at 8x stock front/rear bulkhead holes (clear 3.0 mm perimeter rib)
        for (p = [[35.0, -44.0], [35.0, 44.0], [110.0, -29.0], [110.0, 29.0]]) {
            translate([p[0], p[1], plate_thickness])
                cylinder(d = 8.0, h = total_rim_h + 1.0);
        }
        for (sy = [-1, 1]) {
            translate([0, 0, plate_thickness])
                linear_extrude(height = total_rim_h + 1.0)
                    hull() {
                        translate([-13.0, sy * 44.0]) circle(d = 8.0);
                        translate([-18.5, sy * 44.0]) circle(d = 8.0);
                    }
            translate([0, 0, plate_thickness])
                linear_extrude(height = total_rim_h + 1.0)
                    hull() {
                        translate([135.0, sy * 29.0]) circle(d = 8.0);
                        translate([140.5, sy * 29.0]) circle(d = 8.0);
                    }
        }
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
    // motor_dimensions.png: Ø27.5 x 32.4 mm metal can + Ø20.2 Hall encoder + JST to 42.4 mm total / 37.8 mm radial
    translate([11.0, side_sign * 49.0, wheel_radius + 4.5])
        rotate([side_sign * 90, 0, 0]) {
            color([0.72, 0.74, 0.78])
                cylinder(d = 27.5, h = 32.4);
            color([0.60, 0.62, 0.66])
                translate([0, 0, -10.0])
                    cylinder(d = 10.0, h = 10.0);
            color([0.10, 0.45, 0.25])
                translate([0, 0, 32.4])
                    cylinder(d = 20.2, h = 2.0);
            color([0.90, 0.90, 0.92])
                translate([-4.0, side_sign > 0 ? 13.75 : -24.05, 32.4])
                    cube([8.0, 10.3, 10.0]);
        }
}

module ref_steering_servo() {
    // servo_dimensions.png: 40 x 20 x 41 mm mounted horizontally on 5.0 mm shelf (Z_ground = 28..48 mm)
    // Stock orientation: output spline (+X) at Y = +10.25 mm (Z_ground = 38.0 mm), cable exit at Y = -20.0 mm
    z_bot = ground_clearance + servo_z_base; // 28.0 mm
    translate([servo_x_rear, 0, z_bot]) {
        color([0.12, 0.12, 0.14])
            translate([0, -servo_width_y/2, 0])
                cube([servo_len_x, servo_width_y, servo_thick_z]);
        // Mounting flange at X = 126.5..129.0 mm
        color([0.18, 0.18, 0.20])
            translate([servo_flange_x - servo_x_rear, -27.5, 0])
                cube([2.5, 55.0, servo_thick_z]);
        // Forward spline shaft (+X at Y = +10.25 mm, Z_ground = 38.0 mm)
        color([0.85, 0.85, 0.88])
            translate([servo_len_x, 10.25, servo_thick_z/2])
                rotate([0, 90, 0])
                    cylinder(d = 6.0, h = 4.5);
        // Spline-seated vertical horn (X = 141.5..144.0, 13.0 mm ball radius -> Z_ball = 25.0, tip Z = 22.5 > 22.0 carrier)
        color([0.85, 0.85, 0.88])
            translate([servo_len_x + 1.0, 10.25, servo_thick_z/2])
                rotate([steer_deg, 0, 0])
                    translate([0, -3.0, -15.5])
                        cube([2.5, 6.0, 18.5]);
    }
    // Reference cross-centerline drag link from horn ball (143.0, +10.25, 25.0) to right knuckle arm (1.6 deg slope)
    color([0.75, 0.77, 0.80])
        hull() {
            translate([143.0,  10.25, 25.0]) sphere(d = 3.5);
            translate([152.0, -45.00, 26.5]) sphere(d = 3.5);
        }
}

module ref_front_bumper() {
    // Thin 3 mm carrier plate (Z_ground 19..22 mm) under linkage + 14 mm foam blade ahead (X=178..218.5)
    translate([0, 0, ground_clearance])
        color([0.22, 0.24, 0.26, 0.90])
            linear_extrude(height = 3.0)
                polygon(points = [
                    [140.0, -26.0],
                    [184.0, -26.0],
                    [184.0,  26.0],
                    [140.0,  26.0]
                ]);
    translate([0, 0, ground_clearance + 2.0])
        color([0.18, 0.19, 0.21, 0.90])
            linear_extrude(height = 14.0)
                offset(r = 5.0)
                    offset(r = -5.0)
                        polygon(points = [
                            [178.0, -26.0],
                            [184.0, -75.0],
                            [208.0, -68.0],
                            [bumper_tip_x, -28.0],
                            [bumper_tip_x,  28.0],
                            [208.0,  68.0],
                            [184.0,  75.0],
                            [178.0,  26.0]
                        ]);
}

module ref_battery_pack() {
    // 3S 18650 + BMS pack (58 x 70 x 19 mm inside 60 x 72 mm recessed Deck 0 bay)
    translate([bat_cx - 29.0, -35.0, ground_clearance + plate_thickness - bat_recess_depth])
        color([0.10, 0.35, 0.78, 0.80])
            cube([58.0, 70.0, 19.0]);
}

module assembly_view() {
    color([0.92, 0.42, 0.12])
        translate([0, 0, ground_clearance])
            base_chassis_plate_single();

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

    for (sy = [-1, 1]) {
        color([0.25, 0.27, 0.30])
            translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
                cylinder(d = 12.0, h = 24.0, center = true);
        translate([wheelbase, sy * (front_kingpin_track / 2.0), wheel_radius])
            rotate([0, 0, steer_deg])
                translate([0, sy * ((front_track - front_kingpin_track) / 2.0), 0])
                    ref_wheel();
    }
    // Front Ackermann tie-rod ahead of front axle (X = wheelbase + 18 = 155 mm)
    color([0.75, 0.77, 0.80])
        translate([wheelbase + 18.0, 0, wheel_radius - 5.5])
            rotate([90, 0, 0])
                cylinder(d = 4.0, h = front_kingpin_track - 16.0, center = true);

    ref_steering_servo();
    ref_front_bumper();
    ref_battery_pack();
}

module front_bulkhead_spacer() {
    // 2.0 mm shim keeping front and rear axles coplanar on the 4.0 mm Deck 0 plate
    linear_extrude(height = 2.0)
        difference() {
            translate([122.5, 0.0])
                rounded_rect_2d(35.0, 66.0, 3.0);
            translate([122.5, 0.0])
                rounded_rect_2d(16.0, 32.0, 3.0);
            for (p = front_bulkhead_holes)
                translate([p[0], p[1]])
                    circle(d = m3_hole_d);
        }
}

// ----------------------------------------------------------------------------
// Dispatcher
// ----------------------------------------------------------------------------
if (part_mode == "assembly") {
    assembly_view();
} else if (part_mode == "plate_single") {
    base_chassis_plate_single();
} else if (part_mode == "front_spacer") {
    front_bulkhead_spacer();
}
