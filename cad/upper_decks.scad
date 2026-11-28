// ============================================================================
// AMR (Autonomous Mobile Robot) — Parametric Upper Decks (Decks 1, 2 & 3)
// ============================================================================
// Coordinate convention (matches cad/base_chassis.scad & ROS REP-103):
//   +X : Forward (rear axle = 0, front Ackermann axle = +137 mm)
//   +Y : Left
//   +Z : Up (in deck{1,2,3} mode Z=0..3.0 is plate bottom; in assembly Z=ground)
//
// Shared outer plate: 140.0 x 104.0 x 3.0 mm centered at (43.0, 0.0)
//   X in [-27.0, +113.0] mm, Y in [-52.0, +52.0] mm
//   Fits flat on Bambu Lab A1 mini (180 x 180 mm) in PETG.
// Coaxial 4x outer M3 standoff holes: X in {-17.0, +103.0}, Y = +/-46.0 mm
//   (8.40 mm X-wall, 4.40 mm Y-wall).
// ============================================================================

/* [Build Selection] */
// Which model to generate ("assembly", "deck1", "deck2", or "deck3")
part_mode = "assembly"; // ["assembly", "deck1", "deck2", "deck3"]
// Resolution for curved geometry
$fn = 48;

/* [Shared Plate & Standoff Dimensions (mm)] */
plate_cx       = 43.0;
plate_len_x    = 140.0;   // X in [-27.0, +113.0]
plate_len_y    = 104.0;   // Y in [-52.0, +52.0]
plate_corner_r = 4.0;
plate_t        = 3.0;

standoff_h     = 40.0;
standoff_od    = 6.0;
m3_hole_d      = 3.2;
m25_hole_d     = 2.7;

deck1_z_ground = 66.0;    // Above Deck 0 7.0 mm bosses + 40.0 mm standoffs (26 -> 66)
deck2_z_ground = 109.0;   // Deck 1 (66..69) + 40.0 mm standoffs
deck3_z_ground = 152.0;   // Deck 2 (109..112) + 40.0 mm standoffs

// Coaxial 4x outer M3 standoffs (Deck 1 -> Deck 2 -> Deck 3)
outer_standoff_holes = [
    [-17.0, -46.0], [-17.0,  46.0],
    [103.0, -46.0], [103.0,  46.0]
];

// Deck 0 -> Deck 1 6x M3 standoffs (matches cad/base_chassis.scad)
deck0_standoff_holes = [
    [-12.0, -34.0], [-12.0,  34.0],
    [ 64.0, -46.5], [ 64.0,  46.5],
    [ 98.0, -30.5], [ 98.0,  30.5]
];

/* [Deck 2 Hardware Patterns (mm)] */
// NVIDIA Jetson Nano 2GB (P3542: 80 x 100 mm on 5 mm M2.5 standoffs, Z_ground = 117..146 mm;
// 100 mm I/O edge at X=+3 facing -X, J5 MIPI-CSI2 on +Y edge at Y=+50, J6 40-pin on -Y edge at Y=-50,
// heatsink back edge at X=+83):
// 4x 2.8 mm M2.5 adjustment slots running 7.0 mm along Y (center travel +/-39.5..+/-46.5,
// overall slot Y in +/-38.1..+/-47.9 -> 4.10 mm min Y-wall; X pitch 58 mm at +7/+65:
// 4.0 mm behind I/O holes at +7, 18.0 mm heatsink overhang to +83).
// Verify exact carrier board hole pattern against physical P3542 / NVIDIA STEP before printing.
jetson_slot_xs    = [7.0, 65.0];
jetson_slot_y_in  = 39.5;
jetson_slot_y_out = 46.5;
jetson_slot_w     = 2.8;

// Raspberry Pi Camera V2 forward L-bracket + CSI2 FFC ribbon pass-through
cam_mount_holes   = [[105.0, -12.5], [105.0, 12.5]];

/* [Deck 3 RPLIDAR A1M8 Pattern (SLAMTEC Datasheet Fig. 5-2, mm)] */
// Centered on laser_frame (43.0, 0.0), mounted on 15 mm M2.5 risers (Z_motor_bot = 149 mm > 146 mm
// Jetson top, Z_scan = 194 mm); flip Deck 3 180 deg around Z for lidar_yaw = pi.
lidar_cx          = 43.0;
lidar_riser_holes = [
    [lidar_cx + 28.0, -28.0], [lidar_cx + 28.0,  28.0], // Front 2x M2.5 (+71.0, +/-28.0)
    [lidar_cx - 42.0, -20.0], [lidar_cx - 42.0,  20.0]  // Rear  2x M2.5 (+1.0, +/-20.0)
];
lidar_motor_cx     = lidar_cx - 45.5;    // -2.5 mm (cutout +88.5 mm if flipped 180 deg)
lidar_motor_d      = 33.6;               // 7.70 mm rear wall; 2.15 mm wall to rear M2.5 holes (+0.62 mm M2.5 standoff)
lidar_cable_cx     = lidar_cx - 23.7;    // +19.3 mm (vertical GH1.25 Connector I center)
lidar_keyhole_x_max = lidar_cable_cx + 7.7; // +27.0 mm merged keyhole front edge
lidar_keyhole_w    = 22.0;               // Y = +/-11.0 mm keyhole neck width

// ----------------------------------------------------------------------------
// 2D Helpers & Base Plate
// ----------------------------------------------------------------------------
module rounded_rect_2d(w, h, r) {
    offset(r = r)
        offset(r = -r)
            square([w, h], center = true);
}

module slot_cut_2d(cx, cy, sx, sy, r) {
    translate([cx, cy])
        rounded_rect_2d(sx, sy, r);
}

module stadium_slot_y_2d(x, y1, y2, w) {
    hull() {
        translate([x, y1]) circle(d = w);
        translate([x, y2]) circle(d = w);
    }
}

module shared_plate_2d() {
    difference() {
        translate([plate_cx, 0])
            rounded_rect_2d(plate_len_x, plate_len_y, plate_corner_r);
        for (p = outer_standoff_holes)
            translate([p[0], p[1]])
                circle(d = m3_hole_d);
    }
}

// ----------------------------------------------------------------------------
// Individual Plates (Z = 0..3.0 mm for flat STL export)
// ----------------------------------------------------------------------------
module deck1_plate() {
    linear_extrude(height = plate_t)
        difference() {
            shared_plate_2d();
            for (p = deck0_standoff_holes)
                translate([p[0], p[1]])
                    circle(d = m3_hole_d);
            // Dual power / signal pass-through slots (widened rear slot clears upward JST plugs)
            slot_cut_2d(13.0, 0.0, 18.0, 36.0, 3.0);
            slot_cut_2d(76.0, 0.0, 12.0, 28.0, 3.0);
        }
}

module deck2_plate() {
    linear_extrude(height = plate_t)
        difference() {
            shared_plate_2d();
            // Jetson Nano 2GB (P3542) M2.5 adjustment slots
            for (jx = jetson_slot_xs, sy = [-1, 1])
                stadium_slot_y_2d(jx, sy * jetson_slot_y_in, sy * jetson_slot_y_out, jetson_slot_w);
            // Underside cooling cutout & rear USB/power pass-through slot
            slot_cut_2d(43.0, 0.0, 38.0, 52.0, 6.0);
            slot_cut_2d(-4.0, 0.0, 12.0, 32.0, 3.0);
            // Forward Raspberry Pi Camera V2 mount holes & CSI2 FFC ribbon slot
            for (p = cam_mount_holes)
                translate([p[0], p[1]])
                    circle(d = m3_hole_d);
            slot_cut_2d(94.0, 0.0, 5.0, 22.0, 1.5);
        }
}

module deck3_plate() {
    linear_extrude(height = plate_t)
        difference() {
            shared_plate_2d();
            // RPLIDAR A1M8 4x M2.5 riser holes
            for (p = lidar_riser_holes)
                translate([p[0], p[1]])
                    circle(d = m25_hole_d);
            // Merged underside motor + GH1.25/PH2.54-7P connector keyhole cutout
            union() {
                translate([lidar_motor_cx, 0.0])
                    circle(d = lidar_motor_d);
                slot_cut_2d(
                    (lidar_motor_cx + lidar_keyhole_x_max) / 2.0,
                    0.0,
                    lidar_keyhole_x_max - lidar_motor_cx,
                    lidar_keyhole_w,
                    3.0
                );
            }
        }
}

// ----------------------------------------------------------------------------
// Visual Assembly Preview (Z = ground mm)
// ----------------------------------------------------------------------------
module ref_standoffs(pts, z_bot, h) {
    color([0.78, 0.65, 0.28])
        for (p = pts)
            translate([p[0], p[1], z_bot])
                cylinder(d = standoff_od, h = h, $fn = 6);
}

module upper_decks_assembly() {
    ref_standoffs(deck0_standoff_holes, 26.0, standoff_h);
    color([0.92, 0.42, 0.12])
        translate([0, 0, deck1_z_ground])
            deck1_plate();

    ref_standoffs(outer_standoff_holes, deck1_z_ground + plate_t, standoff_h);
    color([0.92, 0.42, 0.12])
        translate([0, 0, deck2_z_ground])
            deck2_plate();

    ref_standoffs(outer_standoff_holes, deck2_z_ground + plate_t, standoff_h);
    color([0.92, 0.42, 0.12])
        translate([0, 0, deck3_z_ground])
            deck3_plate();
}

// ----------------------------------------------------------------------------
// Dispatcher
// ----------------------------------------------------------------------------
if (part_mode == "assembly") {
    upper_decks_assembly();
} else if (part_mode == "deck1") {
    deck1_plate();
} else if (part_mode == "deck2") {
    deck2_plate();
} else if (part_mode == "deck3") {
    deck3_plate();
}
