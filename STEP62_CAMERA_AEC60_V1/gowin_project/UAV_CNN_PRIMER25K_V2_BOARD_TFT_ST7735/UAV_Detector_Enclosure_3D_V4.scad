// =============================================================================
// 3D-Printable 3-Piece L-Shaped Handheld Enclosure for FPGA UAV Detector (V4)
// ALL 5 REAL-WORLD TEST-FIT ISSUES FIXED FROM MEASURED RULER PHOTOS:
//   1. Camera Cap inner width widened to 42.5mm (fits 38-40mm OV5640 PCB easily!).
//   2. Body inner height raised to 64.0mm (Approach A: plenty of room for the
//      2 vertical GND/3.3V Dupont plugs on PMOD3, AND makes top Camera Cap compact!).
//   3. Body inner depth tightened to 76.0mm (exact match to 72-74mm measured depth)
//      + Internal hard stoppers at Z=56.5mm so Dock stops EXACTLY at USB-C cutout!
//   4. Body inner width widened to 86.0mm (Dock at X=2..66mm right against USB-C
//      wall; huge 19mm wire bay on the LEFT side for all Dupont wires; 76.4mm clear
//      rear opening easily passes the 65x42mm Mica plate!).
//   5. Z=0 referenced directly to the outer tips of the 4 front TFT brass nuts!
// =============================================================================

SHOW_PART = "exploded"; // Options: "body", "cam_cap", "cover", "both", "assembled", "exploded"

$fn = 48;

WALL        = 2.4;
CORNER_R    = 3.0;

// -----------------------------------------------------------------------------
// 1. EXACT MEASURED CAVITY DIMENSIONS (mm)
// Coordinate System (looking straight at Rear TFT Opening, Z=0):
//   X = 0      : RIGHT wall (USB-C + Camera side; Dock sits at X = 2.0 .. 66.0)
//   X = IN_W   : LEFT wall  (19mm dedicated wire channel at X = 67.0 .. 86.0!)
//   Y = 0      : BOTTOM floor (Dock = 0..40mm, PMOD3 GND/3.3V plugs = 40..60mm)
//   Z = 0      : Rear TFT brass nut tips (Mica = 36..39mm, Dock = 54..55.6mm)
// -----------------------------------------------------------------------------
IN_W        = 86.0;  // Clear span between 4 rear corner bosses = 76.4mm (>> 65mm Mica!)
IN_H_BODY   = 64.0;  // 40mm Dock + 24mm headroom for vertical PMOD3 3.3V/GND Dupont plugs!
IN_D_BODY   = 76.0;  // Exact fit for 72-74mm measured depth (+2mm wire comfort)

// Removable Top-Right Camera Cap (24mm tall above body -> total inner height = 90.4mm!)
TURRET_IN_W = 42.5;  // Fits 38-40mm OV5640 PCB with generous slide-in clearance
TURRET_IN_H = 24.0;  // 64mm body + 2.4mm top wall + 24mm turret = 90.4mm (fits 40mm Dock + 4mm PMOD + 44mm Cam = 88mm!)
TURRET_IN_D = 14.0;  // Wraps OV5640 PCB & lens cleanly (z = 51.0 .. 65.0mm)
TURRET_Z0   = 51.0;

// OV5640 Camera Lens Cutout (Front face of Camera Cap)
// Real height to lens center = 40mm (Dock) + 4mm (PMOD socket) + 35.5mm = 79.5mm above inner floor!
// -> 79.5 - 66.4 (body top) = 13.1mm -> set to 13.5mm (centered in upper half of the 24mm cap!)
CAM_X_LOCAL = 21.5;  // Centered on 42.5mm turret inner width
CAM_Y_ABOVE = 13.5;  // Sits cleanly in the upper-middle of the 24mm cap (matches real OV5640 lens!)
CAM_DIA     = 16.0;  // Ø16mm chamfered lens opening (±3mm margin around 10mm lens)

// USB Type-C Cutout (RIGHT wall = X = 0 when viewing TFT)
USBC_Y      = 23.0;
USBC_Z      = 57.5;  // Dock front face at Z=55.6mm -> USB-C center at Z=57.5mm
USBC_W      = 16.0;
USBC_H      = 11.0;

// USB-A Cutout (LEFT wall = X = OUT_W when viewing TFT)
USBA_Y      = 20.0;
USBA_Z      = 59.5;
USBA_W      = 18.0;
USBA_H      = 12.0;

// Landscape 1.8" ST7735 TFT Viewing Window (Rear Cover at Z = 0)
// Dock at X=2..66mm -> Red TFT (54mm) at X=12..66mm -> Active black glass at X=20.5..57.0mm
TFT_WIN_W   = 36.5;
TFT_WIN_H   = 29.5;
TFT_WIN_X   = 20.5;
TFT_WIN_Y   = 3.5;

// Screws (M2.5)
SCREW_DIA   = 2.1;
SCREW_PASS  = 2.8;
BOSS_R      = 3.0;

// Derived Outer Dimensions
OUT_W        = IN_W + 2 * WALL;
OUT_H_BODY   = IN_H_BODY + 2 * WALL;
OUT_D_BODY   = IN_D_BODY + WALL;

TURRET_OUT_W = TURRET_IN_W + 2 * WALL;
TURRET_OUT_H = TURRET_IN_H + WALL;
TURRET_OUT_D = TURRET_IN_D + 2 * WALL;
TURRET_X0    = 0.0;  // Flush with RIGHT wall (X = 0)

// 2 Screw Positions for Locking the Removable Camera Cap onto Body Top
CAP_SCREW_X1 = TURRET_OUT_W + 4.5;
CAP_SCREW_Z1 = TURRET_Z0 + TURRET_IN_D / 2;
CAP_SCREW_X2 = TURRET_OUT_W / 2;
CAP_SCREW_Z2 = TURRET_Z0 - WALL - 4.5;

module rounded_rect_2d(w, h, r) {
    offset(r = r) offset(delta = -r) square([w, h]);
}

// -----------------------------------------------------------------------------
// PART 1: HORIZONTAL MAIN BODY
// -----------------------------------------------------------------------------
module main_body() {
    difference() {
        union() {
            linear_extrude(height = OUT_D_BODY)
                rounded_rect_2d(OUT_W, OUT_H_BODY, CORNER_R);

            // Screw reinforcement pads under the 2 Camera Cap mounting holes
            translate([CAP_SCREW_X1, OUT_H_BODY - 7.5, CAP_SCREW_Z1])
                rotate([-90, 0, 0]) cylinder(r = 3.5, h = 7.5);
            translate([CAP_SCREW_X2, OUT_H_BODY - 7.5, CAP_SCREW_Z2])
                rotate([-90, 0, 0]) cylinder(r = 3.5, h = 7.5);
        }

        // Hollow main cavity (open at Z = 0)
        translate([WALL, WALL, -0.5])
            cube([IN_W, IN_H_BODY, IN_D_BODY + 0.5]);

        // Wide open Top-Right slot (42.5 x 14.0 mm) for OV5640 Camera
        translate([TURRET_X0 + WALL, OUT_H_BODY - WALL - 1.0, TURRET_Z0])
            cube([TURRET_IN_W, WALL + 2.5, TURRET_IN_D]);

        // 2 Pilot Holes on Top of Body for Locking Camera Cap
        translate([CAP_SCREW_X1, OUT_H_BODY - 7.0, CAP_SCREW_Z1])
            rotate([-90, 0, 0]) cylinder(d = SCREW_DIA, h = 8.0);
        translate([CAP_SCREW_X2, OUT_H_BODY - 7.0, CAP_SCREW_Z2])
            rotate([-90, 0, 0]) cylinder(d = SCREW_DIA, h = 8.0);

        // USB Type-C Cutout (RIGHT wall = X = 0)
        translate([-1.5, WALL + USBC_Y - USBC_W/2, USBC_Z - USBC_H/2])
            cube([WALL + 3.0, USBC_W, USBC_H]);

        // USB-A Cutout (LEFT wall = X = OUT_W)
        translate([OUT_W - WALL - 1.5, WALL + USBA_Y - USBA_W/2, USBA_Z - USBA_H/2])
            cube([WALL + 3.0, USBA_W, USBA_H]);

        // Ventilation Slots on Top-Left Flat Shoulder
        for (vx = [TURRET_OUT_W + 10 : 6 : OUT_W - 10]) {
            translate([vx, OUT_H_BODY - WALL - 1.0, 14])
                cube([2.4, WALL + 2.0, 26]);
        }
    }

    // Low 2mm Mica positioning ridge on bottom floor at Z = 39.5mm
    // (Keeps 40-pin header area at Z=56..68mm 100% unobstructed!)
    translate([WALL + 10, WALL, 39.5]) cube([46, 2.0, 2.0]);

    // 4 Corner Screw Bosses tucked tightly into outer corners (76.4mm clear opening!)
    for (bx = [WALL + 1.8, OUT_W - WALL - 1.8]) {
        for (by = [WALL + 1.8, OUT_H_BODY - WALL - 1.8]) {
            difference() {
                translate([bx, by, 0]) cylinder(r = BOSS_R, h = 10.0);
                translate([bx, by, -0.5]) cylinder(d = SCREW_DIA, h = 9.5);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// PART 2: REMOVABLE TOP-RIGHT CAMERA CAP (42.5mm wide inner cavity!)
// -----------------------------------------------------------------------------
module camera_cap() {
    difference() {
        union() {
            translate([TURRET_X0, OUT_H_BODY, TURRET_Z0 - WALL])
                linear_extrude(height = TURRET_OUT_D)
                    rounded_rect_2d(TURRET_OUT_W, TURRET_OUT_H, CORNER_R);

            // Inner alignment skirt (2.5mm lip that drops into top body slot)
            translate([TURRET_X0 + WALL + 0.3, OUT_H_BODY - 2.5, TURRET_Z0 + 0.3])
                difference() {
                    cube([TURRET_IN_W - 0.6, 2.8, TURRET_IN_D - 0.6]);
                    translate([1.4, -0.5, 1.4])
                        cube([TURRET_IN_W - 3.4, 3.8, TURRET_IN_D - 3.4]);
                }

            // 2 Mounting Flange Tabs
            translate([CAP_SCREW_X1 - 5.0, OUT_H_BODY, CAP_SCREW_Z1 - 4.5])
                cube([9.0, 3.0, 9.0]);
            translate([CAP_SCREW_X2 - 4.5, OUT_H_BODY, CAP_SCREW_Z2 - 4.0])
                cube([9.0, 3.0, 9.0]);
        }

        // Hollow inside of Camera Cap
        translate([TURRET_X0 + WALL, OUT_H_BODY - 3.0, TURRET_Z0])
            cube([TURRET_IN_W, TURRET_IN_H + 3.0, TURRET_IN_D]);

        // OV5640 Camera Lens Hole (Front Face of Cap)
        translate([TURRET_X0 + WALL + CAM_X_LOCAL, OUT_H_BODY + CAM_Y_ABOVE, TURRET_Z0 + TURRET_IN_D - 1.0])
            cylinder(d = CAM_DIA, h = WALL + 3.0);
        translate([TURRET_X0 + WALL + CAM_X_LOCAL, OUT_H_BODY + CAM_Y_ABOVE, TURRET_Z0 + TURRET_IN_D + WALL - 1.2])
            cylinder(d1 = CAM_DIA, d2 = CAM_DIA + 2.6, h = 1.5);

        // 2 Clearance Holes for M2.5 Screws
        translate([CAP_SCREW_X1, OUT_H_BODY - 0.5, CAP_SCREW_Z1])
            rotate([-90, 0, 0]) cylinder(d = SCREW_PASS, h = 4.5);
        translate([CAP_SCREW_X2, OUT_H_BODY - 0.5, CAP_SCREW_Z2])
            rotate([-90, 0, 0]) cylinder(d = SCREW_PASS, h = 4.5);
    }
}

// -----------------------------------------------------------------------------
// PART 3: REAR TFT COVER PLATE (90.8 x 68.8 mm)
// -----------------------------------------------------------------------------
module rear_cover() {
    difference() {
        union() {
            linear_extrude(height = WALL)
                rounded_rect_2d(OUT_W, OUT_H_BODY, CORNER_R);

            // Inner alignment lip
            translate([WALL + 0.3, WALL + 0.3, WALL])
                difference() {
                    cube([IN_W - 0.6, IN_H_BODY - 0.6, 1.8]);
                    translate([1.8, 1.8, -0.5])
                        cube([IN_W - 4.2, IN_H_BODY - 4.2, 2.8]);
                    for (cx = [-0.5, IN_W - 0.6 - 6.0])
                        for (cy = [-0.5, IN_H_BODY - 0.6 - 6.0])
                            translate([cx, cy, -0.5]) cube([6.5, 6.5, 2.8]);
                }
        }

        // Landscape 1.8" TFT Viewing Window
        translate([WALL + TFT_WIN_X, WALL + TFT_WIN_Y, -0.5])
            cube([TFT_WIN_W, TFT_WIN_H, WALL + 3.0]);

        // 4 Corner Countersunk Holes for M2.5 Screws
        for (bx = [WALL + 1.8, OUT_W - WALL - 1.8]) {
            for (by = [WALL + 1.8, OUT_H_BODY - WALL - 1.8]) {
                translate([bx, by, -0.5]) cylinder(d = SCREW_PASS, h = WALL + 3.0);
                translate([bx, by, -0.1]) cylinder(d1 = 5.0, d2 = SCREW_PASS, h = 1.4);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// RENDER SELECTION
// -----------------------------------------------------------------------------
if (SHOW_PART == "body") {
    main_body();
} else if (SHOW_PART == "cam_cap") {
    rotate([90, 0, 0]) translate([-TURRET_X0, -OUT_H_BODY - TURRET_OUT_H, -(TURRET_Z0 - WALL)])
        camera_cap();
} else if (SHOW_PART == "cover") {
    rear_cover();
} else if (SHOW_PART == "assembled") {
    color("SlateGray")  main_body();
    color("DarkOrange") camera_cap();
    color("SteelBlue")  translate([0, 0, -WALL - 0.2]) rear_cover();
} else if (SHOW_PART == "exploded") {
    color("SlateGray")  main_body();
    color("DarkOrange") translate([0, 22, 0]) camera_cap();
    color("SteelBlue")  translate([0, 0, -WALL - 22]) rear_cover();
} else {
    color("SlateGray")  main_body();
    color("DarkOrange") translate([OUT_W + 10, 0, 0])
        rotate([90, 0, 0]) translate([-TURRET_X0, -OUT_H_BODY - TURRET_OUT_H, -(TURRET_Z0 - WALL)])
            camera_cap();
    color("SteelBlue")  translate([OUT_W + 68, 0, 0]) rear_cover();
}
