// supermini_base — geometry
//
// Mount holds the expansion board (28.30 x 37.30) and one sensor module below
// it. The SuperMini is plugged into the expansion board and is not constrained
// by this part.
//
// Coordinates: X = width, Y = slide direction, Z = height, plate top face Z = 0.
//
// Each wall has a triangular groove on its inner face. The two groove faces are
// inclined 45 degrees toward the board edge, so the groove contains no
// horizontal surface and needs no support when printed with Z up.

include <params.scad>

module base_plate() {
    difference() {
        translate([0, 0, -plate_t])
            linear_extrude(height = plate_t)
                offset(r = 3) offset(delta = -3) square([base_w, base_l]);
        for (y = [screw_y_inset, base_l - screw_y_inset])
            translate([base_w / 2, y, -plate_t - 1])
                cylinder(d = screw_hole_d, h = plate_t + 2, $fn = 32);
    }
}

// One wall: a box sunk into the plate, from x0 to x1.
module wall_solid(x0, x1, y_ent, y_stop, top) {
    embed  = 1.0;
    stop_t = 1.5;
    entry  = 0.02;
    c      = 0.50;   // top edge chamfer, 45 degrees
    sx = x1 - x0;
    sy = y_stop - y_ent + stop_t + entry_lip - entry;
    sz = top + embed;
    translate([x0, y_ent - entry_lip + entry, -embed])
        hull() {
            cube([sx, sy, sz - c]);
            translate([c, c, sz - c]) cube([sx - 2 * c, sy - 2 * c, c]);
        }
}

// Detent on the groove back face: 45 degree ramp on the insertion side, 90
// degree face at the entry plane so the board cannot slide back out.
module detent(x_back, x_inner, y_ent, z_lo, z_hi) {
    x_tip = x_inner + sign(x_back - x_inner) * detent_tip_dep;
    L = abs(x_tip - x_back);
    translate([0, 0, z_lo])
        linear_extrude(height = z_hi - z_lo)
            // Symmetric 45 degree bump: easy to enter, easy to withdraw.
            polygon([
                [x_back, y_ent - 2 * L],
                [x_tip,  y_ent - L],
                [x_back, y_ent]
            ]);
}

// Triangular groove prism, extruded along -Y from y_stop to y_ent.
// Cross-section in the XZ plane: apex at (x_apex, zc), opening at x_inner
// spanning zc +/- depth. Both faces are therefore 45 degrees.
// Trapezoidal groove: flat top face for support, 45 degree bottom face, and a
// vertical back. The flat top is a horizontal ceiling, which the user accepted
// in exchange for a larger bearing surface.
module groove_prism(x_apex, x_inner, zc, depth, y_ent, y_stop) {
    // V groove: both faces 45 degrees, apex at the groove back. No horizontal
    // surface anywhere inside the groove, so it prints without support.
    translate([0, y_stop, 0])
        rotate([90, 0, 0])
            linear_extrude(height = y_stop - y_ent)
                polygon([
                    [x_apex,  zc],
                    [x_inner, zc - depth],
                    [x_inner, zc + depth]
                ]);
}

module wall(board_w, y_ent, y_stop, zc, top, t = 2.40, flip = false) {
    gap = slot_gap(board_w);   // between the two inner faces, < board width
    xl_in  = base_w / 2 - gap / 2;
    xl_out = xl_in - t;
    xr_in  = base_w / 2 + gap / 2;
    xr_out = xr_in + t;

    module raw() {
        union() {
            difference() {
                union() {
                    wall_solid(xl_out, xl_in, y_ent, y_stop, top);
                    wall_solid(xr_in, xr_out, y_ent, y_stop, top);
                }
            // eps: the groove must overlap the inner face and the entry face,
            // otherwise CGAL keeps a zero-thickness coplanar face in the result.
            eps = 0.02;
                groove_prism(xl_in - groove_depth, xl_in + eps, zc,
                             groove_depth + eps, y_ent - entry_lip, y_stop);
                groove_prism(xr_in + groove_depth, xr_in - eps, zc,
                             groove_depth + eps, y_ent - entry_lip, y_stop);
            }
            // Detents must be added after the groove cut.
            detent(xl_in - groove_depth, xl_in, y_ent, zc - groove_depth, zc + groove_depth);
            detent(xr_in + groove_depth, xr_in, y_ent, zc - groove_depth, zc + groove_depth);
        }
    }

    if (flip) translate([0, base_l, 0]) mirror([0, 1, 0]) raw();
    else raw();
}

module bracket() {
    base_plate();

    // Expansion board: enters at -Y, stops at +Y.
    wall(expansion_slot_w, y_exp_ent, y_exp_stop, z_expansion_center, top_expansion,
         t = wall_t_expansion);

    // GY91: enters at -Y, stops at +Y.
    wall(gy91_slot_w, y_gy91_ent, y_gy91_stop, z_sensor_center, top_sensor,
         t = wall_t_sensor);

    // GY87: enters at +Y, stops at -Y. Mirrored about Y = base_l/2.
    wall(gy87_slot_w,
         base_l - y_gy87_ent,
         base_l - y_gy87_stop,
         z_sensor_center,
         top_sensor,
         t = wall_t_sensor,
         flip = true);
}

bracket();
