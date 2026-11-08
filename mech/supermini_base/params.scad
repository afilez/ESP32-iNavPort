// supermini_base — parameter set
//
// Units: millimetres. STL carries no unit metadata.
//
// Source tags: [U] user-provided · [D] derived · [A] assumption
//
// Orientation (corrected 2026-11-08):
//   X = slot width  (perpendicular to the slide direction)
//   Y = slide direction
//   Z = height, plate top face Z = 0
//
// The first number of each board below is the SLOT WIDTH, the second is the
// SLIDE LENGTH. This was previously transposed.
//
//   expansion board : slot 37.30, slide 28.30
//   GY87            : slot 22.00, slide 17.00
//   GY91            : slot 20.50, slide 14.30
//
// Mount model: the SuperMini is plugged into the expansion board and is not
// constrained by this part. The mount holds the expansion board and one sensor
// module below it.
//
// Slot cross-section: a triangular prism cut into the inner face of each wall,
// both faces inclined 45 degrees toward the board edge (XZ plane). No
// horizontal surface inside the groove.
//
// Record: ./README.md

/* ---------------- [U] user-provided ---------------- */

// SuperMini (bare mount only, not used by this part)
supermini_slot_w = 18.00;
supermini_slide  = 26.04;
supermini_s3_slide = 23.50;

// Expansion board
expansion_slot_w = 36.70;   // across the slot; 37.30 printed loose, -0.60
expansion_slide  = 28.30;   // along the slide

// Sensor modules, one of two
gy87_slot_w = 20.50;   // 22.00 printed absurdly loose; unified with GY91
gy87_slide  = 17.00;
gy91_slot_w = 20.00;   // same-direction board: -0.50 per print feedback
gy91_slide  = 14.30;

// Base plate
plate_t_min    = 2.0;
plate_t_max    = 3.0;
screw_hole_d   = 3.50;
screw_hole_num = 2;

z_sensor_bottom = 2.00;   // print feedback: -1.00 from 3.00
wall_above_slot_max = 2.00;

pitch = 2.54;
sensor_overhang = pitch * 2;    // 5.08

// Print feedback 2026-11-08: board-to-board gap -1.00, so the expansion
// underside moves 10.00 -> 8.00.
z_expansion_bottom = 8.00;

/* ---------------- [A] assumptions ---------------- */

pcb_t        = 1.60;
groove_depth = 1.00;   // -0.20 per print feedback
wall_t_sensor    = 2.40;
wall_t_expansion = 2.90;   // +0.50 per print feedback
plate_t      = 3.00;   // per print feedback
screw_y_inset = 8.00;
socket_h     = 8.50;   // informational only

/* ---------------- [D] derived ---------------- */

// Base plate: 2.54*2 margin around the expansion board on all four sides.
base_w = expansion_slot_w + 2 * sensor_overhang;   // 47.46
base_l = expansion_slide  + 2 * sensor_overhang;   // 38.46

// Board edge penetration into the groove. This is the fit that was printed and
// accepted, so it is fixed independently of the groove depth. The two inner
// faces are therefore 2 * groove_inset closer together than the board.
groove_inset = 0.40;
function slot_gap(w) = w - 2 * groove_inset;       // inner-face distance

z_sensor_center    = z_sensor_bottom    + pcb_t / 2;   // 3.80
z_expansion_center = z_expansion_bottom + pcb_t / 2;   // 10.80

// Groove cross-section: flat top face at the board top, 45 degree bottom face.
// The board edge rests where the slot height equals the board thickness.
h_open = pcb_t + groove_inset;          // 2.00 at the inner face
h_apex = h_open - groove_depth;         // 1.00 at the groove back

top_sensor    = z_sensor_center    + pcb_t / 2 + wall_above_slot_max;  // 5.60
top_expansion = z_expansion_center + pcb_t / 2 + wall_above_slot_max;  // 11.60

sensor_top    = z_sensor_bottom + pcb_t;      // 4.60
expansion_top = z_expansion_bottom + pcb_t;   // 11.60
gap_sensor_to_expansion = z_expansion_bottom - sensor_top;   // 5.40
assembly_top = expansion_top + socket_h + pcb_t;             // 21.70

// Y extents. Sensor outer edges sit on the base plate edges.
y_exp_ent   = (base_l - expansion_slide) / 2;   // 5.08
y_exp_stop  = base_l - y_exp_ent;               // 33.38
y_gy91_ent  = 0.00;
y_gy91_stop = gy91_slide;                       // 14.30
y_gy87_ent  = base_l;
y_gy87_stop = base_l - gy87_slide;              // 21.46

/* ---------------- invariants ---------------- */

assert(abs(base_w - 46.86) < 1e-9, "base_w drifted");
assert(abs(base_l - 38.46) < 1e-9, "base_l drifted");
assert(groove_depth > 0 && groove_depth < pcb_t, "groove depth out of range");
assert(h_apex > 0, "groove back would close before the board edge");
assert(groove_inset > 0 && groove_inset < wall_t_sensor);
assert(z_sensor_bottom < z_expansion_bottom);
assert(plate_t_min <= plate_t && plate_t <= plate_t_max);
assert(gap_sensor_to_expansion >= 4.0, "board-to-board gap below the print-tested value");
assert(y_gy91_stop < y_gy87_stop, "sensor slots would overlap");
assert(y_gy87_stop > y_exp_ent, "sensor slot runs past the expansion board");
assert(abs(y_exp_ent - sensor_overhang) < 1e-9, "expansion board inset drifted");
assert(expansion_slot_w > expansion_slide, "orientation check: slot width is 37.3");
assert(gy87_slot_w > gy87_slide && gy91_slot_w > gy91_slide);

/* ---------------- report ---------------- */

echo("---- supermini_base parameters ----");
echo(str("base plate        : ", base_w, " (X) x ", base_l, " (Y) x ", plate_t));
echo(str("wall thickness    : sensor ", wall_t_sensor, " / expansion ", wall_t_expansion));
echo(str("slot width / slide: exp ", expansion_slot_w, "/", expansion_slide,
         "  GY87 ", gy87_slot_w, "/", gy87_slide,
         "  GY91 ", gy91_slot_w, "/", gy91_slide));
echo(str("groove            : flat top + 45 deg bottom, depth ", groove_depth, ", opening ", h_open, ", back ", h_apex));
echo(str("inner-face gaps   : exp ", slot_gap(expansion_slot_w),
         " / GY87 ", slot_gap(gy87_slot_w),
         " / GY91 ", slot_gap(gy91_slot_w), "  (board minus 0.80)"));
echo(str("z centers         : sensor ", z_sensor_center, " / expansion ", z_expansion_center));
echo(str("wall tops         : ", top_sensor, " / ", top_expansion));
echo(str("gap sensor->exp   : ", gap_sensor_to_expansion));
echo(str("Y ranges          : exp ", y_exp_ent, "..", y_exp_stop,
         "  GY91 ", y_gy91_ent, "..", y_gy91_stop,
         "  GY87 ", y_gy87_stop, "..", y_gy87_ent));
