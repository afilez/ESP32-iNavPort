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
// board_pins: 18 = 2x9 (original), 16 = 2x8.  Each pin removed shortens the
// board by half a 2.54 pitch along the slide.  Override with -D board_pins=16.
board_pins = is_undef(board_pins) ? 18 : board_pins;
expansion_slot_w = 36.80;   // board width 37.30 minus 0.50 (printed loose)
expansion_slide  = 25.30 - (18 - board_pins) * 1.27;   // along the slide

// Sensor modules, one of two
gy87_slot_w = 21.10;   // 21.30 minus 0.20: 2026-11-11 print feedback, still loose
gy87_slide  = 16.80;   // 17.00 minus 0.20, same feedback
gy91_slot_w = 20.50;   // given dimension, exact
gy91_slide  = 14.30;   // along the slide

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
// Elastic detent on the groove back face (vertical face). The board edge is
// pushed 0.15 outward as it rides over the 45 degree ramp.
entry_guide    = 1.00;   // straight run before the detent so the board can align
detent_tip_dep = 0.10;   // lower detent: board edge is 0.20, so 0.10 interference
groove_depth   = 1.00;
detent_len     = groove_depth - detent_tip_dep;
entry_lip      = entry_guide + 2 * detent_len;
wall_t_sensor    = 2.00;   // thinner: shorter walls deform less
wall_t_expansion = 2.90;   // taller wall: stiffer to resist deformation
plate_t      = 3.00;   // per print feedback
screw_y_inset = 8.00;
socket_h     = 8.50;   // informational only

/* ---------------- [D] derived ---------------- */

// V groove: both faces 45 degrees, apex at groove_depth. The board edge rests
// where the V height equals the board thickness, i.e. groove_depth - pcb_t/2.
groove_inset = groove_depth - pcb_t / 2;
function slot_gap(w) = w - 2 * groove_inset;       // inner-face distance

// Base plate width: flush with the outer faces of the expansion-board walls,
// so no plate area extends sideways beyond the walls. [U] 2026-11-11
base_w = slot_gap(expansion_slot_w) + 2 * wall_t_expansion;   // 42.20

// Base plate length: 2.54*2 margin around the expansion board plus the entry
// lip at both ends.
base_l = expansion_slide  + 2 * sensor_overhang + 2 * entry_lip;   // 41.06

z_sensor_center    = z_sensor_bottom    + pcb_t / 2;   // 3.80
z_expansion_center = z_expansion_bottom + pcb_t / 2;   // 10.80

// Groove cross-section: flat top face at the board top, 45 degree bottom face.
// The board edge rests where the slot height equals the board thickness.
h_open = 2 * groove_depth;              // V opening at the inner face
h_apex = 0;                             // V apex

top_sensor    = z_sensor_center    + pcb_t / 2 + wall_above_slot_max;  // 5.60
top_expansion = z_expansion_center + pcb_t / 2 + wall_above_slot_max;  // 11.60

sensor_top    = z_sensor_bottom + pcb_t;      // 4.60
expansion_top = z_expansion_bottom + pcb_t;   // 11.60
gap_sensor_to_expansion = z_expansion_bottom - sensor_top;   // 5.40
assembly_top = expansion_top + socket_h + pcb_t;             // 21.70

// Y extents. Sensor outer edges sit on the base plate edges.
y_exp_ent   = entry_lip + sensor_overhang;      // 7.88
y_exp_stop  = y_exp_ent + expansion_slide;      // 33.18
y_gy91_ent  = entry_lip;                        // 2.80
y_gy91_stop = y_gy91_ent + gy91_slide;          // 17.10
y_gy87_ent  = base_l - entry_lip;               // 38.26
y_gy87_stop = y_gy87_ent - gy87_slide;          // 21.46

/* ---------------- invariants ---------------- */

assert(abs(base_w - 42.20) < 1e-9, "base_w drifted");
assert(board_pins != 18 || abs(base_l - 41.06) < 1e-9, "base_l drifted");
assert(abs(base_w - (slot_gap(expansion_slot_w) + 2 * wall_t_expansion)) < 1e-9,
       "base_w must stay flush with the expansion wall outer faces");
assert(groove_depth > 0 && groove_depth < pcb_t, "groove depth out of range");
assert(detent_tip_dep > -groove_depth && detent_tip_dep < groove_inset, "detent tip out of range");
assert(entry_lip > groove_depth - detent_tip_dep, "entry lip shorter than the detent ramp");
assert(groove_inset > 0 && groove_inset < wall_t_sensor);
assert(z_sensor_bottom < z_expansion_bottom);
assert(plate_t_min <= plate_t && plate_t <= plate_t_max);
assert(gap_sensor_to_expansion >= 4.0, "board-to-board gap below the print-tested value");
assert(y_gy91_stop < y_gy87_stop, "sensor slots would overlap");
assert(y_gy87_stop > y_gy91_stop, "sensor slots would overlap");
assert(abs(y_exp_ent - sensor_overhang - entry_lip) < 1e-9, "expansion board inset drifted");
assert(gy87_slide > 0 && gy91_slide > 0 && gy87_slot_w > 0 && gy91_slot_w > 0);

/* ---------------- report ---------------- */

echo("---- supermini_base parameters ----");
echo(str("base plate        : ", base_w, " (X) x ", base_l, " (Y) x ", plate_t));
echo(str("base plate X      : flush with expansion wall outer faces (inner gap ",
         slot_gap(expansion_slot_w), " + 2 x ", wall_t_expansion, ")"));
echo(str("wall thickness    : sensor ", wall_t_sensor, " / expansion ", wall_t_expansion));
echo(str("slot width / slide: exp ", expansion_slot_w, "/", expansion_slide,
         "  GY87 ", gy87_slot_w, "/", gy87_slide,
         "  GY91 ", gy91_slot_w, "/", gy91_slide));
echo(str("groove            : V, both faces 45 deg, depth ", groove_depth, ", opening ", h_open));
echo(str("inner-face gaps   : exp ", slot_gap(expansion_slot_w),
         " / GY87 ", slot_gap(gy87_slot_w),
         " / GY91 ", slot_gap(gy91_slot_w), "  (board minus 0.40)"));
echo(str("z centers         : sensor ", z_sensor_center, " / expansion ", z_expansion_center));
echo(str("wall tops         : ", top_sensor, " / ", top_expansion));
echo(str("gap sensor->exp   : ", gap_sensor_to_expansion));
echo(str("detent            : back face, tip depth ", detent_tip_dep, ", ramp ", groove_depth - detent_tip_dep, ", entry lip ", entry_lip));
echo(str("Y ranges          : exp ", y_exp_ent, "..", y_exp_stop,
         "  GY91 ", y_gy91_ent, "..", y_gy91_stop,
         "  GY87 ", y_gy87_stop, "..", y_gy87_ent));
