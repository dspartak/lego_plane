"""
Procedural LEGO Plane (Baseplate & Studs) SOP Network & HDA Parameter Builder
for SideFX Houdini 20.5+.

Generates a procedural plane or 3D LEGO baseplate covered with watertight,
beveled cylindrical LEGO studs whose size, proportions, grid density,
orientation, and plastic color can be adjusted interactively.
"""

import hou


# ==============================================================================
# VEX KERNEL 1: Compute Exact LEGO Layout (Detail Wrangle)
# ==============================================================================
VEX_COMPUTE_LAYOUT = r"""// Compute exact LEGO plate & stud grid dimensions as detail attributes
int size_mode = chi("size_mode");       // 0 = By Plane Size, 1 = By Stud Count
int fit_mode = chi("fit_mode");         // 0 = Exact Plane Size, 1 = Snap Plane to Studs
int plate_type = chi("plate_type");     // 0 = 3D Plate, 1 = Flat Plane

float pitch = max(0.005, chf("stud_size"));
float margin = max(0.0, chf("plane_margin")) * pitch;

int nx = 1;
int nz = 1;
float plate_x = pitch;
float plate_z = pitch;

if (size_mode == 0) {
    // Fixed plane size: changing stud_size recalculates how many studs fit
    float req_x = max(pitch, chf("plane_sizex"));
    float req_z = max(pitch, chf("plane_sizez"));

    float usable_x = max(pitch, req_x - 2.0 * margin);
    float usable_z = max(pitch, req_z - 2.0 * margin);

    nx = max(1, int(floor((usable_x + 1e-5) / pitch)));
    nz = max(1, int(floor((usable_z + 1e-5) / pitch)));

    if (fit_mode == 1) {
        plate_x = float(nx) * pitch + 2.0 * margin;
        plate_z = float(nz) * pitch + 2.0 * margin;
    } else {
        plate_x = req_x;
        plate_z = req_z;
    }
} else {
    // By stud count (NxM): changing stud_size scales both studs and plate proportionally
    nx = max(1, chi("stud_countx"));
    nz = max(1, chi("stud_countz"));
    plate_x = float(nx) * pitch + 2.0 * margin;
    plate_z = float(nz) * pitch + 2.0 * margin;
}

float thick = (plate_type == 0) ? max(0.001, chf("plate_thickness") * pitch) : 0.0;
float stud_r = clamp(chf("stud_diameter"), 0.10, 0.96) * 0.5 * pitch;
float stud_h = max(0.002, chf("stud_height") * pitch);

// Compute pivot Y offset (before orientation)
int pivot_mode = chi("pivot_mode"); // 0 = Bottom Center, 1 = Top Surface, 2 = Center
float pivot_ty = 0.0;
if (pivot_mode == 1) {
    pivot_ty = -thick;
} else if (pivot_mode == 2) {
    pivot_ty = -0.5 * (thick + stud_h);
}

i@nx = nx;
i@nz = nz;
i@plate_type = plate_type;
f@pitch = pitch;
f@plate_x = plate_x;
f@plate_z = plate_z;
f@thick = thick;
f@stud_r = stud_r;
f@stud_h = stud_h;
f@pivot_ty = pivot_ty;
"""


# ==============================================================================
# VEX KERNEL 2: Build Base Plane or 3D Plate (Detail Wrangle, Input 0 = Layout)
# ==============================================================================
VEX_BUILD_BASE = r"""// Build clean flat plane or watertight 3D baseplate with optional stud-aligned subdivisions
int nx = detail(0, "nx");
int nz = detail(0, "nz");
int plate_type = detail(0, "plate_type");
float pitch = detail(0, "pitch");
float plate_x = detail(0, "plate_x");
float plate_z = detail(0, "plate_z");
float thick = detail(0, "thick");

int do_subdivs = chi("plane_subdivs");
int add_uvs = chi("add_uvs");

// Build X and Z grid coordinate arrays
float xs[];
float zs[];

float hx = 0.5 * plate_x;
float hz = 0.5 * plate_z;

if (do_subdivs) {
    float grid_hx = 0.5 * float(nx) * pitch;
    float grid_hz = 0.5 * float(nz) * pitch;
    float eps = pitch * 0.002;

    if (hx > grid_hx + eps) {
        append(xs, -hx);
    }
    for (int i = 0; i <= nx; i++) {
        append(xs, -grid_hx + float(i) * pitch);
    }
    if (hx > grid_hx + eps) {
        append(xs, hx);
    }

    if (hz > grid_hz + eps) {
        append(zs, -hz);
    }
    for (int j = 0; j <= nz; j++) {
        append(zs, -grid_hz + float(j) * pitch);
    }
    if (hz > grid_hz + eps) {
        append(zs, hz);
    }
} else {
    xs = array(-hx, hx);
    zs = array(-hz, hz);
}

int n_x = len(xs);
int n_z = len(zs);

if (plate_type == 1) {
    // --- FLAT PLANE at Y = 0, facing +Y ---
    int pts[];
    resize(pts, n_x * n_z);
    for (int j = 0; j < n_z; j++) {
        for (int i = 0; i < n_x; i++) {
            int p = addpoint(0, set(xs[i], 0.0, zs[j]));
            pts[j * n_x + i] = p;
        }
    }

    for (int j = 0; j < n_z - 1; j++) {
        for (int i = 0; i < n_x - 1; i++) {
            int p00 = pts[j * n_x + i];
            int p10 = pts[j * n_x + (i + 1)];
            int p11 = pts[(j + 1) * n_x + (i + 1)];
            int p01 = pts[(j + 1) * n_x + i];

            // Houdini left-hand rule: clockwise from +Y -> (x0,z0) -> (x1,z0) -> (x1,z1) -> (x0,z1)
            int pr = addprim(0, "poly");
            addvertex(0, pr, p00);
            addvertex(0, pr, p10);
            addvertex(0, pr, p11);
            addvertex(0, pr, p01);
            setprimgroup(0, "plane_base", pr, 1);

            if (add_uvs) {
                float u0 = (xs[i] + hx) / plate_x;
                float u1 = (xs[i + 1] + hx) / plate_x;
                float v0 = (hz - zs[j]) / plate_z;
                float v1 = (hz - zs[j + 1]) / plate_z;
                setvertexattrib(0, "uv", pr, 0, set(u0, v0, 0.0));
                setvertexattrib(0, "uv", pr, 1, set(u1, v0, 0.0));
                setvertexattrib(0, "uv", pr, 2, set(u1, v1, 0.0));
                setvertexattrib(0, "uv", pr, 3, set(u0, v1, 0.0));
            }
        }
    }
} else {
    // --- WATERTIGHT 3D BASEPLATE from Y = 0 to Y = thick ---
    int top_pts[];
    int bot_pts[];
    resize(top_pts, n_x * n_z);
    resize(bot_pts, n_x * n_z);

    for (int j = 0; j < n_z; j++) {
        for (int i = 0; i < n_x; i++) {
            top_pts[j * n_x + i] = addpoint(0, set(xs[i], thick, zs[j]));
            bot_pts[j * n_x + i] = addpoint(0, set(xs[i], 0.0, zs[j]));
        }
    }

    // Top face (+Y) and Bottom face (-Y)
    for (int j = 0; j < n_z - 1; j++) {
        for (int i = 0; i < n_x - 1; i++) {
            float u0 = (xs[i] + hx) / plate_x;
            float u1 = (xs[i + 1] + hx) / plate_x;
            float v0_top = (hz - zs[j]) / plate_z;
            float v1_top = (hz - zs[j + 1]) / plate_z;
            float v0_bot = (zs[j] + hz) / plate_z;
            float v1_bot = (zs[j + 1] + hz) / plate_z;

            // Top quad (+Y normal: clockwise from +Y)
            int pt00 = top_pts[j * n_x + i];
            int pt10 = top_pts[j * n_x + (i + 1)];
            int pt11 = top_pts[(j + 1) * n_x + (i + 1)];
            int pt01 = top_pts[(j + 1) * n_x + i];

            int pr_top = addprim(0, "poly");
            addvertex(0, pr_top, pt00);
            addvertex(0, pr_top, pt10);
            addvertex(0, pr_top, pt11);
            addvertex(0, pr_top, pt01);
            setprimgroup(0, "plane_base", pr_top, 1);

            if (add_uvs) {
                setvertexattrib(0, "uv", pr_top, 0, set(u0, v0_top, 0.0));
                setvertexattrib(0, "uv", pr_top, 1, set(u1, v0_top, 0.0));
                setvertexattrib(0, "uv", pr_top, 2, set(u1, v1_top, 0.0));
                setvertexattrib(0, "uv", pr_top, 3, set(u0, v1_top, 0.0));
            }

            // Bottom quad (-Y normal, reversed winding)
            int pb00 = bot_pts[j * n_x + i];
            int pb10 = bot_pts[j * n_x + (i + 1)];
            int pb11 = bot_pts[(j + 1) * n_x + (i + 1)];
            int pb01 = bot_pts[(j + 1) * n_x + i];

            int pr_bot = addprim(0, "poly");
            addvertex(0, pr_bot, pb00);
            addvertex(0, pr_bot, pb01);
            addvertex(0, pr_bot, pb11);
            addvertex(0, pr_bot, pb10);
            setprimgroup(0, "plane_base", pr_bot, 1);

            if (add_uvs) {
                setvertexattrib(0, "uv", pr_bot, 0, set(u0, v0_bot, 0.0));
                setvertexattrib(0, "uv", pr_bot, 1, set(u0, v1_bot, 0.0));
                setvertexattrib(0, "uv", pr_bot, 2, set(u1, v1_bot, 0.0));
                setvertexattrib(0, "uv", pr_bot, 3, set(u1, v0_bot, 0.0));
            }
        }
    }

    float v_h = thick / max(plate_x, plate_z);

    // Front side (+Z normal, j = n_z - 1)
    int j_front = n_z - 1;
    for (int i = 0; i < n_x - 1; i++) {
        int b0 = bot_pts[j_front * n_x + i];
        int b1 = bot_pts[j_front * n_x + (i + 1)];
        int t1 = top_pts[j_front * n_x + (i + 1)];
        int t0 = top_pts[j_front * n_x + i];

        int pr = addprim(0, "poly");
        addvertex(0, pr, b0);
        addvertex(0, pr, t0);
        addvertex(0, pr, t1);
        addvertex(0, pr, b1);
        setprimgroup(0, "plane_base", pr, 1);

        if (add_uvs) {
            float u0 = (xs[i] + hx) / plate_x;
            float u1 = (xs[i + 1] + hx) / plate_x;
            setvertexattrib(0, "uv", pr, 0, set(u0, 0.0, 0.0));
            setvertexattrib(0, "uv", pr, 1, set(u0, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 2, set(u1, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 3, set(u1, 0.0, 0.0));
        }
    }

    // Back side (-Z normal, j = 0)
    for (int i = 0; i < n_x - 1; i++) {
        int b0 = bot_pts[i];
        int b1 = bot_pts[i + 1];
        int t1 = top_pts[i + 1];
        int t0 = top_pts[i];

        int pr = addprim(0, "poly");
        addvertex(0, pr, b1);
        addvertex(0, pr, t1);
        addvertex(0, pr, t0);
        addvertex(0, pr, b0);
        setprimgroup(0, "plane_base", pr, 1);

        if (add_uvs) {
            float bu0 = 1.0 - (xs[i] + hx) / plate_x;
            float bu1 = 1.0 - (xs[i + 1] + hx) / plate_x;
            setvertexattrib(0, "uv", pr, 0, set(bu1, 0.0, 0.0));
            setvertexattrib(0, "uv", pr, 1, set(bu1, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 2, set(bu0, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 3, set(bu0, 0.0, 0.0));
        }
    }

    // Right side (+X normal, i = n_x - 1)
    int i_right = n_x - 1;
    for (int j = 0; j < n_z - 1; j++) {
        int b0 = bot_pts[j * n_x + i_right];
        int b1 = bot_pts[(j + 1) * n_x + i_right];
        int t1 = top_pts[(j + 1) * n_x + i_right];
        int t0 = top_pts[j * n_x + i_right];

        int pr = addprim(0, "poly");
        addvertex(0, pr, b1);
        addvertex(0, pr, t1);
        addvertex(0, pr, t0);
        addvertex(0, pr, b0);
        setprimgroup(0, "plane_base", pr, 1);

        if (add_uvs) {
            float ru0 = 1.0 - (zs[j] + hz) / plate_z;
            float ru1 = 1.0 - (zs[j + 1] + hz) / plate_z;
            setvertexattrib(0, "uv", pr, 0, set(ru1, 0.0, 0.0));
            setvertexattrib(0, "uv", pr, 1, set(ru1, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 2, set(ru0, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 3, set(ru0, 0.0, 0.0));
        }
    }

    // Left side (-X normal, i = 0)
    for (int j = 0; j < n_z - 1; j++) {
        int b0 = bot_pts[j * n_x];
        int b1 = bot_pts[(j + 1) * n_x];
        int t1 = top_pts[(j + 1) * n_x];
        int t0 = top_pts[j * n_x];

        int pr = addprim(0, "poly");
        addvertex(0, pr, b0);
        addvertex(0, pr, t0);
        addvertex(0, pr, t1);
        addvertex(0, pr, b1);
        setprimgroup(0, "plane_base", pr, 1);

        if (add_uvs) {
            float w0 = (zs[j] + hz) / plate_z;
            float w1 = (zs[j + 1] + hz) / plate_z;
            setvertexattrib(0, "uv", pr, 0, set(w0, 0.0, 0.0));
            setvertexattrib(0, "uv", pr, 1, set(w0, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 2, set(w1, v_h, 0.0));
            setvertexattrib(0, "uv", pr, 3, set(w1, 0.0, 0.0));
        }
    }
}
"""


# ==============================================================================
# VEX KERNEL 3: Build Single Watertight LEGO Stud Prototype (Detail Wrangle)
# ==============================================================================
VEX_BUILD_STUD = r"""// Generate one clean, watertight, optionally beveled & hollow LEGO stud centered at X=0, Z=0, base at Y=0
float R = detail(0, "stud_r");
float H = detail(0, "stud_h");
float thick = detail(0, "thick");
int plate_type = detail(0, "plate_type");

int segs = clamp(chi("stud_segments"), 6, 64);
float bevel_amt = clamp(chf("stud_bevel"), 0.0, 0.45);
int hollow = chi("hollow_studs");
float hollow_wall = clamp(chf("hollow_wall"), 0.12, 0.80);
int add_uvs = chi("add_uvs");

// Slight embed into 3D plate so no hairline seam ever appears; flush at Y=0 for flat plane
float y_base = (plate_type == 0) ? -min(thick * 0.20, H * 0.10) : 0.0;
float y_top = H;

float ring_y[];
float ring_r[];

if (!hollow) {
    // --- SOLID CLASSIC LEGO STUD ---
    float b = (bevel_amt > 0.0005) ? min(bevel_amt * R, min(R * 0.42, H * 0.45)) : 0.0;
    if (b > 0.0001) {
        ring_y = array(y_base, y_top - b, y_top - b * 0.2929, y_top);
        ring_r = array(R,      R,         R - b * 0.2929,     R - b);
    } else {
        ring_y = array(y_base, y_top);
        ring_r = array(R,      R);
    }
} else {
    // --- HOLLOW TECHNIC-STYLE LEGO STUD ---
    float R_in = max(R * 0.12, R * (1.0 - hollow_wall));
    float wall_w = max(0.0005, R - R_in);
    float b = (bevel_amt > 0.0005) ? min(bevel_amt * R, min(wall_w * 0.35, H * 0.38)) : 0.0;
    float y_floor = max(y_base + (y_top - y_base) * 0.15, 0.0);

    if (b > 0.0001) {
        ring_y = array(
            y_base,
            y_top - b,
            y_top - b * 0.2929,
            y_top,
            y_top,
            y_top - b * 0.2929,
            y_top - b,
            y_floor
        );
        ring_r = array(
            R,
            R,
            R - b * 0.2929,
            R - b,
            R_in + b,
            R_in + b * 0.2929,
            R_in,
            R_in
        );
    } else {
        ring_y = array(y_base, y_top, y_top, y_floor);
        ring_r = array(R,      R,     R_in,  R_in);
    }
}

int n_rings = len(ring_y);
float two_pi = 6.28318530718;

int pts[];
resize(pts, n_rings * segs);

for (int r_i = 0; r_i < n_rings; r_i++) {
    float yy = ring_y[r_i];
    float rr = ring_r[r_i];
    for (int k = 0; k < segs; k++) {
        float ang = two_pi * float(k) / float(segs);
        pts[r_i * segs + k] = addpoint(0, set(cos(ang) * rr, yy, sin(ang) * rr));
    }
}

// Revolution side/bevel/annulus quads with consistent outward normals
for (int r_i = 0; r_i < n_rings - 1; r_i++) {
    int row0 = r_i * segs;
    int row1 = (r_i + 1) * segs;
    float v0 = float(r_i) / float(n_rings - 1);
    float v1 = float(r_i + 1) / float(n_rings - 1);

    for (int k = 0; k < segs; k++) {
        int kn = (k + 1) % segs;
        int pr = addprim(0, "poly");
        addvertex(0, pr, pts[row0 + k]);
        addvertex(0, pr, pts[row0 + kn]);
        addvertex(0, pr, pts[row1 + kn]);
        addvertex(0, pr, pts[row1 + k]);
        setprimgroup(0, "lego_studs", pr, 1);

        if (add_uvs) {
            float u0 = float(k) / float(segs);
            float u1 = float(k + 1) / float(segs);
            setvertexattrib(0, "uv", pr, 0, set(u0, v0, 0.0));
            setvertexattrib(0, "uv", pr, 1, set(u1, v0, 0.0));
            setvertexattrib(0, "uv", pr, 2, set(u1, v1, 0.0));
            setvertexattrib(0, "uv", pr, 3, set(u0, v1, 0.0));
        }
    }
}

// Top cap (solid stud) OR inner cavity floor cap (hollow stud) — both face +Y
int top_pr = addprim(0, "poly");
int top_row = (n_rings - 1) * segs;
float top_r = max(1e-5, ring_r[n_rings - 1]);
for (int k = 0; k < segs; k++) {
    addvertex(0, top_pr, pts[top_row + k]);
    if (add_uvs) {
        float ang = two_pi * float(k) / float(segs);
        setvertexattrib(0, "uv", top_pr, k, set(0.5 + 0.5 * cos(ang), 0.5 - 0.5 * sin(ang), 0.0));
    }
}
setprimgroup(0, "lego_studs", top_pr, 1);

// Bottom cap (-Y outward normal) so the stud is 100% watertight
int bot_pr = addprim(0, "poly");
for (int k = 0; k < segs; k++) {
    int idx = segs - 1 - k;
    addvertex(0, bot_pr, pts[idx]);
    if (add_uvs) {
        float ang = two_pi * float(idx) / float(segs);
        setvertexattrib(0, "uv", bot_pr, k, set(0.5 + 0.5 * cos(ang), 0.5 + 0.5 * sin(ang), 0.0));
    }
}
setprimgroup(0, "lego_studs", bot_pr, 1);
"""


# ==============================================================================
# VEX KERNEL 4: Build Stud Grid Copy Points (Detail Wrangle, Input 0 = Layout)
# ==============================================================================
VEX_BUILD_STUD_POINTS = r"""// Create centered NxM grid points at Y = thick for copying LEGO studs
int nx = detail(0, "nx");
int nz = detail(0, "nz");
float pitch = detail(0, "pitch");
float thick = detail(0, "thick");
float stud_r = detail(0, "stud_r");

float jitter = clamp(chf("stud_scale_jitter"), 0.0, 0.6);
int seed = chi("stud_seed");

float start_x = -0.5 * float(nx - 1) * pitch;
float start_z = -0.5 * float(nz - 1) * pitch;
float max_safe_scale = (stud_r > 1e-5) ? (0.485 * pitch / stud_r) : 1.0;

vector4 id_orient = set(0.0, 0.0, 0.0, 1.0);

int idx = 0;
for (int iz = 0; iz < nz; iz++) {
    float pz = start_z + float(iz) * pitch;
    for (int ix = 0; ix < nx; ix++) {
        float px = start_x + float(ix) * pitch;
        int pt = addpoint(0, set(px, thick, pz));

        setpointattrib(0, "stud_ix", pt, ix);
        setpointattrib(0, "stud_iz", pt, iz);
        setpointattrib(0, "stud_id", pt, idx);
        setpointattrib(0, "orient", pt, id_orient);
        float plate_x = detail(0, "plate_x");
        float plate_z = detail(0, "plate_z");
        float u_pt = (px + 0.5 * plate_x) / max(1e-5, plate_x);
        float v_pt = (0.5 * plate_z - pz) / max(1e-5, plate_z);
        setpointattrib(0, "uv", pt, set(u_pt, v_pt, 0.0));

        float sc = 1.0;
        if (jitter > 0.0001) {
            float r = rand(float(idx) * 1.371 + float(seed) * 17.31);
            sc = clamp(1.0 + (r * 2.0 - 1.0) * jitter, 0.25, max_safe_scale);
        }
        vector sc_vec = set(sc, sc, sc);
        setpointattrib(0, "scale", pt, sc_vec);
        idx++;
    }
}
"""


# ==============================================================================
# VEX KERNEL 5: Apply LEGO Plastic Color (Point Wrangle)
# ==============================================================================
VEX_APPLY_COLOR = r"""// Assign classic LEGO plastic color or custom RGB color
int enable_color = chi("enable_color");
if (!enable_color) {
    return;
}

int preset = chi("color_preset");
vector col = set(0.08, 0.48, 0.19); // 0: Classic Green

if (preset == 1)      col = set(0.64, 0.66, 0.68); // Light Bluish Gray
else if (preset == 2) col = set(0.32, 0.34, 0.36); // Dark Bluish Gray
else if (preset == 3) col = set(0.74, 0.09, 0.08); // Bright Red
else if (preset == 4) col = set(0.05, 0.32, 0.68); // Bright Blue
else if (preset == 5) col = set(0.95, 0.78, 0.05); // Bright Yellow
else if (preset == 6) col = set(0.80, 0.72, 0.54); // Sand Tan
else if (preset == 7) col = set(0.92, 0.92, 0.91); // White
else if (preset == 8) col = set(0.07, 0.07, 0.08); // Black
else if (preset == 9) col = chv("custom_color");   // Custom Color

@Cd = col;
"""


# ==============================================================================
# VEX KERNEL 6: Seamless Top-Down Planar UV Projection for Unpacked Studs (Vertex Wrangle)
# ==============================================================================
VEX_PROJECT_STUD_UVS = r"""// Project top-down planar UVs matching the baseplate (+X = +U, -Z = +V)
if (!chi("add_uvs") || chi("pack_studs")) {
    return;
}
float plate_x = max(1e-5, detail(1, "plate_x"));
float plate_z = max(1e-5, detail(1, "plate_z"));
float hx = 0.5 * plate_x;
float hz = 0.5 * plate_z;
v@uv = set((@P.x + hx) / plate_x, (hz - @P.z) / plate_z, 0.0);
"""


# ==============================================================================
# HELPER FUNCTIONS
# ==============================================================================
def _set_parm(node, names, value):
    if isinstance(names, str):
        names = [names]
    for name in names:
        p = node.parm(name)
        if p is not None:
            p.set(value)
            return True
    return False


def _set_expr(node, names, expr):
    if isinstance(names, str):
        names = [names]
    for name in names:
        p = node.parm(name)
        if p is not None:
            p.setExpression(expr)
            return True
    return False


def _add_spare_links(wrangle, links):
    """Add spare parameters to an Attribute Wrangle and channel-link them to the parent HDA."""
    ptg = wrangle.parmTemplateGroup()
    for item in links:
        name = item[0]
        ptype = item[1]
        expr = item[2]
        if ptype == "int":
            ptg.append(hou.IntParmTemplate(name, name, 1))
        elif ptype == "float":
            ptg.append(hou.FloatParmTemplate(name, name, 1))
        elif ptype == "vector":
            ptg.append(hou.FloatParmTemplate(name, name, 3))
    wrangle.setParmTemplateGroup(ptg)

    for item in links:
        name = item[0]
        ptype = item[1]
        expr = item[2]
        if ptype == "vector":
            # expr is a tuple of 3 expressions
            for idx, suffix in enumerate(("x", "y", "z")):
                p = wrangle.parm(f"{name}{suffix}")
                if p is not None:
                    p.setExpression(expr[idx])
        else:
            p = wrangle.parm(name)
            if p is not None:
                p.setExpression(expr)


# ==============================================================================
# HDA PARAMETER INTERFACE
# ==============================================================================
def build_parm_template_group():
    """Build the clean, intuitive HDA parameter interface for Sop/lego_plane."""
    ptg = hou.ParmTemplateGroup()

    # --- Top-Level Primary Controls (Always Visible) ---
    ptg.append(
        hou.MenuParmTemplate(
            "size_mode",
            "Режим размера (Size Mode)",
            menu_items=("0", "1"),
            menu_labels=(
                "Fixed Plane Size (По размеру плоскости)",
                "By Stud Count NxM (По количеству шипов)",
            ),
            default_value=0,
            help=(
                "Fixed Plane Size: задайте размер плоскости, а изменение «Размера шипа» автоматически "
                "пересчитает сколько шипов поместится.\n"
                "By Stud Count: задайте сетку шипов (например 16x16), а «Размер шипа» масштабирует всю плиту."
            ),
        )
    )
    ptg.append(
        hou.FloatParmTemplate(
            "stud_size",
            "Размер шипа / Шаг (Stud Size)",
            1,
            default_value=(0.1,),
            min=0.01,
            max=1.0,
            min_is_strict=True,
            help="Базовый размер одной ячейки LEGO (шаг между центрами шипов). Увеличивает или уменьшает шипы.",
        )
    )
    ptg.append(
        hou.FloatParmTemplate(
            "plane_size",
            "Размер плоскости X / Z (Plane Size)",
            2,
            default_value=(2.0, 2.0),
            min=0.05,
            max=20.0,
            naming_scheme=hou.parmNamingScheme.XYZW,
            disable_when="{ size_mode != 0 }",
            help="Ширина (X) и глубина (Z) плоскости в единицах Houdini.",
        )
    )
    ptg.append(
        hou.IntParmTemplate(
            "stud_count",
            "Количество шипов X / Z (Stud Count)",
            2,
            default_value=(16, 16),
            min=1,
            max=128,
            naming_scheme=hou.parmNamingScheme.XYZW,
            disable_when="{ size_mode != 1 }",
            help="Количество шипов LEGO по осям X и Z (например 16x16, 32x32, 48x48).",
        )
    )
    ptg.append(
        hou.MenuParmTemplate(
            "fit_mode",
            "Подгонка краёв (Edge Fit)",
            menu_items=("0", "1"),
            menu_labels=(
                "Exact Plane Size (Точный размер плоскости)",
                "Snap Plane to Studs (Подгонять плоскость под шипы)",
            ),
            default_value=0,
            disable_when="{ size_mode != 0 }",
            help="Exact: сохраняет точный размер плоскости и центрирует шипы; Snap: подрезает края ровно под сетку шипов.",
        )
    )
    ptg.append(
        hou.MenuParmTemplate(
            "plate_type",
            "Тип основы (Base Type)",
            menu_items=("0", "1"),
            menu_labels=(
                "3D LEGO Plate (Объёмная плита LEGO)",
                "Flat Plane (Плоский Plane)",
            ),
            default_value=0,
            help="Выберите между классической объёмной плитой LEGO и плоским односторонним Plane с шипами сверху.",
        )
    )
    ptg.append(hou.SeparatorParmTemplate("sep_top"))

    # --- Tab 1: Studs (Шипы LEGO) ---
    folder_studs = hou.FolderParmTemplate(
        "folder_studs",
        "1. Шипы LEGO (Studs)",
        folder_type=hou.folderType.Tabs,
    )
    folder_studs.addParmTemplate(
        hou.FloatParmTemplate(
            "stud_diameter",
            "Диаметр шипа (Stud Diameter Ratio)",
            1,
            default_value=(0.60,),
            min=0.15,
            max=0.95,
            help="Диаметр шипа относительно шага сетки. Реальный стандарт LEGO = 0.60 (4.8 мм / 8 мм).",
        )
    )
    folder_studs.addParmTemplate(
        hou.FloatParmTemplate(
            "stud_height",
            "Высота шипа (Stud Height Ratio)",
            1,
            default_value=(0.225,),
            min=0.03,
            max=1.50,
            help="Высота шипа относительно шага сетки. Реальный стандарт LEGO = 0.225 (1.8 мм / 8 мм).",
        )
    )
    folder_studs.addParmTemplate(
        hou.IntParmTemplate(
            "stud_segments",
            "Сегменты шипа (Segments)",
            1,
            default_value=(24,),
            min=6,
            max=64,
            help="Количество сегментов по окружности каждого шипа.",
        )
    )
    folder_studs.addParmTemplate(
        hou.FloatParmTemplate(
            "stud_bevel",
            "Фаска шипа (Stud Bevel)",
            1,
            default_value=(0.08,),
            min=0.0,
            max=0.40,
            help="Мягкая фаска по верхнему краю каждого шипа (0 = острый край).",
        )
    )
    folder_studs.addParmTemplate(hou.SeparatorParmTemplate("sep_hollow"))
    folder_studs.addParmTemplate(
        hou.ToggleParmTemplate(
            "hollow_studs",
            "Полые шипы (Hollow Technic Studs)",
            default_value=False,
            help="Делает шипы полыми внутри (в стиле LEGO Technic / открытых шипов).",
        )
    )
    folder_studs.addParmTemplate(
        hou.FloatParmTemplate(
            "hollow_wall",
            "Толщина стенки (Wall Ratio)",
            1,
            default_value=(0.33,),
            min=0.12,
            max=0.75,
            disable_when="{ hollow_studs == 0 }",
            help="Толщина стенки полого шипа относительно его радиуса (0.33 = стандарт LEGO).",
        )
    )
    folder_studs.addParmTemplate(hou.SeparatorParmTemplate("sep_jitter"))
    folder_studs.addParmTemplate(
        hou.FloatParmTemplate(
            "stud_scale_jitter",
            "Случайный разброс размера (Scale Jitter)",
            1,
            default_value=(0.0,),
            min=0.0,
            max=0.50,
            help="Небольшая случайная вариация масштаба отдельных шипов (0 = идеально одинаковые).",
        )
    )
    folder_studs.addParmTemplate(
        hou.IntParmTemplate(
            "stud_seed",
            "Seed вариации (Seed)",
            1,
            default_value=(42,),
            min=0,
            max=10000,
            disable_when="{ stud_scale_jitter <= 0 }",
        )
    )

    # --- Tab 2: Plane & Plate (Плоскость и Основа) ---
    folder_plane = hou.FolderParmTemplate(
        "folder_plane",
        "2. Плоскость и Основа (Plane & Plate)",
        folder_type=hou.folderType.Tabs,
    )
    folder_plane.addParmTemplate(
        hou.FloatParmTemplate(
            "plate_thickness",
            "Толщина плиты (Thickness Ratio)",
            1,
            default_value=(0.32,),
            min=0.02,
            max=2.0,
            disable_when="{ plate_type != 0 }",
            help="Толщина 3D-плиты относительно шага шипа (тонкая базовая пластина ~0.16, стандартная плита ~0.40).",
        )
    )
    folder_plane.addParmTemplate(
        hou.ToggleParmTemplate(
            "plate_bevel",
            "Фаска краёв плиты (Plate Bevel)",
            default_value=True,
            disable_when="{ plate_type != 0 }",
            help="Добавляет аккуратную фаску на внешние рёбра 3D-плиты.",
        )
    )
    folder_plane.addParmTemplate(
        hou.FloatParmTemplate(
            "plate_bevel_ratio",
            "Размер фаски плиты (Bevel Amount)",
            1,
            default_value=(0.035,),
            min=0.002,
            max=0.25,
            disable_when="{ plate_type != 0 } { plate_bevel == 0 }",
            help="Размер фаски краёв плиты относительно шага шипа.",
        )
    )
    folder_plane.addParmTemplate(
        hou.FloatParmTemplate(
            "plane_margin",
            "Отступ от краёв (Border Margin)",
            1,
            default_value=(0.0,),
            min=0.0,
            max=2.0,
            help="Дополнительная гладкая рамка вокруг сетки шипов (в долях от шага шипа).",
        )
    )
    folder_plane.addParmTemplate(
        hou.ToggleParmTemplate(
            "plane_subdivs",
            "Разбиение плоскости по сетке шипов (Subdivisions)",
            default_value=True,
            help="Разбивает плоскость на квады под каждым шипом (удобно для дальнейшей деформации/изгиба).",
        )
    )
    folder_plane.addParmTemplate(hou.SeparatorParmTemplate("sep_xform"))
    folder_plane.addParmTemplate(
        hou.MenuParmTemplate(
            "orient_plane",
            "Ориентация (Orientation)",
            menu_items=("0", "1", "2"),
            menu_labels=(
                "XZ Plane (Горизонтальная, шипы вверх +Y)",
                "XY Plane (Вертикальная, шипы вперёд +Z)",
                "YZ Plane (Вертикальная, шипы вправо +X)",
            ),
            default_value=0,
        )
    )
    folder_plane.addParmTemplate(
        hou.MenuParmTemplate(
            "pivot_mode",
            "Опорная точка (Pivot)",
            menu_items=("0", "1", "2"),
            menu_labels=(
                "Bottom Center (Низ плиты на Y = 0)",
                "Top Surface (Верх плоскости на Y = 0)",
                "Center (Центр геометрии)",
            ),
            default_value=0,
        )
    )

    # --- Tab 3: Color & Output (Цвет и Вывод) ---
    folder_out = hou.FolderParmTemplate(
        "folder_out",
        "3. Цвет и Вывод (Color & Output)",
        folder_type=hou.folderType.Tabs,
    )
    folder_out.addParmTemplate(
        hou.ToggleParmTemplate(
            "enable_color",
            "Назначить цвет LEGO (Plastic Color)",
            default_value=True,
        )
    )
    folder_out.addParmTemplate(
        hou.MenuParmTemplate(
            "color_preset",
            "Пресет цвета LEGO (Color Preset)",
            menu_items=("0", "1", "2", "3", "4", "5", "6", "7", "8", "9"),
            menu_labels=(
                "Classic Green (Классическая зелёная плита)",
                "Light Bluish Gray (Светло-серый)",
                "Dark Bluish Gray (Тёмно-серый)",
                "Bright Red (Красный)",
                "Bright Blue (Синий)",
                "Bright Yellow (Жёлтый)",
                "Sand Tan (Песочный)",
                "White (Белый)",
                "Black (Чёрный)",
                "Custom Color (Свой цвет)",
            ),
            default_value=0,
            disable_when="{ enable_color == 0 }",
        )
    )
    folder_out.addParmTemplate(
        hou.FloatParmTemplate(
            "custom_color",
            "Свой цвет (Custom Color)",
            3,
            default_value=(0.08, 0.48, 0.19),
            min=0.0,
            max=1.0,
            look=hou.parmLook.ColorSquare,
            naming_scheme=hou.parmNamingScheme.RGBA,
            disable_when="{ enable_color == 0 } { color_preset != 9 }",
        )
    )
    folder_out.addParmTemplate(hou.SeparatorParmTemplate("sep_out"))
    folder_out.addParmTemplate(
        hou.ToggleParmTemplate(
            "pack_studs",
            "Packed Primitives для шипов (Быстрый вьюпорт)",
            default_value=False,
            help="Упаковывает шипы в Packed Primitives для сверхбыстрой работы с огромными плитами (например 100x100).",
        )
    )
    folder_out.addParmTemplate(
        hou.ToggleParmTemplate(
            "add_uvs",
            "Генерировать UV-координаты (UVs)",
            default_value=True,
        )
    )
    folder_out.addParmTemplate(
        hou.FloatParmTemplate(
            "cusp_angle",
            "Угол сглаживания нормалей (Cusp Angle)",
            1,
            default_value=(40.0,),
            min=0.0,
            max=180.0,
            help="Обеспечивает чёткие пластиковые грани на краях и гладкие цилиндры на шипах.",
        )
    )

    ptg.append(folder_studs)
    ptg.append(folder_plane)
    ptg.append(folder_out)
    return ptg


# ==============================================================================
# SOP SUBNETWORK BUILDER
# ==============================================================================
def build_lego_plane_subnet(parent_geo, node_name="lego_plane"):
    """Construct the complete LEGO Plane SOP subnetwork ready for use or HDA compilation."""
    subnet = parent_geo.createNode("subnet", node_name)
    subnet.setColor(hou.Color((0.12, 0.68, 0.36)))
    subnet.setUserData("nodeshape", "rounded")
    subnet.setParmTemplateGroup(build_parm_template_group())

    # 1. Compute exact layout metrics once as detail attributes
    layout_wrangle = subnet.createNode("attribwrangle", "compute_layout")
    _set_parm(layout_wrangle, "class", 0)  # Detail
    _set_parm(layout_wrangle, "snippet", VEX_COMPUTE_LAYOUT)
    _add_spare_links(
        layout_wrangle,
        [
            ("size_mode", "int", 'ch("../size_mode")'),
            ("fit_mode", "int", 'ch("../fit_mode")'),
            ("plate_type", "int", 'ch("../plate_type")'),
            ("stud_size", "float", 'ch("../stud_size")'),
            ("plane_sizex", "float", 'ch("../plane_sizex")'),
            ("plane_sizez", "float", 'ch("../plane_sizey")'),
            ("stud_countx", "int", 'ch("../stud_countx")'),
            ("stud_countz", "int", 'ch("../stud_county")'),
            ("plane_margin", "float", 'ch("../plane_margin")'),
            ("plate_thickness", "float", 'ch("../plate_thickness")'),
            ("stud_diameter", "float", 'ch("../stud_diameter")'),
            ("stud_height", "float", 'ch("../stud_height")'),
            ("pivot_mode", "int", 'ch("../pivot_mode")'),
        ],
    )

    # 2. Base Plane / 3D Plate Branch
    base_wrangle = subnet.createNode("attribwrangle", "build_base_plane")
    base_wrangle.setInput(0, layout_wrangle)
    _set_parm(base_wrangle, "class", 0)  # Detail
    _set_parm(base_wrangle, "snippet", VEX_BUILD_BASE)
    _add_spare_links(
        base_wrangle,
        [
            ("plane_subdivs", "int", 'ch("../plane_subdivs")'),
            ("add_uvs", "int", 'ch("../add_uvs")'),
        ],
    )

    # Optional bevel on 3D plate outer 90-degree edges only (ignoreflat keeps top/bottom grid clean!)
    base_bevel = subnet.createNode("polybevel", "plate_edge_bevel")
    base_bevel.setInput(0, base_wrangle)
    _set_expr(
        base_bevel,
        ["offset", "dist"],
        'min(ch("../plate_bevel_ratio") * max(0.005, ch("../stud_size")), '
        '0.35 * max(0.001, ch("../plate_thickness") * max(0.005, ch("../stud_size"))))',
    )
    _set_parm(base_bevel, "divisions", 2)
    _set_parm(base_bevel, "ignoreflat", 1)
    _set_parm(base_bevel, "flatangle", 15.0)

    switch_base_bevel = subnet.createNode("switch", "switch_plate_bevel")
    switch_base_bevel.setInput(0, base_wrangle)
    switch_base_bevel.setInput(1, base_bevel)
    _set_expr(switch_base_bevel, "input", 'ch("../plate_type") == 0 && ch("../plate_bevel") == 1')

    base_color = subnet.createNode("attribwrangle", "color_base")
    base_color.setInput(0, switch_base_bevel)
    _set_parm(base_color, "class", 2)  # Point
    _set_parm(base_color, "snippet", VEX_APPLY_COLOR)
    _add_spare_links(
        base_color,
        [
            ("enable_color", "int", 'ch("../enable_color")'),
            ("color_preset", "int", 'ch("../color_preset")'),
            (
                "custom_color",
                "vector",
                ('ch("../custom_colorr")', 'ch("../custom_colorg")', 'ch("../custom_colorb")'),
            ),
        ],
    )

    base_normals = subnet.createNode("normal", "base_normals")
    base_normals.setInput(0, base_color)
    _set_expr(base_normals, "cuspangle", 'ch("../cusp_angle")')

    # 3. Single Stud Prototype Branch
    stud_wrangle = subnet.createNode("attribwrangle", "build_stud_proto")
    stud_wrangle.setInput(0, layout_wrangle)
    _set_parm(stud_wrangle, "class", 0)  # Detail
    _set_parm(stud_wrangle, "snippet", VEX_BUILD_STUD)
    _add_spare_links(
        stud_wrangle,
        [
            ("stud_segments", "int", 'ch("../stud_segments")'),
            ("stud_bevel", "float", 'ch("../stud_bevel")'),
            ("hollow_studs", "int", 'ch("../hollow_studs")'),
            ("hollow_wall", "float", 'ch("../hollow_wall")'),
            ("add_uvs", "int", 'ch("../add_uvs")'),
        ],
    )

    stud_color = subnet.createNode("attribwrangle", "color_stud")
    stud_color.setInput(0, stud_wrangle)
    _set_parm(stud_color, "class", 2)  # Point
    _set_parm(stud_color, "snippet", VEX_APPLY_COLOR)
    _add_spare_links(
        stud_color,
        [
            ("enable_color", "int", 'ch("../enable_color")'),
            ("color_preset", "int", 'ch("../color_preset")'),
            (
                "custom_color",
                "vector",
                ('ch("../custom_colorr")', 'ch("../custom_colorg")', 'ch("../custom_colorb")'),
            ),
        ],
    )

    stud_normals = subnet.createNode("normal", "stud_normals")
    stud_normals.setInput(0, stud_color)
    _set_expr(stud_normals, "cuspangle", 'ch("../cusp_angle")')

    # 4. Stud Grid Points Branch
    stud_pts = subnet.createNode("attribwrangle", "build_stud_points")
    stud_pts.setInput(0, layout_wrangle)
    _set_parm(stud_pts, "class", 0)  # Detail
    _set_parm(stud_pts, "snippet", VEX_BUILD_STUD_POINTS)
    _add_spare_links(
        stud_pts,
        [
            ("stud_scale_jitter", "float", 'ch("../stud_scale_jitter")'),
            ("stud_seed", "int", 'ch("../stud_seed")'),
        ],
    )

    # 5. Copy Stud Prototype to Grid Points (with optional Packing)
    copy_studs = subnet.createNode("copytopoints", "copy_lego_studs")
    copy_studs.setInput(0, stud_normals)
    copy_studs.setInput(1, stud_pts)
    _set_expr(copy_studs, "pack", 'ch("../pack_studs")')

    # 5b. Project seamless top-down planar UVs onto unpacked studs (matches baseplate UVs)
    stud_uv_proj = subnet.createNode("attribwrangle", "project_stud_uvs")
    stud_uv_proj.setInput(0, copy_studs)
    stud_uv_proj.setInput(1, layout_wrangle)
    _set_parm(stud_uv_proj, "class", 3)  # Vertex
    _set_parm(stud_uv_proj, "snippet", VEX_PROJECT_STUD_UVS)
    _add_spare_links(
        stud_uv_proj,
        [
            ("add_uvs", "int", 'ch("../add_uvs")'),
            ("pack_studs", "int", 'ch("../pack_studs")'),
        ],
    )

    # 6. Merge Base + Studs
    merge_all = subnet.createNode("merge", "merge_lego_plane")
    merge_all.setInput(0, base_normals)
    merge_all.setInput(1, stud_uv_proj)

    # 7. Pivot Shift + Plane Orientation (XZ / XY / YZ)
    xform_out = subnet.createNode("xform", "apply_pivot_and_orient")
    xform_out.setInput(0, merge_all)
    _set_parm(xform_out, "xOrd", 0)  # SRT -> translate first, then rotate around origin? Wait: TRS vs SRT!
    # We want to shift by pivot_ty BEFORE rotating so pivot sits at (0,0,0) in all orientations!
    # In Houdini Transform SOP, xOrd = 4 ("Translate, Rotate, Scale" = TRS? Let's use two crisp transforms or exact xOrd!)
    # Two transforms (or single xform with p=0 and explicit pivot shift then orient) is 100% unambiguous:
    _set_expr(xform_out, "ty", 'detail("../compute_layout", "pivot_ty", 0)')

    orient_out = subnet.createNode("xform", "apply_orientation")
    orient_out.setInput(0, xform_out)
    _set_expr(orient_out, "rx", 'if(ch("../orient_plane") == 1, 90, 0)')
    _set_expr(orient_out, "rz", 'if(ch("../orient_plane") == 2, -90, 0)')

    # 8. Output
    out_null = subnet.createNode("null", "OUT_LEGO_PLANE")
    out_null.setInput(0, orient_out)

    output_node = subnet.createNode("output", "output0")
    output_node.setInput(0, out_null)
    output_node.setDisplayFlag(True)
    output_node.setRenderFlag(True)

    subnet.layoutChildren()
    return subnet
