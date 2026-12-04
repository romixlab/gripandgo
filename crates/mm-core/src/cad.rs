//! 3D CAD model loader (.stl ASCII/Binary and Wavefront .obj) and geometric/inertial
//! property extractor for Micromouse chassis simulation.

use serde::{Deserialize, Serialize};
use std::fmt;
use std::fs;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum CadUnits {
    #[default]
    Auto,
    Millimeters,
    Meters,
}

impl CadUnits {
    pub fn scale_for_extent(self, raw_max_span: f32) -> f32 {
        match self {
            Self::Millimeters => 0.001,
            Self::Meters => 1.0,
            Self::Auto => {
                // Micromice are ~50mm..200mm; if raw coordinates exceed 0.5, the CAD is in mm.
                if raw_max_span > 0.5 {
                    0.001
                } else {
                    1.0
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Tri3D {
    pub v0: [f32; 3],
    pub v1: [f32; 3],
    pub v2: [f32; 3],
    pub normal: [f32; 3],
}

/// A 2D top-down projected triangle in robot body coordinates (+X forward, +Y left)
/// sorted back-to-front by Z so top features render cleanly over lower chassis decks.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ProjectedTri2D {
    pub pts: [[f32; 2]; 3],
    pub z_avg: f32,
    /// Precomputed directional lighting factor in [0.25, 1.0].
    pub shade: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CadModel {
    pub source_name: String,
    pub triangle_count: usize,
    /// Total length along body +X/-X (meters).
    pub length_m: f32,
    /// Total width along body +Y/-Y (meters).
    pub width_m: f32,
    /// Total height along body +Z (meters).
    pub height_m: f32,
    /// Signed mesh volume in cubic meters (falls back to hull*height if open surface).
    pub volume_m3: f32,
    /// Center of mass offset relative to geometric footprint center (meters).
    pub com_offset_m: [f32; 3],
    /// Unit-mass yaw moment of inertia (`I_zz` / `mass_kg`) in m^2.
    pub unit_izz_m2: f32,
    /// Counter-clockwise 2D convex hull in body frame (+X forward, +Y left) for collisions.
    pub footprint_hull: Vec<[f32; 2]>,
    /// Decimated/sorted top-down 2D triangles for live CAD rendering.
    pub projected_tris: Vec<ProjectedTri2D>,
}

impl CadModel {
    /// Compute rotational moment of inertia `I_zz` (kg * m^2) for a given robot mass.
    pub fn yaw_inertia_kgm2(&self, mass_kg: f32) -> f32 {
        (self.unit_izz_m2 * mass_kg).max(1e-6)
    }

    /// Load an `.stl` (ASCII or Binary) or `.obj` 3D CAD file from disk.
    pub fn load_from_path(path: &Path, units: CadUnits) -> Result<Self, String> {
        let bytes = fs::read(path)
            .map_err(|e| format!("Failed to read CAD file '{}': {}", path.display(), e))?;
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let name = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("model")
            .to_owned();

        let tris = match ext.as_str() {
            "obj" => parse_obj(&bytes)?,
            "stl" => parse_stl(&bytes)?,
            _ => {
                // Try STL then OBJ
                parse_stl(&bytes).or_else(|_| parse_obj(&bytes))?
            }
        };

        Self::from_triangles(name, &tris, units)
    }

    /// Construct a default classic Micromouse chassis if no external CAD file is provided.
    ///
    /// # Panics
    ///
    /// Never in practice: the built-in parametric mesh always has triangles.
    pub fn default_classic_chassis() -> Self {
        let tris = generate_parametric_mouse_tris(94.0, 74.0, 28.0, true);
        Self::from_triangles(
            "classic_builtin.stl".to_owned(),
            &tris,
            CadUnits::Millimeters,
        )
        .expect("valid builtin CAD")
    }

    pub fn from_triangles(
        source_name: String,
        raw_tris: &[Tri3D],
        units: CadUnits,
    ) -> Result<Self, String> {
        if raw_tris.is_empty() {
            return Err(format!("CAD model '{source_name}' contains 0 triangles"));
        }

        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for t in raw_tris {
            for v in [t.v0, t.v1, t.v2] {
                for ((lo, hi), x) in min.iter_mut().zip(max.iter_mut()).zip(v) {
                    *lo = lo.min(x);
                    *hi = hi.max(x);
                }
            }
        }

        let span_x = (max[0] - min[0]).max(1e-6);
        let span_y = (max[1] - min[1]).max(1e-6);
        let span_z = (max[2] - min[2]).max(1e-6);
        let max_span = span_x.max(span_y).max(span_z);
        let scale = units.scale_for_extent(max_span);

        let mid_x = f32::midpoint(min[0], max[0]);
        let mid_y = f32::midpoint(min[1], max[1]);
        let min_z = min[2];

        // Scale and center XY around (0, 0), shift Z base to 0.
        let mut tris = Vec::with_capacity(raw_tris.len());
        let mut xy_points = Vec::with_capacity(raw_tris.len() * 3);
        for t in raw_tris {
            let map_v = |v: [f32; 3]| -> [f32; 3] {
                [
                    (v[0] - mid_x) * scale,
                    (v[1] - mid_y) * scale,
                    (v[2] - min_z) * scale,
                ]
            };
            let v0 = map_v(t.v0);
            let v1 = map_v(t.v1);
            let v2 = map_v(t.v2);
            let normal = compute_normal(v0, v1, v2);
            xy_points.push([v0[0], v0[1]]);
            xy_points.push([v1[0], v1[1]]);
            xy_points.push([v2[0], v2[1]]);
            tris.push(Tri3D { v0, v1, v2, normal });
        }

        let length_m = span_x * scale;
        let width_m = span_y * scale;
        let height_m = span_z * scale;

        // Compute signed volume, center of mass, and second moments via signed tetrahedra.
        let mut signed_vol = 0.0f64;
        let mut com_acc = [0.0f64; 3];
        let mut r2_xy_acc = 0.0f64;

        for t in &tris {
            let a = [t.v0[0] as f64, t.v0[1] as f64, t.v0[2] as f64];
            let b = [t.v1[0] as f64, t.v1[1] as f64, t.v1[2] as f64];
            let c = [t.v2[0] as f64, t.v2[1] as f64, t.v2[2] as f64];

            let v_tet = (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]))
                / 6.0;
            signed_vol += v_tet;
            for (acc, ((ai, bi), ci)) in com_acc.iter_mut().zip(a.iter().zip(&b).zip(&c)) {
                *acc += v_tet * (ai + bi + ci) / 4.0;
            }
            // Exact canonical integral of (x^2 + y^2) over tetrahedron with origin vertex:
            let ix2 = v_tet
                * (a[0] * a[0]
                    + b[0] * b[0]
                    + c[0] * c[0]
                    + a[0] * b[0]
                    + b[0] * c[0]
                    + c[0] * a[0])
                / 10.0;
            let it2 = v_tet
                * (a[1] * a[1]
                    + b[1] * b[1]
                    + c[1] * c[1]
                    + a[1] * b[1]
                    + b[1] * c[1]
                    + c[1] * a[1])
                / 10.0;
            r2_xy_acc += ix2 + it2;
        }

        let box_vol = (length_m as f64) * (width_m as f64) * (height_m as f64);
        let (volume_m3, com_offset_m, unit_izz_m2) = if signed_vol.abs() > box_vol * 0.02 {
            let vol = signed_vol.abs();
            let sign = signed_vol.signum();
            let cx = (com_acc[0] * sign / vol) as f32;
            let cy = (com_acc[1] * sign / vol) as f32;
            let cz = (com_acc[2] * sign / vol) as f32;
            // Parallel-axis shift to CoM
            let raw_unit_izz = (r2_xy_acc * sign / vol) - ((cx * cx + cy * cy) as f64);
            let fallback_izz = ((length_m * length_m + width_m * width_m) / 12.0) as f64;
            let clean_izz =
                if raw_unit_izz > fallback_izz * 0.1 && raw_unit_izz < fallback_izz * 4.0 {
                    raw_unit_izz as f32
                } else {
                    fallback_izz as f32
                };
            (vol as f32, [cx, cy, cz.max(0.002)], clean_izz)
        } else {
            // Fallback for non-watertight surface CAD shells
            let vol = (box_vol * 0.45) as f32;
            let izz = (length_m * length_m + width_m * width_m) / 12.0;
            (vol, [0.0, 0.0, height_m * 0.4], izz)
        };

        let footprint_hull = convex_hull_2d(&xy_points);

        // Build top-down visible triangles (strictly upward-facing non-degenerate 2D facets)
        let light_dir = normalize3([-0.35, 0.30, 0.88]);
        let mut projected: Vec<ProjectedTri2D> = tris
            .iter()
            .filter(|t| t.normal[2] > 0.12)
            .filter_map(|t| {
                let p0 = [t.v0[0], t.v0[1]];
                let p1 = [t.v1[0], t.v1[1]];
                let p2 = [t.v2[0], t.v2[1]];
                let cross_2d =
                    (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0]);
                if cross_2d.abs() < 1e-8 {
                    return None;
                }
                let pts = if cross_2d > 0.0 {
                    [p0, p1, p2]
                } else {
                    [p0, p2, p1]
                };
                let dot = (t.normal[0] * light_dir[0]
                    + t.normal[1] * light_dir[1]
                    + t.normal[2] * light_dir[2])
                    .max(0.0);
                let shade = 0.36 + 0.64 * dot;
                let z_avg = (t.v0[2] + t.v1[2] + t.v2[2]) / 3.0;
                Some(ProjectedTri2D { pts, z_avg, shade })
            })
            .collect();

        if projected.len() > 800 {
            let stride = (projected.len() / 800).max(1);
            projected = projected.into_iter().step_by(stride).collect();
        }
        projected.sort_by(|a, b| {
            a.z_avg
                .partial_cmp(&b.z_avg)
                .unwrap_or(std::cmp::Ordering::Equal)
        });

        Ok(Self {
            source_name,
            triangle_count: tris.len(),
            length_m,
            width_m,
            height_m,
            volume_m3,
            com_offset_m,
            unit_izz_m2,
            footprint_hull,
            projected_tris: projected,
        })
    }
}

fn compute_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    let ux = b[0] - a[0];
    let uy = b[1] - a[1];
    let uz = b[2] - a[2];
    let vx = c[0] - a[0];
    let vy = c[1] - a[1];
    let vz = c[2] - a[2];
    normalize3([uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx])
}

fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-9 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Monotone chain 2D convex hull (returns counter-clockwise vertices).
pub fn convex_hull_2d(points: &[[f32; 2]]) -> Vec<[f32; 2]> {
    if points.is_empty() {
        return vec![
            [-0.04, -0.035],
            [0.04, -0.035],
            [0.04, 0.035],
            [-0.04, 0.035],
        ];
    }
    let mut pts: Vec<[f32; 2]> = points
        .iter()
        .copied()
        .filter(|p| p[0].is_finite() && p[1].is_finite())
        .collect();
    pts.sort_by(|a, b| {
        a[0].partial_cmp(&b[0])
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal))
    });
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-5 && (a[1] - b[1]).abs() < 1e-5);

    if pts.len() <= 2 {
        return pts;
    }

    let cross = |o: [f32; 2], a: [f32; 2], b: [f32; 2]| -> f32 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };

    let push_hull_point = |chain: &mut Vec<[f32; 2]>, p: [f32; 2]| {
        while let &[.., o, a] = chain.as_slice() {
            if cross(o, a, p) > 1e-7 {
                break;
            }
            chain.pop();
        }
        chain.push(p);
    };

    let mut lower: Vec<[f32; 2]> = Vec::new();
    for &p in &pts {
        push_hull_point(&mut lower, p);
    }

    let mut upper: Vec<[f32; 2]> = Vec::new();
    for &p in pts.iter().rev() {
        push_hull_point(&mut upper, p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);

    // Cap hull vertex count to 24 vertices if very dense curved STL mesh so SAT stays ultra-fast
    if lower.len() > 24 {
        let step = (lower.len() as f32) / 24.0;
        #[expect(
            clippy::indexing_slicing,
            reason = "the index is taken modulo lower.len(), which is above 24"
        )]
        let sampled = (0..24)
            .map(|i| lower[((i as f32 * step) as usize) % lower.len()])
            .collect();
        sampled
    } else {
        lower
    }
}

/// Binary STL layout: an 80-byte header, a little-endian `u32` triangle count, then
/// 50-byte records (normal and three vertices as 12 `f32`, then a `u16` attribute).
struct BinaryStl<'a> {
    header: &'a [u8; 80],
    tri_count: usize,
    records: &'a [u8],
}

const STL_RECORD_BYTES: usize = 50;

fn split_binary_stl(bytes: &[u8]) -> Option<BinaryStl<'_>> {
    let (header, rest) = bytes.split_first_chunk::<80>()?;
    let (count, records) = rest.split_first_chunk::<4>()?;
    Some(BinaryStl {
        header,
        tri_count: u32::from_le_bytes(*count) as usize,
        records,
    })
}

/// Parse either Binary STL or ASCII STL automatically.
pub fn parse_stl(bytes: &[u8]) -> Result<Vec<Tri3D>, String> {
    let binary = split_binary_stl(bytes);
    if let Some(stl) = &binary {
        let expected_len = 84usize.saturating_add(stl.tri_count.saturating_mul(STL_RECORD_BYTES));
        let starts_ascii = bytes.starts_with(b"solid") && std::str::from_utf8(stl.header).is_ok();
        if expected_len == bytes.len() && (!starts_ascii || bytes.contains(&0)) {
            return Ok(parse_binary_stl(stl));
        }
    }
    let text = std::str::from_utf8(bytes)
        .map_err(|e| format!("File is neither a valid Binary STL nor UTF-8 ASCII STL: {e}"))?;
    let ascii = parse_ascii_stl(text);
    if !ascii.is_empty() {
        return Ok(ascii);
    }
    if let Some(stl) = &binary {
        if stl.tri_count.saturating_mul(STL_RECORD_BYTES) <= stl.records.len() {
            return Ok(parse_binary_stl(stl));
        }
    }
    Err("No triangles found in STL file".to_owned())
}

fn parse_binary_stl(stl: &BinaryStl<'_>) -> Vec<Tri3D> {
    let (records, _) = stl.records.as_chunks::<STL_RECORD_BYTES>();
    records
        .iter()
        .take(stl.tri_count)
        .map(|record| {
            let mut f = [0.0f32; 12];
            for (dst, src) in f.iter_mut().zip(record.as_chunks::<4>().0) {
                *dst = f32::from_le_bytes(*src);
            }
            let v0 = [f[3], f[4], f[5]];
            let v1 = [f[6], f[7], f[8]];
            let v2 = [f[9], f[10], f[11]];
            let normal = compute_normal(v0, v1, v2);
            Tri3D { v0, v1, v2, normal }
        })
        .collect()
}

fn parse_ascii_stl(text: &str) -> Vec<Tri3D> {
    let mut tris = Vec::new();
    let mut verts: Vec<[f32; 3]> = Vec::with_capacity(3);
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("vertex") {
            let mut it = rest.split_whitespace();
            if let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) {
                if let (Ok(x), Ok(y), Ok(z)) =
                    (xs.parse::<f32>(), ys.parse::<f32>(), zs.parse::<f32>())
                {
                    verts.push([x, y, z]);
                    if let &[v0, v1, v2] = verts.as_slice() {
                        let normal = compute_normal(v0, v1, v2);
                        tris.push(Tri3D { v0, v1, v2, normal });
                        verts.clear();
                    }
                }
            }
        }
    }
    tris
}

/// Parse Wavefront `.obj` meshes (triangulates polygons with >= 3 vertices).
pub fn parse_obj(bytes: &[u8]) -> Result<Vec<Tri3D>, String> {
    let text = std::str::from_utf8(bytes)
        .map_err(|e| format!("Wavefront OBJ file is not valid UTF-8: {e}"))?;
    let mut vertices: Vec<[f32; 3]> = Vec::new();
    let mut tris: Vec<Tri3D> = Vec::new();

    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        match parts.next() {
            Some("v") => {
                if let (Some(xs), Some(ys), Some(zs)) = (parts.next(), parts.next(), parts.next()) {
                    let x = xs.parse::<f32>().map_err(|e| e.to_string())?;
                    let y = ys.parse::<f32>().map_err(|e| e.to_string())?;
                    let z = zs.parse::<f32>().map_err(|e| e.to_string())?;
                    vertices.push([x, y, z]);
                }
            }
            Some("f") => {
                let mut face: Vec<[f32; 3]> = Vec::new();
                for tok in parts {
                    let v_part = tok.split('/').next().unwrap_or("");
                    if let Ok(raw_idx) = v_part.parse::<isize>() {
                        let resolved = match raw_idx.cmp(&0) {
                            std::cmp::Ordering::Greater => (raw_idx as usize).checked_sub(1),
                            std::cmp::Ordering::Less => {
                                vertices.len().checked_sub(raw_idx.unsigned_abs())
                            }
                            std::cmp::Ordering::Equal => None,
                        };
                        if let Some(&v) = resolved.and_then(|i| vertices.get(i)) {
                            face.push(v);
                        }
                    }
                }
                // Fan triangulation around the first vertex.
                if let Some((&v0, rest)) = face.split_first() {
                    for &[v1, v2] in rest.array_windows::<2>() {
                        let normal = compute_normal(v0, v1, v2);
                        tris.push(Tri3D { v0, v1, v2, normal });
                    }
                }
            }
            _ => {}
        }
    }

    if tris.is_empty() {
        return Err("No faces found in OBJ file".to_owned());
    }
    Ok(tris)
}

/// Generate realistic watertight 3D CAD triangles (in millimeters) for sample Micromouse
/// chassis models (angled nose cone, main PCB deck, left/right wheel tires, battery/MCU pod).
pub fn generate_parametric_mouse_tris(
    length_mm: f32,
    width_mm: f32,
    height_mm: f32,
    tapered_nose: bool,
) -> Vec<Tri3D> {
    let mut tris = Vec::new();
    let hl = length_mm * 0.5;
    let hw = width_mm * 0.5;

    // 1. Main PCB chassis plate (tapered octagonal nose if tapered_nose)
    let deck_z0 = 3.0;
    let deck_z1 = 7.5;
    let nose_cut = if tapered_nose {
        width_mm * 0.24
    } else {
        width_mm * 0.08
    };
    let poly = [
        [-hl, -hw * 0.88],
        [hl * 0.38, -hw * 0.88],
        [hl, -(hw * 0.88 - nose_cut)],
        [hl, (hw * 0.88 - nose_cut)],
        [hl * 0.38, hw * 0.88],
        [-hl, hw * 0.88],
    ];
    extrude_convex_polygon(&mut tris, &poly, deck_z0, deck_z1);

    // 2. Central battery + MCU + motor mount housing
    add_box(
        &mut tris,
        [-hl * 0.65, -hw * 0.48, deck_z1],
        [hl * 0.25, hw * 0.48, height_mm * 0.82],
    );

    // 3. Top gyro/MCU tower
    add_box(
        &mut tris,
        [-hl * 0.25, -hw * 0.28, height_mm * 0.82],
        [hl * 0.15, hw * 0.28, height_mm],
    );

    // 4. Front sensor array bar
    add_box(
        &mut tris,
        [hl * 0.52, -hw * 0.60, deck_z1],
        [hl * 0.88, hw * 0.60, deck_z1 + 5.5],
    );

    // 5. Left & right cylindrical wheels (12-sided prisms along Y axis)
    let wheel_r = (height_mm * 0.42).clamp(9.0, 15.0);
    let wheel_thick = (width_mm * 0.11).clamp(5.0, 10.0);
    add_wheel_cylinder(
        &mut tris,
        -hl * 0.10,
        hw - wheel_thick,
        hw,
        wheel_r,
        wheel_r,
    );
    add_wheel_cylinder(
        &mut tris,
        -hl * 0.10,
        -hw,
        -(hw - wheel_thick),
        wheel_r,
        wheel_r,
    );

    tris
}

fn extrude_convex_polygon(tris: &mut Vec<Tri3D>, poly: &[[f32; 2]], z0: f32, z1: f32) {
    let Some((&p0, rest)) = poly.split_first() else {
        return;
    };
    for &[pi, pj] in rest.array_windows::<2>() {
        // Top face (CCW -> +Z)
        let a = [p0[0], p0[1], z1];
        let b = [pi[0], pi[1], z1];
        let c = [pj[0], pj[1], z1];
        tris.push(Tri3D {
            v0: a,
            v1: b,
            v2: c,
            normal: compute_normal(a, b, c),
        });
        // Bottom face (CW -> -Z)
        let a0 = [p0[0], p0[1], z0];
        let b0 = [pj[0], pj[1], z0];
        let c0 = [pi[0], pi[1], z0];
        tris.push(Tri3D {
            v0: a0,
            v1: b0,
            v2: c0,
            normal: compute_normal(a0, b0, c0),
        });
    }
    // Side walls: each edge, including the closing edge from the last vertex back to the first.
    for (&pi, &pj) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        let p00 = [pi[0], pi[1], z0];
        let p10 = [pj[0], pj[1], z0];
        let p11 = [pj[0], pj[1], z1];
        let p01 = [pi[0], pi[1], z1];
        tris.push(Tri3D {
            v0: p00,
            v1: p10,
            v2: p11,
            normal: compute_normal(p00, p10, p11),
        });
        tris.push(Tri3D {
            v0: p00,
            v1: p11,
            v2: p01,
            normal: compute_normal(p00, p11, p01),
        });
    }
}

fn add_box(tris: &mut Vec<Tri3D>, min: [f32; 3], max: [f32; 3]) {
    let poly = [
        [min[0], min[1]],
        [max[0], min[1]],
        [max[0], max[1]],
        [min[0], max[1]],
    ];
    extrude_convex_polygon(tris, &poly, min[2], max[2]);
}

fn add_wheel_cylinder(tris: &mut Vec<Tri3D>, cx: f32, y0: f32, y1: f32, cz: f32, radius: f32) {
    let segs = 12usize;
    for i in 0..segs {
        let a0 = (i as f32) * std::f32::consts::TAU / (segs as f32);
        let a1 = ((i + 1) as f32) * std::f32::consts::TAU / (segs as f32);
        let x0 = cx + radius * a0.cos();
        let z0 = cz + radius * a0.sin();
        let x1 = cx + radius * a1.cos();
        let z1 = cz + radius * a1.sin();

        // Outer cap at y1
        let c1 = [cx, y1, cz];
        let p0 = [x0, y1, z0];
        let p1 = [x1, y1, z1];
        tris.push(Tri3D {
            v0: c1,
            v1: p1,
            v2: p0,
            normal: compute_normal(c1, p1, p0),
        });
        // Inner cap at y0
        let c0 = [cx, y0, cz];
        let q0 = [x0, y0, z0];
        let q1 = [x1, y0, z1];
        tris.push(Tri3D {
            v0: c0,
            v1: q0,
            v2: q1,
            normal: compute_normal(c0, q0, q1),
        });
        // Tread quad
        tris.push(Tri3D {
            v0: q0,
            v1: p0,
            v2: p1,
            normal: compute_normal(q0, p0, p1),
        });
        tris.push(Tri3D {
            v0: q0,
            v1: p1,
            v2: q1,
            normal: compute_normal(q0, p1, q1),
        });
    }
}

/// Write triangles to Binary STL bytes.
pub fn encode_binary_stl(header_title: &str, tris: &[Tri3D]) -> Vec<u8> {
    let mut out = Vec::with_capacity(84 + tris.len() * 50);
    let mut hdr = [0u8; 80];
    for (dst, &src) in hdr.iter_mut().take(79).zip(header_title.as_bytes()) {
        *dst = src;
    }
    out.extend_from_slice(&hdr);
    out.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for t in tris {
        for f in [
            t.normal[0],
            t.normal[1],
            t.normal[2],
            t.v0[0],
            t.v0[1],
            t.v0[2],
            t.v1[0],
            t.v1[1],
            t.v1[2],
            t.v2[0],
            t.v2[1],
            t.v2[2],
        ] {
            out.extend_from_slice(&f.to_le_bytes());
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

/// Write triangles to Wavefront `.obj` text.
pub fn encode_obj(comment: &str, tris: &[Tri3D]) -> String {
    ObjText { comment, tris }.to_string()
}

struct ObjText<'a> {
    comment: &'a str,
    tris: &'a [Tri3D],
}

impl fmt::Display for ObjText<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "# {}", self.comment)?;
        for t in self.tris {
            for v in [t.v0, t.v1, t.v2] {
                writeln!(f, "v {:.4} {:.4} {:.4}", v[0], v[1], v[2])?;
            }
        }
        for i in 0..self.tris.len() {
            let b = i * 3 + 1;
            writeln!(f, "f {} {} {}", b, b + 1, b + 2)?;
        }
        Ok(())
    }
}
