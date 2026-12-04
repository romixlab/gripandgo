//! Headless high-DPI 2D PNG and SVG renderer for Micromouse runs, gradient trails,
//! sensor beams, and top-down 3D-projected CAD chassis.

use crate::cad::CadModel;
use crate::maze::Maze;
use crate::sensor::{Pose, SensorRay, cast_rays};
use crate::sim::{TrailColorMode, trail_gradient_rgba};
use std::fmt::{self, Write as _};
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

/// The least distance between two trail points a picture draws, in pixels: points nearer the last one drawn are
/// left out, so a trail costs what its length on the picture does, not its samples.
pub const TRAIL_STEP_PX: f32 = 1.0;

/// One point of a run's trail: where the robot was, how fast it went and whether its tyres slid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrailPoint {
    pub x_m: f32,
    pub y_m: f32,
    pub speed_mps: f32,
    pub slipping: bool,
}

/// The robot a picture shows: its pose and whether its tyres slide.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotMark {
    pub pose: Pose,
    pub slipping: bool,
}

/// What a picture of a run shows: the maze, the run's trail up to a moment and the robot then.
#[derive(Debug, Clone, Copy)]
pub struct RunPicture<'a> {
    pub maze: &'a Maze,
    pub cad: &'a CadModel,
    /// Every point of the trail, oldest first, at a steady rate: a point's place in it is its progress in time.
    pub trail: &'a [TrailPoint],
    pub robot: Option<RobotMark>,
}

/// The places in `trail` of the points to draw: the first, then each at least `step_px` from the last one kept, as
/// `to_px` puts them on screen, and the last.
pub fn trail_places(
    trail: &[TrailPoint],
    to_px: impl Fn(f32, f32) -> [f32; 2],
    step_px: f32,
) -> Vec<usize> {
    let step_sq = step_px * step_px;
    let mut kept: Vec<usize> = Vec::new();
    let mut last: Option<[f32; 2]> = None;
    for (i, p) in trail.iter().enumerate() {
        let at = to_px(p.x_m, p.y_m);
        let far = last.is_none_or(|l| (at[0] - l[0]).powi(2) + (at[1] - l[1]).powi(2) >= step_sq);
        if far {
            kept.push(i);
            last = Some(at);
        }
    }
    let end = trail.len().checked_sub(1);
    if let Some(end) = end
        && kept.last() != Some(&end)
    {
        kept.push(end);
    }
    kept
}

pub struct RenderOptions {
    pub width_px: u32,
    pub height_px: u32,
    pub trail_mode: TrailColorMode,
    pub show_sensors: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width_px: 1080,
            height_px: 1080,
            trail_mode: TrailColorMode::RunProgress,
            show_sensors: true,
        }
    }
}

/// Render a 2D view of the maze, gradient trail, and 3D CAD mouse to a PNG file.
pub fn render_run_png(
    path: &Path,
    picture: &RunPicture<'_>,
    opts: &RenderOptions,
) -> Result<(), String> {
    let RunPicture {
        maze,
        cad,
        trail,
        robot,
    } = *picture;
    let w = opts.width_px.max(256) as usize;
    let h = opts.height_px.max(256) as usize;
    // Dark slate arena background (#0F172A)
    let mut canvas = Canvas::new(w, h, [15, 23, 42, 255]);

    let pad = (w.min(h) as f32) * 0.055;
    let arena_w_m = maze.width as f32 * maze.cell_size_m;
    let arena_h_m = maze.height as f32 * maze.cell_size_m;
    let scale = ((w as f32 - 2.0 * pad) / arena_w_m).min((h as f32 - 2.0 * pad) / arena_h_m);
    let ox = 0.5 * (w as f32 - arena_w_m * scale);
    let oy = 0.5 * (h as f32 - arena_h_m * scale);

    let to_px = |xm: f32, ym: f32| -> [f32; 2] { [ox + xm * scale, (h as f32 - oy) - ym * scale] };

    // Maze floor (#162033)
    let p_sw = to_px(0.0, 0.0);
    let p_ne = to_px(arena_w_m, arena_h_m);
    canvas.fill_rect(p_sw[0], p_ne[1], p_ne[0], p_sw[1], [22, 32, 51, 255]);

    // Subtle cell grid lines + Start / Goal highlights
    for r in 0..maze.height {
        for c in 0..maze.width {
            let x0 = c as f32 * maze.cell_size_m;
            let y0 = r as f32 * maze.cell_size_m;
            let x1 = x0 + maze.cell_size_m;
            let y1 = y0 + maze.cell_size_m;
            let a = to_px(x0, y1);
            let b = to_px(x1, y0);
            if (c, r) == maze.start {
                canvas.fill_rect(
                    a[0] + 1.0,
                    a[1] + 1.0,
                    b[0] - 1.0,
                    b[1] - 1.0,
                    [16, 185, 129, 48],
                );
            } else if maze.is_goal(c, r) {
                canvas.fill_rect(
                    a[0] + 1.0,
                    a[1] + 1.0,
                    b[0] - 1.0,
                    b[1] - 1.0,
                    [245, 158, 11, 56],
                );
            }
            canvas.draw_line(a[0], a[1], b[0], a[1], 1.0, [42, 56, 82, 130]);
            canvas.draw_line(a[0], a[1], a[0], b[1], 1.0, [42, 56, 82, 130]);
        }
    }

    // Draw gradient trail
    let places = trail_places(trail, to_px, TRAIL_STEP_PX);
    let denom = trail.len().saturating_sub(1).max(1) as f32;
    let trail_thickness = (maze.cell_size_m * scale * 0.13).clamp(2.5, 7.0);
    for &[i0, i1] in places.array_windows::<2>() {
        let (Some(f0), Some(f1)) = (trail.get(i0), trail.get(i1)) else {
            continue;
        };
        let p0 = to_px(f0.x_m, f0.y_m);
        let p1 = to_px(f1.x_m, f1.y_m);
        let prog = (i0 as f32) / denom;
        let col = trail_gradient_rgba(prog, f1.speed_mps, f1.slipping, opts.trail_mode);
        // Soft outer glow
        canvas.draw_line(
            p0[0],
            p0[1],
            p1[0],
            p1[1],
            trail_thickness * 2.1,
            [col[0], col[1], col[2], 42],
        );
        canvas.draw_line(p0[0], p0[1], p1[0], p1[1], trail_thickness, col);
    }

    // Draw physical maze walls & posts
    for rect in maze.all_wall_rects() {
        let a = to_px(rect.min_x, rect.max_y);
        let b = to_px(rect.max_x, rect.min_y);
        canvas.fill_rect(a[0], a[1], b[0], b[1], [244, 63, 94, 255]);
    }

    // Bright post caps
    let ht = 0.5 * maze.wall_thickness_m;
    for pr in 0..=maze.height {
        for pc in 0..=maze.width {
            if maze.post_exists(pc, pr) {
                let px = pc as f32 * maze.cell_size_m;
                let py = pr as f32 * maze.cell_size_m;
                let a = to_px(px - ht, py + ht);
                let b = to_px(px + ht, py - ht);
                canvas.fill_rect(a[0], a[1], b[0], b[1], [251, 113, 133, 255]);
            }
        }
    }

    // Draw current mouse from 3D CAD projection + optional sensor rays
    if let Some(robot) = robot {
        let rays = opts.show_sensors.then(|| cast_rays(robot.pose, cad, maze));
        draw_mouse(&mut canvas, robot, cad, rays.as_ref(), to_px);
    }

    let file = File::create(path)
        .map_err(|e| format!("Failed to create PNG '{}': {}", path.display(), e))?;
    let writer = BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, w as u32, h as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder.write_header().map_err(|e| e.to_string())?;
    png_writer
        .write_image_data(canvas.pix.as_flattened())
        .map_err(|e| e.to_string())
}

/// Draw `robot` (its CAD projection, heading nose and the sensor `rays`, if given).
fn draw_mouse(
    canvas: &mut Canvas,
    robot: RobotMark,
    cad: &CadModel,
    rays: Option<&[SensorRay; 5]>,
    to_px: impl Fn(f32, f32) -> [f32; 2],
) {
    let cur = robot.pose;
    if let Some(rays) = rays {
        for ray in rays {
            let a = to_px(ray.origin[0], ray.origin[1]);
            let b = to_px(ray.hit[0], ray.hit[1]);
            canvas.draw_line(a[0], a[1], b[0], b[1], 1.4, [56, 189, 248, 135]);
        }
    }

    let (sy, cy) = cur.yaw_rad.sin_cos();
    let base_tint: [f32; 3] = if robot.slipping {
        [255.0, 125.0, 65.0]
    } else {
        [125.0, 211.0, 252.0]
    };

    for tri in &cad.projected_tris {
        let map_pt = |p: [f32; 2]| -> [f32; 2] {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            to_px(wx, wy)
        };
        let t0 = map_pt(tri.pts[0]);
        let t1 = map_pt(tri.pts[1]);
        let t2 = map_pt(tri.pts[2]);
        let col = [
            (base_tint[0] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_tint[1] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_tint[2] * tri.shade).clamp(0.0, 255.0) as u8,
            255,
        ];
        canvas.fill_triangle(t0, t1, t2, col);
    }

    // Heading nose vector
    let c_px = to_px(cur.x_m, cur.y_m);
    let nose_px = to_px(
        cur.x_m + 0.58 * cad.length_m * cy,
        cur.y_m + 0.58 * cad.length_m * sy,
    );
    canvas.draw_line(
        c_px[0],
        c_px[1],
        nose_px[0],
        nose_px[1],
        2.4,
        [255, 255, 255, 240],
    );
}

/// The SVG text of the maze, gradient trail, and CAD hull.
fn svg_document(picture: &RunPicture<'_>, opts: &RenderOptions) -> Result<String, fmt::Error> {
    let RunPicture {
        maze,
        cad,
        trail,
        robot,
    } = *picture;
    let w = opts.width_px.max(400) as f32;
    let h = opts.height_px.max(400) as f32;
    let pad = w.min(h) * 0.055;
    let arena_w_m = maze.width as f32 * maze.cell_size_m;
    let arena_h_m = maze.height as f32 * maze.cell_size_m;
    let scale = ((w - 2.0 * pad) / arena_w_m).min((h - 2.0 * pad) / arena_h_m);
    let ox = 0.5 * (w - arena_w_m * scale);
    let oy = 0.5 * (h - arena_h_m * scale);
    let to_px = |xm: f32, ym: f32| -> (f32, f32) { (ox + xm * scale, (h - oy) - ym * scale) };

    let mut svg = String::with_capacity(65536);
    writeln!(
        svg,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {0} {1}\" width=\"{0}\" height=\"{1}\">",
        w as u32, h as u32
    )?;
    svg.push_str("<rect width=\"100%\" height=\"100%\" fill=\"#0f172a\"/>\n");
    let (fx0, fy1) = to_px(0.0, 0.0);
    let (fx1, fy0) = to_px(arena_w_m, arena_h_m);
    writeln!(
        svg,
        "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#162033\"/>",
        fx0,
        fy0,
        fx1 - fx0,
        fy1 - fy0
    )?;

    // Start & Goal highlights
    for r in 0..maze.height {
        for c in 0..maze.width {
            let x0 = c as f32 * maze.cell_size_m;
            let y0 = r as f32 * maze.cell_size_m;
            let (px0, py0) = to_px(x0, y0 + maze.cell_size_m);
            let cs_px = maze.cell_size_m * scale;
            if (c, r) == maze.start {
                writeln!(
                    svg,
                    "<rect x=\"{px0:.1}\" y=\"{py0:.1}\" width=\"{cs_px:.1}\" height=\"{cs_px:.1}\" fill=\"#10b981\" fill-opacity=\"0.22\"/>"
                )?;
            } else if maze.is_goal(c, r) {
                writeln!(
                    svg,
                    "<rect x=\"{px0:.1}\" y=\"{py0:.1}\" width=\"{cs_px:.1}\" height=\"{cs_px:.1}\" fill=\"#f59e0b\" fill-opacity=\"0.25\"/>"
                )?;
            }
            writeln!(
                svg,
                "<rect x=\"{px0:.1}\" y=\"{py0:.1}\" width=\"{cs_px:.1}\" height=\"{cs_px:.1}\" fill=\"none\" stroke=\"#26354d\" stroke-width=\"0.8\"/>"
            )?;
        }
    }

    // Gradient trail segments
    let places = trail_places(
        trail,
        |x, y| {
            let (px, py) = to_px(x, y);
            [px, py]
        },
        TRAIL_STEP_PX,
    );
    if places.len() >= 2 {
        let denom = trail.len().saturating_sub(1).max(1) as f32;
        let stroke_w = (maze.cell_size_m * scale * 0.13).clamp(2.5, 6.5);
        svg.push_str("<g stroke-linecap=\"round\">\n");
        for &[i0, i1] in places.array_windows::<2>() {
            let (Some(f0), Some(f1)) = (trail.get(i0), trail.get(i1)) else {
                continue;
            };
            let (x0, y0) = to_px(f0.x_m, f0.y_m);
            let (x1, y1) = to_px(f1.x_m, f1.y_m);
            let col = trail_gradient_rgba(
                (i0 as f32) / denom,
                f1.speed_mps,
                f1.slipping,
                opts.trail_mode,
            );
            writeln!(
                svg,
                "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"rgb({},{},{})\" stroke-width=\"{:.2}\" stroke-opacity=\"0.92\"/>",
                x0, y0, x1, y1, col[0], col[1], col[2], stroke_w
            )?;
        }
        svg.push_str("</g>\n");
    }

    // Walls
    svg.push_str("<g fill=\"#f43f5e\">\n");
    for rect in maze.all_wall_rects() {
        let (rx0, ry0) = to_px(rect.min_x, rect.max_y);
        let (rx1, ry1) = to_px(rect.max_x, rect.min_y);
        writeln!(
            svg,
            "<rect x=\"{:.2}\" y=\"{:.2}\" width=\"{:.2}\" height=\"{:.2}\"/>",
            rx0,
            ry0,
            (rx1 - rx0).max(1.0),
            (ry1 - ry0).max(1.0)
        )?;
    }
    svg.push_str("</g>\n");

    // Mouse CAD hull
    if let Some(robot) = robot {
        let cur = robot.pose;
        let (sy, cy) = cur.yaw_rad.sin_cos();
        let mut pts_str = String::new();
        for p in &cad.footprint_hull {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            let (px, py) = to_px(wx, wy);
            write!(pts_str, "{px:.2},{py:.2} ")?;
        }
        let fill_hex = if robot.slipping { "#fb923c" } else { "#38bdf8" };
        writeln!(
            svg,
            "<polygon points=\"{}\" fill=\"{}\" stroke=\"#f8fafc\" stroke-width=\"1.5\"/>",
            pts_str.trim(),
            fill_hex
        )?;
    }

    svg.push_str("</svg>\n");
    Ok(svg)
}

/// Render a crisp scalable vector SVG of the maze, gradient trail, and 3D CAD chassis.
pub fn render_run_svg(
    path: &Path,
    picture: &RunPicture<'_>,
    opts: &RenderOptions,
) -> Result<(), String> {
    let svg = svg_document(picture, opts).map_err(|e| format!("Failed to format SVG: {e}"))?;
    std::fs::write(path, svg)
        .map_err(|e| format!("Failed to write SVG '{}': {}", path.display(), e))
}

/// RGBA raster, row-major from the top-left pixel.
struct Canvas {
    pix: Vec<[u8; 4]>,
    w: usize,
    h: usize,
}

impl Canvas {
    fn new(w: usize, h: usize, background: [u8; 4]) -> Self {
        Self {
            pix: vec![background; w * h],
            w,
            h,
        }
    }

    #[inline]
    fn blend_pixel(&mut self, x: i32, y: i32, rgba: [u8; 4]) {
        if x < 0 || y < 0 || x as usize >= self.w || y as usize >= self.h {
            return;
        }
        let Some(px) = self.pix.get_mut((y as usize) * self.w + (x as usize)) else {
            return;
        };
        let a = (rgba[3] as u32).min(255);
        if a == 255 {
            *px = [rgba[0], rgba[1], rgba[2], 255];
        } else if a > 0 {
            let inv = 255 - a;
            px[0] = ((rgba[0] as u32 * a + px[0] as u32 * inv) / 255) as u8;
            px[1] = ((rgba[1] as u32 * a + px[1] as u32 * inv) / 255) as u8;
            px[2] = ((rgba[2] as u32 * a + px[2] as u32 * inv) / 255) as u8;
            px[3] = 255;
        }
    }

    fn fill_rect(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, rgba: [u8; 4]) {
        let min_x = x0.min(x1).floor().max(0.0) as i32;
        let max_x = x0.max(x1).ceil().min(self.w as f32 - 1.0) as i32;
        let min_y = y0.min(y1).floor().max(0.0) as i32;
        let max_y = y0.max(y1).ceil().min(self.h as f32 - 1.0) as i32;
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                self.blend_pixel(x, y, rgba);
            }
        }
    }

    fn draw_line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, thickness: f32, rgba: [u8; 4]) {
        let dx = x1 - x0;
        let dy = y1 - y0;
        let len = dx.hypot(dy);
        let half = (0.5 * thickness).max(0.6);
        let min_x = (x0.min(x1) - half - 1.0).floor().max(0.0) as i32;
        let max_x = (x0.max(x1) + half + 1.0).ceil().min(self.w as f32 - 1.0) as i32;
        let min_y = (y0.min(y1) - half - 1.0).floor().max(0.0) as i32;
        let max_y = (y0.max(y1) + half + 1.0).ceil().min(self.h as f32 - 1.0) as i32;

        for py in min_y..=max_y {
            for px in min_x..=max_x {
                let fx = px as f32 + 0.5;
                let fy = py as f32 + 0.5;
                let dist = if len < 1e-4 {
                    (fx - x0).hypot(fy - y0)
                } else {
                    let t = (((fx - x0) * dx + (fy - y0) * dy) / (len * len)).clamp(0.0, 1.0);
                    let cx = x0 + t * dx;
                    let cy = y0 + t * dy;
                    (fx - cx).hypot(fy - cy)
                };
                if dist <= half + 0.7 {
                    let aa = (half + 0.7 - dist).clamp(0.0, 1.0);
                    let a = ((rgba[3] as f32) * aa) as u8;
                    self.blend_pixel(px, py, [rgba[0], rgba[1], rgba[2], a]);
                }
            }
        }
    }

    fn fill_triangle(&mut self, a: [f32; 2], b: [f32; 2], c: [f32; 2], rgba: [u8; 4]) {
        let min_x = a[0].min(b[0]).min(c[0]).floor().max(0.0) as i32;
        let max_x = a[0].max(b[0]).max(c[0]).ceil().min(self.w as f32 - 1.0) as i32;
        let min_y = a[1].min(b[1]).min(c[1]).floor().max(0.0) as i32;
        let max_y = a[1].max(b[1]).max(c[1]).ceil().min(self.h as f32 - 1.0) as i32;

        let edge = |p0: [f32; 2], p1: [f32; 2], p: [f32; 2]| -> f32 {
            (p[0] - p0[0]) * (p1[1] - p0[1]) - (p[1] - p0[1]) * (p1[0] - p0[0])
        };
        let area = edge(a, b, c);
        if area.abs() < 1e-4 {
            return;
        }

        for py in min_y..=max_y {
            for px in min_x..=max_x {
                let p = [px as f32 + 0.5, py as f32 + 0.5];
                let w0 = edge(b, c, p);
                let w1 = edge(c, a, p);
                let w2 = edge(a, b, p);
                if (area > 0.0 && w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0)
                    || (area < 0.0 && w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0)
                {
                    self.blend_pixel(px, py, rgba);
                }
            }
        }
    }
}
