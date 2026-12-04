//! Headless high-DPI 2D PNG and SVG renderer for Micromouse runs, gradient trails,
//! sensor beams, and top-down 3D-projected CAD chassis.

use crate::cad::CadModel;
use crate::maze::{CardinalDir, Maze};
use crate::sim::{trail_gradient_rgba, FrameSnapshot, TrailColorMode};
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

pub struct RenderOptions {
    pub width_px: u32,
    pub height_px: u32,
    pub trail_mode: TrailColorMode,
    pub show_sensors: bool,
    pub up_to_frame: Option<usize>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width_px: 1080,
            height_px: 1080,
            trail_mode: TrailColorMode::RunProgress,
            show_sensors: true,
            up_to_frame: None,
        }
    }
}

/// Render a 2D view of the maze, gradient trail, and 3D CAD mouse to a PNG file.
pub fn render_run_png(
    path: &Path,
    maze: &Maze,
    cad: &CadModel,
    frames: &[FrameSnapshot],
    opts: &RenderOptions,
) -> Result<(), String> {
    let w = opts.width_px.max(256) as usize;
    let h = opts.height_px.max(256) as usize;
    let mut pix = vec![0u8; w * h * 4];

    // Dark slate arena background (#0F172A)
    for px in pix.chunks_exact_mut(4) {
        px.copy_from_slice(&[15, 23, 42, 255]);
    }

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
    fill_rect(
        &mut pix,
        w,
        h,
        p_sw[0],
        p_ne[1],
        p_ne[0],
        p_sw[1],
        [22, 32, 51, 255],
    );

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
                fill_rect(
                    &mut pix,
                    w,
                    h,
                    a[0] + 1.0,
                    a[1] + 1.0,
                    b[0] - 1.0,
                    b[1] - 1.0,
                    [16, 185, 129, 48],
                );
            } else if maze.is_goal(c, r) {
                fill_rect(
                    &mut pix,
                    w,
                    h,
                    a[0] + 1.0,
                    a[1] + 1.0,
                    b[0] - 1.0,
                    b[1] - 1.0,
                    [245, 158, 11, 56],
                );
            }
            draw_line(
                &mut pix,
                w,
                h,
                a[0],
                a[1],
                b[0],
                a[1],
                1.0,
                [42, 56, 82, 130],
            );
            draw_line(
                &mut pix,
                w,
                h,
                a[0],
                a[1],
                a[0],
                b[1],
                1.0,
                [42, 56, 82, 130],
            );
        }
    }

    // Draw gradient trail
    let end_idx = opts
        .up_to_frame
        .map(|i| (i + 1).min(frames.len()))
        .unwrap_or(frames.len());
    let active_frames = &frames[..end_idx];

    if active_frames.len() >= 2 {
        let denom = (active_frames.len() - 1).max(1) as f32;
        let trail_thickness = (maze.cell_size_m * scale * 0.13).clamp(2.5, 7.0);
        for i in 0..(active_frames.len() - 1) {
            let f0 = &active_frames[i];
            let f1 = &active_frames[i + 1];
            let p0 = to_px(f0.x_m, f0.y_m);
            let p1 = to_px(f1.x_m, f1.y_m);
            let prog = (i as f32) / denom;
            let col = trail_gradient_rgba(prog, f1.speed_mps, f1.is_slipping, opts.trail_mode);
            // Soft outer glow
            draw_line(
                &mut pix,
                w,
                h,
                p0[0],
                p0[1],
                p1[0],
                p1[1],
                trail_thickness * 2.1,
                [col[0], col[1], col[2], 42],
            );
            draw_line(
                &mut pix,
                w,
                h,
                p0[0],
                p0[1],
                p1[0],
                p1[1],
                trail_thickness,
                col,
            );
        }
    }

    // Draw physical maze walls & posts
    for rect in maze.all_wall_rects() {
        let a = to_px(rect.min_x, rect.max_y);
        let b = to_px(rect.max_x, rect.min_y);
        fill_rect(&mut pix, w, h, a[0], a[1], b[0], b[1], [244, 63, 94, 255]);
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
                fill_rect(&mut pix, w, h, a[0], a[1], b[0], b[1], [251, 113, 133, 255]);
            }
        }
    }

    // Draw current mouse from 3D CAD projection + optional sensor rays
    if let Some(cur) = active_frames.last() {
        if opts.show_sensors {
            for ray in &cur.rays {
                let a = to_px(ray.origin[0], ray.origin[1]);
                let b = to_px(ray.hit[0], ray.hit[1]);
                draw_line(
                    &mut pix,
                    w,
                    h,
                    a[0],
                    a[1],
                    b[0],
                    b[1],
                    1.4,
                    [56, 189, 248, 135],
                );
            }
        }

        let (sy, cy) = cur.yaw_rad.sin_cos();
        let base_tint: [f32; 3] = if cur.is_slipping {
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
            fill_triangle(&mut pix, w, h, t0, t1, t2, col);
        }

        // Heading nose vector
        let c_px = to_px(cur.x_m, cur.y_m);
        let nose_px = to_px(
            cur.x_m + 0.58 * cad.length_m * cy,
            cur.y_m + 0.58 * cad.length_m * sy,
        );
        draw_line(
            &mut pix,
            w,
            h,
            c_px[0],
            c_px[1],
            nose_px[0],
            nose_px[1],
            2.4,
            [255, 255, 255, 240],
        );
    }

    let file = File::create(path)
        .map_err(|e| format!("Failed to create PNG '{}': {}", path.display(), e))?;
    let writer = BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, w as u32, h as u32);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder.write_header().map_err(|e| e.to_string())?;
    png_writer.write_image_data(&pix).map_err(|e| e.to_string())
}

/// Render a crisp scalable vector SVG of the maze, gradient trail, and 3D CAD chassis.
pub fn render_run_svg(
    path: &Path,
    maze: &Maze,
    cad: &CadModel,
    frames: &[FrameSnapshot],
    opts: &RenderOptions,
) -> Result<(), String> {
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
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {0} {1}\" width=\"{0}\" height=\"{1}\">\n",
        w as u32, h as u32
    ));
    svg.push_str("<rect width=\"100%\" height=\"100%\" fill=\"#0f172a\"/>\n");
    let (fx0, fy1) = to_px(0.0, 0.0);
    let (fx1, fy0) = to_px(arena_w_m, arena_h_m);
    svg.push_str(&format!(
        "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#162033\"/>\n",
        fx0,
        fy0,
        fx1 - fx0,
        fy1 - fy0
    ));

    // Start & Goal highlights
    for r in 0..maze.height {
        for c in 0..maze.width {
            let x0 = c as f32 * maze.cell_size_m;
            let y0 = r as f32 * maze.cell_size_m;
            let (px0, py0) = to_px(x0, y0 + maze.cell_size_m);
            let cs_px = maze.cell_size_m * scale;
            if (c, r) == maze.start {
                svg.push_str(&format!(
                    "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#10b981\" fill-opacity=\"0.22\"/>\n",
                    px0, py0, cs_px, cs_px
                ));
            } else if maze.is_goal(c, r) {
                svg.push_str(&format!(
                    "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#f59e0b\" fill-opacity=\"0.25\"/>\n",
                    px0, py0, cs_px, cs_px
                ));
            }
            svg.push_str(&format!(
                "<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"#26354d\" stroke-width=\"0.8\"/>\n",
                px0, py0, cs_px, cs_px
            ));
        }
    }

    // Gradient trail segments
    let end_idx = opts
        .up_to_frame
        .map(|i| (i + 1).min(frames.len()))
        .unwrap_or(frames.len());
    let active_frames = &frames[..end_idx];
    if active_frames.len() >= 2 {
        let denom = (active_frames.len() - 1).max(1) as f32;
        let stroke_w = (maze.cell_size_m * scale * 0.13).clamp(2.5, 6.5);
        svg.push_str("<g stroke-linecap=\"round\">\n");
        for i in 0..(active_frames.len() - 1) {
            let f0 = &active_frames[i];
            let f1 = &active_frames[i + 1];
            let (x0, y0) = to_px(f0.x_m, f0.y_m);
            let (x1, y1) = to_px(f1.x_m, f1.y_m);
            let col = trail_gradient_rgba(
                (i as f32) / denom,
                f1.speed_mps,
                f1.is_slipping,
                opts.trail_mode,
            );
            svg.push_str(&format!(
                "<line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"rgb({},{},{})\" stroke-width=\"{:.2}\" stroke-opacity=\"0.92\"/>\n",
                x0, y0, x1, y1, col[0], col[1], col[2], stroke_w
            ));
        }
        svg.push_str("</g>\n");
    }

    // Walls
    svg.push_str("<g fill=\"#f43f5e\">\n");
    let _ = CardinalDir::North;
    for rect in maze.all_wall_rects() {
        let (rx0, ry0) = to_px(rect.min_x, rect.max_y);
        let (rx1, ry1) = to_px(rect.max_x, rect.min_y);
        svg.push_str(&format!(
            "<rect x=\"{:.2}\" y=\"{:.2}\" width=\"{:.2}\" height=\"{:.2}\"/>\n",
            rx0,
            ry0,
            (rx1 - rx0).max(1.0),
            (ry1 - ry0).max(1.0)
        ));
    }
    svg.push_str("</g>\n");

    // Mouse CAD hull
    if let Some(cur) = active_frames.last() {
        let (sy, cy) = cur.yaw_rad.sin_cos();
        let mut pts_str = String::new();
        for p in &cad.footprint_hull {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            let (px, py) = to_px(wx, wy);
            pts_str.push_str(&format!("{:.2},{:.2} ", px, py));
        }
        let fill_hex = if cur.is_slipping {
            "#fb923c"
        } else {
            "#38bdf8"
        };
        svg.push_str(&format!(
            "<polygon points=\"{}\" fill=\"{}\" stroke=\"#f8fafc\" stroke-width=\"1.5\"/>\n",
            pts_str.trim(),
            fill_hex
        ));
    }

    svg.push_str("</svg>\n");
    std::fs::write(path, svg)
        .map_err(|e| format!("Failed to write SVG '{}': {}", path.display(), e))
}

#[inline]
fn blend_pixel(pix: &mut [u8], w: usize, h: usize, x: i32, y: i32, rgba: [u8; 4]) {
    if x < 0 || y < 0 || x as usize >= w || y as usize >= h {
        return;
    }
    let idx = ((y as usize) * w + (x as usize)) * 4;
    let a = (rgba[3] as u32).min(255);
    if a == 255 {
        pix[idx] = rgba[0];
        pix[idx + 1] = rgba[1];
        pix[idx + 2] = rgba[2];
        pix[idx + 3] = 255;
    } else if a > 0 {
        let inv = 255 - a;
        pix[idx] = ((rgba[0] as u32 * a + pix[idx] as u32 * inv) / 255) as u8;
        pix[idx + 1] = ((rgba[1] as u32 * a + pix[idx + 1] as u32 * inv) / 255) as u8;
        pix[idx + 2] = ((rgba[2] as u32 * a + pix[idx + 2] as u32 * inv) / 255) as u8;
        pix[idx + 3] = 255;
    }
}

fn fill_rect(
    pix: &mut [u8],
    w: usize,
    h: usize,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    rgba: [u8; 4],
) {
    let min_x = x0.min(x1).floor().max(0.0) as i32;
    let max_x = x0.max(x1).ceil().min(w as f32 - 1.0) as i32;
    let min_y = y0.min(y1).floor().max(0.0) as i32;
    let max_y = y0.max(y1).ceil().min(h as f32 - 1.0) as i32;
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            blend_pixel(pix, w, h, x, y, rgba);
        }
    }
}

fn draw_line(
    pix: &mut [u8],
    w: usize,
    h: usize,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    thickness: f32,
    rgba: [u8; 4],
) {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len = (dx * dx + dy * dy).sqrt();
    let half = (0.5 * thickness).max(0.6);
    let min_x = (x0.min(x1) - half - 1.0).floor().max(0.0) as i32;
    let max_x = (x0.max(x1) + half + 1.0).ceil().min(w as f32 - 1.0) as i32;
    let min_y = (y0.min(y1) - half - 1.0).floor().max(0.0) as i32;
    let max_y = (y0.max(y1) + half + 1.0).ceil().min(h as f32 - 1.0) as i32;

    for py in min_y..=max_y {
        for px in min_x..=max_x {
            let fx = px as f32 + 0.5;
            let fy = py as f32 + 0.5;
            let dist = if len < 1e-4 {
                ((fx - x0).powi(2) + (fy - y0).powi(2)).sqrt()
            } else {
                let t = (((fx - x0) * dx + (fy - y0) * dy) / (len * len)).clamp(0.0, 1.0);
                let cx = x0 + t * dx;
                let cy = y0 + t * dy;
                ((fx - cx).powi(2) + (fy - cy).powi(2)).sqrt()
            };
            if dist <= half + 0.7 {
                let aa = (half + 0.7 - dist).clamp(0.0, 1.0);
                let a = ((rgba[3] as f32) * aa) as u8;
                blend_pixel(pix, w, h, px, py, [rgba[0], rgba[1], rgba[2], a]);
            }
        }
    }
}

fn fill_triangle(
    pix: &mut [u8],
    w: usize,
    h: usize,
    a: [f32; 2],
    b: [f32; 2],
    c: [f32; 2],
    rgba: [u8; 4],
) {
    let min_x = a[0].min(b[0]).min(c[0]).floor().max(0.0) as i32;
    let max_x = a[0].max(b[0]).max(c[0]).ceil().min(w as f32 - 1.0) as i32;
    let min_y = a[1].min(b[1]).min(c[1]).floor().max(0.0) as i32;
    let max_y = a[1].max(b[1]).max(c[1]).ceil().min(h as f32 - 1.0) as i32;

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
                blend_pixel(pix, w, h, px, py, rgba);
            }
        }
    }
}
