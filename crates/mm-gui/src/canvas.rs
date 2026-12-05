//! The maze canvas: floor, cells, trail ribbon, walls, the mouse with its sensor rays, and the wall editor.

use crate::app::MicromouseGuiApp;
use crate::theme::{self, C, THEME};
use eframe::egui::{
    self, Color32, FontId, PointerButton, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Vec2,
};
use mm_core::cad::CadModel;
use mm_core::maze::{CardinalDir, Maze};
use mm_core::render2d::{RobotMark, TrailPoint, trail_places};
use mm_core::sensor::{Pose, cast_rays};
use mm_core::sim::{TrailColorMode, trail_gradient_rgba};

/// The least distance between two trail points the canvas draws, in pixels.
const TRAIL_STEP_PX: f32 = 3.0;

impl MicromouseGuiApp {
    pub(crate) fn draw_maze_canvas(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_rect_before_wrap();
        let (response, raw_painter) = ui.allocate_painter(avail.size(), Sense::click_and_drag());
        let painter = raw_painter.with_clip_rect(avail);

        // Pan & zoom controls
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.1 {
                let factor = (1.0 + scroll * 0.0018).clamp(0.8, 1.25);
                self.zoom = (self.zoom * factor).clamp(0.65, 5.0);
            }
        }
        if response.dragged_by(PointerButton::Secondary)
            || response.dragged_by(PointerButton::Middle)
        {
            self.pan_px += response.drag_delta();
        }
        if response.double_clicked() {
            self.zoom = 1.0;
            self.pan_px = Vec2::ZERO;
        }

        let (maze, cad) = self.drawn_setup();

        let pad = 34.0f32;
        let arena_w_m = maze.width as f32 * maze.cell_size_m;
        let arena_h_m = maze.height as f32 * maze.cell_size_m;
        let base_scale = ((avail.width() - 2.0 * pad) / arena_w_m)
            .min((avail.height() - 2.0 * pad) / arena_h_m)
            .max(20.0);
        let scale = base_scale * self.zoom;

        let arena_px_w = arena_w_m * scale;
        let arena_px_h = arena_h_m * scale;
        let origin_x = avail.center().x - 0.5 * arena_px_w + self.pan_px.x;
        let origin_y = avail.center().y + 0.5 * arena_px_h + self.pan_px.y;

        let view = CanvasView {
            origin_x,
            origin_y,
            scale,
        };

        // 1. Maze floor plate
        let floor_rect = Rect::from_two_pos(
            view.world_to_screen(0.0, arena_h_m),
            view.world_to_screen(arena_w_m, 0.0),
        );
        painter.rect_filled(floor_rect, THEME.sizes.corner_px, theme::FLOOR);

        // 2. Cell grid + Start / Goal cells
        draw_cells(&painter, &view, maze);

        // 3. Interactive Wall Editing (when `Edit Walls` is toggled on)
        let mut pending_toggle: Option<(u32, u32, CardinalDir)> = None;
        if self.edit_walls_mode
            && let Some(hover_pos) = response.hover_pos()
        {
            let (wx, wy) = view.screen_to_world(hover_pos);
            if let Some(WallEdge {
                col: c,
                row: r,
                dir,
                p0: edge_p0,
                p1: edge_p1,
            }) = nearest_editable_wall(maze, wx, wy)
            {
                painter.line_segment(
                    [
                        view.world_to_screen(edge_p0.0, edge_p0.1),
                        view.world_to_screen(edge_p1.0, edge_p1.1),
                    ],
                    Stroke::new(
                        (maze.wall_thickness_m * scale * 1.6).max(5.0),
                        theme::EDIT.gamma_multiply(0.75),
                    ),
                );
                if response.clicked_by(PointerButton::Primary) {
                    pending_toggle = Some((c, r, dir));
                }
            }
        }

        // 4. Gradient Color Trail (thinned to the zoom, a continuous GPU ribbon mesh), read from the tape
        let steps = self.shown.steps();
        if !self.edit_walls_mode
            && let Some(steps) = steps
        {
            let shown = steps.step(self.place);
            let trail = self.shown.trail(0..=shown);
            draw_trail(&painter, &view, maze, trail, self.trail_mode);
            if let Some(span) = self.timeline.selection() {
                let inside = steps.clock.steps_in(span);
                let to = inside.end.min(shown + 1);
                if inside.start < to {
                    let stretch = self.shown.trail(inside.start..=to - 1);
                    draw_selected_stretch(&painter, &view, maze, stretch);
                }
            }
        }

        // 5. Physical Maze Walls & Corner Posts
        draw_walls_and_posts(&painter, &view, maze);

        // 6. Current 3D CAD Projected Mouse & Sensor Beams, at the step shown
        if let Some(robot) = self.shown.robot() {
            let mark = RobotMark {
                pose: robot.pose,
                slipping: robot.slipping,
            };
            let show_sensors = self.show_sensors && !self.edit_walls_mode;
            draw_mouse(&painter, &view, mark, cad, show_sensors.then_some(maze));
        }

        // The time under the pointer on the timeline, on the trail, while it is inside the run shown
        if !self.edit_walls_mode
            && let Some(t) = self.timeline.skim()
            && let Some(steps) = steps.filter(|s| s.holds(t))
            && let Some(at) = self.shown.pose_at(steps.clock.step_at(t))
        {
            draw_skim_marker(&painter, &view, maze, at);
        }

        // 7. Compact Trail Legend Pill in top-right corner of canvas
        draw_trail_legend(&painter, avail, self.trail_mode);

        if let Some((c, r, dir)) = pending_toggle {
            self.maze.toggle_wall(c, r, dir);
            self.session.maze = self.maze.clone();
        }
    }
}

impl MicromouseGuiApp {
    /// The maze and robot the canvas draws: the maze being edited, else those the tape holds for the run shown.
    fn drawn_setup(&self) -> (&Maze, &CadModel) {
        match self.shown.setup() {
            _ if self.edit_walls_mode => (&self.maze, &self.session.cad),
            Some(setup) => setup,
            None => (&self.session.maze, &self.session.cad),
        }
    }
}

/// Maps maze coordinates (meters, +Y north) to screen pixels and back.
struct CanvasView {
    origin_x: f32,
    origin_y: f32,
    scale: f32,
}

impl CanvasView {
    fn world_to_screen(&self, xm: f32, ym: f32) -> Pos2 {
        Pos2::new(
            self.origin_x + xm * self.scale,
            self.origin_y - ym * self.scale,
        )
    }

    fn screen_to_world(&self, p: Pos2) -> (f32, f32) {
        (
            (p.x - self.origin_x) / self.scale,
            (self.origin_y - p.y) / self.scale,
        )
    }
}

/// Draw the cell grid with the start and goal cells marked.
fn draw_cells(painter: &egui::Painter, view: &CanvasView, maze: &Maze) {
    let scale = view.scale;
    let cell_px = maze.cell_size_m * scale;
    for r in 0..maze.height {
        for c in 0..maze.width {
            let x0 = c as f32 * maze.cell_size_m;
            let y0 = r as f32 * maze.cell_size_m;
            let cell_rect = Rect::from_two_pos(
                view.world_to_screen(x0, y0 + maze.cell_size_m),
                view.world_to_screen(x0 + maze.cell_size_m, y0),
            );

            if (c, r) == maze.start {
                painter.rect_filled(cell_rect.shrink(1.0), 2.0, theme::START_FILL);
                painter.text(
                    cell_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "S",
                    FontId::proportional((cell_px * 0.36).clamp(10.0, 22.0)),
                    theme::START,
                );
            } else if maze.is_goal(c, r) {
                painter.rect_filled(cell_rect.shrink(1.0), 2.0, theme::GOAL_FILL);
                painter.text(
                    cell_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "G",
                    FontId::proportional((cell_px * 0.34).clamp(10.0, 20.0)),
                    theme::GOAL,
                );
            }

            painter.rect_stroke(
                cell_rect,
                0.0,
                Stroke::new(THEME.sizes.hairline_px, theme::GRID),
                StrokeKind::Inside,
            );
        }
    }
}

/// The screen point `view` puts trail point `p` at, as `trail_places` takes it.
fn trail_px(view: &CanvasView) -> impl Fn(f32, f32) -> [f32; 2] + '_ {
    |x, y| {
        let p = view.world_to_screen(x, y);
        [p.x, p.y]
    }
}

/// Draw `trail` as a smooth gradient ribbon, thinned to points a few pixels apart; its last point merges into the
/// one before when they lie within a pixel.
fn draw_trail(
    painter: &egui::Painter,
    view: &CanvasView,
    maze: &Maze,
    trail: &[TrailPoint],
    trail_mode: TrailColorMode,
) {
    let scale = view.scale;
    if trail.len() >= 2 {
        let denom = (trail.len() - 1).max(1) as f32;
        let trail_w = (maze.cell_size_m * scale * 0.13).clamp(2.6, 6.2);

        let places = trail_places(trail, trail_px(view), TRAIL_STEP_PX);
        let mut pts: Vec<(Pos2, Color32)> = Vec::with_capacity(places.len());
        for i in places {
            let Some(f) = trail.get(i) else { continue };
            let p = view.world_to_screen(f.x_m, f.y_m);
            let rgba = trail_gradient_rgba((i as f32) / denom, f.speed_mps, f.slipping, trail_mode);
            let col = Color32::from_rgba_unmultiplied(rgba[0], rgba[1], rgba[2], 235);
            if let Some((last_p, last_c)) = pts.last_mut()
                && (*last_p - p).length_sq() < 1.0
            {
                *last_p = p;
                *last_c = col;
                continue;
            }
            pts.push((p, col));
        }

        if pts.len() >= 2 {
            painter.add(Shape::mesh(build_smooth_ribbon_mesh(
                &pts,
                trail_w * 2.1,
                0.18,
            )));
            painter.add(Shape::mesh(build_smooth_ribbon_mesh(&pts, trail_w, 1.0)));
        }
    }
}

/// Draw the stretch of trail a timeline selection holds, over the trail: a thin bright line along it.
fn draw_selected_stretch(
    painter: &egui::Painter,
    view: &CanvasView,
    maze: &Maze,
    stretch: &[TrailPoint],
) {
    let width = (maze.cell_size_m * view.scale * 0.05).clamp(1.5, 3.0);
    let places = trail_places(stretch, trail_px(view), 1.0);
    let pts: Vec<(Pos2, Color32)> = places
        .into_iter()
        .filter_map(|i| stretch.get(i))
        .map(|f| (view.world_to_screen(f.x_m, f.y_m), theme::TIMELINE_MARK))
        .collect();
    if pts.len() >= 2 {
        painter.add(Shape::mesh(build_smooth_ribbon_mesh(&pts, width, 1.0)));
    }
}

/// Mark pose `at`, the robot's at the time under the timeline's pointer: a ring where it was, a tick its heading.
fn draw_skim_marker(painter: &egui::Painter, view: &CanvasView, maze: &Maze, at: Pose) {
    let centre = view.world_to_screen(at.x_m, at.y_m);
    let radius = (maze.cell_size_m * view.scale * 0.18).clamp(5.0, 14.0);
    let stroke = Stroke::new(2.0, theme::TIMELINE_MARK);
    painter.circle_stroke(centre, radius, stroke);
    let (sy, cy) = at.yaw_rad.sin_cos();
    let reach_m = 1.6 * radius / view.scale;
    let nose = view.world_to_screen(at.x_m + reach_m * cy, at.y_m + reach_m * sy);
    painter.line_segment([centre, nose], stroke);
}

/// Draw the maze walls and corner posts, at least a few pixels wide at any zoom.
fn draw_walls_and_posts(painter: &egui::Painter, view: &CanvasView, maze: &Maze) {
    for rect in maze.all_wall_rects() {
        let mut r_px = Rect::from_two_pos(
            view.world_to_screen(rect.min_x, rect.max_y),
            view.world_to_screen(rect.max_x, rect.min_y),
        );
        if r_px.width() < 2.5 {
            let cx = r_px.center().x;
            r_px.min.x = cx - 1.25;
            r_px.max.x = cx + 1.25;
        }
        if r_px.height() < 2.5 {
            let cy = r_px.center().y;
            r_px.min.y = cy - 1.25;
            r_px.max.y = cy + 1.25;
        }
        painter.rect_filled(r_px, 0.5, theme::WALL);
    }
    let ht = 0.5 * maze.wall_thickness_m;
    for pr in 0..=maze.height {
        for pc in 0..=maze.width {
            if maze.post_exists(pc, pr) {
                let px = pc as f32 * maze.cell_size_m;
                let py = pr as f32 * maze.cell_size_m;
                let mut p_rect = Rect::from_two_pos(
                    view.world_to_screen(px - ht, py + ht),
                    view.world_to_screen(px + ht, py - ht),
                );
                if p_rect.width() < 3.0 {
                    let cx = p_rect.center().x;
                    p_rect.min.x = cx - 1.5;
                    p_rect.max.x = cx + 1.5;
                }
                if p_rect.height() < 3.0 {
                    let cy = p_rect.center().y;
                    p_rect.min.y = cy - 1.5;
                    p_rect.max.y = cy + 1.5;
                }
                painter.rect_filled(p_rect, 0.5, theme::POST);
            }
        }
    }
}

/// Draw `robot`: its CAD projection, slip halo, hull outline, nose and, given the maze they see, its sensor rays.
fn draw_mouse(
    painter: &egui::Painter,
    view: &CanvasView,
    robot: RobotMark,
    cad: &CadModel,
    sensors_in: Option<&Maze>,
) {
    let scale = view.scale;
    let cur = robot.pose;
    if let Some(maze) = sensors_in {
        for ray in &cast_rays(cur, cad, maze) {
            let a = view.world_to_screen(ray.origin[0], ray.origin[1]);
            let b = view.world_to_screen(ray.hit[0], ray.hit[1]);
            painter.line_segment([a, b], Stroke::new(1.2, theme::RAY.gamma_multiply(0.5)));
            painter.circle_filled(b, 2.4, theme::RAY);
        }
    }

    let (sy, cy) = cur.yaw_rad.sin_cos();

    // Subtle slip warning halo around robot when breaking tire traction!
    if robot.slipping {
        let center_px = view.world_to_screen(cur.x_m, cur.y_m);
        let halo_r = 0.62 * cad.length_m * scale;
        painter.circle_stroke(center_px, halo_r, Stroke::new(2.2, theme::SLIP));
    }

    let base = if robot.slipping {
        theme::ROBOT_SLIPPING
    } else {
        theme::ROBOT
    };
    let base_rgb = [base.r(), base.g(), base.b()].map(f32::from);

    // Render 3D-shaded CAD triangles via hardware `egui::Mesh` (zero epaint miter/feather
    // spikes regardless of triangle aspect ratio or screen-space winding!)
    let mut cad_mesh = egui::Mesh::default();
    for tri in &cad.projected_tris {
        let map_pt = |p: [f32; 2]| -> Pos2 {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            view.world_to_screen(wx, wy)
        };
        let p0 = map_pt(tri.pts[0]);
        let p1 = map_pt(tri.pts[1]);
        let p2 = map_pt(tri.pts[2]);
        let fill = Color32::from_rgb(
            (base_rgb[0] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_rgb[1] * tri.shade).clamp(0.0, 255.0) as u8,
            (base_rgb[2] * tri.shade).clamp(0.0, 255.0) as u8,
        );
        let base_v = cad_mesh.vertices.len() as u32;
        cad_mesh.colored_vertex(p0, fill);
        cad_mesh.colored_vertex(p1, fill);
        cad_mesh.colored_vertex(p2, fill);
        cad_mesh.add_triangle(base_v, base_v + 1, base_v + 2);
    }
    if !cad_mesh.indices.is_empty() {
        painter.add(Shape::mesh(cad_mesh));
    }

    // Crisp hull outline + forward nose arrow
    let hull_pts: Vec<Pos2> = cad
        .footprint_hull
        .iter()
        .map(|p| {
            let wx = cur.x_m + p[0] * cy - p[1] * sy;
            let wy = cur.y_m + p[0] * sy + p[1] * cy;
            view.world_to_screen(wx, wy)
        })
        .collect();
    if hull_pts.len() >= 3 {
        let outline_stroke = Stroke::new(1.3, theme::ROBOT_OUTLINE);
        for (&a, &b) in hull_pts.iter().zip(hull_pts.iter().cycle().skip(1)) {
            painter.line_segment([a, b], outline_stroke);
        }
    }

    let c_px = view.world_to_screen(cur.x_m, cur.y_m);
    let nose_px = view.world_to_screen(
        cur.x_m + 0.52 * cad.length_m * cy,
        cur.y_m + 0.52 * cad.length_m * sy,
    );
    painter.line_segment([c_px, nose_px], Stroke::new(2.2, theme::ROBOT_OUTLINE));
}

fn build_smooth_ribbon_mesh(pts: &[(Pos2, Color32)], width: f32, alpha_scale: f32) -> egui::Mesh {
    let mut mesh = egui::Mesh::default();
    if pts.len() < 2 {
        return mesh;
    }
    let half = 0.5 * width;
    let n = pts.len();
    mesh.vertices.reserve(n * 2);
    mesh.indices.reserve((n - 1) * 6);

    let seg_normal = |a: Pos2, b: Pos2| -> Vec2 {
        let d = b - a;
        let len = d.length();
        if len > 1e-4 {
            Vec2::new(-d.y / len, d.x / len)
        } else {
            Vec2::new(0.0, 1.0)
        }
    };

    for (i, &(p, base_col)) in pts.iter().enumerate() {
        let prev = i.checked_sub(1).and_then(|j| pts.get(j)).map(|q| q.0);
        let next = pts.get(i + 1).map(|q| q.0);
        let normal = if let (Some(pv), Some(nx)) = (prev, next) {
            let n0 = seg_normal(pv, p);
            let n1 = seg_normal(p, nx);
            let sum = n0 + n1;
            let sum_len = sum.length();
            if sum_len > 0.35 {
                let dir = sum / sum_len;
                // Strictly clamp miter expansion to 1.35x half-width so sharp corners never spike
                let denom = dir.dot(n0).abs().max(0.74);
                dir * (1.0 / denom)
            } else {
                // 180-deg reversal: fall back cleanly to incoming segment normal
                n0
            }
        } else {
            // An end point: the normal of its only segment.
            match (prev, next) {
                (Some(pv), _) => seg_normal(pv, p),
                (_, Some(nx)) => seg_normal(p, nx),
                (None, None) => Vec2::new(0.0, 1.0),
            }
        };

        let [r, g, b, a] = base_col.to_srgba_unmultiplied();
        let col = Color32::from_rgba_unmultiplied(
            r,
            g,
            b,
            ((a as f32) * alpha_scale).clamp(0.0, 255.0) as u8,
        );

        let offset = normal * half;
        mesh.colored_vertex(p + offset, col);
        mesh.colored_vertex(p - offset, col);
    }

    for i in 0..(n - 1) {
        let b = (i * 2) as u32;
        mesh.add_triangle(b, b + 1, b + 2);
        mesh.add_triangle(b + 1, b + 3, b + 2);
    }
    mesh
}

fn draw_trail_legend(painter: &egui::Painter, rect: Rect, mode: TrailColorMode) {
    let box_w = 196.0;
    let box_h = 38.0;
    let r = Rect::from_min_size(
        Pos2::new(rect.right() - box_w - 14.0, rect.top() + 12.0),
        Vec2::new(box_w, box_h),
    );
    let corner = THEME.sizes.corner_px;
    painter.rect_filled(r, corner, C.raised);
    painter.rect_stroke(
        r,
        corner,
        Stroke::new(THEME.sizes.hairline_px, C.line),
        StrokeKind::Inside,
    );

    let (left_lbl, right_lbl) = match mode {
        TrailColorMode::RunProgress => ("Start", "Latest"),
        TrailColorMode::SpeedAndGrip => ("Slow", "Fast / Red=Slip"),
    };

    painter.text(
        Pos2::new(r.left() + 8.0, r.top() + 10.0),
        egui::Align2::LEFT_CENTER,
        left_lbl,
        FontId::proportional(10.5),
        C.ink3,
    );
    painter.text(
        Pos2::new(r.right() - 8.0, r.top() + 10.0),
        egui::Align2::RIGHT_CENTER,
        right_lbl,
        FontId::proportional(10.5),
        C.ink3,
    );

    let bar_y = r.bottom() - 10.0;
    let x0 = r.left() + 8.0;
    let x1 = r.right() - 8.0;
    let steps = 28;
    for i in 0..steps {
        let u0 = (i as f32) / (steps as f32);
        let u1 = ((i + 1) as f32) / (steps as f32);
        let slip = mode == TrailColorMode::SpeedAndGrip && i >= steps - 4;
        let rgba = trail_gradient_rgba(u0, u0 * 1.8, slip, mode);
        painter.line_segment(
            [
                Pos2::new(x0 + (x1 - x0) * u0, bar_y),
                Pos2::new(x0 + (x1 - x0) * u1, bar_y),
            ],
            Stroke::new(5.0, Color32::from_rgb(rgba[0], rgba[1], rgba[2])),
        );
    }
}

/// A wall slot the editor can toggle: its cell, side, and end points in meters.
struct WallEdge {
    col: u32,
    row: u32,
    dir: CardinalDir,
    p0: (f32, f32),
    p1: (f32, f32),
}

fn nearest_editable_wall(maze: &Maze, wx: f32, wy: f32) -> Option<WallEdge> {
    let cs = maze.cell_size_m;
    if wx < 0.0 || wy < 0.0 || wx > maze.width as f32 * cs || wy > maze.height as f32 * cs {
        return None;
    }
    let col = (wx / cs).floor().clamp(0.0, (maze.width - 1) as f32) as u32;
    let row = (wy / cs).floor().clamp(0.0, (maze.height - 1) as f32) as u32;
    let lx = wx - col as f32 * cs;
    let ly = wy - row as f32 * cs;

    let candidates = [
        (CardinalDir::North, (cs - ly).abs()),
        (CardinalDir::South, ly.abs()),
        (CardinalDir::East, (cs - lx).abs()),
        (CardinalDir::West, lx.abs()),
    ];
    let (dir, dist) = candidates.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?;

    if dist > cs * 0.24 {
        return None;
    }
    // Skip locked outer perimeter walls
    if on_perimeter(maze, (col, row), dir) {
        return None;
    }

    let (p0, p1) = wall_segment((col, row), cs, dir);
    Some(WallEdge {
        col,
        row,
        dir,
        p0,
        p1,
    })
}

/// Whether the `dir` side of cell `(col, row)` is on the maze's outer wall.
fn on_perimeter(maze: &Maze, (col, row): (u32, u32), dir: CardinalDir) -> bool {
    match dir {
        CardinalDir::West => col == 0,
        CardinalDir::East => col + 1 == maze.width,
        CardinalDir::South => row == 0,
        CardinalDir::North => row + 1 == maze.height,
    }
}

/// The end points in meters of the `dir` side of cell `(col, row)`, cells `cs` wide.
fn wall_segment((col, row): (u32, u32), cs: f32, dir: CardinalDir) -> ((f32, f32), (f32, f32)) {
    let x0 = col as f32 * cs;
    let y0 = row as f32 * cs;
    match dir {
        CardinalDir::North => ((x0, y0 + cs), (x0 + cs, y0 + cs)),
        CardinalDir::South => ((x0, y0), (x0 + cs, y0)),
        CardinalDir::East => ((x0 + cs, y0), (x0 + cs, y0 + cs)),
        CardinalDir::West => ((x0, y0), (x0, y0 + cs)),
    }
}
