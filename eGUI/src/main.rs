use std::collections::VecDeque;
use std::io::{BufRead, BufReader};
use std::sync::mpsc::{self, Receiver};
use std::thread;
use std::time::Duration;

use eframe::egui::{self, Color32, FontId, Pos2, Rect, Rounding, Stroke, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoints};

#[path = "../include/protocol_defs.rs"]
mod protocol_defs;

use protocol_defs::{NatskaPacketParser, TelemetryPoint};

const MAX_HISTORY: usize = 600;

const DEFAULT_POT: i64 = 400;
const DEFAULT_T1: i64 = 8;
const DEFAULT_T2: i64 = 16;
const DEFAULT_T3: i64 = 50;
const DEFAULT_T4: i64 = 4;
const DEFAULT_K1: i64 = 10;
const DEFAULT_K2: i64 = 1;
const DEFAULT_K3: i64 = 1;
const DEFAULT_K4: i64 = 18;
const DEFAULT_K5: i64 = 17;
const DEFAULT_TM: i64 = 12;
const DEFAULT_KM: i64 = 1;

const AUTHOR_NAME: &str = "Natska Natsagnyam NAMKHAI";
const CONTACT_MN: &str = "+976 9507 0287 (WhatsApp / Telegram / WeChat)";
const CONTACT_UK: &str = "+44 7510 268289 (Viber)";
const CONTACT_EMAIL: &str = "nanyam22@gmail.com";
const WIKI_BIO_URL: &str = "https://share.google/72CG3tW4LYa3BHBKu";

/// True 120° conduction 6-step BLDC commutation table over one 360° electrical cycle (6 steps × 60°):
/// Bit 0 = UH (Phase A High)
/// Bit 1 = VH (Phase B High)
/// Bit 2 = WH (Phase C High)
/// Bit 3 = UL (Phase A Low)
/// Bit 4 = VL (Phase B Low)
/// Bit 5 = WL (Phase C Low)
pub const COMMUTATION_6STEP_360: [u8; 6] = [
    (1 << 0) | (1 << 4), // Step 0 (  0°– 60°): UH + VL
    (1 << 0) | (1 << 5), // Step 1 ( 60°–120°): UH + WL
    (1 << 1) | (1 << 5), // Step 2 (120°–180°): VH + WL
    (1 << 1) | (1 << 3), // Step 3 (180°–240°): VH + UL
    (1 << 2) | (1 << 3), // Step 4 (240°–300°): WH + UL
    (1 << 2) | (1 << 4), // Step 5 (300°–360°): WH + VL
];

const GATE_LABELS: [&str; 6] = [
    "UH (Phase A High)",
    "VH (Phase B High)",
    "WH (Phase C High)",
    "UL (Phase A Low)",
    "VL (Phase B Low)",
    "WL (Phase C Low)",
];

#[derive(Default)]
struct ControllerState {
    lag_copy: i64,
    lead_lag_copy: i64,
    int_acc: i64,
    prev_in1: i64,
    plant_copy: i64,
    /// Electrical angle in degrees [0.0, 360.0) for 1 full 360° commutation cycle
    elec_angle_deg: f64,
    /// Wide step dwell counter so each 60° step is broad and clearly visible on Plot 2
    step_dwell_ticks: u32,
    active_step: usize,
    sim_time_sec: f64,
}

impl ControllerState {
    #[allow(clippy::too_many_arguments)]
    fn step_sim(
        &mut self,
        pot_setpoint: i64,
        t1: i64,
        t2: i64,
        t3: i64,
        t4: i64,
        k1: i64,
        k2: i64,
        k3: i64,
        k4: i64,
        k5: i64,
        tm: i64,
        km: i64,
        enable_id: bool,
        sim_feedback: bool,
    ) -> TelemetryPoint {
        let dt = 0.02_f64;
        self.sim_time_sec += dt;

        let t1_safe = t1.max(2);
        let t2_safe = t2.max(2);
        let t3_safe = t3.max(2);
        let t4_safe = t4.max(2);
        let tm_safe = tm.max(2);
        let k4_safe = k4.max(1);
        let k5_safe = k5.max(1);
        let km_safe = km.max(1);

        let fb_raw = if sim_feedback {
            self.plant_copy
        } else {
            self.plant_copy / 2
        };
        let speed_fb = (fb_raw * k3) / k4_safe;
        let torque_fb = (fb_raw * k2) / k5_safe;
        let total_fb = speed_fb + torque_fb;

        // Error -> +VE LIMIT -> K1 forward gain
        let err = pot_setpoint - total_fb;
        let pos_err = if err > 0 { err } else { 0 };
        let in1 = pos_err * k1.max(0);

        // Parallel Lag (TP-A): 1 / (1 + s*T1)
        self.lag_copy += (in1 - self.lag_copy) / t1_safe;
        let lag_out = self.lag_copy;

        // Parallel Lead (TP-B): in1 - 1 / (1 + s*T2)
        self.lead_lag_copy += (in1 - self.lead_lag_copy) / t2_safe;
        let lead_out = in1 - self.lead_lag_copy;

        // Optional shunted Integrator (T3) and Differentiator (T4)
        let (int_out, diff_out) = if enable_id {
            self.int_acc = (self.int_acc + in1 / t3_safe).clamp(-2000, 4000);
            let d = (in1 - self.prev_in1) / t4_safe;
            (self.int_acc, d)
        } else {
            self.int_acc = 0;
            (0, 0)
        };
        self.prev_in1 = in1;

        let sum_out = (lag_out + lead_out + int_out + diff_out).max(0);

        // Plant / Motor: Km / (1 + s*Tm)
        let plant_target = (sum_out * km_safe) / 10;
        self.plant_copy += (plant_target - self.plant_copy) / tm_safe;
        let main_output = self.plant_copy;

        // Wide 360° 6-step commutation progression (6 steps × 60° = 360°)
        let speed_factor = ((main_output.abs() as f64) / 100.0).clamp(0.25, 4.0);
        let deg_per_tick = 1.5_f64 * speed_factor;
        self.elec_angle_deg = (self.elec_angle_deg + deg_per_tick) % 360.0;

        let step_from_angle = ((self.elec_angle_deg / 60.0).floor() as usize).min(5);
        self.step_dwell_ticks += 1;
        if step_from_angle != self.active_step && self.step_dwell_ticks >= 6 {
            self.active_step = step_from_angle;
            self.step_dwell_ticks = 0;
        }

        let gate_mask_6ch = COMMUTATION_6STEP_360[self.active_step];
        let pwm = sum_out.clamp(0, 1000) as f64;

        TelemetryPoint {
            t_sec: self.sim_time_sec,
            step_in: pot_setpoint as f64,
            pwm,
            adc_stm32_pwm: pwm * 0.98,
            main_output: main_output as f64,
            lag_out: lag_out as f64,
            lead_out: lead_out as f64,
            int_out: int_out as f64,
            diff_out: diff_out as f64,
            gate_mask_6ch,
        }
    }
}

struct NatskaBldcApp {
    port_path: String,
    serial_status: String,
    hw_feedback: bool,
    enable_id: bool,
    show_plot_1a: bool,
    paused: bool,

    egui_pot: i64,
    t1_lag: i64,
    t2_lead: i64,
    t3_int: i64,
    t4_diff: i64,
    k1: i64,
    k2: i64,
    k3: i64,
    k4: i64,
    k5: i64,
    tm_plant: i64,
    km_plant: i64,

    ctrl: ControllerState,
    #[allow(dead_code)]
    parser: NatskaPacketParser,
    history: VecDeque<TelemetryPoint>,

    detected_bugs: Vec<String>,
    show_fault_window: bool,
    serial_rx: Option<Receiver<String>>,
}

impl Default for NatskaBldcApp {
    fn default() -> Self {
        let mut app = Self {
            port_path: "/dev/ttyACM0".to_string(),
            serial_status: "Simulated / Standby".to_string(),
            hw_feedback: false,
            enable_id: false,
            show_plot_1a: true,
            paused: false,

            egui_pot: DEFAULT_POT,
            t1_lag: DEFAULT_T1,
            t2_lead: DEFAULT_T2,
            t3_int: DEFAULT_T3,
            t4_diff: DEFAULT_T4,
            k1: DEFAULT_K1,
            k2: DEFAULT_K2,
            k3: DEFAULT_K3,
            k4: DEFAULT_K4,
            k5: DEFAULT_K5,
            tm_plant: DEFAULT_TM,
            km_plant: DEFAULT_KM,

            ctrl: ControllerState::default(),
            parser: NatskaPacketParser::default(),
            history: VecDeque::with_capacity(MAX_HISTORY),

            detected_bugs: Vec::new(),
            show_fault_window: false,
            serial_rx: None,
        };

        for _ in 0..120 {
            app.push_sample();
        }
        app
    }
}

impl NatskaBldcApp {
    fn apply_default_settings(&mut self) {
        self.egui_pot = DEFAULT_POT;
        self.t1_lag = DEFAULT_T1;
        self.t2_lead = DEFAULT_T2;
        self.t3_int = DEFAULT_T3;
        self.t4_diff = DEFAULT_T4;
        self.k1 = DEFAULT_K1;
        self.k2 = DEFAULT_K2;
        self.k3 = DEFAULT_K3;
        self.k4 = DEFAULT_K4;
        self.k5 = DEFAULT_K5;
        self.tm_plant = DEFAULT_TM;
        self.km_plant = DEFAULT_KM;
        self.enable_id = false;
        self.hw_feedback = false;
        self.paused = false;
    }

    fn record_bug(&mut self, msg: String) {
        if self.detected_bugs.len() >= 500 {
            self.detected_bugs.remove(0);
        }
        eprintln!("[eGUI-DETECTOR] {}", msg);
        self.detected_bugs.push(msg);
    }

    fn start_serial_reader(&mut self) {
        let path = self.port_path.trim().to_string();
        if path.is_empty() {
            self.serial_status = "Invalid port path".to_string();
            return;
        }
        let (tx, rx) = mpsc::channel::<String>();
        self.serial_rx = Some(rx);
        self.serial_status = format!("Listening {}", path);

        thread::spawn(move || match std::fs::File::open(&path) {
            Ok(file) => {
                let mut reader = BufReader::new(file);
                let mut line = String::new();
                loop {
                    line.clear();
                    match reader.read_line(&mut line) {
                        Ok(0) => thread::sleep(Duration::from_millis(50)),
                        Ok(_) => {
                            let trimmed = line.trim();
                            if !trimmed.is_empty() {
                                let _ = tx.send(trimmed.to_string());
                            }
                        }
                        Err(e) => {
                            let _ = tx.send(format!("[DETECTOR] serial_read_err={}", e));
                            break;
                        }
                    }
                }
            }
            Err(e) => {
                let _ = tx.send(format!("[DETECTOR] serial_open_err({})={}", path, e));
            }
        });
    }

    fn poll_serial_lines(&mut self) {
        let mut incoming = Vec::new();
        if let Some(rx) = &self.serial_rx {
            while let Ok(line) = rx.try_recv() {
                incoming.push(line);
            }
        }
        for line in incoming {
            if line.contains("[DETECTOR]") || line.contains("FAULT") || line.contains("PANIC") {
                self.record_bug(line);
            } else {
                self.serial_status = format!("RX: {}", line);
            }
        }
    }

    fn push_sample(&mut self) {
        let pt = self.ctrl.step_sim(
            self.egui_pot,
            self.t1_lag,
            self.t2_lead,
            self.t3_int,
            self.t4_diff,
            self.k1,
            self.k2,
            self.k3,
            self.k4,
            self.k5,
            self.tm_plant,
            self.km_plant,
            self.enable_id,
            !self.hw_feedback,
        );
        if self.history.len() >= MAX_HISTORY {
            self.history.pop_front();
        }
        self.history.push_back(pt);
    }

    fn draw_arrow(painter: &egui::Painter, tip: Pos2, dir: Vec2, color: Color32) {
        let len = (dir.x * dir.x + dir.y * dir.y).sqrt().max(1.0);
        let ux = dir.x / len;
        let uy = dir.y / len;
        let size = 7.0_f32;
        let wing = 4.0_f32;
        let base_x = tip.x - ux * size;
        let base_y = tip.y - uy * size;
        let p1 = tip;
        let p2 = Pos2::new(base_x - uy * wing, base_y + ux * wing);
        let p3 = Pos2::new(base_x + uy * wing, base_y - ux * wing);
        painter.add(egui::Shape::convex_polygon(vec![p1, p2, p3], color, Stroke::NONE));
    }

    fn draw_box(
        painter: &egui::Painter,
        rect: Rect,
        fill: Color32,
        stroke_col: Color32,
        top_label: &str,
        sub_label: &str,
    ) {
        painter.rect_filled(rect, Rounding::same(4.0), fill);
        painter.rect_stroke(rect, Rounding::same(4.0), Stroke::new(1.5_f32, stroke_col));
        painter.text(
            Pos2::new(rect.center().x, rect.top() + 11.0),
            egui::Align2::CENTER_CENTER,
            top_label,
            FontId::monospace(10.5),
            Color32::WHITE,
        );
        if !sub_label.is_empty() {
            painter.text(
                Pos2::new(rect.center().x, rect.bottom() - 10.0),
                egui::Align2::CENTER_CENTER,
                sub_label,
                FontId::monospace(9.5),
                Color32::from_rgb(190, 220, 250),
            );
        }
    }

    fn draw_sum_circle(
        painter: &egui::Painter,
        center: Pos2,
        radius: f32,
        sign_top: &str,
        sign_bot: &str,
    ) {
        let stroke = Stroke::new(1.6_f32, Color32::from_rgb(110, 165, 225));
        painter.circle_filled(center, radius, Color32::from_rgb(20, 32, 48));
        painter.circle_stroke(center, radius, stroke);
        painter.text(
            center,
            egui::Align2::CENTER_CENTER,
            "Σ",
            FontId::proportional(13.0),
            Color32::from_rgb(210, 230, 250),
        );
        painter.text(
            Pos2::new(center.x - radius - 7.0, center.y - 6.0),
            egui::Align2::CENTER_CENTER,
            sign_top,
            FontId::monospace(11.0),
            Color32::from_rgb(130, 220, 150),
        );
        painter.text(
            Pos2::new(center.x - radius - 7.0, center.y + 7.0),
            egui::Align2::CENTER_CENTER,
            sign_bot,
            FontId::monospace(11.0),
            Color32::from_rgb(245, 170, 90),
        );
    }

    fn draw_block_diagram(&self, ui: &mut egui::Ui) {
        let desired_size = Vec2::new(ui.available_width(), 295.0);
        let (rect, _) = ui.allocate_exact_size(desired_size, egui::Sense::hover());
        let painter = ui.painter_at(rect);

        painter.rect_filled(rect, Rounding::same(6.0), Color32::from_rgb(12, 18, 28));
        painter.rect_stroke(
            rect,
            Rounding::same(6.0),
            Stroke::new(1.0_f32, Color32::from_rgb(40, 62, 92)),
        );

        let latest = self.history.back().cloned().unwrap_or_default();
        let w = rect.width().max(640.0);
        let x_at = |frac: f32| rect.left() + w * frac;

        let y_upper = rect.top() + 52.0;
        let y_mid = rect.top() + 102.0;
        let y_lower = rect.top() + 148.0;
        let y_speed = rect.top() + 212.0;
        let y_torque = rect.top() + 252.0;

        let sum_in_center = Pos2::new(x_at(0.12), y_mid);
        let pos_lim_rect =
            Rect::from_min_size(Pos2::new(x_at(0.16), y_mid - 20.0), Vec2::new(w * 0.08, 40.0));
        let k1_rect =
            Rect::from_min_size(Pos2::new(x_at(0.265), y_mid - 20.0), Vec2::new(w * 0.08, 40.0));

        let split_x = x_at(0.375);
        let branch_w = w * 0.14;
        let lag_rect =
            Rect::from_min_size(Pos2::new(x_at(0.40), y_upper - 17.0), Vec2::new(branch_w, 34.0));
        let lead_lag_rect =
            Rect::from_min_size(Pos2::new(x_at(0.40), y_lower - 17.0), Vec2::new(branch_w, 34.0));
        let sum_lead_center = Pos2::new(x_at(0.58), y_lower);

        let sum_out_center = Pos2::new(x_at(0.64), y_mid);
        let plant_rect =
            Rect::from_min_size(Pos2::new(x_at(0.675), y_mid - 20.0), Vec2::new(w * 0.145, 40.0));
        let out_tip = Pos2::new(rect.right() - 68.0, y_mid);

        let fb_sum_center = Pos2::new(sum_in_center.x, (y_speed + y_torque) * 0.5);
        let fb_w = w * 0.165;
        let speed_rect =
            Rect::from_min_size(Pos2::new(x_at(0.40), y_speed - 13.0), Vec2::new(fb_w, 26.0));
        let torque_rect =
            Rect::from_min_size(Pos2::new(x_at(0.40), y_torque - 13.0), Vec2::new(fb_w, 26.0));
        let bldc_rect =
            Rect::from_min_size(Pos2::new(x_at(0.655), y_speed - 14.0), Vec2::new(w * 0.185, 44.0));

        let blue_fill = Color32::from_rgb(20, 52, 88);
        let blue_edge = Color32::from_rgb(75, 160, 240);
        let wire_col = Color32::from_rgb(95, 165, 235);
        let fb_col = Color32::from_rgb(235, 175, 70);
        let val_col = Color32::from_rgb(110, 215, 130);
        let wire = Stroke::new(1.6_f32, wire_col);
        let fb_wire = Stroke::new(1.6_f32, fb_col);

        // STEP IN SET POINT
        painter.text(
            Pos2::new(rect.left() + 12.0, y_mid - 14.0),
            egui::Align2::LEFT_CENTER,
            "STEP IN",
            FontId::monospace(10.0),
            Color32::from_rgb(130, 210, 255),
        );
        painter.text(
            Pos2::new(rect.left() + 12.0, y_mid + 12.0),
            egui::Align2::LEFT_CENTER,
            "SET POINT",
            FontId::monospace(10.0),
            Color32::from_rgb(130, 210, 255),
        );
        let in_start = Pos2::new(rect.left() + 84.0, y_mid);
        let in_end = Pos2::new(sum_in_center.x - 14.0, y_mid);
        painter.line_segment([in_start, in_end], wire);
        Self::draw_arrow(&painter, in_end, Vec2::new(1.0, 0.0), wire_col);
        painter.text(
            Pos2::new((in_start.x + in_end.x) * 0.5, y_mid - 10.0),
            egui::Align2::CENTER_CENTER,
            &format!("{:.0}", latest.step_in),
            FontId::monospace(10.0),
            val_col,
        );

        // Input sum -> +VE LIMIT -> K1
        Self::draw_sum_circle(&painter, sum_in_center, 14.0, "+", "-");
        let lim_end = Pos2::new(pos_lim_rect.left(), y_mid);
        painter.line_segment([Pos2::new(sum_in_center.x + 14.0, y_mid), lim_end], wire);
        Self::draw_arrow(&painter, lim_end, Vec2::new(1.0, 0.0), wire_col);

        painter.rect_filled(pos_lim_rect, Rounding::same(4.0), blue_fill);
        painter.rect_stroke(
            pos_lim_rect,
            Rounding::same(4.0),
            Stroke::new(1.5_f32, blue_edge),
        );
        painter.line_segment(
            [
                Pos2::new(pos_lim_rect.left() + 10.0, pos_lim_rect.bottom() - 9.0),
                Pos2::new(pos_lim_rect.center().x, pos_lim_rect.center().y),
            ],
            Stroke::new(1.6_f32, Color32::from_rgb(120, 220, 255)),
        );
        painter.line_segment(
            [
                Pos2::new(pos_lim_rect.center().x, pos_lim_rect.center().y),
                Pos2::new(pos_lim_rect.right() - 10.0, pos_lim_rect.center().y),
            ],
            Stroke::new(1.6_f32, Color32::from_rgb(120, 220, 255)),
        );
        painter.text(
            Pos2::new(pos_lim_rect.center().x, pos_lim_rect.bottom() + 10.0),
            egui::Align2::CENTER_CENTER,
            "+VE LIMIT",
            FontId::monospace(9.5),
            Color32::from_rgb(140, 200, 250),
        );

        let k1_end = Pos2::new(k1_rect.left(), y_mid);
        painter.line_segment([pos_lim_rect.right_center(), k1_end], wire);
        Self::draw_arrow(&painter, k1_end, Vec2::new(1.0, 0.0), wire_col);

        Self::draw_box(
            &painter,
            k1_rect,
            blue_fill,
            blue_edge,
            &format!("K1 = {}", self.k1),
            "FWD GAIN",
        );

        // Split into upper LAG (TP-A) and lower LEAD (TP-B)
        painter.line_segment([k1_rect.right_center(), Pos2::new(split_x, y_mid)], wire);
        painter.line_segment(
            [Pos2::new(split_x, y_upper), Pos2::new(split_x, y_lower + 26.0)],
            wire,
        );
        painter.circle_filled(Pos2::new(split_x, y_upper), 3.0, wire_col);
        painter.circle_filled(Pos2::new(split_x, y_lower), 3.0, wire_col);

        let lag_in = Pos2::new(lag_rect.left(), y_upper);
        painter.line_segment([Pos2::new(split_x, y_upper), lag_in], wire);
        Self::draw_arrow(&painter, lag_in, Vec2::new(1.0, 0.0), wire_col);

        let lead_lag_in = Pos2::new(lead_lag_rect.left(), y_lower);
        painter.line_segment([Pos2::new(split_x, y_lower), lead_lag_in], wire);
        Self::draw_arrow(&painter, lead_lag_in, Vec2::new(1.0, 0.0), wire_col);

        // Direct lead path below lower lag block into bottom (+) of lead sum circle
        let lead_bypass_y = y_lower + 26.0;
        painter.line_segment(
            [Pos2::new(split_x, lead_bypass_y), Pos2::new(sum_lead_center.x, lead_bypass_y)],
            wire,
        );
        let lead_sum_bot = Pos2::new(sum_lead_center.x, sum_lead_center.y + 12.0);
        painter.line_segment([Pos2::new(sum_lead_center.x, lead_bypass_y), lead_sum_bot], wire);
        Self::draw_arrow(&painter, lead_sum_bot, Vec2::new(0.0, -1.0), wire_col);

        Self::draw_box(
            &painter,
            lag_rect,
            blue_fill,
            blue_edge,
            "1 / (1 + s*T1)",
            &format!("LAG T1 = {}", self.t1_lag.max(2)),
        );
        Self::draw_box(
            &painter,
            lead_lag_rect,
            blue_fill,
            blue_edge,
            "1 / (1 + s*T2)",
            &format!("LEAD T2 = {}", self.t2_lead.max(2)),
        );

        Self::draw_sum_circle(&painter, sum_lead_center, 12.0, "-", "+");
        let lead_sum_left = Pos2::new(sum_lead_center.x - 12.0, y_lower);
        painter.line_segment([lead_lag_rect.right_center(), lead_sum_left], wire);
        Self::draw_arrow(&painter, lead_sum_left, Vec2::new(1.0, 0.0), wire_col);
        painter.text(
            Pos2::new((lead_lag_rect.right() + lead_sum_left.x) * 0.5, y_lower - 9.0),
            egui::Align2::CENTER_CENTER,
            &format!("{:.0}", latest.lead_out),
            FontId::monospace(9.5),
            val_col,
        );

        painter.text(
            Pos2::new(sum_lead_center.x, y_lower + 35.0),
            egui::Align2::CENTER_CENTER,
            "TP-B (Lead)",
            FontId::monospace(9.5),
            Color32::from_rgb(120, 210, 140),
        );

        // Separate TP-A (Lag) label (below wire) from live lag value (above wire)
        painter.text(
            Pos2::new((lag_rect.right() + sum_out_center.x) * 0.5, y_upper + 12.0),
            egui::Align2::CENTER_CENTER,
            "TP-A (Lag)",
            FontId::monospace(9.5),
            Color32::from_rgb(120, 210, 255),
        );
        painter.text(
            Pos2::new((lag_rect.right() + sum_out_center.x) * 0.5, y_upper - 10.0),
            egui::Align2::CENTER_CENTER,
            &format!("{:.0}", latest.lag_out),
            FontId::monospace(9.5),
            val_col,
        );

        // Parallel sum -> Plant -> OUTPUT
        Self::draw_sum_circle(&painter, sum_out_center, 13.0, "+", "+");
        let out_sum_top = Pos2::new(sum_out_center.x, sum_out_center.y - 13.0);
        painter.line_segment([lag_rect.right_center(), Pos2::new(sum_out_center.x, y_upper)], wire);
        painter.line_segment([Pos2::new(sum_out_center.x, y_upper), out_sum_top], wire);
        Self::draw_arrow(&painter, out_sum_top, Vec2::new(0.0, 1.0), wire_col);

        let out_sum_bot = Pos2::new(sum_out_center.x, sum_out_center.y + 13.0);
        painter.line_segment(
            [Pos2::new(sum_lead_center.x + 12.0, y_lower), Pos2::new(sum_out_center.x, y_lower)],
            wire,
        );
        painter.line_segment([Pos2::new(sum_out_center.x, y_lower), out_sum_bot], wire);
        Self::draw_arrow(&painter, out_sum_bot, Vec2::new(0.0, -1.0), wire_col);

        painter.text(
            Pos2::new(sum_out_center.x + 22.0, y_mid + 12.0),
            egui::Align2::CENTER_CENTER,
            "out3",
            FontId::monospace(9.5),
            Color32::from_rgb(190, 220, 250),
        );

        let plant_in = Pos2::new(plant_rect.left(), y_mid);
        painter.line_segment([Pos2::new(sum_out_center.x + 13.0, y_mid), plant_in], wire);
        Self::draw_arrow(&painter, plant_in, Vec2::new(1.0, 0.0), wire_col);

        Self::draw_box(
            &painter,
            plant_rect,
            blue_fill,
            blue_edge,
            &format!("{} / (1 + s*Tm)", self.km_plant.max(1)),
            &format!(
                "Tm = {} | Step {}/6",
                self.tm_plant.max(2),
                self.ctrl.active_step + 1
            ),
        );
        painter.text(
            Pos2::new(plant_rect.center().x, plant_rect.bottom() + 10.0),
            egui::Align2::CENTER_CENTER,
            "TP-C",
            FontId::monospace(9.5),
            Color32::from_rgb(245, 110, 110),
        );

        painter.line_segment([plant_rect.right_center(), out_tip], wire);
        Self::draw_arrow(&painter, out_tip, Vec2::new(1.0, 0.0), wire_col);
        painter.text(
            Pos2::new((plant_rect.right() + out_tip.x) * 0.5, y_mid - 10.0),
            egui::Align2::CENTER_CENTER,
            &format!("{:.0}", latest.main_output),
            FontId::monospace(10.0),
            Color32::from_rgb(245, 120, 120),
        );
        painter.text(
            Pos2::new(out_tip.x + 6.0, y_mid),
            egui::Align2::LEFT_CENTER,
            "OUTPUT",
            FontId::monospace(10.0),
            Color32::from_rgb(245, 120, 120),
        );

        // Clean feedback tap strictly to the right of plant_rect (no contact with Tm box)
        let tap_x = (plant_rect.right() + 26.0).min(out_tip.x - 16.0);
        painter.circle_filled(Pos2::new(tap_x, y_mid), 3.0, fb_col);
        painter.line_segment(
            [Pos2::new(tap_x, y_mid), Pos2::new(tap_x, bldc_rect.center().y)],
            fb_wire,
        );
        let bldc_right = Pos2::new(bldc_rect.right(), bldc_rect.center().y);
        painter.line_segment(
            [Pos2::new(tap_x, bldc_rect.center().y), bldc_right],
            fb_wire,
        );
        Self::draw_arrow(&painter, bldc_right, Vec2::new(-1.0, 0.0), fb_col);

        Self::draw_box(
            &painter,
            bldc_rect,
            Color32::from_rgb(38, 34, 22),
            Color32::from_rgb(215, 165, 65),
            &format!("360° BLDC ({:.0}°)", self.ctrl.elec_angle_deg),
            &format!(
                "I/D: {}",
                if self.enable_id {
                    "ENABLED"
                } else {
                    "SHUNTED"
                }
            ),
        );

        Self::draw_box(
            &painter,
            speed_rect,
            Color32::from_rgb(22, 44, 68),
            Color32::from_rgb(80, 165, 235),
            &format!("SPEED K3/K4 = {}/{}", self.k3, self.k4.max(1)),
            "",
        );
        Self::draw_box(
            &painter,
            torque_rect,
            Color32::from_rgb(22, 44, 68),
            Color32::from_rgb(80, 165, 235),
            &format!("TORQUE K2/K5 = {}/{}", self.k2, self.k5.max(1)),
            "",
        );

        // Route from BLDC left edge to SPEED and TORQUE blocks
        let fb_bus_x = bldc_rect.left() - 16.0;
        painter.line_segment(
            [
                Pos2::new(bldc_rect.left(), bldc_rect.center().y),
                Pos2::new(fb_bus_x, bldc_rect.center().y),
            ],
            fb_wire,
        );
        painter.line_segment(
            [Pos2::new(fb_bus_x, y_speed), Pos2::new(fb_bus_x, y_torque)],
            fb_wire,
        );

        let speed_right = Pos2::new(speed_rect.right(), y_speed);
        let torque_right = Pos2::new(torque_rect.right(), y_torque);
        painter.line_segment([Pos2::new(fb_bus_x, y_speed), speed_right], fb_wire);
        Self::draw_arrow(&painter, speed_right, Vec2::new(-1.0, 0.0), fb_col);
        painter.line_segment([Pos2::new(fb_bus_x, y_torque), torque_right], fb_wire);
        Self::draw_arrow(&painter, torque_right, Vec2::new(-1.0, 0.0), fb_col);

        // SPEED -> top (+) of fb_sum; TORQUE -> bottom (+) of fb_sum
        Self::draw_sum_circle(&painter, fb_sum_center, 12.0, "+", "+");
        let fb_sum_top = Pos2::new(fb_sum_center.x, fb_sum_center.y - 12.0);
        let fb_sum_bot = Pos2::new(fb_sum_center.x, fb_sum_center.y + 12.0);

        painter.line_segment(
            [speed_rect.left_center(), Pos2::new(fb_sum_center.x, y_speed)],
            fb_wire,
        );
        painter.line_segment([Pos2::new(fb_sum_center.x, y_speed), fb_sum_top], fb_wire);
        Self::draw_arrow(&painter, fb_sum_top, Vec2::new(0.0, 1.0), fb_col);

        painter.line_segment(
            [torque_rect.left_center(), Pos2::new(fb_sum_center.x, y_torque)],
            fb_wire,
        );
        painter.line_segment([Pos2::new(fb_sum_center.x, y_torque), fb_sum_bot], fb_wire);
        Self::draw_arrow(&painter, fb_sum_bot, Vec2::new(0.0, -1.0), fb_col);

        // fb_sum -> bottom (-) of main error sum circle
        let sum_in_bot = Pos2::new(sum_in_center.x, sum_in_center.y + 14.0);
        painter.line_segment([fb_sum_top, sum_in_bot], fb_wire);
        Self::draw_arrow(&painter, sum_in_bot, Vec2::new(0.0, -1.0), fb_col);
    }

    fn draw_fault_window(&mut self, ctx: &egui::Context) {
        if !self.show_fault_window {
            return;
        }
        egui::Window::new("Runtime Detector — Detected Bugs & Fault Log")
            .open(&mut self.show_fault_window)
            .resizable(true)
            .default_size([560.0, 300.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.button("Clear Fault Log").clicked() {
                        self.detected_bugs.clear();
                    }
                    if ui.button("Simulate Test Fault").clicked() {
                        let t = self.ctrl.sim_time_sec;
                        self.record_bug(format!(
                            "[DETECTOR] t={:.2}s type=RACE_CONDITION code=0xR001 detail=shared_pwm_isr_vs_task",
                            t
                        ));
                    }
                    ui.label(format!("Total recorded: {}", self.detected_bugs.len()));
                });
                ui.separator();
                if self.detected_bugs.is_empty() {
                    ui.label("No race conditions, pool leaks, hard faults, or kernel panics recorded.");
                } else {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        for (i, item) in self.detected_bugs.iter().enumerate() {
                            ui.monospace(format!("{:02}. {}", i + 1, item));
                        }
                    });
                }
            });
    }
}

impl eframe::App for NatskaBldcApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll_serial_lines();
        if !self.paused {
            self.push_sample();
        }
        ctx.request_repaint();

        egui::SidePanel::left("controls_panel")
            .min_width(275.0)
            .show(ctx, |ui| {
                ui.heading("British Industrial BLDC Control");
                ui.horizontal(|ui| {
                    ui.text_edit_singleline(&mut self.port_path);
                    if ui.button("Connect USB").clicked() {
                        self.start_serial_reader();
                    }
                });
                ui.label(
                    egui::RichText::new(&self.serial_status)
                        .size(11.0)
                        .color(Color32::from_rgb(150, 195, 235)),
                );

                ui.horizontal(|ui| {
                    if ui.button("Default Settings").clicked() {
                        self.apply_default_settings();
                    }
                    let pause_lbl = if self.paused { "Resume" } else { "Pause" };
                    if ui.button(pause_lbl).clicked() {
                        self.paused = !self.paused;
                    }
                });

                ui.radio_value(&mut self.hw_feedback, true, "1) Real-Time Feedback (Hardware)");
                ui.radio_value(&mut self.hw_feedback, false, "2) Simulated Feedback (No Motor)");
                ui.checkbox(&mut self.enable_id, "Enable I(T3) & D(T4) [Uncheck = Shunt]");
                ui.checkbox(&mut self.show_plot_1a, "Show Plot 1a (All PID Terms)");

                ui.separator();
                ui.add(egui::Slider::new(&mut self.egui_pot, 0..=1000).text("eGUI_POT"));
                ui.add(egui::Slider::new(&mut self.k1, 0..=100).text("K1 (Default = 10)"));
                ui.add(egui::Slider::new(&mut self.t1_lag, 2..=120).text("T1 (Lag)"));
                ui.add(egui::Slider::new(&mut self.t2_lead, 2..=120).text("T2 (Lead)"));
                ui.add(egui::Slider::new(&mut self.t3_int, 2..=150).text("T3 (Integrator)"));
                ui.add(egui::Slider::new(&mut self.t4_diff, 1..=60).text("T4 (Differentiator)"));
                ui.add(egui::Slider::new(&mut self.k2, 0..=10).text("K2"));
                ui.add(egui::Slider::new(&mut self.k3, 0..=10).text("K3"));
                ui.add(egui::Slider::new(&mut self.k4, 1..=50).text("K4"));
                ui.add(egui::Slider::new(&mut self.k5, 1..=50).text("K5"));
                ui.add(egui::Slider::new(&mut self.tm_plant, 2..=120).text("Tm (Plant)"));
                ui.add(egui::Slider::new(&mut self.km_plant, 1..=20).text("Km (Plant)"));
            });

        egui::CentralPanel::default().show(ctx, |ui| {
            // Top MIT License, Author Attribution & Flashing Runtime Detector Alarm Banner
            egui::Frame::group(ui.style())
                .fill(Color32::from_rgb(18, 26, 40))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(55, 85, 125)))
                .rounding(Rounding::same(5.0))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.strong("MIT License");
                        ui.label(format!("— Author: {}", AUTHOR_NAME));
                        ui.label(format!("| MN: {}", CONTACT_MN));
                        ui.label(format!("| UK: {}", CONTACT_UK));
                        ui.label(format!("| Email: {}", CONTACT_EMAIL));
                        ui.hyperlink_to("Wikipedia / Bio", WIKI_BIO_URL);

                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let has_bugs = !self.detected_bugs.is_empty();
                            if has_bugs {
                                ctx.request_repaint_after(Duration::from_millis(250));
                            }
                            let blink = ((ctx.input(|i| i.time) * 4.0) as i64) % 2 == 0;
                            let btn_fill = if !has_bugs {
                                Color32::from_rgb(28, 58, 42)
                            } else if blink {
                                Color32::from_rgb(215, 35, 35)
                            } else {
                                Color32::from_rgb(95, 16, 16)
                            };
                            let btn_text = if has_bugs {
                                format!("ALARM: {} BUG(S)", self.detected_bugs.len())
                            } else {
                                "DETECTOR: OK".to_string()
                            };
                            if ui
                                .add(
                                    egui::Button::new(
                                        egui::RichText::new(btn_text).color(Color32::WHITE).strong(),
                                    )
                                    .fill(btn_fill),
                                )
                                .clicked()
                            {
                                self.show_fault_window = true;
                            }
                        });
                    });
                    ui.add_space(2.0);
                    ui.label(
                        egui::RichText::new(
                            "Note: This preview is incomplete, but the real-time control loop C code is available in stm32/, and a full version is available upon request or contract.",
                        )
                        .size(11.5)
                        .color(Color32::from_rgb(190, 215, 240)),
                    );
                });

            ui.add_space(6.0);
            self.draw_block_diagram(ui);
            ui.add_space(8.0);

            let raw_in: Vec<[f64; 2]> = self.history.iter().map(|s| [s.t_sec, s.step_in]).collect();
            let raw_out: Vec<[f64; 2]> = self
                .history
                .iter()
                .map(|s| [s.t_sec, s.main_output])
                .collect();
            let raw_in_1a = raw_in.clone();
            let raw_out_1a = raw_out.clone();

            ui.strong("Plot 1 — Closed-Loop Setpoint vs. Plant Output (TP-C)");
            Plot::new("plot_1")
                .height(125.0)
                .legend(Legend::default())
                .show(ui, |p| {
                    p.line(Line::new(PlotPoints::from(raw_in)).name("step_in"));
                    p.line(Line::new(PlotPoints::from(raw_out)).name("main_output"));
                });

            if self.show_plot_1a {
                ui.add_space(4.0);
                ui.strong(
                    "Plot 1a — Parallel Lag (TP-A), Lead (TP-B), Integrator & Differentiator",
                );
                let raw_lag: Vec<[f64; 2]> =
                    self.history.iter().map(|s| [s.t_sec, s.lag_out]).collect();
                let raw_lead: Vec<[f64; 2]> =
                    self.history.iter().map(|s| [s.t_sec, s.lead_out]).collect();
                let raw_int: Vec<[f64; 2]> =
                    self.history.iter().map(|s| [s.t_sec, s.int_out]).collect();
                let raw_diff: Vec<[f64; 2]> =
                    self.history.iter().map(|s| [s.t_sec, s.diff_out]).collect();

                Plot::new("plot_1a")
                    .height(125.0)
                    .legend(Legend::default())
                    .show(ui, |p| {
                        p.line(Line::new(PlotPoints::from(raw_in_1a)).name("step_in"));
                        p.line(Line::new(PlotPoints::from(raw_lag)).name("lag"));
                        p.line(Line::new(PlotPoints::from(raw_lead)).name("lead"));
                        p.line(Line::new(PlotPoints::from(raw_int)).name("integrator"));
                        p.line(Line::new(PlotPoints::from(raw_diff)).name("differentiator"));
                        p.line(Line::new(PlotPoints::from(raw_out_1a)).name("output"));
                    });
            }

            ui.add_space(4.0);
            ui.strong("Plot 2 — Wide 360° 6-Step Commutation Cycle (6 × 60° Steps) & PWM");
            let pts_pwm: PlotPoints = self
                .history
                .iter()
                .map(|s| [s.t_sec, 8.6 + (s.pwm / 1000.0) * 1.2])
                .collect();

            Plot::new("plot_2")
                .height(145.0)
                .legend(Legend::default())
                .show(ui, |p| {
                    p.line(Line::new(pts_pwm).name("PWM (Top Lane)"));
                    for ch in 0..6u8 {
                        let pts_ch: PlotPoints = self
                            .history
                            .iter()
                            .map(|s| {
                                let bit = if (s.gate_mask_6ch & (1 << ch)) != 0 {
                                    1.0
                                } else {
                                    0.0
                                };
                                [s.t_sec, bit + (ch as f64) * 1.4]
                            })
                            .collect();
                        p.line(Line::new(pts_ch).name(GATE_LABELS[ch as usize]));
                    }
                });
        });

        self.draw_fault_window(ctx);
    }
}

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(
                "Natska BLDC — Runtime Detector & British Industrial C Real-Time Multitasking Scheduler",
            )
            .with_maximized(true),
        ..Default::default()
    };

    eframe::run_native(
        "Natska BLDC — Runtime Detector & British Industrial C Real-Time Multitasking Scheduler",
        options,
        Box::new(|_cc| Ok(Box::new(NatskaBldcApp::default()))),
    )
}