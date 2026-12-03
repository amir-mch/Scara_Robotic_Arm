import math
from collections import deque
from PyQt5.QtWidgets import QWidget, QProgressBar
from PyQt5.QtCore import (
    QObject, QVariantAnimation, QAbstractAnimation, QEasingCurve,
    QPointF, QRectF, Qt, pyqtSignal
)
from PyQt5.QtGui import QColor, QPainter, QPen, QBrush, QRadialGradient, QFont


class StatusPulsator(QObject):
    def __init__(self, target_widget, base_color_hex="#10b981"):
        super().__init__()
        self.target = target_widget
        self.base_color = QColor(base_color_hex)
        self.animation = QVariantAnimation(self)
        self.animation.setStartValue(0.2)
        self.animation.setEndValue(1.0)
        self.animation.setDuration(1000)
        self.animation.setDirection(QAbstractAnimation.Forward)
        self.animation.setLoopCount(-1)
        self.animation.currentLoopChanged.connect(self._toggle_direction)
        self.animation.valueChanged.connect(self._apply_style)
        self.active = False

    def _toggle_direction(self, loop):
        if self.animation.direction() == QAbstractAnimation.Forward:
            self.animation.setDirection(QAbstractAnimation.Backward)
        else:
            self.animation.setDirection(QAbstractAnimation.Forward)

    def _apply_style(self, value):
        if not self.active:
            return
        color_str = f"rgba({self.base_color.red()}, {self.base_color.green()}, {self.base_color.blue()}, {value:.2f})"
        border_color_str = f"rgba({self.base_color.red()}, {self.base_color.green()}, {self.base_color.blue()}, 0.8)"
        self.target.setStyleSheet(f"""
            QLabel {{
                background-color: qradialgradient(cx:0.5, cy:0.5, radius:0.5, fx:0.5, fy:0.5, 
                    stop:0 {color_str}, stop:0.8 {color_str}, stop:1 rgba(0,0,0,0));
                border: 2px solid {border_color_str};
                border-radius: 8px;
            }}
        """)

    def start(self, color_hex=None):
        new_color = QColor(color_hex) if color_hex else self.base_color
        if (
            self.active
            and new_color == self.base_color
            and self.animation.state() == QAbstractAnimation.Running
        ):
            return
        self.base_color = new_color
        self.active = True
        if self.animation.state() != QAbstractAnimation.Running:
            self.animation.start()

    def stop(self):
        self.active = False
        self.animation.stop()
        self.target.setStyleSheet(
            "QLabel { background-color: #3f3f46; border: 2px solid #52525b; border-radius: 8px; }"
        )


class AnimatedProgressBar(QProgressBar):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._last_target = None
        self.anim = QVariantAnimation(self)
        self.anim.setDuration(200)
        self.anim.setEasingCurve(QEasingCurve.OutQuad)
        self.anim.valueChanged.connect(self._setValueDirect)

    def _setValueDirect(self, val):
        super().setValue(int(val))

    def animateTo(self, target_value):
        clamped = int(max(self.minimum(), min(self.maximum(), round(target_value))))
        if clamped == self._last_target:
            return
        self._last_target = clamped
        self.anim.stop()
        self.anim.setStartValue(self.value())
        self.anim.setEndValue(clamped)
        self.anim.start()


class ScaraVisualizerWidget(QWidget):
    target_clicked = pyqtSignal(float, float)
    hover_coords = pyqtSignal(float, float, bool)

    Z_GAUGE_STRIP_W = 58
    Z_MAX_MM = 265.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.theta1 = 0.0
        self.theta2 = 0.0
        self.target_theta1 = 0.0
        self.target_theta2 = 0.0

        self.height_z = 0.0
        self.target_z = 0.0
        self.curr_height_z = 0.0

        self.L1 = 200.0
        self.L2 = 150.0
        self.off1 = 0.0
        self.off2 = 0.0

        # Smooth tracking positions
        self.curr_theta1 = 0.0
        self.curr_theta2 = 0.0

        # End effector path history & recorded trajectory overlay
        self.trail = deque(maxlen=120)
        self.recorded_points_xy = []
        self.target_pt = None  # (x, y) target coordinate in mm
        self._hover_world = None  # (x_mm, y_mm, reachable)

        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)

        # Animation timer (60 FPS redraw / smooth interpolation)
        self.startTimer(16)

    def _compute_transform(self):
        w = max(1, self.width() - self.Z_GAUGE_STRIP_W)
        h = max(1, self.height())
        cx, cy = w / 2.0, h / 2.0
        max_reach = max(100.0, self.L1 + self.L2)
        scale = (min(w, h) / 2.0 * 0.85) / max_reach
        return cx, cy, scale, w, h

    def _screen_to_world(self, px, py):
        cx, cy, scale, _, _ = self._compute_transform()
        x_mm = (px - cx) / scale
        y_mm = (cy - py) / scale
        return x_mm, y_mm

    def mouseMoveEvent(self, event):
        canvas_w = max(1, self.width() - self.Z_GAUGE_STRIP_W)
        if event.x() > canvas_w:
            self._hover_world = None
        else:
            x_mm, y_mm = self._screen_to_world(event.x(), event.y())
            d = math.hypot(x_mm, y_mm)
            reachable = abs(self.L1 - self.L2) <= d <= (self.L1 + self.L2)
            self._hover_world = (x_mm, y_mm, reachable)
            self.hover_coords.emit(x_mm, y_mm, reachable)
        super().mouseMoveEvent(event)

    def leaveEvent(self, event):
        self._hover_world = None
        super().leaveEvent(event)

    def mousePressEvent(self, event):
        canvas_w = max(1, self.width() - self.Z_GAUGE_STRIP_W)
        if event.button() == Qt.LeftButton and event.x() <= canvas_w:
            x_mm, y_mm = self._screen_to_world(event.x(), event.y())
            self.target_clicked.emit(x_mm, y_mm)
        super().mousePressEvent(event)

    def timerEvent(self, event):
        alpha = 0.15
        self.curr_theta1 += alpha * (self.theta1 - self.curr_theta1)
        self.curr_theta2 += alpha * (self.theta2 - self.curr_theta2)
        self.curr_height_z += alpha * (self.height_z - self.curr_height_z)

        th1_r = math.radians(self.curr_theta1 + self.off1)
        th2_r = math.radians(self.curr_theta2 + self.off2)
        x = self.L1 * math.cos(th1_r) + self.L2 * math.cos(th1_r + th2_r)
        y = self.L1 * math.sin(th1_r) + self.L2 * math.sin(th1_r + th2_r)

        pt = QPointF(x, y)
        if not self.trail or (self.trail[-1] - pt).manhattanLength() > 1.0:
            self.trail.append(pt)

        self.update()

    def set_joint_angles(self, t1, t2):
        self.theta1 = t1
        self.theta2 = t2

    def set_target_angles(self, t1, t2):
        self.target_theta1 = t1
        self.target_theta2 = t2

    def set_height(self, curr_z, target_z=0.0):
        self.height_z = curr_z
        self.target_z = target_z

    def set_geometry(self, l1, l2, off1, off2):
        self.L1 = l1
        self.L2 = l2
        self.off1 = off1
        self.off2 = off2

    def set_target_cartesian(self, x, y):
        self.target_pt = (x, y)

    def set_recorded_path(self, points_xy):
        self.recorded_points_xy = list(points_xy)

    def clear_trail(self):
        self.trail.clear()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        painter.fillRect(self.rect(), QColor("#1e1e2e"))

        cx, cy, scale, canvas_w, h = self._compute_transform()
        max_reach = self.L1 + self.L2
        min_reach = abs(self.L1 - self.L2)

        # Clip 2D planar scene to left of Z gauge strip
        painter.save()
        painter.setClipRect(0, 0, canvas_w, h)

        # 1. Grid lines (50 mm)
        painter.setPen(QPen(QColor("#313244"), 1, Qt.DashLine))
        grid_interval = 50.0
        max_grid_count = int(max_reach / grid_interval) + 1
        for i in range(-max_grid_count, max_grid_count + 1):
            offset = i * grid_interval * scale
            painter.drawLine(int(cx + offset), 0, int(cx + offset), h)
            painter.drawLine(0, int(cy + offset), canvas_w, int(cy + offset))

        # Coordinate axes + labels
        painter.setPen(QPen(QColor("#45475a"), 1.5, Qt.SolidLine))
        painter.drawLine(int(cx), 0, int(cx), h)
        painter.drawLine(0, int(cy), canvas_w, int(cy))
        painter.setFont(QFont("Consolas", 8))
        painter.setPen(QColor("#6c7086"))
        painter.drawText(canvas_w - 22, int(cy) - 6, "+X")
        painter.drawText(int(cx) + 6, 14, "+Y")

        # 1b. Workspace boundary rings (outer max reach + inner dead zone)
        painter.setPen(QPen(QColor(137, 180, 250, 75), 1.5, Qt.DashDotLine))
        painter.setBrush(Qt.NoBrush)
        r_max = max_reach * scale
        painter.drawEllipse(QPointF(cx, cy), r_max, r_max)
        if min_reach > 1.0:
            painter.setPen(QPen(QColor(243, 139, 168, 75), 1.2, Qt.DashDotLine))
            r_min = min_reach * scale
            painter.drawEllipse(QPointF(cx, cy), r_min, r_min)

        # 2. Recorded trajectory overlay (if any)
        if len(self.recorded_points_xy) > 1:
            painter.setPen(QPen(QColor(249, 226, 175, 140), 2, Qt.DotLine, Qt.RoundCap))
            for i in range(len(self.recorded_points_xy) - 1):
                x1, y1 = self.recorded_points_xy[i]
                x2, y2 = self.recorded_points_xy[i + 1]
                painter.drawLine(
                    QPointF(cx + x1 * scale, cy - y1 * scale),
                    QPointF(cx + x2 * scale, cy - y2 * scale),
                )

        # 2b. Live faded trail
        if len(self.trail) > 1:
            for i in range(len(self.trail) - 1):
                p1 = self.trail[i]
                p2 = self.trail[i + 1]
                opacity = int((i / len(self.trail)) * 255)
                trail_color = QColor("#89b4fa")
                trail_color.setAlpha(opacity)
                painter.setPen(QPen(trail_color, 2, Qt.SolidLine, Qt.RoundCap))
                painter.drawLine(
                    QPointF(cx + p1.x() * scale, cy - p1.y() * scale),
                    QPointF(cx + p2.x() * scale, cy - p2.y() * scale),
                )

        # 3. Ghost target arm (when target differs from current)
        if (
            abs(self.target_theta1 - self.curr_theta1) > 0.5
            or abs(self.target_theta2 - self.curr_theta2) > 0.5
        ):
            gt1_r = math.radians(self.target_theta1 + self.off1)
            gt2_r = math.radians(self.target_theta2 + self.off2)
            gj1_x = self.L1 * math.cos(gt1_r)
            gj1_y = self.L1 * math.sin(gt1_r)
            gj2_x = gj1_x + self.L2 * math.cos(gt1_r + gt2_r)
            gj2_y = gj1_y + self.L2 * math.sin(gt1_r + gt2_r)
            s_base = QPointF(cx, cy)
            s_gj1 = QPointF(cx + gj1_x * scale, cy - gj1_y * scale)
            s_gj2 = QPointF(cx + gj2_x * scale, cy - gj2_y * scale)
            painter.setPen(QPen(QColor(203, 166, 247, 75), 5, Qt.DashLine, Qt.RoundCap))
            painter.drawLine(s_base, s_gj1)
            painter.setPen(QPen(QColor(166, 227, 161, 75), 4, Qt.DashLine, Qt.RoundCap))
            painter.drawLine(s_gj1, s_gj2)

        # 3b. Target crosshair
        if self.target_pt:
            tx, ty = self.target_pt
            ts_x = cx + tx * scale
            ts_y = cy - ty * scale
            painter.setPen(QPen(QColor("#f38ba8"), 1.5, Qt.SolidLine))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(QPointF(ts_x, ts_y), 6, 6)
            painter.drawLine(int(ts_x - 10), int(ts_y), int(ts_x + 10), int(ts_y))
            painter.drawLine(int(ts_x), int(ts_y - 10), int(ts_x), int(ts_y + 10))

        # 4. Current arm geometry
        t1_r = math.radians(self.curr_theta1 + self.off1)
        t2_r = math.radians(self.curr_theta2 + self.off2)
        j1_x = self.L1 * math.cos(t1_r)
        j1_y = self.L1 * math.sin(t1_r)
        j2_x = j1_x + self.L2 * math.cos(t1_r + t2_r)
        j2_y = j1_y + self.L2 * math.sin(t1_r + t2_r)

        s_base = QPointF(cx, cy)
        s_j1 = QPointF(cx + j1_x * scale, cy - j1_y * scale)
        s_j2 = QPointF(cx + j2_x * scale, cy - j2_y * scale)

        # 5. Links
        painter.setPen(QPen(QColor("#cba6f7"), 8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawLine(s_base, s_j1)
        painter.setPen(QPen(QColor("#a6e3a1"), 6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawLine(s_j1, s_j2)

        # 6. Joints
        painter.setPen(QPen(QColor("#f9e2af"), 2))
        painter.setBrush(QBrush(QColor("#313244")))
        painter.drawEllipse(s_base, 12, 12)
        painter.drawEllipse(s_base, 4, 4)

        painter.setPen(QPen(QColor("#fab387"), 2))
        painter.setBrush(QBrush(QColor("#1e1e2e")))
        painter.drawEllipse(s_j1, 8, 8)

        painter.setPen(QPen(QColor("#89dceb"), 2))
        painter.setBrush(QBrush(QColor("#89dceb")))
        painter.drawEllipse(s_j2, 6, 6)

        glow_grad = QRadialGradient(s_j2, 18)
        glow_grad.setColorAt(0, QColor(137, 220, 235, 120))
        glow_grad.setColorAt(1, QColor(137, 220, 235, 0))
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(glow_grad))
        painter.drawEllipse(s_j2, 18, 18)

        # 7. Cursor HUD
        painter.setFont(QFont("Consolas", 9))
        if self._hover_world is not None:
            hx, hy, reach = self._hover_world
            hud_color = QColor("#a6e3a1") if reach else QColor("#f38ba8")
            status_txt = "Reachable" if reach else "Out of reach"
            painter.setPen(hud_color)
            painter.drawText(10, h - 10, f"Click to target: X={hx:.1f} Y={hy:.1f} mm ({status_txt})")
        else:
            painter.setPen(QColor("#7f849c"))
            painter.drawText(
                10, h - 10,
                f"Workspace: R=[{min_reach:.0f}..{max_reach:.0f}] mm  |  Click canvas to set IK target"
            )
        painter.restore()

        # 8. Vertical Z-Height Side Gauge (right strip)
        strip_x = canvas_w
        painter.fillRect(strip_x, 0, self.Z_GAUGE_STRIP_W, h, QColor("#181825"))
        painter.setPen(QPen(QColor("#313244"), 1))
        painter.drawLine(strip_x, 0, strip_x, h)

        painter.setFont(QFont("Consolas", 8, QFont.Bold))
        painter.setPen(QColor("#fab387"))
        painter.drawText(QRectF(strip_x, 6, self.Z_GAUGE_STRIP_W, 18), Qt.AlignCenter, "Z (mm)")

        bar_w = 18
        bar_x = strip_x + (self.Z_GAUGE_STRIP_W - bar_w) / 2.0
        bar_top = 28.0
        bar_bottom = max(bar_top + 20.0, h - 28.0)
        bar_h = bar_bottom - bar_top

        painter.setPen(QPen(QColor("#45475a"), 1))
        painter.setBrush(QBrush(QColor("#11111b")))
        painter.drawRoundedRect(QRectF(bar_x, bar_top, bar_w, bar_h), 5, 5)

        z_frac = max(0.0, min(1.0, self.curr_height_z / self.Z_MAX_MM))
        fill_h = bar_h * z_frac
        if fill_h > 1.0:
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(QColor("#fab387")))
            painter.drawRoundedRect(
                QRectF(bar_x + 2, bar_bottom - fill_h, bar_w - 4, fill_h), 3, 3
            )

        # Target Z marker
        tz_frac = max(0.0, min(1.0, self.target_z / self.Z_MAX_MM))
        tz_y = bar_bottom - bar_h * tz_frac
        painter.setPen(QPen(QColor("#f38ba8"), 2))
        painter.drawLine(int(bar_x - 3), int(tz_y), int(bar_x + bar_w + 3), int(tz_y))

        painter.setFont(QFont("Consolas", 8, QFont.Bold))
        painter.setPen(QColor("#cdd6f4"))
        painter.drawText(
            QRectF(strip_x, h - 22, self.Z_GAUGE_STRIP_W, 18),
            Qt.AlignCenter,
            f"{self.curr_height_z:.1f}",
        )
