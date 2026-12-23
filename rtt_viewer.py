"""Lightweight VOFA+-style GUI for viewing SEGGER RTT streams (text or JustFloat binary) via pyOCD."""

from collections import deque
import math
import os
import re
import struct
import sys
import time
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Qt5Agg")
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

KV_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)\s*[:=]\s*([-+]?\d+(?:\.\d+)?)")
CSV_NUM_RE = re.compile(r"^[-+]?\d+(?:\.\d+)?$")
JUSTFLOAT_TAIL = b"\x00\x00\x80\x7f"
JUSTFLOAT_NAMES = ("Iu", "Iv", "Iw", "target", "vel")

PALETTE = [
    "#ff5c5c",  # red
    "#3ddc84",  # green
    "#4ea8ff",  # blue
    "#f7b731",  # amber
    "#c56cf0",  # purple
    "#18dcff",  # cyan
    "#ff9f43",  # orange
    "#e84393",  # pink
]

DARK_QSS = """
QMainWindow, QWidget { background: #16181d; color: #e2e6ef; font-family: "Microsoft YaHei", "Segoe UI"; font-size: 13px; }
QFrame#bar, QFrame#panel { background: #1e222a; border: 1px solid #2c323f; border-radius: 6px; }
QLineEdit, QSpinBox { background: #121419; border: 1px solid #323948; border-radius: 4px; padding: 4px 7px; color: #eef2fa; }
QPushButton { background: #2a3140; border: 1px solid #3c4558; border-radius: 5px; padding: 5px 12px; color: #eef2fa; font-weight: 600; }
QPushButton:hover { background: #353e52; }
QPushButton#connectBtn { background: #1f7a4c; border-color: #299e63; }
QPushButton#connectBtn:hover { background: #26935c; }
QPushButton#disconnectBtn { background: #a83232; border-color: #cf4444; }
QPushButton#disconnectBtn:hover { background: #c23b3b; }
QPlainTextEdit { background: #101216; border: 1px solid #2c323f; border-radius: 6px; color: #b9c4d6; font-family: Consolas, "Courier New", monospace; font-size: 12px; }
QScrollArea { border: none; background: transparent; }
QCheckBox { spacing: 4px; }
"""


def parse_rtt_line(line: str) -> Dict[str, float]:
    """Parse key:value pairs or FireWater CSV into {channel: float}."""
    text = line.strip()
    if not text or text.startswith("cs_init"):
        return {}

    matches = KV_RE.findall(text)
    if matches:
        return {k: float(v) for k, v in matches}

    parts = [p.strip() for p in text.split(",")]
    if len(parts) >= 1 and all(CSV_NUM_RE.match(p) for p in parts):
        return {f"ch{i}": float(p) for i, p in enumerate(parts)}

    return {}


def default_plot_assignment(name: str) -> Tuple[bool, bool]:
    """Return (show_on_plot1, show_on_plot2) so mixed-scale FOC channels stay readable."""
    low = name.lower()
    if low in ("w", "v") or low.startswith("raw"):
        return (False, False)  # Large 0..4095 ADC counts stay in numeric readout unless checked.
    if any(tok in low for tok in ("angle", "deg", "rad", "vel", "rpm", "pos", "target")):
        return (False, True)
    return (True, False)


class StreamDecoder:
    """Auto-detecting RTT decoder supporting VOFA+ JustFloat binary frames and text lines."""

    def __init__(self, names: Tuple[str, ...] = JUSTFLOAT_NAMES):
        self._names = names
        self._buf = bytearray()
        self._binary_mode = False
        self._synced = False

    def _unpack_frame(self, payload: bytes) -> Optional[Dict[str, float]]:
        n = len(payload)
        if n == 0 or n % 4 != 0 or n > 64:
            return None
        count = n // 4
        vals = struct.unpack(f"<{count}f", payload)
        if any(not math.isfinite(v) for v in vals):
            return None
        return {
            (self._names[i] if i < len(self._names) else f"ch{i}"): vals[i]
            for i in range(count)
        }

    def feed(self, data: bytes) -> Tuple[List[Dict[str, float]], List[str]]:
        """Consume raw RTT bytes and return (parsed_samples, log_lines)."""
        self._buf.extend(data)
        samples: List[Dict[str, float]] = []
        logs: List[str] = []

        if not self._binary_mode and JUSTFLOAT_TAIL in self._buf:
            self._binary_mode = True

        if self._binary_mode:
            while True:
                idx = self._buf.find(JUSTFLOAT_TAIL)
                if idx < 0:
                    if len(self._buf) > 4096:
                        del self._buf[:-64]
                    break
                payload = bytes(self._buf[:idx])
                del self._buf[: idx + len(JUSTFLOAT_TAIL)]

                if not self._synced:
                    self._synced = True
                    # First chunk before initial tail may include a startup text banner or a mid-stream fragment.
                    if b"\n" in payload:
                        nl = payload.rfind(b"\n")
                        prefix = payload[:nl].decode("utf-8", errors="replace").replace("\r", "")
                        for ln in prefix.split("\n"):
                            if ln.strip():
                                logs.append(ln.strip())
                        payload = payload[nl + 1 :]
                    if len(payload) != len(self._names) * 4:
                        continue

                sample = self._unpack_frame(payload)
                if sample is not None:
                    samples.append(sample)
        else:
            if b"\n" in self._buf:
                nl = self._buf.rfind(b"\n")
                chunk = bytes(self._buf[: nl + 1])
                del self._buf[: nl + 1]
                text = chunk.decode("utf-8", errors="replace").replace("\r\n", "\n").replace("\r", "\n")
                for ln in text.split("\n"):
                    ln = ln.strip()
                    if not ln:
                        continue
                    logs.append(ln)
                    parsed = parse_rtt_line(ln)
                    if parsed:
                        samples.append(parsed)

        return samples, logs


class RTTWorker(QThread):
    """Background pyOCD RTT reader that keeps CMSIS-DAP I/O off the Qt UI thread."""

    data_received = pyqtSignal(list, list)  # (samples, log_lines)
    status_changed = pyqtSignal(str, bool)  # (message, is_connected)
    error_occurred = pyqtSignal(str)

    def __init__(self, target: str, address: int, size: int, parent=None):
        super().__init__(parent)
        self._target = target
        self._address = address
        self._size = size
        self._running = True

    def stop(self) -> None:
        self._running = False

    def run(self) -> None:
        from pyocd.core.helpers import ConnectHelper
        from pyocd.debug.rtt import RTTControlBlock

        session = None
        decoder = StreamDecoder()
        had_error = False
        try:
            self.status_changed.emit("正在连接 CMSIS-DAP...", False)
            session = ConnectHelper.session_with_chosen_probe(
                target_override=self._target,
                connect_mode="attach",
                blocking=False,
                return_first=True,
                auto_open=True,  # Must be True so `with session:` calls session.open() and discovers cores.
            )
            if session is None:
                had_error = True
                self.error_occurred.emit("未检测到 CMSIS-DAP，请检查接线或先退出 Keil Debug。")
                return

            with session:
                target = session.board.target
                cb = RTTControlBlock.from_target(target, address=self._address, size=self._size)
                cb.start()
                if not cb.up_channels:
                    had_error = True
                    self.error_occurred.emit("未找到 RTT 上行通道。")
                    return

                up_chan = cb.up_channels[0]
                target.resume()
                self.status_changed.emit(f"已连接 ({self._target})", True)

                while self._running:
                    data = up_chan.read()
                    if data:
                        samples, logs = decoder.feed(data)
                        if samples or logs:
                            self.data_received.emit(samples, logs)
                    else:
                        self.msleep(2)
        except Exception as exc:
            if self._running:
                had_error = True
                self.error_occurred.emit(f"连接/读取异常: {exc}")
        finally:
            if not had_error:
                self.status_changed.emit("已断开", False)


class ChannelRow(QFrame):
    """One channel card in the right panel: color dot, name, live value, Plot1/Plot2 toggles."""

    toggled = pyqtSignal()

    def __init__(self, name: str, color: str, show1: bool, show2: bool, parent=None):
        super().__init__(parent)
        self.setStyleSheet("QFrame { background: #171a21; border: 1px solid #2a303d; border-radius: 5px; }")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(4)

        top = QHBoxLayout()
        dot = QLabel("●")
        dot.setStyleSheet(f"color: {color}; border: none; font-size: 14px;")
        lbl = QLabel(name)
        lbl.setStyleSheet("font-weight: 700; border: none;")
        self.val_lbl = QLabel("--")
        self.val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.val_lbl.setFont(QFont("Consolas", 13, QFont.Bold))
        self.val_lbl.setStyleSheet(f"color: {color}; border: none;")
        top.addWidget(dot)
        top.addWidget(lbl)
        top.addStretch(1)
        top.addWidget(self.val_lbl)

        bottom = QHBoxLayout()
        self.cb1 = QCheckBox("图1")
        self.cb2 = QCheckBox("图2")
        self.cb1.setChecked(show1)
        self.cb2.setChecked(show2)
        self.cb1.stateChanged.connect(lambda _: self.toggled.emit())
        self.cb2.stateChanged.connect(lambda _: self.toggled.emit())
        bottom.addWidget(self.cb1)
        bottom.addWidget(self.cb2)
        bottom.addStretch(1)

        layout.addLayout(top)
        layout.addLayout(bottom)

    def set_value(self, value: float) -> None:
        self.val_lbl.setText(f"{value:.3f}" if abs(value) < 100 else f"{value:.2f}")


class RTTViewerWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("pyOCD RTT Viewer (FOC · JustFloat / Text)")
        self.resize(1180, 760)
        self.setStyleSheet(DARK_QSS)

        self._worker: Optional[RTTWorker] = None
        self._paused = False
        self._dirty = False
        self._t0 = time.monotonic()
        self._last_batch_t: Optional[float] = None
        self._rate_win: deque = deque()  # (monotonic_time, count) over last ~1 s
        self._max_pts = 300

        self._channels: Dict[str, dict] = {}
        self._build_ui()

        self._timer = QTimer(self)
        self._timer.setInterval(50)  # 20 FPS UI refresh cap
        self._timer.timeout.connect(self._refresh_plots)
        self._timer.start()

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(8)

        # --- Top toolbar ---
        bar = QFrame(objectName="bar")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(10, 7, 10, 7)
        bl.setSpacing(8)

        self.target_edit = QLineEdit("cortex_m")
        self.target_edit.setFixedWidth(95)
        self.addr_edit = QLineEdit("0x20000000")
        self.addr_edit.setFixedWidth(100)
        self.size_edit = QLineEdit("0x5000")
        self.size_edit.setFixedWidth(78)

        self.pts_spin = QSpinBox()
        self.pts_spin.setRange(50, 5000)
        self.pts_spin.setSingleStep(50)
        self.pts_spin.setValue(self._max_pts)
        self.pts_spin.valueChanged.connect(self._on_max_pts_changed)

        self.conn_btn = QPushButton("连接")
        self.conn_btn.setObjectName("connectBtn")
        self.conn_btn.clicked.connect(self._toggle_connect)

        self.pause_btn = QPushButton("暂停")
        self.pause_btn.clicked.connect(self._toggle_pause)

        clear_btn = QPushButton("清空")
        clear_btn.clicked.connect(self._clear_all)

        self.status_lbl = QLabel("未连接")
        self.status_lbl.setStyleSheet("color: #9aa5b8; font-weight: 600;")

        for text, widget in [
            ("目标:", self.target_edit),
            ("RAM地址:", self.addr_edit),
            ("大小:", self.size_edit),
            ("点数:", self.pts_spin),
        ]:
            bl.addWidget(QLabel(text))
            bl.addWidget(widget)
        bl.addWidget(self.conn_btn)
        bl.addWidget(self.pause_btn)
        bl.addWidget(clear_btn)
        bl.addStretch(1)
        bl.addWidget(self.status_lbl)
        outer.addWidget(bar)

        # --- Main splitter: left (plots + log) | right (channel cards) ---
        hsplit = QSplitter(Qt.Horizontal)

        vsplit = QSplitter(Qt.Vertical)
        self.fig = Figure(facecolor="#16181d")
        self.ax1 = self.fig.add_subplot(2, 1, 1)
        self.ax2 = self.fig.add_subplot(2, 1, 2, sharex=self.ax1)
        self._style_axes(self.ax1, "图 1 · 电流 / 主通道")
        self._style_axes(self.ax2, "图 2 · 转速 / 辅助通道")
        self.ax2.set_xlabel("时间 (s)", color="#9aa5b8")
        self.fig.tight_layout(pad=1.6)

        self.canvas = FigureCanvas(self.fig)
        vsplit.addWidget(self.canvas)

        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumBlockCount(500)
        self.log_box.setPlaceholderText("文本日志与连接状态将显示在这里（JustFloat 二进制模式不刷屏日志）...")
        vsplit.addWidget(self.log_box)
        vsplit.setSizes([540, 130])
        hsplit.addWidget(vsplit)

        right_panel = QFrame(objectName="panel")
        rl = QVBoxLayout(right_panel)
        rl.setContentsMargins(8, 8, 8, 8)
        rl.setSpacing(6)
        hdr = QLabel("实时通道（勾选切换显示）")
        hdr.setStyleSheet("font-weight: 700; color: #cfd6e6; border: none;")
        rl.addWidget(hdr)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        self.ch_container = QWidget()
        self.ch_layout = QVBoxLayout(self.ch_container)
        self.ch_layout.setContentsMargins(0, 0, 0, 0)
        self.ch_layout.setSpacing(6)
        self.ch_layout.addStretch(1)
        scroll.setWidget(self.ch_container)
        rl.addWidget(scroll)

        hsplit.addWidget(right_panel)
        hsplit.setSizes([900, 260])
        outer.addWidget(hsplit, 1)

    @staticmethod
    def _style_axes(ax, title: str) -> None:
        ax.set_facecolor("#111318")
        ax.set_title(title, color="#cfd6e6", fontsize=10, loc="left", pad=6)
        ax.grid(True, color="#262c38", linestyle="--", linewidth=0.7)
        ax.tick_params(colors="#9aa5b8", labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#2e3545")

    def _toggle_connect(self) -> None:
        if self._worker and self._worker.isRunning():
            self._disconnect()
            return

        try:
            addr = int(self.addr_edit.text().strip(), 0)
            size = int(self.size_edit.text().strip(), 0)
        except ValueError:
            self.status_lbl.setText("RAM 地址或大小格式错误")
            return

        self._last_batch_t = None
        self._rate_win.clear()
        target = self.target_edit.text().strip() or "cortex_m"
        self._worker = RTTWorker(target, addr, size, self)
        self._worker.data_received.connect(self._on_data)
        self._worker.status_changed.connect(self._on_status)
        self._worker.error_occurred.connect(self._on_error)
        self._worker.start()

    def _disconnect(self) -> None:
        if self._worker:
            self._worker.stop()
            self._worker.wait(1500)
            self._worker = None

    def _on_status(self, msg: str, connected: bool) -> None:
        self.status_lbl.setText(msg)
        self.status_lbl.setStyleSheet(f"color: {'#3ddc84' if connected else '#9aa5b8'}; font-weight: 600;")
        self.conn_btn.setText("断开" if connected else "连接")
        self.conn_btn.setObjectName("disconnectBtn" if connected else "connectBtn")
        self.conn_btn.style().unpolish(self.conn_btn)
        self.conn_btn.style().polish(self.conn_btn)

    def _on_error(self, msg: str) -> None:
        self.log_box.appendPlainText(f"[ERROR] {msg}")
        self._on_status(msg, False)
        self.status_lbl.setStyleSheet("color: #ff5c5c; font-weight: 600;")

    def _toggle_pause(self) -> None:
        self._paused = not self._paused
        self.pause_btn.setText("继续" if self._paused else "暂停")

    def _on_max_pts_changed(self, value: int) -> None:
        self._max_pts = value
        for ch in self._channels.values():
            ch["t"] = deque(ch["t"], maxlen=value)
            ch["y"] = deque(ch["y"], maxlen=value)
        self._dirty = True

    def _clear_all(self) -> None:
        self._t0 = time.monotonic()
        self._last_batch_t = None
        self._rate_win.clear()
        for ch in self._channels.values():
            ch["t"].clear()
            ch["y"].clear()
        self.log_box.clear()
        self._dirty = True
        self._refresh_plots()

    def _ensure_channel(self, name: str) -> dict:
        if name in self._channels:
            return self._channels[name]

        color = PALETTE[len(self._channels) % len(PALETTE)]
        show1, show2 = default_plot_assignment(name)
        row = ChannelRow(name, color, show1, show2)
        row.toggled.connect(self._mark_dirty)
        self.ch_layout.insertWidget(self.ch_layout.count() - 1, row)

        (line1,) = self.ax1.plot([], [], color=color, linewidth=1.6, label=name)
        (line2,) = self.ax2.plot([], [], color=color, linewidth=1.6, label=name)
        entry = {
            "t": deque(maxlen=self._max_pts),
            "y": deque(maxlen=self._max_pts),
            "color": color,
            "row": row,
            "line1": line1,
            "line2": line2,
        }
        self._channels[name] = entry
        return entry

    def _mark_dirty(self) -> None:
        self._dirty = True

    def _spread_timestamps(self, count: int, now: float) -> List[float]:
        """Spread a USB-batched burst evenly across the elapsed interval to avoid vertical spikes."""
        if count <= 0:
            return []
        if self._last_batch_t is None or now <= self._last_batch_t:
            dt = 0.002  # Nominal 500 Hz fallback for the very first chunk.
            start = now - dt * count
        else:
            span = min(now - self._last_batch_t, max(0.05, count * 0.005))
            start = now - span
            dt = span / count
        self._last_batch_t = now
        return [(start + dt * (i + 1)) - self._t0 for i in range(count)]

    def _on_data(self, samples: List[Dict[str, float]], logs: List[str]) -> None:
        for line in logs:
            self.log_box.appendPlainText(line)

        if not samples or self._paused:
            return

        now = time.monotonic()
        ts_list = self._spread_timestamps(len(samples), now)
        for t_rel, sample in zip(ts_list, samples):
            for name, val in sample.items():
                ch = self._ensure_channel(name)
                ch["t"].append(t_rel)
                ch["y"].append(val)
        self._dirty = True

        self._rate_win.append((now, len(samples)))
        while self._rate_win and now - self._rate_win[0][0] > 1.0:
            self._rate_win.popleft()
        if len(self._rate_win) >= 2 and self._worker and self._worker.isRunning():
            span = now - self._rate_win[0][0]
            if span > 0.1:
                total = sum(c for _, c in self._rate_win)
                self.status_lbl.setText(f"已连接 · {total / span:.0f} Hz")

    def _refresh_plots(self) -> None:
        if not self._dirty:
            return
        self._dirty = False

        for ch in self._channels.values():
            if ch["y"]:
                ch["row"].set_value(ch["y"][-1])

        for ax, line_key, cb_attr in [(self.ax1, "line1", "cb1"), (self.ax2, "line2", "cb2")]:
            visible_lines = []
            for ch in self._channels.values():
                line = ch[line_key]
                show = getattr(ch["row"], cb_attr).isChecked()
                if show and ch["t"]:
                    line.set_data(ch["t"], ch["y"])
                    line.set_visible(True)
                    visible_lines.append(line)
                else:
                    line.set_data([], [])
                    line.set_visible(False)

            ax.relim(visible_only=True)
            ax.autoscale_view()
            leg = ax.get_legend()
            if leg:
                leg.remove()
            if visible_lines:
                ax.legend(
                    visible_lines,
                    [ln.get_label() for ln in visible_lines],
                    loc="upper left",
                    facecolor="#1b1f27",
                    edgecolor="#2e3545",
                    labelcolor="#e2e6ef",
                    fontsize=8,
                    ncol=min(4, len(visible_lines)),
                )

        self.canvas.draw_idle()

    def closeEvent(self, event) -> None:
        self._disconnect()
        super().closeEvent(event)


def _run_self_test() -> None:
    """Verify text + JustFloat binary decoding, chunk splitting, and offscreen GUI rendering."""
    # 1. Text parser checks
    assert parse_rtt_line("cs_init ret:0 off_w:2046.8 off_v:2046.8") == {}
    sample = parse_rtt_line("target:10.00 vel:9.95 | raw W:2046 V:2049 | Iu:-0.002 Iv:0.004 Iw:-0.001")
    assert sample["vel"] == 9.95 and sample["Iu"] == -0.002
    assert parse_rtt_line("1.25, -0.5, 3.0") == {"ch0": 1.25, "ch1": -0.5, "ch2": 3.0}

    # 2. JustFloat binary stream checks (startup text prefix + split USB chunks)
    dec = StreamDecoder()
    f1 = struct.pack("<5f", 0.12, -0.05, -0.07, 10.0, 9.8) + JUSTFLOAT_TAIL
    f2 = struct.pack("<5f", 0.20, -0.10, -0.10, 10.0, 10.1) + JUSTFLOAT_TAIL
    blob = b"cs_init ret:0 off_w:2046.8 off_v:2046.8\r\n" + f1 + f2
    s_all, l_all = [], []
    for i in range(0, len(blob), 11):  # Split awkwardly across frame & tail boundaries
        s, l = dec.feed(blob[i : i + 11])
        s_all.extend(s)
        l_all.extend(l)
    assert len(s_all) == 2, f"expected 2 binary frames, got {len(s_all)}"
    assert l_all == ["cs_init ret:0 off_w:2046.8 off_v:2046.8"], l_all
    assert abs(s_all[0]["Iu"] - 0.12) < 1e-5 and abs(s_all[1]["vel"] - 10.1) < 1e-5

    # 2b. Mid-stream attach starting with an 8-byte truncated fragment must resync cleanly.
    dec2 = StreamDecoder()
    s_mid, _ = dec2.feed(b"\x01\x02\x03\x04\x05\x06\x07\x08" + JUSTFLOAT_TAIL + f1 + f2)
    assert len(s_mid) == 2 and abs(s_mid[0]["Iu"] - 0.12) < 1e-5 and abs(s_mid[1]["vel"] - 10.1) < 1e-5

    # 3. Offscreen Qt smoke test
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    app = QApplication([])
    win = RTTViewerWindow()
    win._on_data(s_all, l_all)
    win._refresh_plots()
    assert set(win._channels.keys()) == {"Iu", "Iv", "Iw", "target", "vel"}
    ts = list(win._channels["Iu"]["t"])
    assert ts[1] > ts[0], "batch timestamps must be strictly increasing"
    win.close()
    app.quit()
    print("SELF-TEST PASSED")


def main() -> None:
    if "--self-test" in sys.argv:
        _run_self_test()
        return

    app = QApplication(sys.argv)
    win = RTTViewerWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
