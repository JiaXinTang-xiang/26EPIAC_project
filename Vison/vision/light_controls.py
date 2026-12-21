"""Qt 补光灯开关、亮度和串口回执。"""

from time import monotonic

from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QSpinBox, QWidget


class LightControls(QWidget):
    def __init__(self, session):
        super().__init__()
        self.session = session
        self.request = None
        self.percent = 50
        self.applied_percent = None
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.brightness = QSpinBox()
        self.brightness.setRange(1, 100)
        self.brightness.setValue(self.percent)
        self.brightness.setSuffix("%")
        self.brightness.setKeyboardTracking(False)
        self.brightness.setAccessibleName("补光灯亮度")
        self.brightness.setToolTip("修改百分比后点亮补光灯并应用")
        on, off = QPushButton("开灯"), QPushButton("关灯")
        self.status = QLabel("补光灯需连接串口" if session is None else "")
        layout.addWidget(QLabel("亮度"))
        for widget in (self.brightness, on, off, self.status):
            layout.addWidget(widget)
        for widget in (self.brightness, on, off):
            widget.setEnabled(session is not None)
        on.clicked.connect(lambda: self.apply(self.brightness.value()))
        off.clicked.connect(lambda: self.apply(0))
        self.brightness.valueChanged.connect(self.apply)

    def apply(self, percent):
        self.percent = percent
        if percent:
            self.brightness.blockSignals(True)
            self.brightness.setValue(percent)
            self.brightness.blockSignals(False)
        if self.session is not None:
            self.applied_percent = None
            raw = round(percent * 255 / 100) if percent not in (0, 50) else None
            request = self.session.set_light(percent != 0, brightness=raw)
            self.request = request, monotonic() + 1.0
            self.status.setText("等待灯光回执")

    def refresh(self, now):
        if self.request is None:
            return False
        request, deadline = self.request
        reply = self.session.light_snapshot()
        if reply is not None and reply[0] == request:
            _, enabled, status = reply
            if status:
                self.status.setText("灯光控制失败")
            else:
                self.applied_percent = self.percent if enabled else 0
                self.status.setText(f"灯已开 · {self.percent}%" if enabled else "灯已关")
        elif now >= deadline:
            self.status.setText("灯光指令无回执")
        else:
            return False
        self.request = None
        return True
