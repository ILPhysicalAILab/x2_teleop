"""Black / white theme after the IL ROBOTICS reference UI (rounded white-outlined panels, pill buttons)."""
from __future__ import annotations

BG = "#040404"
PANEL = "#0a0a0a"
FG = "#ffffff"
DIM = "#9a9a9a"
LINE = "#d8d8d8"
RED = "#ff3b30"
GREEN = "#34c759"
AMBER = "#ffb020"
FONT_FAMILY = '"Noto Sans CJK KR", "Noto Sans", "DejaVu Sans", Arial, sans-serif'
MONO_FAMILY = '"Noto Sans Mono", "DejaVu Sans Mono", monospace'

STYLESHEET = f"""
QMainWindow, QWidget {{ background: {BG}; color: {FG}; font-family: {FONT_FAMILY}; font-size: 13px; }}
QGroupBox {{
    background: {PANEL}; border: 2px solid {LINE}; border-radius: 18px; margin-top: 12px; padding: 8px 12px 6px 12px;
}}
QGroupBox::title {{
    subcontrol-origin: margin; subcontrol-position: top left; left: 14px; top: 2px; padding: 0 6px;
    color: {FG}; font-size: 17px; font-weight: 800; letter-spacing: 1px;
}}
QLabel {{ background: transparent; }}
QLabel[role="title"] {{ font-size: 30px; font-weight: 900; letter-spacing: 1px; }}
QLabel[role="dim"] {{ color: {DIM}; }}
QLabel[role="ok"] {{ color: {GREEN}; font-weight: 700; }}
QLabel[role="bad"] {{ color: {RED}; font-weight: 700; }}
QLabel[role="warn"] {{ color: {AMBER}; font-weight: 700; }}
QLabel[role="section"] {{ font-weight: 700; font-size: 14px; }}
QPushButton {{
    background: transparent; color: {FG}; border: 2px solid {LINE}; border-radius: 15px; padding: 3px 14px; min-height: 22px;
}}
QPushButton:hover {{ background: #1e1e1e; }}
QPushButton:pressed {{ background: #333333; }}
QPushButton:disabled {{ color: #666666; border-color: #555555; }}
QPushButton[role="danger"] {{ border-color: {RED}; color: {RED}; }}
QPushButton[role="primary"] {{ border-color: {GREEN}; color: {GREEN}; }}
QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox {{
    background: #161616; color: {FG}; border: 1px solid #555555; border-radius: 6px; padding: 3px 6px; selection-background-color: #444444;
}}
QLineEdit:disabled, QComboBox:disabled, QDoubleSpinBox:disabled {{ color: #777777; }}
QComboBox::drop-down {{ border: none; width: 18px; }}
QComboBox QAbstractItemView {{ background: #161616; color: {FG}; selection-background-color: #333333; }}
QCheckBox {{ spacing: 8px; }}
QCheckBox::indicator {{ width: 18px; height: 18px; border-radius: 4px; background: #4a4a4a; border: 1px solid #777777; }}
QCheckBox::indicator:checked {{ background: {FG}; border: 1px solid {FG}; }}
QCheckBox::indicator:disabled {{ background: #2a2a2a; }}
QPlainTextEdit {{
    background: #000000; color: {FG}; border: 2px solid {LINE}; border-radius: 14px; padding: 8px;
    font-family: {MONO_FAMILY}; font-size: 12px;
}}
QScrollBar:vertical {{ background: #0a0a0a; width: 12px; border-radius: 6px; margin: 4px 2px; }}
QScrollBar::handle:vertical {{ background: #d0d0d0; border-radius: 5px; min-height: 30px; }}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
QScrollArea {{ background: {BG}; border: none; }}
QToolTip {{ background: #222222; color: {FG}; border: 1px solid #666666; }}
QMessageBox {{ background: {PANEL}; }}
"""
