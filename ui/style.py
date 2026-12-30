"""Kiểu dáng dùng chung cho các tab vận hành."""

# Khung cha đặt nền trong suốt cho mọi thành phần con, kể cả cửa sổ danh sách thả xuống (thành màu đen).
COMBO = """
QComboBox { background-color: #FFFFFF; color: #1A1A1A; border: 1px solid #D4D4D8; border-radius: 6px; padding: 5px 8px; }
QComboBox:disabled { background-color: #F4F4F5; color: #71717A; }
QComboBoxPrivateContainer { background-color: #FFFFFF; border: 1px solid #D4D4D8; }
QComboBox QAbstractItemView { background-color: #FFFFFF; color: #1A1A1A; outline: none;
    selection-background-color: #0A4B8F; selection-color: #FFFFFF; }
QComboBox QAbstractItemView::item:selected, QComboBox QAbstractItemView::item:hover { background-color: #0A4B8F; color: #FFFFFF; }
QComboBox QScrollBar:vertical { background-color: #F1F5F9; width: 12px; margin: 0; }
QComboBox QScrollBar::handle:vertical { background-color: #A1A1AA; border-radius: 5px; min-height: 24px; }
QComboBox QScrollBar::add-line:vertical, QComboBox QScrollBar::sub-line:vertical { height: 0; }
QComboBox QScrollBar::add-page:vertical, QComboBox QScrollBar::sub-page:vertical { background-color: #F1F5F9; }
"""
WORKSPACE_TABS = """
QTabBar::tab { background-color: #E4E4E7; color: #1A1A1A; border: 1px solid #D4D4D8; padding: 5px 12px; }
QTabBar::tab:selected { background-color: #FFFFFF; font-weight: bold; }
"""
FAULT_BUTTON = """
QPushButton { background-color: #B91C1C; color: #FFFFFF; border-radius: 6px; padding: 8px 14px; font-weight: bold; }
QPushButton:hover { background-color: #991B1B; }
QPushButton:disabled { background-color: #E4E4E7; color: #71717A; }
"""
