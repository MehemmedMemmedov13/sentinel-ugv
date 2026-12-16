"""Dark stylesheet for both windows."""

STYLE = """
QWidget { background: #14181d; color: #c9d4df; font-size: 9pt; }
QMainWindow, QStackedWidget { background: #14181d; }
QPushButton { background: #222a33; border: 1px solid #33404d; border-radius: 3px; padding: 4px 10px; }
QPushButton:hover { background: #2b3540; }
QPushButton:pressed, QPushButton:checked { background: #1f6feb; border-color: #388bfd; color: white; }
QPushButton:disabled { color: #5a636e; background: #1a1f25; }
QGroupBox { border: 1px solid #2a333d; border-radius: 4px; margin-top: 10px; padding-top: 6px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; color: #8fa3b8; }
QPlainTextEdit, QTableWidget, QLineEdit, QSpinBox { background: #0d1014; border: 1px solid #2a333d; }
QHeaderView::section { background: #1a2027; border: none; padding: 3px; color: #8fa3b8; }
QSplitter::handle { background: #222a33; }
QSplitter::handle:hover { background: #388bfd; }

#statusStrip { background: #0f1317; border-bottom: 1px solid #2a333d; }
#statusStrip[bad="true"] { background: #4a1212; border-bottom: 1px solid #f85149; }
#statusStrip QLabel { background: transparent; }
#appName { font-weight: bold; letter-spacing: 1px; color: #e6edf3; }
#linkOk { color: #3fb950; font-weight: bold; }
#linkBad { color: #ff7b72; font-weight: bold; }
#chipWarn { background: #5a4a12; color: #f2cc60; border-radius: 8px; padding: 1px 8px; }
#chipAlert { background: #8b1d1d; color: #ffdcd7; border-radius: 8px; padding: 1px 8px; }
#allStopSmall { background: #b62324; border-color: #f85149; color: white; font-weight: bold; padding: 2px 10px; }
#allStopSmall:hover { background: #da3633; }
#allStopBig { background: #b62324; border: 2px solid #f85149; color: white; font-size: 15pt;
              font-weight: bold; border-radius: 5px; }
#allStopBig:hover { background: #da3633; }

#sidebar { background: #0f1317; border: none; border-right: 1px solid #2a333d; padding-top: 6px; }
#sidebar::item { padding: 7px 12px; }
#sidebar::item:selected { background: #1f2a36; color: #e6edf3; border-left: 3px solid #388bfd; }
#sidebar::item:disabled { color: #4a535d; font-style: italic; }

#tile { border: 1px solid #2a333d; border-radius: 4px; background: #0b0d10; }
#tileHead { background: #161b21; border-bottom: 1px solid #2a333d; }
#tileTitle { background: transparent; font-weight: bold; color: #c9d4df; }
#badgePlanned { background: #2a2f36; color: #8b949e; border-radius: 7px; padding: 0 7px; font-size: 8pt; }
#badgeLive { background: #12361f; color: #3fb950; border-radius: 7px; padding: 0 7px; font-size: 8pt; }
#placeholderTitle { font-size: 16pt; font-weight: bold; color: #8b949e; background: transparent; }
#placeholderText { color: #5a636e; font-size: 11pt; background: transparent; }
#placeholderDetail { color: #5a636e; background: transparent; }

#controlsTitle { font-size: 13pt; font-weight: bold; }
#viewingOnly { color: #e3b341; font-weight: bold; }
#haveControl { color: #3fb950; font-weight: bold; }
#key { border: 1px solid #3a4652; border-radius: 4px; background: #1a2027; font-weight: bold; font-size: 11pt; }
#key[held="true"] { background: #1f6feb; border-color: #79c0ff; color: white; }
#hint { color: #8b949e; font-style: italic; }
#mono { font-family: Consolas, monospace; }
"""
