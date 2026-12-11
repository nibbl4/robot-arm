"""Qt interface: Qt lives only under this package.

The same rule app/panel.py sets for cv2: the skill layer knows nothing about
presentation (PROJECT.md §4). The logic that decides stays pure in `ui/form.py` and
can be imported without PySide6 installed; the window and the thread depend on
Qt.
"""
