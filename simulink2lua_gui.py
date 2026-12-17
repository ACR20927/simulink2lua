"""桌面启动脚本：双击或在打包（PyInstaller）时启动图形界面。

等价于 ``python -m simulink2lua --gui [model]``。
"""
import sys

from simulink2lua.gui import main

if __name__ == "__main__":
    sys.exit(main())
