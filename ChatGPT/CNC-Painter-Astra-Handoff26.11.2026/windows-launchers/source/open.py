"""Runs after Pixi activation so the project prefix survives environment setup."""
import os
import sys
from pathlib import Path
prefix = Path(__file__).resolve().parent
os.environ['AMENT_PREFIX_PATH'] = os.pathsep.join(filter(None, (str(prefix), os.getenv('AMENT_PREFIX_PATH'))))
from ament_index_python.packages import get_package_share_directory
from ros2cli.cli import main
name = 'cnc_painter_description'
if Path(get_package_share_directory(name)).resolve() != prefix / 'share' / name:
    raise RuntimeError('ROS did not resolve the painter project at ' + str(prefix))
sys.exit(main(argv=['launch', name, 'painter.launch.py']))
