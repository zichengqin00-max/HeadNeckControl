"""Run the neck controller from the repository root."""
from pathlib import Path
import runpy
import sys

if __name__ == '__main__':
    app = Path(__file__).resolve().parent / 'RaspberryPi'
    sys.path.insert(0, str(app))
    runpy.run_path(str(app / 'main.py'), run_name='__main__')
