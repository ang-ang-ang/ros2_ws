"""Compatibility entry for the current MOCK-only console acceptance test."""
from pathlib import Path
import runpy
import sys

if __name__=='__main__':
    if '--url' not in sys.argv:sys.argv.extend(['--url','http://127.0.0.1:8010'])
    runpy.run_path(str(Path(__file__).with_name('browser_console.py')),run_name='__main__')
