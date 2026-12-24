"""Ship only the rover monitor, its read-only Pi bridge and setup guide."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parent
ASSETS = ('index.html', 'monitor.html', 'monitor.css', 'monitor.js', 'instruments.js', 'geometry.js')
FILES = ['README.md', 'bridge/monitor.py', 'package_kit.py'] + ['dist/' + name for name in ASSETS]

if __name__ == '__main__':
    with ZipFile(ROOT / 'dist/KarV2-integration.zip', 'w', ZIP_DEFLATED) as out:
        for name in FILES:
            out.write(ROOT / name, 'apps/mission-control/' + name)
