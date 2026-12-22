from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

with ZipFile('dist/KarV2-integration.zip','w',ZIP_DEFLATED) as out:
    for pattern in ['dist/*.js','dist/*.html','dist/*.css','dist/concept.png',
                    'bridge/record_odom.py','tests/*.cjs','tests/capture.py','README.md','package_kit.py']:
        for path in sorted(Path('.').glob(pattern)):
            out.write(path,'apps/mission-control/'+str(path))
