from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

with ZipFile('dist/KarV2-integration.zip','w',ZIP_DEFLATED) as out:
    for pattern in ['dist/*.js','dist/*.html','dist/*.css','dist/concept.png',
                    'bridge/*.py','tests/*.cjs','tests/*.py','tests/*.sh','README.md','package_kit.py']:
        for path in sorted(Path('.').glob(pattern)):
            out.write(path,'apps/mission-control/'+str(path))
