"""Bundle each immutable SQLite bag and the separate geometry and logs."""

import hashlib
from pathlib import Path
import sys
import zipfile

dest = Path(sys.argv[1])
dest.mkdir(exist_ok=True, parents=True)
for path in map(Path, sys.argv[2:]):
    zip_path = dest / (path.parent.name + "_" + path.name + ".zip")
    with zipfile.ZipFile(
        zip_path, "x", zipfile.ZIP_DEFLATED, compresslevel=2
    ) as archive:
        for folder in ("bag", "world"):
            for file in sorted((path / folder).glob("*")):
                archive.write(file, file.relative_to(path))
        for file in sorted(path.iterdir()):
            if file.is_file():
                archive.write(file, file.name)
    with zip_path.open("rb") as stream:
        index = 0
        while data := stream.read(90 * 1024**2):
            part = zip_path.with_suffix(f".zip.p{index:02d}")
            part.write_bytes(data)
            print(hashlib.sha256(data).hexdigest(), part.name, flush=True)
            index += 1
