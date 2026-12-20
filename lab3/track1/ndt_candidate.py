"""Generate the existing dense replay profile for isolated manual and bag tests."""
from pathlib import Path
import sys

import yaml


def write_candidate(ndt, grid, out):
    for path in (ndt, grid):
        data = yaml.safe_load(path.read_text())
        params = data['/**']['ros__parameters']
        if path == ndt:
            params['ndt']['resolution'] = 1.45
        else:
            for axis in 'xyz':
                params['voxel_size_' + axis] = 0.16
        (out / path.name).write_text(yaml.safe_dump(data))
    return out / ndt.name, out / grid.name


if __name__ == '__main__':
    write_candidate(*map(Path, sys.argv[1:]))
