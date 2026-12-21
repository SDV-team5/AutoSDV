"""Build private NDT profiles for field, manual and bag launches."""
from pathlib import Path
import sys

import yaml


def write_v46(out):
    """Use the indoor Robin-W profile, retaining short-range lobby scans."""
    cfg = Path(__file__).resolve().parents[2] / 'src/lab/autosdv_lab3/config'
    profile = yaml.safe_load((cfg / 'ndt_indoor_robin_w.param.yaml').read_text())
    profile['/**']['ros__parameters']['sensor_points']['required_distance'] = 2.5
    grid = {'voxel_size_' + axis: .20 for axis in 'xyz'}
    paths = out/'ndt.param.yaml', out/'voxel_grid.param.yaml', out/'random_downsample.param.yaml'
    paths[0].write_text(yaml.safe_dump(profile))
    for path, values in zip(paths[1:], (grid, {'sample_num': 3000})):
        path.write_text(yaml.safe_dump({'/**': {'ros__parameters': values}}))
    print('v4.6 CUDA NDT | 1.0 m | Laplace | NVTL 1.3 | input 0.20 m / 3000 | range 2.5 m',
          flush=True)
    return paths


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
    if sys.argv[1:2] == ['--v46']:
        write_v46(Path(sys.argv[2]))
    else:
        write_candidate(*map(Path, sys.argv[1:]))
