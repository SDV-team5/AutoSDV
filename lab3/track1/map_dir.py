"""Resolve a Track 1 course name or an explicit map folder for launch and simulation."""
import argparse
from pathlib import Path


def map_directory(value, base=Path('.')):
    names = {'draft': 'marked-draft', 'v2.1': 'v2.1', 'v2.1-trial': 'v2.1-trial',
             'v2.2': 'v2.2', 'v3.0': 'v3.0', 'v3.1': 'v3.1', 'v3.2': 'v3.2', 'v3.3': 'v3.3', 'v3.4': 'v3.4',
             'v4.1': 'v4.1', 'v4.2': 'v4.2', 'v4.3': 'v4.3', 'v4.4': 'v4.4', 'v4.5': 'v4.5', 'v4.6': 'v4.6', 'v4.7': 'v4.7'}
    if value in names:
        path = Path(__file__).resolve().parents[1] / 'maps' / ('track1-' + names[value])
    else:
        path = (base / Path(value).expanduser()).resolve()
    for name in ('pointcloud_map.pcd', 'lanelet2_map.osm', 'map_projector_info.yaml', 'track.yaml'):
        try:
            with (path / name).open('rb') as file:
                if not file.read(1):
                    raise argparse.ArgumentTypeError(f'Empty Track 1 map file: {path / name}')
        except OSError as error:
            raise argparse.ArgumentTypeError(str(error)) from error
    return path


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=map_directory, help='draft, v2.1, v2.1-trial, v2.2, v3.0, v3.1, v3.2, v3.3, v3.4, v4.1, v4.2, v4.3, v4.4, v4.5, v4.6, v4.7 or a map directory')
    print(parser.parse_args().map)
