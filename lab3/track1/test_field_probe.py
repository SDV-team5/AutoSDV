from types import SimpleNamespace

from field_probe import map_summary, power_files, power_window, read_values, summarize, udp_errors


def test_static_map_requires_data_and_map_frame():
    cloud = SimpleNamespace(width=195504, height=1, data=b'pcd', header=SimpleNamespace(frame_id='map'))
    assert map_summary(cloud) == '195504 points in map frame'
    cloud.header.frame_id = 'base_link'
    assert 'Check map' in map_summary(cloud)
    cloud.header.frame_id = 'map'
    cloud.data = b''
    assert 'Check map' in map_summary(cloud)


def test_receive_gap_includes_window_edges():
    assert 'max receive gap 10.000s' in summarize([], 0, 10)
    result = summarize([(i * .1, .15) for i in range(100)], 0, 10)
    assert '10.00 Hz' in result and '0.100s' in result and '0.150s' in result


def test_board_measurements(tmp_path, capsys):
    dev = tmp_path / 'hwmon4'
    dev.mkdir()
    (dev / 'in1_label').write_text('VIN_SYS_5V0')
    (dev / 'in1_input').write_text('5010')
    (dev / 'oc3_event_cnt').write_text('8')
    events, rails = power_files(tmp_path)
    before = read_values(events)
    history = [(0., read_values(rails))]
    (dev / 'in1_input').write_text('4960')
    (dev / 'oc3_event_cnt').write_text('9')
    history.append((.2, read_values(rails)))
    power_window(events, rails, before, history)
    output = capsys.readouterr().out
    assert "oc3_event_cnt': 1" in output and '4960 mV at +0.20s' in output
    (dev / 'in1_input').unlink()
    assert read_values(rails) == {}


def test_udp_column_order(tmp_path):
    path = tmp_path / 'snmp'
    path.write_text('Udp: InDatagrams RcvbufErrors X\nUdp: 20 3 4\n')
    assert udp_errors(path) == 3
