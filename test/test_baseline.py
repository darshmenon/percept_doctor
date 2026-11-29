

def test_parse_expect_and_check():
    import pytest
    from percept_doctor import baseline as bl
    assert bl.parse_expect(['a:10', '/b=2.5']) == {'a': {'hz': 10.0, 'jitter': 0.0, 'n': 0},
                                                  'b': {'hz': 2.5, 'jitter': 0.0, 'n': 0}}
    for bad in ('a', 'a:x', 'a:0', ':5'):
        with pytest.raises(ValueError):
            bl.parse_expect([bad])
    t = [i / 10 for i in range(200)]
    assert bl.check(bl.parse_expect(['a:10']), {'a': t}, 19.9) == []
    assert bl.check(bl.parse_expect(['a:50']), {'a': t}, 19.9)[0][1] == 'RATE_DROP'


def test_load_rejects_bad_files_with_a_readable_error(tmp_path):
    import pytest
    from percept_doctor import baseline as bl
    cases = {'missing.json': None, 'empty.json': '', 'notjson.json': 'hello', 'nokey.json': '{"version": 1}',
             'nohz.json': '{"streams": {"a": {"jitter": 1}}}', 'zero.json': '{"streams": {"a": {"hz": 0}}}',
             'list.json': '[1, 2]'}
    for name, txt in cases.items():
        p = tmp_path / name
        if txt is not None:
            p.write_text(txt)
        with pytest.raises(ValueError):
            bl.load(str(p))
    good = tmp_path / 'good.json'
    bl.save({'a': {'hz': 10.0, 'jitter': 0.0, 'n': 5}}, str(good))
    assert bl.load(str(good))['a']['hz'] == 10.0


def _at(hz, start, end):
    return [start + i / hz for i in range(int((end - start) * hz) + 1)]


def test_learn_does_not_stop_before_the_requested_time():
    from percept_doctor import baseline as bl
    assert not bl.learn_done({'/a': _at(15, 0, 8.9)}, ['/a'], 8.9, 9.0)


def test_learn_stops_on_time_when_every_stream_has_enough():
    from percept_doctor import baseline as bl
    assert bl.learn_done({'/a': _at(15, 1, 9)}, ['/a'], 9.0, 9.0)


def test_learn_waits_for_a_late_or_silent_advertised_stream():
    from percept_doctor import baseline as bl
    arrivals = {'/a': _at(15, 1, 9), '/late': _at(15, 6, 9)}
    assert not bl.learn_done(arrivals, ['/a', '/late'], 9.0, 9.0)
    assert not bl.learn_done({'/a': _at(15, 1, 9)}, ['/a', '/silent'], 9.0, 9.0)
    arrivals['/late'] = _at(15, 6, 13)
    assert bl.learn_done(arrivals, ['/a', '/late'], 13.0, 9.0)


def test_learn_waits_while_nothing_is_advertised_then_gives_up():
    from percept_doctor import baseline as bl
    assert not bl.learn_done({}, [], 9.0, 9.0)
    assert bl.learn_done({}, [], 9.0 + bl.LEARN_EXTRA_S, 9.0)
