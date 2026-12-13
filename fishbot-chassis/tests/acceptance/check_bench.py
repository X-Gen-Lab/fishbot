"""Generated, synthetic CSV rows exercise the acceptance calculator only."""
if not __debug__:
    raise RuntimeError("Acceptance test requires enabled assertions")

from bench import check_t07, check_t08


def rows():
    for target in (-.10, .10):
        for trial in (1, 2, 3):
            for k in range(400):
                yield dict(target_mps=target,trial=trial,t_s=k/100.,measured_mps=target,resolution_mps=.01)


def reject(fn, data):
    try:
        result = fn(data)
    except ValueError:
        return
    assert not result


def boundary(step, speed):
    for sign in ('', '-'):
        for trial in (1, 2, 3):
            for us in range(2000000, 4000000, step):
                yield dict(target_mps=sign + '1', trial=trial,
                           t_s=f'{us / 1000000:.6f}',
                           measured_mps=sign + speed, resolution_mps='0.001')


for dt in (5000, 10000, 15000):
    assert check_t07(boundary(dt, '1.050000'))
for dt in (4999, 15001):
    reject(check_t07, boundary(dt, '1'))
reject(check_t07, boundary(10000, '1.050001'))

data = list(rows())
assert check_t07(data)
reject(check_t07, data[:-20])
for item in data[-200:]:
    item['measured_mps'] = 0.
reject(check_t07, data)
maneuvers = [dict(mode=mode, trial=i, wheel=n, external=n)
             for i in (1,2,3) for mode,n in [('forward',2.),('turn',360.),('lateral',1.)]]
assert check_t08(maneuvers)
for mode, edge in (('forward', '2.100'), ('turn', '370.000'), ('lateral', '1.100')):
    at_limit = [dict(r, wheel=edge) if r['mode'] == mode else r for r in maneuvers]
    assert check_t08(at_limit)
    reject(check_t08, [dict(r, wheel=edge + '1') if r['mode'] == mode else r
                       for r in maneuvers])
reject(check_t08, [dict(r, external=1., wheel=0.) if r['mode']=='turn'
                   else dict(r, external=.001, wheel=.001) for r in maneuvers])
for mode in ('forward','turn','lateral'):
    reject(check_t08, [dict(r, external=.001, wheel=.001) if r['mode']==mode
                       else r for r in maneuvers])
reject(check_t08, maneuvers + [maneuvers[0]])
reject(check_t08, maneuvers[:-1])
maneuvers[1]['wheel'] = 0.
reject(check_t08, maneuvers)
maneuvers[1]['wheel'] = 'nan'
reject(check_t08, maneuvers)
print('PASS T07/T08 complete windows, missing samples, outliers, incomplete maneuvers, wrapped turn and NaN')
