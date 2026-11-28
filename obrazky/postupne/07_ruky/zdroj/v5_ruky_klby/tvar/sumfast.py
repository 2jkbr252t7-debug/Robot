import sys, json
for l in sys.stdin:
    if l.startswith('done') or l.startswith('torso'): continue
    v, rest = l.split(' ', 1); js = rest.rsplit(' ', 1)[0]; r = json.loads(js)
    print(v, 'T', r['thickness_max'], 'W', r['width_max'], 'rat', r['ratio_t_w'], '| rest', r['gap_rest'], 'min', r['gap_min_-45_135'], '@', r['gap_min_angle'],
          '140.5', r['gap_at_140.5'], '| width', r['robot_width_over_arms'], 'out u', r['outermost_u'], '| skin', r['axis_skin_x'], 'W@j', r['width_at_joint_u022'])
