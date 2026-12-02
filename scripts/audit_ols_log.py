from collections import Counter, defaultdict
from mako_safety_core.measurement_validity import evaluate_ols_sample, evaluate_simultaneous_pair
from mako_safety_core.ols_reference_contract import load_femur_registration_matrix, parse_pose_log_line

base = "refs/fp8000_handoff/FP8000_Handoff_20261110_164854"
log_path = f"{base}/Camera_software/ols_3_3-3.3/genloc_consumer/log/pose_log_20261110_163531.txt"
reg_path = f"{base}/Registration/femur_bone_registration_data.json"

t_reg = load_femur_registration_matrix(reg_path, use_final=True)
print("Final registration translation (mm):", [round(x, 3) for x in t_reg[:3, 3]])

b_cnt, f_cnt, p_cnt = Counter(), Counter(), Counter()
by_ts = defaultdict(dict)

with open(log_path, "r") as f:
    hdr = f.readline().strip().split()
    for line in f:
        s = parse_pose_log_line(hdr, line)
        r = evaluate_ols_sample(s)
        (b_cnt if s.unique_id == 8110800 else f_cnt)[r.reason] += 1
        by_ts[round(s.timestamp, 6)][s.unique_id] = s

valid_pairs = total_pairs = 0
for ts, grp in by_ts.items():
    if 8110800 in grp and 8112210 in grp:
        total_pairs += 1
        pr = evaluate_simultaneous_pair(grp[8110800], grp[8112210])
        p_cnt[pr.reason] += 1
        if pr.is_valid:
            valid_pairs += 1

print("Blunt 8110800 :", dict(b_cnt))
print("Femur 8112210 :", dict(f_cnt))
print(f"Valid pairs   : {valid_pairs}/{total_pairs} ({100.0 * valid_pairs / max(1, total_pairs):.2f}%)")
print("Pair reasons  :", dict(p_cnt))
