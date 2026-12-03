import json
import math
from pathlib import Path

profile = json.loads(
    Path("controller/live_profile.json").read_text()
)

load_limit = float(input("输入已确认的负载保护阈值: "))

if not math.isfinite(load_limit) or load_limit <= 0.05:
    raise ValueError("负载阈值无效")

profile.update({
    "mapping_and_workspace_confirmed": False,
    "speed_deg_s": 2.0,
    "feedback_timeout_s": 0.5,
    "tracking_error_deg": 1.0,
    "max_abs_load": load_limit,
    "max_temperature": 50,
    "max_neutral_offset_deg": 2.0,
    "xyz_bounds_deg": [
        [-0.6, 0.6],
        [-0.6, 0.6],
        [-0.6, 0.6]
    ],
    "kp": [32] * 8,
    "kd": [32] * 8
})

print(json.dumps(profile, indent=2))

confirm = input(
    "确认映射、工作空间及保护参数后输入 YES: "
)

if confirm != "YES":
    raise SystemExit("未确认，取消配置")

profile["mapping_and_workspace_confirmed"] = True

path = Path("controller/live_profile.first_run.json")
path.write_text(
    json.dumps(profile, indent=2),
    encoding="utf-8"
)

print("Configuration saved:", path)
