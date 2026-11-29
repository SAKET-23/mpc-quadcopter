"""Run inside the container: python3 scripts/bag_to_csv.py <bag_dir> <out_csv>. /mpc/log -> data.csv layout."""
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, "/workspace/ros2_ws/src/mpc_quad_ros")
from mpc_quad_ros.log_layout import LOG_COLUMNS  # noqa: E402

bag, out = sys.argv[1:3]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
reader.set_filter(rosbag2_py.StorageFilter(topics=["/mpc/log"]))
rows = []
while reader.has_next():
    _, raw, _ = reader.read_next()
    d = list(deserialize_message(raw, Float64MultiArray).data)
    assert len(d) == len(LOG_COLUMNS), (len(d), len(LOG_COLUMNS))
    rows.append(d)
assert rows, "no /mpc/log messages in " + bag
with open(out + ".tmp", "w") as f:
    f.write(",".join(LOG_COLUMNS) + "\n")
    f.writelines(",".join(repr(x) for x in r) + "\n" for r in rows)
os.replace(out + ".tmp", out)  # atomic: never leave a half-written data.csv
print(f"{len(rows)} rows -> {out}")
