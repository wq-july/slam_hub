#!/usr/bin/env python3
"""从 NavINST ROS2 sqlite 包只读提取 LIO 检查使用的原始 CDR。"""
import argparse
import math
import sqlite3
import struct
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("bag", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--seconds", type=float, default=125)
parser.add_argument("--with-reference", action="store_true", help="包含 INS 真值，验证 SDK 对齐和完整轨迹")
parser.add_argument("--with-wheel", action="store_true", help="包含 OBD 轮速，完整复现车辆约束")
parser.add_argument("--with-image-timestamps", action="store_true", help="只提取图像头时间戳，复现点云切帧边界，无需图像解码")
args = parser.parse_args()
if not math.isfinite(args.seconds) or args.seconds <= 0:
    parser.error("seconds 必须是有限正数")
if args.output.resolve() == args.bag.resolve():
    parser.error("输出不能覆盖输入包")
connection = sqlite3.connect(args.bag.resolve().as_uri() + "?mode=ro", uri=True)
topics = {
    "/novatel/imu": 1,
    "/novatel/gps": 2,
    "/velodyne/lidar/points": 3,
}
ids = {row[0]: topics[row[1]] for row in connection.execute("SELECT id,name FROM topics") if row[1] in topics}
if len(ids) != 3:
    parser.error("输入包缺少 NovAtel IMU、GPSFix 或 Velodyne 点云")
if args.with_reference:
    for topic_id, name in connection.execute("SELECT id,name FROM topics"):
        if name == "/novatel/reference/postprocessed/inspva":
            ids[topic_id] = 4
    if 4 not in ids.values():
        parser.error("输入包缺少 INS 真值")
if args.with_wheel:
    for topic_id, name in connection.execute("SELECT id,name FROM topics"):
        if name == "/obd2/speed":
            ids[topic_id] = 5
    if 5 not in ids.values():
        parser.error("输入包缺少 OBD 轮速")
if args.with_image_timestamps:
    for topic_id, name in connection.execute("SELECT id,name FROM topics"):
        if name == "/oak/image_raw_color/compressed":
            ids[topic_id] = 6
    if 6 not in ids.values():
        parser.error("输入包缺少相机时间戳")
start = connection.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]
query = "SELECT topic_id,timestamp,data FROM messages WHERE timestamp<=? AND topic_id IN (" + ",".join("?" for _ in ids) + ") ORDER BY timestamp,id"
count = 0
# 防止无意覆盖已提取文件；输入数据库全程只读。
with args.output.open("xb") as output:
    for topic, timestamp, data in connection.execute(query, (start + int(args.seconds * 1e9), *ids)):
        if ids[topic] == 6:
            if len(data) < 12:
                raise ValueError("图像 CDR 头不完整")
            # ROS2 CDR 封装头后为 Header.stamp；图像内容不参与当前 LIO。
            sec, nanosec = struct.unpack_from("<iI" if data[1] & 1 else ">iI", data, 4)
            data = struct.pack("<Q", sec * 10**9 + nanosec)
        output.write(struct.pack("<BQQ", ids[topic], timestamp, len(data)))
        output.write(data)
        count += 1
print(f"records={count} bytes={args.output.stat().st_size}")
