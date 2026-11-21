#!/usr/bin/env python3
"""One-time NavINST ROS1 -> ROS2 conversion. Runtime playback remains ros2 bag play.

Uses official NavInst/dataset message definitions and selected-topic bag merging.
Requires rosbags>=0.11; no ROS1 installation. Source bags are read-only.
"""
import argparse
from collections import Counter
from pathlib import Path
import time
import sqlite3
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

STANDARD = {
    '/novatel/imu', '/xsens/imu', '/livox/imu', '/xsens/gnss',
    '/oak/camera_info', '/oak/image_raw_color/compressed',
    '/velodyne/lidar/points', '/livox/lidar/points',
    '/smartmicro/radar/front_left', '/smartmicro/radar/front_right',
    '/smartmicro/radar/rear_left', '/smartmicro/radar/rear_right',
}
CUSTOM = {
    '/obd2/speed': 'msfslam/msg/ObdSpeed',
    '/novatel/gps': 'msfslam/msg/NavinstGpsFix',
    '/novatel/reference/postprocessed/inspva': 'msfslam/msg/NavinstReference',
    '/LMR/filtered/pose_with_euler': 'msfslam/msg/NavinstReference',
}

def convert(source, destination, start_s=0.0, duration_s=None, selected_topics=None):
    if destination.exists():
        raise ValueError(f'Output already exists: {destination}; choose a new directory')
    paths = sorted(source.glob('*.bag'))
    if not paths:
        raise ValueError(f'No ROS1 bags in {source}')
    types = get_typestore(Stores.ROS2_JAZZY)
    root = Path(__file__).resolve().parents[1]
    for name in ('ObdSpeed', 'NavinstGpsFix', 'NavinstReference'):
        types.register(get_types_from_msg((root/'msg'/f'{name}.msg').read_text(), f'msfslam/msg/{name}'))
    counts = Counter()
    with AnyReader(paths, default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
        connections = [c for c in reader.connections if (c.topic in STANDARD or c.topic in CUSTOM)
                       and (selected_topics is None or c.topic in selected_topics)]
        present = {c.topic for c in connections}
        required = {'/novatel/imu', '/obd2/speed'}
        if not required <= present or not any('/reference/' in t or t.startswith('/LMR/') for t in present):
            raise ValueError(f'Missing IMU, OBD or reference: found {sorted(present)}')
        start = reader.start_time + round(start_s*1e9)
        stop = reader.end_time if duration_s is None else min(reader.end_time, start+round(duration_s*1e9))
        if start >= stop:
            raise ValueError('Empty conversion interval')
        print(f'Converting {source} -> {destination}; {(stop-start)/1e9:.1f} s', flush=True)
        print('Topics: '+', '.join(sorted(present)), flush=True)
        with Writer(destination, version=9) as writer:
            output = {}
            for c in connections:
                kind = CUSTOM.get(c.topic, c.msgtype)
                output[(c.owner, c.id)] = writer.add_connection(c.topic, kind, typestore=types)
            previous_print = time.monotonic()
            for c, timestamp, raw in reader.messages(connections=connections, start=start, stop=stop):
                if c.topic not in CUSTOM:
                    data = types.ros1_to_cdr(raw, c.msgtype)
                else:
                    msg = reader.deserialize(raw, c.msgtype)
                    kind = CUSTOM[c.topic]
                    cls = types.types[kind]
                    if c.topic == '/obd2/speed':
                        result = cls(header=msg.header, data=msg.data, unit=msg.unit)
                    elif c.topic == '/novatel/gps':
                        fields = ('latitude','longitude','altitude','track','speed','climb',
                                  'err_horz','err_vert','err_speed','position_covariance','position_covariance_type')
                        result = cls(header=msg.header, status=msg.status.status,
                                     satellites_used=msg.status.satellites_used,
                                     motion_source=msg.status.motion_source,
                                     position_source=msg.status.position_source,
                                     **{key:getattr(msg,key) for key in fields})
                    else:
                        urban = c.topic.endswith('/inspva')
                        euler = msg if urban else msg.euler_angles
                        position = [msg.longitude,msg.latitude,msg.height] if urban else [msg.position.x,msg.position.y,msg.position.z]
                        velocity = [msg.east_velocity,msg.north_velocity,msg.up_velocity] if urban else [float('nan')]*3
                        result = cls(header=msg.header, geodetic=urban, position=np.array(position),
                                     roll=euler.roll, pitch=euler.pitch, azimuth=euler.azimuth,
                                     has_velocity=urban, velocity=np.array(velocity), has_status=urban,
                                     status=msg.status.status if urban else 0,
                                     gps_week=msg.nov_header.gps_week_number if urban else 0,
                                     gps_milliseconds=msg.nov_header.gps_week_milliseconds if urban else 0)
                    data = types.serialize_cdr(result, kind)
                target = output[(c.owner, c.id)]
                assert target.topic == c.topic
                writer.write(target, timestamp, data)
                counts[c.topic] += 1
                if time.monotonic()-previous_print >= 5:
                    print(f'{(timestamp-start)/1e9:.1f}/{(stop-start)/1e9:.1f} s ({100*(timestamp-start)/(stop-start):.1f}%), {sum(counts.values())} messages', flush=True)
                    previous_print = time.monotonic()
    # Jazzy recomputes per-topic counts/min/max on every storage open. A
    # covering index avoids scanning payload pages of multi-gigabyte bags.
    for database in destination.glob('*.db3'):
        with sqlite3.connect(database) as db:
            db.execute('CREATE INDEX IF NOT EXISTS topic_timestamp_idx ON messages(topic_id,timestamp)')
    print('Finished (playback index ready): '+str(dict(sorted(counts.items()))), flush=True)

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path,help='Sequence directory containing ROS1 *.bag')
    parser.add_argument('destination',type=Path,help='New ROS2 bag directory')
    parser.add_argument('--start',type=float,default=0,help='Seconds from sequence start')
    parser.add_argument('--duration',type=float,help='Optional duration for a short test fixture')
    parser.add_argument('--topics',nargs='+',help='Optional subset; retain primary IMU, OBD and reference')
    args=parser.parse_args()
    if not np.isfinite(args.start) or args.start<0 or (args.duration is not None and (not np.isfinite(args.duration) or args.duration<=0)):
        parser.error('start must be finite/nonnegative; duration must be finite/positive')
    convert(args.source,args.destination,args.start,args.duration,args.topics)
