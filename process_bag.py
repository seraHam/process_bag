
#!/usr/bin/env python3
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from matplotlib.animation import FuncAnimation, PillowWriter
from plot_position import plot_position
# from plot_3d import plot_3d
# from animate_3d_trajectory import animate_3d_trajectory
from plot_velocity import plot_velocity
from scipy.spatial.transform import Rotation as R
from plot_yaw import plot_yaw

atan2 = np.arctan2

# python3 process_bag.py --bag obs1_m3_rr6/obs1_m3_rr6_0.db3 --namespace RR06

def read_topic_to_df(bag_path: Path, topic: str, type = "pose") -> pd.DataFrame:
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader.open(storage_options, converter_options)

    all_topics = reader.get_all_topics_and_types()
    topic_type = next(t.type for t in all_topics if t.name == topic)
    msg_type = get_message(topic_type)

    rows = []
    while reader.has_next():
        name, data, t = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, msg_type)

        # if type == "pose":
        #     if msg_type.__name__ == "Odometry":
        #         rows.append({
        #             "timestamp": t * 1e-9,
        #             "pose_x": msg.pose.pose.position.x,
        #             "pose_y": msg.pose.pose.position.y,
        #             "pose_z": msg.pose.pose.position.z
        #         })
        #     elif msg_type.__name__ == "Goal":
        #         rows.append({
        #             "timestamp": t * 1e-9,
        #             "pose_x": msg.p.x,
        #             "pose_y": msg.p.y,
        #             "pose_z": msg.p.z
        #         })
        #     else:
        #         rows.append({
        #             "timestamp": t * 1e-9,
        #             "pose_x": msg.pose.position.x,
        #             "pose_y": msg.pose.position.y,
        #             "pose_z": msg.pose.position.z
        #         })
        if type == "pose":
            if msg_type.__name__ == "Odometry":
                rows.append({
                    "timestamp": t * 1e-9,
                    "pose_x": msg.pose.pose.position.x,
                    "pose_y": msg.pose.pose.position.y,
                    "pose_z": msg.pose.pose.position.z
                })

            elif msg_type.__name__ == "Goal":
                rows.append({
                    "timestamp": t * 1e-9,
                    "pose_x": msg.p.x,
                    "pose_y": msg.p.y,
                    "pose_z": msg.p.z
                })

            elif msg_type.__name__ == "PoseStamped":   # <--- ADDED
                rows.append({
                    "timestamp": t * 1e-9,
                    "pose_x": msg.pose.position.x,
                    "pose_y": msg.pose.position.y,
                    "pose_z": msg.pose.position.z
                })

            else:
                # fallback for any Pose-like msg
                rows.append({
                    "timestamp": t * 1e-9,
                    "pose_x": msg.pose.position.x,
                    "pose_y": msg.pose.position.y,
                    "pose_z": msg.pose.position.z
                })

                
        elif type == "vel":
            if msg_type.__name__ == "Odometry":
                rows.append({
                    "timestamp": t * 1e-9,
                    "vel_x": msg.twist.twist.linear.x,
                    "vel_y": msg.twist.twist.linear.y,
                    "vel_z": msg.twist.twist.linear.z,
                    "yaw_rate": msg.twist.twist.angular.z
                })
            elif msg_type.__name__ == "Goal":
                rows.append({
                    "timestamp": t * 1e-9,
                    "vel_x": msg.v.x,
                    "vel_y": msg.v.y,
                    "vel_z": msg.v.z,
                    "yaw_rate": msg.dyaw
                })
            else:
                rows.append({
                    "timestamp": t * 1e-9,
                    "vel_x": msg.twist.linear.x,
                    "vel_y": msg.twist.linear.y,
                    "vel_z": msg.twist.linear.z
                })
        
        elif type == "yaw_rate":
            if msg_type.__name__ == "Odometry":
                rows.append({
                    "timestamp": t * 1e-9,
                    "yaw_rate": msg.twist.twist.angular.z
                })
            elif msg_type.__name__ == "Twist":
                rows.append({
                    "timestamp": t * 1e-9,
                    "yaw_rate": msg.angular.z
                })
            elif msg_type.__name__ == "Goal":
                rows.append({
                    "timestamp": t * 1e-9,
                    "yaw_rate": msg.dyaw
                })


        elif type == "yaw":
            if msg_type.__name__ == "Odometry":
                x = msg.pose.pose.orientation.x
                y = msg.pose.pose.orientation.y
                z = msg.pose.pose.orientation.z
                w = msg.pose.pose.orientation.w
                r = R.from_quat([x, y, z, w])

                rows.append({
                    "timestamp": t * 1e-9,
                    "yaw": r.as_euler('xyz', degrees=False)[2]
                })
            elif msg_type.__name__ == "Goal":
                rows.append({
                    "timestamp": t * 1e-9,
                    "yaw": atan2(msg.v.y, msg.v.x)
                })

        elif type == "cmd_vel":
            rows.append({
                "timestamp": t * 1e-9,
                "vel_x": msg.linear.x,
                "yaw_rate": msg.angular.z
            })

                
    return pd.DataFrame(rows)

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True,
                        help="Name of bag folder inside ../rosbags")
    
    parser.add_argument("--position", default="y")
    parser.add_argument("--velocity", default="y")
    parser.add_argument("--namespace", default="RR03")
    args = parser.parse_args()
    
    base_dir = Path(__file__).resolve().parent
    print("BASE DIR:", base_dir)
    rosbags_dir = base_dir / "rosbags"
    bag = rosbags_dir / args.bag
    
    run_name = f"{args.bag}"

    plots_dir = base_dir / "plots" / run_name.split("/")[0]
    print("PLTOS DIR", plots_dir)

    plots_dir.mkdir(parents=False, exist_ok=True)

    use_cmd_vel = 0
    if use_cmd_vel:
        cmd_vel_topic = f"/{args.namespace}/cmd_vel_auto"
        cmd_vel_df = read_topic_to_df(bag, cmd_vel_topic, type="cmd_vel")

    # Read bags
    if args.position == "y":
        dlio_pose_topic = f"/{args.namespace}/dlio/odom_node/odom"
        # dlio_pose_topic = f"/{args.namespace}/world"
        dynus_topic = f"/{args.namespace}/goal"

        dlio_pose_df = read_topic_to_df(bag, dlio_pose_topic)
        dynus_pose_df = read_topic_to_df(bag, dynus_topic)

        # Save plots
        plot_position(dynus_pose_df, dlio_pose_df, plots_dir)
        print(f"Saved plots under {plots_dir}")
    
    if args.velocity == "y":
        dlio_vel_topic = f"/{args.namespace}/dlio/odom_node/odom"
        dynus_vel_topic = f"/{args.namespace}/goal"

        dlio_vel_df = read_topic_to_df(bag, dlio_vel_topic, type="vel")
        dynus_vel_df = read_topic_to_df(bag, dynus_vel_topic, type="vel")

        # Save plots
        print("PLOTTING VELOCITY")
        if use_cmd_vel:
            plot_velocity(dynus_vel_df, dlio_vel_df, plots_dir, cmd_vel_df)
        else:
            plot_velocity(dynus_vel_df, dlio_vel_df, plots_dir)
        print(f"Saved plots under {plots_dir}")
    
    # yaw plotting
    dlio_yaw_topic = f"/{args.namespace}/dlio/odom_node/odom"
    dynus_yaw_topic = f"/{args.namespace}/goal"
    cmd_yaw_topic = f"/{args.namespace}/cmd_vel_auto"
    # cmd_yaw_topic = f"/{args.namespace}/goal"

    dlio_yaw_df = read_topic_to_df(bag, dlio_yaw_topic, type="yaw")
    dynus_yaw_df = read_topic_to_df(bag, dynus_yaw_topic, type="yaw")

    if use_cmd_vel:
        dlio_yaw_rate_df = read_topic_to_df(bag, dlio_yaw_topic, type="yaw_rate")
        goal_yaw_rate_df = read_topic_to_df(bag, cmd_yaw_topic, type="yaw_rate")

        print("PLOTTING YAW")
        plot_yaw(dynus_yaw_df, dlio_yaw_df, plots_dir, goal_yaw_rate_df, dlio_yaw_rate_df)
        print(f"Saved plots under {plots_dir}")

    else:
        print("PLOTTING YAW")
        plot_yaw(dynus_yaw_df, dlio_yaw_df, plots_dir)
        print(f"Saved plots under {plots_dir}")



if __name__ == "__main__":
    main()