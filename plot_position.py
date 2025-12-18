#!/usr/bin/env python3
import numpy as np
import matplotlib.pyplot as plt

# Plot position and error between goal and dlio
def plot_position(goal_df, dlio_df, plots_dir):

    # initialize figure
    fig, axs = plt.subplots(3, 2, figsize=(14, 8))

    # get timestamps of each data frame
    goal_t, dlio_t = goal_df.timestamp.to_numpy(), dlio_df.timestamp.to_numpy()

    # subtract t offset so plots start at the same time
    t_offset = max(goal_t[0], dlio_t[0])
    goal_t, dlio_t = goal_t - t_offset, dlio_t - t_offset

    goal_start = np.where(goal_t >= 0)[0][0]
    dlio_start = np.where(dlio_t >= 0)[0][0]

    t_end = min(goal_t[-1], dlio_t[-1])
    t_end = 50.

    goal_end = np.where(goal_t <= t_end)[0][-1]
    dlio_end = np.where(dlio_t <= t_end)[0][-1]

    goal_inds = np.arange(goal_start, goal_end)
    dlio_inds = np.arange(dlio_start, dlio_end)

    # goal_inds = np.linspace(goal_start, goal_inds[-1])
    goal_t = goal_t[goal_inds]
    dlio_t = dlio_t[dlio_inds]

    # initialize arrays to plot x vs y
    goal_poses = []
    dlio_poses = []

    errors = []

    # plot x vs t and y vs t
    for i, axis in enumerate(["pose_x", "pose_y"]):

        # get poses of each data frame
        goal_pose, dlio_pose = goal_df[axis].to_numpy(), dlio_df[axis].to_numpy()

        # crop data to lowest end time and offset poses to start at 0
        goal_pose = goal_pose[goal_inds] - goal_pose[0]
        dlio_pose = dlio_pose[dlio_inds] - dlio_pose[0]

        # append poses for plotting x vs y
        goal_poses.append(goal_pose)
        dlio_poses.append(dlio_pose)

        # interpolate to align error plots
        if len(goal_t) >= len(dlio_t):
            dlio_interp = np.interp(goal_t, dlio_t, dlio_pose)
            err, err_t = dlio_interp - goal_pose, goal_t
        else:
            goal_interp = np.interp(dlio_t, goal_t, goal_pose)
            err, err_t = dlio_pose - goal_interp, dlio_t
        
        errors.append(err)

        # plot x or y vs time
        axs[i, 0].plot(goal_t, goal_pose, "r", label="Goal")
        axs[i, 0].plot(dlio_t, dlio_pose, "b", label="DLIO")
        axs[i, 0].set_ylabel(f"{axis} (m)")
        axs[i, 0].set_xlabel("time (s)")
        axs[i, 0].legend()
        axs[i, 0].set_title(f"{axis} from /goal and /dlio/odom_node/odom")
        axs[i, 0].grid(True)

        # plot error vs time
        axs[i, 1].plot(err_t, err, "g", label="Error (DLIO - Goal)")
        axs[i, 1].set_ylabel(f"{axis} error (m)")
        axs[i, 1].set_xlabel("time (s)")
        axs[i, 1].legend()
        axs[i, 1].set_title(f"{axis} error from /goal and /dlio/odom_node/odom")
        axs[i, 1].grid(True)

    # plot x vs y trajectory
    i += 1
    axs[i, 0].plot(goal_poses[0], goal_poses[1], "r", label="Goal")
    axs[i, 0].plot(dlio_poses[0], dlio_poses[1], "b", label="DLIO")
    axs[i, 0].set_xlabel("x (m)")
    axs[i, 0].set_ylabel("y (m)")
    axs[i, 0].legend()
    axs[i, 0].set_title("x and y pose from /goal and /dlio/odom_node/odom")
    axs[i, 0].grid(True)

    # plot x vs y error
    errors = np.array(errors)
    square_err = (errors[0]**2 + errors[1]**2) ** 0.5
    axs[i, 1].plot(err_t, square_err, "g")
    axs[i, 1].legend()
    axs[i, 1].set_ylabel("error (m)")
    axs[i, 1].set_xlabel("time (s)")
    axs[i, 1].set_title("x and y pose error from /goal and /dlio/odom_node/odom")
    axs[i, 1].grid(True)

    # save figure
    plt.tight_layout()
    plt.savefig(plots_dir / "position.png")
    plt.close(fig)
