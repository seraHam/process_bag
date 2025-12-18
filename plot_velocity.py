#!/usr/bin/env python3
import numpy as np
import matplotlib.pyplot as plt

# Plot velocity and error between goal and dlio
def plot_velocity(goal_df, dlio_df, plots_dir, cmd_vel_df = None):

    fig, axs = plt.subplots(2, 2, figsize=(14, 8))
    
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

    if cmd_vel_df is not None:
        cmd_vel = cmd_vel_df["vel_x"].to_numpy()
        cmd_vel_t = cmd_vel_df.timestamp.to_numpy()
        
        cmd_vel_t = cmd_vel_t - t_offset
        cmd_start = np.where(cmd_vel_t >= 0)[0][0]
        cmd_end = np.where(cmd_vel_t <= t_end)[0][-1]

        cmd_vel_inds = np.arange(cmd_start, cmd_end)
        cmd_vel_t = cmd_vel_t[cmd_vel_inds]
        cmd_vel = cmd_vel[cmd_vel_inds]

    # plot x vs t and y vs t
    for i, axis in enumerate(["vel_x", "vel_y"]):

        # get poses of each data frame
        goal_vel, dlio_vel = goal_df[axis].to_numpy(), dlio_df[axis].to_numpy()

        # crop data to lowest end time and offset poses to start at 0
        goal_vel = goal_vel[goal_inds] - goal_vel[0]
        dlio_vel = dlio_vel[dlio_inds] - dlio_vel[0]

        # interpolate to align error plots
        if len(goal_t) >= len(dlio_t):
            dlio_interp = np.interp(goal_t, dlio_t, dlio_vel)
            err, err_t = dlio_interp - goal_vel, goal_t
        else:
            goal_interp = np.interp(dlio_t, goal_t, goal_vel)
            err, err_t = dlio_vel - goal_interp, dlio_t
        
        # plot x or y vs time
        axs[i, 0].plot(goal_t, goal_vel, "r", label="Goal")
        axs[i, 0].plot(dlio_t, dlio_vel, "b", label="DLIO")

        # if cmd_vel_df is not None and axis == "vel_x":
        #     axs[i, 0].plot(cmd_vel_t, cmd_vel, "--m", label="Command Velocity")

        axs[i, 0].set_ylabel(f"{axis} (m)")
        axs[i, 0].legend()
        axs[i, 0].set_xlabel("time (s)")
        axs[i, 0].set_title(f"{axis} from /goal and /dlio/odom_node/odom")
        axs[i, 0].grid(True)

        # plot error vs time
        axs[i, 1].plot(err_t, err, "g", label="Error (DLIO - Goal)")
        axs[i, 1].set_ylabel(f"{axis} error (m)")
        axs[i, 1].legend()
        axs[i, 1].set_xlabel("time (s)")
        axs[i, 1].set_title(f"{axis} error from /goal and /dlio/odom_node/odom")
        axs[i, 1].grid(True)

    # save figure
    plt.tight_layout()
    plt.savefig(plots_dir / "velocity.png")
    plt.close(fig)
