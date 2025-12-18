#!/usr/bin/env python3
import numpy as np
import matplotlib.pyplot as plt

# Plot yaw and error between goal and dlio
def plot_yaw(goal_yaw_df, dlio_yaw_df, plots_dir, goal_yaw_rate_cmd_df = None, dlio_yaw_rate_df = None):

    # if goal_yaw_rate_cmd_df is not None:
    # fig, axs = plt.subplots(2, 2, figsize=(14, 8))
    fig, axs = plt.subplots(1, 2, figsize=(14, 4))
    # else:
    #     fig, axs = plt.subplots(1, 2, figsize=(14, 8))

    # get timestamps of each data frame
    goal_t, dlio_t = goal_yaw_df.timestamp.to_numpy(), dlio_yaw_df.timestamp.to_numpy()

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

    goal_t = goal_t[goal_inds]
    dlio_t = dlio_t[dlio_inds]

    # get yaws of each data frame
    goal_yaw = goal_yaw_df["yaw"].to_numpy()
    dlio_yaw = dlio_yaw_df["yaw"].to_numpy()

    # crop data to lowest end time and offset poses to start at 0
    goal_yaw = goal_yaw[goal_inds] - goal_yaw[0]
    dlio_yaw = dlio_yaw[dlio_inds] - dlio_yaw[0]

    goal_yaw *= 180 / np.pi
    dlio_yaw *= 180 / np.pi

    # interpolate to align error plots
    if len(goal_t) >= len(dlio_t):
        dlio_interp = np.interp(goal_t, dlio_t, dlio_yaw)
        err, err_t = dlio_interp - goal_yaw, goal_t
    else:
        goal_interp = np.interp(dlio_t, goal_t, goal_yaw)
        err, err_t = dlio_yaw - goal_interp, dlio_t
    
    # plot x or y vs time
    axs[0].plot(goal_t, goal_yaw, "r", label="Goal")
    axs[0].plot(dlio_t, dlio_yaw, "b", label="DLIO")
    axs[0].set_ylabel(f"yaw (deg)")
    axs[0].set_xlabel(f"time (s)")
    axs[0].legend()
    axs[0].set_title("Yaw desired (atan2(g.vy, g.vx)) and dlio odom yaw")
    axs[0].grid(True)

    # plot error vs time
    axs[1].plot(err_t, err, "g", label="Error (DLIO - Goal)")
    axs[1].set_ylabel(f"yaw error (deg)")
    axs[1].set_xlabel(f"time (s)")
    axs[1].legend()
    axs[1].set_title("Error Yaw desired (atan2(g.vy, g.vx)) and dlio odom yaw")
    axs[1].grid(True)


    # ### Plot Yaw Rate ###

    # # get timestamps of each data frame
    # if goal_yaw_rate_cmd_df is not None:
    #     goal_t, dlio_t = goal_yaw_rate_cmd_df.timestamp.to_numpy(), dlio_yaw_rate_df.timestamp.to_numpy()

    #     # subtract t offset so plots start at the same time
    #     t_offset = max(goal_t[0], dlio_t[0])
    #     goal_t, dlio_t = goal_t - t_offset, dlio_t - t_offset

    #     goal_start = np.where(goal_t >= 0)[0][0]
    #     dlio_start = np.where(dlio_t >= 0)[0][0]

    #     t_end = min(goal_t[-1], dlio_t[-1])

    #     goal_end = np.where(goal_t <= t_end)[0][-1]
    #     dlio_end = np.where(dlio_t <= t_end)[0][-1]

    #     goal_inds = np.arange(goal_start, goal_end)
    #     dlio_inds = np.arange(dlio_start, dlio_end)

    #     # goal_inds = np.linspace(goal_start, goal_inds[-1])
    #     goal_t = goal_t[goal_inds]
    #     dlio_t = dlio_t[dlio_inds]

    #     # if goal_yaw_rate_cmd_df is not None:
    #     goal_yaw_rate = goal_yaw_rate_cmd_df["yaw_rate"].to_numpy()
    #     dlio_yaw_rate = dlio_yaw_rate_df["yaw_rate"].to_numpy()

    #     # crop data to lowest end time and offset poses to start at 0
    #     goal_yaw_rate = goal_yaw_rate[goal_inds] - goal_yaw_rate[0]
    #     dlio_yaw_rate = dlio_yaw_rate[dlio_inds] - dlio_yaw_rate[0]

    #     # convert to degrees
    #     goal_yaw_rate *= 180 / np.pi
    #     dlio_yaw_rate *= 180 / np.pi

    #     # interpolate to align error plots
    #     if len(goal_t) >= len(dlio_t):
    #         dlio_interp = np.interp(goal_t, dlio_t, dlio_yaw_rate)
    #         err, err_t = dlio_interp - goal_yaw_rate, goal_t
    #     else:
    #         goal_interp = np.interp(dlio_t, goal_t, goal_yaw_rate)
    #         err, err_t = dlio_yaw_rate - goal_interp, dlio_t
        
    #     # plot x or y vs time
    #     axs[1, 0].plot(goal_t, goal_yaw_rate, "r", label="Commanded yaw")
    #     axs[1, 0].plot(dlio_t, dlio_yaw_rate, "--b", label="DLIO")
    #     axs[1, 0].set_ylabel(f"yaw rate (deg / s)")
    #     axs[1, 0].legend()
    #     axs[1, 0].grid(True)
    #     axs[1, 0].set_title("Yaw command (/cmd_vel_auto) and dlio odom yaw")

    #     # plot error vs time
    #     axs[1, 1].plot(err_t, err, "g", label="Error (DLIO - command)")
    #     axs[1, 1].set_ylabel(f"yaw rate error (deg / s)")
    #     axs[1, 1].legend()
    #     axs[1, 1].set_title("Error Yaw command (/cmd_vel_auto) and dlio odom yaw")
    #     axs[1, 1].grid(True)

    # save figure
    plt.tight_layout()
    plt.savefig(plots_dir / "yaw.png")
    plt.close(fig)
