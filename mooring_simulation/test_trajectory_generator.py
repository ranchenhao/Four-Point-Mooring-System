#!/usr/bin/env python3
"""
Generate test trajectory using trajectory.py and save to file
Combines functionality from both generate_test_trajectory.py and test_trajectory.py
"""

import numpy as np
import matplotlib.pyplot as plt
import csv
import os
from environment.trajectory import TrajectoryGenerator

def generate_test_trajectory(output_dir="test_trajectory"):
    """Generate trajectory data and save to file, then plot it"""
    print("=== Generating Test Trajectory ===")
    
    # Create trajectory generator
    traj_gen = TrajectoryGenerator()
    
    # Generate time array with finer resolution (same as simulation timestep)
    dt = 0.1
    times = np.arange(0, traj_gen.total_trajectory_time + dt, dt)
    
    # Generate trajectory points
    trajectory = traj_gen.get_trajectory_array(times)
    
    # Create directory for results
    os.makedirs(output_dir, exist_ok=True)
    
    # Save trajectory data to CSV file
    csv_file = os.path.join(output_dir, "trajectory_data.csv")
    with open(csv_file, 'w', newline='') as f:
        writer = csv.writer(f)
        # Write header
        writer.writerow(['time(s)', 'x(m)', 'y(m)', 'theta(rad)', 'theta(deg)'])
        # Write data
        for i, t in enumerate(times):
            writer.writerow([
                f"{t:.3f}",
                f"{trajectory[i, 0]:.3f}",
                f"{trajectory[i, 1]:.3f}",
                f"{trajectory[i, 2]:.6f}",
                f"{np.rad2deg(trajectory[i, 2]):.3f}"
            ])
    
    print(f"Trajectory data saved to: {csv_file}")
    
    # Also save as a simple test_trajectory file (space-separated values)
    txt_file = os.path.join(output_dir, "test_trajectory.txt")
    with open(txt_file, 'w') as f:
        # Write header
        f.write("# time(s) x(m) y(m) theta(rad) theta(deg)\n")
        # Write data
        for i, t in enumerate(times):
            f.write(f"{t:.3f} {trajectory[i, 0]:.3f} {trajectory[i, 1]:.3f} {trajectory[i, 2]:.6f} {np.rad2deg(trajectory[i, 2]):.3f}\n")
    
    print(f"Test trajectory saved to: {txt_file}")
    
    # Create and save plot
    plt.figure(figsize=(12, 10))
    
    # Plot trajectory path
    plt.subplot(2, 2, 1)
    plt.plot(trajectory[:, 0], trajectory[:, 1], 'b-', linewidth=2)
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title('Vessel Trajectory Path')
    plt.grid(True, alpha=0.3)
    plt.axis('equal')
    
    # Plot X position over time
    plt.subplot(2, 2, 2)
    plt.plot(times, trajectory[:, 0], 'r-', linewidth=2)
    plt.xlabel('Time (s)')
    plt.ylabel('X Position (m)')
    plt.title('X Position vs Time')
    plt.grid(True, alpha=0.3)
    
    # Plot Y position over time
    plt.subplot(2, 2, 3)
    plt.plot(times, trajectory[:, 1], 'g-', linewidth=2)
    plt.xlabel('Time (s)')
    plt.ylabel('Y Position (m)')
    plt.title('Y Position vs Time')
    plt.grid(True, alpha=0.3)
    
    # Plot orientation over time
    plt.subplot(2, 2, 4)
    plt.plot(times, np.rad2deg(trajectory[:, 2]), 'm-', linewidth=2)
    plt.xlabel('Time (s)')
    plt.ylabel('Orientation (deg)')
    plt.title('Orientation vs Time')
    plt.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save plot
    plot_file = os.path.join(output_dir, "trajectory_plot.png")
    plt.savefig(plot_file, dpi=300, bbox_inches='tight')
    print(f"Trajectory plot saved to: {plot_file}")
    
    # Print summary statistics
    print("\n=== Trajectory Summary ===")
    print(f"Duration: {times[-1]:.1f} s")
    print(f"X range: {trajectory[:, 0].min():.1f} to {trajectory[:, 0].max():.1f} m")
    print(f"Y range: {trajectory[:, 1].min():.1f} to {trajectory[:, 1].max():.1f} m")
    print(f"Orientation range: {np.rad2deg(trajectory[:, 2]).min():.1f} to {np.rad2deg(trajectory[:, 2]).max():.1f} deg")
    
    # Calculate total path length
    dx = np.diff(trajectory[:, 0])
    dy = np.diff(trajectory[:, 1])
    total_length = np.sum(np.sqrt(dx**2 + dy**2))
    print(f"Total path length: {total_length:.1f} m")
    
    print(f"\nFiles saved in ./{output_dir}/:")
    print(f"  - trajectory_data.csv (CSV format)")
    print(f"  - test_trajectory.txt (space-separated values)")
    print(f"  - trajectory_plot.png (visualization)")
    
    return csv_file, txt_file, plot_file

def main():
    """Main function"""
    generate_test_trajectory()

if __name__ == "__main__":
    main()