"""
Results visualization module
Plot various charts for simulation results
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import warnings
from typing import Dict, List, Tuple
from pathlib import Path

warnings.filterwarnings('ignore', category=UserWarning, module='matplotlib')

class SimulationVisualizer:
    """Simulation result visualization class"""
    
    def __init__(self, simulation_name: str = "mooring_simulation"):
        """
        Initialize visualizer
        
        Args:
            simulation_name: simulation name
        """
        self.simulation_name = simulation_name
        self.results_dir = Path(f"results_{simulation_name}")
        
        plt.rcParams['font.sans-serif'] = ['DejaVu Sans']
        plt.rcParams['axes.unicode_minus'] = False
        
        print(f"Visualizer initialized, results directory: {self.results_dir}")
    
    def plot_trajectory_comparison(self, true_trajectory: np.ndarray, 
                                  estimated_trajectory: np.ndarray, 
                                  target_trajectory: np.ndarray,
                                  anchor_positions: np.ndarray):
        """
        Plot trajectory comparison
        
        Args:
            true_trajectory: true trajectory
            estimated_trajectory: estimated trajectory
            target_trajectory: target trajectory
            anchor_positions: anchor positions
        """
        fig, ax = plt.subplots(figsize=(12, 10))
        
        ax.plot(true_trajectory[:, 0], true_trajectory[:, 1], 'b-', 
                linewidth=2, label='True Trajectory')
        ax.plot(estimated_trajectory[:, 0], estimated_trajectory[:, 1], 'r--', 
                linewidth=2, label='Estimated Trajectory')
        ax.plot(target_trajectory[:, 0], target_trajectory[:, 1], 'g:', 
                linewidth=2, label='Target Trajectory')
        
        for i, anchor in enumerate(anchor_positions):
            ax.plot(anchor[0], anchor[1], 'ks', markersize=10, 
                   label=f'Anchor{i+1}' if i == 0 else '')
        
        vessel_rect = patches.Rectangle((-12.5, -5), 25, 10, 
                                     linewidth=2, edgecolor='black', 
                                     facecolor='lightgray', alpha=0.7)
        ax.add_patch(vessel_rect)
        
        ax.set_xlabel('X Position (m)')
        ax.set_ylabel('Y Position (m)')
        ax.set_title('Vessel Trajectory Comparison')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.axis('equal')
        
        ax.legend(loc='upper right')
        
        plt.savefig(self.results_dir / 'trajectory_comparison.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Trajectory comparison plot saved")
    
    def plot_position_error(self, time_array: np.ndarray, position_error: np.ndarray):
        """
        Plot position error
        
        Args:
            time_array: time array
            position_error: position error array [δx, δy, δθ]
        """
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10))
        
        ax1.plot(time_array, position_error[:, 0], 'b-', linewidth=2)
        ax1.set_ylabel('X Position Error (m)')
        ax1.set_title('Position Estimation Error')
        ax1.grid(True, alpha=0.3)
        
        ax2.plot(time_array, position_error[:, 1], 'r-', linewidth=2)
        ax2.set_ylabel('Y Position Error (m)')
        ax2.grid(True, alpha=0.3)
        
        ax3.plot(time_array, np.rad2deg(position_error[:, 2]), 'g-', linewidth=2)
        ax3.set_xlabel('Time (s)')
        ax3.set_ylabel('Attitude Error (deg)')
        ax3.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'position_error.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Position error plot saved")
    
    def plot_attitude_comparison(self, time_array: np.ndarray, true_theta: np.ndarray, 
                               estimated_theta: np.ndarray):
        """
        Plot attitude comparison
        
        Args:
            time_array: time array
            true_theta: true attitude angle
            estimated_theta: estimated attitude angle
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        ax.plot(time_array, np.rad2deg(true_theta), 'b-', 
                linewidth=2, label='True Attitude')
        ax.plot(time_array, np.rad2deg(estimated_theta), 'r--', 
                linewidth=2, label='Estimated Attitude')
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Attitude Angle (deg)')
        ax.set_title('Attitude Angle Comparison')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'attitude_comparison.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Attitude comparison plot saved")
    
    def plot_rope_tensions(self, time_array: np.ndarray, tensions: np.ndarray):
        """
        Plot rope tensions
        
        Args:
            time_array: time array
            tensions: tension array [4, N]
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        colors = ['b', 'r', 'g', 'm']
        labels = ['Rope 1', 'Rope 2', 'Rope 3', 'Rope 4']
        
        tensions_t = tensions.T
        
        for i in range(4):
            ax.plot(time_array, tensions_t[i], colors[i], 
                   linewidth=2, label=labels[i])
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Tension (N)')
        ax.set_title('Four Rope Tension Variations')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        ax.axhline(y=50000, color='k', linestyle='--', alpha=0.5, label='Maximum Tension')
        ax.legend()
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'rope_tensions.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Rope tensions plot saved")
    
    def plot_motor_torques(self, time_array: np.ndarray, torques: np.ndarray):
        """
        Plot motor torques
        
        Args:
            time_array: time array
            torques: torque array [4, N]
        """
        fig, ax = plt.subplots(figsize=(12, 6))
        
        colors = ['b', 'r', 'g', 'm']
        labels = ['Motor 1', 'Motor 2', 'Motor 3', 'Motor 4']
        
        for i in range(4):
            ax.plot(time_array, torques[i], colors[i], 
                   linewidth=2, label=labels[i])
        
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Torque (N·m)')
        ax.set_title('Four Motor Torque Variations')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'motor_torques.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Motor torques plot saved")
    
    def plot_pid_outputs(self, time_array: np.ndarray, pid_outputs: Dict):
        """
        Plot PID control outputs
        
        Args:
            time_array: time array
            pid_outputs: PID output dictionary
        """
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10))
        
        if 'x' in pid_outputs:
            x_output = pid_outputs['x']
            ax1.plot(time_array, x_output['P'], 'b-', label='P term', alpha=0.7)
            ax1.plot(time_array, x_output['I'], 'r-', label='I term', alpha=0.7)
            ax1.plot(time_array, x_output['D'], 'g-', label='D term', alpha=0.7)
            ax1.plot(time_array, x_output['output'], 'k-', label='Total output', linewidth=2)
            ax1.set_ylabel('X-direction Force (N)')
            ax1.set_title('X-direction PID Control Output')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
        
        if 'y' in pid_outputs:
            y_output = pid_outputs['y']
            ax2.plot(time_array, y_output['P'], 'b-', label='P term', alpha=0.7)
            ax2.plot(time_array, y_output['I'], 'r-', label='I term', alpha=0.7)
            ax2.plot(time_array, y_output['D'], 'g-', label='D term', alpha=0.7)
            ax2.plot(time_array, y_output['output'], 'k-', label='Total output', linewidth=2)
            ax2.set_ylabel('Y-direction Force (N)')
            ax2.set_title('Y-direction PID Control Output')
            ax2.legend()
            ax2.grid(True, alpha=0.3)
        
        if 'theta' in pid_outputs:
            theta_output = pid_outputs['theta']
            ax3.plot(time_array, theta_output['P'], 'b-', label='P term', alpha=0.7)
            ax3.plot(time_array, theta_output['I'], 'r-', label='I term', alpha=0.7)
            ax3.plot(time_array, theta_output['D'], 'g-', label='D term', alpha=0.7)
            ax3.plot(time_array, theta_output['output'], 'k-', label='Total output', linewidth=2)
            ax3.set_xlabel('Time (s)')
            ax3.set_ylabel('Attitude Torque (N·m)')
            ax3.set_title('Attitude PID Control Output')
            ax3.legend()
            ax3.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'pid_outputs.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("PID control output plot saved")
    
    def plot_estimation_performance(self, time_array: np.ndarray, estimation_data: Dict):
        """
        Plot estimation performance
        
        Args:
            time_array: time array
            estimation_data: estimation data dictionary
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
        
        if 'position_error' in estimation_data:
            pos_error = estimation_data['position_error']
            ax1.plot(time_array, pos_error[:, 0], 'b-', label='X error', linewidth=2)
            ax1.plot(time_array, pos_error[:, 1], 'r-', label='Y error', linewidth=2)
            ax1.set_ylabel('Position Error (m)')
            ax1.set_title('Position Estimation Error')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
        
        if 'attitude_error' in estimation_data:
            att_error = estimation_data['attitude_error']
            ax2.plot(time_array, np.rad2deg(att_error), 'g-', linewidth=2)
            ax2.set_xlabel('Time (s)')
            ax2.set_ylabel('Attitude Error (deg)')
            ax2.set_title('Attitude Estimation Error')
            ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'estimation_performance.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Estimation performance plot saved")
    
    def plot_energy_analysis(self, time_array: np.ndarray, energy_data: Dict):
        """
        Plot energy analysis
        
        Args:
            time_array: time array
            energy_data: energy data dictionary
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
        
        if 'kinetic' in energy_data:
            ax1.plot(time_array, energy_data['kinetic'], 'b-', label='Kinetic', linewidth=2)
        if 'potential' in energy_data:
            ax1.plot(time_array, energy_data['potential'], 'r-', label='Potential', linewidth=2)
        if 'total' in energy_data:
            ax1.plot(time_array, energy_data['total'], 'k-', label='Total', linewidth=2)
        
        ax1.set_ylabel('Energy (J)')
        ax1.set_title('System Energy Analysis')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        
        if 'total' in energy_data:
            energy_rate = np.gradient(energy_data['total'], time_array)
            ax2.plot(time_array, energy_rate, 'g-', linewidth=2)
        
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Energy Rate (J/s)')
        ax2.set_title('Energy Change Rate')
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'energy_analysis.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Energy analysis plot saved")
    
    def create_summary_report(self, simulation_stats: Dict):
        """
        Create summary report
        
        Args:
            simulation_stats: simulation statistics
        """
        fig, axes = plt.subplots(2, 3, figsize=(18, 12))
        
        if 'position' in simulation_stats:
            pos_stats = simulation_stats['position']
            axes[0, 0].bar(['Mean', 'Std', 'Max'], 
                          [pos_stats['mean'], pos_stats['std'], pos_stats['max']])
            axes[0, 0].set_title('Position Error Statistics')
            axes[0, 0].set_ylabel('Error (m)')
        
        if 'control' in simulation_stats:
            control_stats = simulation_stats['control']
            axes[0, 1].bar(['Mean', 'Std', 'Max'], 
                          [control_stats['mean'], control_stats['std'], control_stats['max']])
            axes[0, 1].set_title('Control Output Statistics')
            axes[0, 1].set_ylabel('Control (N)')
        
        if 'estimation' in simulation_stats:
            est_stats = simulation_stats['estimation']
            axes[0, 2].bar(['Mean', 'Std', 'Max'], 
                          [est_stats['mean'], est_stats['std'], est_stats['max']])
            axes[0, 2].set_title('Estimation Error Statistics')
            axes[0, 2].set_ylabel('Error (m)')
        
        if 'energy' in simulation_stats:
            energy_stats = simulation_stats['energy']
            axes[1, 0].bar(['Mean', 'Std', 'Max'], 
                          [energy_stats['mean'], energy_stats['std'], energy_stats['max']])
            axes[1, 0].set_title('System Energy Statistics')
            axes[1, 0].set_ylabel('Energy (J)')
        
        if 'tensions' in simulation_stats:
            tensions_stats = simulation_stats['tensions']
            axes[1, 1].bar(['Rope 1', 'Rope 2', 'Rope 3', 'Rope 4'], 
                          tensions_stats['mean'])
            axes[1, 1].set_title('Average Rope Tension')
            axes[1, 1].set_ylabel('Tension (N)')
        
        performance_metrics = []
        performance_values = []
        
        if 'position' in simulation_stats:
            performance_metrics.append('Position Accuracy')
            performance_values.append(1.0 / (simulation_stats['position']['mean'] + 1e-6))
        
        if 'estimation' in simulation_stats:
            performance_metrics.append('Estimation Accuracy')
            performance_values.append(1.0 / (simulation_stats['estimation']['mean'] + 1e-6))
        
        if len(performance_metrics) > 0:
            axes[1, 2].bar(performance_metrics, performance_values)
            axes[1, 2].set_title('System Performance Overview')
            axes[1, 2].set_ylabel('Performance Metric')
        
        plt.tight_layout()
        plt.savefig(self.results_dir / 'summary_report.png', dpi=300, bbox_inches='tight')
        plt.close()
        
        print("Summary report saved")

def test_visualizer():
    """Test visualizer"""
    print("=== Visualizer Test ===")
    
    visualizer = SimulationVisualizer("test_simulation")
    
    time_array = np.linspace(0, 100, 1000)
    
    true_trajectory = np.column_stack([
        time_array * 0.5,
        np.sin(time_array * 0.1) * 10
    ])
    
    estimated_trajectory = true_trajectory + np.random.normal(0, 0.5, true_trajectory.shape)
    target_trajectory = np.column_stack([
        np.mod(time_array * 0.5, 20) - 10,
        np.mod(time_array * 0.05, 20) - 10
    ])
    
    anchor_positions = np.array([
        [-75, -75, -10],
        [75, -75, -10],
        [-75, 75, -10],
        [75, 75, -10]
    ])
    
    visualizer.plot_trajectory_comparison(true_trajectory, estimated_trajectory, 
                                       target_trajectory, anchor_positions)
    
    position_error = np.random.normal(0, 0.5, (1000, 3))
    visualizer.plot_position_error(time_array, position_error)
    
    true_theta = np.sin(time_array * 0.1)
    estimated_theta = true_theta + np.random.normal(0, 0.01, len(time_array))
    visualizer.plot_attitude_comparison(time_array, true_theta, estimated_theta)
    
    tensions = np.random.uniform(10000, 40000, (4, 1000))
    visualizer.plot_rope_tensions(time_array, tensions)
    
    torques = np.random.uniform(100, 800, (4, 1000))
    visualizer.plot_motor_torques(time_array, torques)
    
    pid_outputs = {
        'x': {
            'P': np.random.normal(2000, 500, 1000),
            'I': np.random.normal(500, 200, 1000),
            'D': np.random.normal(1000, 300, 1000),
            'output': np.random.normal(3500, 1000, 1000)
        },
        'y': {
            'P': np.random.normal(1500, 400, 1000),
            'I': np.random.normal(400, 150, 1000),
            'D': np.random.normal(800, 250, 1000),
            'output': np.random.normal(2700, 800, 1000)
        },
        'theta': {
            'P': np.random.normal(15000, 3000, 1000),
            'I': np.random.normal(2000, 500, 1000),
            'D': np.random.normal(10000, 2000, 1000),
            'output': np.random.normal(27000, 5000, 1000)
        }
    }
    visualizer.plot_pid_outputs(time_array, pid_outputs)
    
    print("All test charts generated")

if __name__ == "__main__":
    test_visualizer()