"""
Simulation Animation Module
Visualize control process with animation
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Rectangle, FancyArrowPatch, Polygon
from matplotlib.collections import LineCollection
from pathlib import Path
from typing import Optional, Tuple
import csv


class SimulationAnimator:
    """Animation visualizer for simulation results"""
    
    def __init__(self, csv_path: str = None, simulation_name: str = "mooring_simulation"):
        """
        Initialize animator
        
        Args:
            csv_path: Path to simulation_log.csv
            simulation_name: Name for default path
        """
        if csv_path is None:
            results_dir = Path(f"results_{simulation_name}")
            csv_path = results_dir / "simulation_log.csv"
        
        self.csv_path = Path(csv_path)
        self._load_data()
        self._setup_figure()
    
    def _load_data(self):
        """Load simulation data from CSV"""
        if not self.csv_path.exists():
            raise FileNotFoundError(f"Data file not found: {self.csv_path}")
        
        with open(self.csv_path, 'r') as f:
            reader = csv.DictReader(f)
            rows = list(reader)
        
        self.time = np.array([float(r['time']) for r in rows])
        self.true_x = np.array([float(r['true_x']) for r in rows])
        self.true_y = np.array([float(r['true_y']) for r in rows])
        self.true_theta = np.array([float(r['true_theta']) for r in rows])
        
        self.est_x = np.array([float(r['est_x']) for r in rows])
        self.est_y = np.array([float(r['est_y']) for r in rows])
        self.est_theta = np.array([float(r['est_theta']) for r in rows])
        
        self.target_x = np.array([float(r['target_x']) for r in rows])
        self.target_y = np.array([float(r['target_y']) for r in rows])
        self.target_theta = np.array([float(r['target_theta']) for r in rows])
        
        self.fx = np.array([float(r['control_fx']) for r in rows])
        self.fy = np.array([float(r['control_fy']) for r in rows])
        self.mz = np.array([float(r['control_mz']) for r in rows])
        
        self.tension = np.array([
            [float(r['rope_tension_1']) for r in rows],
            [float(r['rope_tension_2']) for r in rows],
            [float(r['rope_tension_3']) for r in rows],
            [float(r['rope_tension_4']) for r in rows]
        ])
        
        self.motor_torque = np.array([
            [float(r['motor_torque_1']) for r in rows],
            [float(r['motor_torque_2']) for r in rows],
            [float(r['motor_torque_3']) for r in rows],
            [float(r['motor_torque_4']) for r in rows]
        ])
        
        self.error_x = np.array([float(r['error_x']) for r in rows])
        self.error_y = np.array([float(r['error_y']) for r in rows])
        self.error_theta = np.array([float(r['error_theta']) for r in rows])
        
        self.tracking_error_x = np.array([float(r['tracking_error_x']) for r in rows])
        self.tracking_error_y = np.array([float(r['tracking_error_y']) for r in rows])
        self.tracking_error_theta = np.array([float(r['tracking_error_theta']) for r in rows])
        
        self.n_frames = len(self.time)
        
        self.anchor_positions = np.array([
            [-75, -75],
            [75, -75],
            [-75, 75],
            [75, 75]
        ])
        
        vessel_params = type('VesselParams', (), {
            'length': 25.0,
            'width': 10.0,
            'corners': np.array([
                [-12.5, -5],
                [12.5, -5],
                [12.5, 5],
                [-12.5, 5]
            ])
        })()
        self.vessel_params = vessel_params
        
        print(f"Loaded {self.n_frames} frames from {self.csv_path}")
    
    def _setup_figure(self):
        """Setup figure and axes"""
        self.fig = plt.figure(figsize=(16, 10))
        self.fig.suptitle('Mooring Simulation Animation', fontsize=14, fontweight='bold')
        
        gs = self.fig.add_gridspec(2, 2, width_ratios=[2, 1], height_ratios=[2, 1])
        
        self.ax_main = self.fig.add_subplot(gs[0, 0])
        self.ax_error_xy = self.fig.add_subplot(gs[1, 0])
        self.ax_error_theta = self.fig.add_subplot(gs[1, 1])
        self.ax_tension = self.fig.add_subplot(gs[0, 1])
        
        self._setup_axes()
    
    def _setup_axes(self):
        """Configure axes properties"""
        self.ax_main.set_xlim(-100, 100)
        self.ax_main.set_ylim(-100, 100)
        self.ax_main.set_aspect('equal')
        self.ax_main.set_xlabel('X (m)')
        self.ax_main.set_ylabel('Y (m)')
        self.ax_main.set_title('Vessel Position & Rope Forces')
        self.ax_main.grid(True, alpha=0.3)
        
        for anchor in self.anchor_positions:
            self.ax_main.plot(anchor[0], anchor[1], 'k^', markersize=12, markeredgecolor='gray')
        self.ax_main.plot([], [], 'k^', markersize=12, markeredgecolor='gray', label='Anchor')
        
        self.ax_main.plot([], [], 'g*', markersize=15, label='Target')
        self.ax_main.plot([], [], 'b-', linewidth=1, alpha=0.5, label='True')
        self.ax_main.plot([], [], 'r--', linewidth=1, alpha=0.5, label='Estimated')
        self.ax_main.legend(loc='upper right', fontsize=8)
        
        t_min, t_max = self.time[0], self.time[-1]
        
        e_xlim = (t_min, t_max)
        e_x_range = self.error_x.max() - self.error_x.min()
        e_ylim = (self.error_x.min() - e_x_range*0.1, self.error_x.max() + e_x_range*0.1)
        self.ax_error_xy.set_xlim(e_xlim)
        self.ax_error_xy.set_ylim(e_ylim)
        self.ax_error_xy.set_xlabel('Time (s)')
        self.ax_error_xy.set_ylabel('Position Error (m)')
        self.ax_error_xy.set_title('Estimation Error (X, Y)')
        self.ax_error_xy.plot([], [], 'b-', linewidth=1.5, label='X error')
        self.ax_error_xy.plot([], [], 'r-', linewidth=1.5, label='Y error')
        self.ax_error_xy.legend(fontsize=8)
        self.ax_error_xy.grid(True, alpha=0.3)
        
        e_th_range = np.rad2deg(self.error_theta.max()) - np.rad2deg(self.error_theta.min())
        self.ax_error_theta.set_xlim(t_min, t_max)
        self.ax_error_theta.set_ylim(np.rad2deg(self.error_theta.min()) - e_th_range*0.1, 
                                      np.rad2deg(self.error_theta.max()) + e_th_range*0.1)
        self.ax_error_theta.set_xlabel('Time (s)')
        self.ax_error_theta.set_ylabel('Angle Error (deg)')
        self.ax_error_theta.set_title('Attitude Error')
        self.ax_error_theta.grid(True, alpha=0.3)
        
        tens_max = self.tension.max() / 1000 * 1.1
        self.ax_tension.set_xlim(0, 5)
        self.ax_tension.set_ylim(0, tens_max)
        self.ax_tension.set_xticks([1, 2, 3, 4])
        self.ax_tension.set_xticklabels(['Rope 1', 'Rope 2', 'Rope 3', 'Rope 4'])
        self.ax_tension.set_ylabel('Tension (kN)')
        self.ax_tension.set_title('Rope Tensions')
        self.ax_tension.grid(True, alpha=0.3, axis='y')
        
        plt.tight_layout()
    
    def _get_corners(self, x: float, y: float, theta: float) -> np.ndarray:
        """Get vessel corner positions"""
        corners = self.vessel_params.corners.copy()
        cos_t = np.cos(theta)
        sin_t = np.sin(theta)
        R = np.array([[cos_t, -sin_t], [sin_t, cos_t]])
        rotated = (R @ corners.T).T
        return rotated + np.array([x, y])
    
    def _get_tension_color(self, tension: float, max_tension: float = 50000.0) -> Tuple[float, float, float]:
        """Get color based on tension value"""
        ratio = min(tension / max_tension, 1.0)
        return plt.cm.coolwarm(ratio)
    
    def _create_vessel_patch(self, corners: np.ndarray) -> Polygon:
        """Create vessel polygon patch"""
        return Polygon(corners, closed=True, facecolor='lightblue', 
                       edgecolor='darkblue', linewidth=2, alpha=0.7)
    
    def _create_rope_arrow(self, start: np.ndarray, end: np.ndarray, 
                           tension: float, max_tension: float = 50000.0) -> FancyArrowPatch:
        """Create rope with force arrow"""
        color = self._get_tension_color(tension, max_tension)
        
        mid = (start + end) / 2
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = np.sqrt(dx**2 + dy**2)
        
        if length > 0:
            arrow_len = 5 + 15 * tension / max_tension
            arrow_dx = dx / length * arrow_len
            arrow_dy = dy / length * arrow_len
            
            arrow = FancyArrowPatch(
                start=mid, end=mid + np.array([arrow_dx, arrow_dy]),
                arrowstyle='->', mutation_scale=12,
                color=color, linewidth=2, zorder=5
            )
            return arrow
        return None
    
    def init_animation(self):
        """Initialize animation elements"""
        self.vessel_patch = self._create_vessel_patch(self._get_corners(0, 0, 0))
        self.ax_main.add_patch(self.vessel_patch)
        
        self.rope_lines = []
        for _ in range(4):
            line, = self.ax_main.plot([], [], 'b-', linewidth=1.5, alpha=0.6)
            self.rope_lines.append(line)
        
        self.target_marker, = self.ax_main.plot([], [], 'g*', markersize=15)
        
        self.true_traj, = self.ax_main.plot([], [], 'b-', linewidth=1, alpha=0.5)
        self.est_traj, = self.ax_main.plot([], [], 'r--', linewidth=1, alpha=0.5)
        
        self.time_text = self.ax_main.text(0.02, 0.98, '', transform=self.ax_main.transAxes,
                                           verticalalignment='top', fontsize=10,
                                           bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        self.error_line_x, = self.ax_error_xy.plot([], [], 'b-', linewidth=1.5)
        self.error_line_y, = self.ax_error_xy.plot([], [], 'r-', linewidth=1.5)
        
        self.error_theta_line, = self.ax_error_theta.plot([], [], 'g-', linewidth=1.5)
        
        colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728']
        self.tension_bars = self.ax_tension.bar([1, 2, 3, 4], [0, 0, 0, 0], color=colors, width=0.6, alpha=0.8)
        
        e_x_range = self.error_x.max() - self.error_x.min()
        e_ylim = (self.error_x.min() - e_x_range*0.1, self.error_x.max() + e_x_range*0.1)
        self.ax_error_xy.set_ylim(e_ylim)
        
        e_th_range = np.rad2deg(self.error_theta.max()) - np.rad2deg(self.error_theta.min())
        self.ax_error_theta.set_ylim(np.rad2deg(self.error_theta.min()) - e_th_range*0.1, 
                                      np.rad2deg(self.error_theta.max()) + e_th_range*0.1)
        
        tens_max = self.tension.max() / 1000 * 1.1
        self.ax_tension.set_ylim(0, tens_max)
        
        return [self.vessel_patch] + self.rope_lines + [self.target_marker, 
                self.true_traj, self.est_traj, self.time_text]
    
    def update_animation(self, frame: int):
        """Update animation for each frame"""
        current_time = self.time[frame]
        
        x = self.true_x[frame]
        y = self.true_y[frame]
        theta = self.true_theta[frame]
        
        corners = self._get_corners(x, y, theta)
        self.vessel_patch.set_xy(corners)
        
        rope_to_anchor = [0, 1, 3, 2]
        
        for i in range(4):
            corner = corners[i]
            anchor = self.anchor_positions[rope_to_anchor[i]]
            
            self.rope_lines[i].set_data([corner[0], anchor[0]], [corner[1], anchor[1]])
            self.rope_lines[i].set_color(self._get_tension_color(self.tension[i, frame]))
        
        self.target_marker.set_data([self.target_x[frame]], [self.target_y[frame]])
        
        self.true_traj.set_data(self.true_x[:frame+1], self.true_y[:frame+1])
        self.est_traj.set_data(self.est_x[:frame+1], self.est_y[:frame+1])
        
        self.time_text.set_text(f'Time: {current_time:.1f}s\n'
                                f'X: {x:.2f}m  Y: {y:.2f}m\n'
                                f'θ: {np.rad2deg(theta):.1f}°\n'
                                f'Tracking Err: {np.sqrt(self.tracking_error_x[frame]**2 + self.tracking_error_y[frame]**2):.2f}m')
        
        self.error_line_x.set_data(self.time[:frame+1], self.error_x[:frame+1])
        self.error_line_y.set_data(self.time[:frame+1], self.error_y[:frame+1])
        self.error_theta_line.set_data(self.time[:frame+1], np.rad2deg(self.error_theta[:frame+1]))
        
        for i in range(4):
            self.tension_bars[i].set_height(self.tension[i, frame] / 1000)
        
        return [self.vessel_patch] + self.rope_lines + [self.target_marker,
                self.true_traj, self.est_traj, self.time_text, self.error_line_x, self.error_line_y,
                self.error_theta_line] + list(self.tension_bars)
    
    def animate(self, fps: int = 10, save_path: str = None, dpi: int = 100):
        """
        Create and display/save animation
        
        Args:
            fps: Frames per second
            save_path: Path to save video (None to display only)
            dpi: Resolution for saved video
        """
        interval = 1000 / fps
        
        ani = animation.FuncAnimation(
            self.fig, self.update_animation, frames=self.n_frames,
            init_func=self.init_animation, interval=interval, blit=True
        )
        
        if save_path:
            print(f"Saving animation to {save_path}...")
            ani.save(save_path, writer='ffmpeg', dpi=dpi)
            print("Animation saved!")
        else:
            plt.show()
    
    def animate_interactive(self, fps: int = 10):
        """
        Create interactive animation with slider
        
        Args:
            fps: Frames per second
        """
        from matplotlib.widgets import Slider, Button
        
        self.init_animation()
        
        ax_slider = self.fig.add_axes([0.2, 0.02, 0.6, 0.03])
        slider = Slider(ax_slider, 'Frame', 0, self.n_frames - 1, valinit=0, valfmt='%d')
        
        ax_play = self.fig.add_axes([0.85, 0.02, 0.1, 0.03])
        btn_play = Button(ax_play, 'Play')
        
        self.playing = False
        self.current_frame = 0
        
        def update(val):
            frame = int(slider.val)
            self.current_frame = frame
            self.update_animation(frame)
            self.fig.canvas.draw_idle()
        
        slider.on_changed(update)
        
        def play(event):
            self.playing = not self.playing
            btn_play.label.set_text('Pause' if self.playing else 'Play')
        
        btn_play.on_clicked(play)
        
        def update_loop():
            if self.playing:
                self.current_frame = (self.current_frame + 1) % self.n_frames
                slider.set_val(self.current_frame)
                self.fig.canvas.after(1000 // fps, update_loop)
        
        import threading
        thread = threading.Thread(target=update_loop)
        thread.daemon = True
        thread.start()
        
        plt.show()


def create_animation(csv_path: str = None, simulation_name: str = "mooring_simulation",
                     fps: int = 10, save_path: str = None):
    """
    Convenience function to create animation
    
    Args:
        csv_path: Path to CSV file
        simulation_name: Default simulation name
        fps: Animation frame rate
        save_path: Path to save animation (None for display)
    """
    animator = SimulationAnimator(csv_path, simulation_name)
    animator.animate(fps=fps, save_path=save_path)


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='Simulation Animation')
    parser.add_argument('--name', type=str, default='mooring_simulation', help='Simulation name')
    parser.add_argument('--fps', type=int, default=100, help='Frames per second')
    parser.add_argument('--save', type=str, default=None, help='Save path (e.g., animation.mp4)')
    parser.add_argument('--interactive', action='store_true', help='Interactive mode with slider')
    
    args = parser.parse_args()
    
    if args.interactive:
        animator = SimulationAnimator(simulation_name=args.name)
        animator.animate_interactive(fps=args.fps)
    else:
        create_animation(simulation_name=args.name, fps=args.fps, save_path=args.save)