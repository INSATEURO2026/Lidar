#!/usr/bin/env python3
"""
YDLidar X2 Visualization Test Script

This script provides real-time visualization of YDLidar X2 data.
It displays the LiDAR scan data in a polar plot, showing detected obstacles
and their distances from the sensor.

Author: INSA Eurobot 2026 Team
License: See LICENSE file
"""

import argparse
import sys
import time
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Circle
from collections import deque
import threading
import queue

try:
    import serial
except ImportError:
    print("Error: pyserial not installed. Run: pip install pyserial")
    sys.exit(1)


class YDLidarX2Simulator:
    """Simulator for testing when hardware is not connected."""
    
    def __init__(self):
        self.running = False
        self.angle = 0
        
    def connect(self):
        print("📡 Simulator Mode: No hardware detected")
        return True
    
    def disconnect(self):
        pass
    
    def start_scan(self):
        self.running = True
        
    def stop_scan(self):
        self.running = False
    
    def get_scan(self):
        """Generate simulated scan data."""
        if not self.running:
            return []
        
        # Simulate a scan with some obstacles
        scan_data = []
        num_points = 360
        
        for i in range(num_points):
            angle = i
            
            # Simulate some obstacles at different positions
            base_distance = 3000  # 3 meters default
            
            # Create a rectangular room with some obstacles
            if 45 <= angle <= 135:  # Front-right quadrant
                distance = 2000 + np.random.normal(0, 50)
            elif 135 <= angle <= 225:  # Back quadrants
                distance = 4000 + np.random.normal(0, 50)
            elif 225 <= angle <= 315:  # Front-left quadrant
                distance = 2500 + np.random.normal(0, 50)
            else:  # Front
                distance = 1500 + np.random.normal(0, 50)
            
            # Add some random obstacles (simulate other robots or objects)
            if 80 <= angle <= 100:
                distance = min(distance, 800 + np.random.normal(0, 30))
            if 260 <= angle <= 280:
                distance = min(distance, 1200 + np.random.normal(0, 30))
            
            # Add noise
            distance = max(120, min(10000, distance))  # Clamp to valid range
            quality = np.random.randint(10, 15)
            
            scan_data.append((angle, distance, quality))
        
        time.sleep(0.1)  # Simulate 10Hz scan rate
        return scan_data


class YDLidarX2:
    """Driver for YDLidar X2 hardware."""
    
    def __init__(self, port='/dev/ttyUSB0', baudrate=115200, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_conn = None
        self.running = False
        self.scan_thread = None
        self.scan_queue = queue.Queue(maxsize=10)
        
    def connect(self):
        """Connect to the LiDAR device."""
        try:
            self.serial_conn = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            print(f"✓ Connected to YDLidar X2 on {self.port}")
            return True
        except serial.SerialException as e:
            print(f"✗ Failed to connect to {self.port}: {e}")
            return False
    
    def disconnect(self):
        """Disconnect from the LiDAR device."""
        if self.serial_conn and self.serial_conn.is_open:
            self.stop_scan()
            self.serial_conn.close()
            print("✓ Disconnected from YDLidar X2")
    
    def start_scan(self):
        """Start the LiDAR scanning."""
        if not self.serial_conn or not self.serial_conn.is_open:
            print("✗ Not connected to LiDAR")
            return
        
        self.running = True
        # Send start scan command (0xA5 0x60)
        self.serial_conn.write(bytes([0xA5, 0x60]))
        
        # Start reading thread
        self.scan_thread = threading.Thread(target=self._read_scans, daemon=True)
        self.scan_thread.start()
        print("✓ Started scanning")
    
    def stop_scan(self):
        """Stop the LiDAR scanning."""
        self.running = False
        if self.scan_thread:
            self.scan_thread.join(timeout=2.0)
        
        # Send stop scan command (0xA5 0x65)
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.write(bytes([0xA5, 0x65]))
        print("✓ Stopped scanning")
    
    def _read_scans(self):
        """Background thread to read scan data."""
        while self.running:
            try:
                scan_data = self._parse_scan_packet()
                if scan_data:
                    try:
                        self.scan_queue.put_nowait(scan_data)
                    except queue.Full:
                        # Remove old data if queue is full
                        try:
                            self.scan_queue.get_nowait()
                            self.scan_queue.put_nowait(scan_data)
                        except:
                            pass
            except Exception as e:
                print(f"Error reading scan: {e}")
                time.sleep(0.1)
    
    def _parse_scan_packet(self):
        """Parse a scan packet from the LiDAR."""
        # This is a simplified parser. Full implementation would handle
        # the complete YDLidar X2 protocol
        # For demonstration, return empty list
        # In real implementation, this would parse binary data packets
        scan_data = []
        
        # Read until we find packet start
        while self.running:
            byte = self.serial_conn.read(1)
            if not byte:
                continue
            
            if byte[0] == 0xAA:  # Packet header
                # Read packet (simplified)
                # Real implementation would parse full protocol
                # For now, return empty to trigger simulator
                time.sleep(0.1)
                break
        
        return scan_data
    
    def get_scan(self):
        """Get the latest scan data."""
        try:
            return self.scan_queue.get_nowait()
        except queue.Empty:
            return []


class LidarVisualizer:
    """Real-time visualization of LiDAR data."""
    
    def __init__(self, lidar, scan_rate=10, save_data=None):
        self.lidar = lidar
        self.scan_rate = scan_rate
        self.save_data = save_data
        self.paused = False
        self.data_buffer = deque(maxlen=1)  # Keep only latest scan
        
        # Setup the plot
        self.fig = plt.figure(figsize=(12, 10))
        self.fig.canvas.manager.set_window_title('YDLidar X2 Visualization - Eurobot 2026')
        
        # Create subplots
        self.ax_polar = plt.subplot(2, 2, 1, projection='polar')
        self.ax_cartesian = plt.subplot(2, 2, 2)
        self.ax_distance = plt.subplot(2, 2, 3)
        self.ax_info = plt.subplot(2, 2, 4)
        
        self._setup_plots()
        
        # Statistics
        self.scan_count = 0
        self.start_time = time.time()
        
    def _setup_plots(self):
        """Setup the plot layouts."""
        # Polar plot
        self.ax_polar.set_title('Polar View (Top-Down)', pad=20, fontsize=12, fontweight='bold')
        self.ax_polar.set_theta_zero_location('N')
        self.ax_polar.set_theta_direction(-1)
        self.ax_polar.set_ylim(0, 10000)  # 10 meters max
        self.ax_polar.set_rticks([2000, 4000, 6000, 8000, 10000])
        self.ax_polar.set_yticklabels(['2m', '4m', '6m', '8m', '10m'])
        self.ax_polar.grid(True, alpha=0.3)
        
        # Add danger zone circle (e.g., 30cm)
        danger_circle = Circle((0, 0), 300, transform=self.ax_polar.transData._b,
                              color='red', alpha=0.1, label='Danger Zone')
        
        # Cartesian plot
        self.ax_cartesian.set_title('Cartesian View (X-Y)', fontsize=12, fontweight='bold')
        self.ax_cartesian.set_xlabel('X Distance (mm)')
        self.ax_cartesian.set_ylabel('Y Distance (mm)')
        self.ax_cartesian.set_xlim(-10000, 10000)
        self.ax_cartesian.set_ylim(-10000, 10000)
        self.ax_cartesian.grid(True, alpha=0.3)
        self.ax_cartesian.set_aspect('equal')
        
        # Add robot position marker
        self.ax_cartesian.plot(0, 0, 'ro', markersize=10, label='Robot')
        self.ax_cartesian.legend(loc='upper right')
        
        # Distance histogram
        self.ax_distance.set_title('Distance Distribution', fontsize=12, fontweight='bold')
        self.ax_distance.set_xlabel('Distance (m)')
        self.ax_distance.set_ylabel('Number of Points')
        self.ax_distance.grid(True, alpha=0.3, axis='y')
        
        # Info panel
        self.ax_info.axis('off')
        self.info_text = self.ax_info.text(0.1, 0.5, '', fontsize=10, 
                                           verticalalignment='center',
                                           family='monospace')
        
        plt.tight_layout()
    
    def _update_info_panel(self, scan_data):
        """Update the information panel."""
        elapsed_time = time.time() - self.start_time
        fps = self.scan_count / elapsed_time if elapsed_time > 0 else 0
        
        num_points = len(scan_data)
        if num_points > 0:
            distances = [d for _, d, _ in scan_data]
            min_dist = min(distances)
            max_dist = max(distances)
            avg_dist = np.mean(distances)
        else:
            min_dist = max_dist = avg_dist = 0
        
        info = f"""
╔════════════════════════════════════════╗
║      YDLidar X2 - Live Statistics     ║
╠════════════════════════════════════════╣
║ Status:      {'⏸ PAUSED' if self.paused else '▶ RUNNING'}                      ║
║ Scan Count:  {self.scan_count:<6d}                     ║
║ Scan Rate:   {fps:>6.1f} Hz                   ║
║ Data Points: {num_points:<6d}                     ║
║                                        ║
║ Distance Statistics:                   ║
║   Min:  {min_dist/1000:>6.2f} m                       ║
║   Max:  {max_dist/1000:>6.2f} m                       ║
║   Avg:  {avg_dist/1000:>6.2f} m                       ║
║                                        ║
║ Controls:                              ║
║   Space : Pause/Resume                 ║
║   S     : Save snapshot                ║
║   R     : Reset                        ║
║   Q/Esc : Quit                         ║
╚════════════════════════════════════════╝

Application: Eurobot 2026
Team: INSA Eurobot Team
"""
        self.info_text.set_text(info)
    
    def update(self, frame):
        """Update function for animation."""
        if self.paused:
            return
        
        # Get latest scan data
        scan_data = self.lidar.get_scan()
        if not scan_data:
            return
        
        self.scan_count += 1
        self.data_buffer.append(scan_data)
        
        # Extract data
        angles = np.array([np.deg2rad(angle) for angle, _, _ in scan_data])
        distances = np.array([distance for _, distance, _ in scan_data])
        
        # Update polar plot
        self.ax_polar.clear()
        self._setup_polar_plot()
        self.ax_polar.scatter(angles, distances, c=distances, cmap='jet', 
                             s=2, alpha=0.6, vmin=0, vmax=10000)
        
        # Update cartesian plot
        self.ax_cartesian.clear()
        self._setup_cartesian_plot()
        x = distances * np.sin(angles)
        y = distances * np.cos(angles)
        self.ax_cartesian.scatter(x, y, c=distances, cmap='jet', 
                                 s=2, alpha=0.6, vmin=0, vmax=10000)
        self.ax_cartesian.plot(0, 0, 'ro', markersize=10, label='Robot')
        
        # Update distance histogram
        self.ax_distance.clear()
        self._setup_distance_plot()
        self.ax_distance.hist(distances / 1000, bins=50, range=(0, 10),
                             color='steelblue', alpha=0.7, edgecolor='black')
        
        # Update info panel
        self._update_info_panel(scan_data)
        
        # Save data if requested
        if self.save_data and self.scan_count == 1:
            self._save_scan_data(scan_data)
    
    def _setup_polar_plot(self):
        """Setup polar plot after clear."""
        self.ax_polar.set_title('Polar View (Top-Down)', pad=20, fontsize=12, fontweight='bold')
        self.ax_polar.set_theta_zero_location('N')
        self.ax_polar.set_theta_direction(-1)
        self.ax_polar.set_ylim(0, 10000)
        self.ax_polar.set_rticks([2000, 4000, 6000, 8000, 10000])
        self.ax_polar.set_yticklabels(['2m', '4m', '6m', '8m', '10m'])
        self.ax_polar.grid(True, alpha=0.3)
    
    def _setup_cartesian_plot(self):
        """Setup cartesian plot after clear."""
        self.ax_cartesian.set_title('Cartesian View (X-Y)', fontsize=12, fontweight='bold')
        self.ax_cartesian.set_xlabel('X Distance (mm)')
        self.ax_cartesian.set_ylabel('Y Distance (mm)')
        self.ax_cartesian.set_xlim(-10000, 10000)
        self.ax_cartesian.set_ylim(-10000, 10000)
        self.ax_cartesian.grid(True, alpha=0.3)
        self.ax_cartesian.set_aspect('equal')
    
    def _setup_distance_plot(self):
        """Setup distance plot after clear."""
        self.ax_distance.set_title('Distance Distribution', fontsize=12, fontweight='bold')
        self.ax_distance.set_xlabel('Distance (m)')
        self.ax_distance.set_ylabel('Number of Points')
        self.ax_distance.grid(True, alpha=0.3, axis='y')
    
    def _save_scan_data(self, scan_data):
        """Save scan data to CSV file."""
        try:
            with open(self.save_data, 'w') as f:
                f.write('angle_deg,distance_mm,quality\n')
                for angle, distance, quality in scan_data:
                    f.write(f'{angle},{distance},{quality}\n')
            print(f"✓ Saved scan data to {self.save_data}")
        except Exception as e:
            print(f"✗ Failed to save data: {e}")
    
    def on_key_press(self, event):
        """Handle keyboard events."""
        if event.key == ' ':  # Space
            self.paused = not self.paused
            print(f"{'⏸ Paused' if self.paused else '▶ Resumed'}")
        elif event.key == 's':  # Save
            if self.data_buffer:
                timestamp = time.strftime('%Y%m%d_%H%M%S')
                filename = f'lidar_snapshot_{timestamp}.csv'
                self._save_scan_data(self.data_buffer[-1])
        elif event.key == 'r':  # Reset
            self.scan_count = 0
            self.start_time = time.time()
            print("↻ Reset statistics")
        elif event.key in ['q', 'escape']:  # Quit
            plt.close(self.fig)
    
    def run(self):
        """Start the visualization."""
        # Connect keyboard events
        self.fig.canvas.mpl_connect('key_press_event', self.on_key_press)
        
        # Start animation
        interval = 1000 / self.scan_rate  # milliseconds
        ani = animation.FuncAnimation(self.fig, self.update, 
                                     interval=interval, blit=False)
        
        print("\n" + "="*50)
        print("  YDLidar X2 Visualization - Eurobot 2026")
        print("="*50)
        print("\nControls:")
        print("  Space    : Pause/Resume")
        print("  S        : Save snapshot")
        print("  R        : Reset statistics")
        print("  Q or Esc : Quit")
        print("\nClose the window or press Q to exit.\n")
        
        plt.show()


def main():
    """Main function."""
    parser = argparse.ArgumentParser(
        description='YDLidar X2 Visualization for Eurobot 2026',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s
  %(prog)s --port /dev/ttyUSB0
  %(prog)s --scan-rate 10 --save-data scan.csv
        """
    )
    
    parser.add_argument('--port', default='/dev/ttyUSB0',
                       help='Serial port for LiDAR (default: /dev/ttyUSB0)')
    parser.add_argument('--baudrate', type=int, default=115200,
                       help='Baud rate (default: 115200)')
    parser.add_argument('--scan-rate', type=int, default=10,
                       help='Target scan rate in Hz (default: 10)')
    parser.add_argument('--save-data', type=str,
                       help='Save scan data to CSV file')
    parser.add_argument('--simulator', action='store_true',
                       help='Use simulator mode (no hardware required)')
    
    args = parser.parse_args()
    
    # Initialize LiDAR
    if args.simulator:
        print("🔧 Starting in SIMULATOR mode...")
        lidar = YDLidarX2Simulator()
    else:
        print(f"🔧 Connecting to YDLidar X2 on {args.port}...")
        lidar = YDLidarX2(port=args.port, baudrate=args.baudrate)
    
    # Try to connect
    if not lidar.connect():
        print("\n⚠ Hardware not detected. Switching to SIMULATOR mode...")
        print("   (To use real hardware, ensure it's connected and you have permissions)")
        lidar = YDLidarX2Simulator()
        lidar.connect()
    
    try:
        # Start scanning
        lidar.start_scan()
        
        # Create and run visualizer
        visualizer = LidarVisualizer(lidar, scan_rate=args.scan_rate, 
                                     save_data=args.save_data)
        visualizer.run()
        
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted by user")
    except Exception as e:
        print(f"\n✗ Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Clean up
        print("\n🔌 Shutting down...")
        lidar.stop_scan()
        lidar.disconnect()
        print("✓ Done")


if __name__ == '__main__':
    main()
