import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend
import matplotlib.pyplot as plt
from datetime import datetime
import re
import numpy as np
from scipy.interpolate import make_interp_spline

# Read data from file
with open('data.txt', 'r') as f:
    data_text = f.read()

# Parse the data
timestamps = []
raw_values = []
median_values = []
mean_values = []
mode_values = []
ema_values = []

for line in data_text.strip().split('\n'):
    # Extract timestamp
    timestamp_str = line.split(' - ')[0]
    # Parse ISO format timestamp and extract time only
    dt = datetime.fromisoformat(timestamp_str.replace('+0800', '+08:00'))
    timestamps.append(dt)
    
    # Extract values using regex
    raw_match = re.search(r'Raw: ([\d.]+)', line)
    median_match = re.search(r'Median: ([\d.]+)', line)
    mean_match = re.search(r'Mean: ([\d.]+)', line)
    mode_match = re.search(r'Mode: ([\d.]+)', line)
    ema_match = re.search(r'EMA: ([\d.]+)', line)
    
    raw_values.append(float(raw_match.group(1)))
    median_values.append(float(median_match.group(1)))
    mean_values.append(float(mean_match.group(1)))
    mode_values.append(float(mode_match.group(1)))
    ema_values.append(float(ema_match.group(1)))

# Create the plot
plt.figure(figsize=(14, 7))

# Convert timestamps to numeric values for interpolation
x_numeric = np.arange(len(timestamps))
x_smooth = np.linspace(x_numeric.min(), x_numeric.max(), 300)

# Create smooth splines for each parameter
spl_raw = make_interp_spline(x_numeric, raw_values, k=3)
spl_median = make_interp_spline(x_numeric, median_values, k=3)
spl_mean = make_interp_spline(x_numeric, mean_values, k=3)
spl_mode = make_interp_spline(x_numeric, mode_values, k=3)
spl_ema = make_interp_spline(x_numeric, ema_values, k=3)

raw_smooth = spl_raw(x_smooth)
median_smooth = spl_median(x_smooth)
mean_smooth = spl_mean(x_smooth)
mode_smooth = spl_mode(x_smooth)
ema_smooth = spl_ema(x_smooth)

# Create smooth timestamp array for x-axis
timestamps_smooth = [timestamps[0] + (timestamps[-1] - timestamps[0]) * (i / (len(x_smooth) - 1)) for i in range(len(x_smooth))]

# Plot each parameter with smooth curves
plt.plot(timestamps_smooth, raw_smooth, label='Raw', color='#FF6B6B', linewidth=2.5, alpha=0.9)
plt.plot(timestamps_smooth, median_smooth, label='Median', color='#4ECDC4', linewidth=2.5, alpha=0.9)
plt.plot(timestamps_smooth, mean_smooth, label='Mean', color='#45B7D1', linewidth=2.5, alpha=0.9)
plt.plot(timestamps_smooth, mode_smooth, label='Mode', color='#FFA07A', linewidth=2.5, alpha=0.9)
plt.plot(timestamps_smooth, ema_smooth, label='EMA', color='#98D8C8', linewidth=2.5, alpha=0.9)

# Customize the plot
plt.title('Time-Series Data: Water Level Measurements', fontsize=16, fontweight='bold')
plt.xlabel('Time', fontsize=12, fontweight='bold')
plt.ylabel('Height (cm)', fontsize=12, fontweight='bold')
plt.legend(loc='best', fontsize=11, framealpha=0.9)
plt.grid(True, alpha=0.3, linestyle='--')

# Format x-axis to show time nicely
plt.xticks(rotation=45, ha='right')

# Tight layout to prevent label cutoff
plt.tight_layout()

# Save the plot to a file
output_path = 'water_level_plot.png'
plt.savefig(output_path, dpi=300, bbox_inches='tight')
print(f"Plot saved to: {output_path}")
