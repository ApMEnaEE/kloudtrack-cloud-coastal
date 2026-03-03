import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend
import matplotlib.pyplot as plt
from datetime import datetime
import re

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

# Plot each parameter with different colors
plt.plot(timestamps, raw_values, label='Raw', color='#FF6B6B', linewidth=1.5, marker='o', markersize=3, alpha=0.8)
plt.plot(timestamps, median_values, label='Median', color='#4ECDC4', linewidth=1.5, marker='s', markersize=3, alpha=0.8)
plt.plot(timestamps, mean_values, label='Mean', color='#45B7D1', linewidth=1.5, marker='^', markersize=3, alpha=0.8)
plt.plot(timestamps, mode_values, label='Mode', color='#FFA07A', linewidth=1.5, marker='d', markersize=3, alpha=0.8)
plt.plot(timestamps, ema_values, label='EMA', color='#98D8C8', linewidth=1.5, marker='*', markersize=5, alpha=0.8)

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

# Display the plot
plt.show()
