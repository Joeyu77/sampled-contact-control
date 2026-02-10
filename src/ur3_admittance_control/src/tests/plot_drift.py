import pandas as pd
import matplotlib.pyplot as plt
import sys

# Load Data
try:
    df = pd.read_csv('build/sensor_drift_data.csv') # Adjust path if needed
except FileNotFoundError:
    try:
        df = pd.read_csv('sensor_drift_data.csv')
    except:
        print("Error: Could not find sensor_drift_data.csv")
        sys.exit()

# Setup Plot
plt.style.use('seaborn-darkgrid')
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10))
fig.suptitle('UR3 Zero-Load Sensor Drift Analysis', fontsize=16)

# 1. Force Components (XYZ)
ax1.plot(df['Time'], df['Fx'], label='Fx', alpha=0.7, linewidth=1)
ax1.plot(df['Time'], df['Fy'], label='Fy', alpha=0.7, linewidth=1)
ax1.plot(df['Time'], df['Fz'], label='Fz', alpha=0.7, linewidth=1)
ax1.set_title('Raw Forces (XYZ)')
ax1.set_ylabel('Force (N)')
ax1.legend()
ax1.grid(True, linestyle='--', alpha=0.6)

# Calculate Drift Stats
start_mag = df['F_Mag'].iloc[0]
end_mag = df['F_Mag'].iloc[-1]
drift_amount = end_mag - start_mag

# 2. Force Magnitude (Total Drift)
ax2.plot(df['Time'], df['F_Mag'], color='purple', label='Force Magnitude', linewidth=1.5)
ax2.set_title(f'Total Force Magnitude (Drift over {df["Time"].iloc[-1]:.1f}s = {drift_amount:.3f}N)')
ax2.set_xlabel('Time (s)')
ax2.set_ylabel('Magnitude (N)')
ax2.legend()
ax2.grid(True, linestyle='--', alpha=0.6)

# Add text box with statistics
stats_text = (
    f"Mean Fz: {df['Fz'].mean():.3f} N\n"
    f"Std Dev: {df['F_Mag'].std():.4f} N\n"
    f"Max Peak: {df['F_Mag'].max():.3f} N"
)
ax2.text(0.02, 0.95, stats_text, transform=ax2.transAxes, 
         verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))

plt.tight_layout()
plt.show()