# -*- coding: utf-8 -*-
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# 1. Load data
filename = "gnss_data_m8n.csv"
try:
    df = pd.read_csv(filename, sep=';')
except FileNotFoundError:
    print(f"Error: {filename} not found.")
    exit()

# Filter for stable lock (3D Fix or higher)
df_stable = df[df['lock_status'] >= 2.0].copy()
offset_data = df_stable['offset_ns']
sample_count = len(offset_data)

if sample_count == 0:
    print("No stable data found to plot.")
    exit()

# 2. Statistical Analysis
rms_val = np.sqrt(np.mean(offset_data**2))
std_dev = offset_data.std()
mean_val = offset_data.mean()

# Calculate Confidence Intervals for CDF
p95_lower, p95_upper = np.percentile(offset_data, [2.5, 97.5])
p99_lower, p99_upper = np.percentile(offset_data, [0.5, 99.5])

# 3. Create Multi-Plot
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 10))

# --- Plot 1: Histogram (Relative Frequency) ---
ax1.hist(offset_data, bins=120, density=True, color='royalblue', 
         edgecolor='black', lw=0.5, alpha=0.7, label='Relative Frequency')
ax1.axvline(x=0, color='red', linestyle='--', linewidth=1.5, label='Ideal Center (0 ns)')

ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [72h] Phase Offset: Probability Density (Histogram)', fontsize=14)
ax1.set_xlabel('Phase Offset (ns)')
ax1.set_ylabel('Probability Density')
ax1.grid(True, linestyle=':', alpha=0.6)
ax1.legend(loc='upper left')
ax1.set_xlim([-60, 60])

# Stats Textbox for Histogram
stats_text = (f'Samples: {sample_count}\n'
              f'Mean: {mean_val:.2f} ns\n'
              f'RMS Jitter: {rms_val:.2f} ns\n'
              f'Std Dev: {std_dev:.2f} ns')
ax1.text(0.97, 0.95, stats_text, transform=ax1.transAxes, fontsize=10,
         verticalalignment='top', horizontalalignment='right', 
         bbox=dict(boxstyle='round', facecolor='white', alpha=0.8, edgecolor='gray'))

# --- Plot 2: CDF (Cumulative Distribution Function) ---
x_sorted = np.sort(offset_data)
y_values = np.arange(1, len(x_sorted) + 1) / len(x_sorted)

ax2.plot(x_sorted, y_values, color='darkorange', linewidth=2.5, label='Empirical CDF')

# Add Confidence Interval markers
ax2.axhline(y=0.975, color='gray', linestyle=':', alpha=0.7)
ax2.axhline(y=0.025, color='gray', linestyle=':', alpha=0.7)
ax2.axvline(x=p95_lower, color='green', linestyle='--', alpha=0.5)
ax2.axvline(x=p95_upper, color='green', linestyle='--', alpha=0.5)

ax2.set_title('GNSSDO-6dB ( NEO-M8N ) [72h] Phase Offset: Cumulative Distribution (CDF)', fontsize=14)
ax2.set_xlabel('Phase Offset (ns)')
ax2.set_ylabel('Cumulative Probability')
ax2.grid(True, linestyle=':', alpha=0.6)
ax2.set_xlim([-60, 60])
ax2.set_ylim([0, 1.05])

# CI Textbox for CDF
ci_text = (f'95% Coverage Interval:\n[{p95_lower:.1f} ns, {p95_upper:.1f} ns]\n\n'
           f'99% Coverage Interval:\n[{p99_lower:.1f} ns, {p99_upper:.1f} ns]')
ax2.text(0.03, 0.95, ci_text, transform=ax2.transAxes, fontsize=10,
         verticalalignment='top', horizontalalignment='left', 
         bbox=dict(boxstyle='round', facecolor='white', alpha=0.8, edgecolor='orange'))

# Optimize Layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-72-histo-cdf.png', dpi=100)

plt.show()

print(f"95% of all pulses are within a {p95_upper - p95_lower:.2f} ns window.")
