# -*- coding: utf-8 -*-
import pandas as pd
import matplotlib.pyplot as plt

# 1. Load data
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=';')

# Clean column names (removes potential hidden whitespaces)
df.columns = df.columns.str.strip()

# Mapping the actual CSV column names to the variables
col_sat_used = 'sat_used'
col_avg_cno = 'nav_sat_avg_cno_global'
col_noise = 'mon_hw_noise_per_ms'
col_cw = 'mon_hw_cw_suppression'
col_agc = 'mon_hw_agc_cnt'

# 2. Filter: Only stable data (Lock >= 2)
df_stable = df[df['lock_status'] >= 2.0].copy()
df_stable['datetime'] = pd.to_datetime(df_stable['_time'], unit='s')

# ==============================================================================
# AGC SCALING CHECK
# ==============================================================================
# NOTE: Set 'is_raw_value = True' if the value in the CSV ranges from 0 to 8191.
# Set it to 'False' if the value in the CSV is already a percentage (0 to 100).
is_raw_value = False 

if is_raw_value:
    df_stable['agc_display'] = (df_stable[col_agc] / 8191.0) * 100.0
    agc_label = 'AGC Monitor (%)'
else:
    df_stable['agc_display'] = df_stable[col_agc]
    agc_label = 'AGC Monitor (%)'
# ==============================================================================

# 3. Create a single window with 6 subplots stacked vertically (shared X-axis)
fig, axes = plt.subplots(6, 1, figsize=(14, 12), sharex=True)
(ax1, ax2, ax3, ax4, ax5, ax6) = axes

# --- PLOT 1: Phase Offset ---
ax1.plot(df_stable['datetime'], df_stable['offset_ns'], color='royalblue', linewidth=0.5, label='Phase Offset')
ax1.axhline(y=0, color='red', linestyle='--', linewidth=1, label='Ideal Zero') 
ax1.set_ylabel('Offset (ns)')
ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [72h]: Comprehensive RF Front-End Status & Signal Metrics')
ax1.grid(True, alpha=0.3)
ax1.legend(loc='upper right')

# --- PLOT 2: Satellites in View ---
ax2.step(df_stable['datetime'], df_stable[col_sat_used], color='forestgreen', where='post', label='Sats in View')
ax2.set_ylabel('Sats Count')
ax2.grid(True, alpha=0.3)
ax2.legend(loc='upper right')

# --- PLOT 3: Avg C/N0 ---
ax3.plot(df_stable['datetime'], df_stable[col_avg_cno], color='darkorange', linewidth=1, label='Avg C/N0')
ax3.set_ylabel('C/N0 (dB-Hz)')
ax3.grid(True, alpha=0.3)
ax3.legend(loc='upper right')

# --- PLOT 4: Noise per ms ---
ax4.plot(df_stable['datetime'], df_stable[col_noise], color='purple', linewidth=0.5, label='Noise per ms')
ax4.set_ylabel('Noise')
ax4.grid(True, alpha=0.3)
ax4.legend(loc='upper right')

# --- PLOT 5: AGC Monitor (Dynamic Scaling) ---
ax5.plot(df_stable['datetime'], df_stable['agc_display'], color='crimson', linewidth=1, label='AGC Monitor')
ax5.set_ylabel(agc_label)
# Calculate dynamic padding for AGC to prevent the line from touching the edges
ymin = df_stable['agc_display'].min()
ymax = df_stable['agc_display'].max()
range_padding = (ymax - ymin) * 0.05 if ymax != ymin else 1.0
ax5.set_ylim(ymin - range_padding, ymax + range_padding)
ax5.grid(True, alpha=0.3)
ax5.legend(loc='upper right')

# --- PLOT 6: CW Suppression ---
ax6.plot(df_stable['datetime'], df_stable[col_cw], color='teal', linewidth=1, label='CW Suppression')
ax6.set_ylabel('CW Suppr.')
ax6.set_xlabel('Time (UTC)')
ax6.grid(True, alpha=0.3)
ax6.legend(loc='upper right')

# Optimize layout to prevent overlapping labels
plt.tight_layout()

# Save picture
plt.savefig('m8n-72-misc.png', dpi=100)

print("Displaying synchronized analysis window...")
plt.show()
