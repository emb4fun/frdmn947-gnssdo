# -*- coding: utf-8 -*-
import pandas as pd
import matplotlib.pyplot as plt

# Set font type for SVGs to keep text editable as real fonts
plt.rcParams['svg.fonttype'] = 'none'

# 1. Load data
filename = "gnss_data_m8n.csv"
try:
    df = pd.read_csv(filename, sep=';')
except FileNotFoundError:
    print(f"Error: {filename} not found.")
    exit()

# 2. Data preparation & Filter (Lock >= 2)
df_stable = df[df['lock_status'] >= 2.0].copy()
df_stable['datetime'] = pd.to_datetime(df_stable['_time'], unit='s')

# --- CALCULATIONS ---
# 1. Total Correction (Addend value)
df_stable['corr_ppb'] = df_stable['pi_corr_ppb']

# 2. Smoothing of the P-Term (60-second moving average)
df_stable['p_smooth'] = df_stable['pi_p_term'].rolling(window=60, center=True).mean()

# 3. Stability Statistics
p_std = df_stable['pi_p_term'].std()

# --- PLOT 1: Total Addend Correction ---
fig1, ax1 = plt.subplots(figsize=(12, 5))
ax1.plot(df_stable['datetime'], df_stable['corr_ppb'], color='darkorange', linewidth=0.7, label='Total Correction (Addend)')
ax1.set_ylabel('Correction (ppb)')
ax1.set_xlabel('Time (UTC)')
ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: PI-Control Loop Activity (Addend Correction)')
ax1.grid(True, alpha=0.3)
ax1.legend(loc='upper right')
plt.tight_layout()

# Save picture
plt.savefig('m8n-24-pi-addend.png', dpi=100)

# --- PLOT 2: Detailed Controller Analysis (I-Term vs. P-Term) ---
fig2, ax2 = plt.subplots(figsize=(12, 5))

# IMPORTANT: Set zorder of the main axis higher so it stays on top
ax2.set_zorder(10) 
ax2.patch.set_visible(False) # Make ax2 background transparent so ax2_right is visible

# Left Y-Axis: I-Term (Drift Compensation)
lns1 = ax2.plot(df_stable['datetime'], df_stable['pi_integral'], color='black', 
                linewidth=1.5, label='I-Term (Drift)', zorder=10)
ax2.set_ylabel('I-Term (ppb)', color='black')
ax2.tick_params(axis='y', labelcolor='black')

# Right Y-Axis: P-Term (Jitter & Reaction)
ax2_right = ax2.twinx()
ax2_right.set_zorder(1) # Move the jitter axis to the background

# Raw noise in light blue (very transparent)
ax2_right.plot(df_stable['datetime'], df_stable['pi_p_term'], color='lightskyblue', 
               linewidth=0.5, label='P-Term (Raw Jitter)', alpha=0.3)
# Smoothed average
lns2 = ax2_right.plot(df_stable['datetime'], df_stable['p_smooth'], color='dodgerblue', 
                      linewidth=1.5, label='P-Term (60s Avg)')
ax2_right.set_ylabel('P-Term (ppb)', color='dodgerblue')
ax2_right.tick_params(axis='y', labelcolor='dodgerblue')

# Symmetrize the P-Term axis around zero
p_limit = max(abs(df_stable['pi_p_term'].min()), abs(df_stable['pi_p_term'].max())) * 1.1
ax2_right.set_ylim(-p_limit, p_limit)

# Add stability statistics text box
stats_text = f"P-Term StdDev: {p_std:.2f} ppb"
ax2.text(0.02, 0.05, stats_text, transform=ax2.transAxes, fontsize=10, 
         verticalalignment='bottom', bbox=dict(facecolor='white', alpha=0.8), zorder=20)

# Combine legends
lns = lns1 + lns2
labs = [l.get_label() for l in lns]
ax2.legend(lns, labs, loc='upper right', frameon=True).set_zorder(30)

ax2.set_xlabel('Time (UTC)')
ax2.set_title('GNSSDO-6dB ( NEO-M8N ) [24h] Internal PI States: Drift (I) vs. Jitter (P)')
ax2.grid(True, alpha=0.2, zorder=0)

# Optimize Layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-24-pi-state.png', dpi=100)

print(f"Analysis complete. P-Term StdDev: {p_std:.2f} ppb")
plt.show()
