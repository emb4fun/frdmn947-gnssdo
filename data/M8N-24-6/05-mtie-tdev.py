# -*- coding: utf-8 -*-
import pandas as pd
import allantools
import matplotlib.pyplot as plt

# 1. Load data
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=';')

# Filter for stable lock only
df_stable = df[df['lock_status'] >= 2.0].copy()

# Prepare phase data in seconds
phase_data = df_stable['offset_ns'].values / 1e9 
rate = 1.0  # 1 Hz sampling rate

# 2. Calculations
# TDEV (Time Deviation)
(taus_tdev, tdev, *_) = allantools.tdev(phase_data, rate=rate, data_type="phase", taus="log10")

# MTIE (Maximum Time Interval Error)
(taus_mtie, mtie, *_) = allantools.mtie(phase_data, rate=rate, data_type="phase", taus="log10")

# --- Automatic Axis Calculation ---
# Determines the maximum Tau value from both calculations as the right limit
max_tau = max(taus_mtie.max(), taus_tdev.max())

# 3. Create Plots
# sharex=True, ensures that zoom and pan actions run synchronously on both axes
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 10), sharex=True)

# --- MTIE Plot (Now on top for prominence) ---
ax1.loglog(taus_mtie, mtie, marker='s', color='orange', label='MTIE')
ax1.set_xlim(1, max_tau * 1.2)
ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: Maximum Time Interval Error (MTIE)')
ax1.set_ylabel('Max Time Error [s]')
ax1.grid(True, which="both", ls="-", alpha=0.5)
ax1.legend()

# --- TDEV Plot (Now below) ---
ax2.loglog(taus_tdev, tdev, marker='o', color='purple', label='TDEV')
ax2.set_xlim(1, max_tau * 1.2)
ax2.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: Time Deviation (TDEV)')
ax2.set_ylabel('Time Deviation sigma_x(tau) [s]')
ax2.set_xlabel('Observation Time Tau (s)')
ax2.grid(True, which="both", ls="-", alpha=0.5)
ax2.legend()

# Optimize Layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-24-mtie-tdev.png', dpi=100)

print(f"Displaying MTIE and TDEV analysis (Max Tau: {max_tau:.1f} s)...")
plt.show()
