# -*- coding: utf-8 -*-
import pandas as pd
import allantools
import matplotlib.pyplot as plt

# 1. Load data
# Using the exported CSV file from the InfluxDB script
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=';')

# Only use stable data where lock_status >= 2.0
df_stable = df[df['lock_status'] >= 2.0].copy()

# 2. Prepare phase data (Convert offset from nanoseconds to seconds)
# This represents the raw physical measurement of your clock vs. GNSS
phase_data = df_stable['offset_ns'].values / 1e9 

# Sampling rate is 1Hz (1 measurement per second)
rate = 1.0 

# 3. Calculate ADEV (Using overlapping Allan Deviation)
# data_type="phase" because we are using the time offset values
(taus, adev, ad2, ad3) = allantools.oadev(phase_data, rate=rate, data_type="phase", taus="log10")

# 4. Plotting
plt.figure(figsize=(10, 6))
plt.loglog(taus, adev, marker='o', markersize=4, label='ADEV from Phase Offset (Raw)')

# Set the professional project title
plt.title('GNSSDO-6dB ( NEO-M8N ) [24h]: Residual Allan Deviation')

# English labels for international viewers
plt.xlabel('Observation Time Tau (s)')
plt.ylabel('Allan Deviation sigma_y(tau)')
plt.grid(True, which="both", ls="-", alpha=0.5)
plt.legend()

# Optimize Layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-24-adev.png', dpi=100)

plt.show()
