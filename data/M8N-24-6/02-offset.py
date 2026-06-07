# -*- coding: utf-8 -*-
import pandas as pd
import matplotlib.pyplot as plt

# 1. Load data
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=';')

# 2. Filter: Only stable data (Lock >= 2)
df_stable = df[df['lock_status'] >= 2.0].copy()
df_stable['datetime'] = pd.to_datetime(df_stable['_time'], unit='s')

# 3. Create Plot
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

# Graph 1: Phase Offset in Nanoseconds
ax1.plot(df_stable['datetime'], df_stable['offset_ns'], color='royalblue', linewidth=0.5, label='Phase Offset')
ax1.axhline(y=0, color='red', linestyle='--', linewidth=1, label='Ideal Zero') 
ax1.set_ylabel('Offset (ns)')
ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: Phase Offset / Sats in View')
ax1.grid(True, alpha=0.3)
ax1.legend(loc='upper right')

# Graph 2: Satellites in View
ax2.step(df_stable['datetime'], df_stable['sat_used'], color='forestgreen', where='post', label='Sats in View')
ax2.set_ylabel('Number of Satellites')
ax2.set_xlabel('Time (UTC)')
ax2.grid(True, alpha=0.3)
ax2.legend(loc='upper right')

# Optimize Layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-24-offset-sat.png', dpi=100)

print("Displaying Time Series Plot...")
plt.show()
