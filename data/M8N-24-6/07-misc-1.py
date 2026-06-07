# -*- coding: utf-8 -*-
import pandas as pd
import matplotlib.pyplot as plt

# 1. Load data
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=';')

# Spaltennamen bereinigen
df.columns = df.columns.str.strip()

# Zuordnung der echten CSV-Spaltennamen zu Ihren Variablen
col_sat_used = 'sat_used'
col_avg_cno = 'nav_sat_avg_cno_global'
col_noise = 'mon_hw_noise_per_ms'
col_cw = 'mon_hw_cw_suppression'
col_agc = 'mon_hw_agc_cnt'

# 2. Filter: Only stable data (Lock >= 2)
df_stable = df[df['lock_status'] >= 2.0].copy()
df_stable['datetime'] = pd.to_datetime(df_stable['_time'], unit='s')

# ==============================================================================
# AGC SKALIERUNGSPRÜFUNG
# ==============================================================================
# HINWEIS: Setzen Sie 'is_raw_value = True', wenn der Wert in der CSV zwischen 0 und 8191 liegt.
# Setzen Sie es auf 'False', wenn der Wert in der CSV bereits 0 bis 100 (%) ist.
is_raw_value = True 

if is_raw_value:
    df_stable['agc_display'] = (df_stable[col_agc] / 8191.0) * 100.0
    agc_label = 'AGC Monitor (%)'
else:
    df_stable['agc_display'] = df_stable[col_agc]
    agc_label = 'AGC Monitor (bereits in %)'
# ==============================================================================

# ==========================================
# FENSTER 1: Phase & Satelliten
# ==========================================
fig1, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

# Graph 1: Phase Offset
ax1.plot(df_stable['datetime'], df_stable['offset_ns'], color='royalblue', linewidth=0.5, label='Phase Offset')
ax1.axhline(y=0, color='red', linestyle='--', linewidth=1, label='Ideal Zero') 
ax1.set_ylabel('Offset (ns)')
ax1.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: Phase Offset & Satellites')
ax1.grid(True, alpha=0.3)
ax1.legend(loc='upper right')

# Graph 2: Satellites in View
ax2.step(df_stable['datetime'], df_stable[col_sat_used], color='forestgreen', where='post', label='Sats in View')
ax2.set_ylabel('Number of Satellites')
ax2.set_xlabel('Time (UTC)')
ax2.grid(True, alpha=0.3)
ax2.legend(loc='upper right')

plt.tight_layout()

# ==========================================
# FENSTER 2: Signalstärke & Rauschen
# ==========================================
fig2, (ax3, ax4) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

# Graph 3: Avg C/N0
ax3.plot(df_stable['datetime'], df_stable[col_avg_cno], color='darkorange', linewidth=1, label='Avg C/N0')
ax3.set_ylabel('Avg C/N0 (dB-Hz)')
ax3.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: Signal Strength & Noise Level')
df_stable['agc_display'] = df_stable[col_agc]
ax3.grid(True, alpha=0.3)
ax3.legend(loc='upper right')

# Graph 4: Noise per ms
ax4.plot(df_stable['datetime'], df_stable[col_noise], color='purple', linewidth=0.5, label='Noise per ms')
ax4.set_ylabel('Noise per ms')
ax4.set_xlabel('Time (UTC)')
ax4.grid(True, alpha=0.3)
ax4.legend(loc='upper right')

plt.tight_layout()

# ==========================================
# FENSTER 3: AGC & CW Suppression
# ==========================================
fig3, (ax5, ax6) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

# Graph 5: AGC Monitor
ax5.plot(df_stable['datetime'], df_stable['agc_display'], color='crimson', linewidth=1, label='AGC Monitor')
ax5.set_ylabel(agc_label)
ax5.set_title('GNSSDO-6dB ( NEO-M8N ) [24h]: RF Front-End Status (Interference)')

# DYNAMISCHE SKALIERUNG MIT PUFFER STATT 0-100%
ymin = df_stable['agc_display'].min()
ymax = df_stable['agc_display'].max()
range_padding = (ymax - ymin) * 0.05 if ymax != ymin else 1.0  # 5% Puffer berechnen
ax5.set_ylim(ymin - range_padding, ymax + range_padding)       # Grenzen dynamisch setzen

ax5.grid(True, alpha=0.3)
ax5.legend(loc='upper right')

# Graph 6: CW Suppression
ax6.plot(df_stable['datetime'], df_stable[col_cw], color='teal', linewidth=1, label='CW Suppression')
ax6.set_ylabel('CW Suppression')
ax6.set_xlabel('Time (UTC)')
ax6.grid(True, alpha=0.3)
ax6.legend(loc='upper right')

plt.tight_layout()

print("Displaying all 3 Time Series Plots with corrected AGC...")
plt.show()
