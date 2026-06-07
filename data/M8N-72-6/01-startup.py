# -*- coding: utf-8 -*-
import matplotlib.pyplot as plt
import pandas as pd

# 1. Load data from the csv file
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=";")

# Debug: Print exact column names to terminal
print("Available columns in your csv:", df.columns.tolist())

# Clean columns: strip any accidental hidden spaces around the column names
df.columns = df.columns.str.strip()

# 2. Limit the dataset to the first 500 rows
df_500 = df.head(500)

# 3. Create the plot with twin axes
fig, ax1 = plt.subplots(figsize=(12, 6))

# --- Left Y-axis: Offset ---
# Plot offset on the primary axis (ax1) in black
line1 = ax1.plot(df_500["offset_ns"], label="Offset", color="black", linewidth=1)
ax1.set_xlabel("Index / Time")
ax1.set_ylabel("Offset (ns)", color="black")
ax1.tick_params(axis='y', labelcolor="black")
ax1.grid(True)

# --- Right Y-axis: Lock Status ---
# twinx() creates a twin axis sharing the x-axis
ax2 = ax1.twinx()
# Plot lock_status on the secondary axis (ax2) in blue with a dashed line
line2 = ax2.plot(df_500["lock_status"], label="Lock Status", color="blue", linewidth=1.5, linestyle="--")
ax2.set_ylabel("Lock Status", color="blue", labelpad=20)
ax2.tick_params(axis='y', labelcolor="blue")

# Remove decimal steps and set custom labels only for 0, 1, and 2
ax2.set_yticks([0, 1, 2])
ax2.set_yticklabels(["Freerun (0)", "Tracking (1)", "Locked (2)"])
# Set limits with small padding so labels don't get cut off
ax2.set_ylim(-0.3, 2.3) 

# --- Vertical Line for Lock Event ---
# Find the first index where lock_status reaches 2
lock_indices = df_500[df_500["lock_status"] == 2].index
if not lock_indices.empty:
    lock_start_index = lock_indices[0]
    # Draw vertical red line at the lock position
    line_lock = ax1.axvline(x=lock_start_index, color="red", linestyle=":", linewidth=1.5, label="Lock Achieved")
    # Combine all three lines for the legend
    lines = line1 + line2 + [line_lock]
else:
    # Fallback if status 2 is not reached in the first 500 rows
    lines = line1 + line2

# 4. Customize plot appearance
plt.title("GNSSDO-6db ( NEO-M8N ) [72h]: Startup Dynamics (First 500 Offsets & Lock Status)")

# Combine legends from all elements into a single legend box (moved down slightly)
labels = [l.get_label() for l in lines]
ax1.legend(lines, labels, loc="upper right", bbox_to_anchor=(1, 0.85))

# Optimize layout
plt.tight_layout()

# Save picture
plt.savefig('m8n-72-startup.png', dpi=100)

# 5. Display the diagram
plt.show()
