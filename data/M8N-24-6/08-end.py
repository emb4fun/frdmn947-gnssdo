# -*- coding: utf-8 -*-
import matplotlib.pyplot as plt
import pandas as pd

# 1. Load data from the CSV file
filename = "gnss_data_m8n.csv"
df = pd.read_csv(filename, sep=";")

# DEBUG: Print exact column names to terminal to find typos or spacing issues
print("Available columns in your CSV:", df.columns.tolist())

# Clean columns: Strip any accidental hidden spaces around the column names
df.columns = df.columns.str.strip()

# 2. Limit the dataset to the last 3600 rows
df_3600 = df.tail(3600)

# 3. Create the plot
plt.figure(figsize=(12, 6))

# Plot the Offset column (Make sure this matches the printed column names)
plt.plot(df_3600["offset_ns"], label="Offset", color="blue", linewidth=1)

# 4. Customize plot appearance
plt.title("GNSSDO-6dB ( NEO-M8N ) [24h]: Last hour (3600 Offsets)")
plt.xlabel("Index / Time")
plt.ylabel("Offset (ns)")

plt.legend()
plt.grid(True)

# Optimize Layout
plt.tight_layout()

# 5. Display the diagram
plt.show()
