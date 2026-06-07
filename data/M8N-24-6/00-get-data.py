# -*- coding: utf-8 -*-
import influxdb_client
import pandas as pd

# 1. Configuration
url = "http://192.168.1.60:8086"
token = "KPpvP1FhG2-N4sVorPudJGn3xAWN2B1LW-nCfvbyTl_GW1O9ttuSa8bSTP67XeTiD_QtuYEGk5hrLbNSFYEVrg=="
org = "emb4fun"
bucket = "gm_data"
measurement = "gm_test"

# Define the fields you want to export from InfluxDB
# For a raw performance analysis, focusing on physical measurements is recommended
fields_to_get = [
   'device', 'offset_ns', 'sat_used', 'lock_status', 'pps_count', 'accuracy_ns', 'pdop',
   'pi_p_term', 'pi_integral', 'pi_corr_ppb',
   'mon_hw_noise_per_ms', 'mon_hw_agc_cnt', 'mon_hw_cw_suppression', 'nav_sat_avg_cno_global'
]

client = influxdb_client.InfluxDBClient(url=url, token=token, org=org, timeout=180000)

# 2. Dynamically create field filter for Flux-Query
field_filter = " or ".join([f'r["_field"] == "{f}"' for f in fields_to_get])

# 3. Construct Flux-Query
# range(start: -8d) defines the time window
query = f'''
from(bucket: "{bucket}")

  |> range(start: -8d)
  |> filter(fn: (r) => r["_measurement"] == "{measurement}")
  |> filter(fn: (r) => {field_filter})
  |> pivot(rowKey:["_time"], columnKey: ["_field"], valueColumn: "_value")
'''

print(f"Requesting data for fields: {', '.join(fields_to_get)}...")

# 4. Fetch data from InfluxDB
query_api = client.query_api()
df = query_api.query_data_frame(query)

if df is None or (isinstance(df, pd.DataFrame) and df.empty):
    print("Error: No data found for the selected time range.")
    client.close()
    exit()

# If InfluxDB returns multiple tables, concatenate them
if isinstance(df, list):
    df = pd.concat(df)

# 5. Time Processing
# Uses the POSIX timestamp method for exact seconds.
df['_time'] = pd.to_datetime(df['_time'])
df['_time'] = df['_time'].apply(lambda x: int(x.timestamp()))
df = df.sort_values('_time')

# 6. Column Ordering
# Ensure '_time' is the first column, followed by the requested fields
desired_order = ['_time'] + fields_to_get
existing_columns = [col for col in desired_order if col in df.columns]
df_final = df[existing_columns]

# 7. Save to CSV
output_file = "gnss_data_m8n.csv"
df_final.to_csv(output_file, index=False, sep=';', encoding='utf-8')

print("-" * 45)
print(f"Export successful: {output_file}")
print(f"Total rows: {len(df_final)}")
print("-" * 45)

client.close()
