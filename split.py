import pandas as pd
import os

# === Paramètres ===
input_file = "lidar_20251114_152042_0.csv"         # input csv file
output_folder = "/home/farness/Bureau/new_new_dataset/ness/Lidar/frames" # output folder

# === Création du dossier de sortie ===
os.makedirs(output_folder, exist_ok=True)

# === Lecture du fichier CSV ===
df = pd.read_csv(input_file)

# === Vérification des colonnes nécessaires ===
required_cols = ['x', 'y', 'z', 'radial_vel', 'frame_timestamp_seconds', 'frame_timestamp_nanoseconds']
missing = [c for c in required_cols if c not in df.columns]
if missing:
    raise ValueError(f"Colonnes manquantes dans le fichier CSV : {missing}")

# === Découpage par frame_index ===
for frame_idx, group in df.groupby('frame_index'):
    # Sélectionner uniquement les colonnes voulues
    frame_df = group[['x', 'y', 'z', 'radial_vel', 'frame_timestamp_seconds', 'frame_timestamp_nanoseconds']]
    
    # Nom du fichier de sortie
    output_file = os.path.join(output_folder, f"frame_{frame_idx}.csv")
    
    # Sauvegarde
    frame_df.to_csv(output_file, index=False)

print(f" {len(df['frame_index'].unique())} fichiers créés dans le dossier '{output_folder}'")
