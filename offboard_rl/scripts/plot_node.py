# #!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("../../plot/data.csv")  # cambia nome se diverso

# Mostra i nomi delle colonne per verificare
print("Colonne disponibili:", df.columns)

# Scegli le colonne corrette per x e y
x_col = "/fmu/out/vehicle_local_position/x"  # modifica se nel tuo CSV si chiama diversamente
y_col = "/fmu/out/vehicle_local_position/y"  # modifica se nel tuo CSV si chiama diversamente

# Converti in numerico (trasforma valori non validi in NaN)
df[x_col] = pd.to_numeric(df[x_col], errors='coerce')
df[y_col] = pd.to_numeric(df[y_col], errors='coerce')

# Rimuovi righe con valori NaN
df = df.dropna(subset=[x_col, y_col])

# Controlla quante righe valide ci sono
print("Numero di punti validi:", len(df))

# Crea il grafico
plt.figure(figsize=(8,6))
plt.plot(df[x_col], df[y_col], marker='o', linestyle='-')  # marker per vedere tutti i punti
plt.xlabel(f"{x_col} [unità]")
plt.ylabel(f"{y_col} [unità]")
plt.axis("equal")  # mantiene proporzioni corrette
plt.grid(True)
plt.title("Traiettoria nel piano XY")
plt.show()